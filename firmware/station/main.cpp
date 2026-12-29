/**
 * @file main.cpp
 * @brief Weather station: one measurement cycle per wake-up, then deep sleep.
 *
 * Cycle and behaviours: docs/spec/02-firmware.md. Everything happens in setup(), which never
 * returns. WiFi, BLE, Zigbee and OTA are not used (SYS-05, enforced by tools/check_no_radio.py).
 */
#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_random.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <hal/rtc_hal.h>
#include <sys/time.h>

#include "battery.h"
#include "config/pins.h"
#include "config_store.h"
#include "debounce.h"
#include "lora_radio.h"
#include "power.h"
#include "protocol.h"
#include "pulse_input.h"
#include "rain.h"
#include "retained.h"
#include "schedule.h"
#include "sensors.h"
#include "soil.h"
#include "wind.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

#if CORE_DEBUG_LEVEL > 0
#define LOG(...) Serial.printf(__VA_ARGS__)
#else
#define LOG(...) ((void)0)
#endif

namespace {

/// The watchdog fires this long after the software deadline of the cycle; it covers the button
/// (3 s, twice) and the entry into deep sleep.
constexpr uint32_t kWatchdogMarginMs = 10000;
/// Button press that restores the default configuration.
constexpr uint32_t kResetHoldUs = 3000000;
/// Consecutive faults outside every phase after which the station only sleeps.
constexpr uint8_t kBareSleepLevel = 3;
/// Watchdog until the configuration is known.
constexpr uint32_t kBootWatchdogMs = 30000;
/// Longest wait for the rain contact to open before treating it as stuck.
constexpr int64_t kRainReleaseUs = 300000;
/// Interval between vane readings while the wind is being sampled.
constexpr int64_t kVaneIntervalUs = 500000;
/// Random pause before the retry, so two stations that collided do not collide again.
constexpr uint32_t kRetryJitterUs = 300000;
/// Pulses with a timestamp: 10 s at 100 Hz (66 m/s).
constexpr size_t kWindLogSize = 1024;

// Survives deep sleep and watchdog resets (not initialised by the boot code); CRC-protected.
RTC_NOINIT_ATTR logic::RetainedBlock g_block;
/// Rain pulses not yet in g_state, written by the ISR.
RTC_NOINIT_ATTR logic::PulseMirror g_rain_mirror;
logic::RetainedData g_state;

using logic::Phase;

/// End of the cycle in esp_timer time (D-033); no limit outside the cycle.
int64_t g_cycle_deadline_us = INT64_MAX;
/// This wake-up ran a cycle: its good runs still have to be recorded.
bool g_cycle_ran = false;
/// The current press was already served, or lasts since the previous sleep.
bool g_button_served = false;

uint32_t g_wind_log[kWindLogSize];
drivers::PulseInput g_rain(pins::RAIN, logic::kRainLockoutUs, drivers::PullUp::External);
drivers::PulseInput g_anemo(pins::ANEMO, logic::kAnemoLockoutUs, drivers::PullUp::Internal, true, g_wind_log, kWindLogSize);
drivers::SensorRail g_rail(pins::SENS_EN, pins::I2C_SDA, pins::I2C_SCL);
drivers::LightSleeper g_sleeper;

void lightSleepWait(int64_t deadline_us, int dio0) {
    g_sleeper.sleepOnce(deadline_us, dio0);
}

drivers::LoRaRadio g_radio({pins::LORA_NSS, pins::LORA_MOSI, pins::LORA_MISO, pins::LORA_SCK, pins::LORA_RST,
                            pins::LORA_DIO0},
                           lightSleepWait);

/// RTC wall clock in microseconds: it keeps running in deep sleep and is never adjusted.
int64_t rtcNowUs() {
    timeval tv;
    gettimeofday(&tv, nullptr);
    return static_cast<int64_t>(tv.tv_sec) * 1000000 + tv.tv_usec;
}

/// Move the pulses counted by the ISR into the retained counter and save the state.
void commitState() {
    g_state.rain.pulses += g_rain.take();
    logic::saveRetained(g_block, g_state);
}

/// Start or restart the task watchdog on the whole cycle: it is deliberately never fed.
void startWatchdog(uint32_t timeout_ms) {
    esp_task_wdt_config_t cfg = {};
    cfg.timeout_ms = timeout_ms;
    cfg.idle_core_mask = 0;
    cfg.trigger_panic = true;
    if (esp_task_wdt_reconfigure(&cfg) == ESP_ERR_INVALID_STATE) {
        esp_task_wdt_init(&cfg);
    }
    esp_task_wdt_add(nullptr);
}

int64_t beforeCycleDeadline(int64_t t) {
    return t < g_cycle_deadline_us ? t : g_cycle_deadline_us;
}

bool cycleExpired() {
    return esp_timer_get_time() >= g_cycle_deadline_us;
}

/**
 * @brief Run one phase, unless it is being skipped or the cycle is out of time.
 *
 * The phase is recorded in RTC memory before it starts: if it blocks the station, the next boot knows
 * the culprit. A phase that ends after the software deadline counts as a fault too.
 * @return true if it ran and did not exceed the deadline.
 */
template <typename Body>
bool runPhase(Phase p, Body body) {
    if (digitalRead(pins::BTN_RESET) == HIGH) {
        g_button_served = false;  // released: a new press may be served
    }
    if (cycleExpired() || !g_state.faults.canRun(p)) {
        return false;
    }
    g_state.faults.enter(p);
    commitState();
    body();
    const bool in_time = !cycleExpired();
    if (in_time) {
        g_state.faults.leave();
    } else {
        LOG("cycle deadline missed in phase %d\n", static_cast<int>(p));
        g_state.faults.fault();
    }
    commitState();
    return in_time;
}

drivers::LoRaParams radioParams(const logic::Config &c) {
    return {c.frequency_mhz, c.bandwidth_khz, c.spreading_factor, c.coding_rate,
            c.sync_word,     c.preamble,      c.tx_power_dbm};
}

/**
 * @brief Before every sleep: the radio must be in sleep mode (standby draws 1.6 mA).
 *
 * The flag is cleared before each use of the radio and set only when the chip confirms the mode, so
 * a reset at any moment leads here again. RadioLib is not involved: it may be what blocked.
 */
void restRadio() {
    if (g_state.radio_asleep == 0) {
        runPhase(Phase::RadioRest, [] {
            g_radio.initPins();
            g_state.radio_asleep = g_radio.forceSleep() ? 1 : 0;
        });
    }
}

/// Close I2C and switch the sensors off, whatever happened before.
void railOff() {
    if (g_rail.busOpen()) {
        g_state.faults.enter(Phase::Bus);  // never skipped: an open bus must be closed
        commitState();
        g_rail.off();
        g_state.faults.leave();
    } else {
        g_rail.off();
    }
}

/// Park ANEMO according to the configured pull-up (jumper JP4).
void applyAnemoPullUp() {
    g_anemo.setPullUp(g_state.config.anemo_pullup_external != 0 ? drivers::PullUp::External
                                                                : drivers::PullUp::Internal);
}

/// @return true if the button is kept pressed for kResetHoldUs.
bool buttonHeld() {
    const int64_t start = esp_timer_get_time();
    logic::HoldDetector hold(start, kResetHoldUs);
    while (true) {
        const bool low = digitalRead(pins::BTN_RESET) == LOW;
        const int64_t now = esp_timer_get_time();
        const logic::HoldDetector::State s = hold.update(low, now);
        if (s != logic::HoldDetector::State::Pressed) {
            return s == logic::HoldDetector::State::Held;
        }
        // While pressed the pin wakes the CPU on release; then the level is polled for bounces.
        if (low) {
            g_sleeper.sleepOnce(start + kResetHoldUs, pins::BTN_RESET);
        } else {
            g_sleeper.sleepOnce(now + 10000);
        }
    }
}

/// Write the defaults asked with the button; until it succeeds it is tried again in later cycles.
void writePendingConfig() {
    bool saved = false;
    const bool ran = runPhase(Phase::Config, [&] {
        logic::Config written;
        saved = drivers::restoreDefaultConfig(written);
        LOG("defaults written to file: %d\n", saved);
    });
    if (saved) {
        g_state.config_write_pending = 0;
    } else if (ran) {  // failed without a hang: same growing pause
        g_state.faults.enter(Phase::Config);
        g_state.faults.fault();
    }
    commitState();
}

/// Serve a long press: restore the default configuration and send a frame at once.
void serveButton() {
    g_button_served = true;
    if (!buttonHeld()) {
        return;
    }
    // The user asked for the defaults: they are valid even if the file cannot be written.
    g_state.config = logic::Config{};
    g_state.config_valid = 1;
    g_state.config_pending = 0;
    g_state.next_cycle_us = 0;  // cycle due now: visible confirmation on the gateway
    g_state.sleep_limit_s = logic::effectivePeriodS(g_state.config);
    applyAnemoPullUp();
    // Reading may be paused because the file is bad: exactly what the user wants to repair now.
    g_state.config_write_pending = 1;
    g_state.faults.forgive(Phase::Config);
    writePendingConfig();
}

/// End of every path: schedule the wake-up sources and enter deep sleep.
[[noreturn]] void enterDeepSleep() {
    g_cycle_deadline_us = INT64_MAX;  // what follows must run even after a missed deadline
    railOff();
    restRadio();
    g_radio.holdForDeepSleep();
    g_rail.holdOff();

    // Pressed during the cycle and still pressed: decide before sleeping.
    if (digitalRead(pins::BTN_RESET) == LOW && !g_button_served) {
        serveButton();
    }

    // Let the current rain pulse finish, so that EXT1 does not count it again.
    const int64_t limit = esp_timer_get_time() + kRainReleaseUs;
    while (!g_rain.released() && esp_timer_get_time() < limit) {
        const int64_t step = esp_timer_get_time() + 10000;
        g_sleeper.sleepOnce(step < limit ? step : limit);
    }
    // From here a new closure is left to EXT1 (level-triggered), which counts it at boot.
    g_sleeper.remove(&g_rain);
    g_rain.end();
    const bool rain_counted = g_rain.lowCounted();
    const bool button_low = digitalRead(pins::BTN_RESET) == LOW;
    const logic::WakePlan plan = logic::planWake(
        g_rain.isLow(), rain_counted, button_low,
        g_state.rain.wakeAllowed(logic::rainWakeLimit(g_state.sleep_limit_s, g_state.config.rain_mm_per_pulse)));
    g_state.rain_low_at_sleep = plan.rain_low_at_sleep ? 1 : 0;
    g_state.button_low_at_sleep = plan.button_low_at_sleep ? 1 : 0;
    if (g_cycle_ran) {
        g_state.faults.cycleEnd();
    }
    commitState();

    // ANEMO is never a deep-sleep wake-up source (D-020).
    uint64_t mask = 0;
    mask |= plan.rain_enabled ? 1ULL << pins::RAIN : 0;
    mask |= plan.button_enabled ? 1ULL << pins::BTN_RESET : 0;
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    if (mask != 0) {
        esp_sleep_enable_ext1_wakeup_io(mask, ESP_EXT1_WAKEUP_ANY_LOW);
    }
    if (plan.rain_release_enabled) {  // the ESP32-C6 has one level selection per pin
        esp_sleep_enable_ext1_wakeup_io(1ULL << pins::RAIN, ESP_EXT1_WAKEUP_ANY_HIGH);
    }
    const int64_t sleep_us = logic::residualSleepUs(g_state.next_cycle_us, rtcNowUs(), g_state.sleep_limit_s);
    esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(sleep_us));
    LOG("sleep %ld ms, wake mask 0x%lx, rain pending %lu\n", static_cast<long>(sleep_us / 1000),
        static_cast<unsigned long>(mask), static_cast<unsigned long>(g_state.rain_pending + g_state.rain.pulses));
#if CORE_DEBUG_LEVEL > 0
    Serial.flush();
#endif
    esp_deep_sleep_start();
}

struct WindResult {
    float mean_mps;
    float gust_mps;
    bool dir_ok;
    float dir_deg;
};

/// Sample speed and direction in light sleep; the CPU wakes only for edges and vane readings.
WindResult sampleWind(const logic::Config &c, bool bus_ok) {
    WindResult w = {};
    logic::DirectionAverager dir;
    g_anemo.begin();  // switches the internal pull-up on
    g_sleeper.add(&g_anemo);
    const int64_t start = esp_timer_get_time();
    int64_t end = start + static_cast<int64_t>(c.wind_window_ms) * 1000;
    end = beforeCycleDeadline(end);
    int64_t next_vane = bus_ok ? start : end;
    for (int64_t now = start; now < end; now = esp_timer_get_time()) {
        if (now >= next_vane) {
            float deg = 0.0f;
            if (drivers::readAs5600(deg)) {
                dir.add(deg);
                next_vane += kVaneIntervalUs;
            } else {
                next_vane = end;  // missing vane: do not keep trying
            }
        }
        g_sleeper.sleepOnce(next_vane < end ? next_vane : end);
    }
    g_sleeper.remove(&g_anemo);
    g_anemo.end();  // pull-up off, pull-down on
    const uint32_t elapsed_ms = static_cast<uint32_t>((esp_timer_get_time() - start) / 1000);
    w.mean_mps = logic::windSpeedMps(g_anemo.take(), elapsed_ms, c.wind_mps_per_hz);
    w.gust_mps = logic::windGustMps(g_wind_log, g_anemo.logged(), w.mean_mps, c.wind_mps_per_hz);
    float raw = 0.0f;
    w.dir_ok = dir.mean(raw);
    if (w.dir_ok) {
        w.dir_deg = logic::windDirectionDeg(raw, c.north_offset_deg);
        if (c.wind_dir_invert != 0) {
            w.dir_deg = logic::windDirectionDeg(-w.dir_deg, 0.0f);
        }
    }
    return w;
}

/// Fill the electrical fields from one INA3221 reading.
void setPower(protocol::Telemetry &t, const drivers::Ina3221Reading &ina, float shunt_mohm) {
    // Spec 01: CH1 load, CH2 battery, CH3 panel.
    // Below 1 V a channel is not wired: with a flat cell the station would be off.
    const float volts = logic::ina3221BusVolts(ina.bus[1]);
    const bool battery_ok = volts > 1.0f;
    const bool load_ok = logic::ina3221BusVolts(ina.bus[0]) > 1.0f;
    const float charge_ma = logic::ina3221CurrentMa(ina.shunt[1], shunt_mohm);
    const float load_ma = logic::ina3221CurrentMa(ina.shunt[0], shunt_mohm);
    if (battery_ok) {
        t.vbat.set(volts);
        t.soc.set(logic::batterySoc(volts));
    }
    if (load_ok) {
        t.iload.set(load_ma);
    }
    float net_ma = 0.0f;
    if (logic::batteryCurrentMa(battery_ok, charge_ma, load_ok, load_ma, net_ma)) {
        t.ibat.set(net_ma);
    }
    t.ipan.set(logic::ina3221CurrentMa(ina.shunt[2], shunt_mohm));
}

/**
 * @brief Read every sensor into the frame; missing ones are left out.
 * @return false if the battery is too low to go on.
 */
bool measure(protocol::Telemetry &t) {
    const logic::Config &c = g_state.config;
    g_rail.on();
    g_sleeper.sleepUntil(esp_timer_get_time() + drivers::kRailSettleUs);
    bool bus_ok = false;
    runPhase(Phase::Bus, [&] { bus_ok = g_rail.beginBus(); });

    bool ina_ok = false;
    if (bus_ok) {
        runPhase(Phase::Ina, [&] { ina_ok = drivers::startIna3221(); });
        logic::Bme280Values bme;  // about 15 ms: the INA3221 averages meanwhile
        runPhase(Phase::Bme, [&] { drivers::readBme280(bme); });
        if (bme.t_ok) t.t.set(bme.t);
        if (bme.rh_ok) t.rh.set(bme.rh);
        if (bme.p_ok) t.p.set(bme.p);
    }
    if (ina_ok) {
        runPhase(Phase::Ina, [&] {
            drivers::Ina3221Reading ina;
            if (drivers::readIna3221(ina)) {
                setPower(t, ina, c.shunt_mohm);
            }
        });
    }
    if (logic::batteryBlocksCycle(t.vbat.present, t.vbat.value, g_state.battery_was_low, g_state.blind_low_cycles)) {
        return false;
    }
    runPhase(Phase::Soil, [&] {
        float soil = 0.0f;
        const int raw = drivers::readSoilRaw(pins::SOIL_ADC);
        LOG("bus %d, soil raw %d, vbat %.2f\n", bus_ok, raw, static_cast<double>(t.vbat.value));
        if (logic::soilPercent(raw, c.soil_raw_dry, c.soil_raw_wet, c.soil_raw_min, soil)) {
            t.soil.set(soil);
        }
    });
    runPhase(Phase::Wind, [&] {
        const WindResult w = sampleWind(c, bus_ok);
        t.ws.set(w.mean_mps);
        t.wg.set(w.gust_mps);
        if (w.dir_ok) {
            t.wd.set(w.dir_deg);
        }
    });
    railOff();
    return true;
}

/// Listen until the valid ACK arrives or the window closes; other packets are ignored.
bool waitAck(uint32_t seq) {
    const int64_t deadline =
        beforeCycleDeadline(esp_timer_get_time() + static_cast<int64_t>(g_state.config.ack_window_ms) * 1000);
    if (!g_radio.startReceive()) {
        return false;
    }
    uint8_t buf[255];
    // receive() reports an event even at the deadline: only this check ends the loop if the IRQ
    // register always reads as set.
    while (esp_timer_get_time() < deadline) {
        const int n = g_radio.receive(buf, sizeof(buf), deadline);
        if (n == 0) {
            return false;
        }
        if (n > 0 && protocol::isAckFor(reinterpret_cast<const char *>(buf), static_cast<size_t>(n),
                                        g_state.config.id, seq)) {
            return true;
        }
    }
    return false;
}

/// Send the frame, once more with the same seq if no ACK arrives (but not after several cycles
/// without any ACK, when the gateway is probably off). @return true if confirmed.
bool deliver(const char *frame, size_t len, uint32_t seq) {
    const logic::Config &c = g_state.config;
    const float air_ms = logic::loraAirtimeMs(len, c.spreading_factor, c.bandwidth_khz, c.coding_rate, c.preamble);
    const uint32_t timeout_ms = logic::txTimeoutMs(air_ms);
    const int attempts = logic::transmissionsAllowed(g_state.cycles_without_ack);
    for (int attempt = 0; attempt < attempts && !cycleExpired(); ++attempt) {
        if (attempt > 0) {
            g_sleeper.sleepUntil(esp_timer_get_time() + esp_random() % kRetryJitterUs);
        }
        const bool sent = g_radio.transmit(reinterpret_cast<const uint8_t *>(frame), len, timeout_ms);
        const bool acked = sent && waitAck(seq);
        LOG("tx %d/%d: sent %d, ack %d, radio %d\n", attempt + 1, attempts, sent, acked,
            g_radio.lastError());
        if (acked) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Read config.ini if it has not been read since the last manual reset or power-on.
 * @return true if the settings in use are valid: from the file, legitimate defaults (no file, or
 *         restored with the button), or the last good ones.
 */
bool ensureConfig() {
    if (g_state.config_write_pending != 0) {
        writePendingConfig();
    }
    if (g_state.config_pending != 0) {
        drivers::LoadResult result = drivers::LoadResult::Error;
        logic::Config loaded;
        const bool ran = runPhase(Phase::Config, [&] {
            logic::ConfigReport rep;
            result = drivers::loadConfig(loaded, rep);
            LOG("config result %d: %u ok, %u rejected (first line %u), %u unknown\n", static_cast<int>(result),
                rep.accepted, rep.rejected, rep.first_bad_line, rep.unknown);
        });
        if (result != drivers::LoadResult::Error) {
            g_state.config = loaded;
            g_state.config_valid = 1;
            g_state.config_pending = 0;
            applyAnemoPullUp();
        } else if (ran) {  // an error without a hang: same growing pause
            g_state.faults.enter(Phase::Config);
            g_state.faults.fault();
        }
        commitState();
    }
    return g_state.config_valid != 0;
}

/// Measure, send, wait for the ACK.
void runCycle(bool rain_known) {
    protocol::Telemetry t;
    if (!measure(t)) {
        LOG("low battery: no transmission, sleeping 1 h\n");
        g_state.sleep_limit_s = logic::kLowBatterySleepS;
        g_state.next_cycle_us = rtcNowUs() + static_cast<int64_t>(logic::kLowBatterySleepS) * 1000000;
        return;
    }

    snprintf(t.id, sizeof(t.id), "%s", g_state.config.id);
    snprintf(t.fw, sizeof(t.fw), "%s", FW_VERSION);
    g_state.seq = logic::nextSeq(g_state.seq);
    t.seq = g_state.seq;
    // Only closed periods: pulses of this cycle belong to the next frame.
    const float rk = g_state.config.rain_mm_per_pulse;
    logic::RainReport rain = logic::makeRainReport(g_state.rain_pending, g_state.rain_count, rk);
    t.rc.set(rain.rc);
    t.rk.set(rk);
    if (rain_known) {
        t.rain.set(rain.mm);
    } else {
        rain.pulses = 0;  // "rain" is omitted: whatever is pending must be sent again
    }

    char frame[protocol::kMaxPayloadBytes + 1];
    const size_t len = protocol::encodeTelemetry(t, frame, sizeof(frame));
    LOG("%s\n", frame);
    if (len == 0) {
        return;
    }
    runPhase(Phase::Radio, [&] {
        g_state.radio_asleep = 0;
        commitState();
        if (!g_radio.begin(radioParams(g_state.config))) {
            LOG("radio error %d\n", g_radio.lastError());
            return;
        }
        if (deliver(frame, len, t.seq)) {
            g_state.rain_pending = logic::rainPendingAfterAck(g_state.rain_pending, rain.pulses);
            g_state.cycles_without_ack = 0;
        } else if (g_state.cycles_without_ack < UINT8_MAX) {
            ++g_state.cycles_without_ack;
        }
    });
}

/// Close the rain period, run whatever can run and schedule the next cycle.
void startCycle(int64_t now) {
    const uint32_t limit = logic::rainWakeLimit(g_state.sleep_limit_s, g_state.config.rain_mm_per_pulse);
    uint32_t confirmed = 0;
    g_state.rain.pulses += g_rain.take();
    const bool rain_known = g_state.rain.close(limit, confirmed);
    g_state.rain_pending += confirmed;
    g_state.rain_count = static_cast<uint16_t>(g_state.rain_count + confirmed);

    g_state.faults.cycleStart();
    g_cycle_ran = true;
    commitState();
    const bool config_ok = ensureConfig();

    const uint32_t period_s = logic::effectivePeriodS(g_state.config);
    const uint32_t deadline_ms = logic::cycleDeadlineMs(g_state.config);
    startWatchdog(deadline_ms + kWatchdogMarginMs);
    g_cycle_deadline_us = esp_timer_get_time() + static_cast<int64_t>(deadline_ms) * 1000;
    g_state.next_cycle_us = logic::nextDeadline(g_state.next_cycle_us, now, period_s);
    g_state.sleep_limit_s = period_s;
    commitState();
    if (config_ok) {
        runCycle(rain_known);
    } else {
        LOG("configuration unknown: no transmission\n");
    }
}

/// Reset caused by a fault: skip the cycle and sleep, so that a fault cannot loop.
bool isFaultReset(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_PANIC:
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:
        case ESP_RST_BROWNOUT:
        case ESP_RST_CPU_LOCKUP:
        case ESP_RST_PWR_GLITCH:
            return true;
        default:
            return false;
    }
}

}  // namespace

/// Runs at every wake-up and always ends in deep sleep.
void setup() {
    // Before anything else: GPIO6 (SDA) has its pull-up on after reset (datasheet table 2-1, note 5)
    // and would feed 3V3_SW through the protection diodes.
    g_rail.init();
    startWatchdog(kBootWatchdogMs);

    // Wake-up information: it is cleared by the next (light) sleep.
    const esp_reset_reason_t reason = esp_reset_reason();
    const bool from_deep_sleep = reason == ESP_RST_DEEPSLEEP;
    const uint32_t causes = from_deep_sleep ? esp_sleep_get_wakeup_causes() : 0;
    // esp_sleep_get_ext1_wakeup_status() returns 0 when the timer fired at the same time: read
    // the register. On the ESP32-C6 the LP GPIO number equals the GPIO number (0-7).
    const uint32_t ext1 = (causes & (1U << ESP_SLEEP_WAKEUP_EXT1)) != 0 ? rtc_hal_ext1_get_wakeup_status() : 0;

    const bool retained_ok = logic::loadRetained(g_block, g_state);
    const uint32_t interrupted_pulses = g_rain_mirror.recover();
    if (retained_ok) {
        g_state.rain.pulses += interrupted_pulses;  // counted before a watchdog reset
    } else {
        // A random start tells the gateway that the counter restarted, see RainTracker.
        g_state.rain_count = static_cast<uint16_t>(esp_random());
    }
    const bool faulty = isFaultReset(reason);
    if (faulty) {
        const Phase culprit = g_state.faults.current();
        g_state.faults.fault();
        const uint8_t level = g_state.faults.level(culprit);
        const uint32_t period_s = logic::effectivePeriodS(g_state.config);
        g_state.sleep_limit_s = logic::faultSleepS(level, period_s);
        g_state.next_cycle_us = logic::nextDeadline(0, rtcNowUs(), g_state.sleep_limit_s);
        logic::saveRetained(g_block, g_state);
        if (culprit == Phase::Boot && level >= kBareSleepLevel) {
            // The common code itself keeps failing: touch nothing but the radio, try again in a while.
            restRadio();
            esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(g_state.sleep_limit_s) * 1000000);
            esp_deep_sleep_start();
        }
    }

#if CORE_DEBUG_LEVEL == 0
    drivers::disableUart0();
#endif
    g_radio.initPins();
    // Parked at every boot, so every path to deep sleep (rain, low battery, fault, or a watchdog
    // reset in the middle of the wind window) finds it so; sampleWind() parks it again.
    applyAnemoPullUp();
    g_rain.setMirror(&g_rain_mirror);
    g_rain.begin();
    g_sleeper.add(&g_rain);
    const bool rain_wake = (ext1 & (1U << pins::RAIN)) != 0;
    if (from_deep_sleep && retained_ok) {
        g_state.rain.pulses += logic::rainPulsesAtBoot(rain_wake, g_rain.lowCounted(), g_state.rain_low_at_sleep != 0);
        g_state.rain.wakes += rain_wake ? 1 : 0;
    }
    gpio_hold_dis(static_cast<gpio_num_t>(pins::BTN_RESET));
    pinMode(pins::BTN_RESET, INPUT);

#if CORE_DEBUG_LEVEL > 0
    Serial.begin(115200);
#endif
    LOG("\nstation fw %s, reset %d, causes 0x%lx, ext1 0x%lx, retained %d\n", FW_VERSION, static_cast<int>(reason),
        static_cast<unsigned long>(causes), static_cast<unsigned long>(ext1), retained_ok);

    if (!from_deep_sleep && !faulty) {  // power-on, reset button of the board, new firmware
        g_state.config_pending = 1;
        g_state.config_write_pending = 0;  // a new file may just have been loaded
        g_state.faults = logic::FaultGuard{};  // someone is working on it: try everything again
        g_state.radio_asleep = 0;
        g_state.next_cycle_us = 0;
    }
    commitState();

    const bool button_wake = (ext1 & (1U << pins::BTN_RESET)) != 0;
    const bool new_press = logic::isNewPress(button_wake, digitalRead(pins::BTN_RESET) == LOW,
                                             g_state.button_low_at_sleep != 0);
    g_button_served = !new_press;
    if (faulty) {  // no cycle: a fault cannot loop
        enterDeepSleep();
    }
    if (new_press) {
        serveButton();
    }
    const int64_t now = rtcNowUs();
    if (logic::isCycleDue(now, g_state.next_cycle_us, g_state.sleep_limit_s)) {
        startCycle(now);
    }
    enterDeepSleep();
}

/// Never reached: setup() always ends in deep sleep.
void loop() {}
