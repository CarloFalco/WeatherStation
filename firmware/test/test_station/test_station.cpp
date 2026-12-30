/**
 * @file test_station.cpp
 * @brief station/main.cpp and lib/drivers, unchanged, on the simulated board of test/sim: normal
 *        cycle, faults of every peripheral, watchdog recovery, rain and button.
 */
#include <sys/time.h>
#include <unity.h>

#include <initializer_list>
#include <new>

#include "sim_impl.h"

#define gettimeofday sim_gettimeofday
#include "../../station/main.cpp"
#undef gettimeofday

static constexpr int64_t kMs = 1000;
static constexpr int64_t kSec = 1000000;

enum class End { DeepSleep, Watchdog, Brownout };

/// Bosch example calibration (BMP280 datasheet) with typical humidity words.
static void setBme280(sim::I2cDevice &d) {
    const int16_t w[] = {27504, 26435, -1000, static_cast<int16_t>(36477), -10685, 3024, 2855, 140, -7, 15500, -14600, 6000};
    for (int i = 0; i < 12; ++i) {
        d.regs[0x88 + 2 * i] = static_cast<uint8_t>(w[i] & 0xFF);
        d.regs[0x89 + 2 * i] = static_cast<uint8_t>((w[i] >> 8) & 0xFF);
    }
    d.regs[0xD0] = 0x60;
    d.regs[0xA1] = 75;
    const uint8_t h[] = {0x63, 0x01, 0, 0x15, 0x04, 0, 30};  // H2 = 355, H3 = 0, H4 = 340, H5 = 0, H6 = 30
    for (int i = 0; i < 7; ++i) d.regs[0xE1 + i] = h[i];
    const uint32_t p = 415148, t = 519888, rh = 30000;
    const uint8_t data[] = {uint8_t(p >> 12), uint8_t(p >> 4), uint8_t(p << 4), uint8_t(t >> 12), uint8_t(t >> 4),
                            uint8_t(t << 4), uint8_t(rh >> 8), uint8_t(rh)};
    for (int i = 0; i < 8; ++i) d.regs[0xF7 + i] = data[i];
}

static void setIna(int reg, int value) {
    board.i2c[0x40].regs[0x1000 + 2 * reg] = static_cast<uint8_t>((value >> 8) & 0xFF);
    board.i2c[0x40].regs[0x1001 + 2 * reg] = static_cast<uint8_t>(value & 0xFF);
}

static void setBattery(float volts) { setIna(4, static_cast<int>(volts / 0.008f) * 8); }

/// Fresh board after a power-on, everything working.
static void powerOn() {
    board = sim::Board{};
    memset(&g_block, 0xA5, sizeof(g_block));
    memset(&g_rain_mirror, 0x5A, sizeof(g_rain_mirror));
    board.reset_reason = ESP_RST_POWERON;
    board.pin[pins::RAIN].level = board.pin[pins::BTN_RESET].level = board.pin[pins::ANEMO].level = true;
    setBme280(board.i2c[0x76]);
    board.i2c[0x36].regs[0x0B] = 0x20;  // magnet detected
    board.i2c[0x36].regs[0x0C] = 0x04;  // 1024 = 90 degrees
    setIna(0xFE, 0x5449);
    setIna(0x0F, 1);
    setIna(2, 500 * 8);  // CH1: 4 V
    setBattery(3.98f);
    setIna(1, 12 * 8);   // CH1: 4.8 mA to the load
    setIna(3, -12 * 8);  // CH2: the same from the battery
    setIna(5, 0);        // CH3: charger off
    setIna(6, 500 * 8);
}

/// Run setup() once with the globals as after a reset. Time awake is measured from the reset.
static End boot() {
    new (&g_sleeper) drivers::LightSleeper();
    new (&g_rail) drivers::SensorRail(pins::SENS_EN, pins::I2C_SDA, pins::I2C_SCL);
    new (&g_rain) drivers::PulseInput(pins::RAIN, logic::kRainLockoutUs, drivers::PullUp::External);
    new (&g_anemo) drivers::PulseInput(pins::ANEMO, logic::kAnemoLockoutUs, drivers::PullUp::Internal, true,
                                       g_wind_log, kWindLogSize);
    g_state = logic::RetainedData{};
    g_cycle_deadline_us = INT64_MAX;
    g_button_served = false;
    g_cycle_ran = false;
    for (auto &p : board.pin) {
        p.isr = nullptr;
        p.intr_enabled = p.wake_enabled = false;
    }
    // A reset releases the outputs: the external pull resistors take over (spec 01).
    board.pin[pins::SENS_EN].level = false;
    board.pin[pins::LORA_NSS].level = true;
    board.bus_open = false;
    board.receiving = false;
    board.boot_us = board.now_us;
    board.watchdog_us = -1;
    board.awake_us = 0;
    sim::setDio0(false);
    End end = End::DeepSleep;
    try {
        setup();
    } catch (const sim::DeepSleep &) {
    } catch (const sim::WatchdogReset &) {
        end = End::Watchdog;
        board.reset_reason = ESP_RST_TASK_WDT;
    } catch (const sim::Brownout &) {
        end = End::Brownout;
        board.reset_reason = ESP_RST_BROWNOUT;
    }
    board.watchdog_us = -1;
    return end;
}

static int64_t elapsed() { return board.now_us - board.boot_us; }

/// Deep sleep until the timer or an EXT1 level; prepares the wake-up information.
static void sleepUntilWake() {
    const auto ext1 = [] {
        uint32_t s = 0;
        for (int i = 0; i < 8; ++i) {
            const bool level = board.pin[i].level;
            if (((level ? board.ext1_high : board.ext1_low) >> i) & 1) s |= 1u << i;
        }
        return s;
    };
    const int64_t alarm = board.now_us + static_cast<int64_t>(board.timer_us);
    if (ext1() == 0) {
        sim::runUntil(alarm, [&] { return ext1() != 0; });
    }
    board.ext1_status = ext1();
    board.wake_causes = (board.ext1_status != 0 ? 1u << ESP_SLEEP_WAKEUP_EXT1 : 0) |
                        (board.now_us >= alarm ? 1u << ESP_SLEEP_WAKEUP_TIMER : 0);
    board.reset_reason = ESP_RST_DEEPSLEEP;
}

/// One whole cycle: wake up, run, check that it ended by itself before the software deadline.
static void cycle(int64_t limit_us = 16 * kSec) {
    const End end = boot();
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(End::DeepSleep), static_cast<int>(end), "watchdog fired");
    TEST_ASSERT_LESS_THAN_INT64_MESSAGE(limit_us, elapsed(), "cycle too long");
    TEST_ASSERT_FALSE_MESSAGE(board.pin[pins::SENS_EN].level, "sensor rail left on");
    TEST_ASSERT_FALSE_MESSAGE(board.bus_open, "I2C left open");
    TEST_ASSERT_TRUE_MESSAGE(board.radio_asleep || !board.radio_present, "radio left in standby (1.6 mA)");
}

static protocol::Telemetry lastFrame() {
    protocol::Telemetry t;
    TEST_ASSERT_FALSE(board.sent.empty());
    const std::string &s = board.sent.back();
    TEST_ASSERT_EQUAL_STRING("ok", protocol::errorName(protocol::decodeTelemetry(s.data(), s.size(), t)));
    return t;
}

static logic::RetainedData retained() {
    logic::RetainedData d;
    TEST_ASSERT_TRUE(logic::loadRetained(g_block, d));
    return d;
}

static void rainPulse(int64_t delay_us) {
    sim::pinAt(delay_us, pins::RAIN, false);
    sim::pinAt(delay_us + 100 * kMs, pins::RAIN, true);
}

void setUp() { powerOn(); }
void tearDown() {}

// ---- Normal operation -----------------------------------------------------------------------

void test_normal_cycle() {
    for (int i = 0; i < 30; ++i) {  // 10 Hz during the wind window
        sim::pinAt(200 * kMs + i * 100 * kMs, pins::ANEMO, false);
        sim::pinAt(240 * kMs + i * 100 * kMs, pins::ANEMO, true);
    }
    cycle(6 * kSec);
    TEST_ASSERT_EQUAL(1, board.sent.size());
    const protocol::Telemetry t = lastFrame();
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 25.08f, t.t.value);
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 1006.53f, t.p.value);
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 45.37f, t.rh.value);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 6.67f, t.ws.value);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 90.0f, t.wd.value);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 3.98f, t.vbat.value);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, -5.0f, t.ibat.value);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 5.0f, t.iload.value);
    TEST_ASSERT_TRUE(t.ipan.present);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, t.ipan.value);
    TEST_ASSERT_EQUAL_FLOAT(62.0f, t.vp.value);
    TEST_ASSERT_FALSE(board.pin[pins::VPAN_ADC].pull_up || board.pin[pins::VPAN_ADC].pull_down);
    TEST_ASSERT_FALSE(board.pin[pins::VPAN_ADC].output);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 50.0f, t.soil.value);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.4743f, t.rk.value);
    TEST_ASSERT_TRUE(board.radio_asleep);
    TEST_ASSERT_TRUE(board.pin[pins::ANEMO].pull_down);
    TEST_ASSERT_FALSE(board.pin[pins::ANEMO].pull_up);
    // CPU time: boot excluded, light sleep during wind and radio.
    TEST_ASSERT_LESS_THAN_INT64(300 * kMs, board.awake_us);
}

void test_period_is_fixed() {
    int64_t start = 0;
    for (int i = 0; i < 20; ++i) {
        cycle();
        if (i == 0) start = board.boot_us;
        sleepUntilWake();
        TEST_ASSERT_INT64_WITHIN(1000, start + (i + 1) * 600 * kSec, board.now_us);
    }
    TEST_ASSERT_EQUAL(20, board.sent.size());
    TEST_ASSERT_EQUAL_UINT32(20, lastFrame().seq);
}

/// Charging by day: signs from the registers to the frame.
void test_charging() {
    setIna(5, -1000 * 8);  // 400 mA from the charger into POW
    setIna(3, 988 * 8);    // 395 mA into the battery
    cycle(6 * kSec);
    const protocol::Telemetry t = lastFrame();
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 400.0f, t.ipan.value);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 395.0f, t.ibat.value);
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 5.0f, t.iload.value);
}

void test_panel_voltage_out_of_range_is_omitted() {
    board.panel_v = 0.0f;
    cycle();
    TEST_ASSERT_TRUE(lastFrame().vp.present);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, lastFrame().vp.value);
    board.panel_v = 40.0f;
    sleepUntilWake();
    cycle();
    TEST_ASSERT_FALSE(lastFrame().vp.present);
}

/// R1: a failed conversion is not a panel at night, nor a dry soil.
void test_adc_faults_omit_the_fields() {
    for (int fault = 0; fault < 3; ++fault) {
        powerOn();
        board.adc_init_fails = fault == 0;
        board.adc_read_fails = fault == 1;
        board.adc_uncalibrated = fault == 2;
        cycle();
        TEST_ASSERT_FALSE(lastFrame().vp.present);
        TEST_ASSERT_EQUAL(fault == 2, lastFrame().soil.present);  // needs no calibration
        TEST_ASSERT_TRUE(lastFrame().vbat.present);
    }
}

void test_low_battery() {
    setBattery(3.2f);
    cycle(1 * kSec);
    TEST_ASSERT_EQUAL(0, board.sent.size());
    TEST_ASSERT_TRUE(board.radio_asleep);
    TEST_ASSERT_UINT64_WITHIN(5 * kSec, 3600 * kSec, board.timer_us);
}

// ---- Sensor faults --------------------------------------------------------------------------

/// B1: the sensor answers a few transactions, then never again.
void test_bme280_goes_silent_at_any_point() {
    for (int n = 0; n <= 20; ++n) {
        powerOn();
        board.i2c[0x76].mute_after = n;
        cycle(7 * kSec);
        const protocol::Telemetry t = lastFrame();
        TEST_ASSERT_FALSE(t.t.present || t.p.present || t.rh.present);
        TEST_ASSERT_TRUE(t.vbat.present && t.ws.present && t.wd.present);
        if (n > 12) break;  // the whole measurement takes 13 transactions or more
    }
}

void test_bme280_status_bits_never_clear() {
    for (const uint8_t bits : {0x01, 0x08, 0xFF}) {
        powerOn();
        board.i2c[0x76].regs[0xF3] = bits;
        cycle(7 * kSec);
        TEST_ASSERT_FALSE(lastFrame().t.present);
    }
}

void test_i2c_bus_stuck() {
    board.bus_stuck = true;
    cycle(8 * kSec);
    const protocol::Telemetry t = lastFrame();
    TEST_ASSERT_FALSE(t.t.present || t.vbat.present || t.wd.present);
    TEST_ASSERT_TRUE(t.ws.present && t.soil.present && t.rain.present);
}

void test_bus_gets_stuck_during_the_cycle() {
    for (int ms = 50; ms < 3500; ms += 97) {
        powerOn();
        board.events.emplace(ms * kMs, [] { board.bus_stuck = true; });
        cycle(8 * kSec);
        TEST_ASSERT_EQUAL(1, board.sent.size());
    }
}

void test_all_sensors_missing() {
    for (auto &d : board.i2c) d.second.present = false;
    board.soil_raw = 0;
    cycle(7 * kSec);
    const protocol::Telemetry t = lastFrame();
    TEST_ASSERT_FALSE(t.t.present || t.vbat.present || t.wd.present || t.soil.present || t.ibat.present);
}

// ---- Radio faults ---------------------------------------------------------------------------

/// B2 and M4: with DIO0 stuck the ACK window still closes, and the link works through the IRQ register.
void test_dio0_stuck() {
    for (const sim::Dio0 fault : {sim::Dio0::StuckHigh, sim::Dio0::StuckLow}) {
        powerOn();
        board.dio0 = fault;
        cycle(7 * kSec);
        TEST_ASSERT_EQUAL(1, board.sent.size());  // delivered at the first attempt
        TEST_ASSERT_EQUAL_UINT8(0, retained().cycles_without_ack);
        sleepUntilWake();
        board.acks = false;
        cycle(8 * kSec);
        TEST_ASSERT_EQUAL(3, board.sent.size());
        TEST_ASSERT_EQUAL_UINT8(1, retained().cycles_without_ack);
        TEST_ASSERT_LESS_THAN_INT64(400 * kMs, board.awake_us);  // no busy waiting
    }
}

void test_dio0_gets_stuck_at_any_time() {
    for (int ms = 0; ms < 5000; ms += 53) {
        powerOn();
        board.acks = (ms / 53) % 2 == 0;
        board.events.emplace(ms * kMs, [ms] {
            board.dio0 = ms % 2 == 0 ? sim::Dio0::StuckHigh : sim::Dio0::StuckLow;
            sim::setDio0(true);
        });
        cycle(8 * kSec);
    }
}

void test_radio_missing() {
    board.radio_present = false;
    rainPulse(500 * kMs);
    cycle(6 * kSec);
    TEST_ASSERT_EQUAL(0, board.sent.size());
    TEST_ASSERT_EQUAL_UINT32(1, retained().rain.pulses);
    sleepUntilWake();
    cycle(6 * kSec);
    TEST_ASSERT_EQUAL_UINT32(1, retained().rain_pending);
}

/// D-033: the retry stops after 3 cycles without ACK and comes back after the first ACK.
void test_gateway_off_and_back() {
    board.acks = false;
    const size_t expected[] = {2, 4, 6, 7, 8};
    for (const size_t n : expected) {
        cycle(8 * kSec);
        TEST_ASSERT_EQUAL(n, board.sent.size());
        sleepUntilWake();
    }
    board.acks = true;
    cycle();
    TEST_ASSERT_EQUAL(9, board.sent.size());
    sleepUntilWake();
    board.acks = false;
    cycle();
    TEST_ASSERT_EQUAL(11, board.sent.size());
}

// ---- Watchdog and repeated faults -----------------------------------------------------------

static const uint32_t kAllHangs[] = {
    sim::kHangBusBegin, sim::kHangBusEnd, sim::kHangI2c,      sim::kHangAdc,    sim::kHangRadioBegin,
    sim::kHangRadioTx,  sim::kHangRadioRx, sim::kHangFsRead,  sim::kHangPins,   sim::kHangSpi};

/// Run one wake-up with faults in progress and check what must hold whenever the station sleeps.
/// @return false after a reset (no sleep yet).
static bool wakeUp(bool radio_can_rest) {
    const End end = boot();
    TEST_ASSERT_LESS_THAN_INT64_MESSAGE(31 * kSec, elapsed(), "awake too long");
    if (end != End::DeepSleep) {
        return false;
    }
    TEST_ASSERT_FALSE_MESSAGE(board.pin[pins::SENS_EN].level, "sensor rail left on");
    // The only excuse is that putting it to sleep has just failed at least twice.
    if (radio_can_rest && retained().faults.level(Phase::RadioRest) < 2) {
        TEST_ASSERT_TRUE_MESSAGE(board.radio_asleep, "radio left in standby (1.6 mA)");
    }
    TEST_ASSERT_TRUE_MESSAGE(board.timer_us >= 50000 && board.timer_us <= 3601u * 1000000u, "unreasonable sleep");
    return true;
}

/// B4: a fault that never ends. The radio rests after EVERY reset, and resets become rare.
void test_permanent_hang_of_every_function() {
    for (const uint32_t hang : kAllHangs) {
        powerOn();
        board.config_file = "[station]\nid = orto\n";
        cycle();
        board.hangs = hang;
        if (hang == sim::kHangFsRead) board.reset_reason = ESP_RST_POWERON; else sleepUntilWake();
        int resets = 0;
        const int64_t end = board.now_us + 7 * 86400 * kSec;
        while (board.now_us < end) {
            if (wakeUp(hang != sim::kHangSpi)) {
                sleepUntilWake();
            } else {
                ++resets;
            }
        }
        char msg[40];
        snprintf(msg, sizeof(msg), "hang 0x%x: %d resets", static_cast<unsigned>(hang), resets);
        // I2C stops three phases, each with its own pause. Pins: code common to every wake-up, the
        // station can only sleep one hour each time.
        const int most = hang == sim::kHangPins ? 2 * 7 * 24 : (hang == sim::kHangI2c ? 3 * 14 : (hang == sim::kHangSpi ? 130 : 14));
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(most, resets, msg);
        printf("%s in 7 days\n", msg);
        TEST_ASSERT_GREATER_THAN_MESSAGE(hang == sim::kHangFsRead ? 0 : 5, resets, msg);

        board.hangs = 0;  // repaired: within the longest pause everything works again
        for (int i = 0; i < 10; ++i) {  // the radio rests again within 9 cycles
            if (wakeUp(false)) sleepUntilWake();
        }
        TEST_ASSERT_TRUE(board.radio_asleep);
        const size_t sent = board.sent.size();
        const int64_t limit = board.now_us + 30 * 3600 * kSec;
        bool complete = false;
        while (board.now_us < limit && !complete) {
            if (wakeUp(true)) sleepUntilWake();
            complete = board.sent.size() > sent && lastFrame().t.present && lastFrame().soil.present &&
                       lastFrame().vbat.present && lastFrame().ws.present;
        }
        TEST_ASSERT_TRUE_MESSAGE(complete, msg);
        TEST_ASSERT_EQUAL_STRING("orto", lastFrame().id);
    }
}

/// Brownouts at any time of the cycle, up to 12 in a row, then a healthy supply.
void test_repeated_brownouts_at_any_time() {
    for (int ms = 1; ms < 4200; ms += 127) {
        for (const int repeat : {1, 2, 12}) {
            powerOn();
            board.config_file = "[station]\nid = orto\n";
            cycle();
            for (int n = 0; n < repeat;) {
                sleepUntilWake();
                board.brownout_us = board.now_us + ms * kMs;
                if (!wakeUp(true)) {
                    ++n;
                    board.brownout_us = -1;
                    TEST_ASSERT_TRUE(wakeUp(true));  // straight to a longer sleep
                    TEST_ASSERT_TRUE(board.timer_us > 1100u * 1000000u);
                }
                board.brownout_us = -1;
                if (board.now_us > 40 * 86400 * kSec) break;  // the faulty phase is being skipped
            }
            const size_t sent = board.sent.size();
            const int64_t limit = board.now_us + 30 * 3600 * kSec;
            while (board.sent.size() == sent && board.now_us < limit) {
                sleepUntilWake();
                TEST_ASSERT_TRUE(wakeUp(true));
            }
            TEST_ASSERT_GREATER_THAN(sent, board.sent.size());
            TEST_ASSERT_EQUAL_STRING("orto", lastFrame().id);
        }
    }
}

/// M5: a phase that fails every few cycles must not be tried again at once for ever.
void test_intermittent_fault_backs_off() {
    int resets = 0, attempts = 0;
    while (board.now_us < 14 * 86400 * kSec) {
        const size_t before = board.sent.size();
        board.hangs = attempts % 4 == 3 ? static_cast<uint32_t>(sim::kHangRadioTx) : 0u;  // one attempt out of four
        if (!wakeUp(true)) {
            ++resets;
            ++attempts;
            continue;
        }
        attempts += board.sent.size() > before ? 1 : 0;
        sleepUntilWake();
    }
    TEST_ASSERT_LESS_OR_EQUAL(20, resets);
}

/// Random mixtures of faults, then a healthy board. Checked at every sleep: radio and sensors off,
/// bounded sleep; afterwards: right configuration, every phase back, plausible rain.
void test_random_fault_sequences() {
    uint32_t x = 20261228;
    const auto rnd = [&x](uint32_t n) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x % n;
    };
    for (int run = 0; run < 150; ++run) {
        powerOn();
        board.config_file = "[station]\nid = orto\n[sensors]\nrain_mm_per_pulse = 0.2\n";
        uint32_t pulses = 0;
        const int64_t end = 2 * 86400 * kSec;
        while (board.now_us < end) {
            board.hangs = rnd(4) == 0 ? kAllHangs[rnd(9)] : 0;  // all but SPI, where rest is impossible
            board.bus_stuck = rnd(12) == 0;
            board.mount_fails = rnd(6) == 0;
            board.file_unreadable = rnd(6) == 0;
            board.acks = rnd(3) != 0;
            board.dio0 = static_cast<sim::Dio0>(rnd(8) < 6 ? 0 : 1 + rnd(2));
            board.brownout_us = rnd(8) == 0 ? board.now_us + rnd(6000000) : -1;
            setBattery(rnd(20) == 0 ? 3.1f : 3.9f);
            if (rnd(60) == 0) board.reset_reason = ESP_RST_POWERON;  // reset button of the board
            const bool slept = wakeUp(true);
            for (const std::string &f : board.sent) {
                TEST_ASSERT_TRUE_MESSAGE(f.find("\"id\":\"orto\"") != std::string::npos, "sent with a wrong id");
            }
            board.sent.clear();
            if (slept) {
                if (rnd(5) == 0) {
                    rainPulse(kSec);
                    ++pulses;
                }
                board.brownout_us = -1;
                sleepUntilWake();
            }
        }
        board.hangs = 0;
        board.bus_stuck = board.mount_fails = board.file_unreadable = false;
        board.acks = true;
        board.dio0 = sim::Dio0::Normal;
        board.brownout_us = -1;
        setBattery(3.9f);
        const int64_t healthy = board.now_us;
        bool complete = false;
        while (!complete && board.now_us < healthy + 30 * 3600 * kSec) {
            if (wakeUp(true)) sleepUntilWake();
            if (!board.sent.empty()) {
                const protocol::Telemetry t = lastFrame();
                complete = t.t.present && t.vbat.present && t.soil.present && t.ws.present && t.wd.present && t.rain.present;
            }
        }
        TEST_ASSERT_TRUE_MESSAGE(complete, "a phase never came back");
        const logic::RetainedData d = retained();
        TEST_ASSERT_EQUAL_STRING("orto", d.config.id);
        TEST_ASSERT_EQUAL_FLOAT(0.2f, d.config.rain_mm_per_pulse);
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(pulses, d.rain_pending);  // never more rain than real
        for (int p = 0; p < logic::kPhaseCount; ++p) {
            TEST_ASSERT_LESS_OR_EQUAL_UINT8(145, d.faults.wait(static_cast<Phase>(p)));
        }
    }
}

/// N4: pulses counted by the ISR before a hang are not lost.
void test_rain_survives_a_watchdog_reset() {
    board.hangs = sim::kHangRadioTx;
    for (int i = 0; i < 5; ++i) rainPulse(6 * kSec + i * kSec);
    TEST_ASSERT_EQUAL(static_cast<int>(End::Watchdog), static_cast<int>(boot()));
    cycle(1 * kSec);
    TEST_ASSERT_EQUAL_UINT32(5, retained().rain.pulses);
}

/// B5: whatever happens while reading config.ini, the default id is never sent, and the file is read
/// as soon as possible.
void test_configuration_not_readable() {
    for (int fault = 0; fault < 4; ++fault) {
        powerOn();
        board.config_file = "[station]\nid = orto\n[sensors]\nrain_mm_per_pulse = 0.2\n";
        if (fault == 0) board.hangs = sim::kHangFsRead;
        if (fault == 1) board.mount_fails = true;
        if (fault == 2) board.file_unreadable = true;
        if (fault == 3) board.brownout_us = 2 * kMs;  // before or while reading
        for (int i = 0; i < 40; ++i) {
            if (wakeUp(true)) sleepUntilWake();
            if (fault == 3) break;
        }
        TEST_ASSERT_EQUAL_MESSAGE(0, board.sent.size(), "transmitted without a valid configuration");
        board.hangs = 0;
        board.mount_fails = board.file_unreadable = false;
        const int64_t start = board.now_us;
        while (board.sent.empty() && board.now_us < start + 30 * 3600 * kSec) {
            if (wakeUp(true)) sleepUntilWake();
        }
        TEST_ASSERT_EQUAL_STRING("orto", lastFrame().id);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.2f, lastFrame().rk.value);
    }
}

/// One fault only: the configuration is back after the first pause (at most 4 periods).
void test_single_fault_while_reading_the_configuration() {
    board.config_file = "[station]\nid = orto\n";
    board.hangs = sim::kHangFsRead;
    TEST_ASSERT_FALSE(wakeUp(true));
    board.hangs = 0;
    while (board.sent.empty() && board.now_us < 86400 * kSec) {
        TEST_ASSERT_TRUE(wakeUp(true));
        sleepUntilWake();
    }
    TEST_ASSERT_EQUAL_STRING("orto", lastFrame().id);
    TEST_ASSERT_LESS_THAN_INT64(2500 * kSec, board.boot_us);
}

/// A reset with an unreadable file keeps the last good configuration.
void test_last_good_configuration_is_kept() {
    board.config_file = "[station]\nid = orto\n";
    cycle();
    board.mount_fails = true;
    board.reset_reason = ESP_RST_POWERON;
    cycle();
    TEST_ASSERT_EQUAL(2, board.sent.size());
    TEST_ASSERT_EQUAL_STRING("orto", lastFrame().id);
}

void test_missing_file_means_defaults() {
    cycle();
    TEST_ASSERT_EQUAL_STRING("ws-01", lastFrame().id);
}

/// Power lost for long: RTC memory is gone, the flash is not.
static void powerLoss() {
    const sim::Board before = board;
    powerOn();
    board.config_file = before.config_file;
    board.mount_fails = before.mount_fails;
    board.flash_broken = before.flash_broken;
}

static void pressButton() {
    sim::pinAt(10 * kSec, pins::BTN_RESET, false);
    sim::pinAt(20 * kSec, pins::BTN_RESET, true);
}

/// C1: the button repairs an unreadable configuration however long the pause has become, on flash
/// too: after a power loss the station still transmits.
void test_button_repairs_the_configuration_for_good() {
    for (const int cycles : {1, 3, 8, 40}) {
        for (const bool bad_text : {false, true}) {
            powerOn();
            board.mount_fails = !bad_text;
            if (bad_text) board.config_file = "garbage";
            for (int i = 0; i < cycles; ++i) {
                cycle();
                sleepUntilWake();
            }
            TEST_ASSERT_EQUAL(0, board.sent.size());
            pressButton();
            sleepUntilWake();
            cycle();
            sleepUntilWake();
            cycle();
            TEST_ASSERT_EQUAL_MESSAGE(1, board.config_writes, "file not written");
            TEST_ASSERT_TRUE(board.config_file.find("id = ws-01") != std::string::npos);
            TEST_ASSERT_EQUAL_STRING("ws-01", lastFrame().id);
            powerLoss();
            cycle();
            TEST_ASSERT_EQUAL_MESSAGE(1, board.sent.size(), "silent after a power loss");
        }
    }
}

/// C1: a failed write is tried again; the station transmits meanwhile, as the user asked.
void test_button_write_is_retried() {
    for (int fault = 0; fault < 3; ++fault) {
        powerOn();
        board.mount_fails = true;
        cycle();
        if (fault == 0) board.write_fails = true;
        if (fault == 1) board.flash_broken = true;
        if (fault == 2) board.hangs = sim::kHangFsWrite;
        pressButton();
        for (int i = 0; i < 6; ++i) {
            sleepUntilWake();
            while (!wakeUp(true)) {
            }
        }
        TEST_ASSERT_EQUAL(0, board.config_writes);
        TEST_ASSERT_GREATER_THAN(0, board.sent.size());
        board.write_fails = board.flash_broken = false;
        board.hangs = 0;
        for (int i = 0; i < 40 && board.config_writes == 0; ++i) {
            sleepUntilWake();
            cycle();
        }
        TEST_ASSERT_EQUAL(1, board.config_writes);
        powerLoss();
        cycle();
        TEST_ASSERT_EQUAL(1, board.sent.size());
    }
}

/// C2: a readable file with wrong contents must not turn the station into "ws-01".
void test_wrong_configuration_is_an_error() {
    const char *const bad[] = {
        "garbage", "[station]\nid = tetto nord\n", "[station]\ninterval_s = 600\n", "id = orto\n",
        "[station]\nid = orto\n[sensors]\nrain_mm_per_pulse = 0,2\n",
        "[station]\nid = orto\n[sensors]\nrain_mm_per_pulse 0.2\n",
    };
    for (const char *text : bad) {
        powerOn();
        board.config_file = text;
        for (int i = 0; i < 10; ++i) {
            cycle();
            sleepUntilWake();
        }
        TEST_ASSERT_EQUAL_MESSAGE(0, board.sent.size(), text);
        board.config_file = "[station]\nid = orto\n[sensors]\nrain_mm_per_pulse = 0.2\n";
        board.reset_reason = ESP_RST_POWERON;
        cycle();
        TEST_ASSERT_EQUAL_STRING("orto", lastFrame().id);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.2f, lastFrame().rk.value);
    }
    powerOn();  // a secondary value out of range uses its default
    board.config_file = "[station]\nid = orto\n[sensors]\nwind_window_ms = 5\n";
    cycle();
    TEST_ASSERT_EQUAL_STRING("orto", lastFrame().id);
}

/// C3: the IRQ register always reads as set.
void test_irq_register_reads_all_ones() {
    board.irq_reads_ones = true;
    board.acks = false;
    cycle(8 * kSec);
    TEST_ASSERT_EQUAL_UINT8(1, retained().cycles_without_ack);
}

/// M2: INA3221 lost with a flat battery: silent for a day, then it works again.
void test_battery_low_then_sensor_lost() {
    setBattery(3.1f);
    cycle(1 * kSec);
    board.i2c[0x40].present = false;
    int cycles = 0;
    while (board.sent.empty() && cycles < 100) {
        sleepUntilWake();
        cycle();
        ++cycles;
    }
    TEST_ASSERT_EQUAL(logic::kMaxBlindLowCycles + 1, cycles);
    TEST_ASSERT_INT64_WITHIN(3600 * kSec, 25 * 3600 * kSec, board.boot_us);
}

void test_power_loss_starts_from_defaults() {
    cycle();
    const uint16_t first = retained().rain_count;
    powerOn();
    cycle();
    TEST_ASSERT_EQUAL_UINT32(1, lastFrame().seq);
    TEST_ASSERT_EQUAL_UINT32(0, retained().rain_pending);
    TEST_ASSERT_NOT_EQUAL(first, retained().rain_count);  // random start, see RainTracker
}

// ---- Rain wake-ups --------------------------------------------------------------------------

void test_rain_in_deep_sleep() {
    cycle();
    const int64_t next = board.now_us + static_cast<int64_t>(board.timer_us);
    for (int i = 0; i < 10; ++i) rainPulse((10 + 20 * i) * kSec);
    for (int i = 0; i < 10; ++i) {
        sleepUntilWake();
        cycle(500 * kMs);
        TEST_ASSERT_EQUAL_UINT32(i + 1, retained().rain.pulses);
    }
    TEST_ASSERT_EQUAL(1, board.sent.size());
    sleepUntilWake();
    TEST_ASSERT_INT64_WITHIN(1000, next, board.now_us);
    cycle();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.74f, lastFrame().rain.value);
    TEST_ASSERT_EQUAL_UINT32(0, retained().rain_pending);
}

void test_rain_contact_stuck_closed() {
    cycle();
    sim::pinAt(100 * kSec, pins::RAIN, false);
    sleepUntilWake();
    cycle(500 * kMs);
    TEST_ASSERT_EQUAL_UINT32(1, retained().rain.pulses);
    int wakes = 0;
    while (board.sent.size() < 4) {  // three more periods: only the timer wakes the station
        sleepUntilWake();
        cycle();
        ++wakes;
    }
    TEST_ASSERT_EQUAL(3, wakes);
    sim::pinAt(100 * kSec, pins::RAIN, true);  // opens again
    rainPulse(110 * kSec);
    sleepUntilWake();
    cycle(500 * kMs);
    TEST_ASSERT_EQUAL_UINT32(0, retained().rain.pulses);
    sleepUntilWake();
    cycle(500 * kMs);
    TEST_ASSERT_EQUAL_UINT32(1, retained().rain.pulses);
}

/// N1: a chattering contact is limited, with growing pauses.
void test_chattering_rain_contact() {
    std::function<void()> toggle = [&] {
        sim::setPin(pins::RAIN, !board.pin[pins::RAIN].level);
        board.events.emplace(board.now_us + 150 * kMs, toggle);
    };
    board.events.emplace(20 * kSec, toggle);
    int wakes = 0;
    while (board.now_us < 86400 * kSec) {
        TEST_ASSERT_EQUAL(static_cast<int>(End::DeepSleep), static_cast<int>(boot()));
        sleepUntilWake();
        ++wakes;
    }
    // Unlimited it would be over 100 000; 144 are the cycles.
    TEST_ASSERT_LESS_THAN(144 + 20 * 352, wakes);
    // M1: those pulses are not rain. Every frame says "unknown" or a plausible amount.
    TEST_ASSERT_EQUAL_UINT32(0, retained().rain_pending);
    int unknown = 0;
    for (const std::string &f : board.sent) {
        protocol::Telemetry t;
        TEST_ASSERT_EQUAL(0, static_cast<int>(protocol::decodeTelemetry(f.data(), f.size(), t)));
        TEST_ASSERT_TRUE(!t.rain.present || t.rain.value == 0.0f);
        unknown += t.rain.present ? 0 : 1;
    }
    TEST_ASSERT_GREATER_THAN(100, unknown);
}

// ---- Button ---------------------------------------------------------------------------------

void test_button_pressed_during_the_cycle() {
    board.config_file = "[station]\nid = orto\n";
    sim::pinAt(2 * kSec, pins::BTN_RESET, false);
    sim::pinAt(9 * kSec, pins::BTN_RESET, true);
    cycle();
    TEST_ASSERT_EQUAL(1, board.config_writes);
    TEST_ASSERT_EQUAL_STRING("ws-01", retained().config.id);
    sleepUntilWake();
    cycle();
    TEST_ASSERT_EQUAL_STRING("ws-01", lastFrame().id);
}

void test_short_press_does_nothing() {
    board.config_file = "[station]\nid = orto\n";
    sim::pinAt(2 * kSec, pins::BTN_RESET, false);
    sim::pinAt(5500 * kMs, pins::BTN_RESET, true);
    cycle();
    TEST_ASSERT_EQUAL(0, board.config_writes);
    TEST_ASSERT_EQUAL_STRING("orto", retained().config.id);
}

void test_button_stuck_is_served_once() {
    cycle();
    sim::pinAt(10 * kSec, pins::BTN_RESET, false);
    for (int i = 0; i < 6; ++i) {
        sleepUntilWake();
        cycle();
    }
    TEST_ASSERT_EQUAL(1, board.config_writes);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_normal_cycle);
    RUN_TEST(test_period_is_fixed);
    RUN_TEST(test_charging);
    RUN_TEST(test_panel_voltage_out_of_range_is_omitted);
    RUN_TEST(test_adc_faults_omit_the_fields);
    RUN_TEST(test_low_battery);
    RUN_TEST(test_bme280_goes_silent_at_any_point);
    RUN_TEST(test_bme280_status_bits_never_clear);
    RUN_TEST(test_i2c_bus_stuck);
    RUN_TEST(test_bus_gets_stuck_during_the_cycle);
    RUN_TEST(test_all_sensors_missing);
    RUN_TEST(test_dio0_stuck);
    RUN_TEST(test_dio0_gets_stuck_at_any_time);
    RUN_TEST(test_radio_missing);
    RUN_TEST(test_gateway_off_and_back);
    RUN_TEST(test_permanent_hang_of_every_function);
    RUN_TEST(test_repeated_brownouts_at_any_time);
    RUN_TEST(test_intermittent_fault_backs_off);
    RUN_TEST(test_random_fault_sequences);
    RUN_TEST(test_rain_survives_a_watchdog_reset);
    RUN_TEST(test_configuration_not_readable);
    RUN_TEST(test_single_fault_while_reading_the_configuration);
    RUN_TEST(test_last_good_configuration_is_kept);
    RUN_TEST(test_missing_file_means_defaults);
    RUN_TEST(test_button_repairs_the_configuration_for_good);
    RUN_TEST(test_button_write_is_retried);
    RUN_TEST(test_wrong_configuration_is_an_error);
    RUN_TEST(test_irq_register_reads_all_ones);
    RUN_TEST(test_battery_low_then_sensor_lost);
    RUN_TEST(test_power_loss_starts_from_defaults);
    RUN_TEST(test_rain_in_deep_sleep);
    RUN_TEST(test_rain_contact_stuck_closed);
    RUN_TEST(test_chattering_rain_contact);
    RUN_TEST(test_button_pressed_during_the_cycle);
    RUN_TEST(test_short_press_does_nothing);
    RUN_TEST(test_button_stuck_is_served_once);
    return UNITY_END();
}
