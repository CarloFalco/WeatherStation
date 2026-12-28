/**
 * @file test_station.cpp
 * @brief station/main.cpp and lib/drivers, unchanged, on the simulated board of test/sim: normal
 *        cycle, faults of every peripheral, watchdog recovery, rain and button.
 */
#include <sys/time.h>
#include <unity.h>

#include <new>

#include "sim_impl.h"

#define gettimeofday sim_gettimeofday
#include "../../station/main.cpp"
#undef gettimeofday

static constexpr int64_t kMs = 1000;
static constexpr int64_t kSec = 1000000;

enum class End { DeepSleep, Watchdog };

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
    setIna(1, 12 * 8);  // CH1: 4.8 mA load
    setIna(3, 0);       // CH2: no charge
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
    for (auto &p : board.pin) {
        p.isr = nullptr;
        p.intr_enabled = p.wake_enabled = false;
    }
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
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 50.0f, t.soil.value);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.4743f, t.rk.value);
    TEST_ASSERT_TRUE(board.radio_asleep);
    TEST_ASSERT_TRUE(board.pin[pins::ANEMO].pull_down);
    TEST_ASSERT_FALSE(board.pin[pins::ANEMO].pull_up);
    TEST_ASSERT_EQUAL(0, retained().faults.count);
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

/// B2: the ACK window must close even with DIO0 stuck high.
void test_dio0_stuck_high() {
    board.dio0 = sim::Dio0::StuckHigh;
    board.acks = false;  // with the line stuck nothing else ends the window
    cycle(6 * kSec);
    TEST_ASSERT_EQUAL_UINT8(1, retained().cycles_without_ack);
}

void test_dio0_goes_high_during_the_ack_window() {
    board.acks = false;
    board.events.emplace(3800 * kMs, [] {
        board.dio0 = sim::Dio0::StuckHigh;
        sim::setDio0(true);
    });
    cycle(7 * kSec);
}

void test_dio0_stuck_low() {
    board.dio0 = sim::Dio0::StuckLow;
    cycle(7 * kSec);
    TEST_ASSERT_EQUAL_UINT32(0, retained().rain_pending);
}

void test_radio_missing() {
    board.radio_present = false;
    rainPulse(500 * kMs);
    cycle(6 * kSec);
    TEST_ASSERT_EQUAL(0, board.sent.size());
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

void test_hanging_phase_is_skipped_then_retried() {
    board.radio_hangs = true;
    rainPulse(500 * kMs);
    TEST_ASSERT_EQUAL(static_cast<int>(End::Watchdog), static_cast<int>(boot()));
    TEST_ASSERT_LESS_OR_EQUAL_INT64(27 * kSec, elapsed());
    cycle(1 * kSec);  // reset by the watchdog: straight to a longer sleep
    TEST_ASSERT_UINT64_WITHIN(5 * kSec, 1200 * kSec, board.timer_us);
    TEST_ASSERT_TRUE_MESSAGE(board.radio_asleep, "radio left in standby (1.6 mA)");
    TEST_ASSERT_EQUAL_UINT32(1, retained().rain_pending);

    for (int i = 0; i < 6; ++i) {  // the radio is not touched, the rest works
        sleepUntilWake();
        cycle(6 * kSec);
        TEST_ASSERT_EQUAL(0, board.sent.size());
    }
    sleepUntilWake();
    TEST_ASSERT_EQUAL(static_cast<int>(End::Watchdog), static_cast<int>(boot()));  // tried again
    cycle(1 * kSec);
    TEST_ASSERT_UINT64_WITHIN(5 * kSec, 2400 * kSec, board.timer_us);

    board.radio_hangs = false;  // transient fault gone: it recovers at the next attempt
    for (int i = 0; i < 12; ++i) {
        sleepUntilWake();
        cycle(6 * kSec);
        TEST_ASSERT_EQUAL(0, board.sent.size());
    }
    sleepUntilWake();
    cycle();
    TEST_ASSERT_EQUAL(1, board.sent.size());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.47f, lastFrame().rain.value);
    TEST_ASSERT_EQUAL(0, retained().faults.count);
    TEST_ASSERT_EQUAL_UINT32(0, retained().rain_pending);
}

/// A fault that lasts one week must cost only a few watchdog resets per day.
void test_permanent_fault_is_rare() {
    board.radio_hangs = true;
    int watchdogs = 0;
    while (board.now_us < 7 * 86400 * kSec) {
        if (boot() == End::Watchdog) {
            ++watchdogs;
        } else {
            sleepUntilWake();
        }
    }
    TEST_ASSERT_LESS_OR_EQUAL(12, watchdogs);
    TEST_ASSERT_GREATER_THAN(5, watchdogs);
}

/// N4: pulses counted by the ISR before a hang are not lost.
void test_rain_survives_a_watchdog_reset() {
    board.radio_hangs = true;
    for (int i = 0; i < 5; ++i) rainPulse(6 * kSec + i * kSec);
    TEST_ASSERT_EQUAL(static_cast<int>(End::Watchdog), static_cast<int>(boot()));
    cycle(1 * kSec);
    TEST_ASSERT_EQUAL_UINT32(5, retained().rain_pending);
}

/// A hang while reading config.ini must not become an endless series of resets.
void test_file_system_hangs() {
    board.file_system_hangs = true;
    TEST_ASSERT_EQUAL(static_cast<int>(End::Watchdog), static_cast<int>(boot()));
    cycle(1 * kSec);
    sleepUntilWake();
    cycle();
    TEST_ASSERT_EQUAL_STRING("ws-01", lastFrame().id);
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
        TEST_ASSERT_EQUAL_UINT32(i + 1, retained().rain_pending);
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
    TEST_ASSERT_EQUAL_UINT32(1, retained().rain_pending);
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
    TEST_ASSERT_EQUAL_UINT32(0, retained().rain_pending);
    sleepUntilWake();
    cycle(500 * kMs);
    TEST_ASSERT_EQUAL_UINT32(1, retained().rain_pending);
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
    RUN_TEST(test_low_battery);
    RUN_TEST(test_bme280_goes_silent_at_any_point);
    RUN_TEST(test_bme280_status_bits_never_clear);
    RUN_TEST(test_i2c_bus_stuck);
    RUN_TEST(test_bus_gets_stuck_during_the_cycle);
    RUN_TEST(test_all_sensors_missing);
    RUN_TEST(test_dio0_stuck_high);
    RUN_TEST(test_dio0_goes_high_during_the_ack_window);
    RUN_TEST(test_dio0_stuck_low);
    RUN_TEST(test_radio_missing);
    RUN_TEST(test_gateway_off_and_back);
    RUN_TEST(test_hanging_phase_is_skipped_then_retried);
    RUN_TEST(test_permanent_fault_is_rare);
    RUN_TEST(test_rain_survives_a_watchdog_reset);
    RUN_TEST(test_file_system_hangs);
    RUN_TEST(test_power_loss_starts_from_defaults);
    RUN_TEST(test_rain_in_deep_sleep);
    RUN_TEST(test_rain_contact_stuck_closed);
    RUN_TEST(test_chattering_rain_contact);
    RUN_TEST(test_button_pressed_during_the_cycle);
    RUN_TEST(test_short_press_does_nothing);
    RUN_TEST(test_button_stuck_is_served_once);
    return UNITY_END();
}
