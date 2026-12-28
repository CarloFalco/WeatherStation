/// @file test_logic.cpp
/// @brief Rain, wind, soil, battery and debounce.
#include <unity.h>

#include "battery.h"
#include "debounce.h"
#include "rain.h"
#include "soil.h"
#include "wind.h"

void setUp() {}
void tearDown() {}

void test_rain_pulses_to_mm() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::rainMmFromPulses(0, 0.4743f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.4743f, logic::rainMmFromPulses(1, 0.4743f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 47.43f, logic::rainMmFromPulses(100, 0.4743f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::rainMmFromPulses(10, 0.0f));
}

void test_rain_pending_after_ack() {
    TEST_ASSERT_EQUAL_UINT32(2, logic::rainPendingAfterAck(7, 5));
    TEST_ASSERT_EQUAL_UINT32(0, logic::rainPendingAfterAck(5, 5));
    TEST_ASSERT_EQUAL_UINT32(0, logic::rainPendingAfterAck(3, 5));
}

void test_rain_pulses_at_boot() {
    TEST_ASSERT_EQUAL_UINT32(1, logic::rainPulsesAtBoot(true, false, false));   // short pulse, already over
    TEST_ASSERT_EQUAL_UINT32(1, logic::rainPulsesAtBoot(true, true, false));    // still closed: one pulse
    TEST_ASSERT_EQUAL_UINT32(1, logic::rainPulsesAtBoot(false, true, false));   // closed while booting
    TEST_ASSERT_EQUAL_UINT32(0, logic::rainPulsesAtBoot(false, true, true));    // stuck, already counted
    TEST_ASSERT_EQUAL_UINT32(0, logic::rainPulsesAtBoot(false, false, true));   // released meanwhile
    TEST_ASSERT_EQUAL_UINT32(0, logic::rainPulsesAtBoot(true, false, true));    // woken by the release
    TEST_ASSERT_EQUAL_UINT32(0, logic::rainPulsesAtBoot(false, false, false));
}

void test_wind_speed() {
    // 6 pulses in 3 s = 2 Hz -> 2 * 0.667 m/s
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.334f, logic::windSpeedMps(6, 3000, 0.667f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::windSpeedMps(6, 0, 0.667f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::windSpeedMps(0, 3000, 0.667f));
}

void test_wind_gust() {
    // 2 Hz for 2 s, then 10 Hz for 1 s.
    uint32_t ts[32];
    size_t n = 0;
    uint32_t t = 100000;
    for (int i = 0; i < 4; ++i, t += 500000) ts[n++] = t;
    for (int i = 0; i <= 10; ++i, t += 100000) ts[n++] = t;
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, logic::windGustHz(ts, n, logic::kGustSpanUs));
    const float mean = logic::windSpeedMps(n, 3000, 0.667f);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 6.67f, logic::windGustMps(ts, n, mean, 0.667f));
}

void test_wind_gust_edges() {
    const uint32_t ts[] = {0, 400000, 800000};  // span below 1 s: no gust, falls back to the mean
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::windGustHz(ts, 3, logic::kGustSpanUs));
    TEST_ASSERT_EQUAL_FLOAT(0.667f, logic::windGustMps(ts, 3, 0.667f, 0.667f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::windGustMps(ts, 0, 0.0f, 0.667f));
    uint32_t steady[31];
    for (int i = 0; i < 31; ++i) steady[i] = 100000u * i;
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, logic::windGustHz(steady, 31, logic::kGustSpanUs));
}

void test_wind_direction_wraps() {
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 350.0f, logic::windDirectionDeg(10.0f, 20.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, logic::windDirectionDeg(350.0f, -20.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, logic::windDirectionDeg(360.0f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 90.0f, logic::windDirectionDeg(-630.0f, 0.0f));
}

void test_wind_direction_vector_mean() {
    logic::DirectionAverager a;
    float d = -1.0f;
    TEST_ASSERT_FALSE(a.mean(d));
    a.add(350.0f);
    a.add(20.0f);
    TEST_ASSERT_TRUE(a.mean(d));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, d);
    logic::DirectionAverager opposite;
    opposite.add(0.0f);
    opposite.add(180.0f);
    TEST_ASSERT_FALSE(opposite.mean(d));
}

void test_soil() {
    float p = -1.0f;
    TEST_ASSERT_TRUE(logic::soilPercent(3000, 3000, 1300, 200, p));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p);
    TEST_ASSERT_TRUE(logic::soilPercent(1300, 3000, 1300, 200, p));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, p);
    TEST_ASSERT_TRUE(logic::soilPercent(2150, 3000, 1300, 200, p));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 50.0f, p);
    TEST_ASSERT_TRUE(logic::soilPercent(3100, 3000, 1300, 200, p));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p);
    TEST_ASSERT_TRUE(logic::soilPercent(1200, 3000, 1300, 200, p));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, p);
    TEST_ASSERT_TRUE(logic::soilPercent(1500, 1000, 2000, 200, p));  // rising probe
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 50.0f, p);
}

void test_soil_missing_probe() {
    float p = -1.0f;
    TEST_ASSERT_FALSE(logic::soilPercent(0, 3000, 1300, 200, p));
    TEST_ASSERT_FALSE(logic::soilPercent(100, 3000, 1300, 200, p));
    TEST_ASSERT_FALSE(logic::soilPercent(3900, 3000, 1300, 200, p));
    TEST_ASSERT_FALSE(logic::soilPercent(4095, 3900, 1300, 200, p));
    TEST_ASSERT_FALSE(logic::soilPercent(2000, 2000, 2000, 200, p));
    // Open input at almost 0 V: with this calibration it would otherwise read 0 % or 100 %.
    TEST_ASSERT_FALSE(logic::soilPercent(30, 250, 2500, 200, p));
    TEST_ASSERT_FALSE(logic::soilPercent(30, 2500, 250, 200, p));
    TEST_ASSERT_TRUE(logic::soilPercent(200, 2500, 250, 200, p));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, p);
    p = -1.0f;
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, p);
}

void test_battery_soc() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::batterySoc(0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::batterySoc(3.3f));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 50.0f, logic::batterySoc(3.82f));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, logic::batterySoc(4.2f));
    float prev = -1.0f;
    for (int mv = 3200; mv <= 4250; mv += 5) {
        const float s = logic::batterySoc(mv / 1000.0f);
        TEST_ASSERT_TRUE(s >= prev && s >= 0.0f && s <= 100.0f);
        prev = s;
    }
}

void test_battery_low() {
    TEST_ASSERT_TRUE(logic::batteryIsLow(true, 3.29f));
    TEST_ASSERT_FALSE(logic::batteryIsLow(true, 3.30f));
    TEST_ASSERT_FALSE(logic::batteryIsLow(false, 0.0f));  // INA3221 missing: keep working
}

void test_ina3221_conversion() {
    // Datasheet 8.2.2: 80 mV = 2000 LSB = 0x3E80; -80 mV = 0xC180.
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 800.0f, logic::ina3221CurrentMa(0x3E80, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, -800.0f, logic::ina3221CurrentMa(0xC180, 100.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 4.0f, logic::ina3221BusVolts(500 << 3));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::ina3221CurrentMa(0x3E80, 0.0f));
}

void test_battery_current() {
    float i = 99.0f;
    TEST_ASSERT_TRUE(logic::batteryCurrentMa(true, 120.0f, true, 20.0f, i));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, i);  // sun: charging
    TEST_ASSERT_TRUE(logic::batteryCurrentMa(true, 0.0f, true, 5.0f, i));
    TEST_ASSERT_EQUAL_FLOAT(-5.0f, i);  // night: discharging
    i = 99.0f;
    TEST_ASSERT_FALSE(logic::batteryCurrentMa(false, 0.0f, true, 5.0f, i));
    TEST_ASSERT_FALSE(logic::batteryCurrentMa(true, 5.0f, false, 0.0f, i));
    TEST_ASSERT_EQUAL_FLOAT(99.0f, i);
}

void test_debounce_counts_once_per_pulse() {
    logic::Debouncer d(logic::kRainLockoutUs);
    d.reset(true, 0);
    int n = 0;
    int64_t t = 1000;
    for (int pulse = 0; pulse < 5; ++pulse) {
        n += d.update(false, t);
        n += d.update(true, t + 300);  // closing bounce
        n += d.update(false, t + 600);
        n += d.update(true, t + 100000);  // released
        n += d.update(false, t + 100400);  // opening bounce
        n += d.update(true, t + 101000);
        t += 400000;
    }
    TEST_ASSERT_EQUAL(5, n);
}

void test_debounce_initial_level() {
    logic::Debouncer d(logic::kRainLockoutUs);
    d.reset(true, 0);
    TEST_ASSERT_TRUE(d.update(false, 10));  // open at start: the first closure counts
    d.reset(false, 0);
    TEST_ASSERT_FALSE(d.update(false, 10));  // closed at start: nothing new
    TEST_ASSERT_FALSE(d.update(true, 20));
    TEST_ASSERT_FALSE(d.released(30));
    TEST_ASSERT_TRUE(d.released(20 + logic::kRainLockoutUs));
}

/// Slow release of the anemometer line with noise between the thresholds. 1.54 ms to VIH is the
/// slowest case (external 100k alone); the internal 45k takes 0.70 ms.
static int anemometerPulses(int hz, int open_percent, bool noisy) {
    const int64_t kVilUs = 320, kVihUs = 1540;  // hardware/scripts/calcoli.py, 10 nF
    logic::Debouncer d(logic::kAnemoLockoutUs);
    d.reset(false, 0);
    const int64_t period = 1000000 / hz;
    int n = 0;
    for (int i = 0; i < 100; ++i) {
        const int64_t open = i * period + period * (100 - open_percent) / 100;
        for (int64_t t = kVilUs; noisy && t < kVihUs; t += 40) {
            n += d.update((t / 40) % 2 == 0, open + t);
        }
        n += d.update(true, open + kVihUs);
        n += d.update(false, (i + 1) * period);
    }
    return n;
}

void test_debounce_anemometer_speed() {
    for (int noisy = 0; noisy <= 1; ++noisy) {
        for (int hz = 1; hz <= 140; ++hz) {  // 93 m/s
            TEST_ASSERT_EQUAL_MESSAGE(100, anemometerPulses(hz, 50, noisy != 0), "50 % open");
        }
        for (int hz = 1; hz <= 70; ++hz) {  // 47 m/s
            TEST_ASSERT_EQUAL_MESSAGE(100, anemometerPulses(hz, 25, noisy != 0), "25 % open");
        }
    }
}

/// The rotor may rest on the magnet: closed at the start of the window is not a pulse (D-020).
void test_anemometer_resting_closed() {
    logic::Debouncer d(logic::kAnemoLockoutUs);
    d.reset(false, 0);
    int n = 0;
    for (int64_t t = 0; t < 3000000; t += 100000) {
        n += d.update(false, t);
    }
    TEST_ASSERT_EQUAL(0, n);
    n += d.update(true, 3000000);
    n += d.update(false, 3100000);  // first real closure
    TEST_ASSERT_EQUAL(1, n);
}

void test_hold_detector() {
    using S = logic::HoldDetector::State;
    logic::HoldDetector h(1000, 3000000);
    TEST_ASSERT_EQUAL((int)S::Pressed, (int)h.update(true, 2000));
    TEST_ASSERT_EQUAL((int)S::Pressed, (int)h.update(false, 1000000));  // bounce
    TEST_ASSERT_EQUAL((int)S::Pressed, (int)h.update(true, 1010000));
    TEST_ASSERT_EQUAL((int)S::Pressed, (int)h.update(true, 3000999));
    TEST_ASSERT_EQUAL((int)S::Held, (int)h.update(true, 3001000));
    logic::HoldDetector s(0, 3000000);
    TEST_ASSERT_EQUAL((int)S::Pressed, (int)s.update(false, 500000));
    TEST_ASSERT_EQUAL((int)S::Released, (int)s.update(false, 560000));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_rain_pulses_to_mm);
    RUN_TEST(test_rain_pending_after_ack);
    RUN_TEST(test_rain_pulses_at_boot);
    RUN_TEST(test_wind_speed);
    RUN_TEST(test_wind_gust);
    RUN_TEST(test_wind_gust_edges);
    RUN_TEST(test_wind_direction_wraps);
    RUN_TEST(test_wind_direction_vector_mean);
    RUN_TEST(test_soil);
    RUN_TEST(test_soil_missing_probe);
    RUN_TEST(test_battery_soc);
    RUN_TEST(test_battery_low);
    RUN_TEST(test_ina3221_conversion);
    RUN_TEST(test_battery_current);
    RUN_TEST(test_debounce_counts_once_per_pulse);
    RUN_TEST(test_debounce_initial_level);
    RUN_TEST(test_debounce_anemometer_speed);
    RUN_TEST(test_anemometer_resting_closed);
    RUN_TEST(test_hold_detector);
    return UNITY_END();
}
