/// @file test_logic.cpp
/// @brief Rain, wind, soil, battery and debounce.
#include <unity.h>

#include <initializer_list>

#include "battery.h"
#include "bme280_math.h"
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

void test_battery_memory() {
    uint8_t low = 0, blind = 0;
    TEST_ASSERT_FALSE(logic::batteryBlocksCycle(false, 0.0f, low, blind));  // never known: work
    TEST_ASSERT_TRUE(logic::batteryBlocksCycle(true, 3.2f, low, blind));
    for (int i = 0; i < logic::kMaxBlindLowCycles; ++i) {
        TEST_ASSERT_TRUE(logic::batteryBlocksCycle(false, 0.0f, low, blind));
    }
    TEST_ASSERT_FALSE(logic::batteryBlocksCycle(false, 0.0f, low, blind));
    TEST_ASSERT_FALSE(logic::batteryBlocksCycle(false, 0.0f, low, blind));
    TEST_ASSERT_TRUE(logic::batteryBlocksCycle(true, 3.2f, low, blind));
    TEST_ASSERT_FALSE(logic::batteryBlocksCycle(true, 3.8f, low, blind));
    TEST_ASSERT_FALSE(logic::batteryBlocksCycle(false, 0.0f, low, blind));
}

/// D-045: the current leaving POW is positive, vbat comes from CH2.
void test_power_signs() {
    const auto ma = [](int x) { return static_cast<uint16_t>(x * 10 / 4 * 8); };  // 100 mohm, 0.4 mA/LSB
    const auto volts = [](float v) { return static_cast<uint16_t>(static_cast<int>(v / 0.008f + 0.5f) * 8); };
    const uint16_t bus[3] = {volts(3.96f), volts(4.0f), volts(4.04f)};

    // Sun: 400 mA from the charger, 40 to the load, 360 into the battery.
    const uint16_t sun[3] = {ma(40), ma(360), ma(-400)};
    logic::PowerValues p = logic::powerFromIna3221(sun, bus, 100.0f);
    TEST_ASSERT_TRUE(p.vbat_ok && p.ibat_ok && p.iload_ok && p.ipan_ok);
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 4.0f, p.vbat);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 360.0f, p.ibat);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 40.0f, p.iload);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 400.0f, p.ipan);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, p.ipan, p.ibat + p.iload);  // Kirchhoff on POW

    // Night: the battery feeds the load.
    const uint16_t night[3] = {ma(40), ma(-40), 0};
    p = logic::powerFromIna3221(night, bus, 100.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, -40.0f, p.ibat);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 40.0f, p.iload);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, p.ipan);

    // A channel without voltage is not connected: only its values are missing.
    const uint16_t no_ch3[3] = {bus[0], bus[1], 0};
    p = logic::powerFromIna3221(sun, no_ch3, 100.0f);
    TEST_ASSERT_TRUE(p.vbat_ok && p.ibat_ok && p.iload_ok && !p.ipan_ok);
    const uint16_t no_ch2[3] = {bus[0], 0, bus[2]};
    p = logic::powerFromIna3221(sun, no_ch2, 100.0f);
    TEST_ASSERT_TRUE(!p.vbat_ok && !p.ibat_ok && p.iload_ok && p.ipan_ok);
}

/// R3: a shunt register at full scale is not a current of 1638 mA.
void test_saturated_shunt_is_omitted() {
    const uint16_t bus[3] = {500 * 8, 500 * 8, 500 * 8};
    for (const uint16_t full : {uint16_t{0x7FF8}, uint16_t{0x8000}, uint16_t{0x8008}}) {
        for (int ch = 0; ch < 3; ++ch) {
            uint16_t shunt[3] = {80, 80, 80};
            shunt[ch] = full;
            const logic::PowerValues p = logic::powerFromIna3221(shunt, bus, 100.0f);
            TEST_ASSERT_EQUAL(ch != 0, p.iload_ok);
            TEST_ASSERT_EQUAL(ch != 1, p.ibat_ok);
            TEST_ASSERT_EQUAL(ch != 2, p.ipan_ok);
            TEST_ASSERT_TRUE(p.vbat_ok);  // the voltage is still good
        }
    }
    const uint16_t almost[3] = {0x7FF0, 0x7FF0, 0x8010};
    const logic::PowerValues p = logic::powerFromIna3221(almost, bus, 100.0f);
    TEST_ASSERT_TRUE(p.iload_ok && p.ibat_ok && p.ipan_ok);
}

void test_panel_voltage() {
    constexpr float k = 112.0f / 12.0f;  // divider of the PCB, pins::VPAN_DIVIDER
    float dv = -1.0f;
    TEST_ASSERT_TRUE(logic::panelDecivolts(0, 0, k, dv));  // night
    TEST_ASSERT_EQUAL_FLOAT(0.0f, dv);
    TEST_ASSERT_TRUE(logic::panelDecivolts(824, 664, k, dv));  // 6.2 V
    TEST_ASSERT_EQUAL_FLOAT(62.0f, dv);
    TEST_ASSERT_TRUE(logic::panelDecivolts(3802, 3064, k, dv));
    TEST_ASSERT_EQUAL_FLOAT(286.0f, dv);
    dv = -1.0f;
    TEST_ASSERT_FALSE(logic::panelDecivolts(3850, 3100, k, dv));  // beyond the field
    TEST_ASSERT_FALSE(logic::panelDecivolts(4095, 2000, k, dv));  // saturated
    TEST_ASSERT_FALSE(logic::panelDecivolts(824, 0, k, dv));      // calibration failed
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, dv);
}

/// Trimming words of the worked example published by Bosch (BMP280 datasheet, 3.12) plus typical
/// humidity words. Expected values: datasheet 8.1 formulas (double precision) evaluated in Python.
static logic::Bme280Calib boschExample() {
    return {27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000, 75, 355, 0, 340, 0, 30};
}

static logic::Bme280Values bme(uint32_t t, uint32_t p, uint32_t h) {
    const uint8_t d[8] = {uint8_t(p >> 12), uint8_t(p >> 4), uint8_t(p << 4), uint8_t(t >> 12),
                          uint8_t(t >> 4),  uint8_t(t << 4), uint8_t(h >> 8), uint8_t(h)};
    return logic::compensateBme280(boschExample(), d);
}

void test_bme280_reference_values() {
    struct {
        uint32_t t, p, h;
        float deg, hpa, rh;
    } const refs[] = {
        {519888, 415148, 30000, 25.0825f, 1006.5326f, 45.3667f},  // Bosch: 25.08 degC, 100653 Pa
        {415000, 350000, 25000, -7.9056f, 1062.8922f, 16.5910f},
        {620000, 500000, 38000, 56.3351f, 901.3187f, 94.9662f},
        {330000, 300000, 28000, -34.8222f, 1096.4493f, 29.8185f},
    };
    for (const auto &r : refs) {
        const logic::Bme280Values v = bme(r.t, r.p, r.h);
        TEST_ASSERT_TRUE(v.t_ok && v.p_ok && v.rh_ok);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, r.deg, v.t);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, r.hpa, v.p);
        TEST_ASSERT_FLOAT_WITHIN(0.03f, r.rh, v.rh);
    }
}

void test_bme280_invalid_data() {
    logic::Bme280Values v = bme(0x80000, 415148, 30000);  // temperature not measured
    TEST_ASSERT_FALSE(v.t_ok || v.p_ok || v.rh_ok);
    v = bme(0xFFFFF, 0xFFFFF, 0xFFFF);  // bus reading all ones
    TEST_ASSERT_FALSE(v.t_ok || v.p_ok || v.rh_ok);
    v = bme(519888, 0x80000, 0x8000);
    TEST_ASSERT_TRUE(v.t_ok && !v.p_ok && !v.rh_ok);
}

void test_bme280_calibration_unpacking() {
    uint8_t a[26] = {0x70, 0x6B, 0x43, 0x67, 0x18, 0xFC, 0x7D, 0x8E, 0x43, 0xD6, 0xD0, 0x0B, 0x27,
                     0x0B, 0x8C, 0x00, 0xF9, 0xFF, 0x8C, 0x3C, 0xF8, 0xC6, 0x70, 0x17, 0x00, 0x4B};
    // H4 and H5 share register 0xE5 and are signed 12-bit: 0xE4..0xE6 = 14 3A 03, then F0 25 F0.
    const uint8_t h1[7] = {0x63, 0x01, 0x00, 0x14, 0x3A, 0x03, 0x1E};
    logic::Bme280Calib c;
    TEST_ASSERT_TRUE(logic::parseBme280Calib(a, h1, c));
    TEST_ASSERT_EQUAL(27504, c.t1);
    TEST_ASSERT_EQUAL(-1000, c.t3);
    TEST_ASSERT_EQUAL(36477, c.p1);
    TEST_ASSERT_EQUAL(-10685, c.p2);
    TEST_ASSERT_EQUAL(6000, c.p9);
    TEST_ASSERT_EQUAL(75, c.h1);
    TEST_ASSERT_EQUAL(355, c.h2);
    TEST_ASSERT_EQUAL(0x14A, c.h4);
    TEST_ASSERT_EQUAL(0x033, c.h5);
    TEST_ASSERT_EQUAL(30, c.h6);
    const uint8_t h2[7] = {0, 0, 0, 0xF0, 0x25, 0xF0, 0xE2};
    TEST_ASSERT_TRUE(logic::parseBme280Calib(a, h2, c));
    TEST_ASSERT_EQUAL(-251, c.h4);
    TEST_ASSERT_EQUAL(-254, c.h5);
    TEST_ASSERT_EQUAL(-30, c.h6);
    const uint8_t blank[26] = {};
    TEST_ASSERT_FALSE(logic::parseBme280Calib(blank, h1, c));
    for (uint8_t &x : a) x = 0xFF;
    TEST_ASSERT_FALSE(logic::parseBme280Calib(a, h1, c));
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
    RUN_TEST(test_battery_memory);
    RUN_TEST(test_power_signs);
    RUN_TEST(test_saturated_shunt_is_omitted);
    RUN_TEST(test_panel_voltage);
    RUN_TEST(test_bme280_reference_values);
    RUN_TEST(test_bme280_invalid_data);
    RUN_TEST(test_bme280_calibration_unpacking);
    RUN_TEST(test_debounce_counts_once_per_pulse);
    RUN_TEST(test_debounce_initial_level);
    RUN_TEST(test_debounce_anemometer_speed);
    RUN_TEST(test_anemometer_resting_closed);
    RUN_TEST(test_hold_detector);
    return UNITY_END();
}
