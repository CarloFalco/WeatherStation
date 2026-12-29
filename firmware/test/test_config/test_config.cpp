/// @file test_config.cpp
/// @brief config.ini parsing, defaults, validation; retained state integrity.
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <fstream>
#include <sstream>
#include <string>

#include "config.h"
#include "rain.h"
#include "retained.h"

using logic::Config;

void setUp() {}
void tearDown() {}

static logic::ConfigReport parse(const std::string &s, Config &c) {
    return logic::parseConfig(s.data(), s.size(), c);
}

static void assertSame(const Config &a, const Config &b) {
    TEST_ASSERT_EQUAL_STRING(a.id, b.id);
    TEST_ASSERT_EQUAL_UINT32(a.interval_s, b.interval_s);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, a.rain_mm_per_pulse, b.rain_mm_per_pulse);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, a.wind_mps_per_hz, b.wind_mps_per_hz);
    TEST_ASSERT_EQUAL_UINT32(a.wind_window_ms, b.wind_window_ms);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, a.north_offset_deg, b.north_offset_deg);
    TEST_ASSERT_EQUAL(a.wind_dir_invert, b.wind_dir_invert);
    TEST_ASSERT_EQUAL(a.anemo_pullup_external, b.anemo_pullup_external);
    TEST_ASSERT_EQUAL(a.soil_raw_dry, b.soil_raw_dry);
    TEST_ASSERT_EQUAL(a.soil_raw_wet, b.soil_raw_wet);
    TEST_ASSERT_EQUAL(a.soil_raw_min, b.soil_raw_min);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, a.shunt_mohm, b.shunt_mohm);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, a.frequency_mhz, b.frequency_mhz);
    TEST_ASSERT_EQUAL_FLOAT(a.bandwidth_khz, b.bandwidth_khz);
    TEST_ASSERT_EQUAL(a.spreading_factor, b.spreading_factor);
    TEST_ASSERT_EQUAL(a.coding_rate, b.coding_rate);
    TEST_ASSERT_EQUAL(a.sync_word, b.sync_word);
    TEST_ASSERT_EQUAL(a.preamble, b.preamble);
    TEST_ASSERT_EQUAL(a.tx_power_dbm, b.tx_power_dbm);
    TEST_ASSERT_EQUAL(a.ack_window_ms, b.ack_window_ms);
}

/// Files saved by Windows Notepad: UTF-8 byte order mark, CRLF; long trailing comments.
void test_notepad_bom_and_long_comment() {
    Config c;
    auto r = parse("\xEF\xBB\xBF[station]\r\nid = orto\r\n", c);
    TEST_ASSERT_TRUE(r.id_accepted);
    TEST_ASSERT_EQUAL_UINT(0, r.rejected);
    TEST_ASSERT_EQUAL_STRING("orto", c.id);

    r = parse("[station]\nid = orto ; " + std::string(300, 'x') + "\n", c);
    TEST_ASSERT_TRUE(r.id_accepted);
    TEST_ASSERT_FALSE(r.critical_rejected);
    TEST_ASSERT_EQUAL_STRING("orto", c.id);

    // A value that is too long by itself is still refused.
    r = parse("[station]\nid = " + std::string(300, 'x') + "\n", c);
    TEST_ASSERT_TRUE(r.critical_rejected);
}

void test_empty_gives_defaults() {
    Config c;
    parse("", c);
    assertSame(Config{}, c);
    logic::parseConfig(nullptr, 10, c);
    assertSame(Config{}, c);
}

/// The file flashed on LittleFS must list every key with the compiled defaults.
void test_shipped_file_equals_defaults() {
    std::string path = __FILE__;
    path = path.substr(0, path.find_last_of("/\\")) + "/../../data/config.ini";
    std::ifstream f(path);
    if (!f.is_open()) f.open("data/config.ini");
    TEST_ASSERT_TRUE_MESSAGE(f.is_open(), path.c_str());
    std::stringstream ss;
    ss << f.rdbuf();
    Config c;
    const auto r = parse(ss.str(), c);
    TEST_ASSERT_EQUAL(20, r.accepted);
    TEST_ASSERT_EQUAL(0, r.rejected);
    TEST_ASSERT_EQUAL(0, r.unknown);
    assertSame(Config{}, c);
}

void test_values_comments_and_crlf() {
    Config c;
    const auto r = parse(
        "; comment\r\n[station]\r\n id = tetto_2 ; inline\r\ninterval_s=900\r\n\r\n# other\r\n"
        "[ sensors ]\r\nnorth_offset_deg = -12.5\r\nwind_dir_invert = 1\r\nsoil_raw_dry=1000\r\nsoil_raw_wet=2500\r\n"
        "[radio]\r\nsync_word = 0x34\r\ntx_power_dbm = 10",
        c);
    TEST_ASSERT_EQUAL(8, r.accepted);
    TEST_ASSERT_EQUAL(0, r.rejected);
    TEST_ASSERT_EQUAL_STRING("tetto_2", c.id);
    TEST_ASSERT_EQUAL_UINT32(900, c.interval_s);
    TEST_ASSERT_EQUAL_FLOAT(-12.5f, c.north_offset_deg);
    TEST_ASSERT_EQUAL(1, c.wind_dir_invert);
    TEST_ASSERT_EQUAL(1000, c.soil_raw_dry);
    TEST_ASSERT_EQUAL(2500, c.soil_raw_wet);
    TEST_ASSERT_EQUAL_HEX8(0x34, c.sync_word);
    TEST_ASSERT_EQUAL(10, c.tx_power_dbm);
}

void test_invalid_values_keep_defaults() {
    Config c;
    const auto r = parse(
        "[station]\nid = with space\ninterval_s = 5\n"
        "[sensors]\nrain_mm_per_pulse = abc\nwind_mps_per_hz = nan\nwind_window_ms = 3000x\nshunt_mohm = 0\n"
        "[radio]\nfrequency_mhz = 433\nbandwidth_khz = 200\nspreading_factor = 6\ntx_power_dbm = 20\n"
        "ack_window_ms =\nno equals sign\n[broken\n",
        c);
    TEST_ASSERT_EQUAL(0, r.accepted);
    TEST_ASSERT_EQUAL(13, r.rejected);
    TEST_ASSERT_EQUAL(2, r.first_bad_line);
    assertSame(Config{}, c);
}

/// Above 14 dBm the 3V3 rail may fall below the ESP32-C6 minimum with a flat battery.
void test_tx_power_is_limited_to_14_dbm() {
    for (int dbm = -5; dbm <= 25; ++dbm) {
        Config c;
        parse("[radio]\ntx_power_dbm = " + std::to_string(dbm) + "\n", c);
        TEST_ASSERT_EQUAL((dbm >= 2 && dbm <= 14) ? dbm : 14, c.tx_power_dbm);
    }
}

void test_anemometer_pull_up() {
    Config c;
    TEST_ASSERT_EQUAL(0, c.anemo_pullup_external);
    parse("[sensors]\nanemo_pullup = external\n", c);
    TEST_ASSERT_EQUAL(1, c.anemo_pullup_external);
    parse("[sensors]\nanemo_pullup = internal\n", c);
    TEST_ASSERT_EQUAL(0, c.anemo_pullup_external);
    const auto r = parse("[sensors]\nanemo_pullup = 100k\n", c);
    TEST_ASSERT_EQUAL(1, r.rejected);
    TEST_ASSERT_EQUAL(0, c.anemo_pullup_external);
}

/// D-033: 15-20 s with the default configuration.
void test_cycle_deadline() {
    Config c;
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(15000, logic::cycleDeadlineMs(c));
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(20000, logic::cycleDeadlineMs(c));
    TEST_ASSERT_EQUAL_UINT32(15568, logic::cycleDeadlineMs(c));  // stated in the README
}

void test_pulse_mirror() {
    logic::PulseMirror m = {0x5A5A5A5A, 0x5A5A5A5A};  // power-on garbage
    TEST_ASSERT_EQUAL_UINT32(0, m.recover());
    m.set(7);
    TEST_ASSERT_EQUAL_UINT32(7, m.recover());
    TEST_ASSERT_EQUAL_UINT32(0, m.recover());
}

/// C2: what is needed to transmit, and what may fall back to a default.
void test_usable_configuration() {
    Config c;
    TEST_ASSERT_FALSE(parse("", c).usable());
    TEST_ASSERT_FALSE(parse("[station]\ninterval_s = 600\n", c).usable());
    TEST_ASSERT_FALSE(parse("[station]\nid = tetto nord\n", c).usable());
    TEST_ASSERT_FALSE(parse("[station]\nid\n", c).usable());
    TEST_ASSERT_FALSE(parse("[sensors]\nid = orto\n", c).usable());
    TEST_ASSERT_TRUE(parse("[station]\nid = orto\n", c).usable());
    TEST_ASSERT_FALSE(parse("[station]\nid = orto\n[sensors]\nrain_mm_per_pulse = 50\n", c).usable());
    TEST_ASSERT_FALSE(parse("[station]\nid = orto\nrain_mm_per_pulse = 0.2\n", c).usable());
    TEST_ASSERT_TRUE(parse("[station]\nid = orto\n[sensors]\nshunt_mohm = 0\nidx = 3\n", c).usable());
}

void test_unknown_keys_and_sections_are_ignored() {
    Config c;
    const auto r = parse("id = x\n[station]\nfoo = 1\n[wifi]\nssid = y\n", c);
    TEST_ASSERT_EQUAL(3, r.unknown);
    assertSame(Config{}, c);
}

void test_binary_garbage_is_harmless() {
    std::string s;
    for (int i = 0; i < 4096; ++i) s += static_cast<char>((i * 7919) >> 3);
    Config c;
    parse(s, c);
    assertSame(Config{}, c);
}

void test_degenerate_soil_calibration() {
    Config c;
    const auto r = parse("[sensors]\nsoil_raw_dry = 2000\nsoil_raw_wet = 2000\n", c);
    TEST_ASSERT_EQUAL(1, r.rejected);
    TEST_ASSERT_EQUAL(3000, c.soil_raw_dry);
    TEST_ASSERT_EQUAL(1300, c.soil_raw_wet);
    parse("[sensors]\nsoil_raw_min = 1400\n", c);  // above the wet point: everything would be rejected
    TEST_ASSERT_EQUAL(200, c.soil_raw_min);
}

void test_format_round_trip() {
    Config a;
    snprintf(a.id, sizeof(a.id), "orto");
    a.interval_s = 1200;
    a.north_offset_deg = 123.4f;
    a.wind_dir_invert = 1;
    a.anemo_pullup_external = 1;
    a.shunt_mohm = 50.0f;
    char buf[1024];
    const size_t n = logic::formatConfig(a, buf, sizeof(buf));
    TEST_ASSERT_GREATER_THAN(0, n);
    Config b;
    const auto r = logic::parseConfig(buf, n, b);
    TEST_ASSERT_EQUAL(20, r.accepted);
    TEST_ASSERT_EQUAL(0, r.rejected);
    assertSame(a, b);
    TEST_ASSERT_EQUAL(0, logic::formatConfig(a, buf, 100));
}

void test_period_respects_duty_cycle() {
    Config c;
    TEST_ASSERT_EQUAL_UINT32(600, logic::effectivePeriodS(c));
    c.interval_s = 60;
    TEST_ASSERT_EQUAL_UINT32(78, logic::effectivePeriodS(c));  // 2 x 389.4 ms at 1 %
    c.interval_s = 600;
    c.spreading_factor = 12;
    TEST_ASSERT_GREATER_THAN_UINT32(1400, logic::effectivePeriodS(c));
}

void test_retained_round_trip_and_corruption() {
    logic::RetainedBlock block;
    memset(&block, 0xA5, sizeof(block));  // power-on garbage
    logic::RetainedData d;
    d.rain_pending = 99;
    TEST_ASSERT_FALSE(logic::loadRetained(block, d));
    TEST_ASSERT_EQUAL_UINT32(0, d.rain_pending);
    d.rain_pending = 12;
    d.seq = 345;
    d.next_cycle_us = 9876543210LL;
    snprintf(d.config.id, sizeof(d.config.id), "abc");
    logic::saveRetained(block, d);
    logic::RetainedData e;
    TEST_ASSERT_TRUE(logic::loadRetained(block, e));
    TEST_ASSERT_EQUAL_UINT32(12, e.rain_pending);
    TEST_ASSERT_EQUAL_UINT32(345, e.seq);
    TEST_ASSERT_TRUE(e.next_cycle_us == 9876543210LL);
    TEST_ASSERT_EQUAL_STRING("abc", e.config.id);
    for (size_t i = 0; i < sizeof(block.data); ++i) {
        block.data[i] ^= 0x10;
        TEST_ASSERT_FALSE(logic::loadRetained(block, e));
        block.data[i] ^= 0x10;
    }
    TEST_ASSERT_TRUE(logic::loadRetained(block, e));
}

void test_crc32_and_seq() {
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, logic::crc32("123456789", 9));
    TEST_ASSERT_EQUAL_UINT32(1, logic::nextSeq(0));
    TEST_ASSERT_EQUAL_UINT32(1, logic::nextSeq(0xFFFFFFFFu));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_empty_gives_defaults);
    RUN_TEST(test_shipped_file_equals_defaults);
    RUN_TEST(test_values_comments_and_crlf);
    RUN_TEST(test_invalid_values_keep_defaults);
    RUN_TEST(test_tx_power_is_limited_to_14_dbm);
    RUN_TEST(test_anemometer_pull_up);
    RUN_TEST(test_cycle_deadline);
    RUN_TEST(test_pulse_mirror);
    RUN_TEST(test_usable_configuration);
    RUN_TEST(test_unknown_keys_and_sections_are_ignored);
    RUN_TEST(test_binary_garbage_is_harmless);
    RUN_TEST(test_degenerate_soil_calibration);
    RUN_TEST(test_notepad_bom_and_long_comment);
    RUN_TEST(test_format_round_trip);
    RUN_TEST(test_period_respects_duty_cycle);
    RUN_TEST(test_retained_round_trip_and_corruption);
    RUN_TEST(test_crc32_and_seq);
    return UNITY_END();
}
