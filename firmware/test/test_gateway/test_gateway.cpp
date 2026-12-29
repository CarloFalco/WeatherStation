/// @file test_gateway.cpp
/// @brief Duplicate filter, several stations, MQTT state and Home Assistant discovery.
#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <set>
#include <string>

#include "gateway_state.h"
#include "ha_discovery.h"
#include "rain.h"

using namespace logic;

void setUp() {}
void tearDown() {}

static protocol::Telemetry frame(const char *id, uint32_t seq, float rain = 0.0f) {
    protocol::Telemetry t;
    snprintf(t.id, sizeof(t.id), "%s", id);
    snprintf(t.fw, sizeof(t.fw), "4.0.0");
    t.seq = seq;
    t.t.set(21.4f);
    t.rain.set(rain);
    return t;
}

static bool isNew(StationTable &tab, const protocol::Telemetry &t, uint32_t now) {
    return tab.accept(t, -70.0f, 9.5f, now) == Accept::New;
}

void test_duplicates_by_seq() {
    StationTable tab;
    TEST_ASSERT_TRUE(isNew(tab, frame("a", 1, 0.5f), 1000));
    TEST_ASSERT_FALSE(isNew(tab, frame("a", 1, 0.5f), 1900));
    TEST_ASSERT_TRUE(isNew(tab, frame("a", 2, 0.5f), 601000));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, static_cast<float>(tab.find("a")->rain_total_mm));
}

void test_same_seq_from_different_stations() {
    StationTable tab;
    TEST_ASSERT_TRUE(isNew(tab, frame("a", 5), 1000));
    TEST_ASSERT_TRUE(isNew(tab, frame("b", 5), 1100));
    TEST_ASSERT_FALSE(isNew(tab, frame("a", 5), 1200));
    TEST_ASSERT_FALSE(isNew(tab, frame("b", 5), 1300));
}

void test_restarted_station_is_not_a_duplicate() {
    StationTable tab;
    TEST_ASSERT_TRUE(isNew(tab, frame("a", 1), 1000));
    TEST_ASSERT_TRUE(isNew(tab, frame("a", 1), 1000 + kDuplicateWindowMs));
}

void test_duplicate_across_millis_wrap() {
    StationTable tab;
    TEST_ASSERT_TRUE(isNew(tab, frame("a", 9), 0xFFFFFF00u));
    TEST_ASSERT_FALSE(isNew(tab, frame("a", 9), 500u));
}

void test_table_full_replaces_the_oldest() {
    StationTable tab;
    char id[8];
    for (unsigned i = 0; i < kMaxStations; ++i) {
        snprintf(id, sizeof(id), "s%u", i);
        isNew(tab, frame(id, 1), 1000 * (i + 1));
    }
    isNew(tab, frame("s0", 2), 20000);
    isNew(tab, frame("new", 1), 30000);
    TEST_ASSERT_NOT_NULL(tab.find("new"));
    TEST_ASSERT_NOT_NULL(tab.find("s0"));
    TEST_ASSERT_NULL(tab.find("s1"));
}

void test_pending_flags() {
    StationTable tab;
    isNew(tab, frame("a", 1), 1000);
    Station &s = *tab.find("a");
    TEST_ASSERT_TRUE(s.state_pending && s.discovery_pending);
    s.state_pending = s.discovery_pending = false;
    isNew(tab, frame("a", 1), 1500);  // duplicate: nothing to publish
    TEST_ASSERT_FALSE(s.state_pending || s.discovery_pending);
    isNew(tab, frame("a", 2), 60000);
    TEST_ASSERT_TRUE(s.state_pending);
    TEST_ASSERT_FALSE(s.discovery_pending);
    s.state_pending = false;
    tab.republishAll();
    TEST_ASSERT_TRUE(s.state_pending && s.discovery_pending);
}

void test_state_json() {
    StationTable tab;
    protocol::Telemetry t = frame("a", 3, 0.47f);
    tab.accept(t, -101.4f, -3.25f, 0);
    JsonDocument doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, tab.find("a")->state));
    TEST_ASSERT_EQUAL_STRING("a", doc["id"].as<const char *>());
    TEST_ASSERT_EQUAL(3, doc["seq"].as<int>());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 21.4f, doc["t"].as<float>());
    TEST_ASSERT_EQUAL(-101, doc["rssi"].as<int>());
    TEST_ASSERT_FLOAT_WITHIN(0.051f, -3.25f, doc["snr"].as<float>());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.47f, doc["rain_total"].as<float>());
    TEST_ASSERT_TRUE(doc["p"].isUnbound());  // absent field stays absent
}

/// Station side of the rain protocol, as in station/main.cpp.
struct FakeStation {
    float k;
    uint32_t pending = 0, seq = 0;
    uint16_t rc = 40000;  ///< Random after a power-on.

    explicit FakeStation(float mm_per_pulse) : k(mm_per_pulse) {}
    /// Count pulses, send a frame; `heard`: the gateway got it; `acked`: the station got the ACK.
    void cycle(StationTable &tab, uint32_t &now, uint32_t pulses, bool heard, bool acked, bool with_rc = true) {
        pending += pulses;
        rc = static_cast<uint16_t>(rc + pulses);
        const RainReport r = makeRainReport(pending, rc, k);
        protocol::Telemetry t = frame("a", ++seq, r.mm);
        if (with_rc) {
            t.rc.set(r.rc);
            t.rk.set(k);
        }
        char buf[256];  // through the codec, with its rounding
        const size_t n = protocol::encodeTelemetry(t, buf, sizeof(buf));
        TEST_ASSERT_EQUAL(0, static_cast<int>(protocol::decodeTelemetry(buf, n, t)));
        if (heard) {
            isNew(tab, t, now);
            isNew(tab, t, now + 900);  // the retry
        }
        if (heard && acked) pending -= r.pulses;
        now += 600000;
    }
    void powerLoss(uint16_t new_rc) {
        pending = seq = 0;
        rc = new_rc;
    }
};

static float total(StationTable &tab) {
    Station *s = tab.find("a");
    return s == nullptr ? 0.0f : static_cast<float>(s->rain_total_mm);
}

static uint32_t rnd(uint32_t n) {
    static uint32_t x = 12345;
    x = x * 1664525u + 1013904223u;
    return (x >> 16) % n;
}

static const float kCalibrations[] = {0.1f, 0.2f, 0.2794f, 0.35f, 0.4743f, 0.5f, 0.7f, 1.0f, 1.5f, 2.0f};

/// B3: 0.2 mm per pulse, 5 pulses in each frame, no ACK ever received: 8 mm, not 36.
void test_rain_all_acks_lost_other_calibration() {
    for (const float k : kCalibrations) {
        StationTable tab;
        uint32_t now = 1000;
        FakeStation s(k);
        for (int i = 0; i < 8; ++i) s.cycle(tab, now, 5, true, false);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, 40 * k, total(tab));
    }
}

/// Every pattern of 4 frames x {0, 1, 2, 5 pulses} x {ACK, ACK lost, frame lost}, no clean start.
void test_rain_exhaustive_short_sequences() {
    const uint32_t pulses[] = {0, 1, 2, 5};
    for (const float k : {0.2f, 1.5f}) {
        for (int code = 0; code < 12 * 12 * 12 * 12; ++code) {
            StationTable tab;
            uint32_t now = 1000, sum = 0, heard = 0;
            FakeStation s(k);
            for (int i = 0, x = code; i < 4; ++i, x /= 12) {
                const int mode = (x % 12) / 4;
                sum += pulses[x % 4];
                s.cycle(tab, now, pulses[x % 4], mode != 2, mode == 0);
                heard = mode != 2 ? sum : heard;
            }
            TEST_ASSERT_FLOAT_WITHIN(0.02f, static_cast<float>(heard) * k, total(tab));
        }
    }
}

/// Long random runs; the gateway restarts too (its total then starts from zero).
void test_rain_random_losses() {
    for (const float k : kCalibrations) {
        for (int run = 0; run < 20; ++run) {
            StationTable tab;
            uint32_t now = 1000, sum = 0;
            FakeStation s(k);
            for (int i = 0; i < 300; ++i) {
                const uint32_t n = rnd(3) == 0 ? rnd(30) : 0;
                sum += n;
                s.cycle(tab, now, n, rnd(5) != 0, rnd(3) != 0);
            }
            s.cycle(tab, now, 0, true, true);
            // Tolerance: float rounding, plus "rain" (two decimals) used for the first frame.
            TEST_ASSERT_FLOAT_WITHIN(0.02f + 1e-4f * static_cast<float>(sum) * k, static_cast<float>(sum) * k, total(tab));
        }
    }
}

void test_rain_station_restarts() {
    for (const float k : kCalibrations) {
        StationTable tab;
        uint32_t now = 1000, sum = 0;
        FakeStation s(k);
        for (int restart = 0; restart < 50; ++restart) {
            const int frames = 1 + static_cast<int>(rnd(5));
            for (int i = 0; i < frames; ++i) {
                const uint32_t n = rnd(8);
                sum += n;
                s.cycle(tab, now, n, true, true);
            }
            s.powerLoss(static_cast<uint16_t>(rnd(65536)));
        }
        TEST_ASSERT_FLOAT_WITHIN(0.3f, static_cast<float>(sum) * k, total(tab));
    }
}

/// N8: after a restart the first frames are lost, so seq is not lower than the last one heard.
void test_rain_station_restarted_with_higher_seq() {
    StationTable tab;
    uint32_t now = 1000;
    FakeStation s(0.4743f);
    s.cycle(tab, now, 0, true, true);
    s.cycle(tab, now, 1, true, true);
    s.powerLoss(12345);
    s.cycle(tab, now, 0, false, false);
    s.cycle(tab, now, 0, false, false);
    s.cycle(tab, now, 1, true, true);
    TEST_ASSERT_EQUAL_UINT32(3, s.seq);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 2 * 0.4743f, total(tab));
}

/// With the same rc and a lower seq the restart is recognised as well.
void test_rain_station_restarted_with_same_rc() {
    StationTable tab;
    uint32_t now = 1000;
    FakeStation s(0.4743f);
    for (int i = 0; i < 5; ++i) s.cycle(tab, now, 0, true, true);
    s.powerLoss(static_cast<uint16_t>(s.rc - 3));
    s.cycle(tab, now, 3, true, true);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 3 * 0.4743f, total(tab));
}

void test_rain_counter_wraps() {
    StationTable tab;
    uint32_t now = 1000;
    FakeStation s(0.4743f);
    s.rc = 65533;
    s.cycle(tab, now, 0, true, true);
    s.cycle(tab, now, 5, true, true);
    TEST_ASSERT_EQUAL_UINT16(2, s.rc);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 5 * 0.4743f, total(tab));
}

void test_rain_gateway_restarted() {
    uint32_t now = 1000;
    FakeStation s(0.2f);
    {
        StationTable before;
        s.cycle(before, now, 30, true, true);
    }
    StationTable tab;  // rc unknown: "rain" is used, the 30 delivered pulses are not added again
    s.cycle(tab, now, 2, true, false);
    s.cycle(tab, now, 3, true, false);
    s.cycle(tab, now, 0, true, true);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 5 * 0.2f, total(tab));
}

void test_rain_without_rc() {
    StationTable tab;
    uint32_t now = 1000;
    FakeStation s(0.4743f);
    s.cycle(tab, now, 2, true, true, false);
    s.cycle(tab, now, 3, true, true, false);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 5 * 0.4743f, total(tab));
    s.cycle(tab, now, 1, true, true);  // updated firmware
    s.cycle(tab, now, 1, true, true);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 7 * 0.4743f, total(tab));
}

/// N2: 2500 pulses do not fit in "rain" (999.99 mm): the rest arrives with the next frames.
void test_rain_beyond_the_field_limit() {
    for (const bool gateway_restarted : {false, true}) {
        StationTable tab;
        uint32_t now = 1000;
        FakeStation s(0.4743f);
        if (!gateway_restarted) s.cycle(tab, now, 0, true, true);
        s.cycle(tab, now, 2500, false, false);
        s.cycle(tab, now, 0, true, false);
        s.cycle(tab, now, 0, true, true);
        s.cycle(tab, now, 0, true, true);
        TEST_ASSERT_EQUAL_UINT32(0, s.pending);
        TEST_ASSERT_FLOAT_WITHIN(0.1f, 2500 * 0.4743f, total(tab));
    }
}

/// M1: a chattering contact makes the station omit "rain"; rc does not move for those pulses.
void test_rain_unknown_frames() {
    for (const bool gateway_knows : {false, true}) {
        StationTable tab;
        uint32_t now = 1000;
        FakeStation s(0.4743f);
        if (gateway_knows) s.cycle(tab, now, 0, true, true);
        s.cycle(tab, now, 4, false, false);  // lost: still pending
        for (int i = 0; i < 3; ++i) {
            protocol::Telemetry t = frame("a", ++s.seq);
            t.rain.present = false;
            t.rc.set(s.rc);
            t.rk.set(s.k);
            isNew(tab, t, now);
            now += 600000;
        }
        s.cycle(tab, now, 2, true, true);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, 6 * 0.4743f, total(tab));
    }
}

/// The same after a restart: rc is random and must not be taken for thousands of pulses.
void test_rain_unknown_after_station_restart() {
    StationTable tab;
    uint32_t now = 1000;
    FakeStation s(0.4743f);
    s.cycle(tab, now, 1, true, true);
    s.powerLoss(12345);
    s.cycle(tab, now, 0, false, false);
    protocol::Telemetry t = frame("a", ++s.seq);
    t.rain.present = false;
    t.rc.set(s.rc);
    t.rk.set(s.k);
    isNew(tab, t, now);
    now += 600000;
    s.cycle(tab, now, 2, true, true);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 3 * 0.4743f, total(tab));
}

void test_state_reports_only_the_new_rain() {
    StationTable tab;
    uint32_t now = 1000;
    FakeStation s(0.5f);
    s.cycle(tab, now, 0, true, true);
    s.cycle(tab, now, 2, true, false);
    s.cycle(tab, now, 1, true, true);
    JsonDocument doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, tab.find("a")->state));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, doc["rain"].as<float>());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.5f, doc["rain_total"].as<float>());
    TEST_ASSERT_EQUAL(40003, doc["rc"].as<int>());
}

/// "vp" is optional (older stations) and is published in volts.
void test_panel_voltage_in_volts() {
    for (const bool present : {true, false}) {
        StationTable tab;
        protocol::Telemetry t = frame("a", 3);
        if (present) t.vp.set(62);
        TEST_ASSERT_TRUE(isNew(tab, t, 0));
        JsonDocument doc;
        TEST_ASSERT_FALSE(deserializeJson(doc, tab.find("a")->state));
        TEST_ASSERT_EQUAL(!present, doc["vp"].isUnbound());
        if (present) TEST_ASSERT_FLOAT_WITHIN(1e-3f, 6.2f, doc["vp"].as<float>());
    }
}

/// The largest frame accepted by the decoder must fit in the MQTT buffer.
void test_state_json_worst_case_fits() {
    protocol::Telemetry t = frame("123456789012", 4294967295u);
    snprintf(t.fw, sizeof(t.fw), "4.0.0-alpha.12");
    for (const protocol::FieldSpec &f : protocol::kFields) {
        (t.*(f.member)).set(f.min < 0 ? f.min : f.max);
    }
    char buf[kStateJsonSize];
    TEST_ASSERT_GREATER_THAN(0, buildStateJson(t, -157.0f, -20.5f, 123456789.12, buf, sizeof(buf)));
}

void test_discovery_covers_every_field() {
    std::set<std::string> keys;
    for (const HaSensor &s : kHaSensors) {
        keys.insert(s.key);
    }
    TEST_ASSERT_EQUAL(kHaSensorCount, keys.size());
    for (const protocol::FieldSpec &f : protocol::kFields) {
        TEST_ASSERT_TRUE_MESSAGE(keys.count(f.key) == 1, f.key);
    }
    TEST_ASSERT_TRUE(keys.count("rssi") && keys.count("snr") && keys.count("rain_total"));
}

void test_discovery_payloads() {
    std::set<std::string> uids, topics;
    const char *id = "123456789012";
    for (const HaSensor &s : kHaSensors) {
        char json[kDiscoveryJsonSize], topic[kTopicSize], state[kTopicSize];
        TEST_ASSERT_GREATER_THAN(0, discoveryPayload(s, id, "4.0.0-alpha.12", json, sizeof(json)));
        TEST_ASSERT_GREATER_THAN(0, discoveryTopic(s, id, topic, sizeof(topic)));
        TEST_ASSERT_GREATER_THAN(0, stateTopic(id, state, sizeof(state)));
        JsonDocument doc;
        TEST_ASSERT_FALSE_MESSAGE(deserializeJson(doc, json), json);
        TEST_ASSERT_EQUAL_STRING(state, doc["state_topic"].as<const char *>());
        const std::string tpl = doc["value_template"].as<const char *>();
        TEST_ASSERT_TRUE(tpl == std::string("{{ value_json.") + s.key + " | default(none) }}");
        TEST_ASSERT_EQUAL_STRING(s.unit, doc["unit_of_measurement"].as<const char *>());
        TEST_ASSERT_EQUAL_STRING(kGatewayStatusTopic, doc["availability_topic"].as<const char *>());
        TEST_ASSERT_EQUAL_STRING("meteo_123456789012", doc["device"]["identifiers"][0].as<const char *>());
        TEST_ASSERT_EQUAL(s.device_class != nullptr, doc["device_class"].is<const char *>());
        TEST_ASSERT_EQUAL(s.state_class != nullptr, doc["state_class"].is<const char *>());
        uids.insert(doc["unique_id"].as<const char *>());
        topics.insert(topic);
    }
    TEST_ASSERT_EQUAL(kHaSensorCount, uids.size());
    TEST_ASSERT_EQUAL(kHaSensorCount, topics.size());
    TEST_ASSERT_TRUE(topics.count("homeassistant/sensor/123456789012/t/config") == 1);
    char tiny[20];
    TEST_ASSERT_EQUAL(0, discoveryPayload(kHaSensors[0], id, "1", tiny, sizeof(tiny)));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_duplicates_by_seq);
    RUN_TEST(test_same_seq_from_different_stations);
    RUN_TEST(test_restarted_station_is_not_a_duplicate);
    RUN_TEST(test_duplicate_across_millis_wrap);
    RUN_TEST(test_table_full_replaces_the_oldest);
    RUN_TEST(test_pending_flags);
    RUN_TEST(test_rain_all_acks_lost_other_calibration);
    RUN_TEST(test_rain_exhaustive_short_sequences);
    RUN_TEST(test_rain_random_losses);
    RUN_TEST(test_rain_station_restarts);
    RUN_TEST(test_rain_station_restarted_with_higher_seq);
    RUN_TEST(test_rain_station_restarted_with_same_rc);
    RUN_TEST(test_rain_counter_wraps);
    RUN_TEST(test_rain_gateway_restarted);
    RUN_TEST(test_rain_without_rc);
    RUN_TEST(test_rain_beyond_the_field_limit);
    RUN_TEST(test_rain_unknown_frames);
    RUN_TEST(test_rain_unknown_after_station_restart);
    RUN_TEST(test_state_reports_only_the_new_rain);
    RUN_TEST(test_state_json);
    RUN_TEST(test_panel_voltage_in_volts);
    RUN_TEST(test_state_json_worst_case_fits);
    RUN_TEST(test_discovery_covers_every_field);
    RUN_TEST(test_discovery_payloads);
    return UNITY_END();
}
