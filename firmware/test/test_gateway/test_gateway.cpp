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
    RUN_TEST(test_state_json);
    RUN_TEST(test_state_json_worst_case_fits);
    RUN_TEST(test_discovery_covers_every_field);
    RUN_TEST(test_discovery_payloads);
    return UNITY_END();
}
