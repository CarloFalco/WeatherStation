/// @file test_protocol.cpp
/// @brief LoRa protocol v2: round trip, missing fields, corruption, maximum length.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <string>

#include "protocol.h"

using namespace protocol;

void setUp() {}
void tearDown() {}

static Telemetry sample() {
    Telemetry t;
    strcpy(t.id, "ws-01");
    strcpy(t.fw, "4.0.0");
    t.seq = 1;
    t.t.set(21.4f);
    t.rh.set(63.0f);
    t.p.set(1013.2f);
    t.rain.set(0.6f);
    t.rc.set(1234);
    t.rk.set(0.4743f);
    t.ws.set(3.2f);
    t.wg.set(5.1f);
    t.wd.set(270);
    t.soil.set(42);
    t.vbat.set(3.98f);
    t.soc.set(87);
    t.ibat.set(-5);
    t.ipan.set(120);
    t.iload.set(3);
    t.vp.set(62);
    return t;
}

static DecodeError decode(const std::string &s, Telemetry &out) {
    return decodeTelemetry(s.data(), s.size(), out);
}

void test_encode_matches_spec() {
    char buf[256];
    const size_t n = encodeTelemetry(sample(), buf, sizeof(buf));
    // Spec 03 example.
    TEST_ASSERT_EQUAL_STRING(
        "{\"type\":\"data\",\"id\":\"ws-01\",\"fw\":\"4.0.0\",\"seq\":1,\"t\":21.4,\"rh\":63.0,"
        "\"p\":1013.2,\"rain\":0.60,\"rc\":1234,\"rk\":0.4743,\"ws\":3.2,\"wg\":5.1,\"wd\":270,\"soil\":42,\"vbat\":3.98,"
        "\"soc\":87,\"ibat\":-5,\"ipan\":120,\"iload\":3,\"vp\":62}",
        buf);
    TEST_ASSERT_EQUAL(strlen(buf), n);
}

void test_round_trip_all_fields() {
    char buf[256];
    const Telemetry a = sample();
    const size_t n = encodeTelemetry(a, buf, sizeof(buf));
    Telemetry b;
    TEST_ASSERT_EQUAL(static_cast<int>(DecodeError::Ok), static_cast<int>(decodeTelemetry(buf, n, b)));
    TEST_ASSERT_EQUAL_STRING(a.id, b.id);
    TEST_ASSERT_EQUAL_STRING(a.fw, b.fw);
    TEST_ASSERT_EQUAL_UINT32(a.seq, b.seq);
    for (const FieldSpec &f : kFields) {
        TEST_ASSERT_TRUE_MESSAGE((b.*(f.member)).present, f.key);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.051f, (a.*(f.member)).value, (b.*(f.member)).value, f.key);
    }
}

void test_decode_spec_example() {
    Telemetry t;
    const std::string s =
        R"({"type":"data","id":"ws-01","fw":"4.0.0","seq":1,"t":21.4,"rh":63.0,"p":1013.2,"rain":0.60,"rc":1234,"rk":0.4743,"ws":3.2,"wg":5.1,"wd":270,"soil":42,"vbat":3.98,"soc":87,"ibat":-5,"ipan":120,"iload":3,"vp":62})";
    TEST_ASSERT_EQUAL(static_cast<int>(DecodeError::Ok), static_cast<int>(decode(s, t)));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.6f, t.rain.value);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f, t.ibat.value);
}

void test_each_missing_field_is_omitted() {
    for (const FieldSpec &f : kFields) {
        Telemetry a = sample();
        (a.*(f.member)).present = false;
        char buf[256];
        const size_t n = encodeTelemetry(a, buf, sizeof(buf));
        TEST_ASSERT_GREATER_THAN(0, n);
        const std::string key = std::string("\"") + f.key + "\"";
        TEST_ASSERT_NULL_MESSAGE(strstr(buf, key.c_str()), f.key);
        Telemetry b;
        TEST_ASSERT_EQUAL(static_cast<int>(DecodeError::Ok), static_cast<int>(decodeTelemetry(buf, n, b)));
        for (const FieldSpec &g : kFields) {
            TEST_ASSERT_EQUAL_MESSAGE(g.member != f.member, (b.*(g.member)).present, g.key);
        }
    }
}

void test_no_sensor_at_all() {
    Telemetry a;
    strcpy(a.id, "x");
    strcpy(a.fw, "4.0.0");
    a.seq = 7;
    char buf[256];
    TEST_ASSERT_GREATER_THAN(0, encodeTelemetry(a, buf, sizeof(buf)));
    TEST_ASSERT_EQUAL_STRING("{\"type\":\"data\",\"id\":\"x\",\"fw\":\"4.0.0\",\"seq\":7}", buf);
}

void test_invalid_values_are_omitted_not_invented() {
    Telemetry a = sample();
    a.t.set(NAN);
    a.p.set(INFINITY);
    a.rh.set(140.0f);
    a.vbat.set(-1.0f);
    char buf[256];
    TEST_ASSERT_GREATER_THAN(0, encodeTelemetry(a, buf, sizeof(buf)));
    TEST_ASSERT_NULL(strstr(buf, "\"t\":"));
    TEST_ASSERT_NULL(strstr(buf, "\"p\":"));
    TEST_ASSERT_NULL(strstr(buf, "\"rh\":"));
    TEST_ASSERT_NULL(strstr(buf, "\"vbat\":"));
}

void test_formatting_edges() {
    Telemetry a = sample();
    a.t.set(-0.04f);
    a.wd.set(359.7f);
    a.rain.set(50000.0f);
    char buf[256];
    TEST_ASSERT_GREATER_THAN(0, encodeTelemetry(a, buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"t\":0.0,"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"wd\":0,"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"rain\":999.99,"));
}

/// Longest text every field can produce, with the longest id, fw and seq.
void test_maximum_length_fits() {
    Telemetry a = sample();
    strcpy(a.id, "station-1234");
    strcpy(a.fw, "4.0.0-alpha.12");
    TEST_ASSERT_EQUAL(kIdSize - 1, strlen(a.id));
    TEST_ASSERT_EQUAL(kVersionSize - 1, strlen(a.fw));
    a.seq = 4294967295u;
    for (const FieldSpec &f : kFields) {
        char lo[24], hi[24];
        snprintf(lo, sizeof(lo), "%.*f", f.decimals, static_cast<double>(f.min));
        snprintf(hi, sizeof(hi), "%.*f", f.decimals, static_cast<double>(f.max));
        (a.*(f.member)).set(strlen(lo) > strlen(hi) ? f.min : f.max);
    }
    a.wd.set(359.0f);
    char buf[300];
    const size_t n = encodeTelemetry(a, buf, sizeof(buf));
    char msg[48];
    snprintf(msg, sizeof(msg), "worst case length: %d bytes", static_cast<int>(n));
    TEST_MESSAGE(msg);
    TEST_ASSERT_GREATER_THAN(0, n);
    TEST_ASSERT_LESS_OR_EQUAL(kMaxPayloadBytes, n);
    TEST_ASSERT_EQUAL(255, kMaxPayloadBytes);
    TEST_ASSERT_EQUAL(255, n);  // stated in spec 03
    char exact[kMaxPayloadBytes + 1];  // buffer of station/main.cpp: room for the terminator only
    TEST_ASSERT_EQUAL(255, encodeTelemetry(a, exact, sizeof(exact)));
    TEST_ASSERT_EQUAL('\0', exact[255]);
    TEST_ASSERT_EQUAL(0, encodeTelemetry(a, exact, sizeof(exact) - 1));  // never truncated
    Telemetry b;
    TEST_ASSERT_EQUAL(static_cast<int>(DecodeError::Ok), static_cast<int>(decodeTelemetry(buf, n, b)));
}

void test_encode_rejects_bad_header_and_small_buffer() {
    char buf[256];
    Telemetry a = sample();
    a.seq = 0;
    TEST_ASSERT_EQUAL(0, encodeTelemetry(a, buf, sizeof(buf)));
    a = sample();
    strcpy(a.id, "a\"b");
    TEST_ASSERT_EQUAL(0, encodeTelemetry(a, buf, sizeof(buf)));
    a = sample();
    a.fw[0] = '\0';
    TEST_ASSERT_EQUAL(0, encodeTelemetry(a, buf, sizeof(buf)));
    const size_t full = encodeTelemetry(sample(), buf, sizeof(buf));
    char small[256];
    for (size_t cap = 0; cap <= full; ++cap) {
        TEST_ASSERT_EQUAL(0, encodeTelemetry(sample(), small, cap));
    }
    TEST_ASSERT_EQUAL(full, encodeTelemetry(sample(), small, full + 1));
}

void test_truncated_messages_are_rejected() {
    char buf[256];
    const size_t n = encodeTelemetry(sample(), buf, sizeof(buf));
    Telemetry t;
    for (size_t i = 0; i < n; ++i) {
        TEST_ASSERT_NOT_EQUAL(static_cast<int>(DecodeError::Ok), static_cast<int>(decodeTelemetry(buf, i, t)));
    }
}

void test_corrupted_messages_are_rejected() {
    Telemetry t;
    struct Case {
        const char *text;
        DecodeError expected;
    };
    const Case cases[] = {
        {"", DecodeError::BadLength},
        {"garbage", DecodeError::BadJson},
        {"[1,2]", DecodeError::BadJson},
        {"{}", DecodeError::BadType},
        {R"({"type":"ack","id":"a","seq":1})", DecodeError::BadType},
        {R"({"type":5,"id":"a","fw":"1","seq":1})", DecodeError::BadType},
        {R"({"type":"data","fw":"1","seq":1})", DecodeError::BadId},
        {R"({"type":"data","id":"","fw":"1","seq":1})", DecodeError::BadId},
        {R"({"type":"data","id":"a/b","fw":"1","seq":1})", DecodeError::BadId},
        {R"({"type":"data","id":"1234567890123","fw":"1","seq":1})", DecodeError::BadId},
        {R"({"type":"data","id":12,"fw":"1","seq":1})", DecodeError::BadId},
        {R"({"type":"data","id":"a","seq":1})", DecodeError::BadVersion},
        {R"({"type":"data","id":"a","fw":"1\"","seq":1})", DecodeError::BadVersion},
        {R"({"type":"data","id":"a","fw":"1"})", DecodeError::BadSeq},
        {R"({"type":"data","id":"a","fw":"1","seq":0})", DecodeError::BadSeq},
        {R"({"type":"data","id":"a","fw":"1","seq":-3})", DecodeError::BadSeq},
        {R"({"type":"data","id":"a","fw":"1","seq":"1"})", DecodeError::BadSeq},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"t":"21"})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"t":null})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"t":true})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"rh":250})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"rc":65536})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"vp":287})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"vp":6.2})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"rk":0})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"rc":-1})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"rc":1.5})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"t":1e40})", DecodeError::BadField},
        {R"({"type":"data","id":"a","fw":"1","seq":1,"t":{"x":1}})", DecodeError::BadJson},
        {R"({"type":"data","id":"a","fw":"1","seq":1,,"t":1})", DecodeError::BadJson},
    };
    for (const Case &c : cases) {
        TEST_ASSERT_EQUAL_STRING_MESSAGE(errorName(c.expected), errorName(decode(c.text, t)), c.text);
    }
    std::string nul = R"({"type":"data","id":"a","fw":"1","seq":1})";
    nul[10] = '\0';
    TEST_ASSERT_EQUAL_STRING("bad json", errorName(decode(nul, t)));
}

void test_too_long_is_rejected() {
    std::string s = R"({"type":"data","id":"a","fw":"1","seq":1,"x":")";
    s += std::string(kMaxPayloadBytes + 1 - s.size() - 2, 'x') + "\"}";
    TEST_ASSERT_EQUAL(kMaxPayloadBytes + 1, s.size());
    Telemetry t;
    TEST_ASSERT_EQUAL_STRING("bad length", errorName(decode(s, t)));
    s.erase(60, 1);
    TEST_ASSERT_EQUAL_STRING("ok", errorName(decode(s, t)));  // unknown keys are ignored
}

/// Flip every byte to every value: the decoder must never crash nor yield an unsafe id.
void test_fuzz_single_byte() {
    char buf[256];
    const size_t n = encodeTelemetry(sample(), buf, sizeof(buf));
    for (size_t i = 0; i < n; ++i) {
        const char saved = buf[i];
        for (int v = 0; v < 256; ++v) {
            buf[i] = static_cast<char>(v);
            Telemetry t;
            if (decodeTelemetry(buf, n, t) == DecodeError::Ok) {
                TEST_ASSERT_TRUE(isValidId(t.id));
                TEST_ASSERT_GREATER_THAN_UINT32(0, t.seq);
            }
        }
        buf[i] = saved;
    }
}

void test_ack_round_trip() {
    char buf[96];
    const size_t n = encodeAck("ws-01", 1, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_STRING("{\"type\":\"ack\",\"id\":\"ws-01\",\"seq\":1}", buf);
    char id[kIdSize];
    uint32_t seq = 0;
    TEST_ASSERT_EQUAL_STRING("ok", errorName(decodeAck(buf, n, id, seq)));
    TEST_ASSERT_EQUAL_STRING("ws-01", id);
    TEST_ASSERT_EQUAL_UINT32(1, seq);
}

void test_ack_only_for_this_station_and_seq() {
    char buf[96];
    const size_t n = encodeAck("ws-01", 41, buf, sizeof(buf));
    TEST_ASSERT_TRUE(isAckFor(buf, n, "ws-01", 41));
    TEST_ASSERT_FALSE(isAckFor(buf, n, "ws-01", 42));
    TEST_ASSERT_FALSE(isAckFor(buf, n, "ws-02", 41));
    TEST_ASSERT_FALSE(isAckFor(buf, n - 1, "ws-01", 41));
    char data[256];
    const size_t m = encodeTelemetry(sample(), data, sizeof(data));
    TEST_ASSERT_FALSE(isAckFor(data, m, "ws-01", 1));
    TEST_ASSERT_EQUAL(0, encodeAck("bad id", 1, buf, sizeof(buf)));
    TEST_ASSERT_EQUAL(0, encodeAck("ws-01", 1, buf, 10));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_encode_matches_spec);
    RUN_TEST(test_round_trip_all_fields);
    RUN_TEST(test_decode_spec_example);
    RUN_TEST(test_each_missing_field_is_omitted);
    RUN_TEST(test_no_sensor_at_all);
    RUN_TEST(test_invalid_values_are_omitted_not_invented);
    RUN_TEST(test_formatting_edges);
    RUN_TEST(test_maximum_length_fits);
    RUN_TEST(test_encode_rejects_bad_header_and_small_buffer);
    RUN_TEST(test_truncated_messages_are_rejected);
    RUN_TEST(test_corrupted_messages_are_rejected);
    RUN_TEST(test_too_long_is_rejected);
    RUN_TEST(test_fuzz_single_byte);
    RUN_TEST(test_ack_round_trip);
    RUN_TEST(test_ack_only_for_this_station_and_seq);
    return UNITY_END();
}
