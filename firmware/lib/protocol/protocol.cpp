#include "protocol.h"

#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace protocol {

const FieldSpec kFields[kFieldCount] = {
    {"t", &Telemetry::t, 1, -60.0f, 100.0f},
    {"rh", &Telemetry::rh, 1, 0.0f, 100.0f},
    {"p", &Telemetry::p, 1, 300.0f, 1200.0f},
    // Two decimals: one tipping-bucket pulse (0.4743 mm) would lose 5 % with a single one.
    {"rain", &Telemetry::rain, 2, 0.0f, 999.99f},
    {"rc", &Telemetry::rc, 0, 0.0f, 65535.0f},
    // Calibration of the station in mm per pulse: with rc it lets the gateway compute the rain.
    {"rk", &Telemetry::rk, 4, 0.01f, 10.0f},
    {"ws", &Telemetry::ws, 1, 0.0f, 99.9f},
    {"wg", &Telemetry::wg, 1, 0.0f, 99.9f},
    {"wd", &Telemetry::wd, 0, 0.0f, 360.0f},
    {"soil", &Telemetry::soil, 0, 0.0f, 100.0f},
    {"vbat", &Telemetry::vbat, 2, 0.0f, 9.99f},
    {"soc", &Telemetry::soc, 0, 0.0f, 100.0f},
    {"ibat", &Telemetry::ibat, 0, -9999.0f, 9999.0f},
    {"ipan", &Telemetry::ipan, 0, -9999.0f, 9999.0f},
    {"iload", &Telemetry::iload, 0, -9999.0f, 9999.0f},
    {"vp", &Telemetry::vp, 0, 0.0f, 286.0f},
};

const char *errorName(DecodeError e) {
    switch (e) {
        case DecodeError::Ok: return "ok";
        case DecodeError::BadLength: return "bad length";
        case DecodeError::BadJson: return "bad json";
        case DecodeError::BadType: return "bad type";
        case DecodeError::BadId: return "bad id";
        case DecodeError::BadVersion: return "bad fw";
        case DecodeError::BadSeq: return "bad seq";
        case DecodeError::BadField: return "bad field";
    }
    return "?";
}

bool isValidId(const char *id) {
    if (id == nullptr) {
        return false;
    }
    size_t n = 0;
    for (; id[n] != '\0'; ++n) {
        const char c = id[n];
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                        c == '-' || c == '_';
        if (!ok || n + 1 >= kIdSize) {
            return false;
        }
    }
    return n > 0;
}

namespace {

/// Firmware version: like an id, plus '.' and '+'.
bool isValidVersion(const char *s) {
    if (s == nullptr || s[0] == '\0' || strlen(s) >= kVersionSize) {
        return false;
    }
    for (; *s != '\0'; ++s) {
        const char c = *s;
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                        c == '-' || c == '_' || c == '.' || c == '+';
        if (!ok) {
            return false;
        }
    }
    return true;
}

/// Parse one complete JSON object of the expected type; validates "id" and "seq".
DecodeError parseCommon(const char *data, size_t len, const char *type, JsonDocument &doc) {
    if (data == nullptr || len == 0 || len > kMaxPayloadBytes) {
        return DecodeError::BadLength;
    }
    // ArduinoJson ignores trailing bytes: require the object to span the whole packet.
    if (data[0] != '{' || data[len - 1] != '}' || memchr(data, '\0', len) != nullptr) {
        return DecodeError::BadJson;
    }
    if (deserializeJson(doc, data, len, DeserializationOption::NestingLimit(1))) {
        return DecodeError::BadJson;
    }
    if (!doc["type"].is<const char *>() || strcmp(doc["type"].as<const char *>(), type) != 0) {
        return DecodeError::BadType;
    }
    if (!doc["id"].is<const char *>() || !isValidId(doc["id"].as<const char *>())) {
        return DecodeError::BadId;
    }
    if (!doc["seq"].is<uint32_t>() || doc["seq"].as<uint32_t>() == 0) {
        return DecodeError::BadSeq;
    }
    return DecodeError::Ok;
}

}  // namespace

size_t appendFields(const Telemetry &t, char *out, size_t cap) {
    size_t used = 0;
    if (cap == 0) {
        return 0;
    }
    out[0] = '\0';
    for (const FieldSpec &f : kFields) {
        const OptFloat &m = t.*(f.member);
        if (!m.present || !isfinite(m.value)) {
            continue;
        }
        float v = m.value;
        if (f.member == &Telemetry::rain && v > f.max) {
            v = f.max;  // an accumulated amount saturates: dropping it would lose the rain
        }
        if (v < f.min || v > f.max) {
            continue;
        }
        if (f.member == &Telemetry::wd && v >= 359.5f) {
            v = 0.0f;  // would be printed as 360
        }
        if (fabsf(v) < 0.5f * powf(10.0f, -static_cast<float>(f.decimals))) {
            v = 0.0f;  // avoids "-0.0"
        }
        const int n = snprintf(out + used, cap - used, ",\"%s\":%.*f", f.key, f.decimals,
                               static_cast<double>(v));
        if (n < 0 || static_cast<size_t>(n) >= cap - used) {
            return 0;
        }
        used += static_cast<size_t>(n);
    }
    return used;
}

size_t encodeTelemetry(const Telemetry &t, char *out, size_t cap) {
    if (out == nullptr || cap == 0 || !isValidId(t.id) || !isValidVersion(t.fw) || t.seq == 0) {
        return 0;
    }
    char fields[256];
    const size_t n_fields = appendFields(t, fields, sizeof(fields));
    if (n_fields == 0 && fields[0] != '\0') {
        return 0;
    }
    const int n = snprintf(out, cap, "{\"type\":\"data\",\"id\":\"%s\",\"fw\":\"%s\",\"seq\":%lu%s}", t.id,
                           t.fw, static_cast<unsigned long>(t.seq), fields);
    if (n < 0 || static_cast<size_t>(n) >= cap || static_cast<size_t>(n) > kMaxPayloadBytes) {
        out[0] = '\0';
        return 0;
    }
    return static_cast<size_t>(n);
}

DecodeError decodeTelemetry(const char *data, size_t len, Telemetry &out) {
    out = Telemetry{};
    JsonDocument doc;
    const DecodeError e = parseCommon(data, len, "data", doc);
    if (e != DecodeError::Ok) {
        return e;
    }
    if (!doc["fw"].is<const char *>() || !isValidVersion(doc["fw"].as<const char *>())) {
        return DecodeError::BadVersion;
    }
    snprintf(out.id, sizeof(out.id), "%s", doc["id"].as<const char *>());
    snprintf(out.fw, sizeof(out.fw), "%s", doc["fw"].as<const char *>());
    out.seq = doc["seq"].as<uint32_t>();
    for (const FieldSpec &f : kFields) {
        JsonVariantConst v = doc[f.key];
        if (v.isUnbound()) {
            continue;
        }
        if (!v.is<float>()) {
            return DecodeError::BadField;
        }
        const float x = v.as<float>();
        if (!isfinite(x) || x < f.min || x > f.max ||
            ((f.member == &Telemetry::rc || f.member == &Telemetry::vp) && x != floorf(x))) {
            return DecodeError::BadField;
        }
        (out.*(f.member)).set(x);
    }
    return DecodeError::Ok;
}

size_t encodeAck(const char *id, uint32_t seq, char *out, size_t cap) {
    if (out == nullptr || cap == 0 || !isValidId(id) || seq == 0) {
        return 0;
    }
    const int n = snprintf(out, cap, "{\"type\":\"ack\",\"id\":\"%s\",\"seq\":%lu}", id,
                           static_cast<unsigned long>(seq));
    return (n < 0 || static_cast<size_t>(n) >= cap) ? 0 : static_cast<size_t>(n);
}

DecodeError decodeAck(const char *data, size_t len, char *id_out, uint32_t &seq_out) {
    JsonDocument doc;
    const DecodeError e = parseCommon(data, len, "ack", doc);
    if (e != DecodeError::Ok) {
        return e;
    }
    snprintf(id_out, kIdSize, "%s", doc["id"].as<const char *>());
    seq_out = doc["seq"].as<uint32_t>();
    return DecodeError::Ok;
}

bool isAckFor(const char *data, size_t len, const char *id, uint32_t seq) {
    char got_id[kIdSize];
    uint32_t got_seq = 0;
    return decodeAck(data, len, got_id, got_seq) == DecodeError::Ok && got_seq == seq &&
           strcmp(got_id, id) == 0;
}

}  // namespace protocol
