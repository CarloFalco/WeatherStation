#include "gateway_state.h"

#include <stdio.h>
#include <string.h>

namespace logic {

Station *StationTable::find(const char *id) {
    for (Station &s : slots_) {
        if (s.id[0] != '\0' && strcmp(s.id, id) == 0) {
            return &s;
        }
    }
    return nullptr;
}

Station &StationTable::findOrCreate(const char *id, uint32_t now_ms) {
    Station *known = find(id);
    if (known != nullptr) {
        return *known;
    }
    Station *victim = &slots_[0];
    for (Station &s : slots_) {
        if (s.id[0] == '\0') {
            victim = &s;
            break;
        }
        if (now_ms - s.last_ms > now_ms - victim->last_ms) {
            victim = &s;
        }
    }
    *victim = Station{};
    snprintf(victim->id, sizeof(victim->id), "%s", id);
    return *victim;
}

Accept StationTable::accept(const protocol::Telemetry &t, float rssi_dbm, float snr_db, uint32_t now_ms) {
    Station &s = findOrCreate(t.id, now_ms);
    if (s.last_seq == t.seq && now_ms - s.last_ms < kDuplicateWindowMs) {
        return Accept::Duplicate;
    }
    s.last_seq = t.seq;
    s.last_ms = now_ms;
    if (strcmp(s.fw, t.fw) != 0) {
        snprintf(s.fw, sizeof(s.fw), "%s", t.fw);
        s.discovery_pending = true;
    }
    protocol::Telemetry out = t;
    const float fresh = s.rain.update(t);  // without what a lost ACK made the station repeat
    s.rain_total_mm += static_cast<double>(fresh);
    if (t.rain.present) {
        out.rain.value = fresh;
    }
    s.state_pending = buildStateJson(out, rssi_dbm, snr_db, s.rain_total_mm, s.state, sizeof(s.state)) > 0;
    return Accept::New;
}

void StationTable::republishAll() {
    for (Station &s : slots_) {
        if (s.id[0] != '\0') {
            s.discovery_pending = true;
            s.state_pending = s.state[0] != '\0';
        }
    }
}

size_t buildStateJson(const protocol::Telemetry &t, float rssi_dbm, float snr_db, double rain_total_mm,
                      char *out, size_t cap) {
    // "vp" travels in tenths of a volt and is published in volts.
    protocol::Telemetry radio = t;
    radio.vp.present = false;
    char panel[16] = "";
    if (t.vp.present) {
        snprintf(panel, sizeof(panel), ",\"vp\":%.1f", static_cast<double>(t.vp.value) / 10.0);
    }
    char fields[256];
    if (protocol::appendFields(radio, fields, sizeof(fields)) == 0 && fields[0] != '\0') {
        return 0;
    }
    const int n = snprintf(out, cap,
                           "{\"id\":\"%s\",\"fw\":\"%s\",\"seq\":%lu%s%s,\"rssi\":%.0f,\"snr\":%.1f,"
                           "\"rain_total\":%.2f}",
                           t.id, t.fw, static_cast<unsigned long>(t.seq), fields, panel,
                           static_cast<double>(rssi_dbm), static_cast<double>(snr_db), rain_total_mm);
    if (n < 0 || static_cast<size_t>(n) >= cap) {
        out[0] = '\0';
        return 0;
    }
    return static_cast<size_t>(n);
}

}  // namespace logic
