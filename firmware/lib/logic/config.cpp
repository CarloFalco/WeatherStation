#include "config.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "schedule.h"

namespace logic {

namespace {

enum class Set : uint8_t { Ok, Bad, Unknown };

/// Strip leading and trailing blanks in place.
char *trim(char *s) {
    while (isspace(static_cast<unsigned char>(*s))) {
        ++s;
    }
    char *end = s + strlen(s);
    while (end > s && isspace(static_cast<unsigned char>(end[-1]))) {
        --end;
    }
    *end = '\0';
    return s;
}

/// Parse a whole string as a decimal number inside [min, max].
bool parseFloat(const char *s, float min, float max, float &out) {
    char *end = nullptr;
    const float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v) || v < min || v > max) {
        return false;
    }
    out = v;
    return true;
}

/// Parse a whole string as an integer (decimal, or hexadecimal with 0x) inside [min, max].
template <typename T>
bool parseInt(const char *s, long min, long max, T &out) {
    char *end = nullptr;
    const bool hex = s[0] == '0' && (s[1] == 'x' || s[1] == 'X');
    const long v = strtol(s, &end, hex ? 16 : 10);
    if (end == s || *end != '\0' || v < min || v > max) {
        return false;
    }
    out = static_cast<T>(v);
    return true;
}

/// True if the line is about this key, whatever follows it.
bool isAbout(const char *line, const char *key) {
    const size_t n = strlen(key);
    const char next = strncmp(line, key, n) == 0 ? line[n] : 'x';
    return next == '\0' || next == '=' || isspace(static_cast<unsigned char>(next));
}

Set result(bool ok) {
    return ok ? Set::Ok : Set::Bad;
}

Set setStation(Config &c, const char *key, const char *v) {
    if (strcmp(key, "id") == 0) {
        if (!protocol::isValidId(v)) {
            return Set::Bad;
        }
        snprintf(c.id, sizeof(c.id), "%s", v);
        return Set::Ok;
    }
    if (strcmp(key, "interval_s") == 0) return result(parseInt(v, 60, 86400, c.interval_s));
    return Set::Unknown;
}

Set setSensors(Config &c, const char *key, const char *v) {
    if (strcmp(key, "rain_mm_per_pulse") == 0) return result(parseFloat(v, 0.01f, 10.0f, c.rain_mm_per_pulse));
    if (strcmp(key, "wind_mps_per_hz") == 0) return result(parseFloat(v, 0.001f, 20.0f, c.wind_mps_per_hz));
    if (strcmp(key, "wind_window_ms") == 0) return result(parseInt(v, 1000, 10000, c.wind_window_ms));
    if (strcmp(key, "north_offset_deg") == 0) return result(parseFloat(v, -360.0f, 360.0f, c.north_offset_deg));
    if (strcmp(key, "wind_dir_invert") == 0) return result(parseInt(v, 0, 1, c.wind_dir_invert));
    if (strcmp(key, "anemo_pullup") == 0) {
        const bool external = strcmp(v, "external") == 0;
        if (!external && strcmp(v, "internal") != 0) {
            return Set::Bad;
        }
        c.anemo_pullup_external = external ? 1 : 0;
        return Set::Ok;
    }
    if (strcmp(key, "soil_raw_dry") == 0) return result(parseInt(v, 1, 4094, c.soil_raw_dry));
    if (strcmp(key, "soil_raw_wet") == 0) return result(parseInt(v, 1, 4094, c.soil_raw_wet));
    if (strcmp(key, "soil_raw_min") == 0) return result(parseInt(v, 0, 4094, c.soil_raw_min));
    if (strcmp(key, "shunt_mohm") == 0) return result(parseFloat(v, 1.0f, 1000.0f, c.shunt_mohm));
    return Set::Unknown;
}

Set setRadio(Config &c, const char *key, const char *v) {
    if (strcmp(key, "frequency_mhz") == 0) return result(parseFloat(v, 868.0f, 868.6f, c.frequency_mhz));
    if (strcmp(key, "bandwidth_khz") == 0) {
        float bw = 0.0f;
        if (!parseFloat(v, 125.0f, 250.0f, bw) || (bw != 125.0f && bw != 250.0f)) {
            return Set::Bad;
        }
        c.bandwidth_khz = bw;
        return Set::Ok;
    }
    if (strcmp(key, "spreading_factor") == 0) return result(parseInt(v, 7, 12, c.spreading_factor));
    if (strcmp(key, "coding_rate") == 0) return result(parseInt(v, 5, 8, c.coding_rate));
    if (strcmp(key, "sync_word") == 0) return result(parseInt(v, 0, 255, c.sync_word));
    if (strcmp(key, "preamble") == 0) return result(parseInt(v, 6, 64, c.preamble));
    if (strcmp(key, "tx_power_dbm") == 0) return result(parseInt(v, 2, 14, c.tx_power_dbm));
    if (strcmp(key, "ack_window_ms") == 0) return result(parseInt(v, 100, 5000, c.ack_window_ms));
    return Set::Unknown;
}

}  // namespace

ConfigReport parseConfig(const char *text, size_t len, Config &out) {
    out = Config{};
    ConfigReport rep;
    char section[16] = "";
    char line[128];
    size_t pos = 0;
    uint16_t line_no = 0;

    // UTF-8 byte order mark, added by some Windows editors
    if (text != nullptr && len >= 3 && memcmp(text, "\xEF\xBB\xBF", 3) == 0) {
        pos = 3;
    }

    while (text != nullptr && pos < len) {
        ++line_no;
        size_t n = 0;
        bool too_long = false;
        bool comment = false;  // the rest of the line is dropped, whatever its length
        while (pos < len && text[pos] != '\n') {
            comment = comment || text[pos] == ';' || text[pos] == '#';
            if (comment) {
                // skip
            } else if (n < sizeof(line) - 1) {
                line[n++] = text[pos];
            } else {
                too_long = true;
            }
            ++pos;
        }
        ++pos;  // newline
        line[n] = '\0';

        char *s = trim(line);
        if (*s == '\0') {
            continue;
        }
        Set r = Set::Bad;
        const bool about_id = isAbout(s, "id");
        const bool critical = about_id || isAbout(s, "rain_mm_per_pulse");
        if (!too_long && *s == '[') {
            char *close = strchr(s, ']');
            if (close != nullptr) {
                *close = '\0';
                snprintf(section, sizeof(section), "%.15s", trim(s + 1));
                continue;
            }
        } else if (!too_long) {
            char *eq = strchr(s, '=');
            if (eq != nullptr) {
                *eq = '\0';
                const char *key = trim(s);
                const char *value = trim(eq + 1);
                if (strcmp(section, "station") == 0) {
                    r = setStation(out, key, value);
                } else if (strcmp(section, "sensors") == 0) {
                    r = setSensors(out, key, value);
                } else if (strcmp(section, "radio") == 0) {
                    r = setRadio(out, key, value);
                } else {
                    r = Set::Unknown;
                }
            }
        }
        // Also in the wrong section or without '=': the user meant to set it.
        rep.critical_rejected = rep.critical_rejected || (critical && r != Set::Ok);
        rep.id_accepted = rep.id_accepted || (about_id && r == Set::Ok);
        if (r == Set::Ok) {
            ++rep.accepted;
        } else if (r == Set::Unknown) {
            ++rep.unknown;
        } else {
            ++rep.rejected;
            if (rep.first_bad_line == 0) {
                rep.first_bad_line = line_no;
            }
        }
    }
    if (abs(static_cast<int>(out.soil_raw_dry) - static_cast<int>(out.soil_raw_wet)) < 50 ||
        out.soil_raw_min >= out.soil_raw_dry || out.soil_raw_min >= out.soil_raw_wet) {
        const Config def;
        out.soil_raw_dry = def.soil_raw_dry;
        out.soil_raw_wet = def.soil_raw_wet;
        out.soil_raw_min = def.soil_raw_min;
        ++rep.rejected;
    }
    return rep;
}

size_t formatConfig(const Config &c, char *out, size_t cap) {
    const int n = snprintf(
        out, cap,
        "; WeatherStation configuration (defaults restored by the reset button)\n"
        "[station]\nid = %s\ninterval_s = %lu\n"
        "[sensors]\nrain_mm_per_pulse = %.4f\nwind_mps_per_hz = %.4f\nwind_window_ms = %lu\n"
        "north_offset_deg = %.1f\nwind_dir_invert = %u\nanemo_pullup = %s\nsoil_raw_dry = %u\nsoil_raw_wet = %u\n"
        "soil_raw_min = %u\n"
        "shunt_mohm = %.2f\n"
        "[radio]\nfrequency_mhz = %.3f\nbandwidth_khz = %.0f\nspreading_factor = %u\n"
        "coding_rate = %u\nsync_word = 0x%02X\npreamble = %u\ntx_power_dbm = %d\nack_window_ms = %u\n",
        c.id, static_cast<unsigned long>(c.interval_s), static_cast<double>(c.rain_mm_per_pulse),
        static_cast<double>(c.wind_mps_per_hz), static_cast<unsigned long>(c.wind_window_ms),
        static_cast<double>(c.north_offset_deg), c.wind_dir_invert, c.anemo_pullup_external != 0 ? "external" : "internal", c.soil_raw_dry, c.soil_raw_wet, c.soil_raw_min,
        static_cast<double>(c.shunt_mohm), static_cast<double>(c.frequency_mhz),
        static_cast<double>(c.bandwidth_khz), c.spreading_factor, c.coding_rate, c.sync_word, c.preamble,
        c.tx_power_dbm, c.ack_window_ms);
    return (n < 0 || static_cast<size_t>(n) >= cap) ? 0 : static_cast<size_t>(n);
}

uint32_t cycleDeadlineMs(const Config &c) {
    const float air = loraAirtimeMs(protocol::kMaxPayloadBytes, c.spreading_factor, c.bandwidth_khz,
                                    c.coding_rate, c.preamble);
    const uint32_t radio_ms = static_cast<uint32_t>(protocol::kMaxTransmissions) *
                              (txTimeoutMs(air) + c.ack_window_ms);
    return 10000 + c.wind_window_ms + radio_ms;
}

uint32_t effectivePeriodS(const Config &c) {
    const float air = loraAirtimeMs(protocol::kMaxPayloadBytes, c.spreading_factor, c.bandwidth_khz,
                                    c.coding_rate, c.preamble);
    const uint32_t min_s = minPeriodForDutyCycle(air, protocol::kMaxTransmissions);
    return c.interval_s < min_s ? min_s : c.interval_s;
}

}  // namespace logic
