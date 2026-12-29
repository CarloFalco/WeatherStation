#include "ha_discovery.h"

#include <stdio.h>

namespace logic {

// "rain" is the amount of one delivery: Home Assistant allows only total/total_increasing for
// precipitation, so long-term statistics are based on "rain_total".
const HaSensor kHaSensors[kHaSensorCount] = {
    {"t", "Temperatura", "°C", "temperature", "measurement", false},
    {"rh", "Umidità", "%", "humidity", "measurement", false},
    {"p", "Pressione", "hPa", "atmospheric_pressure", "measurement", false},
    {"rain", "Pioggia ultimo invio", "mm", "precipitation", nullptr, false},
    {"rain_total", "Pioggia cumulata", "mm", "precipitation", "total_increasing", false},
    {"rc", "Contatore pioggia", "impulsi", nullptr, nullptr, true},
    {"rk", "Taratura pluviometro", "mm", nullptr, nullptr, true},
    {"ws", "Vento medio", "m/s", "wind_speed", "measurement", false},
    {"wg", "Raffica", "m/s", "wind_speed", "measurement", false},
    {"wd", "Direzione vento", "°", nullptr, nullptr, false},
    {"soil", "Umidità terreno", "%", "moisture", "measurement", false},
    {"vbat", "Tensione batteria", "V", "voltage", "measurement", true},
    {"soc", "Carica batteria", "%", "battery", "measurement", true},
    {"ibat", "Corrente batteria", "mA", "current", "measurement", true},
    {"ipan", "Corrente di carica", "mA", "current", "measurement", true},
    {"iload", "Corrente carico", "mA", "current", "measurement", true},
    {"vp", "Tensione pannello", "V", "voltage", "measurement", true},
    {"rssi", "RSSI", "dBm", "signal_strength", "measurement", true},
    {"snr", "SNR", "dB", nullptr, "measurement", true},
};

namespace {
size_t checked(int n, char *out, size_t cap) {
    if (n < 0 || static_cast<size_t>(n) >= cap) {
        if (cap > 0) {
            out[0] = '\0';
        }
        return 0;
    }
    return static_cast<size_t>(n);
}
}  // namespace

size_t stateTopic(const char *id, char *out, size_t cap) {
    return checked(snprintf(out, cap, "meteo/%s/state", id), out, cap);
}

size_t discoveryTopic(const HaSensor &s, const char *id, char *out, size_t cap) {
    return checked(snprintf(out, cap, "homeassistant/sensor/%s/%s/config", id, s.key), out, cap);
}

size_t discoveryPayload(const HaSensor &s, const char *id, const char *fw, char *out, size_t cap) {
    char dev_class[48] = "";
    char state_class[48] = "";
    if (s.device_class != nullptr) {
        snprintf(dev_class, sizeof(dev_class), "\"device_class\":\"%s\",", s.device_class);
    }
    if (s.state_class != nullptr) {
        snprintf(state_class, sizeof(state_class), "\"state_class\":\"%s\",", s.state_class);
    }
    // default(none): a field omitted by the station becomes "unknown", never a stale value.
    const int n = snprintf(
        out, cap,
        "{\"name\":\"%s\",\"unique_id\":\"meteo_%s_%s\",\"state_topic\":\"meteo/%s/state\","
        "\"value_template\":\"{{ value_json.%s | default(none) }}\",\"unit_of_measurement\":\"%s\","
        "%s%s%s\"expire_after\":%u,\"availability_topic\":\"%s\","
        "\"device\":{\"identifiers\":[\"meteo_%s\"],\"name\":\"Stazione meteo %s\","
        "\"model\":\"WeatherStation ESP32-C6\",\"sw_version\":\"%s\"}}",
        s.name, id, s.key, id, s.key, s.unit, dev_class, state_class,
        s.diagnostic ? "\"entity_category\":\"diagnostic\"," : "", kExpireAfterS, kGatewayStatusTopic, id,
        id, fw);
    return checked(n, out, cap);
}

}  // namespace logic
