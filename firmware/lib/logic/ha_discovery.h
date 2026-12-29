#pragma once
/**
 * @file ha_discovery.h
 * @brief Home Assistant MQTT discovery topics and payloads.
 */
#include <stddef.h>

namespace logic {

/// Topic carrying "online"/"offline" for the gateway (MQTT last will).
constexpr const char *kGatewayStatusTopic = "meteo/gateway/status";
/// Entity marked unavailable after this time without data (13 periods of 10 minutes).
constexpr unsigned kExpireAfterS = 7800;
/// Buffer sizes sufficient for the longest id.
constexpr size_t kTopicSize = 96;
constexpr size_t kDiscoveryJsonSize = 768;

/// One Home Assistant sensor entity.
struct HaSensor {
    const char *key;           ///< Key in the state JSON.
    const char *name;          ///< Italian entity name.
    const char *unit;          ///< Unit of measurement.
    const char *device_class;  ///< nullptr if none fits.
    const char *state_class;   ///< nullptr if statistics make no sense.
    bool diagnostic;           ///< Shown in the diagnostic section.
};

/// Every measurement of the protocol plus rssi, snr and rain_total.
constexpr size_t kHaSensorCount = 19;
extern const HaSensor kHaSensors[kHaSensorCount];

/// meteo/<id>/state. @return Length or 0 if it does not fit.
size_t stateTopic(const char *id, char *out, size_t cap);

/// homeassistant/sensor/<id>/<key>/config. @return Length or 0 if it does not fit.
size_t discoveryTopic(const HaSensor &s, const char *id, char *out, size_t cap);

/// Retained discovery payload for one entity. @return Length or 0 if it does not fit.
size_t discoveryPayload(const HaSensor &s, const char *id, const char *fw, char *out, size_t cap);

}  // namespace logic
