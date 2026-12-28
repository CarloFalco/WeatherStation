#pragma once
/**
 * @file protocol.h
 * @brief Interface of the LoRa protocol v2 shared by station and gateway
 *        (see docs/spec/03-protocollo-lora.md). Encode/decode: phase 2.
 */
#include <stddef.h>
#include <stdint.h>

namespace protocol {

/// Radio parameters, fixed by spec 03.
constexpr float kFrequencyMHz = 868.1f;
constexpr float kBandwidthKHz = 125.0f;
constexpr uint8_t kSpreadingFactor = 7;
constexpr uint8_t kCodingRateDenominator = 5;  ///< CR 4/5
constexpr uint8_t kSyncWord = 0x12;
constexpr uint16_t kPreambleSymbols = 8;
constexpr int8_t kTxPowerDbm = 14;

/// Maximum telemetry payload length in bytes.
constexpr size_t kMaxPayloadBytes = 222;
/// ACK listening window opened by the station after each transmission.
constexpr uint32_t kAckWindowMs = 600;

/// A measurement that may be missing (faulty sensor: the field is omitted).
struct OptFloat {
    bool present = false;
    float value = 0.0f;
};

/// Telemetry frame, station -> gateway. Field units: see spec 03.
struct Telemetry {
    char id[16] = {0};
    char fw[16] = {0};
    uint32_t seq = 0;
    OptFloat t, rh, p, rain, ws, wg, wd, soil, vbat, soc, ibat, ipan, iload;
};

}  // namespace protocol
