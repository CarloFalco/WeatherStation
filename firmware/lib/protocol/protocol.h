#pragma once
/**
 * @file protocol.h
 * @brief LoRa protocol v2 shared by station and gateway (docs/spec/03-protocollo-lora.md).
 *
 * Pure C++ (no Arduino dependency). A measurement of a faulty sensor is simply absent.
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

/// Maximum telemetry payload length in bytes: the largest packet of the SX1276.
constexpr size_t kMaxPayloadBytes = 255;
/// ACK listening window opened by the station after each transmission.
constexpr uint32_t kAckWindowMs = 600;
/// Delay between reception of a frame and transmission of its ACK.
constexpr uint32_t kAckDelayMs = 50;
/// Transmissions per frame: the first one plus one retry with the same seq.
constexpr int kMaxTransmissions = 2;

/**
 * Buffer sizes for id (12 characters) and firmware version (14, e.g. "4.0.0-alpha.12").
 * With every field at its longest the frame is exactly 255 bytes long: see test_protocol.
 */
constexpr size_t kIdSize = 13;
constexpr size_t kVersionSize = 15;

/// A measurement that may be missing (faulty sensor: the field is omitted).
struct OptFloat {
    bool present = false;
    float value = 0.0f;

    /// Store a value and mark it present.
    void set(float v) {
        present = true;
        value = v;
    }
};

/// Telemetry frame, station -> gateway. Field units: see spec 03.
struct Telemetry {
    char id[kIdSize] = {0};
    char fw[kVersionSize] = {0};
    uint32_t seq = 0;
    OptFloat t, rh, p, rain, rc, rk, ws, wg, wd, soil, vbat, soc, ibat, ipan, iload;
    OptFloat vp;  ///< Panel voltage in tenths of a volt.
};

/// Static description of one measurement field.
struct FieldSpec {
    const char *key;              ///< JSON key.
    OptFloat Telemetry::*member;  ///< Member holding the value.
    uint8_t decimals;             ///< Digits after the decimal point.
    float min;                    ///< Smallest legal value.
    float max;                    ///< Largest legal value.
};

constexpr size_t kFieldCount = 16;
/// All the measurement fields, in transmission order.
extern const FieldSpec kFields[kFieldCount];

/// Result of a decode operation.
enum class DecodeError : uint8_t {
    Ok,
    BadLength,   ///< Empty or longer than kMaxPayloadBytes.
    BadJson,     ///< Not one single, complete JSON object.
    BadType,     ///< "type" missing or not the expected one.
    BadId,       ///< "id" missing or invalid.
    BadVersion,  ///< "fw" missing or invalid.
    BadSeq,      ///< "seq" missing, zero or not an unsigned integer.
    BadField,    ///< A measurement is not a number, is out of range, or rc/vp is not an integer.
};

/// Printable name of a decode result.
const char *errorName(DecodeError e);

/// True for 1..12 characters in [A-Za-z0-9_-] (safe in JSON and in MQTT topics).
bool isValidId(const char *id);

/**
 * @brief Append the present measurements as `,"key":value` pairs.
 *
 * Non-finite or out-of-range values are omitted, never replaced (rain saturates instead).
 * @return Characters written (terminator excluded), or 0 if @p cap is too small.
 */
size_t appendFields(const Telemetry &t, char *out, size_t cap);

/**
 * @brief Encode a telemetry frame as compact JSON.
 * @return Length in bytes, or 0 if id/fw/seq are invalid or the result does not fit in
 *         min(cap - 1, kMaxPayloadBytes).
 */
size_t encodeTelemetry(const Telemetry &t, char *out, size_t cap);

/// Decode and validate a telemetry frame. @p out is meaningful only when Ok is returned.
DecodeError decodeTelemetry(const char *data, size_t len, Telemetry &out);

/// Encode an ACK. @return Length in bytes or 0 on error.
size_t encodeAck(const char *id, uint32_t seq, char *out, size_t cap);

/// Decode and validate an ACK. @p id_out must hold kIdSize bytes.
DecodeError decodeAck(const char *data, size_t len, char *id_out, uint32_t &seq_out);

/// True if the packet is a valid ACK for exactly this station and sequence number.
bool isAckFor(const char *data, size_t len, const char *id, uint32_t seq);

}  // namespace protocol
