#pragma once
/**
 * @file gateway_state.h
 * @brief Gateway bookkeeping: known stations, duplicate filter, MQTT state payload.
 */
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"
#include "rain_tracker.h"

namespace logic {

/// Stations handled at the same time; the least recently heard one is replaced.
constexpr size_t kMaxStations = 8;
/// Buffer for the MQTT state payload.
constexpr size_t kStateJsonSize = 384;
/**
 * A repeated seq is a retry only within this time. Retries follow within about 2 s; a station
 * that lost power restarts from seq 1 and must not be mistaken for a duplicate.
 */
constexpr uint32_t kDuplicateWindowMs = 30000;

/// Everything the gateway knows about one station.
struct Station {
    char id[protocol::kIdSize] = {0};
    char fw[protocol::kVersionSize] = {0};
    uint32_t last_seq = 0;
    uint32_t last_ms = 0;
    RainTracker rain;
    double rain_total_mm = 0.0;  ///< Sum of the deliveries since the gateway started.
    bool discovery_pending = true;
    bool state_pending = false;
    char state[kStateJsonSize] = {0};
};

enum class Accept : uint8_t { New, Duplicate };

/// Fixed-size table of the stations heard by the gateway.
class StationTable {
public:
    /**
     * @brief Register a valid frame and prepare its MQTT state.
     *
     * Duplicates (same id and seq within kDuplicateWindowMs) change nothing, but the caller
     * must still acknowledge them: the previous ACK was lost.
     */
    Accept accept(const protocol::Telemetry &t, float rssi_dbm, float snr_db, uint32_t now_ms);

    /// Mark everything for publication again (new broker session).
    void republishAll();

    /// Slot access; unused slots have an empty id.
    Station &at(size_t i) { return slots_[i]; }
    /// @return The station with this id, or nullptr.
    Station *find(const char *id);

private:
    Station &findOrCreate(const char *id, uint32_t now_ms);
    Station slots_[kMaxStations];
};

/**
 * @brief Build the JSON published on meteo/<id>/state: the fields of @p t plus rssi, snr and
 *        rain_total (cumulative, computed by the gateway); "vp" is converted to volts.
 * @return Length, or 0 if it does not fit.
 */
size_t buildStateJson(const protocol::Telemetry &t, float rssi_dbm, float snr_db, double rain_total_mm,
                      char *out, size_t cap);

}  // namespace logic
