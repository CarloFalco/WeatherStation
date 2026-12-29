#pragma once
/**
 * @file rain_tracker.h
 * @brief Gateway side of the rain count: exact even when ACKs or frames are lost (D-027, D-032).
 */
#include <stdint.h>

#include "protocol.h"

namespace logic {

/**
 * @brief Extracts the new rain of each frame of one station.
 *
 * New rain = d x rk, with d = rc - previous rc modulo 65536 and rk = mm per pulse of the station.
 * The field `rain` (everything the station does not know to be delivered) is used only when the
 * previous rc is unknown, a field is missing, or the station lost its counters. A frame without
 * `rain` (chattering contact) changes nothing: the station sends the pending rain again.
 */
class RainTracker {
public:
    /// Process a new (not duplicate) frame. @return Millimetres to add to the total.
    float update(const protocol::Telemetry &t);

private:
    bool known_ = false;
    uint16_t rc_ = 0;
    uint32_t seq_ = 0;
};

}  // namespace logic
