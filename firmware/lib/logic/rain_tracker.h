#pragma once
/**
 * @file rain_tracker.h
 * @brief Gateway side of the rain count: no pulse is added twice when ACKs are lost (D-027).
 */
#include <stdint.h>

#include "protocol.h"

namespace logic {

/**
 * @brief Extracts the new rain of each frame of one station.
 *
 * A frame carries `rain` (mm since the last delivery the station knows to be confirmed) and `rc`
 * (cumulative pulses modulo 65536). With d = rc - previous rc, the new rain is
 *  - nothing, if d is 0;
 *  - `rain`, if the station received the ACK of the previous frame;
 *  - `rain` minus the previous `rain`, if it did not, because the old amount is sent again.
 * The gateway does not know the calibration (mm per pulse) of the station: it learns it from the
 * frames and picks the case that matches d pulses.
 */
class RainTracker {
public:
    /**
     * @brief Process a new (not duplicate) frame.
     * @return Millimetres to add to the total.
     */
    float update(const protocol::Telemetry &t);

    /// Learned calibration in mm per pulse.
    float mmPerPulse() const { return mm_per_pulse_; }

private:
    void learn(float mm, uint16_t pulses);

    bool known_ = false;
    uint16_t rc_ = 0;
    uint32_t seq_ = 0;
    float rain_ = 0.0f;
    float mm_per_pulse_ = 0.4743f;  ///< Nominal value (parametri.yaml) until one is learned.
    uint16_t learned_pulses_ = 0;   ///< Pulses behind the learned value: more is more precise.
};

}  // namespace logic
