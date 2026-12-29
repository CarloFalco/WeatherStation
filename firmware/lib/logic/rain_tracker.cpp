#include "rain_tracker.h"

namespace logic {

float RainTracker::update(const protocol::Telemetry &t) {
    if (!t.rain.present) {
        return 0.0f;  // unknown to the station, which sends it again: the next complete frame decides
    }
    if (!t.rc.present || !t.rk.present) {
        known_ = false;  // older firmware: no protection
        return t.rain.value;
    }
    const uint16_t rc = static_cast<uint16_t>(t.rc.value);
    const uint16_t pulses = static_cast<uint16_t>(rc - rc_);
    const float fresh = static_cast<float>(pulses) * t.rk.value;
    // Everything new is also in "rain", so d x rk can exceed it only if rc restarted. After a power
    // loss seq restarts from 1 and rc from a random value, so one of the two tests catches it.
    const bool restarted = t.seq <= seq_ || fresh > t.rain.value + 0.5f * t.rk.value + 0.01f;
    const bool valid = known_ && !restarted;
    known_ = true;
    rc_ = rc;
    seq_ = t.seq;
    return valid ? fresh : t.rain.value;
}

}  // namespace logic
