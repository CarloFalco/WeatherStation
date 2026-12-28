#include "rain_tracker.h"

#include <math.h>

namespace logic {

void RainTracker::learn(float mm, uint16_t pulses) {
    const float k = mm / static_cast<float>(pulses);
    // "rain" has two decimals: keep the value based on more pulses, unless the calibration changed.
    if (pulses >= learned_pulses_ || fabsf(k - mm_per_pulse_) > 0.03f * mm_per_pulse_) {
        mm_per_pulse_ = k;
        learned_pulses_ = pulses;
    }
}

float RainTracker::update(const protocol::Telemetry &t) {
    if (!t.rain.present) {
        return 0.0f;  // the state is kept: the next complete frame accounts for these pulses
    }
    const float rain = t.rain.value;
    if (!t.rc.present) {
        known_ = false;  // older firmware: no protection
        return rain;
    }
    const uint16_t rc = static_cast<uint16_t>(t.rc.value);
    const uint16_t pulses = static_cast<uint16_t>(rc - rc_);
    const float expected = static_cast<float>(pulses) * mm_per_pulse_;
    // rc and seq live in the same RTC block: after a power loss both restart. The frame always
    // contains at least the pulses since the previous one, so a larger difference is a restart too.
    const bool restarted = t.seq <= seq_ || (learned_pulses_ > 0 ? expected > 1.1f * rain + mm_per_pulse_
                                                                : pulses > 1000 && expected > 10.0f * rain);
    float fresh = rain;
    if (known_ && !restarted) {
        if (pulses == 0) {
            fresh = 0.0f;
        } else {
            const float resent = rain - rain_;  // previous delivery not confirmed
            if (rain_ > 0.0f && resent > 0.0f && fabsf(resent - expected) < fabsf(rain - expected)) {
                fresh = resent;
            }
            if (fresh > 0.0f) {
                learn(fresh, pulses);
            }
        }
    }
    known_ = true;
    rc_ = rc;
    seq_ = t.seq;
    rain_ = rain;
    return fresh;
}

}  // namespace logic
