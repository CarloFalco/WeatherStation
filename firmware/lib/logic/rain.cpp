#include "rain.h"

namespace logic {

float rainMmFromPulses(uint32_t pulses, float mm_per_pulse) {
    if (mm_per_pulse <= 0.0f) {
        return 0.0f;
    }
    return static_cast<float>(pulses) * mm_per_pulse;
}

uint32_t rainPendingAfterAck(uint32_t pending, uint32_t delivered) {
    return (delivered >= pending) ? 0u : (pending - delivered);
}

uint32_t rainPulsesAtBoot(bool woke_on_rain, bool low_now, bool low_at_sleep) {
    if (low_at_sleep) {
        return 0u;
    }
    return (woke_on_rain || low_now) ? 1u : 0u;
}

RainReport makeRainReport(uint32_t pending, uint16_t rain_count, float mm_per_pulse) {
    RainReport r = {pending, 0.0f, rain_count};
    if (mm_per_pulse > 0.0f) {
        const uint32_t max_pulses = static_cast<uint32_t>(999.99f / mm_per_pulse);
        if (pending > max_pulses) {
            r.pulses = max_pulses;
            r.rc = static_cast<uint16_t>(rain_count - (pending - max_pulses));
        }
    }
    r.mm = rainMmFromPulses(r.pulses, mm_per_pulse);
    return r;
}

}  // namespace logic
