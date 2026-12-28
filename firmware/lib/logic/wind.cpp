#include "wind.h"

namespace logic {

float windSpeedMps(uint32_t pulses, uint32_t window_ms, float mps_per_hz) {
    if (window_ms == 0 || mps_per_hz <= 0.0f) {
        return 0.0f;
    }
    const float hz = static_cast<float>(pulses) * 1000.0f / static_cast<float>(window_ms);
    return hz * mps_per_hz;
}

float windDirectionDeg(float raw_deg, float offset_deg) {
    float d = raw_deg - offset_deg;
    while (d < 0.0f) {
        d += 360.0f;
    }
    while (d >= 360.0f) {
        d -= 360.0f;
    }
    return d;
}

}  // namespace logic
