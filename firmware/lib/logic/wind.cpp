#include "wind.h"

#include <math.h>

namespace logic {

namespace {
constexpr float kDegToRad = 0.01745329252f;
}

float windSpeedMps(uint32_t pulses, uint32_t window_ms, float mps_per_hz) {
    if (window_ms == 0 || mps_per_hz <= 0.0f) {
        return 0.0f;
    }
    const float hz = static_cast<float>(pulses) * 1000.0f / static_cast<float>(window_ms);
    return hz * mps_per_hz;
}

float windGustHz(const uint32_t *ts_us, size_t n, uint32_t min_span_us) {
    float best = 0.0f;
    size_t j = 0;
    for (size_t i = 0; i < n; ++i) {
        while (j < n && ts_us[j] - ts_us[i] < min_span_us) {
            ++j;
        }
        if (j >= n) {
            break;
        }
        const float hz = static_cast<float>(j - i) * 1e6f / static_cast<float>(ts_us[j] - ts_us[i]);
        if (hz > best) {
            best = hz;
        }
    }
    return best;
}

float windGustMps(const uint32_t *ts_us, size_t n, float mean_mps, float mps_per_hz) {
    const float gust = mps_per_hz > 0.0f ? windGustHz(ts_us, n, kGustSpanUs) * mps_per_hz : 0.0f;
    return gust > mean_mps ? gust : mean_mps;
}

float windDirectionDeg(float raw_deg, float offset_deg) {
    float d = fmodf(raw_deg - offset_deg, 360.0f);
    if (d < 0.0f) {
        d += 360.0f;
    }
    return d >= 360.0f ? 0.0f : d;
}

void DirectionAverager::add(float deg) {
    x_ += cosf(deg * kDegToRad);
    y_ += sinf(deg * kDegToRad);
    ++n_;
}

bool DirectionAverager::mean(float &deg_out) const {
    // Opposite samples cancel out: below 5 % of the full resultant there is no direction.
    if (n_ == 0 || sqrtf(x_ * x_ + y_ * y_) < 0.05f * static_cast<float>(n_)) {
        return false;
    }
    deg_out = windDirectionDeg(atan2f(y_, x_) / kDegToRad, 0.0f);
    return true;
}

}  // namespace logic
