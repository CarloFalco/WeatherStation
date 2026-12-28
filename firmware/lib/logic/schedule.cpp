#include "schedule.h"

#include <math.h>

namespace logic {

bool isCycleDue(int64_t now_us, int64_t deadline_us, uint32_t period_s) {
    const int64_t left = deadline_us - now_us;
    // A deadline further than one period away can only come from a reset clock.
    return deadline_us <= 0 || left <= kDueSlackUs || left > static_cast<int64_t>(period_s) * kUsPerSecond;
}

int64_t nextDeadline(int64_t deadline_us, int64_t now_us, uint32_t period_s) {
    const int64_t period = static_cast<int64_t>(period_s) * kUsPerSecond;
    if (deadline_us <= 0 || deadline_us - now_us > period) {
        return now_us + period;
    }
    int64_t next = deadline_us + period;
    if (next - now_us < kMinSleepUs) {
        next += ((now_us + kMinSleepUs - next) / period + 1) * period;
    }
    return next;
}

int64_t residualSleepUs(int64_t deadline_us, int64_t now_us, uint32_t max_s) {
    const int64_t max_us = static_cast<int64_t>(max_s) * kUsPerSecond;
    const int64_t left = deadline_us - now_us;
    if (left > max_us) {
        return max_us;
    }
    return left < kMinSleepUs ? kMinSleepUs : left;
}

WakePlan planWake(bool rain_low, bool rain_counted, bool button_low, uint32_t rain_wakes) {
    WakePlan p;
    const bool rain_stuck = rain_low && rain_counted;
    const bool allowed = rain_wakes < kMaxRainWakesPerPeriod;
    p.rain_enabled = !rain_stuck && allowed;
    p.rain_release_enabled = rain_stuck && allowed;
    p.button_enabled = !button_low;
    p.rain_low_at_sleep = rain_stuck;
    p.button_low_at_sleep = button_low;
    return p;
}

bool isNewPress(bool woke_on_button, bool low_now, bool low_at_sleep) {
    return woke_on_button || (low_now && !low_at_sleep);
}

float loraAirtimeMs(size_t payload_bytes, uint8_t sf, float bw_khz, uint8_t cr_denominator,
                    uint16_t preamble) {
    const float t_sym = static_cast<float>(1UL << sf) / bw_khz;
    const int de = t_sym > 16.0f ? 1 : 0;
    const float num = 8.0f * static_cast<float>(payload_bytes) - 4.0f * sf + 28.0f + 16.0f;
    float blocks = ceilf(num / static_cast<float>(4 * (sf - 2 * de)));
    if (blocks < 0.0f) {
        blocks = 0.0f;
    }
    const float symbols = static_cast<float>(preamble) + 4.25f + 8.0f + blocks * cr_denominator;
    return symbols * t_sym;
}

uint32_t minPeriodForDutyCycle(float airtime_ms, int transmissions) {
    return static_cast<uint32_t>(ceilf(airtime_ms * static_cast<float>(transmissions) / 10.0f));
}

}  // namespace logic
