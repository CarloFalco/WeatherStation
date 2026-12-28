#include "soil.h"

namespace logic {

bool soilPercent(int raw, int raw_dry, int raw_wet, int raw_min, float &pct_out) {
    if (raw_dry == raw_wet || raw <= 0 || raw < raw_min || raw >= 4095) {
        return false;
    }
    const float pct = 100.0f * static_cast<float>(raw - raw_dry) / static_cast<float>(raw_wet - raw_dry);
    if (pct < -25.0f || pct > 125.0f) {
        return false;
    }
    pct_out = pct < 0.0f ? 0.0f : (pct > 100.0f ? 100.0f : pct);
    return true;
}

}  // namespace logic
