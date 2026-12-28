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

}  // namespace logic
