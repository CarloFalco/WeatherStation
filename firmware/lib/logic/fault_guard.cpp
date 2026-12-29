#include "fault_guard.h"

#include "protocol.h"

namespace logic {

void FaultGuard::enter(Phase p) {
    phase_ = p;
    ran_ = static_cast<uint16_t>(ran_ | (1U << static_cast<int>(p)));
}

void FaultGuard::fault() {
    Health &h = at(phase_);
    h.level = h.level < kMaxFaultLevel ? h.level + 1 : kMaxFaultLevel;
    h.good = 0;
    int pause = h.level < kMaxFaultLevel ? 1 << (h.level - 1) : 144;
    if (phase_ == Phase::Boot) {
        pause = 0;
    } else if (phase_ == Phase::RadioRest) {
        pause = h.level > 4 ? 8 : pause / 2;
    }
    // cycleStart() of the next cycle takes one away before that cycle is skipped.
    h.wait = pause > 0 ? static_cast<uint8_t>(pause + 1) : 0;
    ran_ = static_cast<uint16_t>(ran_ & ~(1U << static_cast<int>(phase_)));
    phase_ = Phase::Boot;
}

void FaultGuard::cycleStart() {
    for (Health &h : health_) {
        h.wait = h.wait > 0 ? h.wait - 1 : 0;
    }
    ran_ = 1U << static_cast<int>(Phase::Boot);
}

void FaultGuard::cycleEnd() {
    for (int i = 0; i < kPhaseCount; ++i) {
        Health &h = health_[i];
        if ((ran_ & (1U << i)) != 0 && h.level > 0 && ++h.good >= kGoodRunsPerLevel) {
            --h.level;
            h.good = 0;
        }
    }
    ran_ = 0;
}

uint32_t faultSleepS(uint8_t level, uint32_t period_s) {
    const uint32_t longest = period_s > 3600 ? period_s : 3600;
    const uint32_t s = period_s << (level < 3 ? level : 3);
    return s < longest ? s : longest;
}

int transmissionsAllowed(uint8_t cycles_without_ack) {
    return cycles_without_ack >= kCyclesBeforeSingleTx ? 1 : protocol::kMaxTransmissions;
}

}  // namespace logic
