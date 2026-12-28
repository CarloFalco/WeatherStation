#include "fault_guard.h"

#include "protocol.h"

namespace logic {

namespace {
constexpr uint8_t kFirstPause = 6;
constexpr uint8_t kLongestPause = 144;
}  // namespace

void faultOccurred(FaultState &f) {
    if (f.phase != Phase::None) {
        f.skip_mask = static_cast<uint8_t>(f.skip_mask | (1U << static_cast<uint8_t>(f.phase)));
    }
    f.count = f.count < 8 ? f.count + 1 : 8;
    const uint32_t pause = static_cast<uint32_t>(kFirstPause) << (f.count - 1);
    f.skip_left = pause < kLongestPause ? static_cast<uint8_t>(pause) : kLongestPause;
    f.phase = Phase::None;
}

void faultCycleStart(FaultState &f) {
    f.phase = Phase::None;
    if (f.skip_mask == 0) {
        return;
    }
    if (f.skip_left > 0) {
        --f.skip_left;
    } else {
        f.skip_mask = 0;  // try again; "count" remembers that this is not the first fault
    }
}

void faultCycleOk(FaultState &f) {
    f.phase = Phase::None;
    if (f.skip_mask == 0) {
        f.count = 0;
    }
}

bool isSkipped(const FaultState &f, Phase p) {
    return (f.skip_mask & (1U << static_cast<uint8_t>(p))) != 0;
}

uint32_t faultSleepS(const FaultState &f, uint32_t period_s) {
    const uint32_t longest = period_s > 3600 ? period_s : 3600;
    const uint32_t s = period_s << (f.count < 3 ? f.count : 3);
    return s < longest ? s : longest;
}

int transmissionsAllowed(uint8_t cycles_without_ack) {
    return cycles_without_ack >= kCyclesBeforeSingleTx ? 1 : protocol::kMaxTransmissions;
}

}  // namespace logic
