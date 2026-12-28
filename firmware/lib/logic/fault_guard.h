#pragma once
/**
 * @file fault_guard.h
 * @brief Repeated faults (D-033): the phase that blocked the station is skipped for a while.
 *
 * The phase in progress is kept in RTC memory, so after a watchdog reset the culprit is known. It is
 * skipped for 6 cycles, then tried again; if it fails again the pause doubles up to 144 cycles
 * (one day with the default period). One cycle completed with nothing skipped clears everything.
 */
#include <stdint.h>

namespace logic {

/// Steps of the cycle that can be skipped one by one.
enum class Phase : uint8_t { None, Ina, Bme, Soil, Wind, Radio };

/// Kept in RTC memory.
struct FaultState {
    Phase phase = Phase::None;  ///< Step in progress.
    uint8_t count = 0;          ///< Consecutive faults.
    uint8_t skip_mask = 0;      ///< One bit for each phase to skip.
    uint8_t skip_left = 0;      ///< Cycles before trying the skipped phases again.
};

/// Register a fault (reset or missed deadline) and blame the phase in progress.
void faultOccurred(FaultState &f);

/// Start of a cycle: counts the pause down and lets the skipped phases be tried again.
void faultCycleStart(FaultState &f);

/// End of a cycle that met no fault.
void faultCycleOk(FaultState &f);

/// True if this phase must be skipped now.
bool isSkipped(const FaultState &f, Phase p);

/// Sleep after a fault: 2, 4, 8 periods, never more than one hour (or one period, if longer).
uint32_t faultSleepS(const FaultState &f, uint32_t period_s);

/// Cycles without ACK after which the retry is no longer sent.
constexpr uint8_t kCyclesBeforeSingleTx = 3;
/// Transmissions allowed in this cycle: a gateway that is off must not double the energy.
int transmissionsAllowed(uint8_t cycles_without_ack);

}  // namespace logic
