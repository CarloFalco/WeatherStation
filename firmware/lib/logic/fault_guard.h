#pragma once
/**
 * @file fault_guard.h
 * @brief Repeated faults (D-033): whatever blocks the station is skipped for a growing time.
 *
 * One rule for every phase:
 *  - the phase in progress is always recorded in RTC memory; outside the others it is Boot;
 *  - a fault (reset, missed deadline, unreadable configuration) raises the level of that phase only
 *    and skips it for 1, 2, 4 ... 128, 144 cycles;
 *  - RadioRest pauses only 0, 1, 2, 4, 8 cycles: a radio left in standby for one period costs as much
 *    as one more hang;
 *  - the pause always ends, so no phase is skipped for ever;
 *  - the level drops by one after 24 good runs in a row: an intermittent fault keeps its long pauses.
 */
#include <stdint.h>

namespace logic {

/// Steps that can block. Boot is everything else and cannot be skipped.
enum class Phase : uint8_t { Boot, Config, Bus, Ina, Bme, Soil, Wind, Radio, RadioRest };
constexpr int kPhaseCount = 9;

/// Good runs in a row that lower the level by one (4 hours with the default period).
constexpr uint8_t kGoodRunsPerLevel = 24;
/// Highest level: 144 cycles of pause, one day with the default period.
constexpr uint8_t kMaxFaultLevel = 9;

/// Kept in RTC memory.
class FaultGuard {
public:
    /// False while the phase is being skipped.
    bool canRun(Phase p) const { return at(p).wait == 0; }
    /// Record that a phase starts / ends. Save the state after enter().
    void enter(Phase p);
    void leave() { phase_ = Phase::Boot; }
    /// Phase in progress: the culprit if the station resets now.
    Phase current() const { return phase_; }

    /// Forget the faults of one phase: someone asked for it explicitly.
    void forgive(Phase p) { at(p) = Health{}; }
    /// The phase in progress failed or blocked the station.
    void fault();
    /// Once per cycle, before the first phase: the pauses get shorter.
    void cycleStart();
    /// Once per cycle, after the last phase.
    void cycleEnd();

    uint8_t level(Phase p) const { return at(p).level; }
    /// Cycles for which the phase will still be skipped.
    uint8_t wait(Phase p) const { return at(p).wait; }

private:
    struct Health {
        uint8_t level = 0;
        uint8_t wait = 0;
        uint8_t good = 0;
    };
    Health &at(Phase p) { return health_[static_cast<int>(p)]; }
    const Health &at(Phase p) const { return health_[static_cast<int>(p)]; }

    Phase phase_ = Phase::Boot;
    uint16_t ran_ = 0;  ///< Phases run in this cycle without a fault, one bit each.
    Health health_[kPhaseCount];
};

/// Sleep after a reset caused by a fault: 2, 4, 8 periods, at most one hour (or one period).
uint32_t faultSleepS(uint8_t level, uint32_t period_s);

/// Cycles without ACK after which the retry is no longer sent.
constexpr uint8_t kCyclesBeforeSingleTx = 3;
/// Transmissions allowed in this cycle: a gateway that is off must not double the energy.
int transmissionsAllowed(uint8_t cycles_without_ack);

}  // namespace logic
