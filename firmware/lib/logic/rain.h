#pragma once
/**
 * @file rain.h
 * @brief Pure rain-gauge arithmetic (no Arduino dependency, unit tested natively).
 */
#include <stdint.h>

namespace logic {

/**
 * @brief Convert tipping-bucket pulses into millimetres of rain.
 * @param pulses       Number of pulses counted since the last confirmed delivery.
 * @param mm_per_pulse Calibration constant (config/parametri.yaml, pluviometro.mm_per_impulso).
 * @return Rain in mm; 0 for a non-positive calibration constant.
 */
float rainMmFromPulses(uint32_t pulses, float mm_per_pulse);

/**
 * @brief Remove delivered pulses from the pending counter, never underflowing.
 * @param pending   Pulses currently pending (RTC RAM counter).
 * @param delivered Pulses included in the frame acknowledged by the gateway.
 * @return Pulses still pending (those counted while the delivery was in flight).
 */
uint32_t rainPendingAfterAck(uint32_t pending, uint32_t delivered);

/**
 * @brief Pulses that happened before the edge interrupt was installed at boot.
 * @param woke_on_rain  The EXT1 wake status reports the rain input.
 * @param low_now       Input level at boot is low (contact closed).
 * @param low_at_sleep  Input was already low (and counted) when the chip went to sleep.
 * @return 1 for a new closure (seen by EXT1 or still in progress), otherwise 0. If the contact was
 *         closed at sleep time, EXT1 was armed on its release: that wake-up is not a pulse.
 */
uint32_t rainPulsesAtBoot(bool woke_on_rain, bool low_now, bool low_at_sleep);

/// What one frame says about the rain.
struct RainReport {
    uint32_t pulses;  ///< Pulses covered by the frame: subtract exactly these after the ACK.
    float mm;         ///< Field "rain".
    uint16_t rc;      ///< Field "rc": cumulative counter up to the last covered pulse.
};

/**
 * @brief Prepare the rain fields. If the pending rain does not fit in "rain" (999.99 mm) the frame
 *        covers only a part of it, in "rc" too, and the rest goes into the next frame.
 */
RainReport makeRainReport(uint32_t pending, uint16_t rain_count, float mm_per_pulse);

/**
 * @brief Pulses counted by the ISR and not yet moved to the retained state.
 *
 * Lives in no-init RTC memory: a watchdog reset in the middle of a cycle does not lose them.
 */
struct PulseMirror {
    uint32_t count;
    uint32_t check;  ///< Complement of count: tells valid data from power-on garbage.

    void set(uint32_t n) {
        count = n;
        check = ~n;
    }
    /// @return the valid count (0 after a power loss) and clear it.
    uint32_t recover() {
        const uint32_t n = check == ~count ? count : 0;
        set(0);
        return n;
    }
};

}  // namespace logic
