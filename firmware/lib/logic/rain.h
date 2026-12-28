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

}  // namespace logic
