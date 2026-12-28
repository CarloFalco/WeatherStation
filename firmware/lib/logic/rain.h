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

}  // namespace logic
