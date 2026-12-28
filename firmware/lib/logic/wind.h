#pragma once
/**
 * @file wind.h
 * @brief Pure anemometer arithmetic (no Arduino dependency, unit tested natively).
 */
#include <stdint.h>

namespace logic {

/**
 * @brief Wind speed from a pulse count over a sampling window.
 * @param pulses      Pulses counted in the window.
 * @param window_ms   Window length in milliseconds.
 * @param mps_per_hz  Calibration constant (parametri.yaml, anemometro.mps_per_hz).
 * @return Speed in m/s; 0 for an empty window or non-positive constant.
 */
float windSpeedMps(uint32_t pulses, uint32_t window_ms, float mps_per_hz);

/**
 * @brief Apply the north offset to a raw direction and wrap into [0, 360).
 * @param raw_deg    Raw angle from the AS5600 in degrees.
 * @param offset_deg Mounting offset (config.ini north_offset_deg).
 * @return Direction in degrees, 0 = North, clockwise.
 */
float windDirectionDeg(float raw_deg, float offset_deg);

}  // namespace logic
