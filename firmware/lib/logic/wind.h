#pragma once
/**
 * @file wind.h
 * @brief Pure anemometer and wind-vane arithmetic (no Arduino dependency).
 */
#include <stddef.h>
#include <stdint.h>

namespace logic {

/// Shortest interval over which the gust is averaged.
constexpr uint32_t kGustSpanUs = 1000000;

/**
 * @brief Wind speed from a pulse count over a sampling window.
 * @param pulses      Pulses counted in the window.
 * @param window_ms   Window length in milliseconds.
 * @param mps_per_hz  Calibration constant (parametri.yaml, anemometro.mps_per_hz).
 * @return Speed in m/s; 0 for an empty window or non-positive constant.
 */
float windSpeedMps(uint32_t pulses, uint32_t window_ms, float mps_per_hz);

/**
 * @brief Highest pulse frequency averaged over at least @p min_span_us.
 *
 * For every pulse the shortest run of pulses spanning at least min_span_us is measured
 * between two real edges, so there is no +/-1 pulse quantisation.
 * @param ts_us  Pulse timestamps in microseconds, ascending.
 * @param n      Number of timestamps.
 * @return Frequency in Hz; 0 if the pulses do not span min_span_us.
 */
float windGustHz(const uint32_t *ts_us, size_t n, uint32_t min_span_us);

/// Gust speed in m/s: never lower than the mean speed.
float windGustMps(const uint32_t *ts_us, size_t n, float mean_mps, float mps_per_hz);

/**
 * @brief Apply the north offset to a raw direction and wrap into [0, 360).
 * @param raw_deg    Raw angle from the AS5600 in degrees.
 * @param offset_deg Mounting offset (config.ini north_offset_deg).
 * @return Direction in degrees, 0 = North, clockwise.
 */
float windDirectionDeg(float raw_deg, float offset_deg);

/// Vector average of directions (the mean of 350 and 10 degrees is 0, not 180).
class DirectionAverager {
public:
    /// Add one raw angle in degrees.
    void add(float deg);
    /// @return true and the mean in [0, 360) if the samples define a direction.
    bool mean(float &deg_out) const;

private:
    float x_ = 0.0f;
    float y_ = 0.0f;
    uint32_t n_ = 0;
};

}  // namespace logic
