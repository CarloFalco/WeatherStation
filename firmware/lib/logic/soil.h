#pragma once
/**
 * @file soil.h
 * @brief Soil moisture from the raw ADC reading of the capacitive probe.
 */
#include <stdint.h>

namespace logic {

/**
 * @brief Linear interpolation between the dry and wet calibration points.
 *
 * Works for either slope. Small overshoots are clamped to 0/100 %; readings further than
 * 25 % of the span outside the calibration mean a missing or broken probe.
 * @param raw      Averaged 12-bit reading.
 * @param raw_dry  Reading in dry air (0 %).
 * @param raw_wet  Reading in water (100 %).
 * @param raw_min  Below this reading the probe is missing: 1 Mohm on the PCB pulls the open input
 *                 to 0 V (with 100 nF the time constant is 0.1 s, against minutes between reads).
 * @param pct_out  Moisture in percent.
 * @return false if the reading (or the calibration) is not plausible.
 */
bool soilPercent(int raw, int raw_dry, int raw_wet, int raw_min, float &pct_out);

}  // namespace logic
