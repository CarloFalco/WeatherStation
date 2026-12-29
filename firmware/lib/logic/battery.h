#pragma once
/**
 * @file battery.h
 * @brief Battery state for a single Li-ion cell and INA3221 unit conversions.
 */
#include <stdint.h>

namespace logic {

/// Below this voltage the station does not transmit (spec 02).
constexpr float kLowBatteryV = 3.3f;

/// State of charge in percent, from a typical Li-ion open-circuit curve (0 % = 3.3 V).
float batterySoc(float volts);

/// True if the voltage is known and below kLowBatteryV.
bool batteryIsLow(bool known, float volts);

/// Hourly cycles skipped on the last known voltage when the INA3221 stops answering (one day).
constexpr uint8_t kMaxBlindLowCycles = 24;

/**
 * @brief Decide whether to stay silent, remembering the last voltage if there is no new one.
 *
 * Without a reading the last "low" is trusted for one day at most, then the station works again: a
 * dead INA3221 must not silence it for ever.
 * @param was_low  Last known state, updated.
 * @param blind    Consecutive decisions taken without a reading, updated.
 */
bool batteryBlocksCycle(bool known, float volts, uint8_t &was_low, uint8_t &blind);

/// Bus voltage in volts from the INA3221 register (13-bit signed, left aligned, 8 mV/LSB).
float ina3221BusVolts(uint16_t reg);

/// Current in mA from the INA3221 shunt register (13-bit signed, left aligned, 40 uV/LSB).
float ina3221CurrentMa(uint16_t reg, float shunt_mohm);

/**
 * @brief Net battery current from the two channels of spec 01 (D-028), positive when charging.
 *
 * CH2 carries charger -> battery and CH1 battery -> load, each positive in that direction.
 * @return false if either channel is missing.
 */
bool batteryCurrentMa(bool charge_ok, float charge_ma, bool load_ok, float load_ma, float &net_ma);

}  // namespace logic
