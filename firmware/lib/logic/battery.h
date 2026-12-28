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
