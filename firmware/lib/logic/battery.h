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

}  // namespace logic
