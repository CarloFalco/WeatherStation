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

/// Electrical values of the station; each one may be missing.
struct PowerValues {
    bool vbat_ok = false, ibat_ok = false, iload_ok = false, ipan_ok = false;
    float vbat = 0.0f;   ///< V
    float ibat = 0.0f;   ///< mA, positive = charging.
    float iload = 0.0f;  ///< mA, drawn by the station.
    float ipan = 0.0f;   ///< mA delivered by the charger, on the battery side.
};

/**
 * @brief Interpret the INA3221 registers for the wiring of spec 01 (D-045).
 *
 * On the module the three IN+ are joined to POW and every CHx is an IN-, so a positive shunt voltage
 * is a current leaving POW: CH1 to the load, CH2 to the battery (charging). In CH3 the current comes
 * from the charger, enters POW and reads negative.
 *
 * vbat is the bus voltage of CH2. The INA3221 measures it on IN-, that is on the battery terminal
 * itself, without the drop of the shunt. It stays valid if a jumper bypasses the shunt (IN- is then
 * POW, joined to the battery by the jumper) and if the CH2 wire is missing (the shunt ties IN- to
 * POW). CH1 and CH3 would add the drop of the load or read the charger if their shunt opened.
 *
 * A shunt register at full scale (+-163.8 mV) means a current beyond the range, or a broken shunt:
 * the value is unknown and is left out.
 *
 * @param shunt,bus  Raw registers, index 0 = CH1. A channel below 1 V is not connected.
 */
PowerValues powerFromIna3221(const uint16_t (&shunt)[3], const uint16_t (&bus)[3], float shunt_mohm);

/**
 * @brief Panel voltage in tenths of a volt from the divider on the ADC pin.
 * @param raw            Averaged raw reading: at full scale the voltage is unknown.
 * @param millivolts     The same reading, calibrated. 0 with a raw value well above 0 means that the
 *                       calibration failed.
 * @param divider_ratio  Panel voltage / pin voltage.
 * @return false if the value is not valid. 0 is valid: it is night, or there is no panel.
 */
bool panelDecivolts(int raw, int millivolts, float divider_ratio, float &decivolts);

}  // namespace logic
