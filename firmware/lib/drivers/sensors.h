#pragma once
/**
 * @file sensors.h
 * @brief Sensors on the switched rail: BME280, AS5600, INA3221 and the soil probe.
 *
 * Every read returns false when the device does not answer or the value is not plausible:
 * the caller then omits the field.
 */
#include <stdint.h>

namespace drivers {

/// Temperature (degC), humidity (%) and pressure (hPa); each one may be missing.
struct Bme280Reading {
    bool t_ok = false, rh_ok = false, p_ok = false;
    float t = 0, rh = 0, p = 0;
};

/// One forced measurement, all channels x1 (address 0x76, then 0x77). Station builds only.
bool readBme280(Bme280Reading &out);

/// Raw vane angle in degrees from the AS5600; false if no magnet is detected.
bool readAs5600(float &deg_out);

/// Raw register values of the three INA3221 channels (index 0 = CH1).
struct Ina3221Reading {
    uint16_t shunt[3];
    uint16_t bus[3];
};

/// Check the INA3221 identity and start continuous conversions averaged over 16 samples.
bool startIna3221();
/// Wait (bounded) for a complete averaged conversion and read it.
bool readIna3221(Ina3221Reading &out);

/// Average of 32 raw 12-bit ADC samples without the extremes.
int readSoilRaw(int pin);

}  // namespace drivers
