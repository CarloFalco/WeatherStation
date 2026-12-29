#pragma once
/**
 * @file sensors.h
 * @brief Sensors on the switched rail: BME280, AS5600, INA3221 and the soil probe.
 *
 * Every read returns false when the device does not answer or the value is not plausible:
 * the caller then omits the field.
 */
#include <stdint.h>

#include "bme280_math.h"

namespace drivers {

/// One forced measurement, all channels x1 (address 0x76, then 0x77). At most about 40 ms.
bool readBme280(logic::Bme280Values &out);

/// Raw vane angle in degrees from the AS5600; false if no magnet is detected.
bool readAs5600(float &deg_out);

/// Raw register values of the three INA3221 channels (index 0 = CH1).
struct Ina3221Reading {
    uint16_t shunt[3];
    uint16_t bus[3];
};

/// Check the INA3221 identity and start continuous conversions averaged over 4 samples.
bool startIna3221();
/// Wait (bounded) for a complete averaged conversion and read it.
bool readIna3221(Ina3221Reading &out);

/**
 * @brief Prepare an analog input with a high-impedance source: no pulls, no output, one discarded
 *        conversion. The 100 nF at the pin then has the whole settling time to recover.
 */
void prepareAnalog(int pin);

/// Average of 16 conversions, raw and in calibrated millivolts at the pin.
struct AnalogReading {
    int raw;
    int millivolts;
};
AnalogReading readAnalog(int pin);

/// Average of 32 raw 12-bit ADC samples without the extremes.
int readSoilRaw(int pin);

}  // namespace drivers
