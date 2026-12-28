/**
 * @file bme280.cpp
 * @brief BME280 through the Adafruit library. Empty in the gateway build, which does not
 *        install that library (calling readBme280() there is a link error).
 */
#if __has_include(<Adafruit_BME280.h>)
#include <Adafruit_BME280.h>
#include <Wire.h>
#include <math.h>

#include "sensors.h"

namespace drivers {

bool readBme280(Bme280Reading &out) {
    out = Bme280Reading{};
    Adafruit_BME280 bme;
    if (!bme.begin(0x76, &Wire) && !bme.begin(0x77, &Wire)) {
        return false;
    }
    bme.setSampling(Adafruit_BME280::MODE_FORCED, Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::FILTER_OFF);
    if (!bme.takeForcedMeasurement()) {
        return false;
    }
    // Limits of the operating range (datasheet table 1): outside them the reading is a fault.
    out.t = bme.readTemperature();
    out.t_ok = isfinite(out.t) && out.t >= -40.0f && out.t <= 85.0f;
    out.p = bme.readPressure() / 100.0f;
    out.p_ok = out.t_ok && isfinite(out.p) && out.p >= 300.0f && out.p <= 1100.0f;
    out.rh = bme.readHumidity();
    out.rh_ok = out.t_ok && isfinite(out.rh) && out.rh >= 0.0f && out.rh <= 100.0f;
    return out.t_ok || out.p_ok || out.rh_ok;
}

}  // namespace drivers
#endif
