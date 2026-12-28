#include "i2c_bus.h"

#include <Arduino.h>
#include <Wire.h>

namespace drivers {

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(addr, n) != n) {
        return false;
    }
    for (size_t i = 0; i < n; ++i) {
        buf[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

bool i2cWrite(uint8_t addr, uint8_t reg, const uint8_t *data, size_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    for (size_t i = 0; i < n; ++i) {
        Wire.write(data[i]);
    }
    return Wire.endTransmission() == 0;
}

}  // namespace drivers
