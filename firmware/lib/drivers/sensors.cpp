#include "sensors.h"

#include <Arduino.h>
#include <Wire.h>

namespace drivers {

namespace {

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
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

bool read16(uint8_t addr, uint8_t reg, uint16_t &out) {
    uint8_t b[2];
    if (!readRegs(addr, reg, b, 2)) {
        return false;
    }
    out = static_cast<uint16_t>((b[0] << 8) | b[1]);
    return true;
}

// AS5600 datasheet v1-06, register map.
constexpr uint8_t kAs5600Addr = 0x36;
constexpr uint8_t kAs5600Status = 0x0B;
constexpr uint8_t kAs5600RawAngle = 0x0C;
constexpr uint8_t kAs5600MagnetDetected = 0x20;

// INA3221 datasheet SBOS576C, table 8-1; A0 to GND.
constexpr uint8_t kInaAddr = 0x40;
constexpr uint8_t kInaConfig = 0x00;
constexpr uint8_t kInaShunt1 = 0x01;
constexpr uint8_t kInaMaskEnable = 0x0F;
constexpr uint8_t kInaManufacturerId = 0xFE;
constexpr uint16_t kInaManufacturer = 0x5449;
constexpr uint16_t kInaConversionReady = 0x0001;
/// Channels 1-3 on, 16 averages, 1.1 ms conversions, continuous: 16 x 6 x 1.1 = 106 ms.
constexpr uint16_t kInaConfigValue = 0x7527;
constexpr uint32_t kInaTimeoutMs = 150;

}  // namespace

bool readAs5600(float &deg_out) {
    uint8_t status = 0;
    uint16_t raw = 0;
    if (!readRegs(kAs5600Addr, kAs5600Status, &status, 1) || (status & kAs5600MagnetDetected) == 0 ||
        !read16(kAs5600Addr, kAs5600RawAngle, raw)) {
        return false;
    }
    deg_out = static_cast<float>(raw & 0x0FFF) * (360.0f / 4096.0f);
    return true;
}

bool startIna3221() {
    uint16_t id = 0;
    if (!read16(kInaAddr, kInaManufacturerId, id) || id != kInaManufacturer) {
        return false;
    }
    Wire.beginTransmission(kInaAddr);
    Wire.write(kInaConfig);
    Wire.write(static_cast<uint8_t>(kInaConfigValue >> 8));
    Wire.write(static_cast<uint8_t>(kInaConfigValue & 0xFF));
    if (Wire.endTransmission() != 0) {
        return false;
    }
    uint16_t flags = 0;
    return read16(kInaAddr, kInaMaskEnable, flags);  // reading clears a stale ready flag
}

bool readIna3221(Ina3221Reading &out) {
    const uint32_t start = millis();
    uint16_t flags = 0;
    while (true) {
        if (!read16(kInaAddr, kInaMaskEnable, flags)) {
            return false;
        }
        if ((flags & kInaConversionReady) != 0) {
            break;
        }
        if (millis() - start > kInaTimeoutMs) {
            return false;
        }
        delay(5);
    }
    for (uint8_t ch = 0; ch < 3; ++ch) {
        if (!read16(kInaAddr, kInaShunt1 + 2 * ch, out.shunt[ch]) ||
            !read16(kInaAddr, kInaShunt1 + 2 * ch + 1, out.bus[ch])) {
            return false;
        }
    }
    return true;
}

int readSoilRaw(int pin) {
    constexpr int kSamples = 32;
    int lo = 4095, hi = 0, sum = 0;
    analogReadResolution(12);
    for (int i = 0; i < kSamples; ++i) {
        const int v = analogRead(pin);
        lo = v < lo ? v : lo;
        hi = v > hi ? v : hi;
        sum += v;
    }
    return (sum - lo - hi) / (kSamples - 2);
}

}  // namespace drivers
