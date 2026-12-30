#include "sensors.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_oneshot.h>

#include "i2c_bus.h"

namespace drivers {

namespace {

bool read16(uint8_t addr, uint8_t reg, uint16_t &out) {
    uint8_t b[2];
    if (!i2cRead(addr, reg, b, 2)) {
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
/// Channels 1-3 on, 4 averages, 1.1 ms conversions, continuous: 4 x 6 x 1.1 = 26 ms.
constexpr uint8_t kInaConfigValue[2] = {0x73, 0x27};
constexpr uint32_t kInaTimeoutMs = 60;

adc_oneshot_unit_handle_t g_adc = nullptr;

/// Create the ADC1 driver if needed and configure the channel of a pin (12 bits, 0-3.3 V).
bool openAnalog(int pin, adc_channel_t &channel) {
    if (g_adc == nullptr) {
        adc_oneshot_unit_init_cfg_t unit = {};
        unit.unit_id = ADC_UNIT_1;
        if (adc_oneshot_new_unit(&unit, &g_adc) != ESP_OK) {
            g_adc = nullptr;
            return false;
        }
    }
    adc_unit_t unit;
    adc_oneshot_chan_cfg_t cfg = {};
    cfg.atten = ADC_ATTEN_DB_12;
    cfg.bitwidth = ADC_BITWIDTH_12;
    return adc_oneshot_io_to_channel(pin, &unit, &channel) == ESP_OK && unit == ADC_UNIT_1 &&
           adc_oneshot_config_channel(g_adc, channel, &cfg) == ESP_OK;
}

}  // namespace

bool readAs5600(float &deg_out) {
    uint8_t status = 0;
    uint16_t raw = 0;
    if (!i2cRead(kAs5600Addr, kAs5600Status, &status, 1) || (status & kAs5600MagnetDetected) == 0 ||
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
    if (!i2cWrite(kInaAddr, kInaConfig, kInaConfigValue, sizeof(kInaConfigValue))) {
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

void prepareAnalog(int pin) {
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << pin;
    cfg.mode = GPIO_MODE_DISABLE;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    adc_channel_t channel;
    int discarded = 0;
    if (openAnalog(pin, channel)) {
        adc_oneshot_read(g_adc, channel, &discarded);
    }
}

AnalogReading readAnalog(int pin) {
    constexpr int kSamples = 32;
    AnalogReading r;
    adc_channel_t channel;
    if (!openAnalog(pin, channel)) {
        return r;
    }
    int lo = 4095, hi = 0, sum = 0;
    for (int i = 0; i < kSamples; ++i) {
        int v = 0;
        if (adc_oneshot_read(g_adc, channel, &v) != ESP_OK) {
            return r;
        }
        lo = v < lo ? v : lo;
        hi = v > hi ? v : hi;
        sum += v;
    }
    r.ok = true;
    r.raw = (sum - lo - hi) / (kSamples - 2);
    // The ESP32-C6 compensates each channel separately, so the calibration belongs to this channel only.
    adc_cali_curve_fitting_config_t cfg = {};
    cfg.unit_id = ADC_UNIT_1;
    cfg.chan = channel;
    cfg.atten = ADC_ATTEN_DB_12;
    cfg.bitwidth = ADC_BITWIDTH_12;
    adc_cali_handle_t calibration = nullptr;
    if (adc_cali_create_scheme_curve_fitting(&cfg, &calibration) == ESP_OK) {
        r.calibrated = adc_cali_raw_to_voltage(calibration, r.raw, &r.millivolts) == ESP_OK;
        adc_cali_delete_scheme_curve_fitting(calibration);
    }
    return r;
}

}  // namespace drivers
