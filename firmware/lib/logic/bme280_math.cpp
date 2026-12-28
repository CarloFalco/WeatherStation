#include "bme280_math.h"

namespace logic {

namespace {

uint16_t u16(const uint8_t *b) {
    return static_cast<uint16_t>(b[0] | (b[1] << 8));
}

int16_t s16(const uint8_t *b) {
    return static_cast<int16_t>(u16(b));
}

/// Fine temperature, 1/5120 degC (datasheet 4.2.3).
int32_t fineTemperature(const Bme280Calib &c, int32_t adc) {
    const int32_t v1 = (((adc >> 3) - (static_cast<int32_t>(c.t1) << 1)) * c.t2) >> 11;
    const int32_t d = (adc >> 4) - static_cast<int32_t>(c.t1);
    const int32_t v2 = (((d * d) >> 12) * c.t3) >> 14;
    return v1 + v2;
}

/// Pressure in 1/256 Pa, 0 if the calibration is invalid (datasheet 4.2.3, 64-bit version).
/// Products replace the left shifts of the original, undefined in C++ for negative values.
int64_t pressureQ8(const Bme280Calib &c, int32_t t_fine, int32_t adc) {
    int64_t v1 = static_cast<int64_t>(t_fine) - 128000;
    int64_t v2 = v1 * v1 * c.p6;
    v2 += v1 * c.p5 * (1LL << 17);
    v2 += c.p4 * (1LL << 35);
    v1 = ((v1 * v1 * c.p3) >> 8) + v1 * c.p2 * (1LL << 12);
    v1 = (((1LL << 47) + v1) * c.p1) >> 33;
    if (v1 == 0) {
        return 0;
    }
    int64_t p = 1048576 - adc;
    p = ((p * (1LL << 31) - v2) * 3125) / v1;
    v1 = (static_cast<int64_t>(c.p9) * (p >> 13) * (p >> 13)) >> 25;
    v2 = (static_cast<int64_t>(c.p8) * p) >> 19;
    return ((p + v1 + v2) >> 8) + c.p7 * 16LL;
}

/// Humidity in 1/1024 % (datasheet 4.2.3), computed in 64 bits so that no input can overflow.
int64_t humidityQ10(const Bme280Calib &c, int32_t t_fine, int32_t adc) {
    const int64_t t = static_cast<int64_t>(t_fine) - 76800;
    const int64_t a = (static_cast<int64_t>(adc) * 16384 - c.h4 * 1048576LL - c.h5 * t + 16384) >> 15;
    const int64_t b = ((((t * c.h6) >> 10) * (((t * c.h3) >> 11) + 32768)) >> 10) + 2097152;
    int64_t v = a * ((b * c.h2 + 8192) >> 14);
    v -= ((((v >> 15) * (v >> 15)) >> 7) * c.h1) >> 4;
    v = v < 0 ? 0 : (v > 419430400 ? 419430400 : v);
    return v >> 12;
}

}  // namespace

bool parseBme280Calib(const uint8_t *b, const uint8_t *h, Bme280Calib &c) {
    c.t1 = u16(b);
    c.t2 = s16(b + 2);
    c.t3 = s16(b + 4);
    c.p1 = u16(b + 6);
    c.p2 = s16(b + 8);
    c.p3 = s16(b + 10);
    c.p4 = s16(b + 12);
    c.p5 = s16(b + 14);
    c.p6 = s16(b + 16);
    c.p7 = s16(b + 18);
    c.p8 = s16(b + 20);
    c.p9 = s16(b + 22);
    c.h1 = b[25];  // 0xA1; 0xA0 is unused
    c.h2 = s16(h);
    c.h3 = h[2];
    c.h4 = static_cast<int16_t>(static_cast<int8_t>(h[3]) * 16 + (h[4] & 0x0F));
    c.h5 = static_cast<int16_t>(static_cast<int8_t>(h[5]) * 16 + (h[4] >> 4));
    c.h6 = static_cast<int8_t>(h[6]);
    return c.t1 != 0 && c.t1 != 0xFFFF && c.p1 != 0 && c.p1 != 0xFFFF;
}

Bme280Values compensateBme280(const Bme280Calib &c, const uint8_t *d) {
    Bme280Values v;
    const int32_t adc_p = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4);
    const int32_t adc_t = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4);
    const int32_t adc_h = (d[6] << 8) | d[7];
    // Reset values of the data registers mean "not measured".
    if (adc_t == 0x80000 || adc_t == 0 || adc_t == 0xFFFFF) {
        return v;
    }
    const int32_t t_fine = fineTemperature(c, adc_t);
    v.t = static_cast<float>(t_fine) / 5120.0f;
    v.t_ok = v.t >= -40.0f && v.t <= 85.0f;
    if (!v.t_ok) {
        return v;  // pressure and humidity depend on it
    }
    if (adc_p != 0x80000 && adc_p != 0 && adc_p != 0xFFFFF) {
        v.p = static_cast<float>(pressureQ8(c, t_fine, adc_p)) / 25600.0f;
        v.p_ok = v.p >= 300.0f && v.p <= 1100.0f;
    }
    if (adc_h != 0x8000 && adc_h != 0 && adc_h != 0xFFFF) {
        v.rh = static_cast<float>(humidityQ10(c, t_fine, adc_h)) / 1024.0f;
        v.rh_ok = true;  // limited to 0-100 % by the formula
    }
    return v;
}

}  // namespace logic
