#pragma once
/**
 * @file bme280_math.h
 * @brief BME280 calibration words and compensation (datasheet BST-BME280-DS002 rev. 1.24, 4.2).
 */
#include <stdint.h>

namespace logic {

/// Factory trimming parameters (table 16).
struct Bme280Calib {
    uint16_t t1;
    int16_t t2, t3;
    uint16_t p1;
    int16_t p2, p3, p4, p5, p6, p7, p8, p9;
    uint8_t h1;
    int16_t h2;
    uint8_t h3;
    int16_t h4, h5;
    int8_t h6;
};

/// Compensated values; each one may be missing.
struct Bme280Values {
    bool t_ok = false, rh_ok = false, p_ok = false;
    float t = 0.0f;   ///< degC
    float rh = 0.0f;  ///< %
    float p = 0.0f;   ///< hPa
};

constexpr int kBme280Calib1Size = 26;  ///< Registers 0x88..0xA1.
constexpr int kBme280Calib2Size = 7;   ///< Registers 0xE1..0xE7.
constexpr int kBme280DataSize = 8;     ///< Registers 0xF7..0xFE.

/// Unpack the two calibration blocks. @return false if they are blank (sensor not ready or broken).
bool parseBme280Calib(const uint8_t *block1, const uint8_t *block2, Bme280Calib &c);

/**
 * @brief Compensate one burst read of the data registers.
 *
 * Values outside the operating range (table 1) and channels that were not measured are left out.
 */
Bme280Values compensateBme280(const Bme280Calib &c, const uint8_t *data);

}  // namespace logic
