/**
 * @file bme280.cpp
 * @brief BME280 driver: one forced measurement with bounded waits (datasheet rev. 1.24).
 */
#include <Arduino.h>

#include "i2c_bus.h"
#include "sensors.h"

namespace drivers {

namespace {

constexpr uint8_t kRegId = 0xD0;
constexpr uint8_t kChipId = 0x60;
constexpr uint8_t kRegCalib1 = 0x88;
constexpr uint8_t kRegCalib2 = 0xE1;
constexpr uint8_t kRegCtrlHum = 0xF2;
constexpr uint8_t kRegStatus = 0xF3;
constexpr uint8_t kRegCtrlMeas = 0xF4;
constexpr uint8_t kRegConfig = 0xF5;
constexpr uint8_t kRegData = 0xF7;
constexpr uint8_t kStatusUpdating = 0x01;   ///< Calibration being copied from NVM.
constexpr uint8_t kStatusMeasuring = 0x08;  ///< Conversion in progress.
constexpr uint8_t kOversampling1 = 0x01;
constexpr uint8_t kForcedAllX1 = 0x25;  ///< osrs_t = 1, osrs_p = 1, mode = forced.
/// Longest measurement with every channel x1 (section 9.1): 9.3 ms. delay(n) may last n - 1 ms.
constexpr uint32_t kMeasureMs = 11;
constexpr int kPolls = 5;
constexpr uint32_t kPollMs = 2;

/// Wait until the bits are clear, at most kPolls reads. A failed read is a failure, not "busy".
bool waitClear(uint8_t addr, uint8_t bits) {
    for (int i = 0; i < kPolls; ++i) {
        uint8_t status = 0;
        if (!i2cRead(addr, kRegStatus, &status, 1)) {
            return false;
        }
        if ((status & bits) == 0) {
            return true;
        }
        delay(kPollMs);
    }
    return false;
}

bool find(uint8_t &addr) {
    for (const uint8_t a : {uint8_t{0x76}, uint8_t{0x77}}) {
        uint8_t id = 0;
        if (i2cRead(a, kRegId, &id, 1) && id == kChipId) {
            addr = a;
            return true;
        }
    }
    return false;
}

}  // namespace

bool readBme280(logic::Bme280Values &out) {
    out = logic::Bme280Values{};
    uint8_t addr = 0;
    uint8_t calib1[logic::kBme280Calib1Size];
    uint8_t calib2[logic::kBme280Calib2Size];
    logic::Bme280Calib calib;
    // The rail was just switched on, so the chip is in its reset state: no soft reset is needed.
    if (!find(addr) || !waitClear(addr, kStatusUpdating) || !i2cRead(addr, kRegCalib1, calib1, sizeof(calib1)) ||
        !i2cRead(addr, kRegCalib2, calib2, sizeof(calib2)) || !logic::parseBme280Calib(calib1, calib2, calib)) {
        return false;
    }
    const uint8_t filter_off = 0;
    // ctrl_hum takes effect only with the following write of ctrl_meas (section 5.4.3).
    if (!i2cWrite(addr, kRegCtrlHum, &kOversampling1, 1) || !i2cWrite(addr, kRegConfig, &filter_off, 1) ||
        !i2cWrite(addr, kRegCtrlMeas, &kForcedAllX1, 1)) {
        return false;
    }
    delay(kMeasureMs);
    uint8_t data[logic::kBme280DataSize];
    if (!waitClear(addr, kStatusMeasuring) || !i2cRead(addr, kRegData, data, sizeof(data))) {
        return false;
    }
    out = logic::compensateBme280(calib, data);
    return out.t_ok || out.p_ok || out.rh_ok;
}

}  // namespace drivers
