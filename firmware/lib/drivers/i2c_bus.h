#pragma once
/**
 * @file i2c_bus.h
 * @brief Register access on the sensor bus. Every transaction is bounded and checked.
 */
#include <stddef.h>
#include <stdint.h>

namespace drivers {

/// Read consecutive registers. @return false if any part of the transaction fails.
bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n);
/// Write bytes starting from a register. @return false without acknowledge.
bool i2cWrite(uint8_t addr, uint8_t reg, const uint8_t *data, size_t n);

}  // namespace drivers
