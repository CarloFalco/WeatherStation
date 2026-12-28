#pragma once
/**
 * @file power.h
 * @brief Interface of the switched sensor rail (3V3_SW). Implementation: phase 2.
 */

namespace drivers {

/// Control of the switched 3V3_SW rail (spec 01, "Ramo sensori commutato").
class SensorRail {
public:
    virtual ~SensorRail() = default;
    /// Switch the rail on (SENS_EN high); the caller waits for stabilisation.
    virtual void on() = 0;
    /// Close I2C, turn SDA/SCL into inputs, then switch the rail off.
    virtual void off() = 0;
};

}  // namespace drivers
