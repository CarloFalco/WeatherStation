#include "battery.h"

#include <stddef.h>

namespace logic {

namespace {
struct Point {
    float volts;
    float soc;
};
/// Typical resting curve of a Li-ion 1S cell; estimate, to be tuned on the real cell.
constexpr Point kCurve[] = {
    {3.30f, 0.0f},  {3.50f, 5.0f},  {3.68f, 10.0f}, {3.74f, 20.0f}, {3.77f, 30.0f}, {3.79f, 40.0f},
    {3.82f, 50.0f}, {3.87f, 60.0f}, {3.92f, 70.0f}, {3.98f, 80.0f}, {4.06f, 90.0f}, {4.18f, 100.0f},
};
constexpr size_t kPoints = sizeof(kCurve) / sizeof(kCurve[0]);
}  // namespace

float batterySoc(float volts) {
    if (!(volts > kCurve[0].volts)) {
        return 0.0f;
    }
    for (size_t i = 1; i < kPoints; ++i) {
        if (volts < kCurve[i].volts) {
            const Point &a = kCurve[i - 1];
            const Point &b = kCurve[i];
            return a.soc + (b.soc - a.soc) * (volts - a.volts) / (b.volts - a.volts);
        }
    }
    return 100.0f;
}

bool batteryIsLow(bool known, float volts) {
    return known && volts < kLowBatteryV;
}

bool batteryBlocksCycle(bool known, float volts, uint8_t &was_low, uint8_t &blind) {
    if (known) {
        was_low = batteryIsLow(true, volts) ? 1 : 0;
        blind = 0;
        return was_low != 0;
    }
    if (was_low != 0 && blind < kMaxBlindLowCycles) {
        ++blind;
        return true;
    }
    was_low = 0;
    return false;
}

bool batteryCurrentMa(bool charge_ok, float charge_ma, bool load_ok, float load_ma, float &net_ma) {
    if (!charge_ok || !load_ok) {
        return false;
    }
    net_ma = charge_ma - load_ma;
    return true;
}

float ina3221BusVolts(uint16_t reg) {
    return static_cast<float>(static_cast<int16_t>(reg) / 8) * 0.008f;
}

float ina3221CurrentMa(uint16_t reg, float shunt_mohm) {
    if (shunt_mohm <= 0.0f) {
        return 0.0f;
    }
    const float microvolts = static_cast<float>(static_cast<int16_t>(reg) / 8) * 40.0f;
    return microvolts / shunt_mohm;  // uV / mOhm = mA
}

}  // namespace logic
