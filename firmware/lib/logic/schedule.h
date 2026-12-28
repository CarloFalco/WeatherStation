#pragma once
/**
 * @file schedule.h
 * @brief Fixed-period scheduling, wake-up planning and LoRa airtime (pure logic).
 *
 * Times are microseconds of the RTC clock, which keeps running in deep sleep.
 */
#include <stddef.h>
#include <stdint.h>

namespace logic {

constexpr int64_t kUsPerSecond = 1000000;
/// Sleep time when the battery is low (spec 02).
constexpr uint32_t kLowBatterySleepS = 3600;
/// A wake-up this close to the deadline starts the cycle at once.
constexpr int64_t kDueSlackUs = 500000;
/// Shortest deep sleep that is ever requested.
constexpr int64_t kMinSleepUs = 100000;
/// More rain wake-ups than this in one period mean a chattering contact (> 90 mm per period).
constexpr uint32_t kMaxRainWakesPerPeriod = 200;

/// True if the measurement cycle must run now (also when the clock was reset).
bool isCycleDue(int64_t now_us, int64_t deadline_us, uint32_t period_s);

/**
 * @brief Next deadline on the fixed grid defined by the previous one.
 *
 * Missed periods are skipped without shifting the grid. With no valid previous deadline
 * (cold start or clock reset) a new grid starts at @p now_us.
 */
int64_t nextDeadline(int64_t deadline_us, int64_t now_us, uint32_t period_s);

/// Residual sleep to the deadline, limited to [kMinSleepUs, max_s].
int64_t residualSleepUs(int64_t deadline_us, int64_t now_us, uint32_t max_s);

/// Inputs that may wake the station from deep sleep and state to remember.
struct WakePlan {
    bool rain_enabled;          ///< Wake on low: a new closure.
    bool rain_release_enabled;  ///< Wake on high: the stuck contact opens again.
    bool button_enabled;
    bool rain_low_at_sleep;  ///< Closed and already counted: not a new pulse at next boot.
    bool button_low_at_sleep;  ///< Already pressed: not a new press at next boot.
};

/**
 * @brief Decide which inputs can wake the chip (level-triggered, active low).
 *
 * An input stuck low never wakes on low: it would wake the chip forever. A closed rain contact
 * wakes once on its release instead, so that the following pulses are counted again.
 * @param rain_low      Rain contact currently closed.
 * @param rain_counted  That closure has already been counted; if not, waking at once is
 *                      correct because EXT1 will count it.
 * @param button_low    Button currently pressed.
 * @param rain_wakes    Rain wake-ups already served in this period.
 */
WakePlan planWake(bool rain_low, bool rain_counted, bool button_low, uint32_t rain_wakes);

/// True if the button must be checked for a long press: a button stuck low is served only once.
bool isNewPress(bool woke_on_button, bool low_now, bool low_at_sleep);

/// LoRa time on air in ms (SX1276 datasheet, 4.1.1.6; explicit header, CRC on).
float loraAirtimeMs(size_t payload_bytes, uint8_t sf, float bw_khz, uint8_t cr_denominator,
                    uint16_t preamble);

/// Shortest period (s) that respects the 1 % duty cycle with every transmission at full length.
uint32_t minPeriodForDutyCycle(float airtime_ms, int transmissions);

}  // namespace logic
