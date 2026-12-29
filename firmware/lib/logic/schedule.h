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
/// Rain intensity that no real event sustains: beyond it the contact is chattering.
constexpr float kMaxRainMmPerHour = 1000.0f;
/// Rain wake-ups always allowed in a period, however short.
constexpr uint32_t kMinRainWakeLimit = 100;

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
 * @param rain_allowed  False while the contact is excluded because it chatters (RainPeriod).
 */
WakePlan planWake(bool rain_low, bool rain_counted, bool button_low, bool rain_allowed);

/// Rain wake-ups allowed in a period: kMaxRainMmPerHour with this calibration.
uint32_t rainWakeLimit(uint32_t period_s, float mm_per_pulse);

/**
 * @brief Rain of the current period and protection against a chattering contact (RTC memory).
 *
 * The pulses of a period are confirmed only when it closes. If the limit was reached they are not
 * rain: they are dropped and the period has no valid rain. Rain wake-ups stop until the next cycle;
 * if it happens again at the next attempt the pause grows to 1, 3, 7, 15 whole periods.
 */
struct RainPeriod {
    uint32_t pulses = 0;   ///< Pulses of the open period, not confirmed yet.
    uint32_t wakes = 0;    ///< Rain wake-ups in the open period.
    uint8_t level = 0;     ///< Consecutive attempts that reached the limit.
    uint8_t blocked = 0;   ///< Whole periods still to be skipped.

    bool wakeAllowed(uint32_t limit) const { return blocked == 0 && wakes < limit; }
    /**
     * @brief Close the period and open the next one: call it at the start of every cycle.
     * @param confirmed  Pulses to be counted as rain.
     * @return false if the rain of the period is unknown.
     */
    bool close(uint32_t limit, uint32_t &confirmed);
};

/// Longest time to wait for TxDone.
uint32_t txTimeoutMs(float airtime_ms);

/// True if the button must be checked for a long press: a button stuck low is served only once.
bool isNewPress(bool woke_on_button, bool low_now, bool low_at_sleep);

/// LoRa time on air in ms (SX1276 datasheet, 4.1.1.6; explicit header, CRC on).
float loraAirtimeMs(size_t payload_bytes, uint8_t sf, float bw_khz, uint8_t cr_denominator,
                    uint16_t preamble);

/// Shortest period (s) that respects the 1 % duty cycle with every transmission at full length.
uint32_t minPeriodForDutyCycle(float airtime_ms, int transmissions);

}  // namespace logic
