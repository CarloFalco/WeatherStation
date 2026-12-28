#pragma once
/**
 * @file debounce.h
 * @brief Pulse debouncing and button hold detection (pure logic, driven by timestamps).
 */
#include <stdint.h>

namespace logic {

/// Lockout for the rain reed. RC filter 48k x 100 nF: VIH is reached 6.7 ms after release.
constexpr uint32_t kRainLockoutUs = 50000;
/**
 * Lockout for the anemometer reed. The internal pull-up is 45 kohm typical (ESP32-C6 datasheet
 * v1.6, table 5-4; no minimum or maximum given). With 1k + 10 nF +10 % the release takes 0.70 ms to
 * reach VIH (0.75 VDD), 0.56 ms of which between the thresholds, where noise can toggle the input.
 * The lockout covers that interval even with a pull-up more than three times larger, or with the
 * optional external 100k alone. A pulse needs 2.7 ms of open contact: 185 Hz (123 m/s with 0.667 m/s
 * per Hz) at 50 % duty cycle, 92 Hz (62 m/s) at 25 % open time.
 */
constexpr uint32_t kAnemoLockoutUs = 2000;
/// Lockout for the reset button (47k x 100 nF).
constexpr uint32_t kButtonLockoutUs = 50000;

/**
 * @brief Counts falling edges of an active-low contact, ignoring bounces.
 *
 * An edge is counted at once (leading edge) only when the input had been stable high for at
 * least the lockout time, so neither closing nor opening bounces are counted twice.
 */
class Debouncer {
public:
    explicit Debouncer(uint32_t lockout_us) : lockout_us_(lockout_us) {}

    /// Set the initial level; an input that starts high is considered already stable.
    void reset(bool high, int64_t now_us) {
        high_ = high;
        last_edge_us_ = high ? now_us - static_cast<int64_t>(lockout_us_) : now_us;
    }

    /// Feed the current level. @return true if a new pulse must be counted.
    bool update(bool high, int64_t now_us) {
        if (high == high_) {
            return false;
        }
        const bool stable = (now_us - last_edge_us_) >= static_cast<int64_t>(lockout_us_);
        high_ = high;
        last_edge_us_ = now_us;
        return !high && stable;
    }

    /// Last level seen.
    bool high() const { return high_; }

    /// True if the contact is open and past the bounce time: a new edge would be a new pulse.
    bool released(int64_t now_us) const {
        return high_ && (now_us - last_edge_us_) >= static_cast<int64_t>(lockout_us_);
    }

private:
    uint32_t lockout_us_;
    bool high_ = true;
    int64_t last_edge_us_ = 0;
};

/// Detects a button kept pressed for a minimum time, tolerating short bounces.
class HoldDetector {
public:
    enum class State : uint8_t { Pressed, Held, Released };

    HoldDetector(int64_t start_us, uint32_t hold_us) : start_us_(start_us), hold_us_(hold_us) {}

    /// Feed the current level (active low).
    State update(bool low, int64_t now_us) {
        if (low) {
            high_since_us_ = -1;
            return (now_us - start_us_ >= static_cast<int64_t>(hold_us_)) ? State::Held : State::Pressed;
        }
        if (high_since_us_ < 0) {
            high_since_us_ = now_us;
        }
        return (now_us - high_since_us_ >= static_cast<int64_t>(kButtonLockoutUs)) ? State::Released
                                                                                  : State::Pressed;
    }

private:
    int64_t start_us_;
    uint32_t hold_us_;
    int64_t high_since_us_ = -1;
};

}  // namespace logic
