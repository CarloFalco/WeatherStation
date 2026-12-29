#pragma once
/**
 * @file radio_supervisor.h
 * @brief When the gateway must (re)start its radio.
 */
#include <stdint.h>

namespace logic {

/// Decides what the radio loop of the gateway does next. Times in ms, wrap-around safe.
class RadioSupervisor {
public:
    /// Pause between failed attempts.
    static constexpr uint32_t kRetryMs = 10000;
    /// With no packet for this time the radio is started again: it may have been disturbed.
    static constexpr uint32_t kSilenceMs = 30UL * 60UL * 1000UL;

    /// True if the radio must be started now.
    bool mustStart(uint32_t now_ms) const {
        if (!running_) {
            return !failed_ || now_ms - last_ms_ >= kRetryMs;
        }
        return now_ms - last_ms_ >= kSilenceMs;
    }
    /// Outcome of a start.
    void started(bool ok, uint32_t now_ms) {
        running_ = ok;
        failed_ = !ok;
        last_ms_ = now_ms;
    }
    /// A packet was handled; `receiving` is false if reception could not be resumed: restart at once.
    void packetHandled(bool receiving, uint32_t now_ms) {
        running_ = receiving;
        failed_ = false;
        last_ms_ = now_ms;
    }
    bool running() const { return running_; }

private:
    bool running_ = false;
    bool failed_ = false;
    uint32_t last_ms_ = 0;
};

}  // namespace logic
