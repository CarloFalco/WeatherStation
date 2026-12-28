#pragma once
/**
 * @file pulse_input.h
 * @brief Interrupt-driven counter for an active-low reed contact, working in light sleep too.
 *
 * The interrupt is level-triggered and each service flips the level: this is the only
 * scheme that works both awake and as a light-sleep wake-up source (edges are not detected
 * while sleeping). All the state shared with the ISR is protected by a spinlock.
 */
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <stddef.h>
#include <stdint.h>

#include "debounce.h"

namespace drivers {

/// Where the pull-up of a contact is.
enum class PullUp : uint8_t {
    External,  ///< Fixed resistor on the PCB (RAIN).
    Internal,  ///< Internal one, on only between begin() and end() (ANEMO, D-020).
};

class PulseInput {
public:
    /**
     * @param pin         GPIO number.
     * @param lockout_us  Debounce time.
     * @param pull        External or internal pull-up.
     * @param log         Optional buffer for the pulse timestamps (us from begin()).
     * @param log_size    Capacity of @p log; later pulses are counted but not logged.
     */
    PulseInput(int pin, uint32_t lockout_us, PullUp pull, uint32_t *log = nullptr, size_t log_size = 0)
        : pin_(static_cast<gpio_num_t>(pin)), debouncer_(lockout_us), pull_(pull), log_(log), log_size_(log_size) {}

    /// Configure the pin and start counting from the current level: a contact that is already
    /// closed is not a pulse. With the internal pull-up it first waits for the filter to charge.
    bool begin();
    /// Stop counting. With the internal pull-up the pin is also parked.
    void end();
    /**
     * @brief Park an input with internal pull-up: pull-up off, pull-down on, input buffer off.
     *
     * A contact resting closed to GND then draws no current and the pad never floats. The state is
     * latched with the LP pad hold, so it survives deep sleep (LP peripherals are powered down
     * there) and resets, until begin(). LP GPIOs (0-7) only. Can be called at any time.
     */
    void park();

    /// Atomically read and clear the counter.
    uint32_t take();
    /// Timestamps logged so far.
    size_t logged();
    /// True if the contact is open and past the bounce time.
    bool released();
    /// True if the last level handled by the ISR was low (that closure is already counted).
    bool lowCounted();
    /// Current pin level.
    bool isLow() const { return gpio_get_level(pin_) == 0; }

    /// Arm the light-sleep wake-up on the level opposite to the last one seen.
    void armWakeup();

private:
    static void isr(void *self);
    void onInterrupt();

    gpio_num_t pin_;
    logic::Debouncer debouncer_;
    PullUp pull_;
    uint32_t *log_;
    size_t log_size_;
    size_t logged_ = 0;
    uint32_t count_ = 0;
    int64_t start_us_ = 0;
    bool active_ = false;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

}  // namespace drivers
