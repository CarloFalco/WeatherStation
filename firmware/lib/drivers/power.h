#pragma once
/**
 * @file power.h
 * @brief Switched sensor rail (3V3_SW) and light sleep.
 */
#include <stdint.h>

namespace drivers {

class PulseInput;

/// Time from SENS_EN high to usable sensors (see tools/energy_budget.yaml).
constexpr uint32_t kRailSettleUs = 50000;

/// Control of the switched 3V3_SW rail (spec 01, "Ramo sensori commutato") and of its I2C bus.
class SensorRail {
public:
    /// GPIO numbers: enable (active high), I2C data and clock.
    SensorRail(int en, int sda, int scl) : en_(en), sda_(sda), scl_(scl) {}

    /// Put the pins in the safe state (rail off, bus released) and drop the deep-sleep hold.
    void init();
    /// Switch the rail on; the caller waits kRailSettleUs, then calls beginBus().
    void on();
    /// Start I2C at 400 kHz.
    bool beginBus();
    /// True between beginBus() and off().
    bool busOpen() const { return bus_open_; }
    /// Close I2C, turn SDA/SCL into inputs without pull-ups, then switch the rail off.
    void off();
    /// Latch SENS_EN low for deep sleep (the external 100k pull-down stays mandatory, D-009).
    void holdOff();

private:
    void releaseBus();
    int en_;
    int sda_;
    int scl_;
    bool bus_open_ = false;
};

/// Configure a pin so that it keeps its state and works during light sleep (ESP-IDF isolates
/// every pin by default: SENS_EN would fall and switch the sensors off).
void keepPinInLightSleep(int pin);

/**
 * @brief Disconnect UART0 (GPIO16 TX, GPIO17 RX) and silence the ROM boot messages.
 *
 * Field builds only. With jumper J5 removed the CP2102N on the DevKit is unpowered: a high TX
 * would feed it through its input. TX stays high from reset until this call (ROM and bootloader
 * enable UART0): that part cannot be removed by the application.
 */
void disableUart0();

/**
 * @brief Light sleep with GPIO and timer wake-up.
 *
 * GPIO wake-up on the ESP32-C6 is level-triggered: every registered pulse input is armed on
 * the level opposite to the current one, so both edges wake the CPU and none is lost.
 */
class LightSleeper {
public:
    static constexpr int kMaxInputs = 2;

    /// Register / unregister a pulse input that must be able to wake the CPU.
    void add(PulseInput *input);
    void remove(PulseInput *input);

    /**
     * @brief Sleep until the deadline or any event; the caller checks what happened.
     * @param deadline_us  esp_timer time.
     * @param high_pin     Extra pin that wakes the CPU when high, or -1.
     */
    void sleepOnce(int64_t deadline_us, int high_pin = -1);

    /// Sleep until the deadline, serving pulse interrupts in between.
    void sleepUntil(int64_t deadline_us);

private:
    PulseInput *inputs_[kMaxInputs] = {nullptr, nullptr};
};

}  // namespace drivers
