#pragma once
/**
 * @file sim.h
 * @brief Simulated ESP32-C6 board for native tests: clock, GPIO, I2C devices, SX1276, RTC memory.
 *
 * The headers in this folder replace Arduino, ESP-IDF and RadioLib with the subset used by
 * lib/drivers and station/main.cpp, which are compiled unchanged. Time is virtual: every call costs
 * some, sleeping jumps to the next event. The watchdog and deep sleep are C++ exceptions, so even
 * an endless loop in the code under test ends.
 */
#include <stddef.h>
#include <stdint.h>

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace sim {

struct DeepSleep {};
struct WatchdogReset {};
struct Brownout {};

/// Places where the simulated hardware can block for ever (bit mask in Board::hangs).
enum Hang : uint32_t {
    kHangBusBegin = 1, kHangBusEnd = 2, kHangI2c = 4, kHangAdc = 8, kHangRadioBegin = 16, kHangRadioTx = 32,
    kHangRadioRx = 64, kHangSpi = 128, kHangFsRead = 256, kHangFsWrite = 512, kHangPins = 1024,
};

/// I2C device: registers plus a possible fault.
struct I2cDevice {
    std::map<int, uint8_t> regs;
    bool present = true;
    int mute_after = -1;  ///< Transactions answered before going silent; -1 = never.
    /// Called on a register write, before storing it.
    std::function<void(int reg, uint8_t value)> on_write;
};

enum class Dio0 { Normal, StuckHigh, StuckLow };

struct Board {
    // Clock
    int64_t now_us = 0;         ///< RTC time since power-on.
    int64_t boot_us = 0;        ///< Time of the last reset (esp_timer = now - boot).
    int64_t watchdog_us = -1;   ///< Absolute expiry, -1 = off.
    int64_t awake_us = 0;       ///< CPU active, not in light sleep, in this wake-up.
    std::multimap<int64_t, std::function<void()>> events;

    // Pins
    struct Pin {
        bool level = false;
        bool output = false;
        bool pull_up = false, pull_down = false;
        int intr_type = 0;
        bool intr_enabled = false;
        bool wake_enabled = false;
        void (*isr)(void *) = nullptr;
        void *arg = nullptr;
    } pin[31];

    // Sleep
    bool timer_wake = false, gpio_wake = false;
    uint64_t timer_us = 0;
    uint64_t ext1_low = 0, ext1_high = 0;
    uint32_t wake_causes = 0, ext1_status = 0;
    int reset_reason = 0;

    // I2C
    bool bus_stuck = false;
    bool bus_open = false;
    std::map<int, I2cDevice> i2c;
    int i2c_transactions = 0;

    // Radio
    bool radio_present = true;
    Dio0 dio0 = Dio0::Normal;
    bool acks = true;            ///< The gateway answers.
    bool radio_asleep = false;   ///< Real state of the chip; it survives resets of the station.
    uint32_t radio_irq = 0;
    bool irq_reads_ones = false;  ///< The IRQ register always reads 0xFF.
    bool receiving = false;
    std::string rx;              ///< Packet waiting in the FIFO.
    std::vector<std::string> sent;

    int soil_raw = 2150;
    bool adc_init_fails = false, adc_read_fails = false, adc_uncalibrated = false;
    float panel_v = 6.2f;        ///< Panel voltage before the divider.
    std::string config_file;     ///< Empty = missing.
    int config_writes = 0;
    std::string temp_file;
    bool mount_fails = false;    ///< Blank or damaged: formatting repairs it.
    bool flash_broken = false;   ///< Neither mounting nor formatting works.
    bool write_fails = false;
    bool file_unreadable = false;

    // Faults
    uint32_t hangs = 0;
    int64_t brownout_us = -1;    ///< Absolute time of the next brownout, -1 = none.
};

extern Board board;

/// Let time pass while awake (or in light sleep), firing events, interrupts and the watchdog.
void advance(int64_t us, bool awake = true);
/// Block for ever (until the watchdog) if this fault is active.
void maybeHang(Hang h);
/// Drive an input pin and serve its level interrupt.
void setPin(int pin, bool level);
/// Program a level change after some time.
void pinAt(int64_t delay_us, int pin, bool level);

}  // namespace sim
