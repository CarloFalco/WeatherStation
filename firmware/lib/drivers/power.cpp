#include "power.h"

#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_sleep.h>
#include <esp_timer.h>

#include "pulse_input.h"

namespace drivers {

namespace {
/// Below this time entering light sleep costs more than waiting.
constexpr int64_t kMinLightSleepUs = 1500;

gpio_num_t gpio(int pin) {
    return static_cast<gpio_num_t>(pin);
}
}  // namespace

void keepPinInLightSleep(int pin) {
    gpio_sleep_sel_dis(gpio(pin));
}

void disableUart0() {
    esp_deep_sleep_disable_rom_logging();  // kept in the always-on domain: valid from the next boot
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << GPIO_NUM_16) | (1ULL << GPIO_NUM_17);
    cfg.mode = GPIO_MODE_DISABLE;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    // The default light-sleep configuration of ESP-IDF enables pull-ups on the UART0 pins.
    keepPinInLightSleep(GPIO_NUM_16);
    keepPinInLightSleep(GPIO_NUM_17);
}

void SensorRail::init() {
    // Drive low before releasing the hold, so the output never glitches.
    pinMode(en_, OUTPUT);
    digitalWrite(en_, LOW);
    gpio_hold_dis(gpio(en_));
    keepPinInLightSleep(en_);
    releaseBus();
}

void SensorRail::on() {
    digitalWrite(en_, HIGH);
}

bool SensorRail::beginBus() {
    bus_open_ = Wire.begin(sda_, scl_, 400000U);
    if (bus_open_) {
        Wire.setTimeOut(20);  // a dead bus must not stall the cycle
        keepPinInLightSleep(sda_);
        keepPinInLightSleep(scl_);
    }
    return bus_open_;
}

void SensorRail::releaseBus() {
    if (bus_open_) {
        Wire.end();
        bus_open_ = false;
    }
    pinMode(sda_, INPUT);  // INPUT also disables the internal pull-ups
    pinMode(scl_, INPUT);
}

void SensorRail::off() {
    // Order matters: driven or pulled-up lines would feed 3V3_SW through the protection diodes.
    releaseBus();
    digitalWrite(en_, LOW);
}

void SensorRail::holdOff() {
    gpio_hold_en(gpio(en_));
}

void LightSleeper::add(PulseInput *input) {
    for (PulseInput *&slot : inputs_) {
        if (slot == nullptr) {
            slot = input;
            return;
        }
    }
}

void LightSleeper::remove(PulseInput *input) {
    for (PulseInput *&slot : inputs_) {
        if (slot == input) {
            slot = nullptr;
        }
    }
}

void LightSleeper::sleepOnce(int64_t deadline_us, int high_pin) {
    const int64_t left = deadline_us - esp_timer_get_time();
    if (left <= 0) {
        return;
    }
    if (left < kMinLightSleepUs) {
        delayMicroseconds(static_cast<uint32_t>(left));
        return;
    }
#if CORE_DEBUG_LEVEL > 0
    Serial.flush();
#endif
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(left));
    esp_sleep_enable_gpio_wakeup();
    if (high_pin >= 0) {
        gpio_wakeup_enable(gpio(high_pin), GPIO_INTR_HIGH_LEVEL);
    }
    for (PulseInput *input : inputs_) {
        if (input != nullptr) {
            input->armWakeup();
        }
    }
    // If a wake-up level is already present the call returns at once: no event is lost.
    esp_light_sleep_start();
    if (high_pin >= 0) {
        gpio_wakeup_disable(gpio(high_pin));
    }
}

void LightSleeper::sleepUntil(int64_t deadline_us) {
    while (esp_timer_get_time() < deadline_us) {
        sleepOnce(deadline_us);
    }
}

}  // namespace drivers
