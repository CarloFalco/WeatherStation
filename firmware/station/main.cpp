/**
 * @file main.cpp
 * @brief Station entry point (skeleton). The full cycle of docs/spec/02-firmware.md
 *        is implemented in phase 2.
 */
#include <Arduino.h>
#include "config/pins.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

/// Measurement period in seconds (default of config.ini, interval_s).
static constexpr uint64_t kPeriodSeconds = 600;

/// Keep the sensor rail off from the first instruction, then sleep.
void setup() {
    pinMode(pins::SENS_EN, OUTPUT);
    digitalWrite(pins::SENS_EN, LOW);

    Serial.begin(115200);
    Serial.printf("station fw %s, wake cause %d\n", FW_VERSION,
                  static_cast<int>(esp_sleep_get_wakeup_cause()));

    // TODO(phase 2): rain count, sensor cycle, TX/ACK, fixed-period timer.
    esp_sleep_enable_timer_wakeup(kPeriodSeconds * 1000000ULL);
    esp_deep_sleep_start();
}

/// Never reached: the station always ends the cycle in deep sleep.
void loop() {}
