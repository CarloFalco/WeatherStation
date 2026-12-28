/**
 * @file main.cpp
 * @brief Gateway entry point (skeleton): LoRa receiver to MQTT. Implemented in phase 2.
 */
#include <Arduino.h>
#include "pins_gateway.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.h.example"  // build without credentials (CI)
#endif

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

/// Initialise serial; WiFi, MQTT and LoRa are added in phase 2.
void setup() {
    Serial.begin(115200);
    Serial.printf("gateway fw %s, mqtt %s:%d\n", FW_VERSION, MQTT_HOST, MQTT_PORT);
}

/// Receive loop placeholder.
void loop() {
    delay(1000);
}
