#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sim.h"

#define LOW 0
#define HIGH 1
#define INPUT 0x01
#define OUTPUT 0x03
#define RTC_NOINIT_ATTR
#ifndef CORE_DEBUG_LEVEL
#define CORE_DEBUG_LEVEL 0
#endif

void pinMode(int pin, int mode);
void digitalWrite(int pin, int level);
int digitalRead(int pin);
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
uint32_t millis();
int analogRead(int pin);
uint32_t analogReadMilliVolts(int pin);
inline void analogReadResolution(int) {}
