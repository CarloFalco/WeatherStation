#pragma once
#include "driver/gpio.h"
enum rtc_gpio_mode_t { RTC_GPIO_MODE_INPUT_ONLY, RTC_GPIO_MODE_DISABLED = 3 };
inline bool rtc_gpio_is_valid_gpio(gpio_num_t pin) { return pin < 8; }
inline esp_err_t rtc_gpio_init(gpio_num_t) { return ESP_OK; }
inline esp_err_t rtc_gpio_deinit(gpio_num_t) { return ESP_OK; }
inline esp_err_t rtc_gpio_set_direction(gpio_num_t, rtc_gpio_mode_t) { return ESP_OK; }
inline esp_err_t rtc_gpio_hold_en(gpio_num_t) { return ESP_OK; }
inline esp_err_t rtc_gpio_hold_dis(gpio_num_t) { return ESP_OK; }
esp_err_t rtc_gpio_pullup_dis(gpio_num_t pin);
esp_err_t rtc_gpio_pulldown_en(gpio_num_t pin);
esp_err_t rtc_gpio_pulldown_dis(gpio_num_t pin);
