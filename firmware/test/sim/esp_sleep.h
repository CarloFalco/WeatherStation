#pragma once
#include <stdint.h>
enum esp_sleep_source_t { ESP_SLEEP_WAKEUP_UNDEFINED, ESP_SLEEP_WAKEUP_ALL, ESP_SLEEP_WAKEUP_EXT0, ESP_SLEEP_WAKEUP_EXT1, ESP_SLEEP_WAKEUP_TIMER };
enum esp_sleep_ext1_wakeup_mode_t { ESP_EXT1_WAKEUP_ANY_LOW, ESP_EXT1_WAKEUP_ANY_HIGH };
int esp_sleep_disable_wakeup_source(esp_sleep_source_t);
int esp_sleep_enable_timer_wakeup(uint64_t us);
int esp_sleep_enable_gpio_wakeup();
int esp_sleep_enable_ext1_wakeup_io(uint64_t mask, esp_sleep_ext1_wakeup_mode_t mode);
uint32_t esp_sleep_get_wakeup_causes();
int esp_light_sleep_start();
[[noreturn]] void esp_deep_sleep_start();
inline void esp_deep_sleep_disable_rom_logging() {}
