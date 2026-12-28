#pragma once
#include "driver/gpio.h"
struct gpio_dev_t {};
extern gpio_dev_t GPIO;
inline int gpio_ll_get_level(gpio_dev_t *, gpio_num_t pin) { return gpio_get_level(pin); }
inline void gpio_ll_set_intr_type(gpio_dev_t *, gpio_num_t pin, gpio_int_type_t type) { gpio_set_intr_type(pin, type); }
