#pragma once
#include "driver/gpio.h"
#define ESP_FAIL -1
enum adc_unit_t { ADC_UNIT_1 };
enum adc_channel_t { ADC_CHANNEL_0 };
enum adc_atten_t { ADC_ATTEN_DB_12 = 3 };
enum adc_bitwidth_t { ADC_BITWIDTH_12 = 12 };
typedef int *adc_oneshot_unit_handle_t;
struct adc_oneshot_unit_init_cfg_t {
    adc_unit_t unit_id;
};
struct adc_oneshot_chan_cfg_t {
    adc_atten_t atten;
    adc_bitwidth_t bitwidth;
};
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *cfg, adc_oneshot_unit_handle_t *out);
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t, adc_channel_t, const adc_oneshot_chan_cfg_t *);
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t, adc_channel_t channel, int *raw);
esp_err_t adc_oneshot_io_to_channel(int pin, adc_unit_t *unit, adc_channel_t *channel);
