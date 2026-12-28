#include "pulse_input.h"

#include <Arduino.h>
#include <driver/rtc_io.h>
#include <esp_timer.h>
#include <hal/gpio_ll.h>

namespace drivers {

namespace {
/// Charge time of 1k + 10 nF through the internal pull-up: 0.7 ms to VIH with the typical 45k
/// (datasheet table 5-4, no tolerance given), 1.5 ms with the external 100k.
/// At least 3 ms are guaranteed: delay(n) may last up to one 1 ms tick less than n.
constexpr uint32_t kChargeMs = 4;
}  // namespace

bool PulseInput::begin() {
    if (rtc_gpio_is_valid_gpio(pin_)) {
        rtc_gpio_hold_dis(pin_);  // EXT1 and park() leave the pad routed to the LP domain
        rtc_gpio_deinit(pin_);
    }
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << pin_;
    cfg.mode = GPIO_MODE_INPUT;
    cfg.pull_up_en = pull_ == PullUp::Internal ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&cfg) != ESP_OK) {
        return false;
    }
    const esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {  // INVALID_STATE: already installed
        return false;
    }
    gpio_sleep_sel_dis(pin_);  // keep input and pull-up active in light sleep
    if (parkable_) {
        delay(kChargeMs);
    }

    const bool high = gpio_get_level(pin_) != 0;
    portENTER_CRITICAL(&mux_);
    start_us_ = esp_timer_get_time();
    debouncer_.reset(high, start_us_);
    count_ = 0;
    logged_ = 0;
    if (mirror_ != nullptr) {
        mirror_->set(0);
    }
    portEXIT_CRITICAL(&mux_);

    gpio_set_intr_type(pin_, high ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
    if (gpio_isr_handler_add(pin_, isr, this) != ESP_OK) {  // also enables the interrupt
        return false;
    }
    active_ = true;
    return true;
}

void PulseInput::end() {
    if (active_) {
        gpio_isr_handler_remove(pin_);  // also disables the interrupt
        gpio_wakeup_disable(pin_);
        gpio_set_intr_type(pin_, GPIO_INTR_DISABLE);
        active_ = false;
    }
    if (parkable_) {
        park();
    }
}

void PulseInput::park() {
    // Digital pulls off first: the pad must not have two owners when it is released later.
    rtc_gpio_hold_dis(pin_);
    gpio_pullup_dis(pin_);
    gpio_pulldown_dis(pin_);
    rtc_gpio_init(pin_);
    rtc_gpio_set_direction(pin_, RTC_GPIO_MODE_DISABLED);
    rtc_gpio_pullup_dis(pin_);
    if (pull_ == PullUp::Internal) {
        rtc_gpio_pulldown_en(pin_);
    } else {
        rtc_gpio_pulldown_dis(pin_);
    }
    rtc_gpio_hold_en(pin_);
}

void PulseInput::setPullUp(PullUp pull) {
    pull_ = pull;
    park();
}

void PulseInput::isr(void *self) {
    static_cast<PulseInput *>(self)->onInterrupt();
}

void PulseInput::onInterrupt() {
    const bool high = gpio_ll_get_level(&GPIO, pin_) != 0;
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&mux_);
    if (debouncer_.update(high, now)) {
        ++count_;
        if (mirror_ != nullptr) {
            mirror_->set(count_);
        }
        if (logged_ < log_size_) {
            log_[logged_++] = static_cast<uint32_t>(now - start_us_);
        }
    }
    // Wait for the opposite level: an interrupt is always pending on the next change.
    gpio_ll_set_intr_type(&GPIO, pin_, high ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
    portEXIT_CRITICAL_ISR(&mux_);
}

uint32_t PulseInput::take() {
    portENTER_CRITICAL(&mux_);
    const uint32_t n = count_;
    count_ = 0;
    if (mirror_ != nullptr) {
        mirror_->set(0);
    }
    portEXIT_CRITICAL(&mux_);
    return n;
}

size_t PulseInput::logged() {
    portENTER_CRITICAL(&mux_);
    const size_t n = logged_;
    portEXIT_CRITICAL(&mux_);
    return n;
}

bool PulseInput::released() {
    portENTER_CRITICAL(&mux_);
    const bool r = debouncer_.released(esp_timer_get_time());
    portEXIT_CRITICAL(&mux_);
    return r;
}

bool PulseInput::lowCounted() {
    portENTER_CRITICAL(&mux_);
    const bool low = !debouncer_.high();
    portEXIT_CRITICAL(&mux_);
    return low;
}

void PulseInput::armWakeup() {
    if (!active_) {
        return;
    }
    // The ISR must not flip the level between reading it and arming the pin. If it does so
    // right after this block, the pin is already at the armed level and the sleep ends at once.
    portENTER_CRITICAL(&mux_);
    gpio_wakeup_enable(pin_, debouncer_.high() ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
    portEXIT_CRITICAL(&mux_);
}

}  // namespace drivers
