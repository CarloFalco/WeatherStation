#pragma once
/**
 * @file sim_impl.h
 * @brief Implementation of the simulated board; include it in exactly one test source.
 */
#include <LittleFS.h>
#include <RadioLib.h>
#include <Wire.h>
#include <driver/rtc_io.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_random.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <hal/gpio_ll.h>

#include "config/pins.h"
#include "protocol.h"
#include "schedule.h"

TwoWire Wire;
SPIClass SPI;
LittleFSFS LittleFS;
gpio_dev_t GPIO;

namespace sim {

Board board;

inline bool levelMatches(const Board::Pin &p) {
    return (p.intr_type == GPIO_INTR_LOW_LEVEL && !p.level) || (p.intr_type == GPIO_INTR_HIGH_LEVEL && p.level);
}

inline void serveInterrupts() {
    for (Board::Pin &p : board.pin) {
        for (int i = 0; i < 8 && p.intr_enabled && p.isr != nullptr && levelMatches(p); ++i) {
            p.isr(p.arg);
        }
    }
}

void setPin(int pin, bool level) {
    board.pin[pin].level = level;
    serveInterrupts();
}

void pinAt(int64_t delay_us, int pin, bool level) {
    board.events.emplace(board.now_us + delay_us, [pin, level] { setPin(pin, level); });
}

/// DIO0 follows the radio unless the line is broken.
inline void setDio0(bool level) {
    if (board.dio0 == Dio0::StuckHigh) level = true;
    if (board.dio0 == Dio0::StuckLow) level = false;
    setPin(pins::LORA_DIO0, level);
}

/// Jump to a time, firing the events on the way; `stop` ends it early after an event.
inline void runUntil(int64_t target, const std::function<bool()> &stop = nullptr) {
    while (true) {
        const bool event = !board.events.empty() && board.events.begin()->first <= target;
        const int64_t next = event ? board.events.begin()->first : target;
        if (board.brownout_us >= 0 && next >= board.brownout_us) {
            board.now_us = board.brownout_us > board.now_us ? board.brownout_us : board.now_us;
            board.brownout_us = -1;
            throw Brownout{};
        }
        if (board.watchdog_us >= 0 && next >= board.watchdog_us) {
            board.now_us = board.watchdog_us;
            throw WatchdogReset{};
        }
        board.now_us = next > board.now_us ? next : board.now_us;
        if (!event) {
            return;
        }
        const auto action = board.events.begin()->second;
        board.events.erase(board.events.begin());
        action();
        if (stop && stop()) {
            return;
        }
    }
}

void advance(int64_t us, bool awake) {
    static bool busy = false;  // calls made by interrupt handlers cost nothing
    if (busy) {
        return;
    }
    struct Guard {
        Guard() { busy = true; }
        ~Guard() { busy = false; }
    } guard;
    board.awake_us += awake ? us : 0;
    runUntil(board.now_us + us);
}

void maybeHang(Hang h) {
    while ((board.hangs & h) != 0) {
        advance(1000);
    }
}

}  // namespace sim

using sim::board;

// ---- Clock, pins ----------------------------------------------------------------------------
int64_t esp_timer_get_time() {
    sim::advance(1);
    return board.now_us - board.boot_us;
}
int sim_gettimeofday(timeval *tv, void *) {
    sim::advance(1);
    tv->tv_sec = static_cast<long>(board.now_us / 1000000);
    tv->tv_usec = static_cast<long>(board.now_us % 1000000);
    return 0;
}
uint32_t millis() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }
void delay(uint32_t ms) { sim::advance(static_cast<int64_t>(ms) * 1000); }
void delayMicroseconds(uint32_t us) { sim::advance(us); }
void pinMode(int pin, int mode) {
    sim::advance(1);
    board.pin[pin].output = mode == OUTPUT;
}
void digitalWrite(int pin, int level) {
    sim::advance(1);
    board.pin[pin].level = level != 0;
}
int digitalRead(int pin) {
    sim::advance(1);
    return board.pin[pin].level ? HIGH : LOW;
}
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *, adc_oneshot_unit_handle_t *out) {
    static int unit;
    *out = &unit;
    return ESP_OK;
}
esp_err_t adc_oneshot_io_to_channel(int pin, adc_unit_t *unit, adc_channel_t *channel) {
    *unit = ADC_UNIT_1;
    *channel = static_cast<adc_channel_t>(pin);  // ESP32-C6: ADC1_CHn is GPIOn
    return pin <= 6 ? ESP_OK : ESP_FAIL;
}
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t, adc_channel_t, const adc_oneshot_chan_cfg_t *) {
    return board.adc_init_fails ? ESP_FAIL : ESP_OK;
}
static adc_channel_t adc_last_channel;
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t, adc_channel_t channel, int *raw) {
    sim::maybeHang(sim::kHangAdc);
    sim::advance(50);
    adc_last_channel = channel;
    if (board.adc_read_fails) {
        return ESP_FAIL;
    }
    const float counts = board.panel_v / pins::VPAN_DIVIDER * 4095.0f / 3.3f;
    *raw = channel == pins::SOIL_ADC ? board.soil_raw : static_cast<int>(counts < 4095.0f ? counts : 4095.0f);
    return ESP_OK;
}
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *cfg, adc_cali_handle_t *out) {
    static int channel;
    channel = static_cast<int>(cfg->chan);
    *out = &channel;
    return ESP_OK;
}
esp_err_t adc_cali_delete_scheme_curve_fitting(adc_cali_handle_t) { return ESP_OK; }
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t calibration, int raw, int *millivolts) {
    *millivolts = (raw * 3300 + 2047) / 4095;
    if (*calibration != static_cast<int>(adc_last_channel)) {
        *millivolts += 100;  // the calibration of another channel gives a wrong voltage
    }
    return board.adc_uncalibrated ? ESP_FAIL : ESP_OK;
}
uint32_t esp_random() {
    static uint32_t x = 2463534242u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

esp_err_t gpio_config(const gpio_config_t *cfg) {
    sim::maybeHang(sim::kHangPins);
    for (int i = 0; i < 31; ++i) {
        if ((cfg->pin_bit_mask >> i) & 1) {
            board.pin[i].output = false;
            board.pin[i].pull_up = cfg->pull_up_en == GPIO_PULLUP_ENABLE;
            board.pin[i].pull_down = cfg->pull_down_en == GPIO_PULLDOWN_ENABLE;
            board.pin[i].intr_type = cfg->intr_type;
        }
    }
    return ESP_OK;
}
int gpio_get_level(gpio_num_t pin) { return board.pin[pin].level ? 1 : 0; }
esp_err_t gpio_set_intr_type(gpio_num_t pin, gpio_int_type_t type) {
    board.pin[pin].intr_type = type;
    return ESP_OK;
}
esp_err_t gpio_isr_handler_add(gpio_num_t pin, void (*isr)(void *), void *arg) {
    board.pin[pin].isr = isr;
    board.pin[pin].arg = arg;
    board.pin[pin].intr_enabled = true;
    return ESP_OK;
}
esp_err_t gpio_isr_handler_remove(gpio_num_t pin) {
    board.pin[pin].isr = nullptr;
    board.pin[pin].intr_enabled = false;
    return ESP_OK;
}
esp_err_t gpio_wakeup_enable(gpio_num_t pin, gpio_int_type_t type) {
    board.pin[pin].intr_type = type;
    board.pin[pin].wake_enabled = true;
    return ESP_OK;
}
esp_err_t gpio_wakeup_disable(gpio_num_t pin) {
    board.pin[pin].wake_enabled = false;
    return ESP_OK;
}
esp_err_t gpio_pullup_dis(gpio_num_t pin) {
    board.pin[pin].pull_up = false;
    return ESP_OK;
}
esp_err_t gpio_pulldown_dis(gpio_num_t pin) {
    board.pin[pin].pull_down = false;
    return ESP_OK;
}
esp_err_t rtc_gpio_pullup_dis(gpio_num_t pin) { return gpio_pullup_dis(pin); }
esp_err_t rtc_gpio_pulldown_en(gpio_num_t pin) {
    board.pin[pin].pull_down = true;
    return ESP_OK;
}
esp_err_t rtc_gpio_pulldown_dis(gpio_num_t pin) { return gpio_pulldown_dis(pin); }

// ---- Reset, watchdog, sleep -----------------------------------------------------------------
esp_reset_reason_t esp_reset_reason() { return static_cast<esp_reset_reason_t>(board.reset_reason); }
esp_err_t esp_task_wdt_reconfigure(const esp_task_wdt_config_t *cfg) {
    board.watchdog_us = board.now_us + static_cast<int64_t>(cfg->timeout_ms) * 1000;
    return ESP_OK;
}
int esp_sleep_disable_wakeup_source(esp_sleep_source_t) {
    board.timer_wake = board.gpio_wake = false;
    board.ext1_low = board.ext1_high = 0;
    return 0;
}
int esp_sleep_enable_timer_wakeup(uint64_t us) {
    board.timer_wake = true;
    board.timer_us = us;
    return 0;
}
int esp_sleep_enable_gpio_wakeup() {
    board.gpio_wake = true;
    return 0;
}
int esp_sleep_enable_ext1_wakeup_io(uint64_t mask, esp_sleep_ext1_wakeup_mode_t mode) {
    (mode == ESP_EXT1_WAKEUP_ANY_LOW ? board.ext1_low : board.ext1_high) |= mask;
    return 0;
}
uint32_t esp_sleep_get_wakeup_causes() { return board.wake_causes; }
int esp_light_sleep_start() {
    const auto wake = [] {
        for (const auto &p : board.pin) {
            if (board.gpio_wake && p.wake_enabled && sim::levelMatches(p)) return true;
        }
        return false;
    };
    board.awake_us += 500;  // entry and exit
    sim::advance(500);
    if (!wake()) {
        // The interrupt handler flips the level it waits for, so remember the edge.
        bool edge = false;
        sim::runUntil(board.now_us + static_cast<int64_t>(board.timer_us), [&] {
            for (const auto &p : board.pin) edge = edge || (p.wake_enabled && board.gpio_wake);
            return edge;
        });
    }
    sim::serveInterrupts();
    return 0;
}
void esp_deep_sleep_start() { throw sim::DeepSleep{}; }

// ---- I2C ------------------------------------------------------------------------------------
bool TwoWire::begin(int, int, uint32_t) {
    sim::maybeHang(sim::kHangBusBegin);
    board.bus_open = true;
    return true;
}
bool TwoWire::end() {
    sim::maybeHang(sim::kHangBusEnd);
    board.bus_open = false;
    return true;
}
bool TwoWire::transact(uint8_t addr, size_t bytes) {
    ++board.i2c_transactions;
    sim::maybeHang(sim::kHangI2c);
    if (board.bus_stuck) {
        sim::advance(static_cast<int64_t>(timeout_ms_) * 1000);
        return false;
    }
    sim::advance(static_cast<int64_t>(bytes + 1) * 25);  // 400 kHz
    const auto it = board.i2c.find(addr);
    if (it == board.i2c.end() || !it->second.present || !board.pin[pins::SENS_EN].level) {
        return false;
    }
    if (it->second.mute_after == 0) {
        return false;
    }
    if (it->second.mute_after > 0) {
        --it->second.mute_after;
    }
    return true;
}
void TwoWire::beginTransmission(uint8_t addr) {
    addr_ = addr;
    tx_.clear();
}
size_t TwoWire::write(uint8_t b) {
    tx_.push_back(b);
    return 1;
}
size_t TwoWire::write(const uint8_t *data, size_t n) {
    tx_.insert(tx_.end(), data, data + n);
    return n;
}
uint8_t TwoWire::endTransmission(bool) {
    if (!transact(addr_, tx_.size())) {
        return board.bus_stuck ? 5 : 2;
    }
    if (!tx_.empty()) {
        reg_ = tx_[0];
        sim::I2cDevice &d = board.i2c[addr_];
        for (size_t i = 1; i < tx_.size(); ++i) {
            const int reg = tx_[0] + static_cast<int>(i) - 1;
            if (d.on_write) d.on_write(reg, tx_[i]);
            d.regs[reg] = tx_[i];
        }
    }
    return 0;
}
size_t TwoWire::requestFrom(uint8_t addr, size_t n, bool) {
    rx_.clear();
    if (!transact(addr, n)) {
        return 0;
    }
    // INA3221 registers are 16 bits wide: they are stored at 0x1000 + 2 * register.
    const bool wide = addr == 0x40;
    for (size_t i = 0; i < n; ++i) {
        rx_.push_back(board.i2c[addr].regs[(wide ? 0x1000 + 2 * reg_ : reg_) + static_cast<int>(i)]);
    }
    return n;
}
int TwoWire::read() {
    if (rx_.empty()) {
        return -1;
    }
    const int v = rx_.front();
    rx_.erase(rx_.begin());
    return v;
}

// ---- Radio ----------------------------------------------------------------------------------
uint8_t SPIClass::transfer(uint8_t b) {  // raw access used by LoRaRadio::forceSleep()
    sim::maybeHang(sim::kHangSpi);
    sim::advance(10);
    if (bytes_++ == 0) {
        reg_ = b;
        return 0;
    }
    if (board.pin[pins::LORA_NSS].level || !board.radio_present) {
        return 0xFF;
    }
    if (reg_ == 0x81) {
        board.radio_asleep = (b & 0x07) == 0;
        board.receiving = board.receiving && !board.radio_asleep;
    }
    return reg_ == 0x01 ? (board.radio_asleep ? 0x80 : 0x81) : 0;
}
int16_t SX1276::begin(const ConfigLoRa_t &) {
    if (board.radio_present) {
        board.radio_asleep = board.receiving = false;  // reset pulse
    }
    sim::maybeHang(sim::kHangRadioBegin);
    sim::advance(20000);
    if (!board.radio_present) {
        return RADIOLIB_ERR_CHIP_NOT_FOUND;
    }
    board.radio_irq = 0;
    sim::setDio0(false);
    return RADIOLIB_ERR_NONE;
}
int16_t SX1276::startTransmit(const uint8_t *data, size_t len) {
    sim::advance(1000);
    board.receiving = false;
    board.radio_irq = 0;
    sim::setDio0(false);
    sim::maybeHang(sim::kHangRadioTx);
    const std::string packet(reinterpret_cast<const char *>(data), len);
    board.sent.push_back(packet);
    const int64_t airtime_us = static_cast<int64_t>(logic::loraAirtimeMs(len, 7, 125.0f, 5, 8) * 1000.0f);
    board.events.emplace(board.now_us + airtime_us, [packet] {
        board.radio_irq = RADIOLIB_SX127X_CLEAR_IRQ_FLAG_TX_DONE;
        sim::setDio0(true);
        protocol::Telemetry t;
        if (!board.acks || protocol::decodeTelemetry(packet.data(), packet.size(), t) != protocol::DecodeError::Ok) {
            return;
        }
        char ack[80];
        const std::string answer(ack, protocol::encodeAck(t.id, t.seq, ack, sizeof(ack)));
        // The base starts the ACK after 50 ms: only a receiver already open by then gets it.
        board.events.emplace(board.now_us + 50000, [answer] {
            if (!board.receiving) {
                return;
            }
            board.events.emplace(board.now_us + 77000, [answer] {
                if (board.receiving) {
                    board.rx = answer;
                    board.radio_irq = RADIOLIB_SX127X_CLEAR_IRQ_FLAG_RX_DONE;
                    sim::setDio0(true);
                }
            });
        });
    });
    return RADIOLIB_ERR_NONE;
}
uint32_t SX1276::getIrqFlags() {
    sim::advance(20);
    return board.irq_reads_ones ? 0xFF : board.radio_irq;
}
int16_t SX1276::finishTransmit() {
    sim::advance(1000);
    board.radio_irq = 0;
    sim::setDio0(false);
    return RADIOLIB_ERR_NONE;
}
int16_t SX1276::startReceive() {
    sim::advance(1000);
    sim::maybeHang(sim::kHangRadioRx);
    board.rx.clear();
    board.receiving = true;
    board.radio_irq = 0;
    sim::setDio0(false);
    return RADIOLIB_ERR_NONE;
}
int16_t SX1276::readData(uint8_t *data, size_t len) {
    sim::advance(500);
    memcpy(data, board.rx.data(), len < board.rx.size() ? len : board.rx.size());
    board.radio_irq = 0;
    sim::setDio0(false);
    return RADIOLIB_ERR_NONE;
}
size_t SX1276::getPacketLength() {
    sim::advance(100);
    return board.rx.size();
}

// ---- Files ----------------------------------------------------------------------------------
size_t File::readBytes(char *out, size_t n) {
    const size_t k = n < board.config_file.size() ? n : board.config_file.size();
    memcpy(out, board.config_file.data(), k);
    return k;
}
size_t File::write(const uint8_t *data, size_t n) {
    sim::maybeHang(sim::kHangFsWrite);
    if (board.write_fails) {
        return 0;
    }
    ++board.config_writes;
    board.temp_file.assign(reinterpret_cast<const char *>(data), n);
    return n;
}
