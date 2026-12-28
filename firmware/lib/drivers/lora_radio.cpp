#include "lora_radio.h"

#include <Arduino.h>
#include <SPI.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <math.h>

#include "power.h"

namespace drivers {

LoRaRadio::LoRaRadio(const LoRaPins &pins, WaitFn wait)
    : pins_(pins), wait_(wait), module_(pins.nss, pins.dio0, pins.rst, RADIOLIB_NC, SPI), radio_(&module_) {}

void LoRaRadio::initPins() {
    pinMode(pins_.nss, OUTPUT);
    digitalWrite(pins_.nss, HIGH);
    gpio_hold_dis(static_cast<gpio_num_t>(pins_.nss));
}

bool LoRaRadio::begin(const LoRaParams &p) {
    SPI.begin(pins_.sck, pins_.miso, pins_.mosi, -1);
    ConfigLoRa_t cfg;
    cfg.frequency = static_cast<uint32_t>(lroundf(p.frequency_mhz * 1000.0f)) * 1000UL;
    cfg.bandwidth = static_cast<uint32_t>(lroundf(p.bandwidth_khz * 1000.0f));
    cfg.spreadingFactor = p.spreading_factor;
    cfg.codingRate = p.coding_rate;
    cfg.syncWord = p.sync_word;
    cfg.power = p.power_dbm;
    cfg.preambleLength = p.preamble;
    const bool ok = check(radio_.begin(cfg));  // the CRC is enabled by begin()
    for (int pin : {pins_.nss, pins_.mosi, pins_.miso, pins_.sck, pins_.rst, pins_.dio0}) {
        keepPinInLightSleep(pin);
    }
    return ok;
}

bool LoRaRadio::dio0High() const {
    return digitalRead(pins_.dio0) == HIGH;
}

bool LoRaRadio::dio0Idle() {
    if (dio0High()) {
        error_ = kErrDio0Stuck;
        return false;
    }
    return true;
}

bool LoRaRadio::transmit(const uint8_t *data, size_t len, uint32_t timeout_ms) {
    if (!check(radio_.startTransmit(data, len))) {
        return false;
    }
    if (!dio0Idle()) {
        radio_.finishTransmit();
        return false;
    }
    const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
    while (!dio0High() && esp_timer_get_time() < deadline) {
        wait_(deadline, pins_.dio0);
    }
    const bool done = dio0High();
    const bool ok = check(radio_.finishTransmit());
    if (!done) {
        error_ = RADIOLIB_ERR_TX_TIMEOUT;
    }
    return done && ok;
}

bool LoRaRadio::startReceive() {
    return check(radio_.startReceive()) && dio0Idle();
}

int LoRaRadio::receive(uint8_t *buf, size_t cap, int64_t deadline_us) {
    while (esp_timer_get_time() < deadline_us) {
        if (dio0High()) {
            return readPacket(buf, cap);
        }
        wait_(deadline_us, pins_.dio0);
    }
    return 0;
}

int LoRaRadio::readPacket(uint8_t *buf, size_t cap) {
    const size_t len = radio_.getPacketLength();
    if (len == 0 || len > cap) {
        radio_.readData(buf, cap);  // clears the interrupt flags
        error_ = RADIOLIB_ERR_PACKET_TOO_LONG;
        return error_;
    }
    return check(radio_.readData(buf, len)) ? static_cast<int>(len) : error_;
}

bool LoRaRadio::sleep() {
    return check(radio_.sleep());
}

void LoRaRadio::forceSleep() {
    constexpr uint8_t kWriteRegOpMode = 0x80 | 0x01;  // RegOpMode, write
    constexpr uint8_t kLoRaSleep = 0x80;  // bit 7 = LoRa, bits 2-0 = 000 = sleep (SX1276 datasheet)
    SPI.begin(pins_.sck, pins_.miso, pins_.mosi, -1);
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(pins_.nss, LOW);
    SPI.transfer(kWriteRegOpMode);
    SPI.transfer(kLoRaSleep);
    digitalWrite(pins_.nss, HIGH);
    SPI.endTransaction();
}

void LoRaRadio::holdForDeepSleep() {
    SPI.end();
    pinMode(pins_.sck, INPUT);
    pinMode(pins_.mosi, INPUT);
    gpio_hold_en(static_cast<gpio_num_t>(pins_.nss));
}

}  // namespace drivers
