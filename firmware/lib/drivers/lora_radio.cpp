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

bool LoRaRadio::waitEvent(uint32_t flag, int64_t deadline_us) {
    // Shorter than the 50 ms before the ACK: even with DIO0 stuck low the receiver opens in time.
    constexpr int64_t kPollUs = 40000;
    while (true) {
        const bool high = dio0High();
        if (irq(flag)) {
            return true;
        }
        const int64_t now = esp_timer_get_time();
        if (now >= deadline_us) {
            return false;
        }
        // DIO0 high without the event means a stuck line: it would end every sleep at once.
        const int64_t next = now + kPollUs;
        wait_(next < deadline_us ? next : deadline_us, high ? -1 : pins_.dio0);
    }
}

bool LoRaRadio::transmit(const uint8_t *data, size_t len, uint32_t timeout_ms) {
    if (!check(radio_.startTransmit(data, len))) {
        return false;
    }
    const bool done = waitEvent(kTxDone, esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000);
    const bool ok = check(radio_.finishTransmit());
    if (!done) {
        error_ = RADIOLIB_ERR_TX_TIMEOUT;
    }
    return done && ok;
}

bool LoRaRadio::startReceive() {
    return check(radio_.startReceive());
}

int LoRaRadio::receive(uint8_t *buf, size_t cap, int64_t deadline_us) {
    return waitEvent(kRxDone, deadline_us) ? readPacket(buf, cap) : 0;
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

bool LoRaRadio::forceSleep() {
    constexpr uint8_t kRegOpMode = 0x01;
    constexpr uint8_t kWrite = 0x80;
    constexpr uint8_t kLoRaSleep = 0x80;  // bit 7 = LoRa, bits 2-0 = 000 = sleep (SX1276 datasheet)
    SPI.begin(pins_.sck, pins_.miso, pins_.mosi, -1);
    const auto access = [this](uint8_t address, uint8_t value) {
        SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(pins_.nss, LOW);
        SPI.transfer(address);
        const uint8_t in = SPI.transfer(value);
        digitalWrite(pins_.nss, HIGH);
        SPI.endTransaction();
        return in;
    };
    for (int i = 0; i < 3; ++i) {
        access(kWrite | kRegOpMode, kLoRaSleep);
        delay(1);
        if ((access(kRegOpMode, 0) & 0x07) == 0) {
            return true;
        }
    }
    return false;
}

void LoRaRadio::holdForDeepSleep() {
    SPI.end();
    pinMode(pins_.sck, INPUT);
    pinMode(pins_.mosi, INPUT);
    gpio_hold_en(static_cast<gpio_num_t>(pins_.nss));
}

}  // namespace drivers
