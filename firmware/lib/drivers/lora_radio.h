#pragma once
/**
 * @file lora_radio.h
 * @brief SX1276 point-to-point link on RadioLib, used by both station and gateway.
 */
#include <RadioLib.h>
#include <stddef.h>
#include <stdint.h>

namespace drivers {

/// SX1276 wiring.
struct LoRaPins {
    int nss, mosi, miso, sck, rst, dio0;
};

/// Radio parameters.
struct LoRaParams {
    float frequency_mhz;
    float bandwidth_khz;
    uint8_t spreading_factor;
    uint8_t coding_rate;
    uint8_t sync_word;
    uint16_t preamble;
    int8_t power_dbm;
};

/// Blocking primitives that wait for DIO0 through a pluggable function (light sleep or delay).
class LoRaRadio {
public:
    /// Wait until the deadline (esp_timer time) or until @p dio0 is high; may return earlier.
    using WaitFn = void (*)(int64_t deadline_us, int dio0);

    LoRaRadio(const LoRaPins &pins, WaitFn wait);

    /// Drive NSS high and release its deep-sleep hold: call it first at every boot.
    void initPins();
    /// Reset and configure the chip.
    bool begin(const LoRaParams &p);
    /// Send one packet and wait for TxDone. The radio is left in standby. DIO0 already high right
    /// after the start is an error (shorted or stuck line), not a finished transmission.
    bool transmit(const uint8_t *data, size_t len, uint32_t timeout_ms);
    /// Enter continuous reception. DIO0 already high is an error.
    bool startReceive();
    /**
     * @brief Wait for one packet (startReceive() must have been called).
     *
     * The deadline is checked first, so a loop on this function always ends.
     * @return Length; 0 on timeout; negative RadioLib code on a corrupted packet.
     */
    int receive(uint8_t *buf, size_t cap, int64_t deadline_us);
    /// Read the packet signalled by DIO0. @return Length or negative RadioLib code.
    int readPacket(uint8_t *buf, size_t cap);
    /// Put the chip to sleep (0.2 uA).
    bool sleep();
    /**
     * @brief Put the chip to sleep with a single register write, without RadioLib.
     *
     * Last resort when the radio phase is skipped after a hang: in standby it would draw 1.6 mA.
     */
    void forceSleep();
    /// Stop SPI, release SCK/MOSI (external 100k pull-downs) and latch NSS high, the same level as
    /// its external 100k pull-up: no current flows in the resistors during deep sleep.
    void holdForDeepSleep();

    float rssi() { return radio_.getRSSI(); }
    float snr() { return radio_.getSNR(); }
    /// DIO0 is high although its event was just cleared (not a RadioLib code).
    static constexpr int16_t kErrDio0Stuck = -32000;
    /// Last RadioLib status code, or kErrDio0Stuck.
    int16_t lastError() const { return error_; }

private:
    bool check(int16_t code) {
        error_ = code;
        return code == RADIOLIB_ERR_NONE;
    }
    bool dio0High() const;
    /// Fail with kErrDio0Stuck if DIO0 is high when no event is possible yet.
    bool dio0Idle();

    LoRaPins pins_;
    WaitFn wait_;
    Module module_;
    SX1276 radio_;
    int16_t error_ = 0;
};

}  // namespace drivers
