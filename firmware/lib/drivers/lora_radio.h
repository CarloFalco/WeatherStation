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
    /// Wait until the deadline (esp_timer time) or until @p dio0 is high (-1: time only).
    using WaitFn = void (*)(int64_t deadline_us, int dio0);

    LoRaRadio(const LoRaPins &pins, WaitFn wait);

    /// Drive NSS high and release its deep-sleep hold: call it first at every boot.
    void initPins();
    /// Reset and configure the chip.
    bool begin(const LoRaParams &p);
    /**
     * @brief Send one packet and wait for TxDone. The radio is left in standby.
     *
     * The end of the transmission is read from the IRQ register: DIO0 only ends the sleep early, so
     * the link works even if that line is stuck high or low.
     */
    bool transmit(const uint8_t *data, size_t len, uint32_t timeout_ms);
    /// Enter continuous reception.
    bool startReceive();
    /**
     * @brief Wait for one packet (startReceive() must have been called).
     *
     * The event is checked before the deadline: a caller that loops must check the deadline too.
     * @return Length; 0 on timeout; negative RadioLib code on a corrupted packet.
     */
    int receive(uint8_t *buf, size_t cap, int64_t deadline_us);
    /// Read the packet signalled by DIO0. @return Length or negative RadioLib code.
    int readPacket(uint8_t *buf, size_t cap);
    /// Packet waiting, from the IRQ register (one SPI transaction).
    bool packetReady() { return irq(kRxDone); }
    /**
     * @brief Put the chip to sleep (0.2 uA) with plain register accesses and read the mode back.
     *
     * Needs neither RadioLib nor begin(), so it works in any state, even after a hang.
     * @return true if the chip confirms the sleep mode.
     */
    bool forceSleep();
    /// Stop SPI, release SCK/MOSI (external 100k pull-downs) and latch NSS high, the same level as
    /// its external 100k pull-up: no current flows in the resistors during deep sleep.
    void holdForDeepSleep();

    float rssi() { return radio_.getRSSI(); }
    float snr() { return radio_.getSNR(); }
    /// Last RadioLib status code.
    int16_t lastError() const { return error_; }

private:
    bool check(int16_t code) {
        error_ = code;
        return code == RADIOLIB_ERR_NONE;
    }
    bool dio0High() const;
    static constexpr uint32_t kTxDone = RADIOLIB_SX127X_CLEAR_IRQ_FLAG_TX_DONE;
    static constexpr uint32_t kRxDone = RADIOLIB_SX127X_CLEAR_IRQ_FLAG_RX_DONE;
    bool irq(uint32_t flag) { return (radio_.getIrqFlags() & flag) != 0; }
    /// Wait for an event; DIO0 ends the sleep early, the IRQ register decides.
    bool waitEvent(uint32_t flag, int64_t deadline_us);

    LoRaPins pins_;
    WaitFn wait_;
    Module module_;
    SX1276 radio_;
    int16_t error_ = 0;
};

}  // namespace drivers
