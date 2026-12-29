#pragma once
/// SX1276 as seen through RadioLib 8.0.0: same names and codes, behaviour of the DIO0 line.
#include <SPI.h>
#include <stddef.h>
#include <stdint.h>

#define RADIOLIB_NC (0xFFFFFFFF)
#define RADIOLIB_ERR_NONE (0)
#define RADIOLIB_ERR_CHIP_NOT_FOUND (-2)
#define RADIOLIB_ERR_PACKET_TOO_LONG (-4)
#define RADIOLIB_ERR_TX_TIMEOUT (-5)
#define RADIOLIB_SX127X_CLEAR_IRQ_FLAG_TX_DONE 0b00001000
#define RADIOLIB_SX127X_CLEAR_IRQ_FLAG_RX_DONE 0b01000000

struct ConfigLoRa_t {
    uint32_t frequency, bandwidth;
    uint8_t spreadingFactor, codingRate, syncWord;
    int8_t power;
    uint16_t preambleLength;
};

class Module {
public:
    Module(uint32_t, uint32_t, uint32_t, uint32_t, SPIClass &) {}
};

class SX1276 {
public:
    explicit SX1276(Module *) {}
    int16_t begin(const ConfigLoRa_t &cfg);
    int16_t startTransmit(const uint8_t *data, size_t len);
    int16_t finishTransmit();
    int16_t startReceive();
    int16_t readData(uint8_t *data, size_t len);
    size_t getPacketLength();
    uint32_t getIrqFlags();
    float getRSSI() { return -70.0f; }
    float getSNR() { return 9.0f; }
};
