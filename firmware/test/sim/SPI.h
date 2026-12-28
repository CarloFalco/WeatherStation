#pragma once
#include <stdint.h>
#define MSBFIRST 1
#define SPI_MODE0 0
struct SPISettings {
    SPISettings(uint32_t, int, int) {}
};
class SPIClass {
public:
    void begin(int, int, int, int) {}
    void end() {}
    void beginTransaction(const SPISettings &) { bytes_ = 0; }
    void endTransaction() {}
    uint8_t transfer(uint8_t b);

private:
    int bytes_ = 0;
    uint8_t reg_ = 0;
};
extern SPIClass SPI;
