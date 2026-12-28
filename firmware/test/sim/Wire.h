#pragma once
#include <Arduino.h>

class TwoWire {
public:
    bool begin(int sda, int scl, uint32_t frequency);
    bool begin() { return true; }
    bool end();
    void setTimeOut(uint16_t ms) { timeout_ms_ = ms; }
    void beginTransmission(uint8_t addr);
    size_t write(uint8_t b);
    size_t write(const uint8_t *data, size_t n);
    uint8_t endTransmission(bool stop = true);
    size_t requestFrom(uint8_t addr, size_t n, bool stop = true);
    int read();
    int available() { return static_cast<int>(rx_.size()); }

private:
    bool transact(uint8_t addr, size_t bytes);
    uint32_t timeout_ms_ = 50;
    uint8_t addr_ = 0;
    int reg_ = 0;
    std::vector<uint8_t> tx_, rx_;
};
extern TwoWire Wire;
