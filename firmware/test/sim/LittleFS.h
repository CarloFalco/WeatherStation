#pragma once
#include <Arduino.h>

class File {
public:
    File() = default;
    File(bool ok, bool writing) : ok_(ok), writing_(writing) {}
    explicit operator bool() const { return ok_; }
    size_t size() const { return sim::board.config_file.size(); }
    size_t readBytes(char *out, size_t n);
    size_t write(const uint8_t *data, size_t n);
    void close() {}

private:
    bool ok_ = false;
    bool writing_ = false;
};

class LittleFSFS {
public:
    bool begin(bool) {
        while (sim::board.file_system_hangs) {
            sim::advance(1000);
        }
        return true;
    }
    void end() {}
    File open(const char *, const char *mode) {
        const bool w = mode[0] == 'w';
        return File(w || !sim::board.config_file.empty(), w);
    }
    bool rename(const char *, const char *) { return true; }
};
extern LittleFSFS LittleFS;
