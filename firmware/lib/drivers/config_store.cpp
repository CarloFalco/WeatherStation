#include "config_store.h"

#include <LittleFS.h>

namespace drivers {

namespace {
constexpr const char *kPath = "/config.ini";
constexpr const char *kTempPath = "/config.tmp";
constexpr size_t kMaxSize = 4096;
}  // namespace

bool loadConfig(logic::Config &out, logic::ConfigReport &report) {
    out = logic::Config{};
    report = logic::ConfigReport{};
    if (!LittleFS.begin(false)) {
        return false;
    }
    bool ok = false;
    File f = LittleFS.open(kPath, "r");
    if (f && f.size() <= kMaxSize) {
        static char text[kMaxSize];
        const size_t n = f.readBytes(text, sizeof(text));
        report = logic::parseConfig(text, n, out);
        ok = true;
    }
    if (f) {
        f.close();
    }
    LittleFS.end();
    return ok;
}

bool restoreDefaultConfig(logic::Config &out) {
    out = logic::Config{};
    static char text[1024];
    const size_t n = logic::formatConfig(out, text, sizeof(text));
    if (n == 0 || !LittleFS.begin(true)) {
        return false;
    }
    // Write aside and rename: a power loss never leaves a truncated file.
    bool ok = false;
    File f = LittleFS.open(kTempPath, "w");
    if (f) {
        ok = f.write(reinterpret_cast<const uint8_t *>(text), n) == n;
        f.close();
        ok = ok && LittleFS.rename(kTempPath, kPath);
    }
    LittleFS.end();
    return ok;
}

}  // namespace drivers
