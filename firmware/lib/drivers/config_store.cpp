#include "config_store.h"

#include <LittleFS.h>

namespace drivers {

namespace {
constexpr const char *kPath = "/config.ini";
constexpr const char *kTempPath = "/config.tmp";
constexpr size_t kMaxSize = 4096;
}  // namespace

LoadResult loadConfig(logic::Config &out, logic::ConfigReport &report) {
    report = logic::ConfigReport{};
    if (!LittleFS.begin(false)) {
        return LoadResult::Error;
    }
    LoadResult result = LoadResult::Error;
    if (!LittleFS.exists(kPath)) {
        out = logic::Config{};
        result = LoadResult::Missing;
    } else {
        static char text[kMaxSize];
        File f = LittleFS.open(kPath, "r");
        const size_t size = f ? f.size() : 0;
        if (f && size > 0 && size <= kMaxSize && f.readBytes(text, size) == size) {
            logic::Config parsed;
            report = logic::parseConfig(text, size, parsed);
            if (report.usable()) {
                out = parsed;
                result = LoadResult::Loaded;
            }
        }
        if (f) {
            f.close();
        }
    }
    LittleFS.end();
    return result;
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
