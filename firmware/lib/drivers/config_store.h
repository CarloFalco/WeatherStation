#pragma once
/**
 * @file config_store.h
 * @brief /config.ini on LittleFS (partition label "spiffs").
 */
#include "config.h"

namespace drivers {

enum class LoadResult : uint8_t {
    Loaded,   ///< File read.
    Missing,  ///< File system fine, no such file: the defaults are legitimate.
    Error,    ///< File not readable, or without a valid id and rain calibration.
};

/// Load the configuration. @p out is changed only if the result is not Error.
LoadResult loadConfig(logic::Config &out, logic::ConfigReport &report);

/// Overwrite /config.ini with the defaults, formatting the file system if necessary.
bool restoreDefaultConfig(logic::Config &out);

}  // namespace drivers
