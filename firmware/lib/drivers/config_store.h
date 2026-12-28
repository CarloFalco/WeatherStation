#pragma once
/**
 * @file config_store.h
 * @brief /config.ini on LittleFS (partition label "spiffs").
 */
#include "config.h"

namespace drivers {

/// Load the configuration. @return false if the file is missing (defaults are then used).
bool loadConfig(logic::Config &out, logic::ConfigReport &report);

/// Overwrite /config.ini with the defaults, formatting the file system if necessary.
bool restoreDefaultConfig(logic::Config &out);

}  // namespace drivers
