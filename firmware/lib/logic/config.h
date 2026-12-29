#pragma once
/**
 * @file config.h
 * @brief Station configuration: defaults, parsing and generation of /config.ini.
 */
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

namespace logic {

/// Station settings (plain data: it is also kept in RTC memory).
struct Config {
    char id[protocol::kIdSize] = "ws-01";
    uint32_t interval_s = 600;
    float rain_mm_per_pulse = 0.4743f;
    float wind_mps_per_hz = 0.667f;
    uint32_t wind_window_ms = 3000;
    float north_offset_deg = 0.0f;  ///< Raw vane angle when it points to North.
    uint8_t wind_dir_invert = 0;    ///< 1 if the raw angle decreases turning clockwise.
    uint8_t anemo_pullup_external = 0;  ///< 1: 100k fitted on the PCB (jumper JP4, D-021).
    uint16_t soil_raw_dry = 3000;
    uint16_t soil_raw_wet = 1300;
    uint16_t soil_raw_min = 200;  ///< Lower readings mean that the probe is missing (about 0.2 V).
    float shunt_mohm = 100.0f;
    float frequency_mhz = protocol::kFrequencyMHz;
    float bandwidth_khz = protocol::kBandwidthKHz;
    uint8_t spreading_factor = protocol::kSpreadingFactor;
    uint8_t coding_rate = protocol::kCodingRateDenominator;
    uint8_t sync_word = protocol::kSyncWord;
    uint16_t preamble = protocol::kPreambleSymbols;
    int8_t tx_power_dbm = protocol::kTxPowerDbm;
    uint16_t ack_window_ms = protocol::kAckWindowMs;
};

/// Outcome of a parse: every rejected line leaves the default value in place.
struct ConfigReport {
    uint16_t accepted = 0;
    uint16_t rejected = 0;     ///< Invalid value or malformed line.
    uint16_t unknown = 0;      ///< Unknown section or key (ignored).
    uint16_t first_bad_line = 0;
    bool id_accepted = false;
    bool critical_rejected = false;  ///< "id" or "rain_mm_per_pulse" present but not usable.

    /**
     * @brief True if the station may transmit with these settings.
     *
     * The id must come from the file, or two stations could share the default one. A rejected rain
     * calibration would falsify the totals silently. Any other rejected value uses its default.
     */
    bool usable() const { return id_accepted && !critical_rejected; }
};

/**
 * @brief Parse the text of config.ini.
 * @param text Text, not necessarily terminated.
 * @param len  Length in bytes.
 * @param out  Always a valid configuration: defaults overridden by the valid lines.
 */
ConfigReport parseConfig(const char *text, size_t len, Config &out);

/// Write a configuration as config.ini text. @return Length, or 0 if it does not fit.
size_t formatConfig(const Config &c, char *out, size_t cap);

/// Period actually used: never shorter than the 1 % duty cycle allows.
uint32_t effectivePeriodS(const Config &c);

/**
 * @brief Software deadline of a whole cycle: wind window, both transmissions with their ACK
 *        windows and 10 s of margin. 15.6 s with the default configuration (D-033).
 */
uint32_t cycleDeadlineMs(const Config &c);

}  // namespace logic
