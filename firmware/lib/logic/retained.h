#pragma once
/**
 * @file retained.h
 * @brief State kept in RTC RAM across deep sleep and watchdog resets, protected by a CRC.
 */
#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "fault_guard.h"
#include "schedule.h"

namespace logic {

/// CRC-32 (IEEE 802.3, reflected).
uint32_t crc32(const void *data, size_t len);

/// Counters and settings that must survive between cycles.
struct RetainedData {
    RainPeriod rain;               ///< Open period: every new pulse goes here.
    uint32_t rain_pending = 0;     ///< Pulses of closed periods, not yet confirmed by the gateway.
    uint16_t rain_count = 0;       ///< Pulses of all closed periods, modulo 65536 (field rc).
    uint32_t seq = 0;              ///< Last sequence number used (0 = none).
    int64_t next_cycle_us = 0;     ///< Deadline of the next cycle (RTC clock).
    uint32_t sleep_limit_s = 600;  ///< Longest residual sleep (period, or 1 h on low battery).
    FaultGuard faults;             ///< Phase in progress and phases to skip.
    uint8_t cycles_without_ack = 0;
    uint8_t rain_low_at_sleep = 1;
    uint8_t button_low_at_sleep = 0;
    uint8_t radio_asleep = 0;      ///< The SX1276 was read back in sleep mode and not used since.
    uint8_t battery_was_low = 0;   ///< Last voltage known.
    uint8_t blind_low_cycles = 0;  ///< Cycles skipped on that basis, without a new reading.
    uint8_t config_valid = 0;      ///< "config" comes from the file, or from legitimate defaults.
    uint8_t config_pending = 1;    ///< The file must still be read.
    uint8_t config_write_pending = 0;  ///< The defaults asked with the button are not on file yet.
    Config config;
};

/**
 * Version of RetainedData and PulseMirror. INCREASE IT whenever a member is added, removed, moved or
 * changes meaning: the old content is then discarded instead of being misread.
 */
constexpr uint32_t kRetainedVersion = 4;

/// RetainedData plus integrity check. Must live in no-init memory: do not rely on constructors.
struct RetainedBlock {
    uint32_t magic;
    uint32_t crc;
    alignas(8) unsigned char data[sizeof(RetainedData)];
};

/// Store the data with its CRC.
void saveRetained(RetainedBlock &block, const RetainedData &d);

/// @return false (and defaults in @p d) after a power loss, corruption or layout change.
bool loadRetained(const RetainedBlock &block, RetainedData &d);

/// Next sequence number: 1, 2, ... never 0.
uint32_t nextSeq(uint32_t seq);

}  // namespace logic
