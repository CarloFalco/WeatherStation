#pragma once
#include "sim.h"
inline uint32_t rtc_hal_ext1_get_wakeup_status() { return sim::board.ext1_status; }
