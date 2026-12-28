/// @file test_schedule.cpp
/// @brief Fixed-period sleep without drift, wake-up planning, airtime.
#include <unity.h>

#include <initializer_list>

#include "fault_guard.h"
#include "rain.h"
#include "schedule.h"

using namespace logic;

static constexpr int64_t S = kUsPerSecond;

void setUp() {}
void tearDown() {}

void test_no_drift_over_many_cycles() {
    int64_t now = 5 * S;
    int64_t deadline = nextDeadline(0, now, 600);
    const int64_t first = deadline;
    for (int i = 0; i < 1000; ++i) {
        now += residualSleepUs(deadline, now, 600) + 150000 + (i % 7) * 1000;  // boot, variable
        TEST_ASSERT_TRUE(isCycleDue(now, deadline, 600));
        deadline = nextDeadline(deadline, now, 600);
        now += (3 + i % 3) * S;  // variable cycle length
    }
    TEST_ASSERT_TRUE(deadline == first + 1000LL * 600 * S);
}

void test_rain_wakes_do_not_move_the_deadline() {
    const int64_t deadline = 1000 * S;
    int64_t now = 500 * S;
    for (int i = 0; i < 50; ++i) {
        TEST_ASSERT_FALSE(isCycleDue(now, deadline, 600));
        const int64_t sleep = residualSleepUs(deadline, now, 600);
        TEST_ASSERT_TRUE(now + sleep == deadline);
        now += 7 * S;
    }
}

void test_wake_slightly_early_runs_the_cycle_once() {
    const int64_t deadline = 1000 * S;
    TEST_ASSERT_TRUE(isCycleDue(deadline - 300000, deadline, 600));
    TEST_ASSERT_TRUE(nextDeadline(deadline, deadline - 300000, 600) == 1600 * S);
}

void test_missed_periods_keep_the_grid() {
    TEST_ASSERT_TRUE(nextDeadline(1000 * S, 1000 * S + 1, 600) == 1600 * S);
    TEST_ASSERT_TRUE(nextDeadline(1000 * S, 2900 * S, 600) == 3400 * S);
    // Deadline about to expire: skip it rather than starting two cycles back to back.
    TEST_ASSERT_TRUE(nextDeadline(1000 * S, 1600 * S - 1000, 600) == 2200 * S);
}

void test_clock_reset_recovers() {
    TEST_ASSERT_TRUE(isCycleDue(0, 0, 600));
    TEST_ASSERT_TRUE(isCycleDue(2 * S, 50000 * S, 600));
    TEST_ASSERT_TRUE(nextDeadline(50000 * S, 2 * S, 600) == 602 * S);
    TEST_ASSERT_TRUE(residualSleepUs(50000 * S, 2 * S, 600) == 600 * S);
}

void test_low_battery_sleeps_one_hour() {
    const int64_t now = 100 * S;
    const int64_t deadline = now + static_cast<int64_t>(kLowBatterySleepS) * S;
    TEST_ASSERT_TRUE(residualSleepUs(deadline, now, kLowBatterySleepS) == 3600 * S);
    // A rain wake-up half way does not start a cycle.
    TEST_ASSERT_FALSE(isCycleDue(now + 1800 * S, deadline, kLowBatterySleepS));
}

void test_residual_is_bounded() {
    TEST_ASSERT_TRUE(residualSleepUs(10 * S, 20 * S, 600) == kMinSleepUs);
    TEST_ASSERT_TRUE(residualSleepUs(10 * S, 10 * S, 600) == kMinSleepUs);
}

void test_wake_plan() {
    WakePlan p = planWake(false, true, false, true);
    TEST_ASSERT_TRUE(p.rain_enabled && !p.rain_release_enabled && p.button_enabled && !p.rain_low_at_sleep);
    p = planWake(true, true, false, true);  // stuck low
    TEST_ASSERT_TRUE(!p.rain_enabled && p.rain_release_enabled && p.button_enabled && p.rain_low_at_sleep);
    p = planWake(true, false, false, true);  // closure in progress, not counted: wake at once
    TEST_ASSERT_TRUE(p.rain_enabled && !p.rain_low_at_sleep);
    p = planWake(false, true, true, true);  // button stuck
    TEST_ASSERT_TRUE(p.rain_enabled && !p.button_enabled && p.button_low_at_sleep);
    p = planWake(false, true, false, false);  // chattering contact
    TEST_ASSERT_FALSE(p.rain_enabled || p.rain_release_enabled);
    p = planWake(true, true, false, false);
    TEST_ASSERT_FALSE(p.rain_enabled || p.rain_release_enabled);
}

/// Contact stuck closed after a rain wake-up, then released, then a new pulse.
void test_stuck_rain_contact_sequence() {
    uint32_t pulses = rainPulsesAtBoot(true, true, false);  // EXT1 on low: the closure
    WakePlan p = planWake(true, true, false, true);            // still closed 300 ms later
    TEST_ASSERT_TRUE(!p.rain_enabled && p.rain_release_enabled);
    pulses += rainPulsesAtBoot(true, false, p.rain_low_at_sleep);  // EXT1 on high: the release
    p = planWake(false, true, false, true);
    TEST_ASSERT_TRUE(p.rain_enabled && !p.rain_release_enabled);
    TEST_ASSERT_EQUAL_UINT32(1, pulses);
    pulses += rainPulsesAtBoot(true, false, p.rain_low_at_sleep);
    TEST_ASSERT_EQUAL_UINT32(2, pulses);
}

void test_rain_wake_limit() {
    TEST_ASSERT_EQUAL_UINT32(351, rainWakeLimit(600, 0.4743f));  // 1000 mm/h
    TEST_ASSERT_EQUAL_UINT32(2108, rainWakeLimit(3600, 0.4743f));
    TEST_ASSERT_EQUAL_UINT32(1666, rainWakeLimit(600, 0.1f));
    TEST_ASSERT_EQUAL_UINT32(kMinRainWakeLimit, rainWakeLimit(74, 0.4743f));
    // 300 mm/h for a whole period, an extreme cloudburst, is never limited.
    for (const float k : {0.1f, 0.2f, 0.4743f, 1.0f, 2.0f}) {
        for (const uint32_t period : {74u, 600u, 3600u}) {
            TEST_ASSERT_GREATER_THAN_FLOAT(300.0f * period / 3600.0f, static_cast<float>(rainWakeLimit(period, k)) * k);
        }
    }
}

void test_rain_storm_pauses_grow_and_reset() {
    RainStorm s;
    const int pauses[] = {0, 1, 3, 7, 15, 15};
    for (const int pause : pauses) {
        TEST_ASSERT_TRUE(s.allowed(100));
        s.wakes = 100;
        TEST_ASSERT_FALSE(s.allowed(100));
        s.newPeriod(100);
        for (int i = 0; i < pause; ++i) {
            TEST_ASSERT_FALSE(s.allowed(100));
            s.newPeriod(100);
        }
    }
    s.wakes = 5;
    s.newPeriod(100);
    TEST_ASSERT_EQUAL_UINT8(0, s.level);
    s.wakes = 100;
    s.newPeriod(100);
    TEST_ASSERT_TRUE(s.allowed(100));
}

void test_fault_guard() {
    FaultState f;
    f.phase = Phase::Bme;
    faultOccurred(f);
    TEST_ASSERT_TRUE(isSkipped(f, Phase::Bme));
    TEST_ASSERT_FALSE(isSkipped(f, Phase::Radio));
    TEST_ASSERT_EQUAL_UINT32(1200, faultSleepS(f, 600));
    for (int i = 0; i < 6; ++i) {
        faultCycleStart(f);
        TEST_ASSERT_TRUE(isSkipped(f, Phase::Bme));
        faultCycleOk(f);
        TEST_ASSERT_EQUAL_UINT8(1, f.count);  // nothing proves yet that it recovered
    }
    faultCycleStart(f);
    TEST_ASSERT_FALSE(isSkipped(f, Phase::Bme));
    f.phase = Phase::Bme;
    faultOccurred(f);  // still broken: twice as long
    TEST_ASSERT_EQUAL_UINT8(12, f.skip_left);
    for (int i = 0; i < 20; ++i) faultOccurred(f);
    TEST_ASSERT_EQUAL_UINT8(144, f.skip_left);
    TEST_ASSERT_EQUAL_UINT32(3600, faultSleepS(f, 600));
    TEST_ASSERT_EQUAL_UINT32(7200, faultSleepS(f, 7200));
    f.skip_left = 0;
    faultCycleStart(f);
    faultCycleOk(f);
    TEST_ASSERT_EQUAL_UINT8(0, f.count);
}

void test_transmissions_allowed() {
    TEST_ASSERT_EQUAL(2, transmissionsAllowed(0));
    TEST_ASSERT_EQUAL(2, transmissionsAllowed(2));
    TEST_ASSERT_EQUAL(1, transmissionsAllowed(3));
    TEST_ASSERT_EQUAL(1, transmissionsAllowed(255));
}

void test_stuck_button_is_served_once() {
    TEST_ASSERT_TRUE(isNewPress(true, true, false));
    TEST_ASSERT_TRUE(isNewPress(true, false, false));
    TEST_ASSERT_TRUE(isNewPress(false, true, false));   // pressed while awake or booting
    TEST_ASSERT_FALSE(isNewPress(false, true, true));   // stuck since the previous sleep
    TEST_ASSERT_FALSE(isNewPress(false, false, true));  // released meanwhile
}

/// Same values as tools/energy_budget.py (Semtech formula).
void test_airtime() {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 348.416f, loraAirtimeMs(222, 7, 125.0f, 5, 8));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 389.376f, loraAirtimeMs(250, 7, 125.0f, 5, 8));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 77.056f, loraAirtimeMs(35, 7, 125.0f, 5, 8));
    TEST_ASSERT_EQUAL_UINT32(70, minPeriodForDutyCycle(348.416f, 2));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_no_drift_over_many_cycles);
    RUN_TEST(test_rain_wakes_do_not_move_the_deadline);
    RUN_TEST(test_wake_slightly_early_runs_the_cycle_once);
    RUN_TEST(test_missed_periods_keep_the_grid);
    RUN_TEST(test_clock_reset_recovers);
    RUN_TEST(test_low_battery_sleeps_one_hour);
    RUN_TEST(test_residual_is_bounded);
    RUN_TEST(test_wake_plan);
    RUN_TEST(test_stuck_rain_contact_sequence);
    RUN_TEST(test_rain_wake_limit);
    RUN_TEST(test_rain_storm_pauses_grow_and_reset);
    RUN_TEST(test_fault_guard);
    RUN_TEST(test_transmissions_allowed);
    RUN_TEST(test_stuck_button_is_served_once);
    RUN_TEST(test_airtime);
    return UNITY_END();
}
