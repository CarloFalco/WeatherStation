/// @file test_schedule.cpp
/// @brief Fixed-period sleep without drift, wake-up planning, airtime.
#include <unity.h>

#include <initializer_list>

#include "fault_guard.h"
#include "radio_supervisor.h"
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

void test_rain_period_pauses_grow_and_reset() {
    RainPeriod r;
    uint32_t n = 99;
    const int pauses[] = {0, 1, 3, 7, 15, 15};
    for (const int pause : pauses) {
        TEST_ASSERT_TRUE(r.wakeAllowed(100));
        r.wakes = r.pulses = 100;
        TEST_ASSERT_FALSE(r.wakeAllowed(100));
        TEST_ASSERT_FALSE(r.close(100, n));  // not rain: dropped
        TEST_ASSERT_EQUAL_UINT32(0, n);
        for (int i = 0; i < pause; ++i) {
            TEST_ASSERT_FALSE(r.wakeAllowed(100));
            r.pulses = 3;  // counted while awake with the contact excluded: incomplete, unknown
            TEST_ASSERT_FALSE(r.close(100, n));
            TEST_ASSERT_EQUAL_UINT32(0, n);
        }
    }
    r.wakes = r.pulses = 5;
    TEST_ASSERT_TRUE(r.close(100, n));
    TEST_ASSERT_EQUAL_UINT32(5, n);
    TEST_ASSERT_EQUAL_UINT8(0, r.level);
    TEST_ASSERT_EQUAL_UINT32(0, r.pulses);
}

void test_fault_guard_pauses() {
    FaultGuard f;
    const int pauses[] = {1, 2, 4, 8, 16, 32, 64, 128, 144, 144};
    for (const int pause : pauses) {
        f.cycleStart();
        TEST_ASSERT_TRUE(f.canRun(Phase::Bme));
        f.enter(Phase::Bme);
        f.fault();
        TEST_ASSERT_TRUE(f.current() == Phase::Boot);
        TEST_ASSERT_TRUE(f.canRun(Phase::Radio));  // the others are not affected
        for (int i = 0; i < pause; ++i) {
            f.cycleStart();
            TEST_ASSERT_FALSE(f.canRun(Phase::Bme));
            f.cycleEnd();
        }
    }
    TEST_ASSERT_EQUAL_UINT8(kMaxFaultLevel, f.level(Phase::Bme));
}

void test_fault_guard_recovers_slowly() {
    FaultGuard f;
    f.enter(Phase::Radio);
    f.fault();
    f.cycleStart();
    f.enter(Phase::Radio);
    f.fault();
    TEST_ASSERT_EQUAL_UINT8(2, f.level(Phase::Radio));
    int cycles = 0;
    while (f.level(Phase::Radio) > 0 && cycles < 1000) {
        f.cycleStart();
        if (f.canRun(Phase::Radio)) {
            f.enter(Phase::Radio);
            f.leave();
        }
        f.cycleEnd();
        ++cycles;
    }
    TEST_ASSERT_EQUAL(2 + 2 * kGoodRunsPerLevel, cycles);
}

void test_radio_rest_pauses_are_short() {
    FaultGuard f;
    for (const int pause : {0, 1, 2, 4, 8, 8}) {
        f.enter(Phase::RadioRest);
        f.fault();
        for (int i = 0; i < pause; ++i) {
            f.cycleStart();
            TEST_ASSERT_FALSE(f.canRun(Phase::RadioRest));
        }
        if (pause > 0) f.cycleStart();
        TEST_ASSERT_TRUE(f.canRun(Phase::RadioRest));
    }
}

void test_boot_is_never_skipped() {
    FaultGuard f;
    for (int i = 0; i < 20; ++i) f.fault();
    TEST_ASSERT_TRUE(f.canRun(Phase::Boot));
    TEST_ASSERT_EQUAL_UINT8(kMaxFaultLevel, f.level(Phase::Boot));
}

void test_fault_sleep() {
    TEST_ASSERT_EQUAL_UINT32(1200, faultSleepS(1, 600));
    TEST_ASSERT_EQUAL_UINT32(2400, faultSleepS(2, 600));
    TEST_ASSERT_EQUAL_UINT32(3600, faultSleepS(9, 600));
    TEST_ASSERT_EQUAL_UINT32(7200, faultSleepS(9, 7200));
}

/// N7: gateway radio.
void test_radio_supervisor() {
    RadioSupervisor r;
    TEST_ASSERT_TRUE(r.mustStart(0));
    r.started(false, 5);  // not found: every 10 s
    TEST_ASSERT_FALSE(r.running());
    TEST_ASSERT_FALSE(r.mustStart(10004));
    TEST_ASSERT_TRUE(r.mustStart(10005));
    r.started(true, 10005);
    TEST_ASSERT_TRUE(r.running());
    TEST_ASSERT_FALSE(r.mustStart(20000));
    r.packetHandled(true, 1000000);
    TEST_ASSERT_FALSE(r.mustStart(1000000 + RadioSupervisor::kSilenceMs - 1));
    TEST_ASSERT_TRUE(r.mustStart(1000000 + RadioSupervisor::kSilenceMs));
    r.packetHandled(false, 2000000);  // reception not resumed: at once
    TEST_ASSERT_FALSE(r.running());
    TEST_ASSERT_TRUE(r.mustStart(2000000));
    r.started(false, 2000001);  // then with the usual pause
    TEST_ASSERT_FALSE(r.mustStart(2000002));
    r.started(true, 0xFFFFFFF0u);  // millis() wraps
    TEST_ASSERT_FALSE(r.mustStart(100));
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
    RUN_TEST(test_rain_period_pauses_grow_and_reset);
    RUN_TEST(test_fault_guard_pauses);
    RUN_TEST(test_fault_guard_recovers_slowly);
    RUN_TEST(test_radio_rest_pauses_are_short);
    RUN_TEST(test_boot_is_never_skipped);
    RUN_TEST(test_fault_sleep);
    RUN_TEST(test_radio_supervisor);
    RUN_TEST(test_transmissions_allowed);
    RUN_TEST(test_stuck_button_is_served_once);
    RUN_TEST(test_airtime);
    return UNITY_END();
}
