#include <unity.h>
#include "rain.h"
#include "wind.h"

void setUp() {}
void tearDown() {}

void test_rain_pulses_to_mm() {
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::rainMmFromPulses(0, 0.4743f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.4743f, logic::rainMmFromPulses(1, 0.4743f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 47.43f, logic::rainMmFromPulses(100, 0.4743f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::rainMmFromPulses(10, 0.0f));
}

void test_rain_pending_after_ack() {
    TEST_ASSERT_EQUAL_UINT32(2, logic::rainPendingAfterAck(7, 5));
    TEST_ASSERT_EQUAL_UINT32(0, logic::rainPendingAfterAck(5, 5));
    TEST_ASSERT_EQUAL_UINT32(0, logic::rainPendingAfterAck(3, 5));
}

void test_wind_speed() {
    // 6 pulses in 3 s = 2 Hz -> 2 * 0.667 m/s
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.334f, logic::windSpeedMps(6, 3000, 0.667f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::windSpeedMps(6, 0, 0.667f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, logic::windSpeedMps(0, 3000, 0.667f));
}

void test_wind_direction_wraps() {
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 350.0f, logic::windDirectionDeg(10.0f, 20.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, logic::windDirectionDeg(350.0f, -20.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, logic::windDirectionDeg(360.0f, 0.0f));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_rain_pulses_to_mm);
    RUN_TEST(test_rain_pending_after_ack);
    RUN_TEST(test_wind_speed);
    RUN_TEST(test_wind_direction_wraps);
    return UNITY_END();
}
