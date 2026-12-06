#include <unity.h>
#include "pid.h"

using namespace robot_core;

void setUp() {}
void tearDown() {}

void test_pid_zero_target_stops_cleanly() {
    WheelPid pid;
    const PidOutput out = pid.step(0.0f, 0.1f, 0.02f);
    TEST_ASSERT_EQUAL_INT(0, out.pwm);
    TEST_ASSERT_EQUAL_INT(0, out.direction);
    TEST_ASSERT_FALSE(out.saturated);
}

void test_pid_deadzone_and_saturation() {
    PidConfig cfg;
    cfg.min_pwm = 70;
    cfg.max_pwm = 255;
    cfg.kp = 1.5f;
    WheelPid pid(cfg);

    const PidOutput modest = pid.step(0.15f, 0.10f, 0.02f);
    TEST_ASSERT_EQUAL_INT(1, modest.direction);
    TEST_ASSERT_TRUE(modest.pwm >= cfg.min_pwm && modest.pwm < cfg.max_pwm);
    TEST_ASSERT_FALSE(modest.saturated);

    const PidOutput sat = pid.step(1.0f, 0.0f, 0.02f);
    TEST_ASSERT_EQUAL_INT(255, sat.pwm);
    TEST_ASSERT_TRUE(sat.saturated);
}

void test_pid_feedforward_matches_open_loop_without_feedback() {
    PidConfig cfg;
    cfg.min_pwm = 150;
    cfg.v_max_mps = 0.5f;
    WheelPid pid(cfg);
    // Encoder dead (meas_ok=false): output must be pure feed-forward = min + (v/vmax)*(255-min).
    const PidOutput out = pid.step(0.25f, 0.0f, 0.02f, false);
    TEST_ASSERT_EQUAL_INT(1, out.direction);
    TEST_ASSERT_INT_WITHIN(1, 202, out.pwm);
}

void test_pid_feedforward_alone_reaches_most_of_target_pwm() {
    PidConfig cfg;
    cfg.min_pwm = 150;
    cfg.v_max_mps = 0.5f;
    WheelPid pid(cfg);
    // At the target speed (error 0) PWM must already be the feed-forward value, not min_pwm.
    const PidOutput out = pid.step(0.40f, 0.40f, 0.02f);
    TEST_ASSERT_INT_WITHIN(2, 234, out.pwm);
}

void test_pid_running_wheel_can_throttle_below_start_min_pwm() {
    PidConfig cfg;
    cfg.min_pwm = 150;
    cfg.v_max_mps = 0.5f;
    cfg.kp = 1.5f;
    cfg.ki = 0.0f;
    WheelPid pid(cfg);
    // Moving faster than target (0.45 vs 0.15 m/s) must be allowed to drop below startup min_pwm.
    const PidOutput out = pid.step(0.15f, 0.45f, 0.02f, true);
    TEST_ASSERT_EQUAL_INT(1, out.direction);
    TEST_ASSERT_TRUE(out.pwm < 150);
    TEST_ASSERT_TRUE(out.pwm >= 70);
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_pid_zero_target_stops_cleanly);
    RUN_TEST(test_pid_deadzone_and_saturation);
    RUN_TEST(test_pid_feedforward_matches_open_loop_without_feedback);
    RUN_TEST(test_pid_feedforward_alone_reaches_most_of_target_pwm);
    RUN_TEST(test_pid_running_wheel_can_throttle_below_start_min_pwm);
    return UNITY_END();
}
