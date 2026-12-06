#include <unity.h>
#include "config.h"
#include "robot_core.h"

void setUp() {}
void tearDown() {}

void test_project_version_present() {
    TEST_ASSERT_NOT_NULL(robot_core::project_version());
}

void test_tray_ir_config_placeholders() {
    TEST_ASSERT_EQUAL_INT(40, robot_config::IR_TRAY_SENSOR_PIN);
    TEST_ASSERT_TRUE(robot_core::is_valid_esp32s3_n16r8_gpio(robot_config::IR_TRAY_SENSOR_PIN));
    TEST_ASSERT_FALSE(robot_config::AUTO_RETURN_DEFAULT_ENABLED);
    TEST_ASSERT_GREATER_THAN_UINT32(0, robot_config::IR_SENSOR_POLL_INTERVAL_MS);
    TEST_ASSERT_GREATER_THAN_UINT32(0, robot_config::IR_SENSOR_DEBOUNCE_MS);
    TEST_ASSERT_GREATER_THAN_UINT32(0, robot_config::IR_ITEM_PRESENT_CONFIRM_MS);
    TEST_ASSERT_GREATER_THAN_UINT32(0, robot_config::IR_ITEM_REMOVED_CONFIRM_MS);
}

void test_all_assigned_pins_safe_for_n16r8() {
    const int pins[] = {
        robot_config::PIN_LEFT_MOTOR_IN1,
        robot_config::PIN_LEFT_MOTOR_IN2,
        robot_config::PIN_RIGHT_MOTOR_IN3,
        robot_config::PIN_RIGHT_MOTOR_IN4,
        robot_config::PIN_LEFT_MOTOR_ENA,
        robot_config::PIN_RIGHT_MOTOR_ENB,
        robot_config::PIN_LEFT_ENCODER,
        robot_config::PIN_RIGHT_ENCODER,
        robot_config::PIN_IMU_SDA,
        robot_config::PIN_IMU_SCL,
        robot_config::PIN_SERVO_SIG,
        robot_config::PIN_US_CENTER_TRIG,
        robot_config::PIN_US_CENTER_ECHO,
        robot_config::PIN_US_LEFT_TRIG,
        robot_config::PIN_US_LEFT_ECHO,
        robot_config::PIN_US_RIGHT_TRIG,
        robot_config::PIN_US_RIGHT_ECHO,
        robot_config::IR_TRAY_SENSOR_PIN,
        robot_config::PIN_BUZZER,
        robot_config::PIN_STATUS_LED,
        robot_config::PIN_BATTERY_ADC,
        robot_config::PIN_BUMPER_SWITCH
    };
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        TEST_ASSERT_TRUE(robot_core::is_valid_esp32s3_n16r8_gpio(pins[i]));
    }
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_project_version_present);
    RUN_TEST(test_tray_ir_config_placeholders);
    RUN_TEST(test_all_assigned_pins_safe_for_n16r8);
    return UNITY_END();
}
