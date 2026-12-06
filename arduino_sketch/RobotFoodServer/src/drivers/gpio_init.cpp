#include "gpio_init.h"
#include <Arduino.h>
#include "../config.h"

namespace robot_fw {

void init_safe_gpio() {
    // Motors forced LOW immediately on boot before PWM attach.
    const int motor_pins[] = {
        robot_config::PIN_LEFT_MOTOR_IN1,
        robot_config::PIN_LEFT_MOTOR_IN2,
        robot_config::PIN_RIGHT_MOTOR_IN3,
        robot_config::PIN_RIGHT_MOTOR_IN4,
        robot_config::PIN_LEFT_MOTOR_ENA,
        robot_config::PIN_RIGHT_MOTOR_ENB
    };
    for (int pin : motor_pins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }

    // Encoders (INPUT_PULLUP prevents floating pin noise if a wire is loose/open-collector)
    pinMode(robot_config::PIN_LEFT_ENCODER, INPUT_PULLUP);
    pinMode(robot_config::PIN_RIGHT_ENCODER, INPUT_PULLUP);

    // Ultrasonics (ECHO requires 1k/2k 3.3V divider)
    const int trig_pins[] = {
        robot_config::PIN_US_CENTER_TRIG,
        robot_config::PIN_US_LEFT_TRIG,
        robot_config::PIN_US_RIGHT_TRIG
    };
    for (int pin : trig_pins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    pinMode(robot_config::PIN_US_CENTER_ECHO, INPUT_PULLDOWN);
    pinMode(robot_config::PIN_US_LEFT_ECHO, INPUT_PULLDOWN);
    pinMode(robot_config::PIN_US_RIGHT_ECHO, INPUT_PULLDOWN);

    // MH IR tray item-presence sensor (must verify OUT <= 3.3V before wiring)
    pinMode(robot_config::IR_TRAY_SENSOR_PIN,
            (robot_config::IR_SENSOR_ACTIVE_LEVEL == 0) ? INPUT_PULLUP : INPUT);

    // Indicators & optional inputs
    pinMode(robot_config::PIN_BUZZER, OUTPUT);
    digitalWrite(robot_config::PIN_BUZZER, LOW);
    pinMode(robot_config::PIN_STATUS_LED, OUTPUT);
    digitalWrite(robot_config::PIN_STATUS_LED, LOW);
    pinMode(robot_config::PIN_BUMPER_SWITCH, INPUT_PULLUP);
}

} // namespace robot_fw
