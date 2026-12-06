#include "motor_driver.h"
#include <Arduino.h>
#include "../config.h"

namespace robot_fw {

namespace {
// 1 kHz (matching PWMMotorControl) avoids L298N bipolar H-bridge switching distortion at 20 kHz.
constexpr uint32_t kPwmFreqHz = 1000;
constexpr uint8_t  kPwmResBits = 8;
} // namespace

void MotorDriver::begin() {
    left_sign_ = (robot_config::LEFT_MOTOR_SIGN < 0) ? -1 : 1;
    right_sign_ = (robot_config::RIGHT_MOTOR_SIGN < 0) ? -1 : 1;
    pinMode(robot_config::PIN_LEFT_MOTOR_IN1, OUTPUT);
    pinMode(robot_config::PIN_LEFT_MOTOR_IN2, OUTPUT);
    pinMode(robot_config::PIN_RIGHT_MOTOR_IN3, OUTPUT);
    pinMode(robot_config::PIN_RIGHT_MOTOR_IN4, OUTPUT);

    // Arduino-ESP32 3.x LEDC API
    ledcAttach(robot_config::PIN_LEFT_MOTOR_ENA, kPwmFreqHz, kPwmResBits);
    ledcAttach(robot_config::PIN_RIGHT_MOTOR_ENB, kPwmFreqHz, kPwmResBits);
    stop_immediate();
}

void MotorDriver::set_motor_signs(int8_t left_sign, int8_t right_sign) {
    left_sign_ = (left_sign < 0) ? -1 : 1;
    right_sign_ = (right_sign < 0) ? -1 : 1;
}

void MotorDriver::set_wheel(bool left, int8_t dir, uint8_t pwm) {
    const int in_a = left ? robot_config::PIN_LEFT_MOTOR_IN1 : robot_config::PIN_RIGHT_MOTOR_IN3;
    const int in_b = left ? robot_config::PIN_LEFT_MOTOR_IN2 : robot_config::PIN_RIGHT_MOTOR_IN4;
    const int en   = left ? robot_config::PIN_LEFT_MOTOR_ENA : robot_config::PIN_RIGHT_MOTOR_ENB;
    const int8_t hw_dir = dir * (left ? left_sign_ : right_sign_);

    if (hw_dir > 0) {
        digitalWrite(in_b, LOW); // LOW first to prevent brief shoot-through / brake
        digitalWrite(in_a, HIGH);
    } else if (hw_dir < 0) {
        digitalWrite(in_a, LOW);
        digitalWrite(in_b, HIGH);
    } else {
        digitalWrite(in_a, LOW);
        digitalWrite(in_b, LOW);
        pwm = 0;
    }
    ledcWrite(en, pwm);

    if (left) {
        left_dir_ = dir;
        left_pwm_ = pwm;
    } else {
        right_dir_ = dir;
        right_pwm_ = pwm;
    }
}

void MotorDriver::stop_immediate() {
    digitalWrite(robot_config::PIN_LEFT_MOTOR_IN1, LOW);
    digitalWrite(robot_config::PIN_LEFT_MOTOR_IN2, LOW);
    digitalWrite(robot_config::PIN_RIGHT_MOTOR_IN3, LOW);
    digitalWrite(robot_config::PIN_RIGHT_MOTOR_IN4, LOW);
    ledcWrite(robot_config::PIN_LEFT_MOTOR_ENA, 0);
    ledcWrite(robot_config::PIN_RIGHT_MOTOR_ENB, 0);
    left_dir_ = 0;
    right_dir_ = 0;
    left_pwm_ = 0;
    right_pwm_ = 0;
}

} // namespace robot_fw
