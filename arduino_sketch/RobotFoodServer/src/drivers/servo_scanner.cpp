#include "servo_scanner.h"
#include "../config.h"
#include <Arduino.h>

namespace robot_fw {

namespace {
constexpr uint32_t SERVO_LEDC_FREQ_HZ = 50;
constexpr uint8_t SERVO_LEDC_RES_BITS = 14;
constexpr uint32_t SERVO_LEDC_MAX_DUTY = (1UL << SERVO_LEDC_RES_BITS) - 1UL;
constexpr uint32_t SERVO_PERIOD_US = 20000UL;
constexpr uint32_t SERVO_MIN_PULSE_US = 500UL;
constexpr uint32_t SERVO_MAX_PULSE_US = 2400UL;
} // namespace

void ServoScanner::begin() {
    trim_deg_ = robot_config::SERVO_TRIM_DEG;
    attached_ = ledcAttach(robot_config::PIN_SERVO_SIG, SERVO_LEDC_FREQ_HZ, SERVO_LEDC_RES_BITS);
    Serial.println(attached_ ? "[BOOT] 1c-ok (ledc 50Hz)" : "[BOOT] 1c-WARN ledcAttach failed");
    park();
}

void ServoScanner::park() {
    set_angle_deg(0);
}

void ServoScanner::set_trim_deg(int trim_deg) {
    if (trim_deg < -90) trim_deg = -90;
    if (trim_deg > 90) trim_deg = 90;
    trim_deg_ = trim_deg;
    set_angle_deg(current_deg_);
}

void ServoScanner::set_angle_deg(int deg) {
    if (deg < robot_config::SERVO_SCAN_MIN_DEG) deg = robot_config::SERVO_SCAN_MIN_DEG;
    if (deg > robot_config::SERVO_SCAN_MAX_DEG) deg = robot_config::SERVO_SCAN_MAX_DEG;
    current_deg_ = deg;
    int hw_angle = 90 + deg + trim_deg_;
    if (hw_angle < 0) hw_angle = 0;
    if (hw_angle > 180) hw_angle = 180;
    effective_deg_ = hw_angle - 90 - trim_deg_;
    if (attached_) {
        uint32_t pulse_us = SERVO_MIN_PULSE_US +
            (static_cast<uint32_t>(hw_angle) * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180UL;
        uint32_t duty = (pulse_us * SERVO_LEDC_MAX_DUTY) / SERVO_PERIOD_US;
        ledcWrite(robot_config::PIN_SERVO_SIG, duty);
    }
}

} // namespace robot_fw
