#pragma once

namespace robot_fw {

// Initializes all ESP-32-S3-N16R8 GPIOs into a guaranteed safe boot state:
// motors OFF (LOW, PWM 0), ultrasonic TRIG LOW, ECHO INPUT, IR_TRAY_SENSOR_PIN INPUT.
void init_safe_gpio();

} // namespace robot_fw
