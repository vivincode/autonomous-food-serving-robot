#pragma once

// =============================================================================
// Central Robot Configuration (ESP-32-S3-N16R8)
// Units: metres (m), seconds (s), radians (rad), milliseconds (ms).
// Coordinates: x forward, y left, heading counter-clockwise from home (0,0,0).
//
// IMPORTANT: Values marked [PLACEHOLDER - NEEDS HARDWARE] must be measured or
// calibrated on the physical robot before operational use.
// =============================================================================

#include <cstdint>

namespace robot_config {

// -----------------------------------------------------------------------------
// 1. GPIO Pin Mapping
// Reserved on ESP-32-S3-N16R8:
//   - Octal PSRAM: GPIO 33..37
//   - SPI Flash:   GPIO 26..32
//   - USB OTG:     GPIO 19, 20
//   - Strapping:   GPIO 0, 3, 45, 46
// -----------------------------------------------------------------------------

// L298N Motor Driver
constexpr int PIN_LEFT_MOTOR_IN1   = 4;
constexpr int PIN_LEFT_MOTOR_IN2   = 5;
constexpr int PIN_RIGHT_MOTOR_IN3  = 6;
constexpr int PIN_RIGHT_MOTOR_IN4  = 7;
constexpr int PIN_LEFT_MOTOR_ENA   = 15;
constexpr int PIN_RIGHT_MOTOR_ENB  = 16;

// Wheel Encoders (single-channel assumed; direction from motor command)
constexpr int PIN_LEFT_ENCODER     = 17;
constexpr int PIN_RIGHT_ENCODER    = 18;

// MPU6050 IMU (I2C)
constexpr int PIN_IMU_SDA          = 8;
constexpr int PIN_IMU_SCL          = 9;

// SG90 Ultrasonic Scanner Servo
constexpr int PIN_SERVO_SIG        = 1;

// Ultrasonic Sensors (HC-SR04; ECHO MUST go through 1k/2k voltage divider)
constexpr int PIN_US_CENTER_TRIG   = 10;
constexpr int PIN_US_CENTER_ECHO   = 11;
constexpr int PIN_US_LEFT_TRIG     = 12;
constexpr int PIN_US_LEFT_ECHO     = 13;
constexpr int PIN_US_RIGHT_TRIG    = 14;
constexpr int PIN_US_RIGHT_ECHO    = 21;

// MH IR Tray Item-Presence Sensor
// [CONFIRMED AVAILABLE] GPIO 40 is physically available on this ESP-32-S3-N16R8
// board and dedicated to the MH IR sensor OUT signal.
// [NEEDS HARDWARE] Verify MH IR supply compatibility and OUT <= 3.3 V before wiring.
constexpr int IR_TRAY_SENSOR_PIN   = 40;

// Indicators & Optional Peripherals
constexpr int PIN_BUZZER           = 41;
constexpr int PIN_STATUS_LED       = 42;
constexpr int PIN_BATTERY_ADC      = 2;   // Optional (100k / 33k divider)
constexpr int PIN_BUMPER_SWITCH    = 47;  // Optional
constexpr bool BATTERY_MONITOR_ENABLED = false; // Disabled until divider & ADC calibrated [NEEDS HARDWARE]

// -----------------------------------------------------------------------------
// 2. Tray Item-Presence Sensor (MH IR Module) [PLACEHOLDER - NEEDS HARDWARE]
// -----------------------------------------------------------------------------
// Active level: 0 = active LOW, 1 = active HIGH.
// Do NOT assume polarity; verify experimentally before enabling on hardware.
constexpr int      IR_SENSOR_ACTIVE_LEVEL     = 0;      // [PLACEHOLDER - VERIFY POLARITY]
constexpr uint32_t IR_SENSOR_DEBOUNCE_MS      = 50;     // [PLACEHOLDER - CALIBRATE]
constexpr uint32_t IR_ITEM_PRESENT_CONFIRM_MS = 800;    // [PLACEHOLDER - CALIBRATE]
constexpr uint32_t IR_ITEM_REMOVED_CONFIRM_MS = 2000;   // [PLACEHOLDER - CALIBRATE]
constexpr uint32_t IR_SENSOR_POLL_INTERVAL_MS = 20;     // [PLACEHOLDER - CALIBRATE]
constexpr bool     IR_SENSOR_ENABLED          = true;

// Automatic return-home is OFF by default unless explicitly configured by operator.
constexpr bool AUTO_RETURN_DEFAULT_ENABLED    = false;

enum class TransitRemovalPolicy : uint8_t {
    LOG_AND_CONTINUE = 0, // Record event & alert dashboard; do not alter destination
    STOP_AND_ALERT   = 1  // Record event, stop safely, wait for operator action
};
constexpr TransitRemovalPolicy IR_TRANSIT_REMOVAL_POLICY =
    TransitRemovalPolicy::LOG_AND_CONTINUE;

// -----------------------------------------------------------------------------
// 3. Chassis & Kinematics [PLACEHOLDER - NEEDS HARDWARE]
// -----------------------------------------------------------------------------
constexpr float WHEEL_DIAMETER_M          = 0.065f; // [PLACEHOLDER - MEASURE]
constexpr float TRACK_WIDTH_M             = 0.130f; // 130 mm distance between motors/wheels
constexpr int   ENCODER_SLOTS_PER_REV     = 20;     // [PLACEHOLDER - VERIFY]
constexpr float ROBOT_RADIUS_M            = 0.140f; // [PLACEHOLDER - MEASURE]
constexpr float OBSTACLE_INFLATION_MARGIN = 0.050f; // [PLACEHOLDER - TUNE]
constexpr int8_t IMU_GYRO_Z_SIGN          = 1;      // +1 if CCW rotation gives +gyroZ, -1 if inverted [VERIFY]
constexpr int8_t LEFT_MOTOR_SIGN          = 1;      // +1 normal, -1 if wired reversed [VERIFY]
constexpr int8_t RIGHT_MOTOR_SIGN         = 1;      // +1 normal, -1 if wired reversed [VERIFY]

// -----------------------------------------------------------------------------
// 4. Ultrasonic & Servo Geometry [PLACEHOLDER - NEEDS HARDWARE]
// -----------------------------------------------------------------------------
constexpr float US_LEFT_ANGLE_RAD         =  0.523599f; // +30 deg [PLACEHOLDER]
constexpr float US_RIGHT_ANGLE_RAD        = -0.523599f; // -30 deg [PLACEHOLDER]
constexpr float US_CENTER_OFFSET_X_M      = 0.080f;     // Forward offset from robot center [PLACEHOLDER - MEASURE]
constexpr float US_SIDE_OFFSET_X_M        = 0.060f;     // Forward offset of L/R sensors [PLACEHOLDER - MEASURE]
constexpr float US_MIN_VALID_M            = 0.04f;      // Below ~4 cm is HC-SR04 blind zone
constexpr float US_MAX_RANGE_M            = 2.50f;      // Max trusted indoor ultrasonic range
constexpr float US_CONSERVATIVE_OOR_FREE_M = 0.70f;     // Conservative free ray on valid out-of-range
constexpr int   SERVO_TRIM_DEG            = 0;          // [PLACEHOLDER - CALIBRATE]
constexpr int   SERVO_SCAN_MIN_DEG        = -90;
constexpr int   SERVO_SCAN_MAX_DEG        = 90;
constexpr int   SERVO_SCAN_STEP_DEG       = 10;
constexpr uint32_t SERVO_SETTLE_MS        = 150;        // [PLACEHOLDER - CALIBRATE]
constexpr uint32_t SERVO_FIRST_SETTLE_MS  = 260;        // Initial swing to start angle
constexpr uint32_t US_CYCLE_INTERVAL_MS   = 55;         // >= 55 ms between pings avoids acoustic cross-talk
constexpr uint32_t US_TIMEOUT_US          = 25000;      // ~4.3 m max echo wait
constexpr uint32_t US_READING_STALE_MS    = 800;        // Older readings are stale for avoidance/navigation
constexpr uint32_t US_FAULT_TIMEOUT_MS    = 4000;       // Time without valid OK/OOR before sensor fault
constexpr float OBSTACLE_HYSTERESIS_M     = 0.06f;      // Clear threshold = stop_dist + hysteresis
constexpr float TURN_TOLERANCE_RAD        = 0.08f;      // ~4.6 deg closed-loop turn accuracy
constexpr uint32_t TURN_TIMEOUT_MS        = 4500;

// -----------------------------------------------------------------------------
// 5. Speed Limits, PID & Safety [PLACEHOLDER - NEEDS HARDWARE]
// -----------------------------------------------------------------------------
// Real top speed of the chassis at full PWM. The old 0.30 m/s cap made PID mode feel
// 'very slow' next to open-loop (which drives the motors at ~full PWM). Measure it
// (see documentation/calibration.md) and set this to the real value.
constexpr float MAX_SPEED_MPS             = 0.50f;   // [PLACEHOLDER - MEASURE at 255 PWM]
constexpr float MAPPING_SPEED_MPS         = 0.22f;
constexpr float TABLE_APPROACH_SPEED_MPS  = 0.22f;
constexpr float OBSTACLE_STOP_DIST_M      = 0.30f;
constexpr uint32_t COMM_TIMEOUT_MS        = 2000;  // Raised: 500 ms too tight for WS reconnect (1500 ms) + Android WiFi jitter
constexpr int   MOTOR_MIN_PWM             = 145;        // Raised to overcome TT gear static friction on floor
constexpr float PID_KP                    = 1.10f;      // Normalised: trim = kp*err/MAX_SPEED of the PWM span (feed-forward does the heavy lifting)
constexpr float PID_KI                    = 1.80f;      // [PLACEHOLDER - TUNE]
constexpr float PID_KD                    = 0.0f;       // Smoothed PI prevents derivative kick on quantized encoder ticks
constexpr uint32_t MOTOR_PID_INTERVAL_MS  = 20;         // 50 Hz
constexpr uint32_t ODOMETRY_INTERVAL_MS   = 10;         // 100 Hz

// -----------------------------------------------------------------------------
// 6. Occupancy Grid & Localization
// -----------------------------------------------------------------------------
constexpr float GRID_WIDTH_M              = 3.0f;
constexpr float GRID_HEIGHT_M             = 4.0f;
constexpr float GRID_RESOLUTION_M         = 0.05f;
constexpr int   LOC_CONF_WARN_THRESHOLD   = 60;
constexpr int   LOC_CONF_STOP_THRESHOLD   = 30;
// Confidence lost per metre driven since the last position correction. The old value (4.0)
// hit the stop threshold after only ~17 m of driving and locked the robot out.
constexpr float LOC_DIST_PENALTY_PER_M    = 1.2f;

} // namespace robot_config
