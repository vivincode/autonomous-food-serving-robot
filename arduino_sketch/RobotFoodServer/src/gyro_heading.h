#pragma once

#include <cstdint>

namespace robot_core {

struct GyroHeadingConfig {
    uint8_t base_pwm = 165;          // Conservative forward base PWM for Robot Demo
    uint8_t min_pwm = 140;           // Minimum PWM to overcome static drivetrain friction
    uint8_t max_pwm = 215;           // Conservative upper PWM cap during demo
    uint8_t max_turn_pwm = 185;      // Pivot PWM ceiling
    uint8_t max_diff_pwm = 55;       // Max left-right differential correction during forward drive
    uint8_t ramp_step_pwm = 14;      // Max PWM change per control cycle (acceleration ramp)
    float kp_pwm_per_rad = 68.0f;    // Proportional differential gain (PWM per radian error)
    float max_imu_gap_s = 0.35f;     // Stop safely if IMU sampling stalls longer than this
};

struct GyroHeadingOutput {
    int8_t left_dir = 0;
    int8_t right_dir = 0;
    uint8_t left_pwm = 0;
    uint8_t right_pwm = 0;
    float heading_error_rad = 0.0f;
    bool imu_fault = false;
};

// Pure proportional gyroscope heading controller for differential drive.
// Uses conservative fixed base PWM with acceleration ramping and opposite
// L/R differential PWM adjustments; contains NO integral/derivative terms and
// never commands reverse wheel polarity during forward travel.
class GyroHeadingController {
public:
    explicit GyroHeadingController(const GyroHeadingConfig& cfg = GyroHeadingConfig());

    void set_config(const GyroHeadingConfig& cfg);
    const GyroHeadingConfig& config() const { return cfg_; }
    void reset();

    GyroHeadingOutput step(bool forward_move,
                           bool turning_in_place,
                           float target_heading_rad,
                           float estimated_heading_rad,
                           bool imu_ok,
                           bool imu_calibrated,
                           float imu_age_s,
                           int8_t motor_balance_pct,
                           float speed_scale = 1.0f);

private:
    GyroHeadingConfig cfg_;
    float ramp_l_ = 0.0f;
    float ramp_r_ = 0.0f;
};

} // namespace robot_core
