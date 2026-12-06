#pragma once

#include <cstdint>

namespace robot_core {

// Feed-forward + PI wheel-speed controller.
//   pwm = FF(target) + trim,   FF  = min_pwm + (|target| / v_max) * (max_pwm - min_pwm)
//                              trim = (kp*err + ki*integral) * (max_pwm - min_pwm) / v_max
// The feed-forward gives (almost) the same drive strength as open-loop mode, so turning PID
// on no longer makes the robot crawl; the PI part only trims the remaining error. If the
// encoder is judged dead (meas_ok = false) the controller falls back to feed-forward only.
struct PidConfig {
    float kp = 0.5f;
    float ki = 0.8f;
    float kd = 0.0f;          // kept for API compatibility (unused: encoder ticks are too coarse)
    int32_t min_pwm = 70;     // Dead-zone compensation when speed != 0
    int32_t max_pwm = 255;
    float integral_limit = 0.8f;   // m/s * s
    float zero_target_eps = 0.005f;
    float v_max_mps = 0.5f;   // speed reached at max_pwm (calibrate; see config.h MAX_SPEED_MPS)
};

struct PidOutput {
    int32_t pwm = 0;
    int8_t direction = 0; // +1 forward, -1 reverse, 0 stop
    bool saturated = false;
    float error = 0.0f;
};

class WheelPid {
public:
    explicit WheelPid(const PidConfig& cfg = PidConfig());

    void reset();
    void set_config(const PidConfig& cfg) { cfg_ = cfg; }
    PidOutput step(float target_mps, float measured_mps, float dt_s, bool meas_ok = true);

private:
    PidConfig cfg_;
    float integral_ = 0.0f;
};

} // namespace robot_core
