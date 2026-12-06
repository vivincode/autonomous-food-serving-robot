#include "gyro_heading.h"

#include <algorithm>
#include <cmath>
#include "odometry.h"

namespace robot_core {

GyroHeadingController::GyroHeadingController(const GyroHeadingConfig& cfg) {
    set_config(cfg);
}

void GyroHeadingController::set_config(const GyroHeadingConfig& cfg) {
    cfg_ = cfg;
    if (cfg_.min_pwm > cfg_.max_pwm) cfg_.min_pwm = cfg_.max_pwm;
    if (cfg_.base_pwm < cfg_.min_pwm) cfg_.base_pwm = cfg_.min_pwm;
    if (cfg_.base_pwm > cfg_.max_pwm) cfg_.base_pwm = cfg_.max_pwm;
    if (cfg_.ramp_step_pwm == 0) cfg_.ramp_step_pwm = 10;
}

void GyroHeadingController::reset() {
    ramp_l_ = 0.0f;
    ramp_r_ = 0.0f;
}

GyroHeadingOutput GyroHeadingController::step(bool forward_move,
                                              bool turning_in_place,
                                              float target_heading_rad,
                                              float estimated_heading_rad,
                                              bool imu_ok,
                                              bool imu_calibrated,
                                              float imu_age_s,
                                              int8_t motor_balance_pct,
                                              float speed_scale) {
    GyroHeadingOutput out;
    out.heading_error_rad = Odometry::normalize_angle(target_heading_rad - estimated_heading_rad);

    const bool imu_stale = !std::isfinite(imu_age_s) || imu_age_s < 0.0f || imu_age_s > cfg_.max_imu_gap_s;
    if (!imu_calibrated || imu_stale || (!imu_ok && imu_age_s >= cfg_.max_imu_gap_s) ||
        !std::isfinite(estimated_heading_rad) || !std::isfinite(target_heading_rad)) {
        reset();
        out.imu_fault = true;
        return out;
    }

    if (!forward_move && !turning_in_place) {
        reset();
        return out;
    }

    float target_l = 0.0f;
    float target_r = 0.0f;
    const float ramp_step = static_cast<float>(cfg_.ramp_step_pwm);

    if (turning_in_place) {
        // In-place differential turn: positive heading_error (CCW left) -> left reverse, right forward
        const float sign = (out.heading_error_rad >= 0.0f) ? 1.0f : -1.0f;
        const float mag_err = std::fabs(out.heading_error_rad);
        float p_mag = static_cast<float>(cfg_.min_pwm) + mag_err * (cfg_.kp_pwm_per_rad * 0.45f);
        p_mag = std::max(static_cast<float>(cfg_.min_pwm),
                         std::min(static_cast<float>(cfg_.max_turn_pwm), p_mag));
        target_l = -sign * p_mag;
        target_r =  sign * p_mag;
    } else {
        // Conservative fixed base PWM with proportional differential correction.
        // Never allow reverse polarity during forward motion.
        const float s = std::max(0.50f, std::min(1.15f, speed_scale));
        float base = static_cast<float>(cfg_.min_pwm) +
                     (static_cast<float>(cfg_.base_pwm - cfg_.min_pwm)) * s;
        base = std::max(static_cast<float>(cfg_.min_pwm),
                        std::min(static_cast<float>(cfg_.max_pwm), base));

        const float diff = std::max(
            -static_cast<float>(cfg_.max_diff_pwm),
            std::min(static_cast<float>(cfg_.max_diff_pwm), cfg_.kp_pwm_per_rad * out.heading_error_rad));

        // +heading_error_rad = target is CCW (left) -> slow left wheel, boost right wheel
        target_l = base - diff;
        target_r = base + diff;

        // Apply motor balance trim uniformly (negative slows right, positive slows left)
        if (motor_balance_pct < 0) {
            target_r *= 1.0f + (static_cast<float>(motor_balance_pct) * 0.01f);
        } else if (motor_balance_pct > 0) {
            target_l *= 1.0f - (static_cast<float>(motor_balance_pct) * 0.01f);
        }

        const float min_f = static_cast<float>(cfg_.min_pwm);
        const float max_f = static_cast<float>(cfg_.max_pwm);
        target_l = std::max(min_f, std::min(max_f, target_l));
        target_r = std::max(min_f, std::min(max_f, target_r));
    }

    // Acceleration ramp + abrupt reversal protection
    auto slew_wheel = [ramp_step](float cur, float tgt) -> float {
        if (cur * tgt < -1.0f) {
            // Do not jump directly across zero polarity; ramp down to 0 first
            tgt = 0.0f;
        }
        const float diff = tgt - cur;
        if (diff > ramp_step) return cur + ramp_step;
        if (diff < -ramp_step) return cur - ramp_step;
        return tgt;
    };
    ramp_l_ = slew_wheel(ramp_l_, target_l);
    ramp_r_ = slew_wheel(ramp_r_, target_r);

    auto quantize_wheel = [](float signed_pwm, int8_t& dir_out, uint8_t& pwm_out) {
        const long v = std::lround(signed_pwm);
        if (v == 0) {
            dir_out = 0;
            pwm_out = 0;
        } else if (v > 0) {
            dir_out = 1;
            pwm_out = static_cast<uint8_t>(std::min<long>(255, v));
        } else {
            dir_out = -1;
            pwm_out = static_cast<uint8_t>(std::min<long>(255, -v));
        }
    };
    quantize_wheel(ramp_l_, out.left_dir, out.left_pwm);
    quantize_wheel(ramp_r_, out.right_dir, out.right_pwm);
    return out;
}

} // namespace robot_core
