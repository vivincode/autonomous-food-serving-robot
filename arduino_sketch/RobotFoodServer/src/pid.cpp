#include "pid.h"

#include <algorithm>
#include <cmath>

namespace robot_core {

WheelPid::WheelPid(const PidConfig& cfg) : cfg_(cfg) {}

void WheelPid::reset() { integral_ = 0.0f; }

PidOutput WheelPid::step(float target_mps, float measured_mps, float dt_s, bool meas_ok) {
    PidOutput out;
    if (std::fabs(target_mps) <= cfg_.zero_target_eps) {
        reset();
        return out;
    }
    if (dt_s <= 1e-4f) dt_s = 0.02f;

    const float v_max = std::max(0.05f, cfg_.v_max_mps);
    const float span = static_cast<float>(cfg_.max_pwm - cfg_.min_pwm);
    const float abs_target = std::fabs(target_mps);
    const float abs_meas = std::fabs(measured_mps);

    // Feed-forward: linear map speed -> PWM above the stiction dead-zone.
    const float ff_frac = std::max(0.0f, std::min(1.0f, abs_target / v_max));
    const float ff_pwm = static_cast<float>(cfg_.min_pwm) + ff_frac * span;

    out.direction = (target_mps > 0.0f) ? 1 : -1;
    float raw_pwm = ff_pwm;

    if (meas_ok) {
        const float err = abs_target - abs_meas;
        out.error = err;
        const float to_pwm = span / v_max;
        const float prelim = ff_pwm + (cfg_.kp * err + cfg_.ki * integral_) * to_pwm;
        // Conditional integration (anti-windup): don't integrate further into saturation.
        const bool sat_hi = prelim >= static_cast<float>(cfg_.max_pwm) && err > 0.0f;
        const bool sat_lo = prelim <= static_cast<float>(cfg_.min_pwm) && err < 0.0f;
        if (!sat_hi && !sat_lo) {
            integral_ = std::max(-cfg_.integral_limit,
                                 std::min(cfg_.integral_limit, integral_ + err * dt_s));
        }
        raw_pwm = ff_pwm + (cfg_.kp * err + cfg_.ki * integral_) * to_pwm;
    } else {
        integral_ *= 0.9f; // encoder untrustworthy: bleed trim away, run on feed-forward
    }

    // Keep startup min_pwm while accelerating from rest or without encoder feedback, but once
    // the wheel is already spinning faster than target, allow throttling down to a lower
    // running floor so a naturally faster motor can slow down to match the other wheel.
    const bool allow_lower_run_floor = meas_ok && (abs_meas > 0.02f) && (out.error < 0.0f);
    const int32_t eff_min_pwm = allow_lower_run_floor ? std::min<int32_t>(cfg_.min_pwm, 70) : cfg_.min_pwm;
    raw_pwm = std::max(raw_pwm, static_cast<float>(eff_min_pwm));
    if (raw_pwm >= static_cast<float>(cfg_.max_pwm)) {
        out.pwm = cfg_.max_pwm;
        out.saturated = true;
    } else {
        out.pwm = static_cast<int32_t>(std::lround(raw_pwm));
    }
    return out;
}

} // namespace robot_core
