#include "turn_controller.h"

#include <algorithm>
#include <cmath>
#include "odometry.h"

namespace robot_core {

TurnController::TurnController(const TurnConfig& cfg) : cfg_(cfg) {}

void TurnController::reset() {
    active_ = false;
    last_status_ = TurnStatus::IDLE;
    target_heading_rad_ = 0.0f;
    initial_abs_err_rad_ = 0.0f;
    progress_ref_heading_rad_ = 0.0f;
    start_ms_ = 0;
    last_progress_ms_ = 0;
    wrong_dir_since_ms_ = 0;
    settled_ticks_ = 0;
}

void TurnController::start_to(float target_heading_rad, float current_heading_rad, uint32_t now_ms) {
    target_heading_rad_ = Odometry::normalize_angle(target_heading_rad);
    const float err = Odometry::normalize_angle(target_heading_rad_ - current_heading_rad);
    initial_abs_err_rad_ = std::fabs(err);
    progress_ref_heading_rad_ = current_heading_rad;
    start_ms_ = now_ms;
    last_progress_ms_ = now_ms;
    wrong_dir_since_ms_ = 0;
    settled_ticks_ = 0;
    active_ = true;
    last_status_ = TurnStatus::ACTIVE;
}

void TurnController::start_relative(float delta_rad, float current_heading_rad, uint32_t now_ms) {
    start_to(Odometry::normalize_angle(current_heading_rad + delta_rad), current_heading_rad, now_ms);
}

TurnStepResult TurnController::update(float current_heading_rad, float live_gyro_z_rps, uint32_t now_ms) {
    TurnStepResult res;
    if (!active_) {
        res.status = last_status_;
        return res;
    }

    const float err = Odometry::normalize_angle(target_heading_rad_ - current_heading_rad);
    const float abs_err = std::fabs(err);
    res.error_rad = err;

    // 1. Target reached within angular tolerance (stop immediately; never keep rotating).
    if (abs_err <= cfg_.tolerance_rad) {
        ++settled_ticks_;
        if (settled_ticks_ >= 2 || abs_err <= cfg_.tolerance_rad * 0.65f) {
            active_ = false;
            last_status_ = TurnStatus::COMPLETED;
            res.status = TurnStatus::COMPLETED;
            res.omega_rps = 0.0f;
            return res;
        }
        res.status = TurnStatus::ACTIVE;
        res.omega_rps = 0.0f;
        return res;
    }
    settled_ticks_ = 0;

    // 2. Timeout guard.
    if (now_ms >= start_ms_ && (now_ms - start_ms_) >= cfg_.timeout_ms) {
        active_ = false;
        last_status_ = TurnStatus::TIMED_OUT;
        res.status = TurnStatus::TIMED_OUT;
        res.omega_rps = 0.0f;
        return res;
    }

    // 3. Progress / stall guard using actual heading feedback.
    const float delta_since_ref = std::fabs(Odometry::normalize_angle(current_heading_rad - progress_ref_heading_rad_));
    if (delta_since_ref >= cfg_.min_progress_rad) {
        progress_ref_heading_rad_ = current_heading_rad;
        last_progress_ms_ = now_ms;
    } else if (now_ms >= last_progress_ms_ && (now_ms - last_progress_ms_) >= cfg_.stall_timeout_ms) {
        active_ = false;
        last_status_ = TurnStatus::STALLED;
        res.status = TurnStatus::STALLED;
        res.omega_rps = 0.0f;
        return res;
    }

    const float dir = (err >= 0.0f) ? 1.0f : -1.0f;

    // 4. Wrong-direction guard via IMU gyro Z or diverging heading error.
    if ((dir * live_gyro_z_rps) < -0.25f || abs_err > (initial_abs_err_rad_ + 0.20f)) {
        if (wrong_dir_since_ms_ == 0) wrong_dir_since_ms_ = (now_ms > 0) ? now_ms : 1;
        if ((now_ms - wrong_dir_since_ms_) >= cfg_.wrong_dir_ms) {
            active_ = false;
            last_status_ = TurnStatus::WRONG_DIRECTION;
            res.status = TurnStatus::WRONG_DIRECTION;
            res.omega_rps = 0.0f;
            return res;
        }
    } else {
        wrong_dir_since_ms_ = 0;
    }

    // 5. Decelerate smoothly near target while staying above minimum overcome-stiction rate.
    float mag = cfg_.kp * abs_err;
    if (mag > cfg_.max_omega_rps) mag = cfg_.max_omega_rps;
    if (mag < cfg_.min_omega_rps) mag = cfg_.min_omega_rps;

    res.status = TurnStatus::ACTIVE;
    res.omega_rps = dir * mag;
    return res;
}

} // namespace robot_core
