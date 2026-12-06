#include "odometry.h"

#include <algorithm>
#include <cmath>

namespace robot_core {

namespace {
constexpr float kPi = 3.14159265358979323846f;
} // namespace

Odometry::Odometry(const OdometryConfig& cfg) : cfg_(cfg) {}

void Odometry::reset(const Pose2D& pose) {
    pose_ = pose;
    pose_.heading = normalize_angle(pose_.heading);
    dist_since_corr_m_ = 0.0f;
    total_dist_m_ = 0.0f;
    heading_drift_est_rad_ = 0.0f;
    signed_heading_err_rad_ = 0.0f;
    confidence_ = 100;
}

void Odometry::set_pose(const Pose2D& pose) {
    pose_ = pose;
    pose_.heading = normalize_angle(pose_.heading);
    dist_since_corr_m_ = 0.0f;
    heading_drift_est_rad_ = 0.0f;
    signed_heading_err_rad_ = 0.0f;
    confidence_ = 100;
}

float Odometry::normalize_angle(float rad) {
    while (rad > kPi) rad -= 2.0f * kPi;
    while (rad < -kPi) rad += 2.0f * kPi;
    return rad;
}

void Odometry::update(int32_t delta_left_ticks, int32_t delta_right_ticks,
                      int8_t left_dir, int8_t right_dir,
                      float imu_dtheta_rad, bool use_imu_dtheta,
                      float scan_agreement_0_to_1) {
    const float meters_per_tick =
        (kPi * cfg_.wheel_diameter_m) / static_cast<float>(std::max<int32_t>(1, cfg_.encoder_slots_per_rev));

    const float dl = static_cast<float>(std::abs(delta_left_ticks) * left_dir) * meters_per_tick;
    const float dr = static_cast<float>(std::abs(delta_right_ticks) * right_dir) * meters_per_tick;

    const float ds = 0.5f * (dl + dr);
    const float enc_dtheta = (dr - dl) / std::max(0.01f, cfg_.track_width_m);
    const bool stationary = (delta_left_ticks == 0 && delta_right_ticks == 0 &&
                             left_dir == 0 && right_dir == 0);
    const float dtheta = stationary ? 0.0f : (use_imu_dtheta ? imu_dtheta_rad : enc_dtheta);

    const float mid_heading = pose_.heading + 0.5f * dtheta;
    pose_.x += ds * std::cos(mid_heading);
    pose_.y += ds * std::sin(mid_heading);
    pose_.heading = normalize_angle(pose_.heading + dtheta);

    dist_since_corr_m_ += std::fabs(ds);
    total_dist_m_ += std::fabs(ds);
    if (!stationary) {
        if (use_imu_dtheta) {
            // Accumulate signed IMU-vs-encoder delta so alternating single-tick
            // quantization ((1,0) vs (0,1)) cancels instead of draining confidence.
            signed_heading_err_rad_ += (imu_dtheta_rad - enc_dtheta);
            constexpr float kQuantDeadbandRad = 0.25f;
            const float excess = std::fabs(signed_heading_err_rad_) - kQuantDeadbandRad;
            if (excess > 0.0f) {
                heading_drift_est_rad_ += excess * 0.15f;
                signed_heading_err_rad_ = (signed_heading_err_rad_ > 0.0f) ? kQuantDeadbandRad : -kQuantDeadbandRad;
            }
        } else {
            heading_drift_est_rad_ += std::fabs(dtheta) * 0.05f;
        }
    }

    const float clamped_agree = std::max(0.0f, std::min(1.0f, scan_agreement_0_to_1));
    const float dist_penalty = dist_since_corr_m_ * cfg_.dist_penalty_per_m;
    const float drift_penalty = heading_drift_est_rad_ * cfg_.drift_penalty_per_rad;
    const float agree_penalty = (1.0f - clamped_agree) * 35.0f;

    const float raw_conf = 100.0f - dist_penalty - drift_penalty - agree_penalty;
    const float clamped_conf = std::max(0.0f, std::min(100.0f, raw_conf));
    confidence_ = static_cast<int32_t>(std::lround(clamped_conf));
}

void Odometry::apply_correction(const Pose2D& corrected_pose, int32_t confidence_boost) {
    pose_ = corrected_pose;
    pose_.heading = normalize_angle(pose_.heading);
    dist_since_corr_m_ = 0.0f;
    heading_drift_est_rad_ = 0.0f;
    signed_heading_err_rad_ = 0.0f;
    confidence_ = std::min<int32_t>(100, std::max<int32_t>(confidence_, 0) + confidence_boost);
}

WheelSpeeds Odometry::command_to_wheel_speeds(float linear_mps, float angular_rps) const {
    const float half_w = 0.5f * cfg_.track_width_m;
    float vl = linear_mps - angular_rps * half_w;
    float vr = linear_mps + angular_rps * half_w;

    const float max_v = cfg_.max_linear_speed_mps;
    const float peak = std::max(std::fabs(vl), std::fabs(vr));
    if (peak > max_v && peak > 1e-6f) {
        const float scale = max_v / peak;
        vl *= scale;
        vr *= scale;
    }
    return {vl, vr};
}

} // namespace robot_core
