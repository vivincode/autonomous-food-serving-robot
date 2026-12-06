#pragma once

#include <cstdint>

namespace robot_core {

struct Pose2D {
    float x = 0.0f;       // metres forward
    float y = 0.0f;       // metres left
    float heading = 0.0f; // radians CCW from home heading
};

struct OdometryConfig {
    float wheel_diameter_m = 0.065f;
    float track_width_m = 0.130f;
    int32_t encoder_slots_per_rev = 20;
    float max_linear_speed_mps = 0.30f;
    int32_t conf_warn_threshold = 60;
    int32_t conf_stop_threshold = 30;
    float dist_penalty_per_m = 4.0f;
    float drift_penalty_per_rad = 45.0f;
};

struct WheelSpeeds {
    float left_mps = 0.0f;
    float right_mps = 0.0f;
};

class Odometry {
public:
    explicit Odometry(const OdometryConfig& cfg = OdometryConfig());

    void reset(const Pose2D& pose = Pose2D{0.0f, 0.0f, 0.0f});
    void set_pose(const Pose2D& pose);

    // Update from encoder ticks (signed by commanded direction: +1 forward, -1 reverse, 0 stopped)
    // and optional IMU heading delta (if use_imu_dtheta is true).
    void update(int32_t delta_left_ticks, int32_t delta_right_ticks,
                int8_t left_dir, int8_t right_dir,
                float imu_dtheta_rad, bool use_imu_dtheta,
                float scan_agreement_0_to_1 = 1.0f);

    void apply_correction(const Pose2D& corrected_pose, int32_t confidence_boost = 40);
    void set_drift_penalty(float p) { cfg_.drift_penalty_per_rad = (p < 0.0f) ? 0.0f : p; }

    // Differential-drive inverse kinematics with conservative speed clamping.
    WheelSpeeds command_to_wheel_speeds(float linear_mps, float angular_rps) const;

    static float normalize_angle(float rad);

    const Pose2D& pose() const { return pose_; }
    int32_t confidence() const { return confidence_; }
    float distance_since_correction_m() const { return dist_since_corr_m_; }
    float total_distance_m() const { return total_dist_m_; }
    bool is_confidence_low() const { return confidence_ < cfg_.conf_warn_threshold; }
    bool is_confidence_critical() const { return confidence_ < cfg_.conf_stop_threshold; }

private:
    OdometryConfig cfg_;
    Pose2D pose_;
    float dist_since_corr_m_ = 0.0f;
    float total_dist_m_ = 0.0f;
    float heading_drift_est_rad_ = 0.0f;
    float signed_heading_err_rad_ = 0.0f;
    int32_t confidence_ = 100;
};

} // namespace robot_core
