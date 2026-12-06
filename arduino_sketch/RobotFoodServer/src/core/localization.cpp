#include "localization.h"
#include "../config.h"

namespace robot_fw {

void LocalizationManager::begin() {
    robot_core::OdometryConfig cfg;
    cfg.wheel_diameter_m = robot_config::WHEEL_DIAMETER_M;
    cfg.track_width_m = robot_config::TRACK_WIDTH_M;
    cfg.encoder_slots_per_rev = robot_config::ENCODER_SLOTS_PER_REV;
    cfg.max_linear_speed_mps = robot_config::MAX_SPEED_MPS;
    cfg.conf_warn_threshold = robot_config::LOC_CONF_WARN_THRESHOLD;
    cfg.conf_stop_threshold = robot_config::LOC_CONF_STOP_THRESHOLD;
    cfg.drift_penalty_per_rad = 0.0f;
    cfg.dist_penalty_per_m = robot_config::LOC_DIST_PENALTY_PER_M;
    odom_ = robot_core::Odometry(cfg);
    odom_.reset();
}

void LocalizationManager::update(const EncoderSample& enc, int8_t left_dir, int8_t right_dir,
                                 const ImuSample& imu, float scan_agreement) {
    odom_.update(enc.delta_left_ticks, enc.delta_right_ticks,
                 left_dir, right_dir,
                 imu.delta_heading_rad, imu.ok && imu.calibrated,
                 scan_agreement);
}

void LocalizationManager::reset_home() {
    odom_.reset(robot_core::Pose2D{0.0f, 0.0f, 0.0f});
}

void LocalizationManager::set_start_pose(float x, float y, float heading_rad) {
    odom_.set_pose(robot_core::Pose2D{x, y, heading_rad});
}

void LocalizationManager::apply_wall_alignment(float wall_heading_rad) {
    robot_core::Pose2D p = odom_.pose();
    p.heading = wall_heading_rad;
    odom_.apply_correction(p, 35);
}

} // namespace robot_fw
