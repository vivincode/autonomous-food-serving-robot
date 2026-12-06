#pragma once

#include "../odometry.h"
#include "../drivers/encoder_driver.h"
#include "../drivers/imu_driver.h"

namespace robot_fw {

class LocalizationManager {
public:
    void begin();
    void update(const EncoderSample& enc, int8_t left_dir, int8_t right_dir,
                const ImuSample& imu, float scan_agreement = 1.0f);

    void reset_home();
    void set_start_pose(float x, float y, float heading_rad);
    void apply_wall_alignment(float wall_heading_rad);
    void set_drift_penalty(float p) { odom_.set_drift_penalty(p); }

    const robot_core::Pose2D& pose() const { return odom_.pose(); }
    int32_t confidence() const { return odom_.confidence(); }
    float total_distance_m() const { return odom_.total_distance_m(); }
    bool is_confidence_critical() const { return odom_.is_confidence_critical(); }
    robot_core::WheelSpeeds command_to_wheel_speeds(float v, float omega) const {
        return odom_.command_to_wheel_speeds(v, omega);
    }

private:
    robot_core::Odometry odom_;
};

} // namespace robot_fw
