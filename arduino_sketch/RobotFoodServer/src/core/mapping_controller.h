#pragma once

#include "../grid.h"
#include "../odometry.h"
#include "../drivers/ultrasonic_driver.h"

namespace robot_fw {

class MappingController {
public:
    void begin();

    // Fixed <-> Dynamic and Manual <-> Autonomous switches (MASTER_PROMPT §9A).
    bool set_map_type(robot_core::MapType next, bool is_stopped, bool confirm_crop, const char** out_err);
    bool set_mapping_mode(robot_core::MappingMode next, bool is_stopped, int32_t loc_conf, bool confirm, const char** out_err);
    bool clear_map(bool confirm);

    void integrate_stationary_ray(const robot_core::Pose2D& pose,
                                  float sensor_offset_x_m,
                                  float sensor_angle_rad,
                                  const UltrasonicReading& r);
    void integrate_moving_ray(const robot_core::Pose2D& pose,
                              float sensor_offset_x_m,
                              float sensor_angle_rad,
                              const UltrasonicReading& r,
                              float speed_mps,
                              float gyro_z_rps);

    robot_core::OccupancyGrid& grid() { return grid_; }
    const robot_core::OccupancyGrid& grid() const { return grid_; }

private:
    robot_core::OccupancyGrid grid_;
};

} // namespace robot_fw
