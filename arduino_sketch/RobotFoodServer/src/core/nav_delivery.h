#pragma once

#include "../planner.h"
#include "../state_machine.h"
#include "../core/storage_tables.h"

namespace robot_fw {

class NavDeliveryController {
public:
    void begin();

    // Validates destination bounds, free/navigable stopping cell, and A* path.
    bool validate_and_plan(const robot_core::OccupancyGrid& grid,
                           const robot_core::Pose2D& current_pose,
                           const robot_core::Pose2D& goal,
                           bool align_final_heading,
                           const char** out_err);

    bool plan_to(const robot_core::OccupancyGrid& grid,
                 const robot_core::Pose2D& current_pose,
                 const robot_core::Pose2D& goal,
                 bool align_final_heading = false);
    void set_path(const robot_core::PathResult& path);

    // Continuous path-safety check against newly updated occupancy cells.
    bool is_remaining_path_safe(const robot_core::OccupancyGrid& grid) const;

    // Compute conservative linear/angular velocity command along planned path.
    bool compute_velocity(const robot_core::Pose2D& current_pose,
                          float& out_v_mps,
                          float& out_omega_rps,
                          bool& out_arrived);

    void clear_path();
    void set_max_speed_mps(float max_mps);
    float max_speed_mps() const { return max_speed_mps_; }
    const robot_core::PathResult& current_path() const { return path_; }
    robot_core::Pose2D goal_pose() const { return goal_pose_; }
    float target_heading_rad() const { return target_heading_rad_; }
    size_t current_wp_idx() const { return wp_idx_; }
    size_t total_waypoints() const { return path_.waypoints.size(); }
    float planned_distance_m() const { return path_.found ? path_.total_cost_m : 0.0f; }
    float distance_remaining_m(const robot_core::Pose2D& current_pose) const;
    bool is_turning_in_place() const { return turning_in_place_; }

private:
    robot_core::Planner planner_;
    robot_core::PathResult path_;
    robot_core::Pose2D goal_pose_;
    float target_heading_rad_ = 0.0f;
    float max_speed_mps_ = 0.22f;
    bool align_final_heading_ = false;
    bool pos_reached_ = false;
    size_t wp_idx_ = 0;
    bool turning_in_place_ = false;
};

} // namespace robot_fw
