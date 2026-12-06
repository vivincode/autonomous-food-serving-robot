#include "nav_delivery.h"

#include <algorithm>
#include <cmath>
#include "../config.h"

namespace robot_fw {

void NavDeliveryController::begin() {
    robot_core::PlannerConfig cfg;
    cfg.inflation_radius_m = robot_config::ROBOT_RADIUS_M + robot_config::OBSTACLE_INFLATION_MARGIN;
    planner_ = robot_core::Planner(cfg);
    max_speed_mps_ = robot_config::TABLE_APPROACH_SPEED_MPS;
    clear_path();
}

void NavDeliveryController::set_max_speed_mps(float max_mps) {
    max_speed_mps_ = std::max(0.06f, std::min(robot_config::MAX_SPEED_MPS, max_mps));
}

float NavDeliveryController::distance_remaining_m(const robot_core::Pose2D& current_pose) const {
    if (!path_.found || path_.waypoints.empty()) return 0.0f;
    const size_t i0 = std::min(wp_idx_, path_.waypoints.size() - 1);
    float rem = std::hypot(path_.waypoints[i0].x - current_pose.x,
                           path_.waypoints[i0].y - current_pose.y);
    for (size_t i = i0 + 1; i < path_.waypoints.size(); ++i) {
        rem += std::hypot(path_.waypoints[i].x - path_.waypoints[i - 1].x,
                          path_.waypoints[i].y - path_.waypoints[i - 1].y);
    }
    return rem;
}

void NavDeliveryController::clear_path() {
    path_ = robot_core::PathResult();
    goal_pose_ = robot_core::Pose2D();
    target_heading_rad_ = 0.0f;
    align_final_heading_ = false;
    pos_reached_ = false;
    wp_idx_ = 0;
    turning_in_place_ = false;
}

bool NavDeliveryController::validate_and_plan(const robot_core::OccupancyGrid& grid,
                                              const robot_core::Pose2D& current_pose,
                                              const robot_core::Pose2D& goal,
                                              bool align_final_heading,
                                              const char** out_err) {
    int32_t gx = 0, gy = 0;
    if (!grid.world_to_grid(goal.x, goal.y, gx, gy)) {
        if (out_err) *out_err = "Destination is outside map bounds";
        return false;
    }
    if (grid.is_unknown(gx, gy)) {
        if (out_err) *out_err = "Stopping point is unknown (map the area first)";
        return false;
    }
    if (grid.is_occupied(gx, gy)) {
        if (out_err) *out_err = "Stopping point is occupied by an obstacle";
        return false;
    }
    const float infl = robot_config::ROBOT_RADIUS_M + robot_config::OBSTACLE_INFLATION_MARGIN;
    if (!grid.is_cell_navigable(gx, gy, infl, true)) {
        if (out_err) *out_err = "Stopping point lacks safe robot clearance";
        return false;
    }

    robot_core::PathResult planned = planner_.plan_astar_smoothed(grid, current_pose, goal);
    if (!planned.found) {
        if (out_err) *out_err = "No safe path exists to destination";
        return false;
    }
    path_ = std::move(planned);
    goal_pose_ = goal;
    align_final_heading_ = align_final_heading;
    pos_reached_ = false;
    wp_idx_ = 0;
    turning_in_place_ = false;
    if (path_.waypoints.size() >= 2) {
        const size_t ref_i = std::min<size_t>(3, path_.waypoints.size() - 1);
        const float desired = std::atan2(path_.waypoints[ref_i].y - current_pose.y,
                                         path_.waypoints[ref_i].x - current_pose.x);
        const float err = std::fabs(robot_core::Odometry::normalize_angle(desired - current_pose.heading));
        turning_in_place_ = (err > 0.70f);
    }
    target_heading_rad_ = current_pose.heading;
    if (out_err) *out_err = "ok";
    return true;
}

bool NavDeliveryController::plan_to(const robot_core::OccupancyGrid& grid,
                                    const robot_core::Pose2D& current_pose,
                                    const robot_core::Pose2D& goal,
                                    bool align_final_heading) {
    return validate_and_plan(grid, current_pose, goal, align_final_heading, nullptr);
}

void NavDeliveryController::set_path(const robot_core::PathResult& path) {
    path_ = path;
    goal_pose_ = path.waypoints.empty() ? robot_core::Pose2D() : path.waypoints.back();
    align_final_heading_ = false;
    pos_reached_ = false;
    wp_idx_ = 0;
    turning_in_place_ = false;
    target_heading_rad_ = goal_pose_.heading;
}

bool NavDeliveryController::is_remaining_path_safe(const robot_core::OccupancyGrid& grid) const {
    return planner_.is_path_safe(grid, path_, wp_idx_);
}

bool NavDeliveryController::compute_velocity(const robot_core::Pose2D& current_pose,
                                             float& out_v_mps,
                                             float& out_omega_rps,
                                             bool& out_arrived) {
    out_v_mps = 0.0f;
    out_omega_rps = 0.0f;
    out_arrived = false;
    if (!path_.found || path_.waypoints.empty()) return false;

    constexpr float kPassedTol = 0.08f;     // waypoint counts as passed inside this radius
    constexpr float kGoalTol = 0.10f;       // final position tolerance
    constexpr float kLookahead = 0.25f;     // lookahead distance

    const auto& final_wp = path_.waypoints.back();
    const float dist_to_goal = std::hypot(final_wp.x - current_pose.x, final_wp.y - current_pose.y);

    if (!pos_reached_) {
        while (wp_idx_ + 1 < path_.waypoints.size()) {
            const auto& wp = path_.waypoints[wp_idx_];
            if (std::hypot(wp.x - current_pose.x, wp.y - current_pose.y) <= kPassedTol) ++wp_idx_;
            else break;
        }
        if (dist_to_goal <= kGoalTol) {
            pos_reached_ = true;
        }
    }

    if (pos_reached_) {
        if (!align_final_heading_) {
            out_arrived = true;
            clear_path();
            return true;
        }
        target_heading_rad_ = goal_pose_.heading;
        const float h_err = robot_core::Odometry::normalize_angle(goal_pose_.heading - current_pose.heading);
        if (std::fabs(h_err) <= robot_config::TURN_TOLERANCE_RAD) {
            out_arrived = true;
            clear_path();
            return true;
        }
        out_v_mps = 0.0f;
        float spin = std::max(-1.35f, std::min(1.35f, h_err * 1.8f));
        if (std::fabs(spin) < 0.80f) spin = (h_err >= 0.0f) ? 0.80f : -0.80f;
        out_omega_rps = spin;
        return true;
    }

    size_t tgt = wp_idx_;
    while (tgt + 1 < path_.waypoints.size()) {
        const auto& wp = path_.waypoints[tgt];
        if (std::hypot(wp.x - current_pose.x, wp.y - current_pose.y) >= kLookahead) break;
        ++tgt;
    }
    const auto& target = path_.waypoints[tgt];
    const float desired = std::atan2(target.y - current_pose.y, target.x - current_pose.x);
    target_heading_rad_ = desired;
    const float err = robot_core::Odometry::normalize_angle(desired - current_pose.heading);
    const float abs_err = std::fabs(err);

    // Hysteresis: pivot only for large heading errors, stop pivoting before zero error.
    if (turning_in_place_) {
        if (abs_err < 0.28f) turning_in_place_ = false;
    } else if (abs_err > 1.00f) {
        turning_in_place_ = true;
    }

    if (turning_in_place_) {
        out_v_mps = 0.0f;
        float spin = std::max(-1.45f, std::min(1.45f, err * 1.8f));
        if (std::fabs(spin) < 0.80f) spin = (err >= 0.0f) ? 0.80f : -0.80f;
        out_omega_rps = spin;
    } else {
        out_omega_rps = std::max(-1.05f, std::min(1.05f, err * 1.8f));
        const float turn_slow = 1.0f - 0.6f * std::min(1.0f, abs_err / 1.0f);
        const float goal_slow = (dist_to_goal < 0.25f) ? std::max(0.45f, dist_to_goal / 0.25f) : 1.0f;
        const float raw_v = max_speed_mps_ * turn_slow * goal_slow;
        out_v_mps = std::min(max_speed_mps_, std::max(std::min(0.08f, max_speed_mps_), raw_v));
    }
    return true;
}

} // namespace robot_fw
