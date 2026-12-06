#include "explorer.h"
#include <cmath>
#include "../config.h"

namespace robot_fw {

void ExplorerController::reset() {
    robot_core::PlannerConfig cfg;
    cfg.inflation_radius_m = robot_config::ROBOT_RADIUS_M + robot_config::OBSTACLE_INFLATION_MARGIN;
    planner_ = robot_core::Planner(cfg);
    blacklist_.clear();
    failures_ = 0;
    complete_ = false;
    last_inflation_m_ = cfg.inflation_radius_m;
}

bool ExplorerController::select_next_frontier(const robot_core::OccupancyGrid& grid,
                                              const robot_core::Pose2D& pose,
                                              robot_core::FrontierTarget& out_target) {
    // Prefer comfortable margin first, then tighter margin, but NEVER below ROBOT_RADIUS_M.
    const float radii[3] = {robot_config::ROBOT_RADIUS_M + 0.06f,
                            robot_config::ROBOT_RADIUS_M + 0.03f,
                            robot_config::ROBOT_RADIUS_M};
    for (int ri = 0; ri < 3; ++ri) {
        robot_core::PlannerConfig cfg;
        cfg.inflation_radius_m = radii[ri];
        planner_ = robot_core::Planner(cfg);
        last_inflation_m_ = radii[ri];
        const auto targets = planner_.find_frontiers(grid, pose, blacklist_);
        if (targets.empty()) continue;
        complete_ = false;
        // Prefer targets >= 0.25 m away to avoid micro-steps when a better frontier exists,
        // otherwise take the highest-utility reachable frontier.
        for (const auto& t : targets) {
            if (t.path.total_cost_m >= 0.25f) {
                out_target = t;
                return true;
            }
        }
        out_target = targets.front();
        return true;
    }
    complete_ = true;
    return false;
}

void ExplorerController::mark_current_failed(const robot_core::OccupancyGrid& grid, const robot_core::Pose2D& goal) {
    ++failures_;
    int32_t gx = 0, gy = 0;
    if (!grid.world_to_grid(goal.x, goal.y, gx, gy)) return;

    constexpr int32_t kTolCells = 4; // ~0.20 m spatial tolerance
    for (auto& b : blacklist_) {
        if (std::abs(b.gx - gx) <= kTolCells && std::abs(b.gy - gy) <= kTolCells) {
            if (b.fail_count < 10) ++b.fail_count;
            return;
        }
    }
    blacklist_.push_back({gx, gy, 1});
}

bool ExplorerController::is_path_safe(const robot_core::OccupancyGrid& grid,
                                      const robot_core::PathResult& path,
                                      size_t from_wp_idx) const {
    return planner_.is_path_safe(grid, path, from_wp_idx);
}

bool ExplorerController::has_unknown_rear_cells(const robot_core::OccupancyGrid& grid,
                                                const robot_core::Pose2D& pose) {
    const float rear_h = pose.heading + 3.14159265f;
    const float offsets[3] = {-0.6f, 0.0f, 0.6f};
    int unknown_count = 0;
    for (float off : offsets) {
        for (float d = 0.25f; d <= 0.65f; d += 0.15f) {
            const float wx = pose.x + d * std::cos(rear_h + off);
            const float wy = pose.y + d * std::sin(rear_h + off);
            int32_t gx = 0, gy = 0;
            if (grid.world_to_grid(wx, wy, gx, gy) && grid.is_unknown(gx, gy)) {
                ++unknown_count;
            }
        }
    }
    return unknown_count >= 3;
}

} // namespace robot_fw
