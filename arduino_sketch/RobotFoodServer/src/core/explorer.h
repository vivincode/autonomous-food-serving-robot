#pragma once

#include "../planner.h"
#include <cstddef>
#include <vector>

namespace robot_fw {

class ExplorerController {
public:
    void reset();
    bool select_next_frontier(const robot_core::OccupancyGrid& grid,
                              const robot_core::Pose2D& pose,
                              robot_core::FrontierTarget& out_target);
    void mark_current_failed(const robot_core::OccupancyGrid& grid, const robot_core::Pose2D& goal);

    bool is_path_safe(const robot_core::OccupancyGrid& grid,
                      const robot_core::PathResult& path,
                      size_t from_wp_idx = 0) const;

    // True only if cells behind the robot (within ~0.6 m) are still UNKNOWN,
    // justifying a stationary rear-hemisphere scan rather than arbitrary rotation.
    static bool has_unknown_rear_cells(const robot_core::OccupancyGrid& grid,
                                       const robot_core::Pose2D& pose);

    bool exploration_complete() const { return complete_; }
    float last_inflation_m() const { return last_inflation_m_; }
    uint32_t failure_count() const { return failures_; }

private:
    robot_core::Planner planner_;
    std::vector<robot_core::BlacklistEntry> blacklist_;
    uint32_t failures_ = 0;
    bool complete_ = false;
    float last_inflation_m_ = 0.0f;
};

} // namespace robot_fw
