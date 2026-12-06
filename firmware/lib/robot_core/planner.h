#pragma once

#include "grid.h"
#include "odometry.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace robot_core {

struct PlannerConfig {
    float inflation_radius_m = 0.19f; // robot_radius (0.14) + margin (0.05)
    float cluster_size_weight = 0.15f;
    float turn_effort_weight = 0.25f;
    float clearance_weight = 0.40f;
    float failure_penalty_weight = 1.50f;
    int32_t blacklist_radius_cells = 4; // ~0.20 m at 5 cm/cell
    uint8_t blacklist_retry_limit = 2;
    int32_t max_expansions = 10000;
};

struct BlacklistEntry {
    int32_t gx = 0;
    int32_t gy = 0;
    uint8_t fail_count = 1;
};

struct PathResult {
    bool found = false;
    std::vector<Pose2D> waypoints;
    float total_cost_m = 0.0f;
};

struct FrontierTarget {
    Pose2D goal;
    int32_t cluster_size = 0;
    int32_t expected_unexplored = 0;
    float clearance_m = 0.0f;
    float turn_effort_rad = 0.0f;
    float score = 0.0f;
    PathResult path;
};

class Planner {
public:
    explicit Planner(const PlannerConfig& cfg = PlannerConfig());

    // Plan path with A*: obstacles inflated, unknown cells treated as blocked.
    PathResult plan_astar(const OccupancyGrid& grid, const Pose2D& start, const Pose2D& goal) const;
    // Plan path with A* and shorten redundant collinear waypoints using clearance-checked line of sight.
    PathResult plan_astar_smoothed(const OccupancyGrid& grid, const Pose2D& start, const Pose2D& goal) const;
    bool is_segment_safe(const OccupancyGrid& grid, const Pose2D& a, const Pose2D& b) const;

    // Verify all remaining waypoints in an existing path are still navigable and safe.
    bool is_path_safe(const OccupancyGrid& grid, const PathResult& path, size_t from_wp_idx = 0) const;

    // Compute approximate distance from (gx, gy) to nearest occupied cell (capped at max_search_m).
    float cell_clearance_m(const OccupancyGrid& grid, int32_t gx, int32_t gy, float max_search_m = 0.60f) const;

    // Find and score reachable frontier clusters; skips blacklisted cells.
    std::vector<FrontierTarget> find_frontiers(const OccupancyGrid& grid,
                                               const Pose2D& robot_pose,
                                               const std::vector<CellCoord>& blacklist = {}) const;

    std::vector<FrontierTarget> find_frontiers(const OccupancyGrid& grid,
                                               const Pose2D& robot_pose,
                                               const std::vector<BlacklistEntry>& blacklist) const;

private:
    PlannerConfig cfg_;
};

} // namespace robot_core
