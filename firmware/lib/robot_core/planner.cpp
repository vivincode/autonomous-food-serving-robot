#include "planner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace robot_core {

namespace {
struct PQNode {
    int32_t idx = 0;
    float f = 0.0f;
    bool operator>(const PQNode& other) const { return f > other.f; }
};

uint8_t nearby_fail_count(int32_t gx,
                          int32_t gy,
                          int32_t radius_cells,
                          const std::vector<BlacklistEntry>& blacklist) {
    uint8_t max_fails = 0;
    for (const auto& b : blacklist) {
        if (std::abs(b.gx - gx) <= radius_cells && std::abs(b.gy - gy) <= radius_cells) {
            if (b.fail_count > max_fails) max_fails = b.fail_count;
        }
    }
    return max_fails;
}
} // namespace

Planner::Planner(const PlannerConfig& cfg) : cfg_(cfg) {}

PathResult Planner::plan_astar(const OccupancyGrid& grid, const Pose2D& start, const Pose2D& goal) const {
    PathResult result;
    int32_t sx = 0, sy = 0, gx = 0, gy = 0;
    if (!grid.world_to_grid(start.x, start.y, sx, sy)) return result;
    if (!grid.world_to_grid(goal.x, goal.y, gx, gy)) return result;

    if (!grid.is_cell_navigable(gx, gy, cfg_.inflation_radius_m, true)) {
        return result;
    }
    if (!grid.is_cell_navigable(sx, sy, cfg_.inflation_radius_m, true)) {
        // Allow starting if start cell itself is free even if near margin, unless occupied/unknown.
        if (grid.is_occupied(sx, sy) || grid.is_unknown(sx, sy)) return result;
    }

    const int32_t w = grid.width_cells();
    const int32_t h = grid.height_cells();
    const int32_t n = w * h;
    const float inf = std::numeric_limits<float>::infinity();

    std::vector<float> g_score(static_cast<size_t>(n), inf);
    std::vector<int32_t> parent(static_cast<size_t>(n), -1);
    std::vector<uint8_t> closed(static_cast<size_t>(n), 0);

    const int32_t start_idx = sy * w + sx;
    const int32_t goal_idx = gy * w + gx;
    const float res = grid.config().resolution_m;

    auto heuristic = [&](int32_t cx, int32_t cy) -> float {
        const float dx = static_cast<float>(gx - cx);
        const float dy = static_cast<float>(gy - cy);
        return std::sqrt(dx * dx + dy * dy) * res;
    };

    std::priority_queue<PQNode, std::vector<PQNode>, std::greater<PQNode>> open;
    g_score[static_cast<size_t>(start_idx)] = 0.0f;
    open.push({start_idx, heuristic(sx, sy)});

    const int32_t dx8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int32_t dy8[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const float cost8[8] = {1.0f, 1.0f, 1.0f, 1.0f, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};

    int32_t expansions = 0;
    while (!open.empty() && expansions < cfg_.max_expansions) {
        const PQNode cur = open.top();
        open.pop();
        if (closed[static_cast<size_t>(cur.idx)]) continue;
        closed[static_cast<size_t>(cur.idx)] = 1;

        if (cur.idx == goal_idx) {
            std::vector<Pose2D> rev;
            int32_t trace = goal_idx;
            while (trace != -1) {
                const int32_t tx = trace % w;
                const int32_t ty = trace / w;
                float wx = 0.0f, wy = 0.0f;
                grid.grid_to_world(tx, ty, wx, wy);
                rev.push_back({wx, wy, 0.0f});
                trace = parent[static_cast<size_t>(trace)];
            }
            std::reverse(rev.begin(), rev.end());
            result.found = true;
            result.waypoints = std::move(rev);
            result.total_cost_m = g_score[static_cast<size_t>(goal_idx)];
            return result;
        }

        ++expansions;
        const int32_t cx = cur.idx % w;
        const int32_t cy = cur.idx / w;

        for (int k = 0; k < 8; ++k) {
            const int32_t nx = cx + dx8[k];
            const int32_t ny = cy + dy8[k];
            if (!grid.in_bounds(nx, ny)) continue;
            const int32_t nidx = ny * w + nx;
            if (closed[static_cast<size_t>(nidx)]) continue;
            if (!grid.is_cell_navigable(nx, ny, cfg_.inflation_radius_m, true)) continue;

            // Guard diagonal moves against corner-cutting.
            if (k >= 4) {
                if (!grid.is_cell_navigable(cx + dx8[k], cy, cfg_.inflation_radius_m, true) ||
                    !grid.is_cell_navigable(cx, cy + dy8[k], cfg_.inflation_radius_m, true)) {
                    continue;
                }
            }

            const float tentative_g = g_score[static_cast<size_t>(cur.idx)] + cost8[k] * res;
            if (tentative_g < g_score[static_cast<size_t>(nidx)]) {
                g_score[static_cast<size_t>(nidx)] = tentative_g;
                parent[static_cast<size_t>(nidx)] = cur.idx;
                open.push({nidx, tentative_g + heuristic(nx, ny)});
            }
        }
    }

    return result;
}

bool Planner::is_path_safe(const OccupancyGrid& grid, const PathResult& path, size_t from_wp_idx) const {
    if (!path.found || path.waypoints.empty()) return false;
    const size_t start_i = std::min(from_wp_idx, path.waypoints.size() - 1);
    for (size_t i = start_i; i < path.waypoints.size(); ++i) {
        int32_t gx = 0, gy = 0;
        if (!grid.world_to_grid(path.waypoints[i].x, path.waypoints[i].y, gx, gy)) {
            return false;
        }
        // Allow the immediate current cell if robot is already standing on free margin,
        // otherwise require full inflated navigability.
        if (i == start_i) {
            if (grid.is_occupied(gx, gy) || grid.is_unknown(gx, gy)) return false;
        } else {
            if (!grid.is_cell_navigable(gx, gy, cfg_.inflation_radius_m, true)) return false;
        }
    }
    return true;
}

bool Planner::is_segment_safe(const OccupancyGrid& grid, const Pose2D& a, const Pose2D& b) const {
    const float dist = std::hypot(b.x - a.x, b.y - a.y);
    const int steps = std::max(2, static_cast<int>(std::ceil(dist / 0.02f)));
    for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(steps);
        const float x = a.x + (b.x - a.x) * t;
        const float y = a.y + (b.y - a.y) * t;
        int32_t gx = 0, gy = 0;
        if (!grid.world_to_grid(x, y, gx, gy)) return false;
        if (!grid.is_cell_navigable(gx, gy, cfg_.inflation_radius_m, true)) return false;
    }
    return true;
}

PathResult Planner::plan_astar_smoothed(const OccupancyGrid& grid, const Pose2D& start, const Pose2D& goal) const {
    PathResult raw = plan_astar(grid, start, goal);
    if (!raw.found || raw.waypoints.size() <= 2) return raw;

    std::vector<Pose2D> smooth;
    smooth.push_back(raw.waypoints.front());
    size_t anchor = 0;
    while (anchor + 1 < raw.waypoints.size()) {
        size_t farthest = anchor + 1;
        for (size_t cand = raw.waypoints.size() - 1; cand > anchor + 1; --cand) {
            if (is_segment_safe(grid, raw.waypoints[anchor], raw.waypoints[cand])) {
                farthest = cand;
                break;
            }
        }
        smooth.push_back(raw.waypoints[farthest]);
        anchor = farthest;
    }
    raw.waypoints = std::move(smooth);
    float total_dist = 0.0f;
    for (size_t i = 1; i < raw.waypoints.size(); ++i) {
        total_dist += std::hypot(raw.waypoints[i].x - raw.waypoints[i - 1].x,
                                 raw.waypoints[i].y - raw.waypoints[i - 1].y);
    }
    raw.total_cost_m = total_dist;
    return raw;
}

float Planner::cell_clearance_m(const OccupancyGrid& grid, int32_t gx, int32_t gy, float max_search_m) const {
    const float res = grid.config().resolution_m;
    const int32_t r_cells = std::max<int32_t>(1, static_cast<int32_t>(std::ceil(max_search_m / res)));
    int32_t best_sq = r_cells * r_cells + 1;
    for (int32_t dy = -r_cells; dy <= r_cells; ++dy) {
        for (int32_t dx = -r_cells; dx <= r_cells; ++dx) {
            const int32_t dsq = dx * dx + dy * dy;
            if (dsq >= best_sq) continue;
            const int32_t nx = gx + dx;
            const int32_t ny = gy + dy;
            if (!grid.in_bounds(nx, ny) || grid.is_occupied(nx, ny)) {
                best_sq = dsq;
            }
        }
    }
    const float dist = std::sqrt(static_cast<float>(best_sq)) * res;
    return std::min(dist, max_search_m);
}

std::vector<FrontierTarget> Planner::find_frontiers(const OccupancyGrid& grid,
                                                    const Pose2D& robot_pose,
                                                    const std::vector<CellCoord>& blacklist) const {
    std::vector<BlacklistEntry> entries;
    entries.reserve(blacklist.size());
    for (const auto& c : blacklist) {
        entries.push_back({c.gx, c.gy, cfg_.blacklist_retry_limit});
    }
    return find_frontiers(grid, robot_pose, entries);
}

std::vector<FrontierTarget> Planner::find_frontiers(const OccupancyGrid& grid,
                                                    const Pose2D& robot_pose,
                                                    const std::vector<BlacklistEntry>& blacklist) const {
    const int32_t w = grid.width_cells();
    const int32_t h = grid.height_cells();
    const int32_t n = w * h;
    std::vector<uint8_t> is_frontier(static_cast<size_t>(n), 0);
    std::vector<uint8_t> visited(static_cast<size_t>(n), 0);

    const int32_t dx4[4] = {1, -1, 0, 0};
    const int32_t dy4[4] = {0, 0, 1, -1};

    for (int32_t gy = 0; gy < h; ++gy) {
        for (int32_t gx = 0; gx < w; ++gx) {
            if (!grid.is_free(gx, gy)) continue;
            for (int k = 0; k < 4; ++k) {
                const int32_t nx = gx + dx4[k];
                const int32_t ny = gy + dy4[k];
                if (grid.in_bounds(nx, ny) && grid.is_unknown(nx, ny)) {
                    is_frontier[static_cast<size_t>(gy * w + gx)] = 1;
                    break;
                }
            }
        }
    }

    std::vector<FrontierTarget> targets;
    for (int32_t gy = 0; gy < h; ++gy) {
        for (int32_t gx = 0; gx < w; ++gx) {
            const int32_t start_idx = gy * w + gx;
            if (!is_frontier[static_cast<size_t>(start_idx)] || visited[static_cast<size_t>(start_idx)]) continue;

            std::vector<CellCoord> cluster;
            std::vector<CellCoord> queue_cells;
            queue_cells.push_back({gx, gy});
            visited[static_cast<size_t>(start_idx)] = 1;

            for (size_t qi = 0; qi < queue_cells.size(); ++qi) {
                const CellCoord c = queue_cells[qi];
                cluster.push_back(c);
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        const int32_t nx = c.gx + dx;
                        const int32_t ny = c.gy + dy;
                        if (!grid.in_bounds(nx, ny)) continue;
                        const int32_t nidx = ny * w + nx;
                        if (is_frontier[static_cast<size_t>(nidx)] && !visited[static_cast<size_t>(nidx)]) {
                            visited[static_cast<size_t>(nidx)] = 1;
                            queue_cells.push_back({nx, ny});
                        }
                    }
                }
            }

            if (cluster.size() < 2) continue;

            double sum_x = 0.0, sum_y = 0.0;
            for (const auto& c : cluster) {
                sum_x += c.gx;
                sum_y += c.gy;
            }
            const int32_t cgx = static_cast<int32_t>(std::lround(sum_x / cluster.size()));
            const int32_t cgy = static_cast<int32_t>(std::lround(sum_y / cluster.size()));

            // Rank navigable, non-exhausted-blacklist cells in cluster by closeness to centroid.
            struct Cand {
                CellCoord cell;
                int32_t dsq;
                uint8_t fails;
            };
            std::vector<Cand> cands;
            cands.reserve(cluster.size());
            for (const auto& c : cluster) {
                if (!grid.is_cell_navigable(c.gx, c.gy, cfg_.inflation_radius_m, true)) continue;
                const uint8_t fails = nearby_fail_count(c.gx, c.gy, cfg_.blacklist_radius_cells, blacklist);
                if (fails >= cfg_.blacklist_retry_limit) continue;
                const int32_t dsq = (c.gx - cgx) * (c.gx - cgx) + (c.gy - cgy) * (c.gy - cgy);
                cands.push_back({c, dsq, fails});
            }
            if (cands.empty()) continue;

            std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) {
                if (a.fails != b.fails) return a.fails < b.fails;
                return a.dsq < b.dsq;
            });

            // Try up to 4 top candidates in this cluster in case centroid is behind an obstacle.
            const size_t max_tries = std::min<size_t>(4, cands.size());
            for (size_t ti = 0; ti < max_tries; ++ti) {
                const CellCoord chosen = cands[ti].cell;
                float wx = 0.0f, wy = 0.0f;
                grid.grid_to_world(chosen.gx, chosen.gy, wx, wy);
                const Pose2D goal_pose{wx, wy, 0.0f};
                PathResult path = plan_astar(grid, robot_pose, goal_pose);
                if (!path.found) continue;

                // Estimate expected unexplored area in a 7x7 window around the target.
                int32_t unknown_near = 0;
                for (int32_t dy = -3; dy <= 3; ++dy) {
                    for (int32_t dx = -3; dx <= 3; ++dx) {
                        const int32_t ux = chosen.gx + dx;
                        const int32_t uy = chosen.gy + dy;
                        if (grid.in_bounds(ux, uy) && grid.is_unknown(ux, uy)) {
                            ++unknown_near;
                        }
                    }
                }

                float turn_effort = 0.0f;
                if (path.waypoints.size() >= 2) {
                    const size_t ref_idx = std::min<size_t>(3, path.waypoints.size() - 1);
                    const float target_h = std::atan2(path.waypoints[ref_idx].y - robot_pose.y,
                                                      path.waypoints[ref_idx].x - robot_pose.x);
                    turn_effort = std::fabs(Odometry::normalize_angle(target_h - robot_pose.heading));
                }

                const float clearance = cell_clearance_m(grid, chosen.gx, chosen.gy, 0.60f);
                const float fail_pen = static_cast<float>(cands[ti].fails) * cfg_.failure_penalty_weight;
                const float info_gain = static_cast<float>(cluster.size()) + 0.25f * static_cast<float>(unknown_near);

                FrontierTarget t;
                t.goal = goal_pose;
                t.cluster_size = static_cast<int32_t>(cluster.size());
                t.expected_unexplored = static_cast<int32_t>(cluster.size()) + unknown_near;
                t.clearance_m = clearance;
                t.turn_effort_rad = turn_effort;
                t.score = path.total_cost_m +
                          cfg_.turn_effort_weight * turn_effort +
                          fail_pen -
                          cfg_.cluster_size_weight * info_gain -
                          cfg_.clearance_weight * clearance;
                t.path = std::move(path);
                targets.push_back(std::move(t));
                break;
            }
        }
    }

    std::sort(targets.begin(), targets.end(), [](const FrontierTarget& a, const FrontierTarget& b) {
        return a.score < b.score;
    });
    return targets;
}

} // namespace robot_core
