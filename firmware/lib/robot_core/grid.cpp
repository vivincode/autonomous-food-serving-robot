#include "grid.h"

#include <algorithm>
#include <cmath>

namespace robot_core {

namespace {
int8_t clamp_i8(int32_t v, int8_t lo, int8_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return static_cast<int8_t>(v);
}
} // namespace

OccupancyGrid::OccupancyGrid(const GridConfig& cfg) {
    reset(cfg);
}

void OccupancyGrid::reset(const GridConfig& cfg) {
    cfg_ = cfg;
    if (cfg_.resolution_m <= 0.001f) {
        cfg_.resolution_m = 0.05f;
    }
    width_cells_ = std::max<int32_t>(1, static_cast<int32_t>(std::lround(cfg_.width_m / cfg_.resolution_m)));
    height_cells_ = std::max<int32_t>(1, static_cast<int32_t>(std::lround(cfg_.height_m / cfg_.resolution_m)));
    const size_t n = static_cast<size_t>(width_cells_) * static_cast<size_t>(height_cells_);
    cells_.assign(n, 0);
    dirty_flags_.assign(n, 0);
    dirty_list_.clear();
    dynamic_limit_reached_ = false;
    full_sync_needed_ = true;
}

void OccupancyGrid::clear() {
    std::fill(cells_.begin(), cells_.end(), static_cast<int8_t>(0));
    std::fill(dirty_flags_.begin(), dirty_flags_.end(), static_cast<uint8_t>(0));
    dirty_list_.clear();
    dynamic_limit_reached_ = false;
    full_sync_needed_ = true;
}

bool OccupancyGrid::world_to_grid(float wx, float wy, int32_t& gx, int32_t& gy) const {
    const float fx = (wx - cfg_.origin_x_m) / cfg_.resolution_m;
    const float fy = (wy - cfg_.origin_y_m) / cfg_.resolution_m;
    gx = static_cast<int32_t>(std::floor(fx));
    gy = static_cast<int32_t>(std::floor(fy));
    return in_bounds(gx, gy);
}

void OccupancyGrid::grid_to_world(int32_t gx, int32_t gy, float& wx, float& wy) const {
    wx = cfg_.origin_x_m + (static_cast<float>(gx) + 0.5f) * cfg_.resolution_m;
    wy = cfg_.origin_y_m + (static_cast<float>(gy) + 0.5f) * cfg_.resolution_m;
}

bool OccupancyGrid::in_bounds(int32_t gx, int32_t gy) const {
    return gx >= 0 && gy >= 0 && gx < width_cells_ && gy < height_cells_;
}

int8_t OccupancyGrid::get_cell(int32_t gx, int32_t gy) const {
    if (!in_bounds(gx, gy)) return 0;
    return cells_[static_cast<size_t>(index_of(gx, gy))];
}

void OccupancyGrid::set_cell(int32_t gx, int32_t gy, int8_t val) {
    if (!in_bounds(gx, gy)) return;
    const size_t idx = static_cast<size_t>(index_of(gx, gy));
    const int8_t clamped = clamp_i8(val, cfg_.log_odds_min, cfg_.log_odds_max);
    if (cells_[idx] != clamped) {
        cells_[idx] = clamped;
        if (!dirty_flags_[idx]) {
            dirty_flags_[idx] = 1;
            dirty_list_.push_back({gx, gy});
        }
    }
}

bool OccupancyGrid::is_unknown(int32_t gx, int32_t gy) const {
    const int8_t v = get_cell(gx, gy);
    return v > cfg_.free_threshold && v < cfg_.occ_threshold;
}

bool OccupancyGrid::is_free(int32_t gx, int32_t gy) const {
    if (!in_bounds(gx, gy)) return false;
    return get_cell(gx, gy) <= cfg_.free_threshold;
}

bool OccupancyGrid::is_occupied(int32_t gx, int32_t gy) const {
    if (!in_bounds(gx, gy)) return false;
    return get_cell(gx, gy) >= cfg_.occ_threshold;
}

bool OccupancyGrid::is_empty() const {
    for (int8_t v : cells_) {
        if (v != 0) return false;
    }
    return true;
}

bool OccupancyGrid::is_cell_navigable(int32_t gx, int32_t gy, float inflation_radius_m, bool unknown_blocked) const {
    if (!in_bounds(gx, gy)) return false;
    if (unknown_blocked && is_unknown(gx, gy)) return false;
    if (is_occupied(gx, gy)) return false;

    const int32_t r_cells = static_cast<int32_t>(std::ceil(inflation_radius_m / cfg_.resolution_m));
    const float r_sq = (inflation_radius_m / cfg_.resolution_m) * (inflation_radius_m / cfg_.resolution_m);
    for (int32_t dy = -r_cells; dy <= r_cells; ++dy) {
        for (int32_t dx = -r_cells; dx <= r_cells; ++dx) {
            if (static_cast<float>(dx * dx + dy * dy) > r_sq) continue;
            const int32_t nx = gx + dx;
            const int32_t ny = gy + dy;
            if (!in_bounds(nx, ny)) return false;
            if (is_occupied(nx, ny)) return false;
        }
    }
    return true;
}

void OccupancyGrid::apply_delta(int32_t gx, int32_t gy, int8_t delta) {
    if (!in_bounds(gx, gy)) return;
    const size_t idx = static_cast<size_t>(index_of(gx, gy));
    const int32_t next = static_cast<int32_t>(cells_[idx]) + static_cast<int32_t>(delta);
    const int8_t clamped = clamp_i8(next, cfg_.log_odds_min, cfg_.log_odds_max);
    if (cells_[idx] != clamped) {
        cells_[idx] = clamped;
        if (!dirty_flags_[idx]) {
            dirty_flags_[idx] = 1;
            dirty_list_.push_back({gx, gy});
        }
    }
}

bool OccupancyGrid::expand_to_include(float wx, float wy) {
    if (cfg_.map_type != MapType::DYNAMIC) return false;
    int32_t gx = 0, gy = 0;
    if (world_to_grid(wx, wy, gx, gy)) return true;

    const int32_t step_cells = std::max<int32_t>(1, static_cast<int32_t>(std::lround(cfg_.dynamic_growth_step_m / cfg_.resolution_m)));
    const int32_t max_w_cells = std::max<int32_t>(width_cells_, static_cast<int32_t>(std::lround(cfg_.dynamic_max_width_m / cfg_.resolution_m)));
    const int32_t max_h_cells = std::max<int32_t>(height_cells_, static_cast<int32_t>(std::lround(cfg_.dynamic_max_height_m / cfg_.resolution_m)));

    int32_t add_left = (gx < 0) ? step_cells : 0;
    int32_t add_right = (gx >= width_cells_) ? step_cells : 0;
    int32_t add_bottom = (gy < 0) ? step_cells : 0;
    int32_t add_top = (gy >= height_cells_) ? step_cells : 0;

    if (width_cells_ + add_left + add_right > max_w_cells ||
        height_cells_ + add_bottom + add_top > max_h_cells) {
        dynamic_limit_reached_ = true;
        return false;
    }

    const int32_t new_w = width_cells_ + add_left + add_right;
    const int32_t new_h = height_cells_ + add_bottom + add_top;
    std::vector<int8_t> new_cells(static_cast<size_t>(new_w) * static_cast<size_t>(new_h), 0);

    for (int32_t y = 0; y < height_cells_; ++y) {
        for (int32_t x = 0; x < width_cells_; ++x) {
            new_cells[static_cast<size_t>((y + add_bottom) * new_w + (x + add_left))] =
                cells_[static_cast<size_t>(y * width_cells_ + x)];
        }
    }

    cfg_.origin_x_m -= static_cast<float>(add_left) * cfg_.resolution_m;
    cfg_.origin_y_m -= static_cast<float>(add_bottom) * cfg_.resolution_m;
    width_cells_ = new_w;
    height_cells_ = new_h;
    cfg_.width_m = static_cast<float>(new_w) * cfg_.resolution_m;
    cfg_.height_m = static_cast<float>(new_h) * cfg_.resolution_m;
    cells_ = std::move(new_cells);
    dirty_flags_.assign(cells_.size(), 0);
    dirty_list_.clear();
    full_sync_needed_ = true;
    return true;
}

void OccupancyGrid::update_ray(float sx, float sy, float angle_rad, float distance_m, bool valid_echo) {
    if (distance_m <= 0.03f) return;
    const float max_dist = std::min(distance_m, cfg_.max_trusted_range_m);

    // Only accepted readings within max_trusted_range_m can expand a Dynamic map.
    if (valid_echo && distance_m <= cfg_.max_trusted_range_m && cfg_.map_type == MapType::DYNAMIC) {
        const float ex = sx + distance_m * std::cos(angle_rad);
        const float ey = sy + distance_m * std::sin(angle_rad);
        expand_to_include(ex, ey);
    }

    const float step = cfg_.resolution_m * 0.5f;
    const float free_limit = valid_echo ? std::max(0.0f, max_dist - cfg_.resolution_m * 0.85f) : max_dist;
    const int8_t center_free_delta = valid_echo
        ? cfg_.log_odds_free_delta
        : static_cast<int8_t>(std::min<int>(-1, cfg_.log_odds_free_delta / 2));
    const int8_t side_free_delta = static_cast<int8_t>(std::min<int>(-1, center_free_delta / 2));

    std::vector<int32_t> visited_idx;
    visited_idx.reserve(64);
    auto was_visited = [&](int32_t idx) -> bool {
        for (int32_t v : visited_idx) {
            if (v == idx) return true;
        }
        return false;
    };

    // Pass 1: center axis free cells (strongest evidence; clears moved obstacles on confirmed OK rays).
    {
        const float ca = std::cos(angle_rad);
        const float sa = std::sin(angle_rad);
        for (float d = 0.0f; d < free_limit; d += step) {
            int32_t gx = 0, gy = 0;
            if (world_to_grid(sx + d * ca, sy + d * sa, gx, gy)) {
                const int32_t idx = index_of(gx, gy);
                if (!was_visited(idx)) {
                    visited_idx.push_back(idx);
                    // Out-of-range rays must not erase occupied obstacles.
                    if (!valid_echo && cells_[static_cast<size_t>(idx)] >= cfg_.occ_threshold) {
                        continue;
                    }
                    apply_delta(gx, gy, center_free_delta);
                }
            }
        }
    }

    // Pass 2: cone-edge free cells (gentle delta, never erases already-occupied cells).
    const float side_offsets[2] = {-cfg_.beam_half_width_rad * 0.75f, cfg_.beam_half_width_rad * 0.75f};
    for (int b = 0; b < 2; ++b) {
        const float ang = angle_rad + side_offsets[b];
        const float ca = std::cos(ang);
        const float sa = std::sin(ang);
        for (float d = 0.0f; d < free_limit; d += step) {
            int32_t gx = 0, gy = 0;
            if (world_to_grid(sx + d * ca, sy + d * sa, gx, gy)) {
                const int32_t idx = index_of(gx, gy);
                if (!was_visited(idx)) {
                    visited_idx.push_back(idx);
                    if (cells_[static_cast<size_t>(idx)] >= cfg_.occ_threshold) continue;
                    apply_delta(gx, gy, side_free_delta);
                }
            }
        }
    }

    // Pass 3: occupied endpoint (requires >= 2 consistent readings to cross occ_threshold).
    if (valid_echo && distance_m <= cfg_.max_trusted_range_m) {
        const float ca = std::cos(angle_rad);
        const float sa = std::sin(angle_rad);
        const float ex = sx + distance_m * ca;
        const float ey = sy + distance_m * sa;
        int32_t gx = 0, gy = 0;
        int32_t center_idx = -1;
        if (world_to_grid(ex, ey, gx, gy)) {
            center_idx = index_of(gx, gy);
            apply_delta(gx, gy, cfg_.log_odds_occ_delta);
        }
        int32_t last_side_idx = center_idx;
        for (int b = 0; b < 2; ++b) {
            const float ang = angle_rad + side_offsets[b];
            int32_t sgx = 0, sgy = 0;
            if (world_to_grid(sx + distance_m * std::cos(ang), sy + distance_m * std::sin(ang), sgx, sgy)) {
                const int32_t sidx = index_of(sgx, sgy);
                if (sidx != center_idx && sidx != last_side_idx) {
                    last_side_idx = sidx;
                    apply_delta(sgx, sgy, static_cast<int8_t>(cfg_.log_odds_occ_delta / 2));
                }
            }
        }
    }
}

void OccupancyGrid::mark_footprint_free(float cx, float cy, float radius_m) {
    if (radius_m <= 0.0f) return;
    const float r_sq = radius_m * radius_m;
    const int32_t steps = std::max<int32_t>(1, static_cast<int32_t>(std::ceil(radius_m / cfg_.resolution_m)));
    int32_t cgx = 0, cgy = 0;
    if (!world_to_grid(cx, cy, cgx, cgy)) return;
    for (int32_t dy = -steps; dy <= steps; ++dy) {
        for (int32_t dx = -steps; dx <= steps; ++dx) {
            const float rx = static_cast<float>(dx) * cfg_.resolution_m;
            const float ry = static_cast<float>(dy) * cfg_.resolution_m;
            if ((rx * rx + ry * ry) > r_sq) continue;
            const int32_t gx = cgx + dx;
            const int32_t gy = cgy + dy;
            if (!in_bounds(gx, gy) || is_occupied(gx, gy)) continue;
            if (!is_free(gx, gy)) {
                apply_delta(gx, gy, static_cast<int8_t>(cfg_.free_threshold - 1));
            }
        }
    }
}

bool OccupancyGrid::consume_full_sync_needed() {
    const bool v = full_sync_needed_;
    full_sync_needed_ = false;
    return v;
}

std::vector<CellPatch> OccupancyGrid::take_dirty_patches() {
    std::vector<CellPatch> out;
    out.reserve(dirty_list_.size());
    for (const CellCoord& c : dirty_list_) {
        const size_t idx = static_cast<size_t>(index_of(c.gx, c.gy));
        out.push_back({c.gx, c.gy, cells_[idx]});
        dirty_flags_[idx] = 0;
    }
    dirty_list_.clear();
    return out;
}

GridHeader OccupancyGrid::header() const {
    GridHeader h;
    h.map_type = cfg_.map_type;
    h.mapping_mode = cfg_.mapping_mode;
    h.width_cells = width_cells_;
    h.height_cells = height_cells_;
    h.resolution_m = cfg_.resolution_m;
    h.origin_x_m = cfg_.origin_x_m;
    h.origin_y_m = cfg_.origin_y_m;
    return h;
}

bool OccupancyGrid::load_from_buffer(const GridHeader& hdr, const std::vector<int8_t>& data) {
    if (hdr.magic != 0x524D || hdr.width_cells <= 0 || hdr.height_cells <= 0 || hdr.resolution_m <= 0.001f) {
        return false;
    }
    const size_t expected = static_cast<size_t>(hdr.width_cells) * static_cast<size_t>(hdr.height_cells);
    if (data.size() != expected) return false;

    cfg_.map_type = hdr.map_type;
    cfg_.mapping_mode = hdr.mapping_mode;
    cfg_.resolution_m = hdr.resolution_m;
    cfg_.origin_x_m = hdr.origin_x_m;
    cfg_.origin_y_m = hdr.origin_y_m;
    cfg_.width_m = static_cast<float>(hdr.width_cells) * hdr.resolution_m;
    cfg_.height_m = static_cast<float>(hdr.height_cells) * hdr.resolution_m;
    width_cells_ = hdr.width_cells;
    height_cells_ = hdr.height_cells;
    cells_ = data;
    dirty_flags_.assign(expected, 0);
    dirty_list_.clear();
    dynamic_limit_reached_ = false;
    full_sync_needed_ = true;
    return true;
}

bool OccupancyGrid::convert_to_dynamic() {
    cfg_.map_type = MapType::DYNAMIC;
    full_sync_needed_ = true;
    return true;
}

bool OccupancyGrid::can_convert_to_fixed(float width_m, float height_m, float origin_x_m, float origin_y_m) const {
    const float max_x = origin_x_m + width_m;
    const float max_y = origin_y_m + height_m;
    for (int32_t gy = 0; gy < height_cells_; ++gy) {
        for (int32_t gx = 0; gx < width_cells_; ++gx) {
            if (get_cell(gx, gy) == 0) continue;
            float wx = 0.0f;
            float wy = 0.0f;
            grid_to_world(gx, gy, wx, wy);
            if (wx < origin_x_m || wx >= max_x || wy < origin_y_m || wy >= max_y) {
                return false;
            }
        }
    }
    return true;
}

bool OccupancyGrid::convert_to_fixed(float width_m, float height_m, float origin_x_m, float origin_y_m, bool force_crop) {
    if (!force_crop && !can_convert_to_fixed(width_m, height_m, origin_x_m, origin_y_m)) {
        return false;
    }
    GridConfig next_cfg = cfg_;
    next_cfg.map_type = MapType::FIXED;
    next_cfg.width_m = width_m;
    next_cfg.height_m = height_m;
    next_cfg.origin_x_m = origin_x_m;
    next_cfg.origin_y_m = origin_y_m;

    OccupancyGrid target(next_cfg);
    for (int32_t gy = 0; gy < height_cells_; ++gy) {
        for (int32_t gx = 0; gx < width_cells_; ++gx) {
            const int8_t val = get_cell(gx, gy);
            if (val == 0) continue;
            float wx = 0.0f;
            float wy = 0.0f;
            grid_to_world(gx, gy, wx, wy);
            int32_t tgx = 0;
            int32_t tgy = 0;
            if (target.world_to_grid(wx, wy, tgx, tgy)) {
                target.set_cell(tgx, tgy, val);
            }
        }
    }
    *this = target;
    full_sync_needed_ = true;
    return true;
}

} // namespace robot_core
