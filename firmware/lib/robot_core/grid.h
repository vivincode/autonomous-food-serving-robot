#pragma once

#include <cstdint>
#include <vector>

namespace robot_core {

enum class MapType : uint8_t {
    FIXED = 0,
    DYNAMIC = 1
};

enum class MappingMode : uint8_t {
    MANUAL = 0,
    AUTONOMOUS = 1
};

struct GridHeader {
    uint16_t magic = 0x524D; // "RM"
    uint8_t version = 1;
    MapType map_type = MapType::FIXED;
    MappingMode mapping_mode = MappingMode::MANUAL;
    int32_t width_cells = 0;
    int32_t height_cells = 0;
    float resolution_m = 0.05f;
    float origin_x_m = 0.0f;
    float origin_y_m = 0.0f;
};

struct CellCoord {
    int32_t gx = 0;
    int32_t gy = 0;
    bool operator==(const CellCoord& other) const {
        return gx == other.gx && gy == other.gy;
    }
};

struct CellPatch {
    int32_t gx = 0;
    int32_t gy = 0;
    int8_t value = 0;
};

struct GridConfig {
    float width_m = 3.0f;
    float height_m = 4.0f;
    float resolution_m = 0.05f;
    float origin_x_m = -1.5f;
    float origin_y_m = -2.0f;
    float dynamic_growth_step_m = 1.0f;
    float dynamic_max_width_m = 12.0f;
    float dynamic_max_height_m = 12.0f;
    int8_t log_odds_free_delta = -8;
    int8_t log_odds_occ_delta = 14;
    int8_t log_odds_min = -100;
    int8_t log_odds_max = 100;
    int8_t occ_threshold = 20;
    int8_t free_threshold = -15;
    float max_trusted_range_m = 2.5f;
    float beam_half_width_rad = 0.13f; // ~7.5 deg half-angle for HC-SR04
    MapType map_type = MapType::FIXED;
    MappingMode mapping_mode = MappingMode::MANUAL;
};

class OccupancyGrid {
public:
    explicit OccupancyGrid(const GridConfig& cfg = GridConfig());

    void reset(const GridConfig& cfg);
    void clear();

    bool world_to_grid(float wx, float wy, int32_t& gx, int32_t& gy) const;
    void grid_to_world(int32_t gx, int32_t gy, float& wx, float& wy) const;
    bool in_bounds(int32_t gx, int32_t gy) const;

    int8_t get_cell(int32_t gx, int32_t gy) const;
    void set_cell(int32_t gx, int32_t gy, int8_t val);

    bool is_unknown(int32_t gx, int32_t gy) const;
    bool is_free(int32_t gx, int32_t gy) const;
    bool is_occupied(int32_t gx, int32_t gy) const;
    bool is_empty() const;

    bool is_cell_navigable(int32_t gx, int32_t gy, float inflation_radius_m, bool unknown_blocked = true) const;

    void update_ray(float sx, float sy, float angle_rad, float distance_m, bool valid_echo);
    // Mark cells under robot footprint as free unless already occupied (sensor mounts sit ahead of pose center).
    void mark_footprint_free(float cx, float cy, float radius_m);

    std::vector<CellPatch> take_dirty_patches();
    bool consume_full_sync_needed();
    void mark_full_sync_needed() { full_sync_needed_ = true; }

    GridHeader header() const;
    const std::vector<int8_t>& raw_cells() const { return cells_; }
    bool load_from_buffer(const GridHeader& hdr, const std::vector<int8_t>& data);

    // Tier 3 Dynamic map conversion & expansion (world coordinates never shift).
    bool convert_to_dynamic();
    bool can_convert_to_fixed(float width_m, float height_m, float origin_x_m, float origin_y_m) const;
    bool convert_to_fixed(float width_m, float height_m, float origin_x_m, float origin_y_m, bool force_crop);
    bool expand_to_include(float wx, float wy);
    bool dynamic_limit_reached() const { return dynamic_limit_reached_; }

    int32_t width_cells() const { return width_cells_; }
    int32_t height_cells() const { return height_cells_; }
    const GridConfig& config() const { return cfg_; }
    void set_mapping_mode(MappingMode mode) { cfg_.mapping_mode = mode; }

private:
    void apply_delta(int32_t gx, int32_t gy, int8_t delta);
    int32_t index_of(int32_t gx, int32_t gy) const { return gy * width_cells_ + gx; }

    GridConfig cfg_;
    int32_t width_cells_ = 0;
    int32_t height_cells_ = 0;
    std::vector<int8_t> cells_;
    std::vector<uint8_t> dirty_flags_;
    std::vector<CellCoord> dirty_list_;
    bool dynamic_limit_reached_ = false;
    bool full_sync_needed_ = true;
};

} // namespace robot_core
