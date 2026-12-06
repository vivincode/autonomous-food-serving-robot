#include "mapping_controller.h"
#include <cmath>
#include "../config.h"

namespace robot_fw {

void MappingController::begin() {
    robot_core::GridConfig cfg;
    cfg.width_m = robot_config::GRID_WIDTH_M;
    cfg.height_m = robot_config::GRID_HEIGHT_M;
    cfg.resolution_m = robot_config::GRID_RESOLUTION_M;
    cfg.origin_x_m = -0.5f * cfg.width_m;
    cfg.origin_y_m = -0.5f * cfg.height_m;
    cfg.map_type = robot_core::MapType::FIXED;
    cfg.mapping_mode = robot_core::MappingMode::MANUAL;
    grid_.reset(cfg);
}

bool MappingController::set_map_type(robot_core::MapType next, bool is_stopped, bool confirm_crop, const char** out_err) {
    if (!is_stopped) {
        if (out_err) *out_err = "Robot must be stopped (IDLE or PAUSED) to change map type";
        return false;
    }
    if (next == grid_.config().map_type) return true;
    if (next == robot_core::MapType::DYNAMIC) {
        grid_.convert_to_dynamic();
        return true;
    }
    const float w = robot_config::GRID_WIDTH_M;
    const float h = robot_config::GRID_HEIGHT_M;
    const float ox = -0.5f * w;
    const float oy = -0.5f * h;
    if (!grid_.can_convert_to_fixed(w, h, ox, oy) && !confirm_crop) {
        if (out_err) *out_err = "Known cells lie outside fixed bounds; confirm=true required";
        return false;
    }
    grid_.convert_to_fixed(w, h, ox, oy, confirm_crop);
    return true;
}

bool MappingController::set_mapping_mode(robot_core::MappingMode next, bool is_stopped, int32_t loc_conf, bool confirm, const char** out_err) {
    if (!is_stopped) {
        if (out_err) *out_err = "Robot must be stopped to change mapping mode";
        return false;
    }
    if (!confirm) {
        if (out_err) *out_err = "Explicit operator confirmation required";
        return false;
    }
    if (next == robot_core::MappingMode::AUTONOMOUS && loc_conf < robot_config::LOC_CONF_STOP_THRESHOLD) {
        if (out_err) *out_err = "Localization confidence below stop threshold";
        return false;
    }
    grid_.set_mapping_mode(next);
    return true;
}

bool MappingController::clear_map(bool confirm) {
    if (!confirm) return false;
    grid_.clear();
    return true;
}

void MappingController::integrate_stationary_ray(const robot_core::Pose2D& pose,
                                                 float sensor_offset_x_m,
                                                 float sensor_angle_rad,
                                                 const UltrasonicReading& r) {
    if (r.status == UltrasonicStatus::TIMEOUT ||
        r.status == UltrasonicStatus::INVALID ||
        r.status == UltrasonicStatus::STALE) {
        return;
    }
    const float sx = pose.x + sensor_offset_x_m * std::cos(pose.heading);
    const float sy = pose.y + sensor_offset_x_m * std::sin(pose.heading);
    const float world_ang = pose.heading + sensor_angle_rad;

    if (r.status == UltrasonicStatus::OK) {
        if (r.distance_m < robot_config::US_MIN_VALID_M) return;
        if (r.distance_m <= 2.20f) {
            // Stationary angle holds until >=2 consistent echoes confirm, so commit two updates
            // to mark verified free space and obstacle endpoint immediately on a single sweep.
            grid_.update_ray(sx, sy, world_ang, r.distance_m, true);
            grid_.update_ray(sx, sy, world_ang, r.distance_m, true);
        } else {
            for (int i = 0; i < 4; ++i) {
                grid_.update_ray(sx, sy, world_ang, 0.85f, false);
            }
        }
    } else if (r.status == UltrasonicStatus::OUT_OF_RANGE) {
        // Conservative free ray only; marks unknown corridor open without touching occupied obstacles.
        for (int i = 0; i < 4; ++i) {
            grid_.update_ray(sx, sy, world_ang, robot_config::US_CONSERVATIVE_OOR_FREE_M, false);
        }
    }
}

void MappingController::integrate_moving_ray(const robot_core::Pose2D& pose,
                                             float sensor_offset_x_m,
                                             float sensor_angle_rad,
                                             const UltrasonicReading& r,
                                             float speed_mps,
                                             float gyro_z_rps) {
    if (std::fabs(speed_mps) > robot_config::MAPPING_SPEED_MPS) return;
    // Do not smear obstacles or erase walls while rotating.
    if (std::fabs(gyro_z_rps) > 0.18f) return;
    if (r.status != UltrasonicStatus::OK) return;
    if (r.distance_m < robot_config::US_MIN_VALID_M || r.distance_m > 2.00f) return;

    const float sx = pose.x + sensor_offset_x_m * std::cos(pose.heading);
    const float sy = pose.y + sensor_offset_x_m * std::sin(pose.heading);
    grid_.update_ray(sx, sy, pose.heading + sensor_angle_rad, r.distance_m, true);
}

} // namespace robot_fw
