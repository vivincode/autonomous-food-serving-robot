#pragma once

#include "../grid.h"
#include <cstdint>
#include <string>
#include <vector>

namespace robot_fw {

struct TableRecord {
    int32_t id = 0;
    std::string code;
    std::string name;
    float marker_x_m = 0.0f;
    float marker_y_m = 0.0f;
    float stop_x_m = 0.0f;
    float stop_y_m = 0.0f;
    float stop_heading_rad = 0.0f;
    float width_m = 0.30f;
    float height_m = 0.30f;
    float rotation_rad = 0.0f;
    float clearance_m = 0.19f;
    std::string color = "#f59e0b";
};

struct RuntimeTuning {
    int32_t min_pwm = 150;
    float pid_kp = 1.10f;
    float pid_ki = 1.80f;
    float drive_speed_mps = 0.25f;
    float mapping_speed_mps = 0.22f;
    float obstacle_dist_m = 0.30f;
    float gyro_straight_gain = 1.50f;
    float loc_drift_penalty = 0.0f;
    bool open_loop_drive = false; // PID (with feed-forward) is now the default
    int32_t ir_active_level = 0;
    int32_t left_motor_sign = 1;
    int32_t right_motor_sign = 1;
    int32_t imu_gyro_z_sign = 1;
    int32_t motor_balance_pct = 0; // -35..+35: negative slows Right (fixes curving left), positive slows Left
    bool buzzer_enabled = true;
    bool buzzer_passive_tone = false; // false = Active HIGH buzzer, true = Passive piezo LEDC tone
};

class StorageTables {
public:
    bool begin();

    bool save_map(const robot_core::OccupancyGrid& grid, const char* path = "/map.bin");
    bool load_map(robot_core::OccupancyGrid& grid, const char* path = "/map.bin");

    bool save_demo_map(const robot_core::OccupancyGrid& grid) { return save_map(grid, "/demo_map.bin"); }
    bool load_demo_map(robot_core::OccupancyGrid& grid) { return load_map(grid, "/demo_map.bin"); }

    bool save_mapped_nav_map(const robot_core::OccupancyGrid& grid) { return save_map(grid, "/mapped_nav_map.bin"); }
    bool load_mapped_nav_map(robot_core::OccupancyGrid& grid) { return load_map(grid, "/mapped_nav_map.bin"); }

    bool save_tables(const std::vector<TableRecord>& tables, const char* path = "/tables.json");
    bool load_tables(std::vector<TableRecord>& tables, const char* path = "/tables.json");

    bool save_mapped_tables(const std::vector<TableRecord>& tables) { return save_tables(tables, "/mapped_tables.json"); }
    bool load_mapped_tables(std::vector<TableRecord>& tables) { return load_tables(tables, "/mapped_tables.json"); }

    bool save_servo_trim(int trim_deg);
    bool load_servo_trim(int& out_trim_deg);

    bool save_tuning(const RuntimeTuning& t);
    bool load_tuning(RuntimeTuning& out_t);

    bool save_home_pose(float x, float y, float heading_rad, const char* path = "/home_pose.json");
    bool load_home_pose(float& x, float& y, float& heading_rad, const char* path = "/home_pose.json");

    bool save_mapped_home_pose(float x, float y, float heading_rad) {
        return save_home_pose(x, y, heading_rad, "/mapped_home.json");
    }
    bool load_mapped_home_pose(float& x, float& y, float& heading_rad) {
        return load_home_pose(x, y, heading_rad, "/mapped_home.json");
    }

    bool save_raw_file(const char* path, const std::string& content);
    bool load_raw_file(const char* path, std::string& out_content);
    bool has_file(const char* path) const;
    bool list_named_maps(std::vector<std::string>& out_names);
};

} // namespace robot_fw
