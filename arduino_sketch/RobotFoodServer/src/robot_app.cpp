// =============================================================================
// Food-Serving Robot Firmware (ESP-32-S3-N16R8, Arduino-ESP32 3.x)
//
// THREAD-SAFETY & SHARED-STATE OWNERSHIP MODEL:
//   1. Core 1 (control_safety_task, priority 5) is the SOLE owner/writer of:
//      g_sm, g_map, g_nav, g_explorer, g_loc, g_motors, g_encoders, g_us,
//      g_servo, g_imu, g_tray_ir, g_tables, g_pid_left, g_pid_right, g_turn_ctrl.
//   2. Core 0 (AsyncWebServer / loop()) NEVER directly mutates Core 1 state.
//      - Incoming WS JSON is parsed on Core 0 and pushed as POD WsCommand
//        into g_cmd_queue protected by g_cmd_mux.
//      - Exception: "heartbeat" only calls g_safety.feed_comm_heartbeat() (no
//        movement or authorization); "estop" immediately latches g_safety
//        software E-stop + motors off AND enqueues ESTOP for Core 1 state sync.
//   3. Core 1 publishes a POD StatusSnapshot under g_snap_mux; Core 0 loop()
//      copies it under spinlock and broadcasts rate-limited JSON over WS.
//   4. LogCore synchronizes its PSRAM ring buffer with an internal spinlock.
//   5. Task watchdog (TWDT) is fed ONLY at the end of control_safety_task()
//      after safety evaluation and motor enforcement complete.
// =============================================================================

#include <Arduino.h>
#include <ArduinoJson.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>

#include "config.h"
#include "log_buffer.h"
#include "pid.h"
#include "state_machine.h"
#include "turn_controller.h"

#include "core/explorer.h"
#include "core/localization.h"
#include "core/log_core.h"
#include "core/mapping_controller.h"
#include "core/nav_delivery.h"
#include "core/safety.h"
#include "core/storage_tables.h"

#include "drivers/encoder_driver.h"
#include "drivers/gpio_init.h"
#include "drivers/imu_driver.h"
#include "drivers/motor_driver.h"
#include "drivers/servo_scanner.h"
#include "drivers/tray_ir_driver.h"
#include "drivers/buzzer_driver.h"
#include "drivers/ultrasonic_driver.h"

#include "net/wifi_portal.h"

namespace {
robot_fw::LogCore g_log;
robot_fw::SafetySupervisor g_safety;
robot_fw::MotorDriver g_motors;
robot_fw::EncoderDriver g_encoders;
robot_fw::UltrasonicDriver g_us;
robot_fw::ServoScanner g_servo;
robot_fw::ImuDriver g_imu;
robot_fw::TrayIRDriver g_tray_ir;
robot_fw::BuzzerDriver g_buzzer;
robot_fw::LocalizationManager g_loc;
robot_fw::MappingController g_map;
robot_fw::StorageTables g_storage;
robot_fw::NavDeliveryController g_nav;
robot_fw::ExplorerController g_explorer;
robot_fw::WifiPortal g_portal;

robot_core::WheelPid g_pid_left;
robot_core::WheelPid g_pid_right;
robot_core::TurnController g_turn_ctrl;
robot_core::RobotStateMachine g_sm;
robot_core::OccupancyGrid g_demo_grid;       // Independent saved Restaurant Demo grid
robot_core::OccupancyGrid g_mapped_nav_grid; // Independent saved Edited-Autonomous-Map grid
std::vector<robot_fw::TableRecord> g_tables;
std::vector<robot_fw::TableRecord> g_mapped_tables;

enum class UiMode : uint8_t {
    DASHBOARD = 0,
    AUTO_MAPPING,
    MAP_EDITOR,
    ROBOT_DEMO,
    MAPPED_NAV,
    MANUAL,
    SETTINGS
};

enum class NavMapScope : uint8_t {
    SENSOR_MAP = 0,
    DEMO_MAP,
    MAPPED_NAV_MAP
};

robot_core::WsCommandQueue g_cmd_queue;
portMUX_TYPE g_cmd_mux = portMUX_INITIALIZER_UNLOCKED;

struct StatusSnapshot {
    robot_core::CoreState core_state = robot_core::CoreState::BOOT;
    robot_core::DeliveryState delivery_state = robot_core::DeliveryState::WAITING_FOR_ITEM;
    robot_core::MapType map_type = robot_core::MapType::FIXED;
    robot_core::MappingMode mapping_mode = robot_core::MappingMode::MANUAL;
    int32_t loc_conf = 100;
    robot_core::Pose2D pose;
    int tray_raw = 1;
    robot_core::TrayItemState tray_confirmed = robot_core::TrayItemState::UNKNOWN;
    bool tray_fault = false;
    bool buzzer_active = false;
    bool auto_return_enabled = false;
    bool imu_ready = false;
    bool dynamic_limit_reached = false;
    uint8_t left_pwm = 0;
    uint8_t right_pwm = 0;
    int8_t left_dir = 0;
    int8_t right_dir = 0;
    float us_c_m = -1.0f;
    float us_l_m = -1.0f;
    float us_r_m = -1.0f;
    const char* us_c_st = "timeout";
    const char* us_l_st = "timeout";
    const char* us_r_st = "timeout";
    uint32_t enc_l_ticks = 0;
    uint32_t enc_r_ticks = 0;
    float enc_l_mps = 0.0f;
    float enc_r_mps = 0.0f;
    float tgt_l_mps = 0.0f;
    float tgt_r_mps = 0.0f;
    float pid_err_l = 0.0f;
    float pid_err_r = 0.0f;
    float dist_trav_m = 0.0f;
    float dist_rem_m = 0.0f;
    float path_dist_m = 0.0f;
    uint16_t wp_idx = 0;
    uint16_t wp_total = 0;
    bool editor_mode = false;
    robot_core::Pose2D home_pose;
    float gyro_z_rps = 0.0f;
    float gyro_bias_rps = 0.0f;
    float heading_err_rad = 0.0f;
    uint32_t imu_dt_ms = 0;
    bool imu_stale = false;
    char ctrl_mode[16] = "STOPPED";
    char ui_mode[16] = "DASHBOARD";
    char auto_state[16] = "IDLE";
    uint32_t auto_valid_rays = 0;
    uint32_t auto_invalid_rays = 0;
    uint32_t auto_sweeps = 0;
    int servo_trim_deg = 0;
    int servo_deg = 0;
    char block_reason[24] = "ok";
    char auto_phase[16] = "idle";
    char nav_state[24] = "idle";
    bool has_frontier = false;
    float frontier_x = 0.0f;
    float frontier_y = 0.0f;
    float target_heading = 0.0f;
    bool obstacle_detected = false;
    float obstacle_dist_m = -1.0f;
    char obstacle_src[8] = "none";
    char avoid_dir[12] = "none";
    uint32_t last_sensor_ok_age_ms = 0;
    uint32_t sensor_timeouts = 0;
    uint32_t nav_failures = 0;
    char delivery_error[64] = "";
    int32_t map_w = 60;
    int32_t map_h = 80;
    float map_res = 0.05f;
    float map_ox = -1.5f;
    float map_oy = -2.0f;
    uint8_t path_len = 0;
    float path_pts[48][2] = {};
    uint32_t cmd_seq = 0;
    bool cmd_ok = true;
    char cmd_msg[64] = "";
    robot_fw::RuntimeTuning tuning;
};

StatusSnapshot g_snap;
std::vector<robot_fw::TableRecord> g_tables_snap;
uint32_t g_tables_version = 1;
std::vector<robot_fw::TableRecord> g_mapped_tables_snap;
uint32_t g_mapped_tables_version = 1;
SemaphoreHandle_t g_tables_mutex = nullptr;
std::vector<robot_core::CellPatch> g_pending_patches;
std::vector<robot_core::CellPatch> g_full_map_cells;
robot_core::GridHeader g_full_map_hdr;
bool g_has_full_map_pending = false;
std::atomic<bool> g_request_full_map_sync{false};
std::atomic<bool> g_has_saved_auto_map{false};
SemaphoreHandle_t g_patch_mutex = nullptr;
portMUX_TYPE g_snap_mux = portMUX_INITIALIZER_UNLOCKED;

robot_fw::RuntimeTuning g_tuning;
robot_fw::RuntimeTuning g_pending_tuning;
bool g_has_pending_tuning = false;
portMUX_TYPE g_tuning_mux = portMUX_INITIALIZER_UNLOCKED;

void sync_tables_snapshot(bool mapped_scope = false) {
    if (!g_tables_mutex) return;
    if (xSemaphoreTake(g_tables_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (mapped_scope) {
            g_mapped_tables_snap = g_mapped_tables;
            ++g_mapped_tables_version;
        } else {
            g_tables_snap = g_tables;
            ++g_tables_version;
        }
        xSemaphoreGive(g_tables_mutex);
    }
}

// Core 1 navigation / mapping state
float g_manual_v = 0.0f;
float g_manual_omega = 0.0f;
robot_core::Pose2D g_active_frontier_goal;
bool g_has_frontier_goal = false;
robot_core::Pose2D g_home_pose{0.0f, 0.0f, 0.0f};
robot_core::Pose2D g_mapped_home_pose{0.0f, 0.0f, 0.0f};
bool g_editor_mode = false;
UiMode g_ui_mode = UiMode::DASHBOARD;
NavMapScope g_nav_scope = NavMapScope::SENSOR_MAP;
float g_last_tgt_l = 0.0f;
float g_last_tgt_r = 0.0f;
float g_last_err_l = 0.0f;
float g_last_err_r = 0.0f;
float g_last_heading_err_rad = 0.0f;
uint32_t g_last_imu_ok_ms = 0;
float g_last_imu_bias_rps = 0.0f;
uint32_t g_imu_dt_ms = robot_config::MOTOR_PID_INTERVAL_MS;
bool g_imu_stale = false;

struct StagedMapSync {
    bool valid = false;
    bool target_mapped = false;
    robot_core::GridHeader hdr;
    std::vector<int8_t> cells;
    std::vector<robot_fw::TableRecord> tables;
    robot_core::Pose2D home{0.0f, 0.0f, 0.0f};
    bool has_start_pose = false;
    bool apply_start_pose = true;
    robot_core::Pose2D start_pose{0.0f, 0.0f, 0.0f};
    bool save_to_flash = false;
    std::string save_as_name;
    std::string raw_expo_json;
};
StagedMapSync g_staged_map;
SemaphoreHandle_t g_map_sync_mutex = nullptr;

bool parse_expo_map_json(const std::string& raw_body,
                         StagedMapSync& out_stage,
                         const char** err_out = nullptr) {
    JsonDocument doc;
    if (deserializeJson(doc, raw_body.c_str(), raw_body.size()) != DeserializationError::Ok) {
        if (err_out) *err_out = "invalid_json";
        return false;
    }
    const int32_t w = doc["meta"]["w"] | 0;
    const int32_t h = doc["meta"]["h"] | 0;
    const float res = doc["meta"]["res"] | 0.05f;
    if (w <= 0 || h <= 0 || w * h > 40000 || res < 0.02f || res > 0.25f) {
        if (err_out) *err_out = "invalid_meta";
        return false;
    }
    const size_t n = static_cast<size_t>(w) * static_cast<size_t>(h);
    std::vector<int8_t> cells(n, 0);
    if (doc["rle"].is<JsonArray>()) {
        size_t idx = 0;
        for (JsonArray pair : doc["rle"].as<JsonArray>()) {
            const int v = pair[0] | 0;
            const size_t cnt = pair[1] | 0;
            const int8_t iv = static_cast<int8_t>(std::max(-100, std::min(100, v)));
            for (size_t k = 0; k < cnt && idx < n; ++k) cells[idx++] = iv;
        }
        if (idx != n) {
            if (err_out) *err_out = "rle_length_mismatch";
            return false;
        }
    } else if (doc["cells"].is<JsonArray>()) {
        size_t idx = 0;
        for (int v : doc["cells"].as<JsonArray>()) {
            if (idx >= n) break;
            cells[idx++] = static_cast<int8_t>(std::max(-100, std::min(100, v)));
        }
        if (idx != n) {
            if (err_out) *err_out = "cells_length_mismatch";
            return false;
        }
    } else {
        if (err_out) *err_out = "missing_cells";
        return false;
    }

    out_stage = StagedMapSync{};
    out_stage.valid = true;
    out_stage.hdr.width_cells = w;
    out_stage.hdr.height_cells = h;
    out_stage.hdr.resolution_m = res;
    out_stage.hdr.origin_x_m = doc["meta"]["ox"] | (-0.5f * w * res);
    out_stage.hdr.origin_y_m = doc["meta"]["oy"] | (-0.5f * h * res);
    out_stage.hdr.map_type = robot_core::MapType::FIXED;
    out_stage.hdr.mapping_mode = robot_core::MappingMode::MANUAL;
    out_stage.cells = std::move(cells);

    if (doc["tables"].is<JsonArray>()) {
        for (JsonObject t : doc["tables"].as<JsonArray>()) {
            robot_fw::TableRecord rec;
            rec.id = t["id"] | 0;
            rec.code = t["code"] | ("T" + std::to_string(rec.id)).c_str();
            rec.name = t["name"] | "Table";
            rec.marker_x_m = t["mx"] | 0.0f;
            rec.marker_y_m = t["my"] | 0.0f;
            rec.stop_x_m = t["sx"] | rec.marker_x_m;
            rec.stop_y_m = t["sy"] | rec.marker_y_m;
            rec.stop_heading_rad = t["sh"] | 0.0f;
            rec.width_m = t["w"] | 0.30f;
            rec.height_m = t["h"] | 0.30f;
            rec.rotation_rad = t["rot"] | 0.0f;
            rec.clearance_m = t["clearance"] | 0.19f;
            rec.color = t["color"] | "#f59e0b";
            out_stage.tables.push_back(std::move(rec));
        }
    }
    if (doc["home"].is<JsonObject>()) {
        out_stage.home.x = doc["home"]["x"] | 0.0f;
        out_stage.home.y = doc["home"]["y"] | 0.0f;
        out_stage.home.heading = doc["home"]["h"] | 0.0f;
    }
    if (doc["startPose"].is<JsonObject>()) {
        out_stage.has_start_pose = true;
        out_stage.start_pose.x = doc["startPose"]["x"] | out_stage.home.x;
        out_stage.start_pose.y = doc["startPose"]["y"] | out_stage.home.y;
        out_stage.start_pose.heading = doc["startPose"]["h"] | out_stage.home.heading;
    }
    out_stage.target_mapped = (strcmp(doc["target"] | "demo", "mapped") == 0);
    out_stage.apply_start_pose = doc["applyStartPose"] | true;
    out_stage.save_to_flash = doc["saveToFlash"] | false;
    const char* raw_save_as = doc["saveAsName"] | "";
    for (size_t i = 0; raw_save_as[i] != '\0' && out_stage.save_as_name.size() < 32; ++i) {
        const char ch = raw_save_as[i];
        if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
            (ch >= '0' && ch <= '9') || ch == '_' || ch == '-') {
            out_stage.save_as_name.push_back(ch);
        }
    }
    return true;
}

bool g_scan_active = false;
bool g_scan_is_manual = false;
int g_scan_deg = 0;
uint32_t g_scan_settled_at_ms = 0;
uint32_t g_scan_deadline_ms = 0;
int g_scan_angle_samples = 0;
int g_sweep_valid_rays = 0;
int g_sweep_fail_rays = 0;
uint32_t g_center_parked_at_ms = 0;

uint32_t g_cmd_seq = 0;
bool g_cmd_ok = true;
char g_cmd_msg[64] = "";
char g_delivery_error[64] = "";
char g_avoid_dir[12] = "none";
uint32_t g_nav_failures = 0;
float g_target_heading_rad = 0.0f;
bool g_last_threat_active = false;
float g_last_threat_dist = -1.0f;
char g_last_threat_src[8] = "none";

// Bench test state
bool g_test_motor_active = false;
int g_test_left_pwm = 0;
int g_test_right_pwm = 0;
uint32_t g_test_motor_until_ms = 0;
uint32_t g_test_servo_until_ms = 0;

// Autonomous mapping phases (NO blind reverse, NO blind forward probe, NO random spin)
enum class AutoMapPhase : uint8_t {
    READY = 0,
    SWEEP,
    DRIVE,
    TURN_SCAN,
    AVOID_SCAN,
    AVOID_TURN,
    PROCESSING,
    SAVING,
    COMPLETED,
    SENSOR_ERROR,
    INCOMPLETE
};
AutoMapPhase g_auto_phase = AutoMapPhase::READY;
int g_auto_turn_attempts = 0;
uint32_t g_auto_drive_start_ms = 0;
robot_core::Pose2D g_auto_drive_start_pose;
int g_auto_fail_streak = 0;
uint32_t g_auto_valid_rays = 0;
uint32_t g_auto_invalid_rays = 0;
uint32_t g_auto_sweeps = 0;

// Delivery / Return-Home avoidance state
enum class DeliveryAvoidPhase : uint8_t { NONE = 0, LOCAL_SCAN };
DeliveryAvoidPhase g_delivery_avoid = DeliveryAvoidPhase::NONE;
robot_core::Pose2D g_delivery_goal;
bool g_delivery_align_heading = false;
int g_delivery_replan_attempts = 0;
uint32_t g_nav_replan_check_ms = 0;

// Progress / stuck watchdog & motion smoothing
robot_core::Pose2D g_stuck_ref_pose;
uint32_t g_stuck_ref_ms = 0;
bool g_straight_hold_active = false;
float g_straight_hold_heading = 0.0f;
uint32_t g_sync_start_ticks[2] = {0, 0};
float g_straight_enc_trim_w = 0.0f;
float g_cmd_v_slewed = 0.0f;
uint32_t g_rest_since_ms = 0;
uint32_t g_enc_last_change_ms[2] = {0, 0};
uint32_t g_enc_prev_ticks[2] = {0, 0};

constexpr int   kScanStartDeg = -90;
constexpr int   kScanStepDeg = robot_config::SERVO_SCAN_STEP_DEG;
constexpr int   kScanEndDeg = 90;
constexpr int   kMaxFailStreak = 5;
constexpr int   kMaxDeliveryReplans = 3;
constexpr float kAccelLimitMps2 = 2.0f;
constexpr float kDecelLimitMps2 = 4.0f;

const char* auto_phase_str(AutoMapPhase p) {
    switch (p) {
        case AutoMapPhase::READY:        return "READY";
        case AutoMapPhase::SWEEP:        return "SCANNING";
        case AutoMapPhase::DRIVE:        return "DRIVING";
        case AutoMapPhase::TURN_SCAN:    return "TURNING";
        case AutoMapPhase::AVOID_SCAN:   return "AVOID_SCAN";
        case AutoMapPhase::AVOID_TURN:   return "AVOID_TURN";
        case AutoMapPhase::PROCESSING:   return "PROCESSING";
        case AutoMapPhase::SAVING:       return "SAVING";
        case AutoMapPhase::COMPLETED:    return "COMPLETED";
        case AutoMapPhase::SENSOR_ERROR: return "SENSOR_ERROR";
        case AutoMapPhase::INCOMPLETE:   return "INCOMPLETE";
    }
    return "IDLE";
}

const char* ui_mode_str(UiMode m) {
    switch (m) {
        case UiMode::DASHBOARD:    return "DASHBOARD";
        case UiMode::AUTO_MAPPING: return "AUTO_MAPPING";
        case UiMode::MAP_EDITOR:   return "MAP_EDITOR";
        case UiMode::ROBOT_DEMO:   return "ROBOT_DEMO";
        case UiMode::MAPPED_NAV:   return "MAPPED_NAV";
        case UiMode::MANUAL:       return "MANUAL";
        case UiMode::SETTINGS:     return "SETTINGS";
    }
    return "DASHBOARD";
}

const robot_core::OccupancyGrid& grid_for_nav_scope(NavMapScope scope) {
    if (scope == NavMapScope::MAPPED_NAV_MAP) return g_mapped_nav_grid;
    if (scope == NavMapScope::DEMO_MAP) return g_demo_grid;
    return g_map.grid();
}

NavMapScope resolve_command_nav_scope(const char* req_scope) {
    if (req_scope && strcmp(req_scope, "mapped") == 0) return NavMapScope::MAPPED_NAV_MAP;
    if (req_scope && strcmp(req_scope, "demo") == 0) {
        return g_demo_grid.is_empty() ? NavMapScope::SENSOR_MAP : NavMapScope::DEMO_MAP;
    }
    if (g_ui_mode == UiMode::MAPPED_NAV) return NavMapScope::MAPPED_NAV_MAP;
    if (g_ui_mode == UiMode::ROBOT_DEMO || !g_demo_grid.is_empty()) return NavMapScope::DEMO_MAP;
    return NavMapScope::SENSOR_MAP;
}

const robot_core::OccupancyGrid& active_nav_grid() {
    if (g_nav_scope != NavMapScope::SENSOR_MAP) {
        return grid_for_nav_scope(g_nav_scope);
    }
    if (g_ui_mode == UiMode::MAPPED_NAV) return g_mapped_nav_grid;
    if (g_ui_mode == UiMode::ROBOT_DEMO || g_ui_mode == UiMode::MAP_EDITOR) {
        return g_demo_grid;
    }
    return g_map.grid();
}

const robot_core::OccupancyGrid& active_view_grid() {
    if (g_ui_mode == UiMode::MAPPED_NAV) return g_mapped_nav_grid;
    if (g_ui_mode == UiMode::ROBOT_DEMO || g_ui_mode == UiMode::MAP_EDITOR) {
        return g_demo_grid;
    }
    return g_map.grid();
}

const char* us_id_str(robot_fw::UltrasonicId id) {
    switch (id) {
        case robot_fw::UltrasonicId::CENTER: return "center";
        case robot_fw::UltrasonicId::LEFT:   return "left";
        case robot_fw::UltrasonicId::RIGHT:  return "right";
    }
    return "none";
}

float clampf_val(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

void set_delivery_error(const char* msg) {
    std::strncpy(g_delivery_error, msg ? msg : "", sizeof(g_delivery_error) - 1);
    g_delivery_error[sizeof(g_delivery_error) - 1] = '\0';
}

void set_avoid_dir(const char* dir) {
    std::strncpy(g_avoid_dir, dir ? dir : "none", sizeof(g_avoid_dir) - 1);
    g_avoid_dir[sizeof(g_avoid_dir) - 1] = '\0';
}

void set_cmd_feedback(bool ok, const char* msg) {
    ++g_cmd_seq;
    g_cmd_ok = ok;
    std::strncpy(g_cmd_msg, msg ? msg : "", sizeof(g_cmd_msg) - 1);
    g_cmd_msg[sizeof(g_cmd_msg) - 1] = '\0';
}

void apply_tuning_core1(const robot_fw::RuntimeTuning& raw_t) {
    const int prev_ir = g_tuning.ir_active_level;
    const int32_t prev_bal = g_tuning.motor_balance_pct;
    robot_fw::RuntimeTuning t = raw_t;
    t.min_pwm = std::max<int32_t>(70, std::min<int32_t>(220, t.min_pwm));
    t.pid_kp = clampf_val(t.pid_kp, 0.1f, 4.0f);
    t.pid_ki = clampf_val(t.pid_ki, 0.0f, 3.0f);
    t.drive_speed_mps = clampf_val(t.drive_speed_mps, 0.08f, robot_config::MAX_SPEED_MPS);
    t.mapping_speed_mps = clampf_val(t.mapping_speed_mps, 0.08f, 0.28f);
    t.obstacle_dist_m = clampf_val(t.obstacle_dist_m, 0.12f, 0.80f);
    t.gyro_straight_gain = clampf_val(t.gyro_straight_gain, 0.0f, 4.0f);
    t.loc_drift_penalty = clampf_val(t.loc_drift_penalty, 0.0f, 50.0f);
    t.ir_active_level = (t.ir_active_level != 0) ? 1 : 0;
    t.left_motor_sign = (t.left_motor_sign < 0) ? -1 : 1;
    t.right_motor_sign = (t.right_motor_sign < 0) ? -1 : 1;
    t.imu_gyro_z_sign = (t.imu_gyro_z_sign < 0) ? -1 : 1;
    t.motor_balance_pct = std::max<int32_t>(-35, std::min<int32_t>(35, t.motor_balance_pct));
    if (t.motor_balance_pct != prev_bal) {
        g_straight_enc_trim_w = 0.0f;
    }
    g_tuning = t;

    robot_core::PidConfig pcfg;
    pcfg.kp = t.pid_kp;
    pcfg.ki = t.pid_ki;
    pcfg.kd = 0.0f;
    pcfg.min_pwm = t.min_pwm;
    pcfg.max_pwm = 255;
    pcfg.v_max_mps = robot_config::MAX_SPEED_MPS;
    g_pid_left.set_config(pcfg);
    g_pid_right.set_config(pcfg);
    g_us.set_obstacle_threshold(t.obstacle_dist_m);
    g_loc.set_drift_penalty(t.loc_drift_penalty);
    g_motors.set_motor_signs(static_cast<int8_t>(t.left_motor_sign), static_cast<int8_t>(t.right_motor_sign));
    g_imu.set_gyro_z_sign(static_cast<int8_t>(t.imu_gyro_z_sign));
    if (t.ir_active_level != prev_ir) {
        g_tray_ir.set_active_level(t.ir_active_level);
    }
    g_buzzer.set_enabled(t.buzzer_enabled);
    g_buzzer.set_passive_tone(t.buzzer_passive_tone);
}

void move_scan_servo_and_reset(int deg, uint32_t now_ms, uint32_t settle_ms) {
    g_servo.set_angle_deg(deg);
    g_us.reset_center_channel();
    g_scan_settled_at_ms = now_ms + settle_ms;
    g_scan_deadline_ms = g_scan_settled_at_ms + 550;
    g_scan_angle_samples = 0;
}

void park_servo_safely(uint32_t now_ms) {
    g_scan_active = false;
    g_scan_is_manual = false;
    if (!g_servo.is_parked()) {
        g_servo.park();
        g_us.reset_center_channel();
        g_center_parked_at_ms = now_ms;
    }
}

void start_servo_sweep(uint32_t now_ms, bool is_manual = false) {
    g_scan_active = true;
    g_scan_is_manual = is_manual;
    g_sweep_valid_rays = 0;
    g_sweep_fail_rays = 0;
    const int min_reach = std::max(kScanStartDeg, -90 - g_servo.trim_deg());
    g_scan_deg = min_reach;
    move_scan_servo_and_reset(g_scan_deg, now_ms, robot_config::SERVO_FIRST_SETTLE_MS);
}

// Compute verified clearance along a robot-relative angle using BOTH sensor health/freshness
// and occupancy grid cells. Never assumes an unhealthy/stale sensor is clear.
float verified_direction_clearance(uint32_t now_ms, robot_fw::UltrasonicId side_id, float rel_angle_rad) {
    if (!g_us.is_sensor_healthy(side_id, now_ms, robot_config::US_FAULT_TIMEOUT_MS)) {
        return -1.0f;
    }
    const auto r = g_us.filtered(side_id, now_ms);
    if (r.status != robot_fw::UltrasonicStatus::OK &&
        r.status != robot_fw::UltrasonicStatus::OUT_OF_RANGE) {
        return -1.0f;
    }
    const float sensor_clear = (r.status == robot_fw::UltrasonicStatus::OUT_OF_RANGE) ? 1.50f : r.distance_m;
    const float min_needed = robot_config::ROBOT_RADIUS_M + g_tuning.obstacle_dist_m;
    if (sensor_clear < min_needed) {
        return -1.0f;
    }

    // Cross-check occupancy grid along that side direction
    const auto& pose = g_loc.pose();
    const float world_ang = pose.heading + rel_angle_rad;
    const auto& gr = g_map.grid();
    float grid_clear = 0.0f;
    for (float d = 0.10f; d <= 0.80f; d += 0.05f) {
        int32_t gx = 0, gy = 0;
        const float wx = pose.x + d * std::cos(world_ang);
        const float wy = pose.y + d * std::sin(world_ang);
        if (!gr.world_to_grid(wx, wy, gx, gy) || gr.is_occupied(gx, gy)) {
            break;
        }
        grid_clear = d;
    }
    if (grid_clear < min_needed) {
        return -1.0f;
    }
    return std::min(sensor_clear, grid_clear);
}

// Choose left (+1) or right (-1) based on verified clearance; returns 0 if neither side is verified safe.
int choose_verified_avoid_direction(uint32_t now_ms) {
    const float cl = verified_direction_clearance(now_ms, robot_fw::UltrasonicId::LEFT, 1.5707963f);
    const float cr = verified_direction_clearance(now_ms, robot_fw::UltrasonicId::RIGHT, -1.5707963f);
    if (cl < 0.0f && cr < 0.0f) return 0;
    if (cl >= cr) return 1;
    return -1;
}

const char* compute_block_reason(const robot_core::SafetyInputs& s, const robot_core::RobotStateMachine& sm, uint32_t now_ms) {
    if (s.estop_triggered || sm.core_state() == robot_core::CoreState::EMERGENCY_STOP) return "estop";
    if (s.localization_failed || sm.core_state() == robot_core::CoreState::LOCALIZATION_ERROR) return "localization";
    if (!sm.is_imu_ready()) return "imu_not_ready";
    if (s.critical_sensor_fault || sm.core_state() == robot_core::CoreState::SENSOR_ERROR) {
        return g_us.fault_detail(now_ms, robot_config::US_FAULT_TIMEOUT_MS);
    }
    if (sm.comm_timed_out() || s.ms_since_last_comm > robot_config::COMM_TIMEOUT_MS) return "comm_timeout";
    if (s.obstacle_detected || sm.core_state() == robot_core::CoreState::OBSTACLE_DETECTED) return "obstacle";
    return "ok";
}

float us_reading_m(const robot_fw::UltrasonicReading& r) {
    return (r.status == robot_fw::UltrasonicStatus::OK) ? r.distance_m : -1.0f;
}

const char* core_state_str(robot_core::CoreState s) {
    using S = robot_core::CoreState;
    switch (s) {
        case S::BOOT:               return "BOOT";
        case S::INITIALIZING:       return "INITIALIZING";
        case S::IDLE:               return "IDLE";
        case S::MANUAL_MAPPING:     return "MANUAL_MAPPING";
        case S::AUTONOMOUS_MAPPING: return "AUTONOMOUS_MAPPING";
        case S::PAUSED:             return "PAUSED";
        case S::PLANNING:           return "PLANNING";
        case S::NAVIGATING:         return "NAVIGATING";
        case S::OBSTACLE_DETECTED:  return "OBSTACLE_DETECTED";
        case S::REPLANNING:         return "REPLANNING";
        case S::ARRIVED:            return "ARRIVED";
        case S::LOCALIZATION_ERROR: return "LOCALIZATION_ERROR";
        case S::SENSOR_ERROR:       return "SENSOR_ERROR";
        case S::EMERGENCY_STOP:     return "EMERGENCY_STOP";
    }
    return "IDLE";
}

const char* delivery_state_str(robot_core::DeliveryState s) {
    using D = robot_core::DeliveryState;
    switch (s) {
        case D::WAITING_FOR_ITEM:         return "WAITING_FOR_ITEM";
        case D::ITEM_PRESENT:             return "ITEM_PRESENT";
        case D::DELIVERY_READY:           return "DELIVERY_READY";
        case D::NAVIGATING_TO_TABLE:      return "NAVIGATING_TO_TABLE";
        case D::ARRIVED_AT_TABLE:         return "ARRIVED_AT_TABLE";
        case D::WAITING_FOR_ITEM_REMOVAL: return "WAITING_FOR_ITEM_REMOVAL";
        case D::ITEM_REMOVED:             return "ITEM_REMOVED";
        case D::RETURNING_HOME:           return "RETURNING_HOME";
        case D::HOME_ARRIVED:             return "HOME_ARRIVED";
    }
    return "WAITING_FOR_ITEM";
}

const char* tray_badge_str(robot_core::TrayItemState confirmed, bool fault, robot_core::DeliveryState ds) {
    if (fault) return "SENSOR ERROR";
    if (ds == robot_core::DeliveryState::RETURNING_HOME) return "RETURNING HOME";
    if (ds == robot_core::DeliveryState::WAITING_FOR_ITEM_REMOVAL) return "WAITING FOR CUSTOMER";
    if (confirmed == robot_core::TrayItemState::ITEM_PRESENT) return "ITEM PRESENT";
    if (ds == robot_core::DeliveryState::ITEM_REMOVED) return "ITEM REMOVED";
    return "WAITING FOR ITEM";
}

const char* compute_nav_state_str() {
    const auto cs = g_sm.core_state();
    const auto ds = g_sm.delivery_state();
    if (cs == robot_core::CoreState::EMERGENCY_STOP) return "estop";
    if (cs == robot_core::CoreState::SENSOR_ERROR) return "sensor_fault";
    if (cs == robot_core::CoreState::LOCALIZATION_ERROR) return "localization_error";
    if (cs == robot_core::CoreState::AUTONOMOUS_MAPPING) {
        return auto_phase_str(g_auto_phase);
    }
    if (cs == robot_core::CoreState::OBSTACLE_DETECTED) {
        return (g_delivery_avoid == DeliveryAvoidPhase::LOCAL_SCAN) ? "avoid_scan" : "obstacle_stopped";
    }
    if (cs == robot_core::CoreState::REPLANNING) return "replanning";
    if (cs == robot_core::CoreState::PLANNING) return "planning";
    if (cs == robot_core::CoreState::NAVIGATING) {
        if (ds == robot_core::DeliveryState::RETURNING_HOME) return "returning_home";
        return "delivering_to_table";
    }
    if (cs == robot_core::CoreState::MANUAL_MAPPING) return "manual_drive";
    if (cs == robot_core::CoreState::PAUSED) return "paused";
    if (cs == robot_core::CoreState::ARRIVED) return "arrived";
    return "idle";
}

void enqueue_cmd(const robot_core::WsCommand& cmd) {
    portENTER_CRITICAL(&g_cmd_mux);
    g_cmd_queue.push(cmd);
    portEXIT_CRITICAL(&g_cmd_mux);
}

// Runs on Core 0 (AsyncTCP): never touches Core 1 state directly.
void handle_ws_command(const std::string& raw_json) {
    JsonDocument doc;
    if (deserializeJson(doc, raw_json.c_str(), raw_json.size()) != DeserializationError::Ok) return;
    const char* cmd = doc["cmd"] | "";

    if (strcmp(cmd, "heartbeat") == 0) {
        g_safety.feed_comm_heartbeat(millis());
        return;
    }

    g_safety.feed_comm_heartbeat(millis());

    robot_core::WsCommand q;
    if (strcmp(cmd, "estop") == 0) {
        g_safety.trigger_software_estop("dashboard");
        g_log.log(robot_core::LogLevel::ERROR, robot_core::LogType::SAFETY, "\"event\":\"estop\"");
        q.type = robot_core::WsCmdType::ESTOP;
    } else if (strcmp(cmd, "clear_estop") == 0) {
        q.type = robot_core::WsCmdType::CLEAR_ESTOP;
        q.flag = doc["confirm"] | false;
    } else if (strcmp(cmd, "reset_home") == 0) {
        q.type = robot_core::WsCmdType::RESET_HOME;
        q.flag = doc["confirm"] | false;
    } else if (strcmp(cmd, "drive") == 0) {
        q.type = robot_core::WsCmdType::DRIVE;
        q.f1 = doc["v"] | 0.0f;
        q.f2 = doc["omega"] | 0.0f;
    } else if (strcmp(cmd, "scan") == 0) {
        q.type = robot_core::WsCmdType::SCAN;
    } else if (strcmp(cmd, "set_servo_trim") == 0) {
        q.type = robot_core::WsCmdType::SET_SERVO_TRIM;
        q.int_arg = doc["deg"] | 0;
        q.flag = doc["delta"] | false;
    } else if (strcmp(cmd, "set_auto_return") == 0) {
        q.type = robot_core::WsCmdType::SET_AUTO_RETURN;
        q.flag = doc["enabled"] | false;
    } else if (strcmp(cmd, "return_home") == 0) {
        q.type = robot_core::WsCmdType::RETURN_HOME;
        q.f1 = doc["maxSpeed"] | 0.0f;
        std::strncpy(q.text, doc["scope"] | "", sizeof(q.text) - 1);
    } else if (strcmp(cmd, "goto") == 0) {
        q.type = robot_core::WsCmdType::GOTO_TABLE;
        q.int_arg = doc["table_id"] | -1;
        q.flag = doc["expo"] | false;
        q.f1 = doc["maxSpeed"] | 0.0f;
        std::strncpy(q.text, doc["scope"] | "", sizeof(q.text) - 1);
    } else if (strcmp(cmd, "plan_table") == 0) {
        q.type = robot_core::WsCmdType::PLAN_TABLE;
        q.int_arg = doc["table_id"] | -1;
        q.f1 = doc["maxSpeed"] | 0.0f;
        std::strncpy(q.text, doc["scope"] | "", sizeof(q.text) - 1);
    } else if (strcmp(cmd, "plan_home") == 0) {
        q.type = robot_core::WsCmdType::PLAN_HOME;
        q.f1 = doc["maxSpeed"] | 0.0f;
        std::strncpy(q.text, doc["scope"] | "", sizeof(q.text) - 1);
    } else if (strcmp(cmd, "set_start_pose") == 0) {
        q.type = robot_core::WsCmdType::SET_START_POSE;
        q.f1 = doc["x"] | 0.0f;
        q.f2 = doc["y"] | 0.0f;
        q.f3 = doc["h"] | 0.0f;
        q.flag = doc["confirm"] | false;
    } else if (strcmp(cmd, "set_editor_mode") == 0) {
        q.type = robot_core::WsCmdType::SET_EDITOR_MODE;
        q.flag = doc["active"] | false;
    } else if (strcmp(cmd, "set_ui_mode") == 0) {
        q.type = robot_core::WsCmdType::SET_UI_MODE;
        std::strncpy(q.text, doc["mode"] | "DASHBOARD", sizeof(q.text) - 1);
    } else if (strcmp(cmd, "complete_mapping") == 0) {
        q.type = robot_core::WsCmdType::COMPLETE_MAPPING;
    } else if (strcmp(cmd, "start_stationary_scan") == 0) {
        q.type = robot_core::WsCmdType::START_STATIONARY_SCAN;
    } else if (strcmp(cmd, "set_map_type") == 0) {
        q.type = robot_core::WsCmdType::SET_MAP_TYPE;
        q.int_arg = (strcmp(doc["map_type"] | "fixed", "dynamic") == 0) ? 1 : 0;
        q.flag = doc["confirm"] | false;
    } else if (strcmp(cmd, "set_mode") == 0) {
        q.type = robot_core::WsCmdType::SET_MODE;
        q.int_arg = (strcmp(doc["mode"] | "manual", "autonomous") == 0) ? 1 : 0;
        q.flag = doc["confirm"] | false;
    } else if (strcmp(cmd, "pause") == 0) {
        q.type = robot_core::WsCmdType::PAUSE;
    } else if (strcmp(cmd, "resume") == 0) {
        q.type = robot_core::WsCmdType::RESUME;
    } else if (strcmp(cmd, "add_table") == 0) {
        q.type = robot_core::WsCmdType::ADD_TABLE;
        q.f1 = doc["mx"] | (doc["x"] | 0.0f);
        q.f2 = doc["my"] | (doc["y"] | 0.0f);
        const bool has_sx = doc["sx"].is<float>() || doc["sx"].is<int>() ||
                            doc["stop_x"].is<float>() || doc["stop_x"].is<int>();
        const bool has_sy = doc["sy"].is<float>() || doc["sy"].is<int>() ||
                            doc["stop_y"].is<float>() || doc["stop_y"].is<int>();
        q.flag = has_sx && has_sy;
        q.f3 = doc["sx"] | (doc["stop_x"] | q.f1);
        q.f4 = doc["sy"] | (doc["stop_y"] | q.f2);
        q.f5 = doc["sh"] | (doc["stop_heading"] | 0.0f);
        std::strncpy(q.text, doc["name"] | "Table", sizeof(q.text) - 1);
    } else if (strcmp(cmd, "clear_map") == 0) {
        q.type = robot_core::WsCmdType::CLEAR_MAP;
        q.flag = doc["confirm"] | false;
    } else if (strcmp(cmd, "save") == 0) {
        q.type = robot_core::WsCmdType::SAVE;
    } else if (strcmp(cmd, "load") == 0) {
        q.type = robot_core::WsCmdType::LOAD;
    } else if (strcmp(cmd, "test_motors") == 0) {
        q.type = robot_core::WsCmdType::TEST_MOTORS;
        q.flag = doc["stop"] | false;
        q.int_arg = doc["l"] | 0;
        q.f1 = static_cast<float>(doc["r"] | 0);
        q.f2 = static_cast<float>(doc["ms"] | 1500);
    } else if (strcmp(cmd, "test_servo") == 0) {
        q.type = robot_core::WsCmdType::TEST_SERVO;
        q.int_arg = doc["deg"] | 0;
    } else if (strcmp(cmd, "reset_encoders") == 0) {
        q.type = robot_core::WsCmdType::RESET_ENCODERS;
    } else if (strcmp(cmd, "recal_imu") == 0) {
        q.type = robot_core::WsCmdType::RECAL_IMU;
    } else if (strcmp(cmd, "test_buzzer") == 0) {
        q.type = robot_core::WsCmdType::TEST_BUZZER;
    } else if (strcmp(cmd, "apply_tuning") == 0) {
        portENTER_CRITICAL(&g_tuning_mux);
        robot_fw::RuntimeTuning nt = g_has_pending_tuning ? g_pending_tuning : g_tuning;
        if (doc["minPwm"].is<int>()) nt.min_pwm = doc["minPwm"].as<int32_t>();
        if (doc["kp"].is<float>()) nt.pid_kp = doc["kp"].as<float>();
        if (doc["ki"].is<float>()) nt.pid_ki = doc["ki"].as<float>();
        if (doc["drvSpd"].is<float>()) nt.drive_speed_mps = doc["drvSpd"].as<float>();
        if (doc["mapSpd"].is<float>()) nt.mapping_speed_mps = doc["mapSpd"].as<float>();
        if (doc["obsDist"].is<float>()) nt.obstacle_dist_m = doc["obsDist"].as<float>();
        if (doc["gyroGain"].is<float>()) nt.gyro_straight_gain = doc["gyroGain"].as<float>();
        if (doc["driftPen"].is<float>()) nt.loc_drift_penalty = doc["driftPen"].as<float>();
        if (doc["openLoop"].is<bool>()) nt.open_loop_drive = doc["openLoop"].as<bool>();
        if (doc["irLvl"].is<int>()) nt.ir_active_level = doc["irLvl"].as<int32_t>();
        if (doc["lSign"].is<int>()) nt.left_motor_sign = doc["lSign"].as<int32_t>();
        if (doc["rSign"].is<int>()) nt.right_motor_sign = doc["rSign"].as<int32_t>();
        if (doc["imuSign"].is<int>()) nt.imu_gyro_z_sign = doc["imuSign"].as<int32_t>();
        if (doc["motBal"].is<int>() || doc["motBal"].is<float>()) {
            nt.motor_balance_pct = static_cast<int32_t>(lroundf(doc["motBal"].as<float>()));
        }
        if (doc["buzEn"].is<bool>()) nt.buzzer_enabled = doc["buzEn"].as<bool>();
        if (doc["buzTone"].is<bool>()) nt.buzzer_passive_tone = doc["buzTone"].as<bool>();
        g_pending_tuning = nt;
        g_has_pending_tuning = true;
        portEXIT_CRITICAL(&g_tuning_mux);
        q.type = robot_core::WsCmdType::APPLY_TUNING;
        q.flag = doc["save"] | false;
    } else if (strcmp(cmd, "save_tuning") == 0) {
        q.type = robot_core::WsCmdType::SAVE_TUNING;
    } else if (strcmp(cmd, "reset_tuning") == 0) {
        q.type = robot_core::WsCmdType::RESET_TUNING;
    } else if (strcmp(cmd, "set_log_profile") == 0) {
        const char* p = doc["profile"] | "normal";
        if (strcmp(p, "off") == 0) g_log.set_profile(robot_core::LogProfile::OFF);
        else if (strcmp(p, "events") == 0) g_log.set_profile(robot_core::LogProfile::EVENTS);
        else if (strcmp(p, "verbose") == 0) g_log.set_profile(robot_core::LogProfile::VERBOSE);
        else g_log.set_profile(robot_core::LogProfile::NORMAL);
        return;
    } else if (strcmp(cmd, "set_session_name") == 0) {
        g_log.set_session_name(doc["name"] | "session");
        return;
    } else if (strcmp(cmd, "mark") == 0) {
        const char* note = doc["note"] | "";
        char buf[192];
        std::snprintf(buf, sizeof(buf), "\"mark\":\"%s\"", note);
        g_log.log(robot_core::LogLevel::INFO, robot_core::LogType::EVENT, buf);
        return;
    } else {
        return;
    }
    enqueue_cmd(q);
}

void process_core1_commands(uint32_t now_ms) {
    robot_core::WsCommand q;
    for (;;) {
        bool has_cmd = false;
        portENTER_CRITICAL(&g_cmd_mux);
        has_cmd = g_cmd_queue.pop(q);
        portEXIT_CRITICAL(&g_cmd_mux);
        if (!has_cmd) break;

        using T = robot_core::WsCmdType;
        switch (q.type) {
            case T::ESTOP:
                g_manual_v = 0.0f;
                g_manual_omega = 0.0f;
                g_test_motor_active = false;
                g_turn_ctrl.reset();
                g_nav.clear_path();
                g_delivery_avoid = DeliveryAvoidPhase::NONE;
                park_servo_safely(now_ms);
                set_cmd_feedback(true, "E-STOP triggered");
                break;
            case T::CLEAR_ESTOP:
                if (g_safety.clear_estop(q.flag) && g_sm.clear_estop(q.flag)) {
                    g_safety.set_obstacle_detected(false);
                    g_delivery_avoid = DeliveryAvoidPhase::NONE;
                    set_delivery_error("");
                    set_cmd_feedback(true, "E-Stop cleared");
                } else {
                    set_cmd_feedback(false, "Clear E-Stop rejected (not estopped)");
                }
                break;
            case T::RESET_HOME:
                if (q.flag) {
                    g_loc.reset_home();
                    g_safety.set_localization_failed(false);
                    g_sm.clear_localization_error(true);
                    g_manual_v = 0.0f;
                    g_manual_omega = 0.0f;
                    g_turn_ctrl.reset();
                    g_delivery_avoid = DeliveryAvoidPhase::NONE;
                    set_delivery_error("");
                    g_log.log(robot_core::LogLevel::INFO, robot_core::LogType::EVENT, "\"msg\":\"reset_home\"");
                    set_cmd_feedback(true, "Home pose & localization reset");
                }
                break;
            case T::DRIVE: {
                g_test_motor_active = false;
                if (g_editor_mode || g_ui_mode == UiMode::MAP_EDITOR || g_ui_mode == UiMode::AUTO_MAPPING) {
                    g_manual_v = 0.0f;
                    g_manual_omega = 0.0f;
                    g_motors.stop_immediate();
                    set_cmd_feedback(false, (g_ui_mode == UiMode::AUTO_MAPPING)
                        ? "Drive blocked: Autonomous Mapping is stationary"
                        : "Drive blocked: Map Editor Mode active");
                    break;
                }
                const bool stop_cmd = (fabsf(q.f1) <= 0.005f && fabsf(q.f2) <= 0.005f);
                g_manual_v = stop_cmd ? 0.0f : q.f1;
                g_manual_omega = stop_cmd ? 0.0f : q.f2;
                if (stop_cmd) {
                    const auto cs = g_sm.core_state();
                    if (cs == robot_core::CoreState::MANUAL_MAPPING ||
                        cs == robot_core::CoreState::AUTONOMOUS_MAPPING ||
                        cs == robot_core::CoreState::NAVIGATING ||
                        cs == robot_core::CoreState::PLANNING ||
                        cs == robot_core::CoreState::REPLANNING ||
                        cs == robot_core::CoreState::OBSTACLE_DETECTED ||
                        cs == robot_core::CoreState::PAUSED) {
                        park_servo_safely(now_ms);
                        g_turn_ctrl.reset();
                        g_nav.clear_path();
                        g_has_frontier_goal = false;
                        g_delivery_avoid = DeliveryAvoidPhase::NONE;
                        g_safety.set_obstacle_detected(false);
                        g_sm.stop_to_idle();
                        g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                    }
                } else {
                    if (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING) {
                        park_servo_safely(now_ms);
                        g_turn_ctrl.reset();
                        g_nav.clear_path();
                        g_has_frontier_goal = false;
                        g_sm.stop_to_idle();
                        g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                    }
                    // Allow manual reverse (v < 0) to back away from a front-only obstacle.
                    if (q.f1 < -0.005f &&
                        g_sm.core_state() == robot_core::CoreState::OBSTACLE_DETECTED &&
                        g_sm.delivery_state() != robot_core::DeliveryState::NAVIGATING_TO_TABLE &&
                        g_sm.delivery_state() != robot_core::DeliveryState::RETURNING_HOME) {
                        g_safety.set_obstacle_detected(false);
                        g_sm.stop_to_idle();
                    }
                    const auto prev_s = g_sm.core_state();
                    const bool ok = g_sm.start_manual_mapping();
                    if (!ok) {
                        char msg[64];
                        std::snprintf(msg, sizeof(msg), "Drive blocked (%s)", core_state_str(g_sm.core_state()));
                        set_cmd_feedback(false, msg);
                    }
                    if (!ok || prev_s != robot_core::CoreState::MANUAL_MAPPING) {
                        char dbuf[128];
                        std::snprintf(dbuf, sizeof(dbuf),
                                      "\"event\":\"drive_cmd\",\"ok\":%s,\"v\":%.2f,\"w\":%.2f,\"state\":\"%s\"",
                                      ok ? "true" : "false", g_manual_v, g_manual_omega,
                                      core_state_str(g_sm.core_state()));
                        g_log.log(ok ? robot_core::LogLevel::INFO : robot_core::LogLevel::WARN,
                                  robot_core::LogType::EVENT, dbuf);
                    }
                }
                break;
            }
            case T::SCAN:
                if (g_sm.core_state() == robot_core::CoreState::IDLE ||
                    g_sm.core_state() == robot_core::CoreState::ARRIVED ||
                    g_sm.core_state() == robot_core::CoreState::PAUSED) {
                    start_servo_sweep(now_ms, true);
                    set_cmd_feedback(true, "Stationary scan started (-90..+90 deg)");
                } else {
                    char msg[64];
                    std::snprintf(msg, sizeof(msg), "Scan blocked: state is %s", core_state_str(g_sm.core_state()));
                    set_cmd_feedback(false, msg);
                }
                break;
            case T::SET_SERVO_TRIM: {
                const int next_trim = q.flag ? (g_servo.trim_deg() + q.int_arg) : q.int_arg;
                g_servo.set_trim_deg(next_trim);
                g_us.reset_center_channel();
                g_storage.save_servo_trim(g_servo.trim_deg());
                char msg[64];
                std::snprintf(msg, sizeof(msg), "Servo trim set to %d deg", g_servo.trim_deg());
                set_cmd_feedback(true, msg);
                break;
            }
            case T::SET_AUTO_RETURN:
                g_sm.set_auto_return_enabled(q.flag);
                set_cmd_feedback(true, q.flag ? "Auto-return enabled" : "Auto-return disabled");
                break;
            case T::RETURN_HOME: {
                if (g_editor_mode || g_ui_mode == UiMode::MAP_EDITOR || g_ui_mode == UiMode::AUTO_MAPPING) {
                    set_delivery_error("Return Home blocked in current mode");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                if (g_loc.confidence() < robot_config::LOC_CONF_STOP_THRESHOLD) {
                    set_delivery_error("Return Home blocked: localization confidence too low");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                if (g_sm.command_manual_return_home()) {
                    const char* plan_err = nullptr;
                    const float spd = (q.f1 > 0.05f) ? q.f1 : robot_config::TABLE_APPROACH_SPEED_MPS;
                    g_nav.set_max_speed_mps(spd);
                    const NavMapScope scope = resolve_command_nav_scope(q.text);
                    const robot_core::Pose2D home = (scope == NavMapScope::MAPPED_NAV_MAP) ? g_mapped_home_pose : g_home_pose;
                    const robot_core::OccupancyGrid& nav_grid = grid_for_nav_scope(scope);
                    if (scope == NavMapScope::MAPPED_NAV_MAP && nav_grid.is_empty()) {
                        g_sm.stop_to_idle();
                        ++g_nav_failures;
                        set_delivery_error("Mapped Navigation map is empty");
                        set_cmd_feedback(false, g_delivery_error);
                        break;
                    }
                    const bool ok = g_nav.validate_and_plan(nav_grid, g_loc.pose(), home, true, &plan_err);
                    g_sm.on_path_planned(ok);
                    if (ok) {
                        g_nav_scope = scope;
                        g_delivery_goal = home;
                        g_delivery_align_heading = true;
                        g_delivery_replan_attempts = 0;
                        g_delivery_avoid = DeliveryAvoidPhase::NONE;
                        g_stuck_ref_pose = g_loc.pose();
                        g_stuck_ref_ms = now_ms;
                        set_delivery_error("");
                        set_cmd_feedback(true, "Returning Home");
                    } else {
                        ++g_nav_failures;
                        set_delivery_error(plan_err ? plan_err : "Return Home failed: no safe path");
                        set_cmd_feedback(false, g_delivery_error);
                    }
                } else {
                    char msg[64];
                    std::snprintf(msg, sizeof(msg), "Return Home blocked (%s)", core_state_str(g_sm.core_state()));
                    set_delivery_error(msg);
                    set_cmd_feedback(false, msg);
                }
                break;
            }
            case T::GOTO_TABLE: {
                if (g_editor_mode || g_ui_mode == UiMode::MAP_EDITOR || g_ui_mode == UiMode::AUTO_MAPPING) {
                    set_delivery_error("Delivery blocked in current mode");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                if (q.int_arg <= 0) {
                    set_delivery_error("No table selected");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                const NavMapScope scope = resolve_command_nav_scope(q.text);
                const auto& tbl_list = (scope == NavMapScope::MAPPED_NAV_MAP) ? g_mapped_tables : g_tables;
                const robot_fw::TableRecord* target_table = nullptr;
                for (const auto& t : tbl_list) {
                    if (t.id == q.int_arg) {
                        target_table = &t;
                        break;
                    }
                }
                if (!target_table) {
                    set_delivery_error("Selected table not found");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                const auto tray_u = g_tray_ir.last_update();
                const bool expo_demo = q.flag;
                if (!expo_demo) {
                    if (tray_u.fault_active) {
                        g_buzzer.play(robot_fw::BuzzerPattern::WARN_ALERT, now_ms);
                        set_delivery_error("Delivery blocked: tray IR sensor fault");
                        set_cmd_feedback(false, g_delivery_error);
                        break;
                    }
                    if (tray_u.confirmed_state != robot_core::TrayItemState::ITEM_PRESENT) {
                        g_buzzer.play(robot_fw::BuzzerPattern::WARN_ALERT, now_ms);
                        set_delivery_error("Delivery blocked: no item detected on tray");
                        set_cmd_feedback(false, g_delivery_error);
                        break;
                    }
                }
                if (g_loc.confidence() < robot_config::LOC_CONF_STOP_THRESHOLD) {
                    set_delivery_error("Delivery blocked: localization confidence too low");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                const robot_core::OccupancyGrid& nav_grid = grid_for_nav_scope(scope);
                if (scope == NavMapScope::MAPPED_NAV_MAP && nav_grid.is_empty()) {
                    set_delivery_error("Mapped Navigation map is empty");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                const bool started = expo_demo
                    ? g_sm.start_expo_delivery_to_table(target_table->id)
                    : g_sm.start_delivery_to_table(target_table->id);
                if (!started) {
                    char msg[64];
                    std::snprintf(msg, sizeof(msg), "Delivery blocked (%s / %s)",
                                  core_state_str(g_sm.core_state()),
                                  delivery_state_str(g_sm.delivery_state()));
                    set_delivery_error(msg);
                    set_cmd_feedback(false, msg);
                    break;
                }

                const float spd = (q.f1 > 0.05f) ? q.f1 : (expo_demo ? 0.10f : robot_config::TABLE_APPROACH_SPEED_MPS);
                g_nav.set_max_speed_mps(spd);
                const robot_core::Pose2D goal{
                    target_table->stop_x_m,
                    target_table->stop_y_m,
                    target_table->stop_heading_rad};
                const char* plan_err = nullptr;
                const bool ok = g_nav.validate_and_plan(nav_grid, g_loc.pose(), goal, true, &plan_err);
                g_sm.on_path_planned(ok);
                if (ok) {
                    g_nav_scope = scope;
                    g_delivery_goal = goal;
                    g_delivery_align_heading = true;
                    g_delivery_replan_attempts = 0;
                    g_delivery_avoid = DeliveryAvoidPhase::NONE;
                    g_stuck_ref_pose = g_loc.pose();
                    g_stuck_ref_ms = now_ms;
                    set_delivery_error("");
                    g_log.log(robot_core::LogLevel::INFO, robot_core::LogType::EVENT, "\"msg\":\"delivery_started\"");
                    set_cmd_feedback(true, "Delivery started");
                } else {
                    ++g_nav_failures;
                    set_delivery_error(plan_err ? plan_err : "Delivery failed: no safe path");
                    set_cmd_feedback(false, g_delivery_error);
                }
                break;
            }
            case T::SET_MAP_TYPE: {
                const bool stopped = (g_sm.core_state() == robot_core::CoreState::IDLE ||
                                      g_sm.core_state() == robot_core::CoreState::ARRIVED ||
                                      g_sm.core_state() == robot_core::CoreState::PAUSED);
                const auto next = (q.int_arg == 1) ? robot_core::MapType::DYNAMIC : robot_core::MapType::FIXED;
                const char* err = nullptr;
                const bool ok = g_map.set_map_type(next, stopped, q.flag, &err);
                set_cmd_feedback(ok, ok ? "Map type updated" : (err ? err : "Map type change rejected"));
                break;
            }
            case T::SET_MODE: {
                const auto next = (q.int_arg == 1) ? robot_core::MappingMode::AUTONOMOUS
                                                   : robot_core::MappingMode::MANUAL;
                const bool stopped = (g_sm.core_state() == robot_core::CoreState::IDLE ||
                                      g_sm.core_state() == robot_core::CoreState::ARRIVED ||
                                      g_sm.core_state() == robot_core::CoreState::PAUSED ||
                                      (next == robot_core::MappingMode::MANUAL &&
                                       g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING));
                const char* err = nullptr;
                if (g_map.set_mapping_mode(next, stopped, g_loc.confidence(), q.flag, &err)) {
                    if (next == robot_core::MappingMode::AUTONOMOUS) {
                        if (g_us.any_sensor_timed_out(now_ms, robot_config::US_FAULT_TIMEOUT_MS)) {
                            g_auto_phase = AutoMapPhase::SENSOR_ERROR;
                            g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                            set_cmd_feedback(false, "Autonomous rejected: ultrasonic sensor offline");
                            break;
                        }
                        if (g_sm.core_state() == robot_core::CoreState::ARRIVED) {
                            g_sm.stop_to_idle();
                        }
                        g_test_motor_active = false;
                        g_manual_v = 0.0f;
                        g_manual_omega = 0.0f;
                        g_motors.stop_immediate();
                        g_nav.clear_path();
                        g_explorer.reset();
                        g_turn_ctrl.reset();
                        g_has_frontier_goal = false;
                        g_auto_turn_attempts = 0;
                        g_auto_fail_streak = 0;
                        g_auto_valid_rays = 0;
                        g_auto_invalid_rays = 0;
                        g_auto_sweeps = 0;
                        set_avoid_dir("none");
                        g_auto_phase = AutoMapPhase::SWEEP;
                        const bool ok = g_sm.start_autonomous_mapping(
                            g_loc.confidence(), robot_config::LOC_CONF_STOP_THRESHOLD);
                        if (ok) {
                            start_servo_sweep(now_ms, false);
                            set_cmd_feedback(true, "Autonomous mapping started: scanning & exploring...");
                        } else {
                            g_auto_phase = AutoMapPhase::INCOMPLETE;
                            g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                            set_cmd_feedback(false, "Autonomous mapping rejected");
                        }
                    } else {
                        park_servo_safely(now_ms);
                        g_motors.stop_immediate();
                        g_turn_ctrl.reset();
                        g_nav.clear_path();
                        g_has_frontier_goal = false;
                        g_auto_phase = AutoMapPhase::READY;
                        if (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING) {
                            g_sm.stop_to_idle();
                        }
                        set_cmd_feedback(true, "Switched to Manual Mapping mode");
                    }
                } else {
                    set_cmd_feedback(false, err ? err : "Mode change rejected");
                }
                break;
            }
            case T::PAUSE:
                if (g_sm.pause()) set_cmd_feedback(true, "Paused");
                else set_cmd_feedback(false, "Pause rejected in current state");
                break;
            case T::RESUME:
                if (g_sm.resume()) set_cmd_feedback(true, "Resumed");
                else set_cmd_feedback(false, "Resume rejected (not paused)");
                break;
            case T::ADD_TABLE: {
                robot_fw::TableRecord tr;
                int32_t max_id = 0;
                for (const auto& existing : g_tables) {
                    if (existing.id > max_id) max_id = existing.id;
                }
                tr.id = max_id + 1;
                tr.name = (q.text[0] != '\0') ? q.text : "Table";
                tr.marker_x_m = q.f1;
                tr.marker_y_m = q.f2;

                if (q.flag && (fabsf(q.f3 - q.f1) > 0.02f || fabsf(q.f4 - q.f2) > 0.02f)) {
                    tr.stop_x_m = q.f3;
                    tr.stop_y_m = q.f4;
                    tr.stop_heading_rad = (fabsf(q.f5) > 0.001f)
                        ? q.f5
                        : std::atan2(tr.marker_y_m - tr.stop_y_m, tr.marker_x_m - tr.stop_x_m);
                } else {
                    // Separate table marker from robot safe stopping position by robot footprint + standoff.
                    const float dist = std::hypot(tr.marker_x_m, tr.marker_y_m);
                    const float standoff = robot_config::ROBOT_RADIUS_M + 0.16f;
                    if (dist > standoff + 0.05f) {
                        const float ux = tr.marker_x_m / dist;
                        const float uy = tr.marker_y_m / dist;
                        tr.stop_x_m = tr.marker_x_m - standoff * ux;
                        tr.stop_y_m = tr.marker_y_m - standoff * uy;
                        tr.stop_heading_rad = std::atan2(uy, ux);
                    } else {
                        tr.stop_x_m = tr.marker_x_m;
                        tr.stop_y_m = tr.marker_y_m;
                        tr.stop_heading_rad = q.f5;
                    }
                }
                g_tables.push_back(tr);
                const bool ok = g_storage.save_tables(g_tables);
                sync_tables_snapshot();
                set_cmd_feedback(ok, ok ? "Table & safe stop pose saved" : "Failed saving table");
                break;
            }
            case T::CLEAR_MAP:
                if (q.flag) {
                    if (g_ui_mode == UiMode::MAPPED_NAV) {
                        g_mapped_nav_grid.clear();
                    } else if (g_ui_mode == UiMode::ROBOT_DEMO || g_ui_mode == UiMode::MAP_EDITOR) {
                        g_demo_grid.clear();
                    } else {
                        g_map.clear_map(true);
                        g_auto_valid_rays = 0;
                        g_auto_invalid_rays = 0;
                        g_auto_sweeps = 0;
                        g_auto_phase = AutoMapPhase::READY;
                    }
                    g_explorer.reset();
                    g_nav.clear_path();
                    g_request_full_map_sync.store(true);
                    set_cmd_feedback(true, "Map cleared");
                }
                break;
            case T::SAVE: {
                bool m_ok = false;
                if (g_ui_mode == UiMode::MAPPED_NAV) {
                    m_ok = g_storage.save_mapped_nav_map(g_mapped_nav_grid) &&
                           g_storage.save_mapped_tables(g_mapped_tables);
                    set_cmd_feedback(m_ok, m_ok ? "Mapped nav map saved to flash" : "Save to flash failed");
                } else if (g_ui_mode == UiMode::ROBOT_DEMO || g_ui_mode == UiMode::MAP_EDITOR) {
                    m_ok = g_storage.save_demo_map(g_demo_grid) && g_storage.save_tables(g_tables);
                    set_cmd_feedback(m_ok, m_ok ? "Demo map saved to flash" : "Save to flash failed");
                } else {
                    m_ok = g_storage.save_map(g_map.grid());
                    if (m_ok) g_has_saved_auto_map.store(true);
                    set_cmd_feedback(m_ok, m_ok ? "Autonomous map saved to flash (/map.bin)" : "Save to flash failed");
                }
                break;
            }
            case T::LOAD: {
                bool m_ok = false;
                if (g_ui_mode == UiMode::MAPPED_NAV) {
                    m_ok = g_storage.load_mapped_nav_map(g_mapped_nav_grid) &&
                           g_storage.load_mapped_tables(g_mapped_tables);
                    sync_tables_snapshot(true);
                } else if (g_ui_mode == UiMode::ROBOT_DEMO || g_ui_mode == UiMode::MAP_EDITOR) {
                    m_ok = g_storage.load_demo_map(g_demo_grid) && g_storage.load_tables(g_tables);
                    sync_tables_snapshot(false);
                } else {
                    m_ok = g_storage.load_map(g_map.grid());
                }
                g_request_full_map_sync.store(true);
                set_cmd_feedback(m_ok, m_ok ? "Map loaded from flash" : "No saved map in flash");
                break;
            }
            case T::TEST_MOTORS: {
                if (q.flag || (q.int_arg == 0 && fabsf(q.f1) < 1.0f)) {
                    g_test_motor_active = false;
                    g_test_left_pwm = 0;
                    g_test_right_pwm = 0;
                    g_motors.stop_immediate();
                    set_cmd_feedback(true, "Bench motor test stopped");
                } else if (g_safety.is_estopped() || g_sm.core_state() == robot_core::CoreState::EMERGENCY_STOP) {
                    set_cmd_feedback(false, "Motor test blocked: E-Stop active");
                } else {
                    if (g_sm.core_state() != robot_core::CoreState::IDLE &&
                        g_sm.core_state() != robot_core::CoreState::PAUSED) {
                        g_sm.stop_to_idle();
                    }
                    g_manual_v = 0.0f;
                    g_manual_omega = 0.0f;
                    g_test_left_pwm = std::max(-255, std::min(255, static_cast<int>(q.int_arg)));
                    g_test_right_pwm = std::max(-255, std::min(255, static_cast<int>(lroundf(q.f1))));
                    const uint32_t dur = static_cast<uint32_t>(clampf_val(q.f2, 100.0f, 5000.0f));
                    g_test_motor_until_ms = now_ms + dur;
                    g_test_motor_active = true;
                    char msg[64];
                    std::snprintf(msg, sizeof(msg), "Motor test L=%d R=%d (%lu ms)",
                                  g_test_left_pwm, g_test_right_pwm, static_cast<unsigned long>(dur));
                    set_cmd_feedback(true, msg);
                }
                break;
            }
            case T::TEST_SERVO: {
                g_scan_active = false;
                g_servo.set_angle_deg(q.int_arg);
                g_us.reset_center_channel();
                g_test_servo_until_ms = now_ms + 4000;
                char msg[64];
                std::snprintf(msg, sizeof(msg), "Servo test -> %d deg", g_servo.current_angle_deg());
                set_cmd_feedback(true, msg);
                break;
            }
            case T::RESET_ENCODERS:
                g_encoders.reset_counters();
                set_cmd_feedback(true, "Encoder counters reset to 0 / 0");
                break;
            case T::RECAL_IMU: {
                g_motors.stop_immediate();
                g_safety.feed_watchdog_after_safety_check(true);
                if (!g_imu.is_online()) {
                    g_imu.begin();
                }
                const bool ok = g_imu.calibrate_bias(150);
                g_safety.feed_watchdog_after_safety_check(true);
                g_safety.set_imu_ready(ok);
                g_sm.set_imu_ready(ok);
                if (ok) {
                    g_safety.release_startup_lockout();
                    g_loc.reset_home();
                    g_safety.set_localization_failed(false);
                    g_sm.clear_localization_error(true);
                }
                set_cmd_feedback(ok, ok ? "IMU bias recalibrated & home reset" : "IMU recalibration failed");
                break;
            }
            case T::TEST_BUZZER: {
                g_buzzer.play(robot_fw::BuzzerPattern::TEST_BEEP, now_ms);
                set_cmd_feedback(true, g_buzzer.enabled()
                    ? "Buzzer test chirp triggered (GPIO 41)"
                    : "Buzzer is muted in Settings");
                break;
            }
            case T::APPLY_TUNING: {
                robot_fw::RuntimeTuning nt = g_tuning;
                portENTER_CRITICAL(&g_tuning_mux);
                if (g_has_pending_tuning) {
                    nt = g_pending_tuning;
                    g_has_pending_tuning = false;
                }
                portEXIT_CRITICAL(&g_tuning_mux);
                apply_tuning_core1(nt);
                if (q.flag) {
                    const bool saved = g_storage.save_tuning(g_tuning);
                    set_cmd_feedback(saved, saved ? "Tuning applied & saved to flash" : "Applied (flash save failed)");
                } else {
                    set_cmd_feedback(true, "Tuning applied live");
                }
                break;
            }
            case T::SAVE_TUNING: {
                const bool saved = g_storage.save_tuning(g_tuning);
                set_cmd_feedback(saved, saved ? "Tuning saved to flash" : "Save tuning failed");
                break;
            }
            case T::RESET_TUNING: {
                robot_fw::RuntimeTuning def;
                apply_tuning_core1(def);
                g_storage.save_tuning(g_tuning);
                set_cmd_feedback(true, "Tuning reset to defaults");
                break;
            }
            case T::SET_START_POSE: {
                if (q.flag) {
                    g_manual_v = 0.0f;
                    g_manual_omega = 0.0f;
                    g_motors.stop_immediate();
                    g_loc.set_start_pose(q.f1, q.f2, q.f3);
                    g_imu.reset_heading(q.f3);
                    g_safety.set_localization_failed(false);
                    g_sm.clear_localization_error(true);
                    g_nav.clear_path();
                    char msg[64];
                    std::snprintf(msg, sizeof(msg), "Start pose set (%.2f, %.2f, %.2f)", q.f1, q.f2, q.f3);
                    set_cmd_feedback(true, msg);
                }
                break;
            }
            case T::PLAN_TABLE: {
                const NavMapScope scope = resolve_command_nav_scope(q.text);
                const auto& tbl_list = (scope == NavMapScope::MAPPED_NAV_MAP) ? g_mapped_tables : g_tables;
                const robot_fw::TableRecord* target_table = nullptr;
                for (const auto& t : tbl_list) {
                    if (t.id == q.int_arg) {
                        target_table = &t;
                        break;
                    }
                }
                if (!target_table) {
                    g_nav.clear_path();
                    set_delivery_error("Selected table not found");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                const robot_core::OccupancyGrid& nav_grid = grid_for_nav_scope(scope);
                if (scope == NavMapScope::MAPPED_NAV_MAP && nav_grid.is_empty()) {
                    g_nav.clear_path();
                    set_delivery_error("Mapped Navigation map is empty");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                const robot_core::Pose2D goal{
                    target_table->stop_x_m,
                    target_table->stop_y_m,
                    target_table->stop_heading_rad};
                const char* plan_err = nullptr;
                const bool ok = g_nav.validate_and_plan(nav_grid, g_loc.pose(), goal, true, &plan_err);
                if (ok) {
                    set_delivery_error("");
                    char msg[64];
                    std::snprintf(msg, sizeof(msg), "Path ready to %s (%.2f m)",
                                  target_table->code.empty() ? target_table->name.c_str() : target_table->code.c_str(),
                                  g_nav.planned_distance_m());
                    set_cmd_feedback(true, msg);
                } else {
                    g_nav.clear_path();
                    set_delivery_error(plan_err ? plan_err : "No valid A* path");
                    set_cmd_feedback(false, g_delivery_error);
                }
                break;
            }
            case T::PLAN_HOME: {
                const NavMapScope scope = resolve_command_nav_scope(q.text);
                const robot_core::OccupancyGrid& nav_grid = grid_for_nav_scope(scope);
                const robot_core::Pose2D home = (scope == NavMapScope::MAPPED_NAV_MAP) ? g_mapped_home_pose : g_home_pose;
                if (scope == NavMapScope::MAPPED_NAV_MAP && nav_grid.is_empty()) {
                    g_nav.clear_path();
                    set_delivery_error("Mapped Navigation map is empty");
                    set_cmd_feedback(false, g_delivery_error);
                    break;
                }
                const char* plan_err = nullptr;
                const bool ok = g_nav.validate_and_plan(nav_grid, g_loc.pose(), home, true, &plan_err);
                if (ok) {
                    set_delivery_error("");
                    char msg[64];
                    std::snprintf(msg, sizeof(msg), "Home route ready (%.2f m)", g_nav.planned_distance_m());
                    set_cmd_feedback(true, msg);
                } else {
                    g_nav.clear_path();
                    set_delivery_error(plan_err ? plan_err : "No valid path to Home");
                    set_cmd_feedback(false, g_delivery_error);
                }
                break;
            }
            case T::SET_EDITOR_MODE: {
                g_editor_mode = q.flag;
                if (g_editor_mode) {
                    g_ui_mode = UiMode::MAP_EDITOR;
                    g_nav_scope = NavMapScope::SENSOR_MAP;
                    g_manual_v = 0.0f;
                    g_manual_omega = 0.0f;
                    g_test_motor_active = false;
                    g_motors.stop_immediate();
                    park_servo_safely(now_ms);
                    g_turn_ctrl.reset();
                    g_nav.clear_path();
                    g_has_frontier_goal = false;
                    g_delivery_avoid = DeliveryAvoidPhase::NONE;
                    if (g_sm.core_state() != robot_core::CoreState::EMERGENCY_STOP) {
                        g_sm.stop_to_idle();
                    }
                    g_request_full_map_sync.store(true);
                    set_cmd_feedback(true, "Map Editor Mode active (motors disabled)");
                } else {
                    set_cmd_feedback(true, "Map Editor closed");
                }
                break;
            }
            case T::SET_UI_MODE: {
                UiMode next = UiMode::DASHBOARD;
                if (strcmp(q.text, "AUTO_MAPPING") == 0) next = UiMode::AUTO_MAPPING;
                else if (strcmp(q.text, "MAP_EDITOR") == 0) next = UiMode::MAP_EDITOR;
                else if (strcmp(q.text, "ROBOT_DEMO") == 0) next = UiMode::ROBOT_DEMO;
                else if (strcmp(q.text, "MAPPED_NAV") == 0) next = UiMode::MAPPED_NAV;
                else if (strcmp(q.text, "MANUAL") == 0) next = UiMode::MANUAL;
                else if (strcmp(q.text, "SETTINGS") == 0) next = UiMode::SETTINGS;

                const bool leaving_nav = ((g_ui_mode == UiMode::ROBOT_DEMO || g_ui_mode == UiMode::MAPPED_NAV) &&
                                          next != g_ui_mode);
                const bool leaving_auto = (g_ui_mode == UiMode::AUTO_MAPPING && next != UiMode::AUTO_MAPPING);
                g_ui_mode = next;
                g_editor_mode = (next == UiMode::MAP_EDITOR);

                if (leaving_nav || leaving_auto || next == UiMode::MAP_EDITOR) {
                    // Always stop robot safely when switching away from active mode or entering Map Editor
                    g_manual_v = 0.0f;
                    g_manual_omega = 0.0f;
                    g_test_motor_active = false;
                    g_nav_scope = NavMapScope::SENSOR_MAP;
                    g_motors.stop_immediate();
                    g_turn_ctrl.reset();
                    g_nav.clear_path();
                    g_has_frontier_goal = false;
                    g_delivery_avoid = DeliveryAvoidPhase::NONE;
                    park_servo_safely(now_ms);
                    if (leaving_auto) {
                        g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                        g_auto_phase = AutoMapPhase::READY;
                    }
                    if (g_sm.core_state() != robot_core::CoreState::EMERGENCY_STOP &&
                        g_sm.core_state() != robot_core::CoreState::IDLE &&
                        g_sm.core_state() != robot_core::CoreState::ARRIVED) {
                        g_sm.stop_to_idle();
                    }
                }
                if (next == UiMode::AUTO_MAPPING) {
                    if (g_auto_phase == AutoMapPhase::COMPLETED || g_auto_phase == AutoMapPhase::INCOMPLETE) {
                        g_auto_phase = AutoMapPhase::READY;
                    }
                }
                g_request_full_map_sync.store(true);
                break;
            }
            case T::START_STATIONARY_SCAN: {
                if (g_ui_mode == UiMode::MAP_EDITOR) {
                    set_cmd_feedback(false, "Scan blocked in Map Editor");
                    break;
                }
                if (g_us.any_sensor_timed_out(now_ms, robot_config::US_FAULT_TIMEOUT_MS)) {
                    g_auto_phase = AutoMapPhase::SENSOR_ERROR;
                    set_cmd_feedback(false, "SENSOR ERROR: check ultrasonic sensors");
                    break;
                }
                g_manual_v = 0.0f;
                g_manual_omega = 0.0f;
                g_motors.stop_immediate();
                if (g_sm.core_state() != robot_core::CoreState::AUTONOMOUS_MAPPING) {
                    g_map.set_mapping_mode(robot_core::MappingMode::AUTONOMOUS, true, g_loc.confidence(), true, nullptr);
                    g_sm.start_autonomous_mapping(g_loc.confidence(), robot_config::LOC_CONF_STOP_THRESHOLD);
                }
                g_auto_turn_attempts = 0;
                g_auto_fail_streak = 0;
                g_auto_phase = AutoMapPhase::SWEEP;
                start_servo_sweep(now_ms, false);
                set_cmd_feedback(true, "Autonomous mapping started: scanning & exploring...");
                break;
            }
            case T::COMPLETE_MAPPING: {
                park_servo_safely(now_ms);
                g_motors.stop_immediate();
                if (g_us.any_sensor_timed_out(now_ms, robot_config::US_FAULT_TIMEOUT_MS)) {
                    g_auto_phase = AutoMapPhase::SENSOR_ERROR;
                    set_cmd_feedback(false, "SENSOR ERROR: ultrasonic fault prevents completion");
                    break;
                }
                if (g_auto_valid_rays == 0 && g_map.grid().is_empty()) {
                    g_auto_phase = AutoMapPhase::INCOMPLETE;
                    set_cmd_feedback(false, "MAPPING INCOMPLETE: run a stationary scan first");
                    break;
                }
                g_auto_phase = AutoMapPhase::SAVING;
                const bool saved = g_storage.save_map(g_map.grid());
                if (saved) g_has_saved_auto_map.store(true);
                g_sm.stop_to_idle();
                g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                if (saved) {
                    g_auto_phase = AutoMapPhase::COMPLETED;
                    set_cmd_feedback(true, "MAPPING COMPLETED");
                } else {
                    g_auto_phase = AutoMapPhase::INCOMPLETE;
                    set_cmd_feedback(false, "Failed saving sensor map to flash");
                }
                break;
            }
            case T::SYNC_MAP: {
                StagedMapSync staged;
                if (g_map_sync_mutex && xSemaphoreTake(g_map_sync_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    if (g_staged_map.valid) {
                        staged = std::move(g_staged_map);
                        g_staged_map.valid = false;
                    }
                    xSemaphoreGive(g_map_sync_mutex);
                }
                if (staged.valid) {
                    // Stop active delivery navigation when a navigation map changes; never touch sensor g_map
                    g_manual_v = 0.0f;
                    g_manual_omega = 0.0f;
                    g_motors.stop_immediate();
                    g_nav.clear_path();
                    g_turn_ctrl.reset();
                    g_nav_scope = NavMapScope::SENSOR_MAP;
                    if (g_sm.core_state() != robot_core::CoreState::EMERGENCY_STOP &&
                        g_sm.core_state() != robot_core::CoreState::IDLE &&
                        g_sm.core_state() != robot_core::CoreState::ARRIVED &&
                        g_sm.core_state() != robot_core::CoreState::AUTONOMOUS_MAPPING) {
                        g_sm.stop_to_idle();
                    }
                    auto& dst_grid = staged.target_mapped ? g_mapped_nav_grid : g_demo_grid;
                    auto& dst_tables = staged.target_mapped ? g_mapped_tables : g_tables;
                    auto& dst_home = staged.target_mapped ? g_mapped_home_pose : g_home_pose;
                    const bool ok = dst_grid.load_from_buffer(staged.hdr, staged.cells);
                    if (ok) {
                        dst_tables = std::move(staged.tables);
                        dst_home = staged.home;
                        sync_tables_snapshot(staged.target_mapped);
                        if (staged.has_start_pose && staged.apply_start_pose) {
                            g_loc.set_start_pose(staged.start_pose.x, staged.start_pose.y, staged.start_pose.heading);
                            g_imu.reset_heading(staged.start_pose.heading);
                            g_safety.set_localization_failed(false);
                            g_sm.clear_localization_error(true);
                        }
                        if (staged.save_to_flash) {
                            if (staged.target_mapped) {
                                g_storage.save_mapped_nav_map(g_mapped_nav_grid);
                                g_storage.save_mapped_tables(g_mapped_tables);
                                g_storage.save_mapped_home_pose(g_mapped_home_pose.x, g_mapped_home_pose.y, g_mapped_home_pose.heading);
                                if (!staged.raw_expo_json.empty()) {
                                    g_storage.save_raw_file("/mapped_nav_map.json", staged.raw_expo_json);
                                }
                            } else {
                                g_storage.save_demo_map(g_demo_grid);
                                g_storage.save_tables(g_tables);
                                g_storage.save_home_pose(g_home_pose.x, g_home_pose.y, g_home_pose.heading);
                                if (!staged.raw_expo_json.empty()) {
                                    g_storage.save_raw_file("/expo_map.json", staged.raw_expo_json);
                                }
                            }
                        }
                        if (!staged.save_as_name.empty() && !staged.raw_expo_json.empty()) {
                            std::string path = "/maps/" + staged.save_as_name + ".json";
                            g_storage.save_raw_file(path.c_str(), staged.raw_expo_json);
                        }
                        g_request_full_map_sync.store(true);
                        if (staged.target_mapped) {
                            set_cmd_feedback(true, staged.save_to_flash ? "Mapped nav map saved to flash" : "Mapped nav map synced");
                        } else {
                            set_cmd_feedback(true, staged.save_to_flash ? "Demo map saved to ESP32 flash" : "Demo map synced to ESP32");
                        }
                    } else {
                        set_cmd_feedback(false, "Map sync failed: invalid grid dimensions");
                    }
                }
                break;
            }
            default:
                break;
        }
    }
}

void finish_autonomous_sweep(uint32_t now_ms) {
    park_servo_safely(now_ms);
    ++g_auto_sweeps;
    // Ensure the robot's physical standing footprint is marked free (forward-mounted sensors
    // start rays ahead of pose center, leaving (x, y) unknown otherwise).
    g_map.grid().mark_footprint_free(g_loc.pose().x, g_loc.pose().y, robot_config::ROBOT_RADIUS_M + 0.02f);
    if (g_us.any_sensor_timed_out(now_ms, robot_config::US_FAULT_TIMEOUT_MS)) {
        g_auto_phase = AutoMapPhase::SENSOR_ERROR;
        g_sm.stop_to_idle();
        g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
        g_motors.stop_immediate();
        g_has_frontier_goal = false;
        ++g_nav_failures;
        set_cmd_feedback(false, "SENSOR ERROR: ultrasonic timeout during scan");
        return;
    }
    if (g_sweep_valid_rays < 2) {
        g_auto_phase = AutoMapPhase::INCOMPLETE;
        g_sm.stop_to_idle();
        g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
        g_motors.stop_immediate();
        g_has_frontier_goal = false;
        ++g_nav_failures;
        set_cmd_feedback(false, "Mapping incomplete: ultrasonic sweep yielded no valid echoes");
        return;
    }

    if (g_auto_phase == AutoMapPhase::AVOID_SCAN) {
        robot_core::FrontierTarget ft;
        if (g_explorer.select_next_frontier(g_map.grid(), g_loc.pose(), ft)) {
            g_nav.set_path(ft.path);
            g_active_frontier_goal = ft.goal;
            g_has_frontier_goal = true;
            g_auto_phase = AutoMapPhase::DRIVE;
            g_auto_drive_start_ms = now_ms;
            g_auto_drive_start_pose = g_loc.pose();
            g_stuck_ref_pose = g_loc.pose();
            g_stuck_ref_ms = now_ms;
            g_auto_turn_attempts = 0;
            set_avoid_dir("replan");
            return;
        }
        const int dir = choose_verified_avoid_direction(now_ms);
        if (dir == 0) {
            set_avoid_dir("blocked");
            g_auto_phase = AutoMapPhase::INCOMPLETE;
            g_sm.stop_to_idle();
            g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
            g_motors.stop_immediate();
            g_has_frontier_goal = false;
            ++g_nav_failures;
            set_cmd_feedback(false, "Exploration blocked: no verified safe direction");
            return;
        }
        set_avoid_dir((dir > 0) ? "left" : "right");
        g_auto_phase = AutoMapPhase::AVOID_TURN;
        const float avoid_rad = static_cast<float>(dir) * 1.5707963f;
        g_turn_ctrl.start_relative(avoid_rad, g_loc.pose().heading, now_ms);
        g_target_heading_rad = g_turn_ctrl.target_heading_rad();
        return;
    }

    // Normal AutoMapPhase::SWEEP completion -> pick next frontier and drive there
    robot_core::FrontierTarget ft;
    if (g_explorer.select_next_frontier(g_map.grid(), g_loc.pose(), ft)) {
        g_nav.set_path(ft.path);
        g_active_frontier_goal = ft.goal;
        g_has_frontier_goal = true;
        g_auto_phase = AutoMapPhase::DRIVE;
        g_auto_drive_start_ms = now_ms;
        g_auto_drive_start_pose = g_loc.pose();
        g_stuck_ref_pose = g_loc.pose();
        g_stuck_ref_ms = now_ms;
        g_auto_turn_attempts = 0;
        set_avoid_dir("none");
        return;
    }

    // Rotate to inspect unknown rear hemisphere before declaring exploration finished
    if (g_auto_turn_attempts < 2 &&
        robot_fw::ExplorerController::has_unknown_rear_cells(g_map.grid(), g_loc.pose())) {
        const int dir = choose_verified_avoid_direction(now_ms);
        if (dir != 0) {
            ++g_auto_turn_attempts;
            set_avoid_dir((dir > 0) ? "left" : "right");
            g_auto_phase = AutoMapPhase::TURN_SCAN;
            g_turn_ctrl.start_relative(static_cast<float>(dir) * 2.0943951f, g_loc.pose().heading, now_ms);
            g_target_heading_rad = g_turn_ctrl.target_heading_rad();
            return;
        }
    }

    int n_free = 0, n_occ = 0;
    const auto& gr = g_map.grid();
    for (int gy = 0; gy < gr.height_cells(); ++gy) {
        for (int gx = 0; gx < gr.width_cells(); ++gx) {
            if (gr.is_free(gx, gy)) ++n_free;
            else if (gr.is_occupied(gx, gy)) ++n_occ;
        }
    }
    g_sm.stop_to_idle();
    g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
    g_motors.stop_immediate();
    g_has_frontier_goal = false;

    if (n_free < 15) {
        g_auto_phase = AutoMapPhase::INCOMPLETE;
        ++g_nav_failures;
        set_cmd_feedback(false, "Exploration incomplete: insufficient navigable free space");
    } else {
        g_auto_phase = AutoMapPhase::READY;
        char dbuf[80];
        std::snprintf(dbuf, sizeof(dbuf),
                      "Frontier exploration finished (%d free, %d occ). Press Complete Mapping to save.",
                      n_free, n_occ);
        set_cmd_feedback(true, dbuf);
    }
}

void finish_delivery_avoid_scan(uint32_t now_ms) {
    park_servo_safely(now_ms);
    g_delivery_avoid = DeliveryAvoidPhase::NONE;
    g_safety.set_obstacle_detected(false);

    if (g_sweep_valid_rays < 2) {
        g_sm.on_replan_result(false);
        ++g_nav_failures;
        set_delivery_error("Delivery blocked: obstacle scan yielded no valid echoes");
        set_cmd_feedback(false, g_delivery_error);
        return;
    }

    if (!g_sm.request_replan()) {
        g_sm.on_replan_result(false);
        ++g_nav_failures;
        set_delivery_error("Delivery blocked: replan rejected in current state");
        set_cmd_feedback(false, g_delivery_error);
        return;
    }

    const char* plan_err = nullptr;
    const bool ok = g_nav.validate_and_plan(
        active_nav_grid(), g_loc.pose(), g_delivery_goal, g_delivery_align_heading, &plan_err);
    g_sm.on_replan_result(ok);
    if (ok) {
        g_stuck_ref_pose = g_loc.pose();
        g_stuck_ref_ms = now_ms;
        set_avoid_dir("replan");
        set_cmd_feedback(true, "Obstacle avoided: route replanned");
    } else {
        ++g_nav_failures;
        set_avoid_dir("blocked");
        set_delivery_error(plan_err ? plan_err : "Delivery blocked: no safe path around obstacle");
        set_cmd_feedback(false, g_delivery_error);
    }
}

void control_safety_task(void* /*arg*/) {
    g_safety.init_task_watchdog();
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(robot_config::MOTOR_PID_INTERVAL_MS);
    uint32_t last_ms = millis();
    uint32_t last_periodic_log_ms = 0;

    for (;;) {
        vTaskDelayUntil(&last_wake, period);
        const uint32_t now = millis();
        const float dt = static_cast<float>(now - last_ms) * 0.001f;
        last_ms = now;

        process_core1_commands(now);

        const bool at_rest_long = (g_rest_since_ms != 0) && (now - g_rest_since_ms > 600);
        const auto imu_s = g_imu.update(dt, at_rest_long);
        if (imu_s.ok) {
            g_imu_dt_ms = (g_last_imu_ok_ms > 0 && now >= g_last_imu_ok_ms)
                              ? (now - g_last_imu_ok_ms)
                              : robot_config::MOTOR_PID_INTERVAL_MS;
            g_last_imu_ok_ms = (now != 0) ? now : 1;
            g_last_imu_bias_rps = imu_s.bias_rps;
            g_imu_stale = false;
        } else {
            g_imu_stale = (g_last_imu_ok_ms == 0) || ((now - g_last_imu_ok_ms) > 250);
        }
        const auto enc_s = g_encoders.sample(g_motors.left_dir(), g_motors.right_dir(), dt);
        g_loc.update(enc_s, enc_s.eff_left_dir, enc_s.eff_right_dir, imu_s);
        const bool moving_now = g_motors.left_dir() != 0 || g_motors.right_dir() != 0 ||
                                enc_s.delta_left_ticks > 0 || enc_s.delta_right_ticks > 0;
        if (moving_now) g_rest_since_ms = 0;
        else if (g_rest_since_ms == 0) g_rest_since_ms = (now != 0) ? now : 1;

        bool enc_meas_ok[2] = {true, true};
        {
            const uint32_t ticks_now[2] = {enc_s.total_left_ticks, enc_s.total_right_ticks};
            const int pwm_now[2] = {static_cast<int>(g_motors.left_pwm()), static_cast<int>(g_motors.right_pwm())};
            for (int w = 0; w < 2; ++w) {
                if (ticks_now[w] != g_enc_prev_ticks[w] || pwm_now[w] < g_tuning.min_pwm) {
                    g_enc_last_change_ms[w] = now;
                }
                g_enc_prev_ticks[w] = ticks_now[w];
                enc_meas_ok[w] = (now - g_enc_last_change_ms[w]) < 700;
            }
        }
        const float live_gyro_z = imu_s.ok ? (imu_s.raw_gyro_z_rps - imu_s.bias_rps) : 0.0f;

        robot_fw::UltrasonicReading us_r;
        const float servo_rad = static_cast<float>(g_servo.effective_angle_deg()) * 0.01745329f;
        const bool us_new = g_us.poll(now, servo_rad, us_r);
        const bool stationary_now = !moving_now && (fabsf(live_gyro_z) < 0.12f);

        if (g_scan_active) {
            const bool can_sweep =
                g_scan_is_manual ||
                (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING &&
                 (g_auto_phase == AutoMapPhase::SWEEP || g_auto_phase == AutoMapPhase::AVOID_SCAN)) ||
                (g_delivery_avoid == DeliveryAvoidPhase::LOCAL_SCAN);

            if (!can_sweep) {
                park_servo_safely(now);
            } else {
                const auto raw_c = g_us.latest(robot_fw::UltrasonicId::CENTER);
                const auto filt_c = g_us.filtered(robot_fw::UltrasonicId::CENTER, now);
                if (us_new && us_r.id == robot_fw::UltrasonicId::CENTER &&
                    now >= g_scan_settled_at_ms &&
                    raw_c.timestamp_ms >= g_scan_settled_at_ms) {
                    ++g_scan_angle_samples;
                }

                const bool confirmed_ok_or_oor =
                    (g_us.confirmed_sample_count(robot_fw::UltrasonicId::CENTER) >= 2) &&
                    (filt_c.status == robot_fw::UltrasonicStatus::OK ||
                     filt_c.status == robot_fw::UltrasonicStatus::OUT_OF_RANGE) &&
                    filt_c.timestamp_ms >= g_scan_settled_at_ms;

                const bool angle_done = confirmed_ok_or_oor ||
                                        (g_scan_angle_samples >= 3) ||
                                        (now >= g_scan_deadline_ms);

                if (angle_done) {
                    if (confirmed_ok_or_oor) {
                        ++g_sweep_valid_rays;
                        if (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING) {
                            ++g_auto_valid_rays;
                        }
                        g_map.integrate_stationary_ray(
                            g_loc.pose(),
                            robot_config::US_CENTER_OFFSET_X_M,
                            static_cast<float>(g_servo.effective_angle_deg()) * 0.01745329f,
                            filt_c);
                    } else {
                        ++g_sweep_fail_rays;
                        if (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING) {
                            ++g_auto_invalid_rays;
                        }
                    }

                    const int max_reach = std::min(kScanEndDeg, 90 - g_servo.trim_deg());
                    g_scan_deg += kScanStepDeg;
                    if (g_scan_deg > max_reach) {
                        if (g_delivery_avoid == DeliveryAvoidPhase::LOCAL_SCAN) {
                            finish_delivery_avoid_scan(now);
                        } else if (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING &&
                                   (g_auto_phase == AutoMapPhase::SWEEP || g_auto_phase == AutoMapPhase::AVOID_SCAN)) {
                            finish_autonomous_sweep(now);
                        } else {
                            park_servo_safely(now);
                            set_cmd_feedback(g_sweep_valid_rays > 0,
                                             g_sweep_valid_rays > 0 ? "Stationary scan complete"
                                                                    : "Scan failed: no valid echoes");
                        }
                    } else {
                        move_scan_servo_and_reset(g_scan_deg, now, robot_config::SERVO_SETTLE_MS);
                    }
                } else if (us_new && us_r.id != robot_fw::UltrasonicId::CENTER && stationary_now) {
                    const float a = (us_r.id == robot_fw::UltrasonicId::LEFT)
                                        ? robot_config::US_LEFT_ANGLE_RAD
                                        : robot_config::US_RIGHT_ANGLE_RAD;
                    const auto fside = g_us.filtered(us_r.id, now);
                    if (g_us.confirmed_sample_count(us_r.id) >= 2 &&
                        (fside.status == robot_fw::UltrasonicStatus::OK ||
                         fside.status == robot_fw::UltrasonicStatus::OUT_OF_RANGE)) {
                        if (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING) {
                            ++g_auto_valid_rays;
                        }
                        g_map.integrate_stationary_ray(g_loc.pose(), robot_config::US_SIDE_OFFSET_X_M, a, fside);
                    }
                }
            }
        } else if (us_new &&
                   (g_sm.core_state() == robot_core::CoreState::MANUAL_MAPPING ||
                    (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING &&
                     g_auto_phase == AutoMapPhase::DRIVE))) {
            const float a = (us_r.id == robot_fw::UltrasonicId::LEFT)  ? robot_config::US_LEFT_ANGLE_RAD
                          : (us_r.id == robot_fw::UltrasonicId::RIGHT) ? robot_config::US_RIGHT_ANGLE_RAD
                                                                       : 0.0f;
            const float ox = (us_r.id == robot_fw::UltrasonicId::CENTER)
                                 ? robot_config::US_CENTER_OFFSET_X_M
                                 : robot_config::US_SIDE_OFFSET_X_M;
            if (us_r.id == robot_fw::UltrasonicId::CENTER && !g_servo.is_parked()) {
                // Ignore CENTER mapping while servo is not parked straight ahead
            } else if (g_us.confirmed_sample_count(us_r.id) >= 2) {
                const auto fr = g_us.filtered(us_r.id, now);
                if (stationary_now) {
                    g_map.integrate_stationary_ray(g_loc.pose(), ox, a, fr);
                } else {
                    const float avg_spd = 0.5f * (enc_s.left_mps + enc_s.right_mps);
                    g_map.integrate_moving_ray(g_loc.pose(), ox, a, fr, avg_spd, live_gyro_z);
                }
            }
        }

        g_buzzer.update(now);

        robot_core::TraySensorUpdate tray_u = g_tray_ir.last_update();
        if (g_tray_ir.poll(now, tray_u)) {
            if (tray_u.state_changed) {
                if (tray_u.new_state == robot_core::TrayItemState::ITEM_PRESENT) {
                    g_buzzer.play(robot_fw::BuzzerPattern::ITEM_PRESENT, now);
                    set_cmd_feedback(true, "Tray IR: Item detected");
                } else if (tray_u.new_state == robot_core::TrayItemState::ITEM_ABSENT &&
                           g_sm.delivery_state() != robot_core::DeliveryState::NAVIGATING_TO_TABLE) {
                    g_buzzer.play(robot_fw::BuzzerPattern::ITEM_REMOVED, now);
                }
            }
            if (tray_u.state_changed || tray_u.fault_active) {
                const auto fields = robot_core::format_ir_tray_fields(
                    tray_u.raw_level,
                    robot_fw::TrayIRDriver::item_state_str(tray_u.confirmed_state),
                    robot_fw::TrayIRDriver::item_state_str(tray_u.previous_state),
                    robot_fw::TrayIRDriver::item_state_str(tray_u.new_state),
                    robot_fw::TrayIRDriver::debounce_str(tray_u.debounce_status),
                    tray_u.detection_duration_ms,
                    robot_fw::TrayIRDriver::fault_str(tray_u.fault));
                g_log.log(tray_u.fault_active ? robot_core::LogLevel::WARN : robot_core::LogLevel::INFO,
                          robot_core::LogType::IR_TRAY, fields);
            }
        }

        const bool in_auto = (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING);
        const bool in_nav = (g_sm.core_state() == robot_core::CoreState::NAVIGATING);
        const float half_w = robot_config::ROBOT_RADIUS_M + 0.03f;
        const bool center_settling =
            (now >= g_center_parked_at_ms && (now - g_center_parked_at_ms) < 400) ||
            !g_servo.is_parked();

        const auto threat_res = g_us.check_forward_threat(
            now, g_tuning.obstacle_dist_m, half_w, servo_rad, center_settling);

        // Allow in-place pivot away from an obstacle when NavDeliveryController has already replanned
        // around it and is rotating in place (cmd_v == 0) toward the safe route (unless touching < 0.12 m).
        const bool pivot_safe_clearance =
            (threat_res.min_forward_dist_m < 0.0f || threat_res.min_forward_dist_m > 0.12f);
        const bool nav_pivoting_away = in_nav && g_nav.is_turning_in_place() && pivot_safe_clearance;
        const bool auto_pivoting = in_auto && pivot_safe_clearance &&
            (g_auto_phase == AutoMapPhase::TURN_SCAN ||
             g_auto_phase == AutoMapPhase::AVOID_TURN ||
             (g_auto_phase == AutoMapPhase::DRIVE && g_nav.is_turning_in_place()));
        const bool active_forward_threat = threat_res.threat && !nav_pivoting_away && !auto_pivoting;
        g_last_threat_active = threat_res.threat;
        g_last_threat_dist = threat_res.min_forward_dist_m;
        std::strncpy(g_last_threat_src,
                     threat_res.threat ? us_id_str(threat_res.source) : "none",
                     sizeof(g_last_threat_src) - 1);
        g_last_threat_src[sizeof(g_last_threat_src) - 1] = '\0';

        // Continuous path-safety check during autonomous mapping DRIVE
        bool auto_path_unsafe = false;
        if (in_auto && g_auto_phase == AutoMapPhase::DRIVE && g_nav.current_path().found) {
            auto_path_unsafe = !g_explorer.is_path_safe(g_map.grid(), g_nav.current_path(), g_nav.current_wp_idx());
        }
        if (in_auto && g_auto_phase == AutoMapPhase::DRIVE && (active_forward_threat || auto_path_unsafe)) {
            if (g_has_frontier_goal) {
                g_explorer.mark_current_failed(g_map.grid(), g_active_frontier_goal);
                g_has_frontier_goal = false;
            }
            g_nav.clear_path();
            g_motors.stop_immediate();
            g_cmd_v_slewed = 0.0f;
            ++g_nav_failures;
            if (++g_auto_fail_streak >= kMaxFailStreak) {
                g_auto_phase = AutoMapPhase::INCOMPLETE;
                g_sm.stop_to_idle();
                g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                set_cmd_feedback(false, "Exploration stopped: repeatedly blocked by obstacles");
            } else {
                g_auto_phase = AutoMapPhase::AVOID_SCAN;
                start_servo_sweep(now, false);
            }
        }

        // Continuous path-safety check against the active Robot Demo grid during Delivery / Return-Home NAVIGATING
        if (in_nav && !active_forward_threat && (now - g_nav_replan_check_ms >= 250)) {
            g_nav_replan_check_ms = now;
            const auto& nav_grid = active_nav_grid();
            if (g_nav.current_path().found && !g_nav.is_remaining_path_safe(nav_grid)) {
                g_motors.stop_immediate();
                g_cmd_v_slewed = 0.0f;
                if (g_sm.request_replan()) {
                    const char* plan_err = nullptr;
                    const bool ok = g_nav.validate_and_plan(
                        nav_grid, g_loc.pose(), g_delivery_goal, g_delivery_align_heading, &plan_err);
                    g_sm.on_replan_result(ok);
                    if (!ok) {
                        ++g_nav_failures;
                        set_delivery_error(plan_err ? plan_err : "Path blocked: replan failed");
                        set_cmd_feedback(false, g_delivery_error);
                    }
                }
            }
        }

        const bool manual_reverse_escape =
            (g_sm.core_state() == robot_core::CoreState::MANUAL_MAPPING && g_manual_v < -0.005f);
        const bool safety_obstacle =
            (active_forward_threat && !manual_reverse_escape && !in_auto) ||
            (g_delivery_avoid == DeliveryAvoidPhase::LOCAL_SCAN);
        g_safety.set_obstacle_detected(safety_obstacle);

        const bool loc_blocks = g_loc.is_confidence_critical() &&
                                (in_auto || g_sm.core_state() == robot_core::CoreState::NAVIGATING ||
                                 g_sm.core_state() == robot_core::CoreState::REPLANNING);
        g_safety.set_localization_failed(loc_blocks);
        g_safety.set_critical_sensor_fault(g_us.any_sensor_timed_out(now, robot_config::US_FAULT_TIMEOUT_MS));
        const auto safety_in = g_safety.sample_inputs(now);
        const bool safety_evaluated = true;

        const auto prev_core = g_sm.core_state();
        const auto prev_delivery = g_sm.delivery_state();
        const auto outcome = g_sm.step(safety_in, tray_u);

        // Delivery obstacle recovery trigger
        if (prev_core == robot_core::CoreState::NAVIGATING &&
            g_sm.core_state() == robot_core::CoreState::OBSTACLE_DETECTED) {
            g_motors.stop_immediate();
            g_cmd_v_slewed = 0.0f;
            if (++g_delivery_replan_attempts > kMaxDeliveryReplans) {
                g_safety.set_obstacle_detected(false);
                g_sm.on_replan_result(false);
                ++g_nav_failures;
                set_delivery_error("Delivery blocked: too many obstacle avoidance attempts");
                set_cmd_feedback(false, g_delivery_error);
            } else {
                g_delivery_avoid = DeliveryAvoidPhase::LOCAL_SCAN;
                start_servo_sweep(now, false);
                set_cmd_feedback(false, "Obstacle detected: scanning for alternate route");
            }
        }
        if ((g_sm.core_state() == robot_core::CoreState::IDLE ||
             g_sm.core_state() == robot_core::CoreState::EMERGENCY_STOP ||
             g_sm.core_state() == robot_core::CoreState::SENSOR_ERROR ||
             g_sm.core_state() == robot_core::CoreState::LOCALIZATION_ERROR) &&
            g_delivery_avoid != DeliveryAvoidPhase::NONE) {
            g_delivery_avoid = DeliveryAvoidPhase::NONE;
            park_servo_safely(now);
        }

        const char* block_reason = compute_block_reason(safety_in, g_sm, now);
        static uint32_t last_block_log_ms = 0;
        if (!outcome.motors_allowed &&
            (fabsf(g_manual_v) > 0.005f || fabsf(g_manual_omega) > 0.005f) &&
            (now - last_block_log_ms >= 1000)) {
            last_block_log_ms = now;
            char bbuf[160];
            std::snprintf(bbuf, sizeof(bbuf),
                          "\"event\":\"drive_blocked\",\"reason\":\"%s\",\"state\":\"%s\",\"v\":%.2f,\"w\":%.2f",
                          block_reason, core_state_str(g_sm.core_state()), g_manual_v, g_manual_omega);
            g_log.log(robot_core::LogLevel::WARN, robot_core::LogType::SAFETY, bbuf);
        }

        if (outcome.plan_to_home_requested) {
            const robot_core::Pose2D home = (g_nav_scope == NavMapScope::MAPPED_NAV_MAP)
                ? g_mapped_home_pose
                : g_home_pose;
            const char* plan_err = nullptr;
            const bool ok = g_nav.validate_and_plan(active_nav_grid(), g_loc.pose(), home, true, &plan_err);
            g_sm.on_path_planned(ok);
            if (ok) {
                g_delivery_goal = home;
                g_delivery_align_heading = true;
                g_delivery_replan_attempts = 0;
                g_delivery_avoid = DeliveryAvoidPhase::NONE;
                g_stuck_ref_pose = g_loc.pose();
                g_stuck_ref_ms = now;
                set_delivery_error("");
                g_log.log(robot_core::LogLevel::INFO, robot_core::LogType::EVENT, "\"msg\":\"auto_return_initiated\"");
                set_cmd_feedback(true, "Auto return-home started");
            } else {
                ++g_nav_failures;
                set_delivery_error(plan_err ? plan_err : "Auto return failed: no safe path home");
                set_cmd_feedback(false, g_delivery_error);
            }
        }
        static uint32_t last_wait_reminder_ms = 0;
        if (outcome.mid_transit_item_removed_event) {
            g_buzzer.play(robot_fw::BuzzerPattern::WARN_ALERT, now);
            g_log.log(robot_core::LogLevel::WARN, robot_core::LogType::EVENT, "\"msg\":\"mid_transit_item_removed\"");
        }
        if (prev_delivery != g_sm.delivery_state()) {
            if (g_sm.delivery_state() == robot_core::DeliveryState::ARRIVED_AT_TABLE ||
                (g_sm.delivery_state() == robot_core::DeliveryState::WAITING_FOR_ITEM_REMOVAL &&
                 prev_delivery != robot_core::DeliveryState::ARRIVED_AT_TABLE)) {
                g_buzzer.play(robot_fw::BuzzerPattern::TABLE_ARRIVED, now);
                last_wait_reminder_ms = now;
            } else if (g_sm.delivery_state() == robot_core::DeliveryState::HOME_ARRIVED) {
                g_buzzer.play(robot_fw::BuzzerPattern::HOME_ARRIVED, now);
                g_log.log(robot_core::LogLevel::INFO, robot_core::LogType::EVENT, "\"msg\":\"return_completed\"");
                set_cmd_feedback(true, "Arrived at Home");
            }
        } else if (g_sm.delivery_state() == robot_core::DeliveryState::WAITING_FOR_ITEM_REMOVAL &&
                   (now - last_wait_reminder_ms >= 5000)) {
            last_wait_reminder_ms = now;
            g_buzzer.play(robot_fw::BuzzerPattern::REMINDER_WAIT, now);
        }

        const bool allow_active_sweep =
            g_scan_active &&
            (g_scan_is_manual ||
             (in_auto && (g_auto_phase == AutoMapPhase::SWEEP || g_auto_phase == AutoMapPhase::AVOID_SCAN)) ||
             (g_delivery_avoid == DeliveryAvoidPhase::LOCAL_SCAN));

        if (outcome.servo_parked_required && !allow_active_sweep && now >= g_test_servo_until_ms && !g_servo.is_parked()) {
            park_servo_safely(now);
        }

        const bool bench_test_allowed =
            !g_editor_mode &&
            g_test_motor_active &&
            !safety_in.estop_triggered &&
            !g_sm.comm_timed_out() &&
            (safety_in.ms_since_last_comm <= robot_config::COMM_TIMEOUT_MS) &&
            (now < g_test_motor_until_ms);

        if (bench_test_allowed) {
            auto pwm_to_dir = [](int v) -> int8_t { return (v > 0) ? 1 : ((v < 0) ? -1 : 0); };
            g_last_tgt_l = 0.0f;
            g_last_tgt_r = 0.0f;
            g_last_err_l = 0.0f;
            g_last_err_r = 0.0f;
            g_motors.set_wheel(true, pwm_to_dir(g_test_left_pwm), static_cast<uint8_t>(std::abs(g_test_left_pwm)));
            g_motors.set_wheel(false, pwm_to_dir(g_test_right_pwm), static_cast<uint8_t>(std::abs(g_test_right_pwm)));
        } else {
            if (g_test_motor_active) {
                g_test_motor_active = false;
                g_motors.stop_immediate();
            }
            if (!outcome.motors_allowed || g_editor_mode) {
                g_cmd_v_slewed = 0.0f;
                g_straight_hold_active = false;
                g_last_tgt_l = 0.0f;
                g_last_tgt_r = 0.0f;
                g_last_err_l = 0.0f;
                g_last_err_r = 0.0f;
                g_last_heading_err_rad = 0.0f;
                g_motors.stop_immediate();
                g_pid_left.reset();
                g_pid_right.reset();
            } else {
                float cmd_v = 0.0f, cmd_w = 0.0f;
                bool skip_drive = false;
                if (g_sm.core_state() == robot_core::CoreState::NAVIGATING) {
                    bool arrived = false;
                    g_nav.compute_velocity(g_loc.pose(), cmd_v, cmd_w, arrived);
                    g_target_heading_rad = g_nav.target_heading_rad();

                    // Stuck / progress watchdog for Delivery & Return Home
                    bool nav_stuck = false;
                    if (fabsf(cmd_v) > 0.04f || fabsf(cmd_w) > 0.40f) {
                        if (now - g_stuck_ref_ms > 2500) {
                            const auto& sp = g_loc.pose();
                            const float moved = std::hypot(sp.x - g_stuck_ref_pose.x, sp.y - g_stuck_ref_pose.y);
                            const float turned = fabsf(robot_core::Odometry::normalize_angle(
                                sp.heading - g_stuck_ref_pose.heading));
                            nav_stuck = (moved < 0.04f && turned < 0.12f);
                            g_stuck_ref_pose = sp;
                            g_stuck_ref_ms = now;
                        }
                    } else {
                        g_stuck_ref_pose = g_loc.pose();
                        g_stuck_ref_ms = now;
                    }

                    if (arrived) {
                        g_sm.on_goal_reached();
                        g_motors.stop_immediate();
                        g_nav_scope = NavMapScope::SENSOR_MAP;
                        g_cmd_v_slewed = 0.0f;
                        skip_drive = true;
                        set_cmd_feedback(true, (g_sm.delivery_state() == robot_core::DeliveryState::HOME_ARRIVED)
                                                   ? "Returned Home"
                                                   : "Arrived at table");
                    } else if (nav_stuck) {
                        g_motors.stop_immediate();
                        g_cmd_v_slewed = 0.0f;
                        skip_drive = true;
                        ++g_nav_failures;
                        if (++g_delivery_replan_attempts <= kMaxDeliveryReplans) {
                            g_safety.set_obstacle_detected(true);
                            g_delivery_avoid = DeliveryAvoidPhase::LOCAL_SCAN;
                            start_servo_sweep(now, false);
                            set_cmd_feedback(false, "Delivery stalled: scanning surroundings");
                        } else {
                            g_sm.stop_to_idle();
                            g_nav_scope = NavMapScope::SENSOR_MAP;
                            set_delivery_error("Delivery aborted: robot stuck");
                            set_cmd_feedback(false, g_delivery_error);
                        }
                    }
                } else if (g_sm.core_state() == robot_core::CoreState::AUTONOMOUS_MAPPING) {
                    if (g_auto_phase == AutoMapPhase::SWEEP || g_auto_phase == AutoMapPhase::AVOID_SCAN) {
                        g_motors.stop_immediate();
                        g_cmd_v_slewed = 0.0f;
                        skip_drive = true;
                        if (!g_scan_active) {
                            start_servo_sweep(now, false);
                        }
                    } else if (g_auto_phase == AutoMapPhase::TURN_SCAN || g_auto_phase == AutoMapPhase::AVOID_TURN) {
                        const auto tr = g_turn_ctrl.update(g_loc.pose().heading, live_gyro_z, now);
                        g_target_heading_rad = g_turn_ctrl.target_heading_rad();
                        if (tr.status == robot_core::TurnStatus::ACTIVE) {
                            cmd_v = 0.0f;
                            cmd_w = tr.omega_rps;
                        } else if (tr.status == robot_core::TurnStatus::COMPLETED) {
                            g_motors.stop_immediate();
                            g_cmd_v_slewed = 0.0f;
                            g_auto_phase = AutoMapPhase::SWEEP;
                            start_servo_sweep(now, false);
                            skip_drive = true;
                        } else {
                            g_motors.stop_immediate();
                            g_cmd_v_slewed = 0.0f;
                            skip_drive = true;
                            ++g_nav_failures;
                            g_auto_phase = AutoMapPhase::INCOMPLETE;
                            g_sm.stop_to_idle();
                            g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                            const char* reason = (tr.status == robot_core::TurnStatus::WRONG_DIRECTION)
                                                     ? "Turn failed: wrong rotation direction (check motor/IMU sign)"
                                                     : (tr.status == robot_core::TurnStatus::STALLED)
                                                           ? "Turn failed: wheel/motor stall detected"
                                                           : "Turn failed: timeout";
                            set_cmd_feedback(false, reason);
                        }
                    } else {
                        // AutoMapPhase::DRIVE
                        bool arrived = false;
                        g_nav.compute_velocity(g_loc.pose(), cmd_v, cmd_w, arrived);
                        g_target_heading_rad = g_nav.target_heading_rad();
                        if (cmd_v > g_tuning.mapping_speed_mps) {
                            cmd_v = g_tuning.mapping_speed_mps;
                        }
                        bool stuck = false;
                        if (fabsf(cmd_v) > 0.04f || fabsf(cmd_w) > 0.40f) {
                            if (now - g_stuck_ref_ms > 2500) {
                                const auto& sp = g_loc.pose();
                                const float moved = std::hypot(sp.x - g_stuck_ref_pose.x, sp.y - g_stuck_ref_pose.y);
                                const float turned = fabsf(robot_core::Odometry::normalize_angle(
                                    sp.heading - g_stuck_ref_pose.heading));
                                stuck = (moved < 0.04f && turned < 0.12f);
                                g_stuck_ref_pose = sp;
                                g_stuck_ref_ms = now;
                            }
                        } else {
                            g_stuck_ref_pose = g_loc.pose();
                            g_stuck_ref_ms = now;
                        }
                        if (arrived) {
                            g_auto_fail_streak = 0;
                        }
                        const float leg_dist = std::hypot(g_loc.pose().x - g_auto_drive_start_pose.x,
                                                          g_loc.pose().y - g_auto_drive_start_pose.y);
                        const bool leg_done = (leg_dist >= 0.65f);
                        if (leg_done) {
                            g_auto_fail_streak = 0;
                        }
                        if (arrived || leg_done || stuck || (now - g_auto_drive_start_ms > 12000)) {
                            if (!arrived && !leg_done && g_has_frontier_goal) {
                                g_explorer.mark_current_failed(g_map.grid(), g_active_frontier_goal);
                            }
                            g_nav.clear_path();
                            g_has_frontier_goal = false;
                            g_motors.stop_immediate();
                            g_cmd_v_slewed = 0.0f;
                            skip_drive = true;
                            if (stuck) {
                                ++g_nav_failures;
                                if (++g_auto_fail_streak < kMaxFailStreak) {
                                    g_auto_phase = AutoMapPhase::AVOID_SCAN;
                                    start_servo_sweep(now, false);
                                } else {
                                    g_auto_phase = AutoMapPhase::INCOMPLETE;
                                    g_sm.stop_to_idle();
                                    g_map.grid().set_mapping_mode(robot_core::MappingMode::MANUAL);
                                    set_cmd_feedback(false, "Exploration stopped: robot not making progress");
                                }
                            } else {
                                g_auto_phase = AutoMapPhase::SWEEP;
                                start_servo_sweep(now, false);
                            }
                        }
                    }
                } else {
                    cmd_v = g_manual_v;
                    cmd_w = g_manual_omega;
                    g_target_heading_rad = g_loc.pose().heading;
                }

                if (!skip_drive) {
                    {
                        const float up = kAccelLimitMps2 * dt, down = kDecelLimitMps2 * dt;
                        if (cmd_v > g_cmd_v_slewed) g_cmd_v_slewed = fminf(cmd_v, g_cmd_v_slewed + up);
                        else                         g_cmd_v_slewed = fmaxf(cmd_v, g_cmd_v_slewed - down);
                        cmd_v = g_cmd_v_slewed;
                    }
                    if (fabsf(cmd_v) > 0.01f && fabsf(cmd_w) < 0.02f) {
                        if (!g_straight_hold_active) {
                            g_straight_hold_heading = g_loc.pose().heading;
                            g_sync_start_ticks[0] = enc_s.total_left_ticks;
                            g_sync_start_ticks[1] = enc_s.total_right_ticks;
                            g_straight_hold_active = true;
                        }
                        float corr = 0.0f;
                        const bool both_enc_ok = enc_meas_ok[0] && enc_meas_ok[1];
                        float enc_h_err = 0.0f;
                        if (both_enc_ok) {
                            const float dl_seg = static_cast<float>(enc_s.total_left_ticks - g_sync_start_ticks[0]);
                            const float dr_seg = static_cast<float>(enc_s.total_right_ticks - g_sync_start_ticks[1]);
                            // Account for user's intentional motor_balance_pct when checking encoder skew
                            const float l_scale = (g_tuning.motor_balance_pct > 0)
                                                      ? (1.0f - static_cast<float>(g_tuning.motor_balance_pct) * 0.01f)
                                                      : 1.0f;
                            const float r_scale = (g_tuning.motor_balance_pct < 0)
                                                      ? (1.0f + static_cast<float>(g_tuning.motor_balance_pct) * 0.01f)
                                                      : 1.0f;
                            const float adj_diff = (dl_seg / fmaxf(0.5f, l_scale)) - (dr_seg / fmaxf(0.5f, r_scale));
                            const float dir_sign = (cmd_v >= 0.0f) ? 1.0f : -1.0f;
                            const float m_per_tick =
                                (3.14159265f * robot_config::WHEEL_DIAMETER_M) /
                                static_cast<float>(std::max<int>(1, robot_config::ENCODER_SLOTS_PER_REV));
                            enc_h_err = (adj_diff * dir_sign * m_per_tick) /
                                        fmaxf(0.01f, robot_config::TRACK_WIDTH_M);
                        }
                        if (imu_s.ok && imu_s.calibrated) {
                            const float h_err = robot_core::Odometry::normalize_angle(
                                g_straight_hold_heading - g_loc.pose().heading);
                            const bool gyro_opposed_enc =
                                both_enc_ok && fabsf(enc_h_err) > 0.16f && fabsf(h_err) > 0.16f &&
                                (enc_h_err * h_err < 0.0f);
                            if (gyro_opposed_enc) {
                                if (fabsf(cmd_v) > 0.06f) {
                                    g_straight_enc_trim_w = clampf_val(
                                        g_straight_enc_trim_w + 0.80f * enc_h_err * dt, -1.5f, 1.5f);
                                }
                                corr = g_straight_enc_trim_w + 2.0f * enc_h_err;
                            } else {
                                // Learn persistent straight-line trim directly from IMU heading drift so
                                // floor friction is corrected without fighting motor_balance_pct.
                                if (fabsf(cmd_v) > 0.06f && g_tuning.gyro_straight_gain > 0.01f) {
                                    g_straight_enc_trim_w = clampf_val(
                                        g_straight_enc_trim_w + 1.1f * h_err * dt, -1.5f, 1.5f);
                                }
                                corr = g_tuning.gyro_straight_gain * (1.4f * h_err - live_gyro_z) +
                                       ((g_tuning.gyro_straight_gain > 0.01f) ? g_straight_enc_trim_w : 0.0f);
                            }
                        } else if (both_enc_ok) {
                            if (fabsf(cmd_v) > 0.06f) {
                                g_straight_enc_trim_w = clampf_val(
                                    g_straight_enc_trim_w + 0.80f * enc_h_err * dt, -1.5f, 1.5f);
                            }
                            corr = g_straight_enc_trim_w + 2.0f * enc_h_err;
                        }
                        cmd_w += fmaxf(-2.8f, fminf(2.8f, corr));
                    } else {
                        g_straight_hold_active = false;
                    }
                    auto ws = g_loc.command_to_wheel_speeds(cmd_v, cmd_w);
                    if (g_tuning.motor_balance_pct < 0) {
                        ws.right_mps *= 1.0f + (static_cast<float>(g_tuning.motor_balance_pct) * 0.01f);
                    } else if (g_tuning.motor_balance_pct > 0) {
                        ws.left_mps *= 1.0f - (static_cast<float>(g_tuning.motor_balance_pct) * 0.01f);
                    }
                    if (g_tuning.open_loop_drive) {
                        auto speed_to_pwm = [&](float v_mps, int8_t& out_dir) -> uint8_t {
                            if (fabsf(v_mps) <= 0.005f) {
                                out_dir = 0;
                                return 0;
                            }
                            out_dir = (v_mps > 0.0f) ? 1 : -1;
                            const float frac = clampf_val(fabsf(v_mps) / robot_config::MAX_SPEED_MPS, 0.0f, 1.0f);
                            const float p = static_cast<float>(g_tuning.min_pwm) +
                                            frac * static_cast<float>(255 - g_tuning.min_pwm);
                            return static_cast<uint8_t>(std::max(0, std::min(255, static_cast<int>(lroundf(p)))));
                        };
                        int8_t ld = 0, rd = 0;
                        const uint8_t lp = speed_to_pwm(ws.left_mps, ld);
                        const uint8_t rp = speed_to_pwm(ws.right_mps, rd);
                        g_last_tgt_l = ws.left_mps;
                        g_last_tgt_r = ws.right_mps;
                        g_last_err_l = fabsf(ws.left_mps) - fabsf(enc_s.left_mps);
                        g_last_err_r = fabsf(ws.right_mps) - fabsf(enc_s.right_mps);
                        g_motors.set_wheel(true, ld, lp);
                        g_motors.set_wheel(false, rd, rp);
                    } else {
                        const auto pl = g_pid_left.step(ws.left_mps, enc_s.left_mps, dt, enc_meas_ok[0]);
                        const auto pr = g_pid_right.step(ws.right_mps, enc_s.right_mps, dt, enc_meas_ok[1]);
                        g_last_tgt_l = ws.left_mps;
                        g_last_tgt_r = ws.right_mps;
                        g_last_err_l = pl.error;
                        g_last_err_r = pr.error;
                        g_motors.set_wheel(true, pl.direction, static_cast<uint8_t>(pl.pwm));
                        g_motors.set_wheel(false, pr.direction, static_cast<uint8_t>(pr.pwm));
                    }
                    if (skip_drive) {
                        g_last_tgt_l = 0.0f;
                        g_last_tgt_r = 0.0f;
                        g_last_err_l = 0.0f;
                        g_last_err_r = 0.0f;
                    }
                }
            }
        }

        const uint32_t log_period = (g_log.profile() == robot_core::LogProfile::VERBOSE) ? 0 : 200;
        if (now - last_periodic_log_ms >= log_period) {
            last_periodic_log_ms = now;
            char pbuf[160];
            std::snprintf(pbuf, sizeof(pbuf),
                          "\"x\":%.3f,\"y\":%.3f,\"h\":%.3f,\"conf\":%ld",
                          g_loc.pose().x, g_loc.pose().y, g_loc.pose().heading,
                          static_cast<long>(g_loc.confidence()));
            g_log.log(robot_core::LogLevel::INFO, robot_core::LogType::POSE, pbuf);
        }

        const auto us_c_latest = g_us.filtered(robot_fw::UltrasonicId::CENTER, now);
        const auto us_l_latest = g_us.filtered(robot_fw::UltrasonicId::LEFT, now);
        const auto us_r_latest = g_us.filtered(robot_fw::UltrasonicId::RIGHT, now);

        const auto& view_grid = active_view_grid();
        const bool is_viewing_demo = (g_ui_mode == UiMode::ROBOT_DEMO ||
                                      g_ui_mode == UiMode::MAP_EDITOR ||
                                      g_ui_mode == UiMode::MAPPED_NAV);
        const bool want_full_sync =
            g_request_full_map_sync.exchange(false) || g_map.grid().consume_full_sync_needed();
        if (g_patch_mutex) {
            auto patches = g_map.grid().take_dirty_patches();
            if (want_full_sync) {
                std::vector<robot_core::CellPatch> full;
                const auto& gr = view_grid;
                for (int32_t gy = 0; gy < gr.height_cells(); ++gy) {
                    for (int32_t gx = 0; gx < gr.width_cells(); ++gx) {
                        const int8_t v = gr.get_cell(gx, gy);
                        if (v != 0) full.push_back({gx, gy, v});
                    }
                }
                if (xSemaphoreTake(g_patch_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    g_pending_patches.clear();
                    g_full_map_hdr = gr.header();
                    g_full_map_cells = std::move(full);
                    g_has_full_map_pending = true;
                    xSemaphoreGive(g_patch_mutex);
                }
            } else if (!is_viewing_demo && !patches.empty() && xSemaphoreTake(g_patch_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
                const size_t avail = (g_pending_patches.size() < 1024) ? (1024 - g_pending_patches.size()) : 0;
                const size_t count = std::min(avail, patches.size());
                g_pending_patches.insert(g_pending_patches.end(), patches.begin(), patches.begin() + count);
                xSemaphoreGive(g_patch_mutex);
            }
        }

        const uint32_t last_ok_ms = g_us.last_any_valid_ms();
        const uint32_t sensor_age_ms = (last_ok_ms > 0 && now >= last_ok_ms) ? (now - last_ok_ms) : now;
        const auto& grid_hdr = view_grid.header();
        const auto& active_path = g_nav.current_path();

        const char* ctrl_mode = "STOPPED";
        if (g_motors.left_pwm() > 0 || g_motors.right_pwm() > 0) {
            if (g_test_motor_active) {
                ctrl_mode = "BENCH_TEST";
            } else if (g_tuning.open_loop_drive) {
                ctrl_mode = "OPEN_LOOP";
            } else {
                ctrl_mode = "PID";
            }
        }

        portENTER_CRITICAL(&g_snap_mux);
        g_snap.core_state = g_sm.core_state();
        g_snap.delivery_state = g_sm.delivery_state();
        g_snap.map_type = g_map.grid().config().map_type;
        g_snap.mapping_mode = g_map.grid().config().mapping_mode;
        g_snap.loc_conf = g_loc.confidence();
        g_snap.pose = g_loc.pose();
        g_snap.tray_raw = tray_u.raw_level;
        g_snap.tray_confirmed = tray_u.confirmed_state;
        g_snap.tray_fault = tray_u.fault_active;
        g_snap.buzzer_active = g_buzzer.is_beeping();
        g_snap.auto_return_enabled = g_sm.auto_return_enabled();
        g_snap.imu_ready = g_sm.is_imu_ready();
        g_snap.dynamic_limit_reached = g_map.grid().dynamic_limit_reached();
        g_snap.left_pwm = g_motors.left_pwm();
        g_snap.right_pwm = g_motors.right_pwm();
        g_snap.left_dir = g_motors.left_dir();
        g_snap.right_dir = g_motors.right_dir();
        g_snap.us_c_m = us_reading_m(us_c_latest);
        g_snap.us_l_m = us_reading_m(us_l_latest);
        g_snap.us_r_m = us_reading_m(us_r_latest);
        g_snap.us_c_st = robot_fw::UltrasonicDriver::status_str(us_c_latest.status);
        g_snap.us_l_st = robot_fw::UltrasonicDriver::status_str(us_l_latest.status);
        g_snap.us_r_st = robot_fw::UltrasonicDriver::status_str(us_r_latest.status);
        g_snap.enc_l_ticks = enc_s.total_left_ticks;
        g_snap.enc_r_ticks = enc_s.total_right_ticks;
        g_snap.enc_l_mps = enc_s.left_mps;
        g_snap.enc_r_mps = enc_s.right_mps;
        g_snap.tgt_l_mps = g_last_tgt_l;
        g_snap.tgt_r_mps = g_last_tgt_r;
        g_snap.pid_err_l = g_last_err_l;
        g_snap.pid_err_r = g_last_err_r;
        g_snap.dist_trav_m = g_loc.total_distance_m();
        g_snap.dist_rem_m = g_nav.distance_remaining_m(g_loc.pose());
        g_snap.path_dist_m = g_nav.planned_distance_m();
        g_snap.wp_idx = static_cast<uint16_t>(g_nav.current_wp_idx());
        g_snap.wp_total = static_cast<uint16_t>(g_nav.total_waypoints());
        g_snap.editor_mode = g_editor_mode;
        g_snap.home_pose = g_home_pose;
        g_snap.gyro_z_rps = live_gyro_z;
        g_snap.gyro_bias_rps = g_last_imu_bias_rps;
        g_snap.heading_err_rad = g_last_heading_err_rad;
        g_snap.imu_dt_ms = g_imu_dt_ms;
        g_snap.imu_stale = g_imu_stale;
        std::strncpy(g_snap.ctrl_mode, ctrl_mode, sizeof(g_snap.ctrl_mode) - 1);
        g_snap.ctrl_mode[sizeof(g_snap.ctrl_mode) - 1] = '\0';
        std::strncpy(g_snap.ui_mode, ui_mode_str(g_ui_mode), sizeof(g_snap.ui_mode) - 1);
        g_snap.ui_mode[sizeof(g_snap.ui_mode) - 1] = '\0';
        std::strncpy(g_snap.auto_state, auto_phase_str(g_auto_phase), sizeof(g_snap.auto_state) - 1);
        g_snap.auto_state[sizeof(g_snap.auto_state) - 1] = '\0';
        g_snap.auto_valid_rays = g_auto_valid_rays;
        g_snap.auto_invalid_rays = g_auto_invalid_rays;
        g_snap.auto_sweeps = g_auto_sweeps;
        g_snap.servo_trim_deg = g_servo.trim_deg();
        g_snap.servo_deg = g_servo.effective_angle_deg();
        std::strncpy(g_snap.block_reason, block_reason, sizeof(g_snap.block_reason) - 1);
        g_snap.block_reason[sizeof(g_snap.block_reason) - 1] = '\0';
        std::strncpy(g_snap.auto_phase,
                     auto_phase_str(g_auto_phase),
                     sizeof(g_snap.auto_phase) - 1);
        g_snap.auto_phase[sizeof(g_snap.auto_phase) - 1] = '\0';
        std::strncpy(g_snap.nav_state, compute_nav_state_str(), sizeof(g_snap.nav_state) - 1);
        g_snap.nav_state[sizeof(g_snap.nav_state) - 1] = '\0';
        g_snap.has_frontier = g_has_frontier_goal;
        g_snap.frontier_x = g_active_frontier_goal.x;
        g_snap.frontier_y = g_active_frontier_goal.y;
        g_snap.target_heading = g_target_heading_rad;
        g_snap.obstacle_detected = g_last_threat_active;
        g_snap.obstacle_dist_m = g_last_threat_dist;
        std::strncpy(g_snap.obstacle_src, g_last_threat_src, sizeof(g_snap.obstacle_src) - 1);
        g_snap.obstacle_src[sizeof(g_snap.obstacle_src) - 1] = '\0';
        std::strncpy(g_snap.avoid_dir, g_avoid_dir, sizeof(g_snap.avoid_dir) - 1);
        g_snap.avoid_dir[sizeof(g_snap.avoid_dir) - 1] = '\0';
        g_snap.last_sensor_ok_age_ms = sensor_age_ms;
        g_snap.sensor_timeouts = g_us.total_timeout_count();
        g_snap.nav_failures = g_nav_failures;
        std::strncpy(g_snap.delivery_error, g_delivery_error, sizeof(g_snap.delivery_error) - 1);
        g_snap.delivery_error[sizeof(g_snap.delivery_error) - 1] = '\0';
        g_snap.map_w = grid_hdr.width_cells;
        g_snap.map_h = grid_hdr.height_cells;
        g_snap.map_res = grid_hdr.resolution_m;
        g_snap.map_ox = grid_hdr.origin_x_m;
        g_snap.map_oy = grid_hdr.origin_y_m;

        if (active_path.found && !active_path.waypoints.empty()) {
            const size_t total = active_path.waypoints.size();
            const size_t step_sz = std::max<size_t>(1, (total + 47) / 48);
            uint8_t out_n = 0;
            for (size_t i = 0; i < total && out_n < 48; i += step_sz) {
                g_snap.path_pts[out_n][0] = active_path.waypoints[i].x;
                g_snap.path_pts[out_n][1] = active_path.waypoints[i].y;
                ++out_n;
            }
            if (out_n < 48 && (total - 1) % step_sz != 0) {
                g_snap.path_pts[out_n][0] = active_path.waypoints.back().x;
                g_snap.path_pts[out_n][1] = active_path.waypoints.back().y;
                ++out_n;
            }
            g_snap.path_len = out_n;
        } else {
            g_snap.path_len = 0;
        }

        g_snap.cmd_seq = g_cmd_seq;
        g_snap.cmd_ok = g_cmd_ok;
        std::strncpy(g_snap.cmd_msg, g_cmd_msg, sizeof(g_snap.cmd_msg) - 1);
        g_snap.cmd_msg[sizeof(g_snap.cmd_msg) - 1] = '\0';
        g_snap.tuning = g_tuning;
        portEXIT_CRITICAL(&g_snap_mux);

        g_safety.feed_watchdog_after_safety_check(safety_evaluated);
    }
}
} // namespace

#include "robot_app.h"

void robot_app_setup() {
    Serial.begin(115200);
    robot_fw::init_safe_gpio();
    g_motors.begin();
    g_safety.begin([]() { g_motors.stop_immediate(); });

    g_log.begin("boot");
    Serial.printf("[BOOT] 1a encoders (%s %s)\n", __DATE__, __TIME__);
    delay(4);
    g_encoders.begin();
    Serial.println("[BOOT] 1b us");
    delay(4);
    g_us.begin();
    Serial.println("[BOOT] 1c servo");
    delay(4);
    g_servo.begin();
    Serial.println("[BOOT] 2/6 imu");
    delay(4);
    const bool imu_online = g_imu.begin();
    const bool imu_cal = imu_online && g_imu.calibrate_bias(150);
    const bool imu_ok = imu_online && imu_cal;
    if (!imu_ok) {
        Serial.println("[BOOT] imu init/cal FAILED");
        Serial.flush();
        g_log.log(robot_core::LogLevel::ERROR, robot_core::LogType::SAFETY, "\"event\":\"imu_init_failed\"");
        g_log.record_fault_flash("imu_init_failed");
    }

    Serial.println("[BOOT] 3/6 storage/tables/tuning");
    Serial.flush();
    g_tray_ir.begin();
    g_buzzer.begin();
    g_loc.begin();
    g_map.begin();
    g_storage.begin();
    int saved_trim = robot_config::SERVO_TRIM_DEG;
    if (g_storage.load_servo_trim(saved_trim)) {
        g_servo.set_trim_deg(saved_trim);
    }
    g_storage.load_map(g_map.grid());
    g_has_saved_auto_map.store(g_storage.has_file("/map.bin"));
    auto init_static_nav_grid = [&](robot_core::OccupancyGrid& grid,
                                    const char* bin_path,
                                    const char* json_path,
                                    std::vector<robot_fw::TableRecord>& tables,
                                    robot_core::Pose2D& home_pose,
                                    bool apply_start_on_fallback) {
        robot_core::GridConfig dcfg;
        dcfg.width_m = robot_config::GRID_WIDTH_M;
        dcfg.height_m = robot_config::GRID_HEIGHT_M;
        dcfg.resolution_m = robot_config::GRID_RESOLUTION_M;
        dcfg.origin_x_m = -0.5f * dcfg.width_m;
        dcfg.origin_y_m = -0.5f * dcfg.height_m;
        dcfg.map_type = robot_core::MapType::FIXED;
        dcfg.mapping_mode = robot_core::MappingMode::MANUAL;
        grid.reset(dcfg);
        g_storage.load_map(grid, bin_path);
        if (tables.empty() || grid.is_empty()) {
            std::string raw;
            StagedMapSync boot_stage;
            if (g_storage.load_raw_file(json_path, raw) &&
                !raw.empty() &&
                parse_expo_map_json(raw, boot_stage, nullptr)) {
                if (grid.is_empty()) {
                    grid.load_from_buffer(boot_stage.hdr, boot_stage.cells);
                }
                if (tables.empty() && !boot_stage.tables.empty()) {
                    tables = std::move(boot_stage.tables);
                    home_pose = boot_stage.home;
                    if (apply_start_on_fallback && boot_stage.has_start_pose) {
                        g_loc.set_start_pose(boot_stage.start_pose.x, boot_stage.start_pose.y, boot_stage.start_pose.heading);
                    }
                }
            }
        }
    };
    g_storage.load_tables(g_tables);
    g_storage.load_home_pose(g_home_pose.x, g_home_pose.y, g_home_pose.heading);
    init_static_nav_grid(g_demo_grid, "/demo_map.bin", "/expo_map.json", g_tables, g_home_pose, true);

    g_storage.load_mapped_tables(g_mapped_tables);
    g_storage.load_mapped_home_pose(g_mapped_home_pose.x, g_mapped_home_pose.y, g_mapped_home_pose.heading);
    init_static_nav_grid(g_mapped_nav_grid, "/mapped_nav_map.bin", "/mapped_nav_map.json",
                         g_mapped_tables, g_mapped_home_pose, false);

    g_tables_mutex = xSemaphoreCreateMutex();
    g_patch_mutex = xSemaphoreCreateMutex();
    g_map_sync_mutex = xSemaphoreCreateMutex();
    sync_tables_snapshot(false);
    sync_tables_snapshot(true);
    g_nav.begin();
    g_explorer.reset();

    robot_fw::RuntimeTuning loaded_t;
    g_storage.load_tuning(loaded_t);
    apply_tuning_core1(loaded_t);
    if (imu_ok) {
        g_buzzer.play(robot_fw::BuzzerPattern::ITEM_PRESENT, millis());
    }

    robot_core::StateMachineConfig sm_cfg;
    sm_cfg.auto_return_default_enabled = robot_config::AUTO_RETURN_DEFAULT_ENABLED;
    sm_cfg.comm_timeout_ms = robot_config::COMM_TIMEOUT_MS;
    g_sm = robot_core::RobotStateMachine(sm_cfg);

    g_safety.set_imu_ready(imu_ok);
    g_sm.finish_boot_and_init(true, imu_ok);
    if (imu_ok) {
        g_safety.release_startup_lockout();
    }

    Serial.println("[BOOT] 4/6 wifi portal");
    g_log.set_stream_sink([](const std::string& line) { g_portal.send_sse_log(line); });
    auto& srv = g_portal.server();
    auto send_auto_grid_rle = [](AsyncWebServerRequest* r, const robot_core::OccupancyGrid& gr, bool from_flash) {
        StatusSnapshot snap;
        portENTER_CRITICAL(&g_snap_mux);
        snap = g_snap;
        portEXIT_CRITICAL(&g_snap_mux);
        const auto hdr = gr.header();
        JsonDocument doc;
        doc["meta"]["w"] = hdr.width_cells;
        doc["meta"]["h"] = hdr.height_cells;
        doc["meta"]["res"] = hdr.resolution_m;
        doc["meta"]["ox"] = hdr.origin_x_m;
        doc["meta"]["oy"] = hdr.origin_y_m;
        doc["source"] = from_flash ? "flash" : "live";
        doc["autoState"] = snap.auto_state;
        doc["validRays"] = snap.auto_valid_rays;
        doc["invalidRays"] = snap.auto_invalid_rays;
        JsonArray rle = doc["rle"].to<JsonArray>();
        const auto& raw = gr.raw_cells();
        if (!raw.empty()) {
            int8_t cur = raw[0];
            size_t cnt = 1;
            for (size_t i = 1; i < raw.size(); ++i) {
                if (raw[i] == cur) {
                    ++cnt;
                } else {
                    JsonArray p = rle.add<JsonArray>();
                    p.add(cur);
                    p.add(cnt);
                    cur = raw[i];
                    cnt = 1;
                }
            }
            JsonArray p = rle.add<JsonArray>();
            p.add(cur);
            p.add(cnt);
        }
        std::string out;
        serializeJson(doc, out);
        r->send(200, "application/json", out.c_str());
    };

    srv.on("/api/auto_map_saved", HTTP_GET, [send_auto_grid_rle](AsyncWebServerRequest* req) {
        robot_core::OccupancyGrid saved_gr;
        if (!g_storage.load_map(saved_gr, "/map.bin") || saved_gr.is_empty()) {
            req->send(404, "application/json", "{\"error\":\"no_saved_auto_map\"}");
            return;
        }
        send_auto_grid_rle(req, saved_gr, true);
    });
    srv.on("/api/auto_map", HTTP_GET, [send_auto_grid_rle](AsyncWebServerRequest* req) {
        if (req->hasParam("saved") && req->getParam("saved")->value() == "1") {
            robot_core::OccupancyGrid saved_gr;
            if (!g_storage.load_map(saved_gr, "/map.bin") || saved_gr.is_empty()) {
                req->send(404, "application/json", "{\"error\":\"no_saved_auto_map\"}");
                return;
            }
            send_auto_grid_rle(req, saved_gr, true);
            return;
        }
        send_auto_grid_rle(req, g_map.grid(), false);
    });
    srv.on("/api/expo_map", HTTP_GET, [](AsyncWebServerRequest* req) {
        std::string body;
        if (!g_storage.load_raw_file("/expo_map.json", body) || body.empty()) {
            req->send(404, "application/json", "{\"error\":\"no_saved_expo_map\"}");
            return;
        }
        req->send(200, "application/json", body.c_str());
    });
    srv.on("/api/mapped_nav_map", HTTP_GET, [](AsyncWebServerRequest* req) {
        std::string body;
        if (!g_storage.load_raw_file("/mapped_nav_map.json", body) || body.empty()) {
            req->send(404, "application/json", "{\"error\":\"no_saved_mapped_nav_map\"}");
            return;
        }
        req->send(200, "application/json", body.c_str());
    });
    srv.on("/api/maps", HTTP_GET, [](AsyncWebServerRequest* req) {
        std::vector<std::string> names;
        g_storage.list_named_maps(names);
        JsonDocument doc;
        doc["hasAutoMap"] = g_has_saved_auto_map.load() || g_storage.has_file("/map.bin");
        doc["hasAutoLive"] = !g_map.grid().is_empty();
        JsonArray arr = doc["maps"].to<JsonArray>();
        for (const auto& n : names) arr.add(n.c_str());
        std::string out;
        serializeJson(doc, out);
        req->send(200, "application/json", out.c_str());
    });
    srv.on("/api/maps/load", HTTP_GET, [](AsyncWebServerRequest* req) {
        if (!req->hasParam("name")) {
            req->send(400, "application/json", "{\"error\":\"missing_name\"}");
            return;
        }
        String rawName = req->getParam("name")->value();
        std::string safe;
        for (size_t i = 0; i < rawName.length() && safe.size() < 32; ++i) {
            const char ch = rawName[i];
            if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                (ch >= '0' && ch <= '9') || ch == '_' || ch == '-') {
                safe.push_back(ch);
            }
        }
        std::string body;
        if (safe.empty() || !g_storage.load_raw_file(("/maps/" + safe + ".json").c_str(), body)) {
            req->send(404, "application/json", "{\"error\":\"map_not_found\"}");
            return;
        }
        req->send(200, "application/json", body.c_str());
    });
    srv.on(
        "/api/map_sync", HTTP_POST,
        [](AsyncWebServerRequest* req) {
            if (req->_tempObject) {
                delete static_cast<std::string*>(req->_tempObject);
                req->_tempObject = nullptr;
            }
        },
        nullptr,
        [](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total) {
            if (total > 131072) {
                if (req->_tempObject) {
                    delete static_cast<std::string*>(req->_tempObject);
                    req->_tempObject = nullptr;
                }
                req->send(413, "application/json", "{\"error\":\"payload_too_large\"}");
                return;
            }
            if (index == 0) {
                if (req->_tempObject) delete static_cast<std::string*>(req->_tempObject);
                auto* buf = new std::string();
                buf->reserve(total);
                req->_tempObject = buf;
            }
            auto* buf = static_cast<std::string*>(req->_tempObject);
            if (!buf) return;
            buf->append(reinterpret_cast<const char*>(data), len);
            if (index + len < total) return;

            std::string raw_body = std::move(*buf);
            delete buf;
            req->_tempObject = nullptr;

            StagedMapSync next_stage;
            const char* parse_err = nullptr;
            if (!parse_expo_map_json(raw_body, next_stage, &parse_err)) {
                char ebuf[64];
                std::snprintf(ebuf, sizeof(ebuf), "{\"error\":\"%s\"}", parse_err ? parse_err : "invalid_payload");
                req->send(400, "application/json", ebuf);
                return;
            }
            if (next_stage.save_to_flash || !next_stage.save_as_name.empty()) {
                next_stage.raw_expo_json = std::move(raw_body);
            }

            if (g_map_sync_mutex && xSemaphoreTake(g_map_sync_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                g_staged_map = std::move(next_stage);
                xSemaphoreGive(g_map_sync_mutex);
                robot_core::WsCommand q;
                q.type = robot_core::WsCmdType::SYNC_MAP;
                enqueue_cmd(q);
                req->send(200, "application/json", "{\"ok\":true}");
            } else {
                req->send(503, "application/json", "{\"error\":\"busy\"}");
            }
        });
    g_portal.begin(handle_ws_command, []() { return g_log.build_session_header(); });

    Serial.println("[BOOT] 5/6 ctrl_safety task");
    xTaskCreatePinnedToCore(control_safety_task, "ctrl_safety", 12288, nullptr, 5, nullptr, 1);
    Serial.println("[BOOT] 6/6 setup complete");
}

void robot_app_loop() {
    g_log.flush_nonblocking(16);

    static uint32_t last_ws_ms = 0;
    static uint32_t last_tables_ms = 0;
    static uint32_t last_tables_ver = 0;
    static uint32_t last_mapped_tables_ver = 0;
    const uint32_t now = millis();

    if (g_portal.consume_new_client()) {
        g_request_full_map_sync.store(true);
        last_tables_ver = 0; // Force tables resend to new client
        last_mapped_tables_ver = 0;
    }

    if (now - last_ws_ms >= 200) {
        last_ws_ms = now;

        StatusSnapshot snap;
        portENTER_CRITICAL(&g_snap_mux);
        snap = g_snap;
        portEXIT_CRITICAL(&g_snap_mux);

        JsonDocument doc;
        doc["type"] = "status";
        doc["coreState"] = core_state_str(snap.core_state);
        doc["deliveryState"] = delivery_state_str(snap.delivery_state);
        doc["mapType"] = (snap.map_type == robot_core::MapType::DYNAMIC) ? "dynamic" : "fixed";
        doc["mode"] = (snap.mapping_mode == robot_core::MappingMode::AUTONOMOUS) ? "autonomous" : "manual";
        doc["capabilities"]["dynamicMap"] = true;
        doc["imuReady"] = snap.imu_ready;
        doc["dynamicLimitReached"] = snap.dynamic_limit_reached;
        doc["blockReason"] = snap.block_reason;
        doc["pwmL"] = snap.left_pwm;
        doc["pwmR"] = snap.right_pwm;
        doc["dirL"] = snap.left_dir;
        doc["dirR"] = snap.right_dir;
        doc["us"]["c"] = snap.us_c_m;
        doc["us"]["l"] = snap.us_l_m;
        doc["us"]["r"] = snap.us_r_m;
        doc["us"]["cs"] = snap.us_c_st;
        doc["us"]["ls"] = snap.us_l_st;
        doc["us"]["rs"] = snap.us_r_st;
        doc["encL"] = snap.enc_l_ticks;
        doc["encR"] = snap.enc_r_ticks;
        doc["encLmps"] = snap.enc_l_mps;
        doc["encRmps"] = snap.enc_r_mps;
        doc["tgtLmps"] = snap.tgt_l_mps;
        doc["tgtRmps"] = snap.tgt_r_mps;
        doc["pidErrL"] = snap.pid_err_l;
        doc["pidErrR"] = snap.pid_err_r;
        doc["pidMs"] = robot_config::MOTOR_PID_INTERVAL_MS;
        doc["distTravM"] = snap.dist_trav_m;
        doc["distRemM"] = snap.dist_rem_m;
        doc["pathDistM"] = snap.path_dist_m;
        doc["wpIdx"] = snap.wp_idx;
        doc["wpTotal"] = snap.wp_total;
        doc["editorMode"] = snap.editor_mode;
        doc["homePose"]["x"] = snap.home_pose.x;
        doc["homePose"]["y"] = snap.home_pose.y;
        doc["homePose"]["h"] = snap.home_pose.heading;
        doc["gyroZ"] = snap.gyro_z_rps;
        doc["gyroBias"] = snap.gyro_bias_rps;
        doc["hErr"] = snap.heading_err_rad;
        doc["imuDtMs"] = snap.imu_dt_ms;
        doc["imuStale"] = snap.imu_stale;
        doc["ctrlMode"] = snap.ctrl_mode;
        doc["uiMode"] = snap.ui_mode;
        doc["autoState"] = snap.auto_state;
        doc["autoValidRays"] = snap.auto_valid_rays;
        doc["autoInvalidRays"] = snap.auto_invalid_rays;
        doc["autoSweeps"] = snap.auto_sweeps;
        doc["hasSavedAutoMap"] = g_has_saved_auto_map.load();
        doc["servoTrim"] = snap.servo_trim_deg;
        doc["servoDeg"] = snap.servo_deg;
        doc["autoPhase"] = snap.auto_phase;
        doc["navState"] = snap.nav_state;
        doc["frontier"]["active"] = snap.has_frontier;
        doc["frontier"]["x"] = snap.frontier_x;
        doc["frontier"]["y"] = snap.frontier_y;
        doc["targetHeading"] = snap.target_heading;
        doc["obstacle"]["detected"] = snap.obstacle_detected;
        doc["obstacle"]["dist"] = snap.obstacle_dist_m;
        doc["obstacle"]["src"] = snap.obstacle_src;
        doc["avoidDir"] = snap.avoid_dir;
        doc["lastSensorOkMs"] = snap.last_sensor_ok_age_ms;
        doc["sensorTimeouts"] = snap.sensor_timeouts;
        doc["navFailures"] = snap.nav_failures;
        doc["deliveryError"] = snap.delivery_error;
        doc["mapMeta"]["w"] = snap.map_w;
        doc["mapMeta"]["h"] = snap.map_h;
        doc["mapMeta"]["res"] = snap.map_res;
        doc["mapMeta"]["ox"] = snap.map_ox;
        doc["mapMeta"]["oy"] = snap.map_oy;
        if (snap.path_len > 0) {
            JsonArray parr = doc["path"].to<JsonArray>();
            for (uint8_t i = 0; i < snap.path_len; ++i) {
                JsonArray pt = parr.add<JsonArray>();
                pt.add(snap.path_pts[i][0]);
                pt.add(snap.path_pts[i][1]);
            }
        }
        doc["cmdSeq"] = snap.cmd_seq;
        doc["cmdOk"] = snap.cmd_ok;
        doc["cmdMsg"] = snap.cmd_msg;
        doc["tuning"]["minPwm"] = snap.tuning.min_pwm;
        doc["tuning"]["kp"] = snap.tuning.pid_kp;
        doc["tuning"]["ki"] = snap.tuning.pid_ki;
        doc["tuning"]["drvSpd"] = snap.tuning.drive_speed_mps;
        doc["tuning"]["mapSpd"] = snap.tuning.mapping_speed_mps;
        doc["tuning"]["obsDist"] = snap.tuning.obstacle_dist_m;
        doc["tuning"]["gyroGain"] = snap.tuning.gyro_straight_gain;
        doc["tuning"]["driftPen"] = snap.tuning.loc_drift_penalty;
        doc["tuning"]["openLoop"] = snap.tuning.open_loop_drive;
        doc["tuning"]["irLvl"] = snap.tuning.ir_active_level;
        doc["tuning"]["lSign"] = snap.tuning.left_motor_sign;
        doc["tuning"]["rSign"] = snap.tuning.right_motor_sign;
        doc["tuning"]["imuSign"] = snap.tuning.imu_gyro_z_sign;
        doc["tuning"]["motBal"] = snap.tuning.motor_balance_pct;
        doc["tuning"]["buzEn"] = snap.tuning.buzzer_enabled;
        doc["tuning"]["buzTone"] = snap.tuning.buzzer_passive_tone;
        doc["locConf"] = snap.loc_conf;
        doc["pose"]["x"] = snap.pose.x;
        doc["pose"]["y"] = snap.pose.y;
        doc["pose"]["h"] = snap.pose.heading;
        doc["tray"]["raw"] = snap.tray_raw;
        doc["tray"]["confirmedState"] = robot_fw::TrayIRDriver::item_state_str(snap.tray_confirmed);
        doc["tray"]["sensorStatus"] = snap.tray_fault ? "SENSOR ERROR" : "OK";
        doc["tray"]["deliveryState"] = delivery_state_str(snap.delivery_state);
        doc["tray"]["autoReturnEnabled"] = snap.auto_return_enabled;
        doc["tray"]["buzzerActive"] = snap.buzzer_active;
        doc["tray"]["badge"] = tray_badge_str(snap.tray_confirmed, snap.tray_fault, snap.delivery_state);

        std::string out;
        serializeJson(doc, out);
        g_portal.broadcast_ws(out);
    }

    if (g_tables_mutex && (now - last_tables_ms >= 200)) {
        std::vector<robot_fw::TableRecord> tables_copy;
        std::vector<robot_fw::TableRecord> mapped_copy;
        uint32_t ver_copy = 0;
        uint32_t mver_copy = 0;
        const bool periodic_due = (now - last_tables_ms >= 2000);
        bool send_demo = false;
        bool send_mapped = false;
        if (xSemaphoreTake(g_tables_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            ver_copy = g_tables_version;
            mver_copy = g_mapped_tables_version;
            send_demo = (ver_copy != 0) && (periodic_due || last_tables_ver != ver_copy);
            send_mapped = (mver_copy != 0) && (periodic_due || last_mapped_tables_ver != mver_copy);
            if (send_demo) tables_copy = g_tables_snap;
            if (send_mapped) mapped_copy = g_mapped_tables_snap;
            xSemaphoreGive(g_tables_mutex);
        }
        auto broadcast_table_list = [&](const char* scope, const std::vector<robot_fw::TableRecord>& list) {
            JsonDocument tdoc;
            tdoc["type"] = "tables";
            tdoc["scope"] = scope;
            JsonArray arr = tdoc["tables"].to<JsonArray>();
            for (const auto& t : list) {
                JsonObject o = arr.add<JsonObject>();
                o["id"] = t.id;
                o["code"] = t.code.empty() ? ("T" + std::to_string(t.id)).c_str() : t.code.c_str();
                o["name"] = t.name.c_str();
                o["mx"] = t.marker_x_m;
                o["my"] = t.marker_y_m;
                o["sx"] = t.stop_x_m;
                o["sy"] = t.stop_y_m;
                o["sh"] = t.stop_heading_rad;
                o["w"] = t.width_m;
                o["h"] = t.height_m;
                o["rot"] = t.rotation_rad;
                o["clearance"] = t.clearance_m;
                o["color"] = t.color.empty() ? "#f59e0b" : t.color.c_str();
            }
            std::string tout;
            serializeJson(tdoc, tout);
            g_portal.broadcast_ws(tout);
        };
        if (send_demo || send_mapped) {
            last_tables_ms = now;
        }
        if (send_demo) {
            last_tables_ver = ver_copy;
            broadcast_table_list("demo", tables_copy);
        }
        if (send_mapped) {
            last_mapped_tables_ver = mver_copy;
            broadcast_table_list("mapped", mapped_copy);
        }
    }

    static std::vector<robot_core::CellPatch> full_send_buf;
    static robot_core::GridHeader full_send_hdr;
    static size_t full_send_idx = 0;
    static bool full_send_active = false;
    static bool full_send_reset = false;

    static uint32_t last_patch_ms = 0;
    if (g_patch_mutex && (now - last_patch_ms >= 150)) {
        if (!full_send_active && xSemaphoreTake(g_patch_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            if (g_has_full_map_pending) {
                full_send_buf = std::move(g_full_map_cells);
                full_send_hdr = g_full_map_hdr;
                g_has_full_map_pending = false;
                full_send_idx = 0;
                full_send_active = true;
                full_send_reset = true;
            }
            xSemaphoreGive(g_patch_mutex);
        }

        if (full_send_active) {
            last_patch_ms = now;
            JsonDocument fdoc;
            fdoc["type"] = "map_full";
            fdoc["scope"] = (g_ui_mode == UiMode::ROBOT_DEMO || g_ui_mode == UiMode::MAP_EDITOR || g_ui_mode == UiMode::MAPPED_NAV) ? "demo" : "sensor";
            fdoc["reset"] = full_send_reset;
            full_send_reset = false;
            fdoc["meta"]["w"] = full_send_hdr.width_cells;
            fdoc["meta"]["h"] = full_send_hdr.height_cells;
            fdoc["meta"]["res"] = full_send_hdr.resolution_m;
            fdoc["meta"]["ox"] = full_send_hdr.origin_x_m;
            fdoc["meta"]["oy"] = full_send_hdr.origin_y_m;
            JsonArray arr = fdoc["cells"].to<JsonArray>();
            const size_t end_i = std::min(full_send_idx + 80, full_send_buf.size());
            for (size_t i = full_send_idx; i < end_i; ++i) {
                JsonObject o = arr.add<JsonObject>();
                o["gx"] = full_send_buf[i].gx;
                o["gy"] = full_send_buf[i].gy;
                o["v"] = full_send_buf[i].value;
            }
            full_send_idx = end_i;
            if (full_send_idx >= full_send_buf.size()) {
                full_send_active = false;
                full_send_buf.clear();
            }
            std::string fout;
            serializeJson(fdoc, fout);
            g_portal.broadcast_ws(fout);
        } else {
            std::vector<robot_core::CellPatch> batch;
            if (xSemaphoreTake(g_patch_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                if (!g_pending_patches.empty()) {
                    const size_t n = std::min<size_t>(48, g_pending_patches.size());
                    batch.assign(g_pending_patches.begin(), g_pending_patches.begin() + n);
                    g_pending_patches.erase(g_pending_patches.begin(), g_pending_patches.begin() + n);
                }
                xSemaphoreGive(g_patch_mutex);
            }
            if (!batch.empty()) {
                last_patch_ms = now;
                JsonDocument pdoc;
                pdoc["type"] = "map_patch";
                JsonArray arr = pdoc["cells"].to<JsonArray>();
                for (const auto& c : batch) {
                    JsonObject o = arr.add<JsonObject>();
                    o["gx"] = c.gx;
                    o["gy"] = c.gy;
                    o["v"] = c.value;
                }
                std::string pout;
                serializeJson(pdoc, pout);
                g_portal.broadcast_ws(pout);
            }
        }
    }
    delay(20);
}
