#include "storage_tables.h"

#include <ArduinoJson.h>
#include <LittleFS.h>

namespace robot_fw {

bool StorageTables::begin() {
    return LittleFS.begin(true);
}

bool StorageTables::save_map(const robot_core::OccupancyGrid& grid, const char* path) {
    File f = LittleFS.open(path ? path : "/map.bin", FILE_WRITE);
    if (!f) return false;
    const robot_core::GridHeader hdr = grid.header();
    const auto& cells = grid.raw_cells();
    const size_t w1 = f.write(reinterpret_cast<const uint8_t*>(&hdr), sizeof(hdr));
    const size_t w2 = f.write(reinterpret_cast<const uint8_t*>(cells.data()), cells.size());
    f.close();
    return (w1 == sizeof(hdr)) && (w2 == cells.size());
}

bool StorageTables::load_map(robot_core::OccupancyGrid& grid, const char* path) {
    File f = LittleFS.open(path ? path : "/map.bin", FILE_READ);
    if (!f) return false;
    robot_core::GridHeader hdr;
    if (f.read(reinterpret_cast<uint8_t*>(&hdr), sizeof(hdr)) != sizeof(hdr)) {
        f.close();
        return false;
    }
    if (hdr.width_cells <= 0 || hdr.height_cells <= 0) {
        f.close();
        return false;
    }
    const size_t n = static_cast<size_t>(hdr.width_cells) * static_cast<size_t>(hdr.height_cells);
    std::vector<int8_t> data(n, 0);
    const size_t rd = f.read(reinterpret_cast<uint8_t*>(data.data()), n);
    f.close();
    if (rd != n) return false;
    return grid.load_from_buffer(hdr, data);
}

bool StorageTables::save_tables(const std::vector<TableRecord>& tables, const char* path) {
    if (!path) return false;
    JsonDocument doc;
    JsonArray arr = doc.to<JsonArray>();
    for (const auto& t : tables) {
        JsonObject obj = arr.add<JsonObject>();
        obj["id"] = t.id;
        obj["code"] = t.code.empty() ? ("T" + std::to_string(t.id)).c_str() : t.code.c_str();
        obj["name"] = t.name.c_str();
        obj["mx"] = t.marker_x_m;
        obj["my"] = t.marker_y_m;
        obj["sx"] = t.stop_x_m;
        obj["sy"] = t.stop_y_m;
        obj["sh"] = t.stop_heading_rad;
        obj["w"] = t.width_m;
        obj["h"] = t.height_m;
        obj["rot"] = t.rotation_rad;
        obj["clearance"] = t.clearance_m;
        obj["color"] = t.color.empty() ? "#f59e0b" : t.color.c_str();
    }
    File f = LittleFS.open(path, FILE_WRITE);
    if (!f) return false;
    serializeJson(doc, f);
    f.close();
    return true;
}

bool StorageTables::load_tables(std::vector<TableRecord>& tables, const char* path) {
    tables.clear();
    if (!path || !LittleFS.exists(path)) return true;
    File f = LittleFS.open(path, FILE_READ);
    if (!f) return false;
    JsonDocument doc;
    const DeserializationError err = deserializeJson(doc, f);
    f.close();
    if (err || !doc.is<JsonArray>()) return false;

    for (JsonObject obj : doc.as<JsonArray>()) {
        TableRecord t;
        t.id = obj["id"] | 0;
        t.code = obj["code"] | ("T" + std::to_string(t.id)).c_str();
        t.name = obj["name"] | "Table";
        t.marker_x_m = obj["mx"] | 0.0f;
        t.marker_y_m = obj["my"] | 0.0f;
        t.stop_x_m = obj["sx"] | t.marker_x_m;
        t.stop_y_m = obj["sy"] | t.marker_y_m;
        t.stop_heading_rad = obj["sh"] | 0.0f;
        t.width_m = obj["w"] | 0.30f;
        t.height_m = obj["h"] | 0.30f;
        t.rotation_rad = obj["rot"] | 0.0f;
        t.clearance_m = obj["clearance"] | 0.19f;
        t.color = obj["color"] | "#f59e0b";
        tables.push_back(t);
    }
    return true;
}

bool StorageTables::save_servo_trim(int trim_deg) {
    File f = LittleFS.open("/servo_trim.txt", FILE_WRITE);
    if (!f) return false;
    f.printf("%d\n", trim_deg);
    f.close();
    return true;
}

bool StorageTables::load_servo_trim(int& out_trim_deg) {
    if (!LittleFS.exists("/servo_trim.txt")) return false;
    File f = LittleFS.open("/servo_trim.txt", FILE_READ);
    if (!f) return false;
    const long val = f.parseInt();
    f.close();
    if (val < -90 || val > 90) return false;
    out_trim_deg = static_cast<int>(val);
    return true;
}

bool StorageTables::save_tuning(const RuntimeTuning& t) {
    JsonDocument doc;
    doc["minPwm"] = t.min_pwm;
    doc["kp"] = t.pid_kp;
    doc["ki"] = t.pid_ki;
    doc["drvSpd"] = t.drive_speed_mps;
    doc["mapSpd"] = t.mapping_speed_mps;
    doc["obsDist"] = t.obstacle_dist_m;
    doc["gyroGain"] = t.gyro_straight_gain;
    doc["driftPen"] = t.loc_drift_penalty;
    doc["openLoop"] = t.open_loop_drive;
    doc["irLvl"] = t.ir_active_level;
    doc["lSign"] = t.left_motor_sign;
    doc["rSign"] = t.right_motor_sign;
    doc["imuSign"] = t.imu_gyro_z_sign;
    doc["motBal"] = t.motor_balance_pct;
    doc["buzEn"] = t.buzzer_enabled;
    doc["buzTone"] = t.buzzer_passive_tone;
    File f = LittleFS.open("/tuning.json", FILE_WRITE);
    if (!f) return false;
    serializeJson(doc, f);
    f.close();
    return true;
}

bool StorageTables::load_tuning(RuntimeTuning& out_t) {
    if (!LittleFS.exists("/tuning.json")) return false;
    File f = LittleFS.open("/tuning.json", FILE_READ);
    if (!f) return false;
    JsonDocument doc;
    const DeserializationError err = deserializeJson(doc, f);
    f.close();
    if (err) return false;
    out_t.min_pwm = doc["minPwm"] | out_t.min_pwm;
    out_t.pid_kp = doc["kp"] | out_t.pid_kp;
    out_t.pid_ki = doc["ki"] | out_t.pid_ki;
    out_t.drive_speed_mps = doc["drvSpd"] | out_t.drive_speed_mps;
    out_t.mapping_speed_mps = doc["mapSpd"] | out_t.mapping_speed_mps;
    out_t.obstacle_dist_m = doc["obsDist"] | out_t.obstacle_dist_m;
    out_t.gyro_straight_gain = doc["gyroGain"] | out_t.gyro_straight_gain;
    out_t.loc_drift_penalty = doc["driftPen"] | out_t.loc_drift_penalty;
    out_t.open_loop_drive = doc["openLoop"] | out_t.open_loop_drive;
    out_t.ir_active_level = doc["irLvl"] | out_t.ir_active_level;
    out_t.left_motor_sign = doc["lSign"] | out_t.left_motor_sign;
    out_t.right_motor_sign = doc["rSign"] | out_t.right_motor_sign;
    out_t.imu_gyro_z_sign = doc["imuSign"] | out_t.imu_gyro_z_sign;
    out_t.motor_balance_pct = doc["motBal"] | out_t.motor_balance_pct;
    out_t.buzzer_enabled = doc["buzEn"] | out_t.buzzer_enabled;
    out_t.buzzer_passive_tone = doc["buzTone"] | out_t.buzzer_passive_tone;
    return true;
}

bool StorageTables::save_home_pose(float x, float y, float heading_rad, const char* path) {
    if (!path) return false;
    JsonDocument doc;
    doc["x"] = x;
    doc["y"] = y;
    doc["h"] = heading_rad;
    File f = LittleFS.open(path, FILE_WRITE);
    if (!f) return false;
    serializeJson(doc, f);
    f.close();
    return true;
}

bool StorageTables::load_home_pose(float& x, float& y, float& heading_rad, const char* path) {
    if (!path || !LittleFS.exists(path)) return false;
    File f = LittleFS.open(path, FILE_READ);
    if (!f) return false;
    JsonDocument doc;
    const DeserializationError err = deserializeJson(doc, f);
    f.close();
    if (err) return false;
    x = doc["x"] | 0.0f;
    y = doc["y"] | 0.0f;
    heading_rad = doc["h"] | 0.0f;
    return true;
}

bool StorageTables::save_raw_file(const char* path, const std::string& content) {
    if (!path) return false;
    if (std::string(path).rfind("/maps/", 0) == 0 && !LittleFS.exists("/maps")) {
        LittleFS.mkdir("/maps");
    }
    File f = LittleFS.open(path, FILE_WRITE);
    if (!f) return false;
    const size_t n = f.write(reinterpret_cast<const uint8_t*>(content.data()), content.size());
    f.close();
    return n == content.size();
}

bool StorageTables::load_raw_file(const char* path, std::string& out_content) {
    out_content.clear();
    if (!path || !LittleFS.exists(path)) return false;
    File f = LittleFS.open(path, FILE_READ);
    if (!f) return false;
    const size_t sz = f.size();
    out_content.resize(sz);
    if (sz > 0) {
        f.read(reinterpret_cast<uint8_t*>(&out_content[0]), sz);
    }
    f.close();
    return true;
}

bool StorageTables::has_file(const char* path) const {
    return path && LittleFS.exists(path);
}

bool StorageTables::list_named_maps(std::vector<std::string>& out_names) {
    out_names.clear();
    if (!LittleFS.exists("/maps")) return true;
    File dir = LittleFS.open("/maps");
    if (!dir || !dir.isDirectory()) return false;
    for (;;) {
        File entry = dir.openNextFile();
        if (!entry) break;
        if (!entry.isDirectory()) {
            std::string name = entry.name();
            const size_t slash = name.find_last_of('/');
            if (slash != std::string::npos) name = name.substr(slash + 1);
            const size_t dot = name.rfind(".json");
            if (dot != std::string::npos) name = name.substr(0, dot);
            if (!name.empty()) out_names.push_back(name);
        }
        entry.close();
    }
    dir.close();
    return true;
}

} // namespace robot_fw
