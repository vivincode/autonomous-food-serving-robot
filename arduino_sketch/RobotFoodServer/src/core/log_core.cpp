#include "log_core.h"

#include <LittleFS.h>
#include <esp_system.h>
#include "../config.h"
#include "../robot_core.h"

namespace robot_fw {

namespace {
const char* map_reset_reason(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:  return "power_on";
        case ESP_RST_SW:       return "software";
        case ESP_RST_PANIC:    return "panic_crash";
        case ESP_RST_INT_WDT:  return "int_watchdog";
        case ESP_RST_TASK_WDT: return "task_watchdog";
        case ESP_RST_WDT:      return "other_watchdog";
        case ESP_RST_BROWNOUT: return "brownout";
        default:               return "other";
    }
}
} // namespace

void LogCore::begin(const char* session_name) {
    portENTER_CRITICAL(&mux_);
    if (session_name) session_name_ = session_name;
    buffer_.reset(psramFound() ? 1024 : 256);
    portEXIT_CRITICAL(&mux_);

    reset_reason_ = map_reset_reason(esp_reset_reason());
    LittleFS.begin(true);
    if (strcmp(reset_reason_, "brownout") == 0 ||
        strcmp(reset_reason_, "panic_crash") == 0 ||
        strstr(reset_reason_, "watchdog") != nullptr) {
        record_fault_flash(reset_reason_);
    }
    Serial.println(build_session_header().c_str());
}

void LogCore::set_profile(robot_core::LogProfile profile) {
    portENTER_CRITICAL(&mux_);
    buffer_.set_profile(profile);
    portEXIT_CRITICAL(&mux_);
}

robot_core::LogProfile LogCore::profile() const {
    portENTER_CRITICAL(&mux_);
    const auto p = buffer_.profile();
    portEXIT_CRITICAL(&mux_);
    return p;
}

void LogCore::set_session_name(const char* name) {
    if (!name || name[0] == '\0') return;
    portENTER_CRITICAL(&mux_);
    session_name_ = name;
    portEXIT_CRITICAL(&mux_);
}

void LogCore::log(robot_core::LogLevel lvl, robot_core::LogType type, const std::string& json_fields) {
    portENTER_CRITICAL(&mux_);
    buffer_.push(millis(), lvl, type, json_fields);
    portEXIT_CRITICAL(&mux_);
}

void LogCore::record_fault_flash(const char* reason) {
    const uint32_t now = millis();
    if (last_flash_fault_ms_ != 0 && (now - last_flash_fault_ms_) < 5000) {
        return;
    }
    last_flash_fault_ms_ = now;
    File f = LittleFS.open("/faults.jsonl", FILE_APPEND);
    if (!f) return;
    if (f.size() > 8192) {
        f.close();
        LittleFS.remove("/faults.jsonl");
        f = LittleFS.open("/faults.jsonl", FILE_WRITE);
        if (!f) return;
    }
    f.printf("{\"t\":%lu,\"reset\":\"%s\",\"fault\":\"%s\"}\n",
             static_cast<unsigned long>(now), reset_reason_, reason ? reason : "unknown");
    f.close();
}

std::string LogCore::build_session_header() const {
    portENTER_CRITICAL(&mux_);
    const char* prof = robot_core::LogBuffer::profile_str(buffer_.profile());
    const std::string sess = session_name_;
    portEXIT_CRITICAL(&mux_);

    char buf[512];
    std::snprintf(
        buf, sizeof(buf),
        "{\"t\":%lu,\"seq\":0,\"lvl\":\"INFO\",\"type\":\"session_header\","
        "\"fw\":\"%s\",\"build\":\"%s %s\",\"board\":\"ESP-32-S3-N16R8\","
        "\"profile\":\"%s\",\"reset_reason\":\"%s\",\"session\":\"%s\","
        "\"ir_pin\":%d,\"ir_active_level\":%d,\"auto_return_default\":%s}",
        static_cast<unsigned long>(millis()),
        robot_core::project_version(), __DATE__, __TIME__,
        prof, reset_reason_, sess.c_str(),
        robot_config::IR_TRAY_SENSOR_PIN,
        robot_config::IR_SENSOR_ACTIVE_LEVEL,
        robot_config::AUTO_RETURN_DEFAULT_ENABLED ? "true" : "false");
    return std::string(buf);
}

uint32_t LogCore::dropped_count() const {
    portENTER_CRITICAL(&mux_);
    const uint32_t d = buffer_.dropped_count();
    portEXIT_CRITICAL(&mux_);
    return d;
}

void LogCore::flush_nonblocking(size_t max_lines) {
    for (size_t sent = 0; sent < max_lines; ++sent) {
        std::string line;
        bool has_line = false;
        portENTER_CRITICAL(&mux_);
        has_line = buffer_.pop(line);
        portEXIT_CRITICAL(&mux_);
        if (!has_line) break;

        if (Serial.availableForWrite() >= static_cast<int>(line.size() + 2)) {
            Serial.println(line.c_str());
        }
        if (sink_) {
            sink_(line);
        }
    }
}

} // namespace robot_fw
