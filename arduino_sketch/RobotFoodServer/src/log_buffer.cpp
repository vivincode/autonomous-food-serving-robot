#include "log_buffer.h"

#include <cstdio>

namespace robot_core {

LogBuffer::LogBuffer(size_t capacity) {
    reset(capacity);
}

void LogBuffer::reset(size_t capacity) {
    if (capacity == 0) capacity = 16;
    ring_.assign(capacity, std::string());
    head_ = 0;
    tail_ = 0;
    count_ = 0;
    seq_ = 1;
    dropped_ = 0;
}

const char* LogBuffer::level_str(LogLevel lvl) {
    switch (lvl) {
        case LogLevel::INFO:  return "INFO";
        case LogLevel::WARN:  return "WARN";
        case LogLevel::ERROR: return "ERROR";
    }
    return "INFO";
}

const char* LogBuffer::type_str(LogType type) {
    switch (type) {
        case LogType::MOTOR:   return "motor";
        case LogType::ENC:     return "enc";
        case LogType::US:      return "us";
        case LogType::IR_TRAY: return "ir_tray";
        case LogType::IMU:     return "imu";
        case LogType::POSE:    return "pose";
        case LogType::STATE:   return "state";
        case LogType::SAFETY:  return "safety";
        case LogType::NAV:     return "nav";
        case LogType::SYS:     return "sys";
        case LogType::EVENT:   return "event";
    }
    return "event";
}

const char* LogBuffer::profile_str(LogProfile p) {
    switch (p) {
        case LogProfile::OFF:     return "off";
        case LogProfile::EVENTS:  return "events";
        case LogProfile::NORMAL:  return "normal";
        case LogProfile::VERBOSE: return "verbose";
    }
    return "normal";
}

bool LogBuffer::should_log(LogLevel lvl, LogType type) const {
    if (profile_ == LogProfile::OFF) {
        return false;
    }
    if (profile_ == LogProfile::EVENTS) {
        if (lvl == LogLevel::WARN || lvl == LogLevel::ERROR) return true;
        return (type == LogType::STATE || type == LogType::SAFETY ||
                type == LogType::EVENT || type == LogType::IR_TRAY);
    }
    // NORMAL and VERBOSE accept all types (calling rate differs in tasks).
    return true;
}

bool LogBuffer::push(uint32_t t_ms, LogLevel lvl, LogType type, const std::string& json_fields) {
    if (!should_log(lvl, type)) {
        return false;
    }

    char header[160];
    std::snprintf(header, sizeof(header),
                  "{\"t\":%lu,\"seq\":%lu,\"lvl\":\"%s\",\"type\":\"%s\"",
                  static_cast<unsigned long>(t_ms),
                  static_cast<unsigned long>(seq_++),
                  level_str(lvl),
                  type_str(type));

    std::string line(header);
    if (!json_fields.empty()) {
        line += ",";
        line += json_fields;
    }
    line += "}";

    if (count_ == ring_.size()) {
        // Drop oldest entry without blocking.
        head_ = (head_ + 1) % ring_.size();
        --count_;
        ++dropped_;
    }

    ring_[tail_] = std::move(line);
    tail_ = (tail_ + 1) % ring_.size();
    ++count_;
    return true;
}

bool LogBuffer::pop(std::string& out_jsonl) {
    if (count_ == 0) return false;
    out_jsonl = std::move(ring_[head_]);
    ring_[head_].clear();
    head_ = (head_ + 1) % ring_.size();
    --count_;
    return true;
}

std::string format_ir_tray_fields(int raw_level,
                                  const char* confirmed_state,
                                  const char* prev_state,
                                  const char* new_state,
                                  const char* debounce_status,
                                  uint32_t detection_duration_ms,
                                  const char* fault_status) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "\"raw\":%d,\"confirmed\":\"%s\",\"prev_state\":\"%s\",\"new_state\":\"%s\","
        "\"debounce\":\"%s\",\"duration_ms\":%lu,\"fault\":\"%s\"",
        (raw_level != 0) ? 1 : 0,
        confirmed_state ? confirmed_state : "UNKNOWN",
        prev_state ? prev_state : "UNKNOWN",
        new_state ? new_state : "UNKNOWN",
        debounce_status ? debounce_status : "idle",
        static_cast<unsigned long>(detection_duration_ms),
        fault_status ? fault_status : "none");
    return std::string(buf);
}

} // namespace robot_core
