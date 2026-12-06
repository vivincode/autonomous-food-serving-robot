#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_core {

enum class LogLevel : uint8_t {
    INFO = 0,
    WARN = 1,
    ERROR = 2
};

enum class LogProfile : uint8_t {
    OFF = 0,
    EVENTS = 1,
    NORMAL = 2,
    VERBOSE = 3
};

enum class LogType : uint8_t {
    MOTOR = 0,
    ENC,
    US,
    IR_TRAY,
    IMU,
    POSE,
    STATE,
    SAFETY,
    NAV,
    SYS,
    EVENT
};

class LogBuffer {
public:
    explicit LogBuffer(size_t capacity = 256);

    void reset(size_t capacity);
    void set_profile(LogProfile profile) { profile_ = profile; }
    LogProfile profile() const { return profile_; }

    bool should_log(LogLevel lvl, LogType type) const;

    // Non-blocking push: if full, drops the oldest line and increments dropped_count.
    // Returns true if accepted into buffer (or false if filtered by profile).
    bool push(uint32_t t_ms, LogLevel lvl, LogType type, const std::string& json_fields);

    bool pop(std::string& out_jsonl);
    size_t size() const { return count_; }
    size_t capacity() const { return ring_.size(); }
    uint32_t dropped_count() const { return dropped_; }
    uint32_t next_seq() const { return seq_; }

    static const char* level_str(LogLevel lvl);
    static const char* type_str(LogType type);
    static const char* profile_str(LogProfile p);

private:
    std::vector<std::string> ring_;
    size_t head_ = 0;
    size_t tail_ = 0;
    size_t count_ = 0;
    uint32_t seq_ = 1;
    uint32_t dropped_ = 0;
    LogProfile profile_ = LogProfile::NORMAL;
};

// Format helper for ir_tray JSON fields (no leading/trailing braces).
std::string format_ir_tray_fields(int raw_level,
                                  const char* confirmed_state,
                                  const char* prev_state,
                                  const char* new_state,
                                  const char* debounce_status,
                                  uint32_t detection_duration_ms,
                                  const char* fault_status);

} // namespace robot_core
