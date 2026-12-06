#pragma once

#include <Arduino.h>
#include "../log_buffer.h"
#include <cstdint>
#include <functional>
#include <string>

namespace robot_fw {

class LogCore {
public:
    using StreamSink = std::function<void(const std::string&)>;

    void begin(const char* session_name = "default");
    void set_stream_sink(StreamSink sink) { sink_ = sink; }
    void set_profile(robot_core::LogProfile profile);
    robot_core::LogProfile profile() const;
    void set_session_name(const char* name);

    // Thread-safe non-blocking enqueue protected by mux_ (never writes flash or blocks).
    void log(robot_core::LogLevel lvl, robot_core::LogType type, const std::string& json_fields);

    // Persist a brief fault record to LittleFS (errors/crashes only; never high-rate).
    void record_fault_flash(const char* reason);

    // Build session header JSON line (never includes WiFi passwords).
    std::string build_session_header() const;

    // Drain up to max_lines per call to USB Serial and optional network sink.
    void flush_nonblocking(size_t max_lines = 16);

    uint32_t dropped_count() const;
    const char* reset_reason_str() const { return reset_reason_; }

private:
    robot_core::LogBuffer buffer_{512};
    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    StreamSink sink_;
    std::string session_name_ = "default";
    const char* reset_reason_ = "unknown";
    uint32_t last_flash_fault_ms_ = 0;
};

} // namespace robot_fw
