#pragma once

#include <cstdint>
#include "../ultrasonic_filter.h"

namespace robot_fw {

using UltrasonicId = robot_core::UltrasonicId;
using UltrasonicStatus = robot_core::UltrasonicStatus;
using UltrasonicReading = robot_core::UltrasonicReading;

// Sequential interrupt-timed 3-sensor HC-SR04 driver (never fires sensors together).
// Delegates filtering, staleness, channel reset, and forward-corridor threat logic to
// robot_core::UltrasonicBank.
class UltrasonicDriver {
public:
    void begin();
    // Trigger next sensor when cycle interval has elapsed, and collect completed echo.
    // current_servo_rad associates CENTER readings with the active servo angle.
    bool poll(uint32_t now_ms, float current_servo_rad, UltrasonicReading& out_reading);

    // Must be called whenever the CENTER scan servo moves or parks so old-angle readings
    // never contaminate the new angle.
    void reset_center_channel();

    void set_obstacle_threshold(float m) { obstacle_threshold_m_ = m; }
    float obstacle_threshold() const { return obstacle_threshold_m_; }

    UltrasonicReading latest(UltrasonicId id) const;
    UltrasonicReading filtered(UltrasonicId id, uint32_t now_ms) const;

    robot_core::ForwardThreatResult check_forward_threat(uint32_t now_ms,
                                                         float stop_dist_m,
                                                         float half_width_m,
                                                         float center_angle_rad,
                                                         bool center_settling) const;

    bool is_sensor_healthy(UltrasonicId id, uint32_t now_ms, uint32_t fault_timeout_ms) const;
    bool any_sensor_timed_out(uint32_t now_ms, uint32_t fault_timeout_ms = 4000) const;
    const char* fault_detail(uint32_t now_ms, uint32_t fault_timeout_ms = 4000) const;

    uint32_t last_any_valid_ms() const { return bank_.last_any_valid_ms(); }
    uint32_t total_timeout_count() const { return bank_.total_timeout_count(); }
    uint8_t confirmed_sample_count(UltrasonicId id) const { return bank_.confirmed_sample_count(id); }

    static const char* status_str(UltrasonicStatus s) { return robot_core::UltrasonicBank::status_str(s); }

private:
    void trigger_sensor(UltrasonicId id);
    static int echo_pin_for(UltrasonicId id);

    mutable robot_core::UltrasonicBank bank_;
    float obstacle_threshold_m_ = 0.30f;
    uint8_t next_idx_ = 0;
    uint32_t last_trigger_ms_ = 0;
    uint32_t last_finish_ms_ = 0;
    uint32_t high_since_ms_[3] = {0, 0, 0};
    bool waiting_echo_ = false;
    UltrasonicId active_id_ = UltrasonicId::CENTER;
    uint32_t active_generation_ = 1;
    float active_servo_rad_ = 0.0f;
};

} // namespace robot_fw
