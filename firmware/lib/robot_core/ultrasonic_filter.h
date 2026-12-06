#pragma once

#include <cstdint>

namespace robot_core {

enum class UltrasonicId : uint8_t {
    CENTER = 0,
    LEFT   = 1,
    RIGHT  = 2
};

enum class UltrasonicStatus : uint8_t {
    OK = 0,
    OUT_OF_RANGE,
    TIMEOUT,
    INVALID,
    STALE
};

struct UltrasonicReading {
    UltrasonicId id = UltrasonicId::CENTER;
    float distance_m = 0.0f;
    UltrasonicStatus status = UltrasonicStatus::TIMEOUT;
    uint32_t timestamp_ms = 0;
    float servo_angle_rad = 0.0f;
    uint32_t generation = 0;
};

struct UltrasonicBankConfig {
    float min_valid_m = 0.04f;
    float max_range_m = 2.50f;
    float spike_reject_diff_m = 0.35f;
    uint32_t consecutive_fail_fault = 12;
};

struct ForwardThreatResult {
    bool threat = false;
    UltrasonicId source = UltrasonicId::CENTER;
    float min_forward_dist_m = -1.0f;
    bool any_healthy_forward_sensor = false;
};

// Pure-C++ ultrasonic reading validator, multi-sample median filter,
// angle/pose-change channel resetter, staleness tracker, and corridor threat detector.
class UltrasonicBank {
public:
    explicit UltrasonicBank(const UltrasonicBankConfig& cfg = UltrasonicBankConfig());

    void reset_all();
    // Invalidates filter history and in-flight generation for one sensor (call on servo move/park).
    void reset_channel(UltrasonicId id);
    uint32_t channel_generation(UltrasonicId id) const;

    // Ingest one raw reading; returns false if dropped due to stale generation.
    bool ingest(const UltrasonicReading& raw);

    UltrasonicReading latest(UltrasonicId id) const;
    // Returns filtered reading, marking it STALE if older than max_age_ms (when max_age_ms > 0).
    UltrasonicReading filtered(UltrasonicId id, uint32_t now_ms, uint32_t max_age_ms = 600) const;

    bool is_sensor_healthy(UltrasonicId id, uint32_t now_ms, uint32_t fault_timeout_ms) const;
    bool any_sensor_faulted(uint32_t now_ms, uint32_t fault_timeout_ms) const;
    bool first_faulted_sensor(uint32_t now_ms, uint32_t fault_timeout_ms, UltrasonicId& out_id) const;

    uint32_t last_valid_ms(UltrasonicId id) const;
    uint32_t last_any_valid_ms() const;
    uint32_t total_timeout_count() const;
    uint32_t consecutive_failures(UltrasonicId id) const;
    uint8_t confirmed_sample_count(UltrasonicId id) const;

    // Real-time collision-relevant corridor check with hysteresis and staleness rejection.
    // Never treats TIMEOUT, INVALID, or STALE readings as clear space.
    ForwardThreatResult evaluate_forward_threat(uint32_t now_ms,
                                                uint32_t max_age_ms,
                                                float stop_dist_m,
                                                float hysteresis_m,
                                                float half_width_m,
                                                float center_angle_rad,
                                                bool center_settling,
                                                float center_offset_x_m,
                                                float side_offset_x_m,
                                                float left_angle_rad,
                                                float right_angle_rad);

    static const char* status_str(UltrasonicStatus s);

private:
    void update_filtered(uint8_t idx);

    UltrasonicBankConfig cfg_;
    UltrasonicReading latest_[3];
    UltrasonicReading filtered_[3];
    UltrasonicReading hist_[3][3];
    uint8_t hist_pos_[3] = {0, 0, 0};
    uint8_t hist_count_[3] = {0, 0, 0};
    uint32_t generation_[3] = {1, 1, 1};
    uint32_t last_valid_ms_[3] = {0, 0, 0};
    uint32_t consecutive_failures_[3] = {0, 0, 0};
    uint32_t timeout_count_[3] = {0, 0, 0};
    bool obstacle_latched_[3] = {false, false, false};
};

} // namespace robot_core
