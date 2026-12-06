#pragma once

#include <cstdint>

namespace robot_core {

enum class TurnStatus : uint8_t {
    IDLE = 0,
    ACTIVE,
    COMPLETED,
    TIMED_OUT,
    STALLED,
    WRONG_DIRECTION
};

struct TurnConfig {
    float tolerance_rad = 0.08f;      // ~4.6 deg stop tolerance
    float max_omega_rps = 1.50f;
    float min_omega_rps = 0.80f;      // enough to overcome stiction at 130 mm track width
    float kp = 1.80f;
    uint32_t timeout_ms = 4500;
    uint32_t stall_timeout_ms = 1200;
    float min_progress_rad = 0.06f;
    uint32_t wrong_dir_ms = 250;
};

struct TurnStepResult {
    TurnStatus status = TurnStatus::IDLE;
    float omega_rps = 0.0f;
    float error_rad = 0.0f;
};

// Closed-loop differential-drive heading turn controller with shortest-angle
// normalization, deceleration near target, timeout, stall, and wrong-direction guards.
class TurnController {
public:
    explicit TurnController(const TurnConfig& cfg = TurnConfig());

    void set_config(const TurnConfig& cfg) { cfg_ = cfg; }
    void reset();
    void start_to(float target_heading_rad, float current_heading_rad, uint32_t now_ms);
    void start_relative(float delta_rad, float current_heading_rad, uint32_t now_ms);

    TurnStepResult update(float current_heading_rad, float live_gyro_z_rps, uint32_t now_ms);

    bool is_active() const { return active_; }
    float target_heading_rad() const { return target_heading_rad_; }
    TurnStatus last_status() const { return last_status_; }

private:
    TurnConfig cfg_;
    bool active_ = false;
    TurnStatus last_status_ = TurnStatus::IDLE;
    float target_heading_rad_ = 0.0f;
    float initial_abs_err_rad_ = 0.0f;
    float progress_ref_heading_rad_ = 0.0f;
    uint32_t start_ms_ = 0;
    uint32_t last_progress_ms_ = 0;
    uint32_t wrong_dir_since_ms_ = 0;
    uint8_t settled_ticks_ = 0;
};

} // namespace robot_core
