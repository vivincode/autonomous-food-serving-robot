#pragma once

#include <cstdint>

namespace robot_core {

enum class TrayItemState : uint8_t {
    UNKNOWN = 0,
    ITEM_ABSENT = 1,
    ITEM_PRESENT = 2
};

enum class TrayDebounceStatus : uint8_t {
    IDLE = 0,
    BOUNCING = 1,
    CONFIRMING = 2,
    CONFIRMED = 3,
    REJECTED = 4
};

enum class TraySensorFault : uint8_t {
    NONE = 0,
    SENSOR_DISABLED = 1,
    STUCK_HIGH = 2,
    STUCK_LOW = 3,
    UNSTABLE = 4
};

struct TraySensorConfig {
    bool enabled = true;
    int active_level = 0; // 0 = active LOW, 1 = active HIGH
    uint32_t poll_interval_ms = 20;
    uint32_t debounce_ms = 50;
    uint32_t item_present_confirm_ms = 800;
    uint32_t item_removed_confirm_ms = 2000;
    // Instability / bounce rejection
    uint32_t bounce_window_ms = 500;
    uint16_t bounce_max_edges = 6;
    // Optional stuck-signal diagnostic timeouts (0 = disabled so steady plates never false-fault)
    uint32_t stuck_high_timeout_ms = 0;
    uint32_t stuck_low_timeout_ms = 0;
};

struct TraySensorUpdate {
    int raw_level = 0;
    TrayItemState confirmed_state = TrayItemState::UNKNOWN;
    TrayItemState previous_state = TrayItemState::UNKNOWN;
    TrayItemState new_state = TrayItemState::UNKNOWN;
    TrayDebounceStatus debounce_status = TrayDebounceStatus::IDLE;
    TraySensorFault fault = TraySensorFault::NONE;
    uint32_t detection_duration_ms = 0;
    bool state_changed = false;
    bool fault_active = false;
};

class TrayPresenceFilter {
public:
    explicit TrayPresenceFilter(const TraySensorConfig& cfg = TraySensorConfig());

    void reset(const TraySensorConfig& cfg);
    void clear_fault();

    TraySensorUpdate update(int raw_level, uint32_t now_ms);

    TrayItemState confirmed_state() const { return confirmed_state_; }
    TraySensorFault fault() const { return fault_; }
    bool has_fault() const { return fault_ != TraySensorFault::NONE; }
    int last_raw_level() const { return last_raw_level_; }

private:
    TrayItemState map_raw_to_presence(int raw_level) const;

    TraySensorConfig cfg_;
    TrayItemState confirmed_state_ = TrayItemState::UNKNOWN;
    TrayItemState candidate_state_ = TrayItemState::UNKNOWN;
    TraySensorFault fault_ = TraySensorFault::NONE;

    bool initialized_ = false;
    int last_raw_level_ = -1;
    uint32_t raw_stable_since_ms_ = 0;
    uint32_t candidate_since_ms_ = 0;
    uint32_t bounce_window_start_ms_ = 0;
    uint16_t bounce_edges_ = 0;
    uint32_t last_poll_ms_ = 0;
};

} // namespace robot_core
