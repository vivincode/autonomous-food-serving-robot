#include "tray_presence.h"

namespace robot_core {

TrayPresenceFilter::TrayPresenceFilter(const TraySensorConfig& cfg) {
    reset(cfg);
}

void TrayPresenceFilter::reset(const TraySensorConfig& cfg) {
    cfg_ = cfg;
    confirmed_state_ = TrayItemState::UNKNOWN;
    candidate_state_ = TrayItemState::UNKNOWN;
    fault_ = cfg_.enabled ? TraySensorFault::NONE : TraySensorFault::SENSOR_DISABLED;
    initialized_ = false;
    last_raw_level_ = -1;
    raw_stable_since_ms_ = 0;
    candidate_since_ms_ = 0;
    bounce_window_start_ms_ = 0;
    bounce_edges_ = 0;
    last_poll_ms_ = 0;
}

void TrayPresenceFilter::clear_fault() {
    if (!cfg_.enabled) {
        fault_ = TraySensorFault::SENSOR_DISABLED;
        return;
    }
    fault_ = TraySensorFault::NONE;
    bounce_edges_ = 0;
    raw_stable_since_ms_ = last_poll_ms_;
}

TrayItemState TrayPresenceFilter::map_raw_to_presence(int raw_level) const {
    const int normalized = (raw_level != 0) ? 1 : 0;
    const int active = (cfg_.active_level != 0) ? 1 : 0;
    return (normalized == active) ? TrayItemState::ITEM_PRESENT : TrayItemState::ITEM_ABSENT;
}

TraySensorUpdate TrayPresenceFilter::update(int raw_level, uint32_t now_ms) {
    TraySensorUpdate out;
    const int level = (raw_level != 0) ? 1 : 0;
    out.raw_level = level;
    out.previous_state = confirmed_state_;
    out.confirmed_state = confirmed_state_;
    out.new_state = confirmed_state_;

    if (!cfg_.enabled) {
        fault_ = TraySensorFault::SENSOR_DISABLED;
        out.fault = fault_;
        out.fault_active = true;
        out.debounce_status = TrayDebounceStatus::REJECTED;
        return out;
    }

    if (!initialized_) {
        initialized_ = true;
        last_raw_level_ = level;
        raw_stable_since_ms_ = now_ms;
        candidate_state_ = map_raw_to_presence(level);
        candidate_since_ms_ = now_ms;
        bounce_window_start_ms_ = now_ms;
        bounce_edges_ = 0;
        last_poll_ms_ = now_ms;
        out.debounce_status = TrayDebounceStatus::CONFIRMING;
        return out;
    }

    last_poll_ms_ = now_ms;

    if (now_ms - bounce_window_start_ms_ > cfg_.bounce_window_ms) {
        bounce_window_start_ms_ = now_ms;
        bounce_edges_ = 0;
        if (fault_ == TraySensorFault::UNSTABLE) {
            fault_ = TraySensorFault::NONE;
        }
    }

    const TrayItemState mapped = map_raw_to_presence(level);

    if (level != last_raw_level_) {
        last_raw_level_ = level;
        raw_stable_since_ms_ = now_ms;
        candidate_state_ = mapped;
        candidate_since_ms_ = now_ms;
        ++bounce_edges_;

        if (bounce_edges_ >= cfg_.bounce_max_edges) {
            fault_ = TraySensorFault::UNSTABLE;
            out.fault = fault_;
            out.fault_active = true;
            out.debounce_status = TrayDebounceStatus::REJECTED;
            return out;
        }

        // If previously stuck, changing level clears the stuck condition.
        if (fault_ == TraySensorFault::STUCK_HIGH || fault_ == TraySensorFault::STUCK_LOW) {
            fault_ = TraySensorFault::NONE;
        }

        out.debounce_status = TrayDebounceStatus::BOUNCING;
        out.fault = fault_;
        out.fault_active = (fault_ != TraySensorFault::NONE);
        return out;
    }

    const uint32_t raw_duration = now_ms - raw_stable_since_ms_;
    out.detection_duration_ms = raw_duration;

    // Check configured stuck HIGH / stuck LOW timeouts.
    if (level == 1 && cfg_.stuck_high_timeout_ms > 0 && raw_duration >= cfg_.stuck_high_timeout_ms) {
        fault_ = TraySensorFault::STUCK_HIGH;
        out.fault = fault_;
        out.fault_active = true;
        out.debounce_status = TrayDebounceStatus::REJECTED;
        return out;
    }
    if (level == 0 && cfg_.stuck_low_timeout_ms > 0 && raw_duration >= cfg_.stuck_low_timeout_ms) {
        fault_ = TraySensorFault::STUCK_LOW;
        out.fault = fault_;
        out.fault_active = true;
        out.debounce_status = TrayDebounceStatus::REJECTED;
        return out;
    }

    if (fault_ == TraySensorFault::UNSTABLE) {
        out.fault = fault_;
        out.fault_active = true;
        out.debounce_status = TrayDebounceStatus::REJECTED;
        return out;
    }

    if (raw_duration < cfg_.debounce_ms) {
        out.debounce_status = TrayDebounceStatus::BOUNCING;
        out.fault = fault_;
        out.fault_active = (fault_ != TraySensorFault::NONE);
        return out;
    }

    if (mapped == confirmed_state_) {
        out.debounce_status = TrayDebounceStatus::IDLE;
        out.fault = fault_;
        out.fault_active = (fault_ != TraySensorFault::NONE);
        return out;
    }

    const uint32_t required_confirm =
        (mapped == TrayItemState::ITEM_PRESENT) ? cfg_.item_present_confirm_ms : cfg_.item_removed_confirm_ms;
    const uint32_t cand_duration = now_ms - candidate_since_ms_;
    out.detection_duration_ms = cand_duration;

    if (cand_duration >= required_confirm) {
        confirmed_state_ = mapped;
        out.confirmed_state = confirmed_state_;
        out.new_state = confirmed_state_;
        out.state_changed = (out.previous_state != confirmed_state_);
        out.debounce_status = TrayDebounceStatus::CONFIRMED;
    } else {
        out.debounce_status = TrayDebounceStatus::CONFIRMING;
    }

    out.fault = fault_;
    out.fault_active = (fault_ != TraySensorFault::NONE);
    return out;
}

} // namespace robot_core
