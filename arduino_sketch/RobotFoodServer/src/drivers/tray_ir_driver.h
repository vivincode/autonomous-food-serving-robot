#pragma once

#include "../tray_presence.h"
#include <cstdint>

namespace robot_fw {

class TrayIRDriver {
public:
    void begin();
    void set_active_level(int level);
    // Non-blocking poll using IR_TRAY_SENSOR_PIN and IR_SENSOR_POLL_INTERVAL_MS.
    // Returns true when a poll was executed.
    bool poll(uint32_t now_ms, robot_core::TraySensorUpdate& out_update);

    const robot_core::TraySensorUpdate& last_update() const { return last_update_; }

    static const char* item_state_str(robot_core::TrayItemState s);
    static const char* debounce_str(robot_core::TrayDebounceStatus d);
    static const char* fault_str(robot_core::TraySensorFault f);

private:
    robot_core::TrayPresenceFilter filter_;
    robot_core::TraySensorUpdate last_update_;
    uint32_t last_poll_ms_ = 0;
};

} // namespace robot_fw
