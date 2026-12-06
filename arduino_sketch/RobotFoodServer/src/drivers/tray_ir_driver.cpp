#include "tray_ir_driver.h"
#include <Arduino.h>
#include "../config.h"

namespace robot_fw {

void TrayIRDriver::begin() {
    pinMode(robot_config::IR_TRAY_SENSOR_PIN,
            (robot_config::IR_SENSOR_ACTIVE_LEVEL == 0) ? INPUT_PULLUP : INPUT);
    robot_core::TraySensorConfig cfg;
    cfg.enabled = robot_config::IR_SENSOR_ENABLED;
    cfg.active_level = robot_config::IR_SENSOR_ACTIVE_LEVEL;
    cfg.poll_interval_ms = robot_config::IR_SENSOR_POLL_INTERVAL_MS;
    cfg.debounce_ms = robot_config::IR_SENSOR_DEBOUNCE_MS;
    cfg.item_present_confirm_ms = robot_config::IR_ITEM_PRESENT_CONFIRM_MS;
    cfg.item_removed_confirm_ms = robot_config::IR_ITEM_REMOVED_CONFIRM_MS;
    filter_.reset(cfg);
    last_poll_ms_ = 0;
}

void TrayIRDriver::set_active_level(int level) {
    pinMode(robot_config::IR_TRAY_SENSOR_PIN, (level == 0) ? INPUT_PULLUP : INPUT);
    robot_core::TraySensorConfig cfg;
    cfg.enabled = robot_config::IR_SENSOR_ENABLED;
    cfg.active_level = (level != 0) ? 1 : 0;
    cfg.poll_interval_ms = robot_config::IR_SENSOR_POLL_INTERVAL_MS;
    cfg.debounce_ms = robot_config::IR_SENSOR_DEBOUNCE_MS;
    cfg.item_present_confirm_ms = robot_config::IR_ITEM_PRESENT_CONFIRM_MS;
    cfg.item_removed_confirm_ms = robot_config::IR_ITEM_REMOVED_CONFIRM_MS;
    filter_.reset(cfg);
}

bool TrayIRDriver::poll(uint32_t now_ms, robot_core::TraySensorUpdate& out_update) {
    if (last_poll_ms_ != 0 && (now_ms - last_poll_ms_) < robot_config::IR_SENSOR_POLL_INTERVAL_MS) {
        return false;
    }
    last_poll_ms_ = now_ms;
    const int raw = digitalRead(robot_config::IR_TRAY_SENSOR_PIN);
    last_update_ = filter_.update(raw, now_ms);
    out_update = last_update_;
    return true;
}

const char* TrayIRDriver::item_state_str(robot_core::TrayItemState s) {
    switch (s) {
        case robot_core::TrayItemState::UNKNOWN:      return "UNKNOWN";
        case robot_core::TrayItemState::ITEM_ABSENT:  return "ITEM_ABSENT";
        case robot_core::TrayItemState::ITEM_PRESENT: return "ITEM_PRESENT";
    }
    return "UNKNOWN";
}

const char* TrayIRDriver::debounce_str(robot_core::TrayDebounceStatus d) {
    switch (d) {
        case robot_core::TrayDebounceStatus::IDLE:       return "idle";
        case robot_core::TrayDebounceStatus::BOUNCING:   return "bouncing";
        case robot_core::TrayDebounceStatus::CONFIRMING: return "confirming";
        case robot_core::TrayDebounceStatus::CONFIRMED:  return "confirmed";
        case robot_core::TrayDebounceStatus::REJECTED:   return "rejected";
    }
    return "idle";
}

const char* TrayIRDriver::fault_str(robot_core::TraySensorFault f) {
    switch (f) {
        case robot_core::TraySensorFault::NONE:       return "none";
        case robot_core::TraySensorFault::SENSOR_DISABLED: return "disabled";
        case robot_core::TraySensorFault::STUCK_HIGH: return "stuck_high";
        case robot_core::TraySensorFault::STUCK_LOW:  return "stuck_low";
        case robot_core::TraySensorFault::UNSTABLE:   return "unstable";
    }
    return "none";
}

} // namespace robot_fw
