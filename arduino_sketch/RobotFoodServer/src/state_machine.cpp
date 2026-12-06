#include "state_machine.h"

namespace robot_core {

bool WsCommandQueue::push(const WsCommand& cmd) {
    if (count_ >= kCapacity) {
        ++overflow_count_;
        return false;
    }
    buf_[tail_] = cmd;
    tail_ = (tail_ + 1) % kCapacity;
    ++count_;
    return true;
}

bool WsCommandQueue::pop(WsCommand& out) {
    if (count_ == 0) return false;
    out = buf_[head_];
    head_ = (head_ + 1) % kCapacity;
    --count_;
    return true;
}

void WsCommandQueue::clear() {
    head_ = 0;
    tail_ = 0;
    count_ = 0;
}

RobotStateMachine::RobotStateMachine(const StateMachineConfig& cfg)
    : cfg_(cfg), auto_return_enabled_(cfg.auto_return_default_enabled) {}

void RobotStateMachine::reset() {
    core_state_ = CoreState::BOOT;
    pre_pause_core_state_ = CoreState::IDLE;
    delivery_state_ = DeliveryState::WAITING_FOR_ITEM;
    last_confirmed_tray_ = TrayItemState::UNKNOWN;
    last_tray_fault_ = false;
    had_delivered_at_table_ = false;
    imu_ready_ = false;
    auto_return_enabled_ = cfg_.auto_return_default_enabled;
    target_table_id_ = -1;
    comm_timed_out_ = false;
    return_requested_ = false;
    return_plan_dispatched_ = false;
}

void RobotStateMachine::rollback_active_delivery() {
    if (delivery_state_ == DeliveryState::NAVIGATING_TO_TABLE) {
        if (!last_tray_fault_ && last_confirmed_tray_ == TrayItemState::ITEM_PRESENT) {
            delivery_state_ = DeliveryState::DELIVERY_READY;
        } else {
            delivery_state_ = DeliveryState::WAITING_FOR_ITEM;
        }
        target_table_id_ = -1;
    } else if (delivery_state_ == DeliveryState::RETURNING_HOME) {
        if (!last_tray_fault_ && last_confirmed_tray_ == TrayItemState::ITEM_PRESENT) {
            delivery_state_ = DeliveryState::DELIVERY_READY;
            return_plan_dispatched_ = false;
        } else if (had_delivered_at_table_) {
            delivery_state_ = DeliveryState::ITEM_REMOVED;
            // Keep return_plan_dispatched_ = true so step() does not auto-spam failed home plans;
            // command_manual_return_home() or new item placement resets it.
        } else {
            delivery_state_ = DeliveryState::WAITING_FOR_ITEM;
            return_plan_dispatched_ = false;
        }
        return_requested_ = false;
    }
}

bool RobotStateMachine::finish_boot_and_init(bool init_ok, bool imu_ok) {
    if (core_state_ == CoreState::BOOT) {
        core_state_ = CoreState::INITIALIZING;
    }
    if (core_state_ != CoreState::INITIALIZING) return false;
    imu_ready_ = imu_ok;
    const bool all_ok = init_ok && imu_ok;
    core_state_ = all_ok ? CoreState::IDLE : CoreState::SENSOR_ERROR;
    delivery_state_ = DeliveryState::WAITING_FOR_ITEM;
    return all_ok;
}

bool RobotStateMachine::set_auto_return_enabled(bool enabled) {
    auto_return_enabled_ = enabled;
    return true;
}

bool RobotStateMachine::start_manual_mapping() {
    if (!imu_ready_) return false;
    if (core_state_ == CoreState::MANUAL_MAPPING) return true;
    if (core_state_ != CoreState::IDLE && core_state_ != CoreState::PAUSED &&
        core_state_ != CoreState::ARRIVED) {
        return false;
    }
    core_state_ = CoreState::MANUAL_MAPPING;
    return true;
}

bool RobotStateMachine::start_autonomous_mapping(int32_t localization_confidence, int32_t stop_threshold) {
    if (!imu_ready_) return false;
    if (core_state_ != CoreState::IDLE && core_state_ != CoreState::PAUSED) return false;
    if (localization_confidence < stop_threshold) return false;
    core_state_ = CoreState::AUTONOMOUS_MAPPING;
    return true;
}

bool RobotStateMachine::pause() {
    if (core_state_ == CoreState::EMERGENCY_STOP || core_state_ == CoreState::BOOT ||
        core_state_ == CoreState::INITIALIZING) {
        return false;
    }
    if (core_state_ != CoreState::PAUSED) {
        pre_pause_core_state_ = core_state_;
        core_state_ = CoreState::PAUSED;
    }
    return true;
}

bool RobotStateMachine::resume() {
    if (core_state_ != CoreState::PAUSED) return false;
    core_state_ = pre_pause_core_state_;
    return true;
}

bool RobotStateMachine::stop_to_idle() {
    if (core_state_ == CoreState::EMERGENCY_STOP) return false;
    core_state_ = CoreState::IDLE;
    rollback_active_delivery();
    return_requested_ = false;
    return true;
}

bool RobotStateMachine::clear_estop(bool operator_confirmed) {
    if (core_state_ != CoreState::EMERGENCY_STOP || !operator_confirmed) return false;
    core_state_ = imu_ready_ ? CoreState::IDLE : CoreState::SENSOR_ERROR;
    return_requested_ = false;
    return_plan_dispatched_ = false;
    if (delivery_state_ == DeliveryState::NAVIGATING_TO_TABLE ||
        delivery_state_ == DeliveryState::RETURNING_HOME) {
        rollback_active_delivery();
        return_plan_dispatched_ = false;
    }
    return true;
}

bool RobotStateMachine::clear_localization_error(bool operator_confirmed) {
    if (!operator_confirmed) return false;
    if (core_state_ == CoreState::EMERGENCY_STOP || core_state_ == CoreState::SENSOR_ERROR) {
        return false;
    }
    if (core_state_ == CoreState::LOCALIZATION_ERROR ||
        core_state_ == CoreState::OBSTACLE_DETECTED ||
        core_state_ == CoreState::IDLE ||
        core_state_ == CoreState::ARRIVED) {
        core_state_ = imu_ready_ ? CoreState::IDLE : CoreState::SENSOR_ERROR;
        rollback_active_delivery();
        return_requested_ = false;
        return true;
    }
    return false;
}

bool RobotStateMachine::start_delivery_to_table(int32_t table_id) {
    if (table_id < 0 || !imu_ready_) return false;
    if (core_state_ != CoreState::IDLE && core_state_ != CoreState::ARRIVED) return false;
    if (delivery_state_ != DeliveryState::ITEM_PRESENT &&
        delivery_state_ != DeliveryState::DELIVERY_READY) {
        return false;
    }
    target_table_id_ = table_id;
    had_delivered_at_table_ = false;
    return_requested_ = false;
    return_plan_dispatched_ = false;
    core_state_ = CoreState::PLANNING;
    delivery_state_ = DeliveryState::NAVIGATING_TO_TABLE;
    return true;
}

bool RobotStateMachine::start_expo_delivery_to_table(int32_t table_id) {
    if (table_id < 0 || !imu_ready_) return false;
    if (core_state_ != CoreState::IDLE && core_state_ != CoreState::ARRIVED) return false;
    if (delivery_state_ == DeliveryState::NAVIGATING_TO_TABLE ||
        delivery_state_ == DeliveryState::RETURNING_HOME) {
        return false;
    }
    target_table_id_ = table_id;
    had_delivered_at_table_ = false;
    return_requested_ = false;
    return_plan_dispatched_ = false;
    core_state_ = CoreState::PLANNING;
    delivery_state_ = DeliveryState::NAVIGATING_TO_TABLE;
    return true;
}

bool RobotStateMachine::command_manual_return_home() {
    if (!imu_ready_) return false;
    if (core_state_ == CoreState::EMERGENCY_STOP ||
        core_state_ == CoreState::LOCALIZATION_ERROR ||
        core_state_ == CoreState::SENSOR_ERROR ||
        core_state_ == CoreState::BOOT ||
        core_state_ == CoreState::INITIALIZING) {
        return false;
    }
    if (core_state_ == CoreState::MANUAL_MAPPING || core_state_ == CoreState::AUTONOMOUS_MAPPING) {
        return false;
    }
    if (delivery_state_ == DeliveryState::RETURNING_HOME) {
        return false; // Prevent duplicate triggers on active return
    }
    return_requested_ = true;
    return_plan_dispatched_ = false;
    core_state_ = CoreState::PLANNING;
    delivery_state_ = DeliveryState::RETURNING_HOME;
    return true;
}

bool RobotStateMachine::on_path_planned(bool success) {
    if (core_state_ != CoreState::PLANNING) return false;
    if (!success) {
        core_state_ = CoreState::IDLE;
        rollback_active_delivery();
        return false;
    }
    core_state_ = CoreState::NAVIGATING;
    return true;
}

bool RobotStateMachine::on_goal_reached() {
    if (core_state_ != CoreState::NAVIGATING) return false;
    core_state_ = CoreState::ARRIVED;
    if (delivery_state_ == DeliveryState::NAVIGATING_TO_TABLE) {
        delivery_state_ = DeliveryState::ARRIVED_AT_TABLE;
        had_delivered_at_table_ = true;
    } else if (delivery_state_ == DeliveryState::RETURNING_HOME) {
        delivery_state_ = DeliveryState::HOME_ARRIVED;
        had_delivered_at_table_ = false;
        return_plan_dispatched_ = false;
    }
    return true;
}

bool RobotStateMachine::request_replan() {
    if (core_state_ != CoreState::NAVIGATING && core_state_ != CoreState::OBSTACLE_DETECTED) {
        return false;
    }
    core_state_ = CoreState::REPLANNING;
    return true;
}

bool RobotStateMachine::on_replan_result(bool success) {
    if (core_state_ != CoreState::OBSTACLE_DETECTED && core_state_ != CoreState::REPLANNING) return false;
    if (!success) {
        core_state_ = CoreState::IDLE;
        rollback_active_delivery();
        return false;
    }
    core_state_ = CoreState::NAVIGATING;
    return true;
}

StepOutcome RobotStateMachine::step(const SafetyInputs& safety, const TraySensorUpdate& tray) {
    StepOutcome out;
    last_tray_fault_ = tray.fault_active;
    if (!tray.fault_active) {
        last_confirmed_tray_ = tray.confirmed_state;
    }

    // 1. Highest priority: EMERGENCY_STOP overrides every state.
    if (safety.estop_triggered || core_state_ == CoreState::EMERGENCY_STOP) {
        core_state_ = CoreState::EMERGENCY_STOP;
        return_requested_ = false;
        return_plan_dispatched_ = false;
        out.motors_allowed = false;
        out.servo_parked_required = true;
        return out;
    }

    // 2. Critical navigation/system faults override motion & delivery/return.
    if (safety.localization_failed) {
        core_state_ = CoreState::LOCALIZATION_ERROR;
        out.motors_allowed = false;
        return out;
    }

    if (safety.critical_sensor_fault || !imu_ready_) {
        core_state_ = CoreState::SENSOR_ERROR;
        rollback_active_delivery();
        out.motors_allowed = false;
        return out;
    }

    // Recover from transient ultrasonic SENSOR_ERROR once sensors & IMU are healthy again.
    if (core_state_ == CoreState::SENSOR_ERROR && imu_ready_ && !safety.critical_sensor_fault) {
        core_state_ = CoreState::IDLE;
    }

    // 3. Communication timeout stops motors immediately.
    comm_timed_out_ = (safety.ms_since_last_comm > cfg_.comm_timeout_ms);
    if (comm_timed_out_) {
        out.motors_allowed = false;
        return out;
    }

    // 4. Obstacle detection stops motion during moving states (stationary AUTONOMOUS_MAPPING maps nearby objects without spinning/driving).
    if (safety.obstacle_detected &&
        (core_state_ == CoreState::NAVIGATING ||
         core_state_ == CoreState::MANUAL_MAPPING)) {
        core_state_ = CoreState::OBSTACLE_DETECTED;
        out.motors_allowed = false;
        return out;
    }

    // Clear manual OBSTACLE_DETECTED once obstacle clears so operator is not trapped.
    if (core_state_ == CoreState::OBSTACLE_DETECTED && !safety.obstacle_detected &&
        delivery_state_ != DeliveryState::NAVIGATING_TO_TABLE &&
        delivery_state_ != DeliveryState::RETURNING_HOME) {
        core_state_ = CoreState::IDLE;
    }

    if (tray.fault_active) {
        out.tray_fault_logged = true;
    }

    // 5. Delivery state transitions (only safe, gated transitions).
    switch (delivery_state_) {
        case DeliveryState::WAITING_FOR_ITEM:
        case DeliveryState::HOME_ARRIVED:
            if (!tray.fault_active && tray.confirmed_state == TrayItemState::ITEM_PRESENT) {
                delivery_state_ = DeliveryState::ITEM_PRESENT;
                if (core_state_ == CoreState::IDLE || core_state_ == CoreState::ARRIVED) {
                    delivery_state_ = DeliveryState::DELIVERY_READY;
                }
            } else if (delivery_state_ == DeliveryState::HOME_ARRIVED &&
                       !tray.fault_active && tray.confirmed_state == TrayItemState::ITEM_ABSENT) {
                delivery_state_ = DeliveryState::WAITING_FOR_ITEM;
                if (core_state_ == CoreState::ARRIVED) {
                    core_state_ = CoreState::IDLE;
                }
            }
            break;

        case DeliveryState::ITEM_PRESENT:
            if (!tray.fault_active && tray.confirmed_state == TrayItemState::ITEM_ABSENT) {
                delivery_state_ = DeliveryState::WAITING_FOR_ITEM;
            } else if (core_state_ == CoreState::IDLE || core_state_ == CoreState::ARRIVED) {
                delivery_state_ = DeliveryState::DELIVERY_READY;
            }
            break;

        case DeliveryState::DELIVERY_READY:
            if (!tray.fault_active && tray.confirmed_state == TrayItemState::ITEM_ABSENT) {
                delivery_state_ = DeliveryState::WAITING_FOR_ITEM;
            }
            break;

        case DeliveryState::NAVIGATING_TO_TABLE:
            if (!tray.fault_active && tray.confirmed_state == TrayItemState::ITEM_ABSENT) {
                out.mid_transit_item_removed_event = true;
                if (cfg_.transit_removal_policy == TransitRemovalPolicy::STOP_AND_ALERT) {
                    core_state_ = CoreState::PAUSED;
                }
            }
            break;

        case DeliveryState::ARRIVED_AT_TABLE:
            had_delivered_at_table_ = true;
            delivery_state_ = DeliveryState::WAITING_FOR_ITEM_REMOVAL;
            break;

        case DeliveryState::WAITING_FOR_ITEM_REMOVAL:
            had_delivered_at_table_ = true;
            if (!tray.fault_active && tray.confirmed_state == TrayItemState::ITEM_ABSENT) {
                delivery_state_ = DeliveryState::ITEM_REMOVED;
                if (auto_return_enabled_ && imu_ready_ && !return_plan_dispatched_) {
                    delivery_state_ = DeliveryState::RETURNING_HOME;
                    core_state_ = CoreState::PLANNING;
                    out.plan_to_home_requested = true;
                    return_plan_dispatched_ = true;
                }
            }
            break;

        case DeliveryState::ITEM_REMOVED:
            if (auto_return_enabled_ && imu_ready_ && !return_plan_dispatched_) {
                delivery_state_ = DeliveryState::RETURNING_HOME;
                core_state_ = CoreState::PLANNING;
                out.plan_to_home_requested = true;
                return_plan_dispatched_ = true;
            } else if (!tray.fault_active && tray.confirmed_state == TrayItemState::ITEM_PRESENT) {
                delivery_state_ = DeliveryState::DELIVERY_READY;
                return_plan_dispatched_ = false;
            }
            break;

        case DeliveryState::RETURNING_HOME:
            if (return_requested_ && core_state_ == CoreState::PLANNING && !return_plan_dispatched_) {
                out.plan_to_home_requested = true;
                return_requested_ = false;
                return_plan_dispatched_ = true;
            }
            break;
    }

    const bool moving_state =
        (core_state_ == CoreState::MANUAL_MAPPING ||
         core_state_ == CoreState::AUTONOMOUS_MAPPING ||
         core_state_ == CoreState::NAVIGATING);
    out.motors_allowed = moving_state;
    out.servo_parked_required = moving_state || (delivery_state_ == DeliveryState::ARRIVED_AT_TABLE) ||
                                (delivery_state_ == DeliveryState::WAITING_FOR_ITEM_REMOVAL);
    return out;
}

} // namespace robot_core
