#pragma once

#include "tray_presence.h"
#include <cstddef>
#include <cstdint>

namespace robot_core {

// Original 14 core states (preserved verbatim from MASTER_PROMPT §13)
enum class CoreState : uint8_t {
    BOOT = 0,
    INITIALIZING,
    IDLE,
    MANUAL_MAPPING,
    AUTONOMOUS_MAPPING,
    PAUSED,
    PLANNING,
    NAVIGATING,
    OBSTACLE_DETECTED,
    REPLANNING,
    ARRIVED,
    LOCALIZATION_ERROR,
    SENSOR_ERROR,
    EMERGENCY_STOP
};

// Integrated 9 delivery states (MASTER_PROMPT §13)
enum class DeliveryState : uint8_t {
    WAITING_FOR_ITEM = 0,
    ITEM_PRESENT,
    DELIVERY_READY,
    NAVIGATING_TO_TABLE,
    ARRIVED_AT_TABLE,
    WAITING_FOR_ITEM_REMOVAL,
    ITEM_REMOVED,
    RETURNING_HOME,
    HOME_ARRIVED
};

enum class TransitRemovalPolicy : uint8_t {
    LOG_AND_CONTINUE = 0,
    STOP_AND_ALERT = 1
};

struct StateMachineConfig {
    bool auto_return_default_enabled = false;
    TransitRemovalPolicy transit_removal_policy = TransitRemovalPolicy::LOG_AND_CONTINUE;
    uint32_t comm_timeout_ms = 500;
};

struct SafetyInputs {
    bool estop_triggered = false;
    bool obstacle_detected = false;
    bool localization_failed = false;
    bool critical_sensor_fault = false; // ultrasonic/IMU/encoder fault
    uint32_t ms_since_last_comm = 0;
};

struct StepOutcome {
    bool motors_allowed = false;
    bool servo_parked_required = true;
    bool plan_to_table_requested = false;
    bool plan_to_home_requested = false;
    bool mid_transit_item_removed_event = false;
    bool tray_fault_logged = false;
};

// Fixed-capacity POD command queue for Core 0 (WebSocket) -> Core 1 (Control/Safety).
enum class WsCmdType : uint8_t {
    NONE = 0,
    ESTOP,
    CLEAR_ESTOP,
    HEARTBEAT,
    DRIVE,
    SCAN,
    SET_AUTO_RETURN,
    RETURN_HOME,
    GOTO_TABLE,
    SET_MAP_TYPE,
    SET_MODE,
    PAUSE,
    RESUME,
    ADD_TABLE,
    CLEAR_MAP,
    SAVE,
    LOAD,
    SET_LOG_PROFILE,
    SET_SESSION_NAME,
    MARK,
    RESET_HOME,
    SET_SERVO_TRIM,
    TEST_MOTORS,
    TEST_SERVO,
    RESET_ENCODERS,
    RECAL_IMU,
    APPLY_TUNING,
    SAVE_TUNING,
    RESET_TUNING,
    SET_START_POSE,
    PLAN_TABLE,
    PLAN_HOME,
    SET_EDITOR_MODE,
    SYNC_MAP,
    COMPLETE_MAPPING,
    START_STATIONARY_SCAN,
    SET_UI_MODE,
    TEST_BUZZER
};

struct WsCommand {
    WsCmdType type = WsCmdType::NONE;
    bool flag = false;
    int32_t int_arg = 0;
    float f1 = 0.0f;
    float f2 = 0.0f;
    float f3 = 0.0f;
    float f4 = 0.0f;
    float f5 = 0.0f;
    char text[64] = {0};
};

class WsCommandQueue {
public:
    static constexpr size_t kCapacity = 16;

    bool push(const WsCommand& cmd);
    bool pop(WsCommand& out);
    size_t size() const { return count_; }
    uint32_t overflow_count() const { return overflow_count_; }
    void clear();

private:
    WsCommand buf_[kCapacity];
    size_t head_ = 0;
    size_t tail_ = 0;
    size_t count_ = 0;
    uint32_t overflow_count_ = 0;
};

class RobotStateMachine {
public:
    explicit RobotStateMachine(const StateMachineConfig& cfg = StateMachineConfig());

    void reset();

    // Initialization & lifecycle: failed IMU init/calibration prevents autonomous ops.
    bool finish_boot_and_init(bool init_ok, bool imu_ok = true);
    bool is_imu_ready() const { return imu_ready_; }
    void set_imu_ready(bool ok) { imu_ready_ = ok; }

    bool set_auto_return_enabled(bool enabled);
    bool auto_return_enabled() const { return auto_return_enabled_; }

    // Operator commands
    bool start_manual_mapping();
    bool start_autonomous_mapping(int32_t localization_confidence, int32_t stop_threshold);
    bool pause();
    bool resume();
    bool stop_to_idle();
    bool clear_estop(bool operator_confirmed);
    bool clear_localization_error(bool operator_confirmed);
    bool start_delivery_to_table(int32_t table_id);
    // Supervised expo demo delivery: allows navigating to a table even before food is placed,
    // while preserving IMU, state, E-Stop, and duplicate-delivery interlocks.
    bool start_expo_delivery_to_table(int32_t table_id);
    bool command_manual_return_home();

    // Navigation & mapping events
    bool on_path_planned(bool success);
    bool on_goal_reached();
    bool request_replan();
    bool on_replan_result(bool success);

    // Periodic step evaluating safety priorities & tray sensor state
    StepOutcome step(const SafetyInputs& safety, const TraySensorUpdate& tray);

    CoreState core_state() const { return core_state_; }
    DeliveryState delivery_state() const { return delivery_state_; }
    int32_t target_table_id() const { return target_table_id_; }
    bool is_returning_home() const { return delivery_state_ == DeliveryState::RETURNING_HOME; }
    bool comm_timed_out() const { return comm_timed_out_; }

private:
    void rollback_active_delivery();

    StateMachineConfig cfg_;
    CoreState core_state_ = CoreState::BOOT;
    CoreState pre_pause_core_state_ = CoreState::IDLE;
    DeliveryState delivery_state_ = DeliveryState::WAITING_FOR_ITEM;
    TrayItemState last_confirmed_tray_ = TrayItemState::UNKNOWN;
    bool last_tray_fault_ = false;
    bool had_delivered_at_table_ = false;
    bool imu_ready_ = false;
    bool auto_return_enabled_ = false;
    int32_t target_table_id_ = -1;
    bool comm_timed_out_ = false;
    bool return_requested_ = false;
    bool return_plan_dispatched_ = false;
};

} // namespace robot_core
