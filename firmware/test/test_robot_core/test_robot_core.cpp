#include <unity.h>
#include <cmath>
#include "grid.h"
#include "odometry.h"
#include "planner.h"
#include "gyro_heading.h"
#include "tray_presence.h"
#include "state_machine.h"

using namespace robot_core;

void setUp() {}
void tearDown() {}

// =============================================================================
// Core Algorithm Tests (Grid, Odometry, A*, Frontier)
// =============================================================================

void test_grid_ray_update_and_save_load() {
    GridConfig cfg;
    cfg.width_m = 3.0f;
    cfg.height_m = 4.0f;
    cfg.resolution_m = 0.05f;
    cfg.origin_x_m = -1.5f;
    cfg.origin_y_m = -2.0f;
    OccupancyGrid grid(cfg);
    TEST_ASSERT_TRUE(grid.is_empty());

    // Simulate repeated scans of a box 1.0 m straight ahead along +x
    for (int i = 0; i < 4; ++i) {
        grid.update_ray(0.0f, 0.0f, 0.0f, 1.0f, true);
    }
    int32_t gx = 0, gy = 0;
    TEST_ASSERT_TRUE(grid.world_to_grid(0.5f, 0.0f, gx, gy));
    TEST_ASSERT_TRUE(grid.is_free(gx, gy));
    TEST_ASSERT_TRUE(grid.world_to_grid(1.0f, 0.0f, gx, gy));
    TEST_ASSERT_TRUE(grid.is_occupied(gx, gy));

    // Save/load round trip
    const GridHeader hdr = grid.header();
    const std::vector<int8_t> saved = grid.raw_cells();
    OccupancyGrid restored;
    TEST_ASSERT_TRUE(restored.load_from_buffer(hdr, saved));
    TEST_ASSERT_TRUE(restored.is_occupied(gx, gy));

    // Fixed <-> Dynamic conversion checks
    TEST_ASSERT_TRUE(restored.convert_to_dynamic());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(MapType::DYNAMIC), static_cast<int>(restored.config().map_type));
    TEST_ASSERT_FALSE(restored.can_convert_to_fixed(1.0f, 1.0f, -0.5f, -0.5f)); // 1.0m cell would be lost
    TEST_ASSERT_TRUE(restored.can_convert_to_fixed(3.0f, 4.0f, -1.5f, -2.0f));

    // Phase 12 Dynamic expansion: accepted reading outside bounds expands grid & preserves world coordinates
    int32_t old_gx = 0, old_gy = 0;
    TEST_ASSERT_TRUE(restored.world_to_grid(1.0f, 0.0f, old_gx, old_gy));
    restored.update_ray(1.0f, 0.0f, 0.0f, 1.5f, true); // echoes at x=2.5m (outside [-1.5, +1.5])
    TEST_ASSERT_TRUE(restored.width_cells() > 60);
    int32_t new_gx = 0, new_gy = 0;
    TEST_ASSERT_TRUE(restored.world_to_grid(1.0f, 0.0f, new_gx, new_gy));
    TEST_ASSERT_TRUE(restored.is_occupied(new_gx, new_gy));
}

void test_odometry_straight_and_spin_and_clamp() {
    OdometryConfig cfg;
    cfg.wheel_diameter_m = 0.065f;
    cfg.track_width_m = 0.130f;
    cfg.encoder_slots_per_rev = 20;
    cfg.max_linear_speed_mps = 0.30f;
    Odometry odom(cfg);
    odom.reset();

    // 100 ticks both wheels forward (~1.021 m)
    odom.update(100, 100, 1, 1, 0.0f, false, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.021f, odom.pose().x);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, odom.pose().y);

    // Pure spin using 130 mm track width: +/- 10 ticks -> dr - dl = 20 ticks = pi*0.065 m
    odom.reset();
    odom.update(10, 10, -1, 1, 0.0f, false, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, (3.14159265f * 0.065f) / 0.130f, odom.pose().heading);

    // Inverse kinematics for 130 mm track width: v=0, omega=2.0 rad/s -> +/- 0.130 m/s
    const WheelSpeeds spin_ws = odom.command_to_wheel_speeds(0.0f, 2.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.130f, spin_ws.left_mps);
    TEST_ASSERT_FLOAT_WITHIN(0.001f,  0.130f, spin_ws.right_mps);

    // Wheel speed clamping preserves conservative 0.30 m/s limit
    const WheelSpeeds ws = odom.command_to_wheel_speeds(0.50f, 2.0f);
    TEST_ASSERT_TRUE(std::fabs(ws.left_mps) <= 0.3001f);
    TEST_ASSERT_TRUE(std::fabs(ws.right_mps) <= 0.3001f);
}

void test_astar_and_frontiers() {
    GridConfig cfg;
    cfg.width_m = 2.0f;
    cfg.height_m = 2.0f;
    cfg.resolution_m = 0.10f;
    cfg.origin_x_m = -1.0f;
    cfg.origin_y_m = -1.0f;
    OccupancyGrid grid(cfg);

    // Clear a 1.4m x 1.4m room interior as free, leaving outer cells unknown and an obstacle wall in middle
    for (int gy = 3; gy < 17; ++gy) {
        for (int gx = 3; gx < 17; ++gx) {
            grid.set_cell(gx, gy, -40);
        }
    }
    // Obstacle wall at x = 0.0 (gx=10) for gy = 5..12
    for (int gy = 5; gy <= 12; ++gy) {
        grid.set_cell(10, gy, 50);
    }

    Planner planner(PlannerConfig{0.15f, 0.15f, 10000});
    const PathResult p = planner.plan_astar(grid, Pose2D{-0.4f, 0.0f, 0.0f}, Pose2D{0.4f, 0.0f, 0.0f});
    TEST_ASSERT_TRUE(p.found);
    TEST_ASSERT_TRUE(p.waypoints.size() > 4);

    // Verify unknown cells are treated as blocked
    const PathResult blocked = planner.plan_astar(grid, Pose2D{-0.4f, 0.0f, 0.0f}, Pose2D{0.9f, 0.9f, 0.0f});
    TEST_ASSERT_FALSE(blocked.found);

    // Frontier detection finds reachable boundary between free and unknown
    const auto frontiers = planner.find_frontiers(grid, Pose2D{-0.4f, 0.0f, 0.0f});
    TEST_ASSERT_TRUE(frontiers.size() > 0);
}

// =============================================================================
// 15 Required Tray Item-Presence & Delivery State Machine Tests
// =============================================================================

namespace {
TraySensorConfig make_tray_cfg(int active_level = 0) {
    TraySensorConfig cfg;
    cfg.enabled = true;
    cfg.active_level = active_level; // 0 = active LOW
    cfg.poll_interval_ms = 20;
    cfg.debounce_ms = 50;
    cfg.item_present_confirm_ms = 200;
    cfg.item_removed_confirm_ms = 400;
    cfg.bounce_window_ms = 300;
    cfg.bounce_max_edges = 6;
    cfg.stuck_high_timeout_ms = 0;
    cfg.stuck_low_timeout_ms = 0;
    return cfg;
}

TraySensorUpdate feed_level(TrayPresenceFilter& f, int level, uint32_t start_ms, uint32_t end_ms, uint32_t step_ms = 20) {
    TraySensorUpdate last;
    for (uint32_t t = start_ms; t <= end_ms; t += step_ms) {
        last = f.update(level, t);
    }
    return last;
}

TraySensorUpdate make_confirmed_update(TrayItemState state, bool fault = false, TraySensorFault fault_type = TraySensorFault::NONE) {
    TraySensorUpdate u;
    u.confirmed_state = state;
    u.new_state = state;
    u.fault_active = fault;
    u.fault = fault_type;
    u.debounce_status = fault ? TrayDebounceStatus::REJECTED : TrayDebounceStatus::CONFIRMED;
    return u;
}
} // namespace

// 1. Empty tray detection
void test_1_empty_tray_detection() {
    TrayPresenceFilter filter(make_tray_cfg(0)); // active LOW -> HIGH(1) is absent
    TraySensorUpdate u = feed_level(filter, 1, 0, 500);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_ABSENT), static_cast<int>(u.confirmed_state));
    TEST_ASSERT_FALSE(u.fault_active);
}

// 2. Food placement detection
void test_2_food_placement_detection() {
    TrayPresenceFilter filter(make_tray_cfg(0));
    feed_level(filter, 1, 0, 500);
    TraySensorUpdate u = feed_level(filter, 0, 520, 720);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_PRESENT), static_cast<int>(u.confirmed_state));
    TEST_ASSERT_TRUE(u.state_changed);
}

// 3. Food removal detection
void test_3_food_removal_detection() {
    TrayPresenceFilter filter(make_tray_cfg(0));
    feed_level(filter, 0, 0, 300);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_PRESENT), static_cast<int>(filter.confirmed_state()));
    // Before 400 ms confirm window elapses, state must still be ITEM_PRESENT
    TraySensorUpdate mid = feed_level(filter, 1, 320, 600);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_PRESENT), static_cast<int>(mid.confirmed_state));
    // After 400 ms confirm window, ITEM_ABSENT is confirmed
    TraySensorUpdate end = feed_level(filter, 1, 620, 800);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_ABSENT), static_cast<int>(end.confirmed_state));
}

// 4. Temporary false sensor reading
void test_4_temporary_false_reading_rejected() {
    TrayPresenceFilter filter(make_tray_cfg(0));
    feed_level(filter, 0, 0, 300);
    // Brief 60 ms glitch to HIGH (shorter than 400 ms confirm)
    feed_level(filter, 1, 320, 380);
    TraySensorUpdate u = feed_level(filter, 0, 400, 500);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_PRESENT), static_cast<int>(u.confirmed_state));
}

// 5. Sensor signal bouncing
void test_5_sensor_signal_bouncing_rejected() {
    TrayPresenceFilter filter(make_tray_cfg(0));
    feed_level(filter, 0, 0, 300);
    TraySensorUpdate u;
    for (uint32_t i = 0; i < 8; ++i) {
        u = filter.update((i % 2 == 0) ? 1 : 0, 320 + i * 20);
    }
    TEST_ASSERT_TRUE(u.fault_active);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TraySensorFault::UNSTABLE), static_cast<int>(u.fault));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_PRESENT), static_cast<int>(u.confirmed_state));
}

// 6. Sensor stuck HIGH
void test_6_sensor_stuck_high() {
    TraySensorConfig cfg = make_tray_cfg(0);
    cfg.stuck_high_timeout_ms = 1000;
    TrayPresenceFilter filter(cfg);
    // Confirm item present first
    feed_level(filter, 0, 0, 300);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_PRESENT), static_cast<int>(filter.confirmed_state()));

    // Now simulate stuck HIGH past timeout; must raise STUCK_HIGH and NOT falsely confirm removal in state machine
    cfg.item_removed_confirm_ms = 2000;
    filter.reset(cfg);
    feed_level(filter, 0, 0, 300);
    TraySensorUpdate stuck = feed_level(filter, 1, 320, 1400);
    TEST_ASSERT_TRUE(stuck.fault_active);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TraySensorFault::STUCK_HIGH), static_cast<int>(stuck.fault));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrayItemState::ITEM_PRESENT), static_cast<int>(stuck.confirmed_state));
}

// 7. Sensor stuck LOW
void test_7_sensor_stuck_low() {
    TraySensorConfig cfg = make_tray_cfg(0);
    cfg.stuck_low_timeout_ms = 1000;
    TrayPresenceFilter filter(cfg);
    TraySensorUpdate stuck = feed_level(filter, 0, 0, 1200);
    TEST_ASSERT_TRUE(stuck.fault_active);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TraySensorFault::STUCK_LOW), static_cast<int>(stuck.fault));
}

// 8. Item removed before destination arrival
void test_8_item_removed_before_destination_arrival() {
    StateMachineConfig cfg;
    cfg.auto_return_default_enabled = true;
    cfg.transit_removal_policy = TransitRemovalPolicy::LOG_AND_CONTINUE;
    RobotStateMachine sm(cfg);
    sm.finish_boot_and_init(true);

    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    TEST_ASSERT_TRUE(sm.start_delivery_to_table(1));
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::NAVIGATING_TO_TABLE), static_cast<int>(sm.delivery_state()));

    // Item disappears mid-transit -> must NOT trigger automatic return or change destination
    StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_TRUE(out.mid_transit_item_removed_event);
    TEST_ASSERT_FALSE(out.plan_to_home_requested);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::NAVIGATING_TO_TABLE), static_cast<int>(sm.delivery_state()));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::NAVIGATING), static_cast<int>(sm.core_state()));
}

// 9. Item removed after destination arrival
void test_9_item_removed_after_destination_arrival() {
    StateMachineConfig cfg;
    cfg.auto_return_default_enabled = false; // auto-return off by default
    RobotStateMachine sm(cfg);
    sm.finish_boot_and_init(true);

    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.start_delivery_to_table(2);
    sm.on_path_planned(true);
    sm.on_goal_reached();
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::ARRIVED_AT_TABLE), static_cast<int>(sm.delivery_state()));

    // Transitions to WAITING_FOR_ITEM_REMOVAL while tray still has food
    StepOutcome wait_out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::WAITING_FOR_ITEM_REMOVAL), static_cast<int>(sm.delivery_state()));
    TEST_ASSERT_TRUE(wait_out.servo_parked_required);

    // Food removed -> ITEM_REMOVED (no auto-return because disabled)
    StepOutcome rem_out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::ITEM_REMOVED), static_cast<int>(sm.delivery_state()));
    TEST_ASSERT_FALSE(rem_out.plan_to_home_requested);
}

// 10. Automatic return after confirmed removal
void test_10_automatic_return_after_confirmed_removal() {
    StateMachineConfig cfg;
    cfg.auto_return_default_enabled = false;
    RobotStateMachine sm(cfg);
    sm.finish_boot_and_init(true);
    sm.set_auto_return_enabled(true); // explicitly enabled by operator

    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.start_delivery_to_table(3);
    sm.on_path_planned(true);
    sm.on_goal_reached();
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT)); // -> WAITING_FOR_ITEM_REMOVAL

    // Sensor fault during waiting must NEVER trigger return
    StepOutcome fault_out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT, true, TraySensorFault::STUCK_HIGH));
    TEST_ASSERT_FALSE(fault_out.plan_to_home_requested);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::WAITING_FOR_ITEM_REMOVAL), static_cast<int>(sm.delivery_state()));

    // Confirmed valid removal triggers RETURNING_HOME
    StepOutcome ret_out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT, false));
    TEST_ASSERT_TRUE(ret_out.plan_to_home_requested);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::RETURNING_HOME), static_cast<int>(sm.delivery_state()));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::PLANNING), static_cast<int>(sm.core_state()));

    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_TRUE(sm.on_goal_reached());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::HOME_ARRIVED), static_cast<int>(sm.delivery_state()));
}

// 11. Manual return command
void test_11_manual_return_command() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true);
    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.start_delivery_to_table(1);
    sm.on_path_planned(true);
    sm.on_goal_reached();
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT)); // -> ITEM_REMOVED

    TEST_ASSERT_TRUE(sm.command_manual_return_home());
    StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_TRUE(out.plan_to_home_requested);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::RETURNING_HOME), static_cast<int>(sm.delivery_state()));
}

// 12. Emergency stop during return
void test_12_estop_during_return() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true);
    sm.set_auto_return_enabled(true);
    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.start_delivery_to_table(1);
    sm.on_path_planned(true);
    sm.on_goal_reached();
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    sm.on_path_planned(true); // now NAVIGATING in RETURNING_HOME

    safe.estop_triggered = true;
    StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::EMERGENCY_STOP), static_cast<int>(sm.core_state()));
    TEST_ASSERT_FALSE(out.motors_allowed);
    TEST_ASSERT_FALSE(sm.clear_estop(false));
    TEST_ASSERT_TRUE(sm.clear_estop(true));
}

// 13. Obstacle detected during return
void test_13_obstacle_during_return() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true);
    sm.set_auto_return_enabled(true);
    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.start_delivery_to_table(1);
    sm.on_path_planned(true);
    sm.on_goal_reached();
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    sm.on_path_planned(true);

    safe.obstacle_detected = true;
    StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::OBSTACLE_DETECTED), static_cast<int>(sm.core_state()));
    TEST_ASSERT_FALSE(out.motors_allowed);
}

// 14. Localization failure during return
void test_14_localization_failure_during_return() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true);
    sm.set_auto_return_enabled(true);
    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.start_delivery_to_table(1);
    sm.on_path_planned(true);
    sm.on_goal_reached();
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    sm.on_path_planned(true);

    safe.localization_failed = true;
    StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::LOCALIZATION_ERROR), static_cast<int>(sm.core_state()));
    TEST_ASSERT_FALSE(out.motors_allowed);
}

// 15. Communication timeout during return
void test_15_comm_timeout_during_return() {
    StateMachineConfig cfg;
    cfg.comm_timeout_ms = 500;
    RobotStateMachine sm(cfg);
    sm.finish_boot_and_init(true);
    sm.set_auto_return_enabled(true);
    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.start_delivery_to_table(1);
    sm.on_path_planned(true);
    sm.on_goal_reached();
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    sm.on_path_planned(true);

    safe.ms_since_last_comm = 650;
    StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_TRUE(sm.comm_timed_out());
    TEST_ASSERT_FALSE(out.motors_allowed);
}

// 16. Concurrency-sensitive WS command queue FIFO & overflow handling
void test_ws_command_queue_fifo_and_overflow() {
    WsCommandQueue q;
    for (int i = 0; i < static_cast<int>(WsCommandQueue::kCapacity); ++i) {
        WsCommand cmd;
        cmd.type = WsCmdType::DRIVE;
        cmd.int_arg = i;
        TEST_ASSERT_TRUE(q.push(cmd));
    }
    // 17th push must not overwrite existing entries and must increment overflow_count
    WsCommand extra;
    extra.type = WsCmdType::ESTOP;
    TEST_ASSERT_FALSE(q.push(extra));
    TEST_ASSERT_EQUAL_UINT32(1, q.overflow_count());

    for (int i = 0; i < 4; ++i) {
        WsCommand popped;
        TEST_ASSERT_TRUE(q.pop(popped));
        TEST_ASSERT_EQUAL_INT(i, popped.int_arg);
    }
    // Wrap-around push succeeds
    WsCommand wrapped;
    wrapped.type = WsCmdType::RETURN_HOME;
    wrapped.int_arg = 99;
    TEST_ASSERT_TRUE(q.push(wrapped));
}

// 17. Failed IMU initialization blocks ALL motor motion (autonomous, manual, delivery, return-home)
void test_failed_imu_init_blocks_autonomous_nav_and_delivery() {
    RobotStateMachine sm;
    TEST_ASSERT_FALSE(sm.finish_boot_and_init(true, false));
    TEST_ASSERT_FALSE(sm.is_imu_ready());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::SENSOR_ERROR), static_cast<int>(sm.core_state()));

    TEST_ASSERT_FALSE(sm.start_manual_mapping());
    TEST_ASSERT_FALSE(sm.start_autonomous_mapping(100, 30));
    SafetyInputs safe;
    StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    TEST_ASSERT_FALSE(out.motors_allowed);
    TEST_ASSERT_FALSE(sm.start_delivery_to_table(1));
    TEST_ASSERT_FALSE(sm.command_manual_return_home());
}

// 18. Heartbeat is separated from movement/authorization & timeout stops motors
void test_heartbeat_separation_and_timeout() {
    StateMachineConfig cfg;
    cfg.comm_timeout_ms = 500;
    RobotStateMachine sm(cfg);
    sm.finish_boot_and_init(true, true);

    SafetyInputs safe;
    safe.estop_triggered = true;
    safe.ms_since_last_comm = 0; // Fresh heartbeat
    StepOutcome estop_out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::EMERGENCY_STOP), static_cast<int>(sm.core_state()));
    TEST_ASSERT_FALSE(estop_out.motors_allowed);

    // Heartbeat (ms_since_last_comm = 0) never clears E-stop or starts motion
    safe.estop_triggered = false;
    StepOutcome still_locked = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::EMERGENCY_STOP), static_cast<int>(sm.core_state()));
    TEST_ASSERT_FALSE(still_locked.motors_allowed);

    // After explicit operator clear and manual mapping, exceeding comm_timeout stops motors
    TEST_ASSERT_TRUE(sm.clear_estop(true));
    TEST_ASSERT_TRUE(sm.start_manual_mapping());
    safe.ms_since_last_comm = 100;
    TEST_ASSERT_TRUE(sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT)).motors_allowed);
    safe.ms_since_last_comm = 550;
    TEST_ASSERT_FALSE(sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT)).motors_allowed);
    TEST_ASSERT_TRUE(sm.comm_timed_out());
}

// 19. Safety priority ordering: E-stop > Localization > Sensor > Comm > Obstacle
void test_safety_priority_order() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    sm.start_manual_mapping();

    SafetyInputs safe;
    safe.estop_triggered = true;
    safe.localization_failed = true;
    safe.critical_sensor_fault = true;
    safe.ms_since_last_comm = 1000;
    safe.obstacle_detected = true;

    StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::EMERGENCY_STOP), static_cast<int>(sm.core_state()));
    TEST_ASSERT_FALSE(out.motors_allowed);
}

// 20. Single removal event triggers return-home only once
void test_tray_ir_single_removal_triggers_return_once() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    sm.set_auto_return_enabled(true);
    SafetyInputs safe;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT));
    sm.start_delivery_to_table(1);
    sm.on_path_planned(true);
    sm.on_goal_reached();
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT)); // -> WAITING_FOR_ITEM_REMOVAL

    StepOutcome first = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_TRUE(first.plan_to_home_requested);

    // Subsequent step while still PLANNING/ABSENT must NOT dispatch duplicate return plan
    StepOutcome second = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_FALSE(second.plan_to_home_requested);
}

// 21. Stationary odometry does not drift heading or drop confidence
void test_stationary_odometry_does_not_drift_confidence() {
    Odometry odom;
    odom.reset();
    for (int i = 0; i < 1000; ++i) {
        odom.update(0, 0, 0, 0, 0.0005f, true, 1.0f);
    }
    TEST_ASSERT_EQUAL_INT(100, odom.confidence());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, odom.pose().heading);
}

// 22. LOCALIZATION_ERROR recovery requires explicit confirm; manual OBSTACLE_DETECTED clears when clear
void test_localization_error_and_obstacle_recovery() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    sm.start_manual_mapping();

    SafetyInputs safe;
    safe.localization_failed = true;
    StepOutcome err_out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::LOCALIZATION_ERROR), static_cast<int>(sm.core_state()));
    TEST_ASSERT_FALSE(err_out.motors_allowed);

    safe.localization_failed = false;
    TEST_ASSERT_FALSE(sm.clear_localization_error(false));
    TEST_ASSERT_TRUE(sm.clear_localization_error(true));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::IDLE), static_cast<int>(sm.core_state()));

    TEST_ASSERT_TRUE(sm.start_manual_mapping());
    safe.obstacle_detected = true;
    TEST_ASSERT_FALSE(sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT)).motors_allowed);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::OBSTACLE_DETECTED), static_cast<int>(sm.core_state()));

    safe.obstacle_detected = false;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::IDLE), static_cast<int>(sm.core_state()));

    // Manual mapping can resume idempotently and after ARRIVED
    TEST_ASSERT_TRUE(sm.start_manual_mapping());
    TEST_ASSERT_TRUE(sm.start_manual_mapping());
    TEST_ASSERT_TRUE(sm.stop_to_idle());
    TEST_ASSERT_TRUE(sm.step(safe, make_confirmed_update(TrayItemState::ITEM_PRESENT)).tray_fault_logged == false);
    TEST_ASSERT_TRUE(sm.start_delivery_to_table(1));
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_TRUE(sm.on_goal_reached());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::ARRIVED), static_cast<int>(sm.core_state()));
    TEST_ASSERT_TRUE(sm.start_manual_mapping());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::MANUAL_MAPPING), static_cast<int>(sm.core_state()));
}

// 23. Straight driving with alternating single-tick encoder quantization preserves confidence
void test_straight_drive_quantization_preserves_confidence() {
    Odometry odom;
    odom.reset();
    // Simulate 10 seconds at 50 Hz (500 ticks) moving forward with alternating (1,0) and (0,1) ticks
    for (int i = 0; i < 500; ++i) {
        const int32_t dl = (i % 2 == 0) ? 1 : 0;
        const int32_t dr = (i % 2 == 1) ? 1 : 0;
        odom.update(dl, dr, 1, 1, 0.0f, true, 1.0f);
    }
    TEST_ASSERT_FALSE(odom.is_confidence_critical());
    TEST_ASSERT_TRUE(odom.confidence() >= 75);
}

// 24. Expo pose calibration, cumulative distance tracking, and smoothed A*
void test_expo_pose_set_and_smoothed_astar() {
    Odometry odom;
    odom.reset();
    odom.set_pose(Pose2D{0.0f, -1.45f, 1.5708f});
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, odom.pose().x);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.45f, odom.pose().y);
    TEST_ASSERT_EQUAL_UINT8(100, odom.confidence());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, odom.total_distance_m());

    odom.update(20, 20, 1, 1, 0.0f, false, 1.0f);
    TEST_ASSERT_TRUE(odom.total_distance_m() > 0.15f);

    GridConfig cfg;
    cfg.width_m = 3.0f;
    cfg.height_m = 4.0f;
    cfg.resolution_m = 0.05f;
    cfg.origin_x_m = -1.5f;
    cfg.origin_y_m = -2.0f;
    OccupancyGrid grid(cfg);
    for (int gy = 2; gy < 78; ++gy) {
        for (int gx = 2; gx < 58; ++gx) grid.set_cell(gx, gy, -40);
    }
    Planner planner(PlannerConfig{0.19f, 0.19f, 20000});
    const PathResult raw = planner.plan_astar(grid, Pose2D{0.0f, -1.45f, 1.5708f}, Pose2D{0.6f, 0.8f, 0.0f});
    const PathResult smoothed = planner.plan_astar_smoothed(grid, Pose2D{0.0f, -1.45f, 1.5708f}, Pose2D{0.6f, 0.8f, 0.0f});
    TEST_ASSERT_TRUE(raw.found);
    TEST_ASSERT_TRUE(smoothed.found);
    TEST_ASSERT_TRUE(smoothed.waypoints.size() <= raw.waypoints.size());
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.6f, smoothed.waypoints.back().x);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.8f, smoothed.waypoints.back().y);
}

// 25. Expo delivery allows empty-tray physical delivery while preserving safety & tray-removal interlocks
void test_expo_delivery_allows_empty_tray_with_safety_interlocks() {
    StateMachineConfig cfg;
    RobotStateMachine sm(cfg);
    sm.finish_boot_and_init(true, true);
    SafetyInputs safe;
    safe.ms_since_last_comm = 0;

    // Empty tray still blocks standard start_delivery_to_table
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_FALSE(sm.start_delivery_to_table(2));

    // Supervised expo delivery allows empty tray
    TEST_ASSERT_TRUE(sm.start_expo_delivery_to_table(2));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::PLANNING), static_cast<int>(sm.core_state()));
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::NAVIGATING), static_cast<int>(sm.core_state()));

    // Physical safety still halts navigation immediately on E-Stop
    safe.estop_triggered = true;
    sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::EMERGENCY_STOP), static_cast<int>(sm.core_state()));
}

// 26. Autonomous Mapping allows autonomous exploration drive and enforces E-Stop safety
void test_autonomous_mapping_is_strictly_stationary() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    TEST_ASSERT_TRUE(sm.start_autonomous_mapping(100, 60));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::AUTONOMOUS_MAPPING), static_cast<int>(sm.core_state()));

    SafetyInputs safe;
    safe.ms_since_last_comm = 0;
    const StepOutcome out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_TRUE(out.motors_allowed);
    TEST_ASSERT_TRUE(out.servo_parked_required);

    safe.estop_triggered = true;
    const StepOutcome estop_out = sm.step(safe, make_confirmed_update(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_FALSE(estop_out.motors_allowed);
}

// 27. GyroHeadingController proportional differential PWM, acceleration ramp, no reverse & IMU fault stop
void test_gyro_heading_controller() {
    GyroHeadingConfig cfg;
    cfg.base_pwm = 170;
    cfg.min_pwm = 140;
    cfg.max_pwm = 215;
    cfg.max_diff_pwm = 50;
    cfg.ramp_step_pwm = 20;
    cfg.kp_pwm_per_rad = 60.0f;
    cfg.max_imu_gap_s = 0.25f;
    GyroHeadingController ctrl(cfg);

    // Step 1: drifted right (target=0.20 rad left of est=0.0) -> left slowed relative to right after ramp
    GyroHeadingOutput out;
    for (int i = 0; i < 12; ++i) {
        out = ctrl.step(true, false, 0.20f, 0.0f, true, true, 0.02f, 0, 1.0f);
    }
    TEST_ASSERT_FALSE(out.imu_fault);
    TEST_ASSERT_EQUAL_INT(1, out.left_dir);
    TEST_ASSERT_EQUAL_INT(1, out.right_dir);
    TEST_ASSERT_TRUE(out.right_pwm > out.left_pwm);
    TEST_ASSERT_TRUE(out.left_pwm >= cfg.min_pwm && out.right_pwm <= cfg.max_pwm);

    // Single transient missed sample within max_imu_gap_s must ride through smoothly without aborting
    const GyroHeadingOutput transient_out = ctrl.step(true, false, 0.20f, 0.0f, false, true, 0.04f, 0, 1.0f);
    TEST_ASSERT_FALSE(transient_out.imu_fault);
    TEST_ASSERT_EQUAL_INT(1, transient_out.left_dir);

    // IMU stale/unavailable must immediately stop motors safely
    const GyroHeadingOutput fault_out = ctrl.step(true, false, 0.0f, 0.0f, false, true, 0.50f, 0, 1.0f);
    TEST_ASSERT_TRUE(fault_out.imu_fault);
    TEST_ASSERT_EQUAL_UINT8(0, fault_out.left_pwm);
    TEST_ASSERT_EQUAL_UINT8(0, fault_out.right_pwm);
    TEST_ASSERT_EQUAL_INT(0, fault_out.left_dir);
    TEST_ASSERT_EQUAL_INT(0, fault_out.right_dir);
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_grid_ray_update_and_save_load);
    RUN_TEST(test_odometry_straight_and_spin_and_clamp);
    RUN_TEST(test_astar_and_frontiers);
    RUN_TEST(test_1_empty_tray_detection);
    RUN_TEST(test_2_food_placement_detection);
    RUN_TEST(test_3_food_removal_detection);
    RUN_TEST(test_4_temporary_false_reading_rejected);
    RUN_TEST(test_5_sensor_signal_bouncing_rejected);
    RUN_TEST(test_6_sensor_stuck_high);
    RUN_TEST(test_7_sensor_stuck_low);
    RUN_TEST(test_8_item_removed_before_destination_arrival);
    RUN_TEST(test_9_item_removed_after_destination_arrival);
    RUN_TEST(test_10_automatic_return_after_confirmed_removal);
    RUN_TEST(test_11_manual_return_command);
    RUN_TEST(test_12_estop_during_return);
    RUN_TEST(test_13_obstacle_during_return);
    RUN_TEST(test_14_localization_failure_during_return);
    RUN_TEST(test_15_comm_timeout_during_return);
    RUN_TEST(test_ws_command_queue_fifo_and_overflow);
    RUN_TEST(test_failed_imu_init_blocks_autonomous_nav_and_delivery);
    RUN_TEST(test_heartbeat_separation_and_timeout);
    RUN_TEST(test_safety_priority_order);
    RUN_TEST(test_tray_ir_single_removal_triggers_return_once);
    RUN_TEST(test_stationary_odometry_does_not_drift_confidence);
    RUN_TEST(test_localization_error_and_obstacle_recovery);
    RUN_TEST(test_straight_drive_quantization_preserves_confidence);
    RUN_TEST(test_expo_pose_set_and_smoothed_astar);
    RUN_TEST(test_expo_delivery_allows_empty_tray_with_safety_interlocks);
    RUN_TEST(test_autonomous_mapping_is_strictly_stationary);
    RUN_TEST(test_gyro_heading_controller);
    return UNITY_END();
}
