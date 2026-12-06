#include <unity.h>
#include <cmath>
#include "config.h"
#include "grid.h"
#include "odometry.h"
#include "planner.h"
#include "state_machine.h"
#include "turn_controller.h"
#include "ultrasonic_filter.h"

using namespace robot_core;

void setUp() {}
void tearDown() {}

namespace {
constexpr float kPi = 3.14159265358979323846f;

TraySensorUpdate make_tray(TrayItemState state, bool fault = false) {
    TraySensorUpdate u;
    u.confirmed_state = state;
    u.new_state = state;
    u.fault_active = fault;
    return u;
}

OccupancyGrid make_open_grid() {
    GridConfig cfg;
    cfg.width_m = 3.0f;
    cfg.height_m = 4.0f;
    cfg.resolution_m = 0.05f;
    cfg.origin_x_m = -1.5f;
    cfg.origin_y_m = -2.0f;
    OccupancyGrid g(cfg);
    // Mark central 2.0m x 2.0m area as free
    for (int gy = 20; gy < 60; ++gy) {
        for (int gx = 10; gx < 50; ++gx) {
            g.set_cell(gx, gy, -40);
        }
    }
    return g;
}
} // namespace

// 1. Valid ultrasonic measurement & median outlier rejection
void test_1_valid_ultrasonic_measurement() {
    UltrasonicBank bank;
    const uint32_t gen = bank.channel_generation(UltrasonicId::CENTER);
    TEST_ASSERT_TRUE(bank.ingest({UltrasonicId::CENTER, 0.80f, UltrasonicStatus::OK, 100, 0.0f, gen}));
    TEST_ASSERT_TRUE(bank.ingest({UltrasonicId::CENTER, 2.10f, UltrasonicStatus::OK, 150, 0.0f, gen})); // spike
    TEST_ASSERT_TRUE(bank.ingest({UltrasonicId::CENTER, 0.82f, UltrasonicStatus::OK, 200, 0.0f, gen}));

    const auto f = bank.filtered(UltrasonicId::CENTER, 250, 600);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(UltrasonicStatus::OK), static_cast<int>(f.status));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.82f, f.distance_m);
    TEST_ASSERT_TRUE(bank.is_sensor_healthy(UltrasonicId::CENTER, 250, 2500));
}

// 2. Timeout and invalid sensor readings are never treated as valid or clear
void test_2_timeout_and_invalid_sensor_readings() {
    UltrasonicBank bank;
    // Prime LEFT & RIGHT healthy, CENTER times out / invalid
    for (uint32_t t = 100; t <= 200; t += 50) {
        bank.ingest({UltrasonicId::LEFT, 1.0f, UltrasonicStatus::OK, t, 0.0f, 1});
        bank.ingest({UltrasonicId::RIGHT, 1.0f, UltrasonicStatus::OK, t, 0.0f, 1});
        bank.ingest({UltrasonicId::CENTER, 0.0f, UltrasonicStatus::TIMEOUT, t, 0.0f, 1});
    }
    const auto fc = bank.filtered(UltrasonicId::CENTER, 250, 600);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(UltrasonicStatus::TIMEOUT), static_cast<int>(fc.status));
    TEST_ASSERT_FALSE(bank.is_sensor_healthy(UltrasonicId::CENTER, 250, 2500));
    TEST_ASSERT_TRUE(bank.total_timeout_count() >= 3);

    // Invalid too-close reading (< min_valid_m) becomes INVALID
    bank.reset_channel(UltrasonicId::LEFT);
    const uint32_t lgen = bank.channel_generation(UltrasonicId::LEFT);
    bank.ingest({UltrasonicId::LEFT, 0.01f, UltrasonicStatus::OK, 300, 0.0f, lgen});
    bank.ingest({UltrasonicId::LEFT, 0.01f, UltrasonicStatus::OK, 350, 0.0f, lgen});
    const auto fl = bank.filtered(UltrasonicId::LEFT, 360, 600);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(UltrasonicStatus::INVALID), static_cast<int>(fl.status));
}

// 3. Out-of-range measurements are valid max-range without fake obstacles
void test_3_out_of_range_measurements() {
    UltrasonicBank bank;
    bank.ingest({UltrasonicId::RIGHT, 0.0f, UltrasonicStatus::OUT_OF_RANGE, 100, 0.0f, 1});
    bank.ingest({UltrasonicId::RIGHT, 3.20f, UltrasonicStatus::OK, 160, 0.0f, 1}); // > max_range_m -> OOR
    const auto fr = bank.filtered(UltrasonicId::RIGHT, 200, 600);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(UltrasonicStatus::OUT_OF_RANGE), static_cast<int>(fr.status));
    TEST_ASSERT_TRUE(bank.is_sensor_healthy(UltrasonicId::RIGHT, 200, 2500));
}

// 4. Stale sensor readings and servo channel isolation
void test_4_stale_and_channel_reset() {
    UltrasonicBank bank;
    const uint32_t g1 = bank.channel_generation(UltrasonicId::CENTER);
    bank.ingest({UltrasonicId::CENTER, 0.40f, UltrasonicStatus::OK, 100, -0.5f, g1});
    bank.ingest({UltrasonicId::CENTER, 0.42f, UltrasonicStatus::OK, 150, -0.5f, g1});
    TEST_ASSERT_EQUAL_INT(static_cast<int>(UltrasonicStatus::OK),
                          static_cast<int>(bank.filtered(UltrasonicId::CENTER, 200, 600).status));

    // Reading becomes STALE once max_age_ms is exceeded
    TEST_ASSERT_EQUAL_INT(static_cast<int>(UltrasonicStatus::STALE),
                          static_cast<int>(bank.filtered(UltrasonicId::CENTER, 900, 600).status));

    // Moving servo resets channel: old generation packets are dropped and old angle never leaks
    bank.reset_channel(UltrasonicId::CENTER);
    TEST_ASSERT_FALSE(bank.ingest({UltrasonicId::CENTER, 0.40f, UltrasonicStatus::OK, 920, -0.5f, g1}));
    TEST_ASSERT_EQUAL_INT(0, bank.confirmed_sample_count(UltrasonicId::CENTER));
}

// 5. Sonar occupancy updates: single noisy ping does NOT confirm obstacle; repeated pings do
void test_5_sonar_occupancy_updates() {
    OccupancyGrid grid;
    // Single reading (+14 < occ_threshold 20) stays unknown
    grid.update_ray(0.0f, 0.0f, 0.0f, 1.00f, true);
    int32_t gx = 0, gy = 0;
    TEST_ASSERT_TRUE(grid.world_to_grid(1.00f, 0.0f, gx, gy));
    TEST_ASSERT_FALSE(grid.is_occupied(gx, gy));

    // Second consistent reading confirms obstacle (+28 >= 20)
    grid.update_ray(0.0f, 0.0f, 0.0f, 1.00f, true);
    TEST_ASSERT_TRUE(grid.is_occupied(gx, gy));
    int32_t fx = 0, fy = 0;
    TEST_ASSERT_TRUE(grid.world_to_grid(0.50f, 0.0f, fx, fy));
    grid.update_ray(0.0f, 0.0f, 0.0f, 1.00f, true);
    TEST_ASSERT_TRUE(grid.is_free(fx, fy));
}

// 6. Obstacle clearing: OOR never erases strong obstacle; repeated confirmed OK rays beyond obstacle do
void test_6_obstacle_clearing() {
    OccupancyGrid grid;
    for (int i = 0; i < 4; ++i) {
        grid.update_ray(0.0f, 0.0f, 0.0f, 0.60f, true);
    }
    int32_t gx = 0, gy = 0;
    TEST_ASSERT_TRUE(grid.world_to_grid(0.60f, 0.0f, gx, gy));
    TEST_ASSERT_TRUE(grid.is_occupied(gx, gy));

    // Single or repeated conservative OOR ray must NOT erase strongly occupied obstacle
    for (int i = 0; i < 4; ++i) {
        grid.update_ray(0.0f, 0.0f, 0.0f, 0.70f, false);
    }
    TEST_ASSERT_TRUE(grid.is_occupied(gx, gy));

    // Repeated confirmed OK rays seeing wall at 1.40m behind the removed obstacle DO clear 0.60m cell
    for (int i = 0; i < 10; ++i) {
        grid.update_ray(0.0f, 0.0f, 0.0f, 1.40f, true);
    }
    TEST_ASSERT_TRUE(grid.is_free(gx, gy));
}

// 7 & 8. Frontier detection and clustering
void test_7_and_8_frontier_detection_and_clustering() {
    OccupancyGrid grid = make_open_grid();
    Planner planner(PlannerConfig{0.19f, 0.15f, 0.25f, 0.40f, 1.50f, 4, 2, 10000});
    const auto frontiers = planner.find_frontiers(grid, Pose2D{0.0f, 0.0f, 0.0f});
    TEST_ASSERT_TRUE(frontiers.size() >= 1);
    TEST_ASSERT_TRUE(frontiers[0].cluster_size >= 2);
}

// 9. Frontier selection prefers reachable lower-cost / aligned frontier and skips exhausted blacklist
void test_9_frontier_selection_and_blacklist() {
    OccupancyGrid grid = make_open_grid();
    Planner planner(PlannerConfig{0.19f, 0.15f, 0.25f, 0.40f, 1.50f, 4, 2, 10000});
    const auto first = planner.find_frontiers(grid, Pose2D{0.0f, 0.0f, 0.0f});
    TEST_ASSERT_FALSE(first.empty());

    int32_t bgx = 0, bgy = 0;
    TEST_ASSERT_TRUE(grid.world_to_grid(first[0].goal.x, first[0].goal.y, bgx, bgy));
    std::vector<BlacklistEntry> bl = {{bgx, bgy, 2}}; // retry limit reached
    const auto second = planner.find_frontiers(grid, Pose2D{0.0f, 0.0f, 0.0f}, bl);
    TEST_ASSERT_FALSE(second.empty());
    const float sep = std::hypot(second[0].goal.x - first[0].goal.x, second[0].goal.y - first[0].goal.y);
    TEST_ASSERT_TRUE(sep > 0.15f);
}

// 10. Unreachable frontiers (enclosed by wall) are excluded
void test_10_unreachable_frontiers() {
    OccupancyGrid grid = make_open_grid();
    // Seal off robot inside a small 1.0m x 1.0m box of occupied cells around (0,0)
    for (int gy = 30; gy <= 50; ++gy) {
        grid.set_cell(20, gy, 80);
        grid.set_cell(40, gy, 80);
    }
    for (int gx = 20; gx <= 40; ++gx) {
        grid.set_cell(gx, 30, 80);
        grid.set_cell(gx, 50, 80);
    }
    Planner planner(PlannerConfig{0.19f, 0.15f, 0.25f, 0.40f, 1.50f, 4, 2, 10000});
    const auto frontiers = planner.find_frontiers(grid, Pose2D{0.0f, 0.0f, 0.0f});
    TEST_ASSERT_TRUE(frontiers.empty());
}

// 11. A* obstacle avoidance
void test_11_astar_obstacle_avoidance() {
    OccupancyGrid grid = make_open_grid();
    for (int gy = 34; gy <= 46; ++gy) {
        grid.set_cell(32, gy, 80); // vertical barrier across y=[-0.30, +0.30] at x=+0.125
    }
    Planner planner(PlannerConfig{0.19f, 0.15f, 0.25f, 0.40f, 1.50f, 4, 2, 10000});
    const PathResult p = planner.plan_astar(grid, Pose2D{-0.4f, 0.0f, 0.0f}, Pose2D{0.6f, 0.0f, 0.0f});
    TEST_ASSERT_TRUE(p.found);
    TEST_ASSERT_TRUE(planner.is_path_safe(grid, p));
    // Path must go around barrier (not straight through x=0.125, y=0)
    bool detoured = false;
    for (const auto& wp : p.waypoints) {
        if (std::fabs(wp.y) > 0.40f) detoured = true;
    }
    TEST_ASSERT_TRUE(detoured);
}

// 12. Diagonal corner-cutting prevention
void test_12_diagonal_corner_cutting_prevention() {
    GridConfig cfg;
    cfg.width_m = 2.0f;
    cfg.height_m = 2.0f;
    cfg.resolution_m = 0.10f;
    cfg.origin_x_m = -1.0f;
    cfg.origin_y_m = -1.0f;
    OccupancyGrid grid(cfg);
    for (int gy = 1; gy < 19; ++gy) {
        for (int gx = 1; gx < 19; ++gx) {
            grid.set_cell(gx, gy, -40);
        }
    }
    // Create diagonal pinch: occupied at (10,10) and (11,11) -> moving (10,11) <-> (11,10) would cut corner!
    grid.set_cell(10, 10, 80);
    grid.set_cell(11, 11, 80);

    // Zero inflation so only exact cell occupancy blocks
    Planner planner(PlannerConfig{0.0f, 0.15f, 0.25f, 0.40f, 1.50f, 4, 2, 10000});
    float sx = 0, sy = 0, gx = 0, gy = 0;
    grid.grid_to_world(10, 11, sx, sy);
    grid.grid_to_world(11, 10, gx, gy);
    const PathResult p = planner.plan_astar(grid, Pose2D{sx, sy, 0.0f}, Pose2D{gx, gy, 0.0f});
    TEST_ASSERT_TRUE(p.found);
    // Cannot go in 1 diagonal step (length 2); must detour around!
    TEST_ASSERT_TRUE(p.waypoints.size() > 2);
}

// 13. Heading normalization to [-PI, +PI]
void test_13_heading_normalization() {
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -kPi + 0.2f, Odometry::normalize_angle(kPi + 0.2f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, kPi - 0.2f, Odometry::normalize_angle(-kPi - 0.2f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, Odometry::normalize_angle(4.0f * kPi + 0.5f));
}

// 14. Left and right controlled turning (shortest direction + stop at target + stall guard)
void test_14_left_and_right_turning() {
    TurnController tc;
    // Turn left +90 deg from 0
    tc.start_relative(kPi * 0.5f, 0.0f, 0);
    auto r1 = tc.update(0.0f, 0.0f, 20);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TurnStatus::ACTIVE), static_cast<int>(r1.status));
    TEST_ASSERT_TRUE(r1.omega_rps > 0.0f); // CCW left

    // Reach within tolerance -> stops cleanly
    auto r2 = tc.update(kPi * 0.5f - 0.02f, 0.2f, 500);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TurnStatus::COMPLETED), static_cast<int>(r2.status));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, r2.omega_rps);

    // Shortest path across +-PI wrap: from +3.0 rad to -3.0 rad is +0.283 rad (LEFT, not -6.0 rad!)
    tc.start_to(-3.0f, 3.0f, 1000);
    auto r3 = tc.update(3.0f, 0.0f, 1020);
    TEST_ASSERT_TRUE(r3.omega_rps > 0.0f);

    // Right turn from 0 to -1.5 rad
    tc.start_to(-1.5f, 0.0f, 2000);
    auto r4 = tc.update(0.0f, 0.0f, 2020);
    TEST_ASSERT_TRUE(r4.omega_rps < 0.0f); // CW right

    // Wrong direction guard (sustained > 400 ms)
    auto r5a = tc.update(0.1f, 0.8f, 2500);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TurnStatus::ACTIVE), static_cast<int>(r5a.status));
    auto r5b = tc.update(0.2f, 0.8f, 2950);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TurnStatus::WRONG_DIRECTION), static_cast<int>(r5b.status));
}

// 15. Obstacle detection while moving (with hysteresis and mounted angle geometry)
void test_15_obstacle_detection_while_moving() {
    UltrasonicBank bank;
    // Obstacle 0.24 m ahead on CENTER (mounted +0.08 m, angle 0)
    bank.ingest({UltrasonicId::CENTER, 0.24f, UltrasonicStatus::OK, 100, 0.0f, 1});
    bank.ingest({UltrasonicId::CENTER, 0.24f, UltrasonicStatus::OK, 150, 0.0f, 1});
    bank.ingest({UltrasonicId::LEFT, 0.0f, UltrasonicStatus::OUT_OF_RANGE, 160, 0.0f, 1});
    bank.ingest({UltrasonicId::LEFT, 0.0f, UltrasonicStatus::OUT_OF_RANGE, 180, 0.0f, 1});
    bank.ingest({UltrasonicId::RIGHT, 0.0f, UltrasonicStatus::OUT_OF_RANGE, 170, 0.0f, 1});
    bank.ingest({UltrasonicId::RIGHT, 0.0f, UltrasonicStatus::OUT_OF_RANGE, 190, 0.0f, 1});

    auto res1 = bank.evaluate_forward_threat(200, 600, 0.30f, 0.06f, 0.17f, 0.0f, false, 0.08f, 0.06f, 0.5236f, -0.5236f);
    TEST_ASSERT_TRUE(res1.threat);
    TEST_ASSERT_TRUE(res1.any_healthy_forward_sensor);

    // Hysteresis: 0.33 m (< 0.30 + 0.06 = 0.36 m) remains latched!
    bank.ingest({UltrasonicId::CENTER, 0.33f, UltrasonicStatus::OK, 250, 0.0f, 1});
    bank.ingest({UltrasonicId::CENTER, 0.33f, UltrasonicStatus::OK, 300, 0.0f, 1});
    auto res2 = bank.evaluate_forward_threat(310, 600, 0.30f, 0.06f, 0.17f, 0.0f, false, 0.08f, 0.06f, 0.5236f, -0.5236f);
    TEST_ASSERT_TRUE(res2.threat);

    // Beyond 0.36 m clears hysteresis
    bank.ingest({UltrasonicId::CENTER, 0.50f, UltrasonicStatus::OK, 350, 0.0f, 1});
    bank.ingest({UltrasonicId::CENTER, 0.50f, UltrasonicStatus::OK, 400, 0.0f, 1});
    auto res3 = bank.evaluate_forward_threat(410, 600, 0.30f, 0.06f, 0.17f, 0.0f, false, 0.08f, 0.06f, 0.5236f, -0.5236f);
    TEST_ASSERT_FALSE(res3.threat);
}

// 16. Sensor failure recovery
void test_16_sensor_failure_recovery() {
    UltrasonicBank bank;
    for (int i = 0; i < 12; ++i) {
        bank.ingest({UltrasonicId::LEFT, 0.0f, UltrasonicStatus::TIMEOUT, static_cast<uint32_t>(100 + i * 50), 0.0f, 1});
        bank.ingest({UltrasonicId::CENTER, 1.0f, UltrasonicStatus::OK, static_cast<uint32_t>(100 + i * 50), 0.0f, 1});
        bank.ingest({UltrasonicId::RIGHT, 1.0f, UltrasonicStatus::OK, static_cast<uint32_t>(100 + i * 50), 0.0f, 1});
    }
    TEST_ASSERT_TRUE(bank.any_sensor_faulted(700, 2500));

    // Recover LEFT with valid readings
    bank.ingest({UltrasonicId::LEFT, 1.1f, UltrasonicStatus::OK, 800, 0.0f, 1});
    bank.ingest({UltrasonicId::LEFT, 1.1f, UltrasonicStatus::OK, 850, 0.0f, 1});
    TEST_ASSERT_FALSE(bank.any_sensor_faulted(860, 2500));
}

// 17. Stuck robot recovery (TurnController stall detection & Explorer blacklist recovery)
void test_17_stuck_robot_recovery() {
    TurnController tc;
    tc.start_relative(1.57f, 0.0f, 0);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TurnStatus::ACTIVE), static_cast<int>(tc.update(0.01f, 0.0f, 500).status));
    // Still stuck after stall_timeout_ms (1200 ms)
    const auto st = tc.update(0.02f, 0.0f, 1300);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TurnStatus::STALLED), static_cast<int>(st.status));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, st.omega_rps);
}

// 18. Delivery with an item present
void test_18_delivery_with_item_present() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    SafetyInputs safe;
    sm.step(safe, make_tray(TrayItemState::ITEM_PRESENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::DELIVERY_READY), static_cast<int>(sm.delivery_state()));
    TEST_ASSERT_TRUE(sm.start_delivery_to_table(1));
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::NAVIGATING), static_cast<int>(sm.core_state()));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::NAVIGATING_TO_TABLE), static_cast<int>(sm.delivery_state()));
}

// 19. Delivery without an item is rejected
void test_19_delivery_without_item() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    SafetyInputs safe;
    sm.step(safe, make_tray(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_FALSE(sm.start_delivery_to_table(1));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::WAITING_FOR_ITEM), static_cast<int>(sm.delivery_state()));
}

// 20. Failed delivery path rollback does NOT lock delivery state
void test_20_failed_delivery_path_rollback() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    SafetyInputs safe;
    sm.step(safe, make_tray(TrayItemState::ITEM_PRESENT));

    TEST_ASSERT_TRUE(sm.start_delivery_to_table(1));
    TEST_ASSERT_FALSE(sm.on_path_planned(false));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::IDLE), static_cast<int>(sm.core_state()));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::DELIVERY_READY), static_cast<int>(sm.delivery_state()));

    // Must allow retrying delivery immediately
    TEST_ASSERT_TRUE(sm.start_delivery_to_table(2));
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_TRUE(sm.request_replan());
    TEST_ASSERT_FALSE(sm.on_replan_result(false));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::IDLE), static_cast<int>(sm.core_state()));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::DELIVERY_READY), static_cast<int>(sm.delivery_state()));
}

// 21. Return-home path failure rolls back cleanly and allows retry
void test_21_return_home_path_failure() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    sm.set_auto_return_enabled(true);
    SafetyInputs safe;
    sm.step(safe, make_tray(TrayItemState::ITEM_PRESENT));
    TEST_ASSERT_TRUE(sm.start_delivery_to_table(1));
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_TRUE(sm.on_goal_reached());
    sm.step(safe, make_tray(TrayItemState::ITEM_PRESENT)); // -> WAITING_FOR_ITEM_REMOVAL

    // Item removed -> auto-return initiates
    StepOutcome o1 = sm.step(safe, make_tray(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_TRUE(o1.plan_to_home_requested);
    TEST_ASSERT_FALSE(sm.on_path_planned(false));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(CoreState::IDLE), static_cast<int>(sm.core_state()));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::ITEM_REMOVED), static_cast<int>(sm.delivery_state()));

    // Does NOT infinitely spam auto-return on subsequent steps
    StepOutcome o2 = sm.step(safe, make_tray(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_FALSE(o2.plan_to_home_requested);

    // Operator can still trigger manual return home
    TEST_ASSERT_TRUE(sm.command_manual_return_home());
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::RETURNING_HOME), static_cast<int>(sm.delivery_state()));
}

// 22. Delivery completion and automatic return
void test_22_delivery_completion_and_auto_return() {
    RobotStateMachine sm;
    sm.finish_boot_and_init(true, true);
    sm.set_auto_return_enabled(true);
    SafetyInputs safe;

    sm.step(safe, make_tray(TrayItemState::ITEM_PRESENT));
    TEST_ASSERT_TRUE(sm.start_delivery_to_table(1));
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_TRUE(sm.on_goal_reached());
    sm.step(safe, make_tray(TrayItemState::ITEM_PRESENT));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::WAITING_FOR_ITEM_REMOVAL), static_cast<int>(sm.delivery_state()));

    StepOutcome ret = sm.step(safe, make_tray(TrayItemState::ITEM_ABSENT));
    TEST_ASSERT_TRUE(ret.plan_to_home_requested);
    TEST_ASSERT_TRUE(sm.on_path_planned(true));
    TEST_ASSERT_TRUE(sm.on_goal_reached());
    TEST_ASSERT_EQUAL_INT(static_cast<int>(DeliveryState::HOME_ARRIVED), static_cast<int>(sm.delivery_state()));
}

// 23. Single 180 deg OOR sweep + footprint free produces reachable frontier >= 0.25m ahead
void test_23_single_oor_sweep_yields_reachable_frontier() {
    GridConfig cfg;
    cfg.width_m = 3.0f;
    cfg.height_m = 4.0f;
    cfg.resolution_m = 0.05f;
    cfg.origin_x_m = -1.5f;
    cfg.origin_y_m = -2.0f;
    OccupancyGrid grid(cfg);

    const Pose2D pose{0.0f, 0.0f, 0.0f};
    grid.mark_footprint_free(pose.x, pose.y, 0.16f);
    for (int deg = -90; deg <= 90; deg += 10) {
        const float ang = static_cast<float>(deg) * kPi / 180.0f;
        const float sx = pose.x + 0.08f;
        for (int i = 0; i < 4; ++i) {
            grid.update_ray(sx, pose.y, pose.heading + ang, 0.70f, false);
        }
    }

    Planner planner(PlannerConfig{0.17f, 0.15f, 0.25f, 0.40f, 1.50f, 4, 2, 10000});
    const auto targets = planner.find_frontiers(grid, pose);
    TEST_ASSERT_FALSE(targets.empty());
    bool has_far_frontier = false;
    for (const auto& t : targets) {
        if (t.path.total_cost_m >= 0.25f) {
            has_far_frontier = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(has_far_frontier);
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_1_valid_ultrasonic_measurement);
    RUN_TEST(test_2_timeout_and_invalid_sensor_readings);
    RUN_TEST(test_3_out_of_range_measurements);
    RUN_TEST(test_4_stale_and_channel_reset);
    RUN_TEST(test_5_sonar_occupancy_updates);
    RUN_TEST(test_6_obstacle_clearing);
    RUN_TEST(test_7_and_8_frontier_detection_and_clustering);
    RUN_TEST(test_9_frontier_selection_and_blacklist);
    RUN_TEST(test_10_unreachable_frontiers);
    RUN_TEST(test_11_astar_obstacle_avoidance);
    RUN_TEST(test_12_diagonal_corner_cutting_prevention);
    RUN_TEST(test_13_heading_normalization);
    RUN_TEST(test_14_left_and_right_turning);
    RUN_TEST(test_15_obstacle_detection_while_moving);
    RUN_TEST(test_16_sensor_failure_recovery);
    RUN_TEST(test_17_stuck_robot_recovery);
    RUN_TEST(test_18_delivery_with_item_present);
    RUN_TEST(test_19_delivery_without_item);
    RUN_TEST(test_20_failed_delivery_path_rollback);
    RUN_TEST(test_21_return_home_path_failure);
    RUN_TEST(test_22_delivery_completion_and_auto_return);
    RUN_TEST(test_23_single_oor_sweep_yields_reachable_frontier);
    return UNITY_END();
}
