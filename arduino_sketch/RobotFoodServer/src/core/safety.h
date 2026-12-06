#pragma once

#include <Arduino.h>
#include <cstdint>
#include <functional>
#include "../state_machine.h"

namespace robot_fw {

class SafetySupervisor {
public:
    using MotorStopFn = std::function<void()>;

    void begin(MotorStopFn stop_fn);
    void init_task_watchdog();
    // Must only be called after full control-loop safety evaluation succeeds.
    void feed_watchdog_after_safety_check(bool safety_evaluated);

    void release_startup_lockout();
    bool is_startup_locked() const;

    void trigger_software_estop(const char* reason);
    bool clear_estop(bool operator_confirmed);
    bool is_estopped() const;

    void feed_comm_heartbeat(uint32_t now_ms);
    void set_obstacle_detected(bool detected) { obstacle_detected_ = detected; }
    void set_localization_failed(bool failed) { localization_failed_ = failed; }
    void set_critical_sensor_fault(bool fault) { critical_sensor_fault_ = fault; }
    void set_imu_ready(bool ready);
    bool is_imu_ready() const;

    robot_core::SafetyInputs sample_inputs(uint32_t now_ms);
    uint32_t last_stop_latency_us() const { return last_stop_latency_us_; }

    // Immediately cuts motors and measures trigger-to-off latency.
    void enforce_motors_off();

private:
    MotorStopFn stop_fn_;
    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    bool startup_locked_ = true;
    bool estopped_ = false;
    bool obstacle_detected_ = false;
    bool localization_failed_ = false;
    bool critical_sensor_fault_ = false;
    bool imu_ready_ = false;
    bool wdt_registered_ = false;
    uint32_t last_comm_ms_ = 0;
    uint32_t last_stop_latency_us_ = 0;
};

} // namespace robot_fw
