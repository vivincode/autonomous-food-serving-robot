#include "safety.h"

#include <esp_task_wdt.h>
#include "../config.h"

namespace robot_fw {

void SafetySupervisor::begin(MotorStopFn stop_fn) {
    stop_fn_ = stop_fn;
    portENTER_CRITICAL(&mux_);
    startup_locked_ = true;
    estopped_ = false;
    imu_ready_ = false;
    last_comm_ms_ = millis();
    portEXIT_CRITICAL(&mux_);
    enforce_motors_off();
}

void SafetySupervisor::init_task_watchdog() {
    // Arduino-ESP32 3.x TWDT may already be initialized; add current task safely.
    if (esp_task_wdt_add(nullptr) == ESP_OK) {
        wdt_registered_ = true;
    }
}

void SafetySupervisor::feed_watchdog_after_safety_check(bool safety_evaluated) {
    if (wdt_registered_ && safety_evaluated) {
        esp_task_wdt_reset();
    }
}

void SafetySupervisor::release_startup_lockout() {
    portENTER_CRITICAL(&mux_);
    startup_locked_ = false;
    portEXIT_CRITICAL(&mux_);
}

bool SafetySupervisor::is_startup_locked() const {
    portENTER_CRITICAL(&mux_);
    const bool locked = startup_locked_;
    portEXIT_CRITICAL(&mux_);
    return locked;
}

void SafetySupervisor::set_imu_ready(bool ready) {
    portENTER_CRITICAL(&mux_);
    imu_ready_ = ready;
    portEXIT_CRITICAL(&mux_);
}

bool SafetySupervisor::is_imu_ready() const {
    portENTER_CRITICAL(&mux_);
    const bool ready = imu_ready_;
    portEXIT_CRITICAL(&mux_);
    return ready;
}

void SafetySupervisor::trigger_software_estop(const char* /*reason*/) {
    portENTER_CRITICAL(&mux_);
    estopped_ = true;
    portEXIT_CRITICAL(&mux_);
    enforce_motors_off();
}

bool SafetySupervisor::clear_estop(bool operator_confirmed) {
    if (!operator_confirmed) return false;
    portENTER_CRITICAL(&mux_);
    estopped_ = false;
    portEXIT_CRITICAL(&mux_);
    return true;
}

bool SafetySupervisor::is_estopped() const {
    portENTER_CRITICAL(&mux_);
    const bool e = estopped_;
    portEXIT_CRITICAL(&mux_);
    return e;
}

void SafetySupervisor::feed_comm_heartbeat(uint32_t now_ms) {
    portENTER_CRITICAL(&mux_);
    last_comm_ms_ = now_ms;
    portEXIT_CRITICAL(&mux_);
}

void SafetySupervisor::enforce_motors_off() {
    const uint32_t t0 = micros();
    if (stop_fn_) {
        stop_fn_();
    }
    last_stop_latency_us_ = micros() - t0;
}

robot_core::SafetyInputs SafetySupervisor::sample_inputs(uint32_t now_ms) {
    portENTER_CRITICAL(&mux_);
    const bool estop = estopped_ || startup_locked_;
    const uint32_t elapsed = now_ms - last_comm_ms_;
    const bool imu_ok = imu_ready_;
    portEXIT_CRITICAL(&mux_);

    robot_core::SafetyInputs in;
    in.estop_triggered = estop;
    in.obstacle_detected = obstacle_detected_;
    in.localization_failed = localization_failed_;
    in.critical_sensor_fault = critical_sensor_fault_ || !imu_ok;
    in.ms_since_last_comm = elapsed;

    // Battery monitoring remains disabled until divider & ADC calibration are verified.
    if (robot_config::BATTERY_MONITOR_ENABLED) {
        // Placeholder hook; never active while BATTERY_MONITOR_ENABLED == false.
    }

    if (in.estop_triggered || in.obstacle_detected || in.localization_failed ||
        in.critical_sensor_fault || in.ms_since_last_comm > robot_config::COMM_TIMEOUT_MS) {
        enforce_motors_off();
    }
    return in;
}

} // namespace robot_fw
