#include "ultrasonic_driver.h"
#include <Arduino.h>
#include "driver/gpio.h"
#include "../config.h"

namespace robot_fw {

namespace {
volatile uint32_t g_rise_us[3] = {0, 0, 0};
volatile uint32_t g_pulse_us[3] = {0, 0, 0};
volatile bool g_rose[3] = {false, false, false};
volatile bool g_done[3] = {false, false, false};
volatile bool g_armed[3] = {false, false, false};

void IRAM_ATTR handle_echo_isr(uint8_t idx, int pin) {
    if (!g_armed[idx]) return;
    if (digitalRead(pin) == HIGH) {
        g_rise_us[idx] = micros();
        g_rose[idx] = true;
    } else if (g_rise_us[idx] != 0) {
        g_pulse_us[idx] = micros() - g_rise_us[idx];
        g_done[idx] = true;
        g_armed[idx] = false; // Ignore trailing bounce edges until next trigger
    }
}

void IRAM_ATTR isr_echo_c() { handle_echo_isr(0, robot_config::PIN_US_CENTER_ECHO); }
void IRAM_ATTR isr_echo_l() { handle_echo_isr(1, robot_config::PIN_US_LEFT_ECHO); }
void IRAM_ATTR isr_echo_r() { handle_echo_isr(2, robot_config::PIN_US_RIGHT_ECHO); }
} // namespace

void UltrasonicDriver::begin() {
    robot_core::UltrasonicBankConfig cfg;
    cfg.min_valid_m = robot_config::US_MIN_VALID_M;
    cfg.max_range_m = robot_config::US_MAX_RANGE_M;
    bank_ = robot_core::UltrasonicBank(cfg);

    pinMode(robot_config::PIN_US_CENTER_TRIG, OUTPUT);
    pinMode(robot_config::PIN_US_LEFT_TRIG, OUTPUT);
    pinMode(robot_config::PIN_US_RIGHT_TRIG, OUTPUT);
    digitalWrite(robot_config::PIN_US_CENTER_TRIG, LOW);
    digitalWrite(robot_config::PIN_US_LEFT_TRIG, LOW);
    digitalWrite(robot_config::PIN_US_RIGHT_TRIG, LOW);

    pinMode(robot_config::PIN_US_CENTER_ECHO, INPUT_PULLDOWN);
    pinMode(robot_config::PIN_US_LEFT_ECHO, INPUT_PULLDOWN);
    pinMode(robot_config::PIN_US_RIGHT_ECHO, INPUT_PULLDOWN);

    for (int i = 0; i < 3; ++i) g_armed[i] = false;

    // Mask idle ECHO interrupts immediately after attach so floating/unpowered sensors cannot storm CPU on boot.
    Serial.println("[BOOT] 1b-1 center"); delay(4);
    attachInterrupt(digitalPinToInterrupt(robot_config::PIN_US_CENTER_ECHO), isr_echo_c, CHANGE);
    gpio_intr_disable(static_cast<gpio_num_t>(robot_config::PIN_US_CENTER_ECHO));

    Serial.println("[BOOT] 1b-2 left"); delay(4);
    attachInterrupt(digitalPinToInterrupt(robot_config::PIN_US_LEFT_ECHO), isr_echo_l, CHANGE);
    gpio_intr_disable(static_cast<gpio_num_t>(robot_config::PIN_US_LEFT_ECHO));

    Serial.println("[BOOT] 1b-3 right"); delay(4);
    attachInterrupt(digitalPinToInterrupt(robot_config::PIN_US_RIGHT_ECHO), isr_echo_r, CHANGE);
    gpio_intr_disable(static_cast<gpio_num_t>(robot_config::PIN_US_RIGHT_ECHO));
    Serial.println("[BOOT] 1b-ok"); delay(4);
}

int UltrasonicDriver::echo_pin_for(UltrasonicId id) {
    switch (id) {
        case UltrasonicId::CENTER: return robot_config::PIN_US_CENTER_ECHO;
        case UltrasonicId::LEFT:   return robot_config::PIN_US_LEFT_ECHO;
        case UltrasonicId::RIGHT:  return robot_config::PIN_US_RIGHT_ECHO;
    }
    return robot_config::PIN_US_CENTER_ECHO;
}

void UltrasonicDriver::reset_center_channel() {
    bank_.reset_channel(UltrasonicId::CENTER);
    if (waiting_echo_ && active_id_ == UltrasonicId::CENTER) {
        // Let acoustic echo settle, but never ingest the in-flight reading for the old angle.
        active_generation_ = 0;
    }
}

void UltrasonicDriver::trigger_sensor(UltrasonicId id) {
    const uint8_t idx = static_cast<uint8_t>(id);
    const int trig = (id == UltrasonicId::CENTER) ? robot_config::PIN_US_CENTER_TRIG
                   : (id == UltrasonicId::LEFT)   ? robot_config::PIN_US_LEFT_TRIG
                                                  : robot_config::PIN_US_RIGHT_TRIG;
    const int echo = echo_pin_for(id);
    gpio_intr_disable(static_cast<gpio_num_t>(echo));
    noInterrupts();
    g_rise_us[idx] = 0;
    g_pulse_us[idx] = 0;
    g_rose[idx] = false;
    g_done[idx] = false;
    g_armed[idx] = true;
    interrupts();
    gpio_intr_enable(static_cast<gpio_num_t>(echo));

    digitalWrite(trig, LOW);
    delayMicroseconds(2);
    digitalWrite(trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(trig, LOW);
}

bool UltrasonicDriver::poll(uint32_t now_ms, float current_servo_rad, UltrasonicReading& out_reading) {
    if (waiting_echo_) {
        const uint8_t idx = static_cast<uint8_t>(active_id_);
        noInterrupts();
        const bool done = g_done[idx];
        const bool rose = g_rose[idx];
        const uint32_t pw = g_pulse_us[idx];
        interrupts();

        if (done) {
            g_armed[idx] = false;
            gpio_intr_disable(static_cast<gpio_num_t>(echo_pin_for(active_id_)));
            waiting_echo_ = false;
            last_finish_ms_ = now_ms;
            high_since_ms_[idx] = 0;
            UltrasonicReading r;
            r.id = active_id_;
            r.timestamp_ms = now_ms;
            r.servo_angle_rad = active_servo_rad_;
            r.generation = active_generation_;

            if (pw < 120) {
                r.status = UltrasonicStatus::INVALID;
                r.distance_m = 0.0f;
            } else if (pw > 250000UL) {
                r.status = UltrasonicStatus::INVALID;
                r.distance_m = 0.0f;
            } else {
                const float dist = (static_cast<float>(pw) * 0.000343f) * 0.5f;
                if (dist > robot_config::US_MAX_RANGE_M) {
                    r.status = UltrasonicStatus::OUT_OF_RANGE;
                    r.distance_m = 0.0f;
                } else if (dist < robot_config::US_MIN_VALID_M) {
                    r.status = UltrasonicStatus::INVALID;
                    r.distance_m = 0.0f;
                } else {
                    r.status = UltrasonicStatus::OK;
                    r.distance_m = dist;
                }
            }
            if (r.generation != 0 && bank_.ingest(r)) {
                out_reading = bank_.filtered(active_id_, now_ms, robot_config::US_READING_STALE_MS);
                return true;
            }
            return false;
        }

        // Wait up to 45 ms for echoes within mapping range; if ECHO rose cleanly after TRIG
        // and is still HIGH past 45 ms, the sensor is alive in open space (clone OOR pulse).
        if ((now_ms - last_trigger_ms_) >= 45) {
            g_armed[idx] = false;
            gpio_intr_disable(static_cast<gpio_num_t>(echo_pin_for(active_id_)));
            waiting_echo_ = false;
            last_finish_ms_ = now_ms;
            UltrasonicReading r;
            r.id = active_id_;
            r.timestamp_ms = now_ms;
            r.servo_angle_rad = active_servo_rad_;
            r.generation = active_generation_;
            if (rose) {
                // Sensor responded to TRIG; slow HC-SR04 clone no-echo pulse still finishing.
                high_since_ms_[idx] = last_trigger_ms_;
                r.status = UltrasonicStatus::OUT_OF_RANGE;
            } else {
                // ECHO never rose after TRIG -> sensor disconnected/unpowered/faulted.
                high_since_ms_[idx] = 0;
                r.status = UltrasonicStatus::TIMEOUT;
            }
            r.distance_m = 0.0f;
            if (r.generation != 0 && bank_.ingest(r)) {
                out_reading = bank_.filtered(active_id_, now_ms, robot_config::US_READING_STALE_MS);
                return true;
            }
            return false;
        }
        return false;
    }

    if ((now_ms - last_trigger_ms_) >= robot_config::US_CYCLE_INTERVAL_MS &&
        (now_ms - last_finish_ms_) >= 15) {
        active_id_ = static_cast<UltrasonicId>(next_idx_);
        next_idx_ = (next_idx_ + 1) % 3;
        const uint8_t idx = static_cast<uint8_t>(active_id_);
        last_trigger_ms_ = now_ms;
        active_generation_ = bank_.channel_generation(active_id_);
        active_servo_rad_ = (active_id_ == UltrasonicId::CENTER) ? current_servo_rad : 0.0f;

        // Guard against stuck-HIGH ECHO pin, while allowing slow-falling (~150-200 ms) clone OOR pulses to finish.
        if (digitalRead(echo_pin_for(active_id_)) == HIGH) {
            if (high_since_ms_[idx] == 0) high_since_ms_[idx] = now_ms;
            if ((now_ms - high_since_ms_[idx]) < 220) {
                return false; // Let slow clone OOR pulse drop LOW without false fault
            }
            last_finish_ms_ = now_ms;
            UltrasonicReading r;
            r.id = active_id_;
            r.timestamp_ms = now_ms;
            r.servo_angle_rad = active_servo_rad_;
            r.generation = active_generation_;
            r.status = UltrasonicStatus::INVALID;
            if (bank_.ingest(r)) {
                out_reading = bank_.filtered(active_id_, now_ms, robot_config::US_READING_STALE_MS);
                return true;
            }
            return false;
        }
        high_since_ms_[idx] = 0;

        waiting_echo_ = true;
        trigger_sensor(active_id_);
    }
    return false;
}

UltrasonicReading UltrasonicDriver::latest(UltrasonicId id) const {
    return bank_.latest(id);
}

UltrasonicReading UltrasonicDriver::filtered(UltrasonicId id, uint32_t now_ms) const {
    return bank_.filtered(id, now_ms, robot_config::US_READING_STALE_MS);
}

robot_core::ForwardThreatResult UltrasonicDriver::check_forward_threat(uint32_t now_ms,
                                                                       float stop_dist_m,
                                                                       float half_width_m,
                                                                       float center_angle_rad,
                                                                       bool center_settling) const {
    return bank_.evaluate_forward_threat(
        now_ms,
        robot_config::US_READING_STALE_MS,
        stop_dist_m,
        robot_config::OBSTACLE_HYSTERESIS_M,
        half_width_m,
        center_angle_rad,
        center_settling,
        robot_config::US_CENTER_OFFSET_X_M,
        robot_config::US_SIDE_OFFSET_X_M,
        robot_config::US_LEFT_ANGLE_RAD,
        robot_config::US_RIGHT_ANGLE_RAD);
}

bool UltrasonicDriver::is_sensor_healthy(UltrasonicId id, uint32_t now_ms, uint32_t fault_timeout_ms) const {
    return bank_.is_sensor_healthy(id, now_ms, fault_timeout_ms);
}

bool UltrasonicDriver::any_sensor_timed_out(uint32_t now_ms, uint32_t fault_timeout_ms) const {
    return bank_.any_sensor_faulted(now_ms, fault_timeout_ms);
}

const char* UltrasonicDriver::fault_detail(uint32_t now_ms, uint32_t fault_timeout_ms) const {
    UltrasonicId id = UltrasonicId::CENTER;
    if (!bank_.first_faulted_sensor(now_ms, fault_timeout_ms, id)) return "ok";
    switch (id) {
        case UltrasonicId::CENTER: return "us_center_fault";
        case UltrasonicId::LEFT:   return "us_left_fault";
        case UltrasonicId::RIGHT:  return "us_right_fault";
    }
    return "sensor_fault";
}

} // namespace robot_fw
