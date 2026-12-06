#include "imu_driver.h"
#include <Arduino.h>
#include <Wire.h>
#include "../config.h"

namespace robot_fw {

namespace {
constexpr uint8_t kMpuAddrPrimary = 0x68;
constexpr uint8_t kMpuAddrAlt = 0x69;
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegGyroZOutH = 0x47;
constexpr uint32_t kI2cClockHz = 100000;
constexpr float   kGyroLsbPerDegPerSec = 131.0f; // +/-250 dps default
constexpr float   kDegToRad = 0.01745329252f;
} // namespace

bool ImuDriver::recover_i2c_bus() {
    // Release stuck SDA if an MPU6050 transaction was interrupted mid-byte by motor EMI or reset.
    pinMode(robot_config::PIN_IMU_SDA, INPUT_PULLUP);
    pinMode(robot_config::PIN_IMU_SCL, INPUT_PULLUP);
    delayMicroseconds(20);
    if (digitalRead(robot_config::PIN_IMU_SDA) == LOW && digitalRead(robot_config::PIN_IMU_SCL) == HIGH) {
        pinMode(robot_config::PIN_IMU_SCL, OUTPUT);
        for (int i = 0; i < 9; ++i) {
            digitalWrite(robot_config::PIN_IMU_SCL, LOW);
            delayMicroseconds(10);
            digitalWrite(robot_config::PIN_IMU_SCL, HIGH);
            delayMicroseconds(10);
            if (digitalRead(robot_config::PIN_IMU_SDA) == HIGH) break;
        }
        pinMode(robot_config::PIN_IMU_SCL, INPUT_PULLUP);
    }
    if (digitalRead(robot_config::PIN_IMU_SDA) == LOW || digitalRead(robot_config::PIN_IMU_SCL) == LOW) {
        return false; // Bus shorted low; avoid hanging Wire.begin
    }
    Wire.begin(robot_config::PIN_IMU_SDA, robot_config::PIN_IMU_SCL);
    Wire.setClock(kI2cClockHz);
    Wire.setTimeOut(20);
    return true;
}

bool ImuDriver::wake_mpu(uint8_t addr) {
    Wire.beginTransmission(addr);
    Wire.write(kRegPwrMgmt1);
    Wire.write(0x00); // Wake up MPU6050
    return (Wire.endTransmission(true) == 0);
}

bool ImuDriver::begin() {
    gyro_z_sign_ = (robot_config::IMU_GYRO_Z_SIGN < 0) ? -1 : 1;
    consecutive_errors_ = 0;
    if (!recover_i2c_bus()) {
        online_ = false;
        return false;
    }

    if (wake_mpu(kMpuAddrPrimary)) {
        addr_ = kMpuAddrPrimary;
        online_ = true;
    } else if (wake_mpu(kMpuAddrAlt)) {
        addr_ = kMpuAddrAlt;
        online_ = true;
    } else {
        online_ = false;
    }
    if (online_) {
        delay(30); // Allow gyro PLL to settle after wake before bias calibration
    }
    return online_;
}

bool ImuDriver::read_gyro_z_raw(int16_t& out_raw) {
    for (int attempt = 0; attempt < 2; ++attempt) {
        Wire.beginTransmission(addr_);
        Wire.write(kRegGyroZOutH);
        const bool send_stop = (attempt == 1);
        if (Wire.endTransmission(send_stop) == 0 &&
            Wire.requestFrom(addr_, static_cast<uint8_t>(2)) == 2) {
            const uint8_t hi = Wire.read();
            const uint8_t lo = Wire.read();
            out_raw = static_cast<int16_t>((hi << 8) | lo);
            return true;
        }
        delayMicroseconds(80);
    }
    return false;
}

void ImuDriver::set_gyro_z_sign(int8_t sign) {
    const int8_t norm = (sign < 0) ? -1 : 1;
    if (norm != gyro_z_sign_) {
        gyro_z_sign_ = norm;
        bias_rps_ = -bias_rps_;
        heading_rad_ = -heading_rad_;
    }
}

bool ImuDriver::calibrate_bias(uint16_t samples) {
    if (!online_ || samples == 0) return false;
    double sum = 0.0;
    uint16_t ok_count = 0;
    uint16_t fail_streak = 0;
    for (uint16_t i = 0; i < samples; ++i) {
        int16_t raw = 0;
        if (read_gyro_z_raw(raw)) {
            sum += (static_cast<double>(raw * gyro_z_sign_) / kGyroLsbPerDegPerSec) * kDegToRad;
            ++ok_count;
            fail_streak = 0;
        } else if (++fail_streak >= 10) {
            return false;
        }
        delay(5);
    }
    if (ok_count < samples / 2) return false;
    bias_rps_ = static_cast<float>(sum / ok_count);
    calibrated_ = true;
    heading_rad_ = 0.0f;
    return true;
}

ImuSample ImuDriver::update(float dt_s, bool at_rest_long) {
    ImuSample s;
    s.calibrated = calibrated_;
    s.bias_rps = bias_rps_;
    if (!online_) return s;

    int16_t raw = 0;
    if (!read_gyro_z_raw(raw)) {
        ++consecutive_errors_;
        if (consecutive_errors_ >= 3 && ((consecutive_errors_ - 3) % 5) == 0) {
            if (recover_i2c_bus()) {
                wake_mpu(addr_);
            }
        }
        return s;
    }
    consecutive_errors_ = 0;

    const float gz_rps = (static_cast<float>(raw * gyro_z_sign_) / kGyroLsbPerDegPerSec) * kDegToRad;
    if (at_rest_long && calibrated_ && fabsf(gz_rps - bias_rps_) < 0.05f) {
        bias_rps_ += 0.01f * (gz_rps - bias_rps_); // zero-velocity update (ZUPT)
    }
    float corrected = gz_rps - bias_rps_;
    if (fabsf(corrected) < 0.008f) {
        corrected = 0.0f; // Suppress stationary thermal gyro noise (~0.45 deg/s)
    }
    const float dtheta = corrected * dt_s;
    heading_rad_ += dtheta;

    s.ok = true;
    s.raw_gyro_z_rps = gz_rps;
    s.delta_heading_rad = dtheta;
    s.integrated_heading_rad = heading_rad_;
    return s;
}

void ImuDriver::reset_heading(float heading_rad) {
    heading_rad_ = heading_rad;
}

} // namespace robot_fw
