#pragma once

#include <cstdint>

namespace robot_fw {

struct ImuSample {
    bool ok = false;
    bool calibrated = false;
    float raw_gyro_z_rps = 0.0f;
    float bias_rps = 0.0f;
    float integrated_heading_rad = 0.0f;
    float delta_heading_rad = 0.0f;
};

class ImuDriver {
public:
    bool begin();
    // Calibrate gyro Z bias while robot is stationary (blocking startup only).
    bool calibrate_bias(uint16_t samples = 300);
    // at_rest_long: true once the robot has been physically still for a while; the gyro bias
    // is then slowly re-estimated so heading does not drift as the sensor warms up.
    ImuSample update(float dt_s, bool at_rest_long = false);
    void reset_heading(float heading_rad = 0.0f);
    void set_gyro_z_sign(int8_t sign);
    int8_t gyro_z_sign() const { return gyro_z_sign_; }

    bool is_online() const { return online_; }
    bool is_calibrated() const { return calibrated_; }
    float heading_rad() const { return heading_rad_; }

private:
    bool recover_i2c_bus();
    bool wake_mpu(uint8_t addr);
    bool read_gyro_z_raw(int16_t& out_raw);
    bool online_ = false;
    bool calibrated_ = false;
    uint8_t addr_ = 0x68;
    uint16_t consecutive_errors_ = 0;
    int8_t gyro_z_sign_ = 1;
    float bias_rps_ = 0.0f;
    float heading_rad_ = 0.0f;
};

} // namespace robot_fw
