#pragma once

#include <cstdint>

namespace robot_fw {

class MotorDriver {
public:
    void begin();
    void set_motor_signs(int8_t left_sign, int8_t right_sign);
    // pwm in [0..255], dir in {-1, 0, +1}
    void set_wheel(bool left, int8_t dir, uint8_t pwm);
    void stop_immediate();

    int8_t left_dir() const { return left_dir_; }
    int8_t right_dir() const { return right_dir_; }
    uint8_t left_pwm() const { return left_pwm_; }
    uint8_t right_pwm() const { return right_pwm_; }

private:
    int8_t left_sign_ = 1;
    int8_t right_sign_ = 1;
    int8_t left_dir_ = 0;
    int8_t right_dir_ = 0;
    uint8_t left_pwm_ = 0;
    uint8_t right_pwm_ = 0;
};

} // namespace robot_fw
