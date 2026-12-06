#pragma once

#include <cstdint>

namespace robot_fw {

struct EncoderSample {
    int32_t delta_left_ticks = 0;
    int32_t delta_right_ticks = 0;
    uint32_t total_left_ticks = 0;
    uint32_t total_right_ticks = 0;
    float left_mps = 0.0f;
    float right_mps = 0.0f;
    // Direction to use for odometry. Equals the commanded direction while driving, and keeps
    // the last direction for a short coast-down window so ticks after a stop are not lost.
    int8_t eff_left_dir = 0;
    int8_t eff_right_dir = 0;
};

class EncoderDriver {
public:
    void begin();
    void reset_counters();
    EncoderSample sample(int8_t left_dir, int8_t right_dir, float dt_s);
};

} // namespace robot_fw
