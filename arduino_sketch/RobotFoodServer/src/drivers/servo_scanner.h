#pragma once

#include <cstdint>

namespace robot_fw {

class ServoScanner {
public:
    void begin();
    void park(); // Always 0 deg (plus trim_deg_) before/during motion
    void set_angle_deg(int deg);
    void set_trim_deg(int trim_deg);
    int trim_deg() const { return trim_deg_; }
    int current_angle_deg() const { return current_deg_; }
    // Actual robot-frame angle after 0..180 deg hardware servo clamping.
    int effective_angle_deg() const { return effective_deg_; }
    bool is_parked() const { return current_deg_ == 0; }

private:
    bool attached_ = false;
    int current_deg_ = 0;
    int effective_deg_ = 0;
    int trim_deg_ = 0;
};

} // namespace robot_fw
