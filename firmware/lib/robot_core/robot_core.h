#pragma once

namespace robot_core {

constexpr const char* project_version() {
    return "0.1.0-phase1";
}

bool is_valid_esp32s3_n16r8_gpio(int pin);

} // namespace robot_core
