#include "robot_core.h"

namespace robot_core {

bool is_valid_esp32s3_n16r8_gpio(int pin) {
    if (pin < 0 || pin > 48) return false;
    if (pin >= 26 && pin <= 37) return false; // SPI flash (26..32) + Octal PSRAM (33..37)
    if (pin == 19 || pin == 20) return false; // USB D-/D+
    if (pin == 0 || pin == 3 || pin == 45 || pin == 46) return false; // Strapping pins
    return true;
}

} // namespace robot_core
