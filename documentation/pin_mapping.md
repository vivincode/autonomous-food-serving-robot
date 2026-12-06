# Pin Mapping (`ESP-32-S3-N16R8`)

All assignments match `firmware/src/config.h`. No GPIO pins are hard-coded in application logic.

## Reserved / Restricted Pins on ESP32-S3 N16R8
- **GPIO 33–37:** Reserved for Octal PSRAM (R8) — **DO NOT USE**
- **GPIO 26–32:** Reserved for SPI Flash — **DO NOT USE**
- **GPIO 19–20:** USB OTG D-/D+ — **DO NOT USE**
- **GPIO 0, 3, 45, 46:** Strapping pins — **AVOID**

## Pin Table

| Function | Config Macro / Constant | GPIO | Direction / Notes | Verification Status |
|---|---|---|---|---|
| Left motor IN1 / IN2 | `PIN_LEFT_MOTOR_IN1`, `IN2` | 4, 5 | Output -> L298N | `NEEDS HARDWARE` |
| Right motor IN3 / IN4 | `PIN_RIGHT_MOTOR_IN3`, `IN4` | 6, 7 | Output -> L298N | `NEEDS HARDWARE` |
| Left / Right PWM | `PIN_LEFT_MOTOR_ENA`, `ENB` | 15, 16 | PWM Output -> L298N (jumpers removed) | `NEEDS HARDWARE` |
| Left / Right encoders | `PIN_LEFT_ENCODER`, `RIGHT` | 17, 18 | Input (single-channel assumed) | `NEEDS HARDWARE` |
| IMU I2C | `PIN_IMU_SDA`, `PIN_IMU_SCL` | 8, 9 | I2C -> MPU6050 (3.3 V) | `NEEDS HARDWARE` |
| Servo signal | `PIN_SERVO_SIG` | 1 | PWM Output -> SG90 | `NEEDS HARDWARE` |
| Centre ultrasonic | `PIN_US_CENTER_TRIG`, `ECHO` | 10, 11 | TRIG direct; ECHO via 1k/2k divider | `NEEDS HARDWARE` |
| Left ultrasonic | `PIN_US_LEFT_TRIG`, `ECHO` | 12, 13 | TRIG direct; ECHO via 1k/2k divider | `NEEDS HARDWARE` |
| Right ultrasonic | `PIN_US_RIGHT_TRIG`, `ECHO` | 14, 21 | TRIG direct; ECHO via 1k/2k divider | `NEEDS HARDWARE` |
| **Tray IR sensor (`OUT`)** | **`IR_TRAY_SENSOR_PIN`** | **40** | **Digital Input <- MH IR `OUT` (<= 3.3 V must be verified); `VCC` -> 3.3 V; `GND` -> common GND** | **`CONFIRMED AVAILABLE ON BOARD` (`MH IR` electrical checks `NEEDS HARDWARE`)** |
| Buzzer / status LED | `PIN_BUZZER`, `PIN_STATUS_LED` | 41, 42 | Output | `NEEDS HARDWARE` |
| Battery ADC (optional) | `PIN_BATTERY_ADC` | 2 | Disabled in `config.h` (`BATTERY_MONITOR_ENABLED = false`) until 100k/33k divider & ADC verified | `NEEDS HARDWARE` |
| Bumper switch (optional) | `PIN_BUMPER_SWITCH` | 47 | Input | `NEEDS HARDWARE` |

## GPIO 40 Verification Notes
1. GPIO 40 availability on this `ESP-32-S3-N16R8` board is **confirmed** and dedicated to `IR_TRAY_SENSOR_PIN = 40`.
2. **Electrical gate before connecting MH IR `OUT`:** Measure `OUT` with a multimeter at 3.3 V `VCC` in both detected and clear states and confirm `OUT` never exceeds 3.3 V.
