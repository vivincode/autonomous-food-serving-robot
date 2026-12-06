# Hardware Inventory

Status key: `NEEDS HARDWARE` until physically verified/measured.

| Item | Detail | Status | Notes |
|---|---|---|---|
| Controller | ESP-32-S3-N16R8 dev board | `GPIO 40 CONFIRMED AVAILABLE` | GPIO 40 dedicated to `IR_TRAY_SENSOR_PIN`; remaining board tests `NEEDS HARDWARE` |
| Chassis | 2WD chassis with caster wheel | `NEEDS HARDWARE` | Measure wheel diameter, track width, robot radius |
| Motors | 2 x yellow TT gear motors (3–6 V) | `NEEDS HARDWARE` | Regulated via XL4005 + L298N (~5–5.5 V at motors) |
| Motor driver | L298N dual H-bridge | `NEEDS HARDWARE` | Remove ENA/ENB jumpers for PWM control |
| Encoders | 2 x wheel encoders (assumed single-channel LM393) | `NEEDS HARDWARE` | Verify type and exact slots per revolution |
| Ultrasonic | 3 x HC-SR04 (5 V ECHO) | `NEEDS HARDWARE` | Each ECHO requires a 1 kOhm / 2 kOhm divider |
| Tray item-presence sensor | 1 x MH IR obstacle detection sensor module (`VCC`, `GND`, `OUT`) | `NEEDS HARDWARE` | Mounted on tray facing container zone; verify 3.3 V support, `OUT <= 3.3 V`, active polarity, and potentiometer sensitivity |
| IMU | MPU6050 | `NEEDS HARDWARE` | 3.3 V I2C on GPIO 8/9 |
| Servo | 1 x SG90 | `NEEDS HARDWARE` | Powered from logic rail with 470 uF decoupler; parked at 0 deg in motion |
| Motor battery | 3 x 18650 cells + CA-3S-20A BMS | `NEEDS HARDWARE` | BMS rating != safe cell discharge rating; requires qualified adult/technician review |
| Regulators | 1 x XL4005 buck (motor rail); MT3608 unused | `NEEDS HARDWARE` | Set XL4005 to ~7.0–7.5 V under multimeter check |
| Logic power | USB power bank (>= 2 A port) | `NEEDS HARDWARE` | Never connect simultaneously with laptop USB |
| Passives | 5 x 470 uF, 5 ceramic caps, 8 resistors, wire | `NEEDS HARDWARE` | Decoupling + ECHO voltage dividers |

## Missing / Required Safety Parts
- Master power switch (motor rail)
- In-line fuse (motor rail)
- Physical emergency-stop button (cuts motor battery supply while keeping ESP32 logic powered)
- Charger matching the 3S BMS and cell specifications
- Voltage divider resistors (`1 kOhm` / `2 kOhm` for 3x HC-SR04 ECHO; optional `100 kOhm` / `33 kOhm` for battery ADC)
- Level shifting / clamp if the specific MH IR module cannot run reliably on 3.3 V
