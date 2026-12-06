# Testing Checklist & Procedures (Phases 1–13)

Status labels permitted: `SIMULATED`, `COMPILED`, `HOST-TESTED`, `NEEDS HARDWARE`, `VERIFIED ON HARDWARE`.

## 1. Host Unit Tests (`pio test -e native`)
### Phase 1 Smoke (`test_smoke`)
- Verifies `config.h` pin validity for `ESP-32-S3-N16R8` and tray IR placeholders.

### Phase 2 Core & Tray Delivery (`test_robot_core`)
- Occupancy grid ray updates, save/load round-trip, Fixed <-> Dynamic conversion, Tier 3 Dynamic expansion.
- Differential-drive odometry & speed clamping, A* path planning (unknown blocked, obstacle inflation), frontier detection.
- All 15 required tray item-presence & delivery state machine tests:
  1. Empty tray detection
  2. Food placement detection
  3. Food removal detection
  4. Temporary false sensor reading
  5. Sensor signal bouncing
  6. Sensor stuck HIGH
  7. Sensor stuck LOW
  8. Item removed before destination arrival
  9. Item removed after destination arrival
  10. Automatic return after confirmed removal
  11. Manual return command
  12. Emergency stop during return
  13. Obstacle detected during return
  14. Localization failure during return
  15. Communication timeout during return

### Phase 3 Logging (`test_log_buffer`) & Phase 4 PID (`test_pid`)
- Ring buffer overflow drop-oldest & drop counter, log profile filtering (`off`/`events`/`normal`/`verbose`), `ir_tray` JSONL formatting.
- Per-wheel PID dead-zone compensation and saturation flag.

## 2. Laptop Tool Tests (`py -m unittest discover -s tools`)
- `test_tools.py` verifies `analyze_logs.py` detects injected brownout reset, ultrasonic timeout, PID oscillation, encoder mismatch, `seq` gaps, `ir_tray` faults, and mid-transit item removals.

## 3. Phase 13 Supervised Hardware Verification Checklist (`NEEDS HARDWARE`)
**STOP — Complete electrical safety checks before powering anything:**
1. **Multimeter Rail Check (wheels off the floor on a stand):**
   - Verify motor rail after XL4005 is ~7.0–7.5 V (never raw 3S 12.6 V).
   - Verify 3.3 V logic rail and confirm MH IR `OUT` <= 3.3 V in both object-present and empty states before connecting to confirmed GPIO 40 (`IR_TRAY_SENSOR_PIN = 40`).
   - Keep `BATTERY_MONITOR_ENABLED = false` until the optional 100 kOhm / 33 kOhm divider is installed and calibrated.
   - Confirm USB power bank and laptop USB are never connected to the ESP32 simultaneously.
2. **USB Serial Bench & Reset-Reason Test:**
   - Capture logs via `py tools/log_collector.py --serial COM5 --session bench`.
   - Trigger forced watchdog/brownout and confirm `reset_reason` appears on next boot.
3. **Motors & Encoders (Robot on Stand):**
   - Verify forward/reverse wheel directions, minimum dead-zone PWM, PID tracking (~10%), and encoder counts consistent within 2% over 5 turns.
4. **Sensors Bench Calibration:**
   - Ultrasonic accuracy (~2 cm across 20–200 cm) through 1k/2k ECHO dividers.
   - Servo trim so 0 deg points straight ahead.
   - MPU6050 stationary gyro drift (< 2 deg in 60 s).
   - MH IR tray sensor: verify polarity (`IR_SENSOR_ACTIVE_LEVEL`), tune potentiometer, test actual plate/container plus dark/glossy/transparent objects at final mounting distance.
5. **Arena End-to-End Low-Speed Test (3 m x 4 m):**
   - Manual stop-and-scan mapping (~10 cm arena match), table labeling, safe delivery (~15 cm in 8/10 runs), obstacle stop (< 30 cm), E-stop immediate halt, comm timeout stop, food placement -> delivery -> customer removal -> automatic return-home -> `HOME_ARRIVED`.
