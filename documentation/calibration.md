# Calibration Guide

All calibrated values belong in `firmware/src/config.h`. Every value marked `[PLACEHOLDER]` requires physical verification on the hardware (`NEEDS HARDWARE`).

## Calibration Checklist
1. **Wheel diameter (`WHEEL_DIAMETER_M = 0.065f`, placeholder 65 mm):** Measure outer wheel tire diameter with calipers. Push the robot 1.00 m in a straight line and verify encoder distance matches within 2%.
2. **Track width (`TRACK_WIDTH_M = 0.130f`, 130 mm motor/wheel spacing):** Measure center-to-center distance between left and right drive wheels. Command a 360° spin and refine `TRACK_WIDTH_M` if encoder-estimated rotation differs from IMU/physical turn angle.
3. **Encoder counts per revolution (`ENCODER_SLOTS_PER_REV = 20`, placeholder 20):** Count physical encoder disc slots and verify counts over 5 full wheel revolutions using the dashboard `Reset Encoders (0/0)` button.
4. **Minimum motor PWM (`MOTOR_MIN_PWM = 145` / dashboard `Min Motor PWM`):** Place robot on floor and find the lowest PWM at which both wheels reliably break static friction without stalling.
5. **Motor direction (`LEFT_MOTOR_SIGN`, `RIGHT_MOTOR_SIGN` in `config.h`):** Use the dashboard `Direct Motor Bench Test` (wheels off the floor). `Left Fwd` and `Right Fwd` must both spin forward; flip sign or swap motor wires if inverted.
6. **IMU gyro bias & sign (`IMU_GYRO_Z_SIGN` in `config.h`):** Keep robot stationary during boot calibration or press `Recalibrate IMU Bias`. Verify `< 2°` drift over 60 s, and verify counter-clockwise (left) rotation produces positive `gyroZ` and increasing heading.
7. **Servo centre position (`SERVO_TRIM_DEG = 0`):** Use the dashboard `Align Servo Forward` trim buttons until `0°` points the center ultrasonic sensor straight ahead along the robot's +X axis.
8. **Ultrasonic sensor angles (`US_LEFT_ANGLE_RAD = +30°`, `US_RIGHT_ANGLE_RAD = -30°`) & offsets (`US_CENTER_OFFSET_X_M`, `US_SIDE_OFFSET_X_M`):** Measure mounting angles and forward distance from robot center to each sensor face.
9. **Ultrasonic range accuracy (`US_MIN_VALID_M`, `US_MAX_RANGE_M`):** Compare live dashboard `L / C / R` readings against a tape measure at 20 cm, 50 cm, 100 cm, and 150 cm on flat targets.
10. **Robot footprint (`ROBOT_RADIUS_M = 0.140f`, `OBSTACLE_INFLATION_MARGIN = 0.050f`):** Measure the widest radius from the center of rotation to any chassis corner, wheel, or tray overhang.
11. **Obstacle stopping distance (`OBSTACLE_STOP_DIST_M = 0.30f`):** Test approaching an obstacle at `MAPPING_SPEED_MPS` and `TABLE_APPROACH_SPEED_MPS` and verify the robot stops cleanly before contact.

## Power & Safety Checks (ESP32-S3 + L298N + 3S 18650)
- **Battery ADC (`BATTERY_MONITOR_ENABLED = false`):** Keep disabled until the 100 kOhm / 33 kOhm divider is wired and calibrated against a multimeter.
- **Ultrasonic ECHO dividers:** Each HC-SR04 5 V `ECHO` pin MUST pass through a 1 kOhm / 2 kOhm voltage divider to protect the 3.3 V ESP32-S3 GPIOs.
- **Logic vs motor power:** Never power USB-C laptop connection simultaneously with the logic USB power bank unless properly isolated. Keep the physical E-stop switch accessible during floor tests.

## MH IR Tray Item-Presence Sensor (GPIO 40)
1. **Voltage check:** Power at 3.3 V and verify `OUT <= 3.3 V` in both states with a multimeter.
2. **Polarity check (`IR_SENSOR_ACTIVE_LEVEL`):** Observe `OUT` voltage and onboard LED with tray empty vs. tray holding the actual food container. Set `0` if active LOW, `1` if active HIGH.
3. **Potentiometer sensitivity:** Adjust the blue trimmer potentiometer so empty tray never triggers while the target food container reliably triggers across slight placement offsets.
4. **Timing placeholders:** `IR_SENSOR_POLL_INTERVAL_MS = 20`, `IR_SENSOR_DEBOUNCE_MS = 50`, `IR_ITEM_PRESENT_CONFIRM_MS = 800`, `IR_ITEM_REMOVED_CONFIRM_MS = 2000`.
