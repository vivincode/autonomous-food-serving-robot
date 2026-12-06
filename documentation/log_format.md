# JSONL Log Format Specification

Every log line is one JSON object (`t` in ms since boot, `seq` monotonic uint32, `lvl` = `INFO` | `WARN` | `ERROR`, `type`, plus type-specific fields). Logging writes to a non-blocking PSRAM ring buffer and never blocks motor control or safety tasks.

## Log Types
- `motor` — left/right target speed, measured speed, PWM, direction, saturation flag
- `enc` — left/right tick counts and rates
- `us` — sensor id, servo angle, distance, status (`ok`, `timeout`, `out_of_range`, `invalid`)
- `ir_tray` — tray item-presence sensor telemetry & transitions:
  - `raw` (`0` | `1`): raw digital reading from `IR_TRAY_SENSOR_PIN`
  - `confirmed` (`ITEM_PRESENT` | `ITEM_ABSENT` | `UNKNOWN`): confirmed item-presence state
  - `prev_state` / `new_state`: previous and new tray/delivery state
  - `debounce` (`idle` | `bouncing` | `rejected` | `confirmed`): debounce status
  - `duration_ms`: detection/stability duration
  - `fault` (`none` | `stuck_high` | `stuck_low` | `unstable` | `disabled`): sensor fault status
- `imu` — raw gyro Z, bias, integrated heading, calibration state
- `pose` — x (m), y (m), heading (rad), localization confidence (0–100)
- `state` — previous state, new state, reason
- `safety` — obstacle stop, comm timeout, E-stop, sensor fault, trigger-to-motors-off latency (ms)
- `nav` — goal, path length, replans, failures
- `sys` — free heap/PSRAM, worst loop times, stack margins, WiFi RSSI, dropped log count, uptime
- `event` — operator `MARK` notes and delivery lifecycle events (`item_placed`, `delivery_started`, `destination_reached`, `waiting_for_removal`, `item_removed`, `auto_return_initiated`, `return_completed`, `sensor_failure`)
