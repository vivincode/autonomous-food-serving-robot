# Tray Item-Presence Detection (`MH IR` Sensor)

## 1. Sensor Principle
The MH IR obstacle detection module emits infrared light from an IR LED and detects reflected IR energy on a photodiode paired with an onboard comparator (typically LM393) and threshold potentiometer. When reflected IR exceeds the potentiometer threshold, the digital `OUT` pin switches state.

## 2. Wiring & Electrical Safety (`NEEDS HARDWARE` Verification)
- `VCC` -> Verified 3.3 V logic supply (confirm module operates reliably at 3.3 V).
- `GND` -> Common logic ground.
- `OUT` -> `IR_TRAY_SENSOR_PIN` (`GPIO 40`, **confirmed physically available** on your `ESP-32-S3-N16R8` board).
- **Hard Rule:** Measure `OUT` with a multimeter before connecting to GPIO 40. Never allow > 3.3 V on any ESP32-S3 GPIO.
- Do not assume active polarity (`IR_SENSOR_ACTIVE_LEVEL`); verify `0` vs `1` on hardware.

## 3. Calibration & Optical Limitations
- Tune the onboard potentiometer at the final mounting distance so an empty tray never false-triggers while the food container triggers reliably.
- **Limitations:**
  - **Dark / matte black surfaces** absorb IR and may read as `ITEM_ABSENT`.
  - **Transparent plastic / glass** lets IR pass through without strong reflection.
  - **Glossy / curved containers** can reflect IR away from the receiver at certain angles.
  - **Ambient sunlight / bright halogen light** can saturate the IR photodiode.
  - Mitigation: position the sensor close to a flat container wall/base, shield from direct overhead glare, and use a light matte coaster/label on dark or clear containers if needed.

## 4. Software Filtering & Fault Logic (`firmware/lib/`)
- Non-blocking polling at `IR_SENSOR_POLL_INTERVAL_MS`.
- Raw reading -> polarity-mapped state (`ITEM_PRESENT` / `ITEM_ABSENT`).
- Debounce (`IR_SENSOR_DEBOUNCE_MS`) and separate asymmetric confirmation windows (`IR_ITEM_PRESENT_CONFIRM_MS`, `IR_ITEM_REMOVED_CONFIRM_MS`) reject transient vibrations or glitches.
- Maintains last valid state and detects electrical/instability faults without mistaking a legitimately stationary plate for a stuck sensor.

## 5. Return-Home Workflow & Safety Guards
1. Home start -> `WAITING_FOR_ITEM` -> confirmed placement -> `ITEM_PRESENT` -> `DELIVERY_READY`.
2. Operator selects table -> `NAVIGATING_TO_TABLE` -> arrival -> `ARRIVED_AT_TABLE` (servo parked at 0 deg) -> `WAITING_FOR_ITEM_REMOVAL`.
3. Confirmed empty tray for `IR_ITEM_REMOVED_CONFIRM_MS` -> `ITEM_REMOVED`.
4. If auto-return is explicitly enabled (and no sensor fault) -> plans A* route home -> `RETURNING_HOME` -> `HOME_ARRIVED` -> `WAITING_FOR_ITEM`.
5. **Safeguards:**
   - Never trigger return on brief glitches, before destination arrival, or on a sensor fault.
   - If removed mid-transit, do not silently change destination; log the event and follow `IR_TRANSIT_REMOVAL_POLICY`.
   - `EMERGENCY_STOP`, obstacle stop, comm timeout, and localization failure override all delivery and return states.
