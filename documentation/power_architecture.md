# Power Architecture & Safety Review

## Dual-Rail Isolation
1. **Motor Rail:**
   - `3S 18650 Pack + CA-3S-20A BMS` -> `Master Switch` -> `Fuse` -> `Physical E-Stop` -> `XL4005 Buck Converter (set to ~7.0–7.5 V)` -> `L298N VS`.
   - L298N drops ~2 V, leaving ~5.0–5.5 V for the 3–6 V TT motors. Never apply full 3S voltage directly to the motors.
   - Place `470 uF` across the motor supply and small ceramic capacitors across each motor.
2. **Logic Rail:**
   - `USB Power Bank (>= 2 A)` -> `ESP-32-S3-N16R8`, `SG90 Servo`, `3 x HC-SR04`, `MPU6050`, and `MH IR Tray Sensor` (via verified 3.3 V rail).
   - Place `470 uF` near the SG90 servo and ceramic capacitors across sensor supplies.
3. **MH IR Tray Sensor Power & GPIO Protection:**
   - Verify whether the MH IR module operates reliably from 3.3 V `VCC`.
   - Measure `OUT` with a multimeter in both detected and clear states; **never allow `OUT > 3.3 V`** on ESP32-S3 GPIO 40.

## Grounding & Hard Prohibitions
- Join power bank GND, ESP32 GND, L298N GND, and motor battery negative at a single common ground point.
- **Do not** power the ESP32 from the L298N 5 V regulator output.
- **Do not** power the motors from the USB power bank.
- **Do not** connect the USB power bank and laptop USB to the ESP32-S3 at the same time.
- **Battery safety:** Have a qualified adult or technician verify cell ratings, BMS compatibility, and charger suitability.
