# Drive / Localisation / Autonomous Mapping – Fix Notes (30 Nov 2026)

## 1. Symptoms and root causes found in the code
| Symptom | Root cause | Fix |
|---|---|---|
| PID on = very slow, PID off = fast | (a) speed cap `MAX_SPEED_MPS = 0.30` – open-loop sent ~full PWM (maybe 0.5+ m/s) while PID was held to 0.24–0.30 m/s; (b) speed measured by counting ticks per 20 ms: at 0.24 m/s that is ~0.5 tick/sample (always 0 or 1) so the PID chased noise; (c) PID output was `min_pwm + small trim`, no feed-forward | Feed-forward + PI controller, period-based speed estimate, cap raised to 0.50 (calibrate!), encoder-dead fallback |
| Localisation error after a while (PID off) | Confidence loses 4 %/m since last correction and nothing ever corrects it (`apply_wall_alignment` is never called) -> < 30 % after ~17 m -> `LOCALIZATION_ERROR` locks out ALL driving. Open-loop is simply faster, so it got there sooner. Also: ticks during coast-down after a stop were discarded; gyro bias never re-estimated | 1.2 %/m, lock-out only in autonomous/delivery modes, coast ticks counted, gyro bias ZUPT while stationary |
| Autonomous: stops at an object, no back-up / re-route | `OBSTACLE_DETECTED` global lock-out also fired in SWEEP/TURN (swept centre sensor looks sideways at walls, stale echoes after a turn) and ended the run | Obstacles in autonomous mode are routing events: stop -> back up 12 cm -> turn to open side -> sweep -> re-plan. Geometry-aware threat test (centre sensor ignored when servo is turned) |
| Autonomous: jerks while still | 5 cm waypoints chased one by one + pivot threshold 0.65 rad / min spin 1.05 rad/s -> pivot/forward chatter; tiny 25 cm "frontier" hops with a full stop+sweep each; blacklist only ±1 cell so the same blocked frontier was re-picked; no progress watchdog | Lookahead path following, wider hysteresis, frontier hops >= 0.40 m, blacklist ±4 cells, stuck watchdog, accel limit |

## 2. What changed (files)
- `config.h`: `MAX_SPEED_MPS` 0.50, `PID_KP/KI` 0.5/0.8, `LOC_DIST_PENALTY_PER_M` 1.2
- `lib/robot_core/pid.*`: feed-forward + PI, anti-windup, `meas_ok` fallback
- `src/drivers/encoder_driver.*`: tick-period speed estimate, coast-direction hold (`eff_*_dir`)
- `src/drivers/imu_driver.*`: stationary gyro-bias tracking
- `src/drivers/ultrasonic_driver.*`: `any_forward_threat()`
- `src/core/nav_delivery.cpp`: lookahead following, hysteresis
- `src/core/explorer.cpp`, `lib/robot_core/planner.cpp`: min hop 0.40 m, wider blacklist, larger inflation
- `src/main.cpp`: autonomous phase machine (SWEEP 11 rays/15°, DRIVE, BACKUP, TURN_SEARCH), stuck watchdog, accel limit, localisation gating
- Dashboard defaults: PID on, drive speed up to 0.50, Kp/Ki new defaults

## 3. Calibrate on the robot (needed – these were placeholders)
1. **Top speed:** wheels off the ground, Open-Loop ON, Min PWM 150, drive full forward 5 s on the floor over a taped 2 m line; speed = 2 m / time. Put that value in `MAX_SPEED_MPS` (config.h). Keep it honest: PID feed-forward is scaled by it.
2. **Encoder scale:** push robot exactly 1 m by hand; ticks should be 1 / (pi*0.065/20) ≈ 98. If not, fix `ENCODER_SLOTS_PER_REV` / `WHEEL_DIAMETER_M`.
3. **Min PWM:** lowest value where both wheels start from rest on the floor.
4. Press **Reset Defaults** once in the dashboard (old saved Kp/Ki 1.1/0.6 and open-loop=ON are stored in flash).

## 4. Research notes (why these choices)
- Occupancy grid with inverse sensor model: free cells along the beam, occupied at the echo; frontier exploration (Yamauchi 1997) = drive to the boundary between free and unknown cells.
- Low-resolution encoders: counting pulses in a fixed window gives 0/1 counts at low speed; measuring the time between pulses (period method) gives stable readings there.
- Single HC-SR04 beams are wide (~15–30°) and give specular/multipath errors, so reactive avoidance should use consistent readings and geometry, not one raw echo.

## 5. Known limits / next steps
- No rear sensor: the back-up is short and odometry-limited. A rear bumper switch (`PIN_BUMPER_SWITCH`) would make it safe.
- Pose is dead-reckoned (encoders + gyro). For long runs add wall-alignment correction (`apply_wall_alignment` exists but is not called).
- Not yet tested on hardware – tune `obstacle_dist`, `Min PWM`, Kp/Ki after calibration.

## 6. "Map complete" after a few seconds (1 Dec 2026)
The run ended whenever 3 sweep+turn cycles found no reachable frontier. Hardening added:
- Frontier search retries with smaller clearance (20 cm -> 16 cm -> 12 cm) before giving up.
- After 3 turns with nothing found the robot now makes up to 4 short 35 cm probe hops (with the reactive obstacle layer on) and sweeps again.
- A sweep with **zero** usable echoes no longer says "complete": it stops with "No valid echoes: check CENTER sensor/servo".
- The final message now reports the map: "Auto-map done: N free, M occupied cells". A real complete map has hundreds of free cells; a few dozen means the sensor readings never reached the grid.
