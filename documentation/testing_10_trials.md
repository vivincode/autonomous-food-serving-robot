# 10-Trial Task Testing Report & Pre-Expo Log Sheet

## Part A: Automated Host & Closed-Loop A* Benchmark (`HOST-VERIFIED` — 10 / 10 Passed)

Executed via [`tools/benchmark_10_trials.js`](../tools/benchmark_10_trials.js) against [`web/expo_demo.js`](../web/expo_demo.js) on **2026-12-05**:

- **Total Trials:** `10`
- **Passed:** `10 / 10` (`100%`)
- **Average Planned Path Distance:** `2.16 m`
- **Average A* Planning Latency:** `6988 µs` (`~7.0 ms`)

| Trial | Task / Scenario | Planned Distance | Smooth Waypoints | Compute Time | Result |
|---|---|---|---|---|---|
| 1 | `Home -> T1 Delivery` | `1.47 m` | `3` | `6098 µs` | **PASS** |
| 2 | `Home -> T2 Delivery` | `0.72 m` | `2` | `1775 µs` | **PASS** |
| 3 | `Home -> T3 Delivery` | `2.13 m` | `4` | `8738 µs` | **PASS** |
| 4 | `Home -> T4 Delivery` | `2.30 m` | `6` | `6555 µs` | **PASS** |
| 5 | `Home -> T5 Delivery` | `2.92 m` | `3` | `7750 µs` | **PASS** |
| 6 | `Home -> T6 Delivery` | `3.64 m` | `8` | `12812 µs` | **PASS** |
| 7 | `T3 -> T6 Handoff Route` | `1.62 m` | `3` | `2974 µs` | **PASS** |
| 8 | `Return Home (T6 -> HOME)` | `3.52 m` | `6` | `14035 µs` | **PASS** |
| 9 | `Dynamic Obstacle Replan -> T4` | `2.98 m` | `7` | `9063 µs` | **PASS** |
| 10 | `Mapped Floor Scan -> Table M1` | `0.28 m` | `2` | `84 µs` | **PASS** |

---

## Part B: Full Automated Host Unit Suites (`HOST-VERIFIED`)

| Suite | Command | Result |
|---|---|---|
| C++ Core, Safety, Sensors, PID, Smoke | `pio test -d firmware -e native` | **63 / 63 PASSED** |
| JS Expo Map, Editor, RLE & A* Tests | `node tools/test_expo_demo.js` | **PASSED** |
| Python Log Analyzer & Collector Tests | `python -m unittest discover -s tools` | **2 / 2 PASSED** |
| ESP32-S3 Release Firmware + LittleFS | `pio run -d firmware -e esp32s3` & `-t buildfs` | **COMPILED & FLASHED** |

---

## Part C: Physical Floor Verification Log (Pre-Expo Hardware Trials — Record on Arena Floor)

Before the expo, repeat the physical end-to-end task (`Place Item -> IR Beep -> Deliver to Table -> Customer Pickup -> Auto/Return Home`) 10 times using `tools/log_collector.py` and record measured outcomes below:

| Run # | Target Table | Tray IR Detect (Yes/No) | Obstacle Stop / Replan | Final Stop Error (cm) | Delivery Time (s) | Return Home OK | Notes |
|---|---|---|---|---|---|---|---|
| 1 | `T1` | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 2 | `T2` | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 3 | `T3` | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 4 | `T4` | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 5 | `T5` | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 6 | `T6` | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 7 | `T2` (with obstacle) | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 8 | `T4` (with obstacle) | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 9 | `Mapped M1` | [ ] | [ ] | ____ cm | ____ s | [ ] | |
| 10 | `Mapped M2` | [ ] | [ ] | ____ cm | ____ s | [ ] | |
