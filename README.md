# Autonomous Indoor Food-Serving Robot

> **2nd Place Winner — Autonomous Systems Expo 2026** (Organised by Team Asterix, PSG Institute of Technology and Applied Research, Coimbatore • 05 Dec 2026)

A smart wheeled robot that carries food trays between tables, steers around people and furniture on its own, knows when food is placed or picked up, and lets anyone control it on wifi

> **Note — Work in Progress:** This project still has many bugs, and I'm actively working on fixing and improving it.

<p align="center">
  <img src="docs_media/robot_front.jpg" alt="Front view of the food-serving robot showing three distance sensors" width="48%" />
  <img src="docs_media/robot_side.jpg" alt="Side view showing the food tray, drive wheel, and caster" width="48%" />
</p>

## Expo Achievement

Secured **2nd Place** in the **Autonomous Systems Expo 2026** at PSG Institute of Technology and Applied Research (Team Asterix), Coimbatore.

<p align="center">
  <img src="docs_media/expo_certificate.jpg" alt="Certificate of Achievement - 2nd Place in the Autonomous Systems Expo 2026" width="75%" />
</p>

---

## What It Can Do

- **Knows When Food Is on the Tray:** An infrared sensor on the tray detects when a cup, plate, or box is placed down or picked up, and plays friendly chimes on its onboard buzzer so staff and guests know what the robot is waiting for.
- **Scans & Learns a Room:** A tiny motor sweeps the front distance sensor left and right like radar to draw a live floor map of walls, pillars, and open walkways.
- **Visual Map Editor:** Draw or erase walls, add tables by dragging them on screen, set the "Home" station, and load rooms you already scanned — all from the browser.
- **Smart Route Planning:** Pick any table (`T1` to `T6` or your own custom tables) and the robot plots a smooth, safe path that stays clear of walls and furniture.
- **Stops for Surprise Obstacles:** If someone steps in front of the robot while it is moving, it stops within `0.30 m`, checks for another way around, and safely re-routes.
- **Auto-Return Home:** Once the customer takes the food off the tray, the robot waits briefly to make sure the tray is really empty, chimes, and drives back to its Home pad automatically.
- **Safety First:** Includes both a big on-screen **Emergency Stop** button and a physical emergency-stop switch that cuts motor power right away, plus automatic stops if a sensor disconnects or Wi-Fi control drops out.

---

## Robot Hardware Gallery

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs_media/robot_top.jpg" alt="Top-down view of the robot tray, sensors, and electronics" width="100%" /><br />
      <strong>Top View:</strong> Food tray with infrared item sensor, main controller board, motor driver, and front sensors
    </td>
    <td align="center" width="50%">
      <img src="docs_media/robot_bottom.jpg" alt="Bottom view showing gear motors, wheel speed sensors, and balance chip" width="100%" /><br />
      <strong>Underneath View:</strong> Dual geared wheel motors, wheel spin counters, caster wheel, and motion balance chip
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs_media/robot_electronics.jpg" alt="Close-up of the ESP32-S3 controller, voltage regulator, and buzzer wiring" width="100%" /><br />
      <strong>Electronics Deck:</strong> ESP32-S3 main brain, motor driver, power regulator, and status lights
    </td>
    <td align="center" width="50%">
      <img src="docs_media/robot_front.jpg" alt="Front ultrasonic sensor fan mounted on servo" width="100%" /><br />
      <strong>Front "Eyes":</strong> Left, center (sweeping), and right ultrasonic distance sensors
    </td>
  </tr>
</table>

### Inside the Robot

| Part | What It Does |
|---|---|
| **Main Brain (`ESP32-S3`)** | Dual-core microcontroller: one core runs the Wi-Fi web dashboard, and the second core handles driving and safety checks 100 times every second. |
| **3 Front Distance Sensors (`HC-SR04`)** | Measure distance to walls, tables, and people using sound echoes; the middle one turns left and right on a small servo motor (`SG90`). |
| **Balance & Turn Sensor (`MPU6050`)** | Tracks turning speed so the robot makes crisp, accurate turns instead of drifting. |
| **Wheel Spin Counters (`LM393`)** | Count wheel rotations on both left and right wheels so the robot can estimate how far it has rolled. |
| **Tray Item Sensor (`MH IR`) + Buzzer** | Checks whether something is sitting on the tray and plays clear audio chimes at loading, arrival, pickup, and obstacles. |
| **Two Battery Rails (Isolated Power)** | A 3-cell battery pack powers the motors separately from the 5 V USB power bank feeding the brain and sensors, with a shared ground and physical Emergency Stop switch. |

---

## Web Control Panel & Simulator Screenshots

When powered on, the robot creates its own local Wi-Fi network (`192.168.4.1`). Open it in any browser — no internet required:

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs_media/web_dashboard.png" alt="Live status dashboard showing system health and tray item indicator" width="100%" /><br />
      <strong>Main Dashboard:</strong> Live robot state, position estimate, tray status badge, buzzer test, and quick shortcuts
    </td>
    <td align="center" width="50%">
      <img src="docs_media/web_robot_demo.png" alt="Robot Demo view with Restaurant Map and cyan A* route to Table T4" width="100%" /><br />
      <strong>Table Delivery View:</strong> Tap any table (`T1`–`T6`) to calculate a smooth obstacle-free route (cyan line) and send the robot
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="docs_media/web_map_editor.png" alt="Visual Map Editor with touch drawing tools, table placement, and flash map loading" width="100%" /><br />
      <strong>Visual Map Editor:</strong> Draw walls, drag/rotate tables, or import a room you scanned in Autonomous Mapping mode
    </td>
    <td align="center" width="50%">
      <img src="docs_media/web_simulator.png" alt="Browser-based robot arena simulator showing live raycasting and occupancy grid" width="100%" /><br />
      <strong>Browser Simulator:</strong> Test room scanning, obstacle avoidance, and tray pickup flows on a computer without the physical robot
    </td>
  </tr>
</table>

---

## Circuit Diagram & Wiring Overview

The robot keeps **motor power** and **brain/sensor power** on two separate battery paths so sudden wheel motor loads never cause the controller to restart. Both share one common ground bus, and every 5 V ultrasonic echo signal steps safely down to 3.3 V through a `1 kΩ / 2 kΩ` resistor divider.

<p align="center">
  <img src="docs_media/circuit_diagram.svg" alt="Animated Circuit Diagram and Isolated Dual-Rail Power Schematic for ESP32-S3-N16R8" width="100%" />
</p>

- **Motor Battery Path:** `3S 18650 Pack + BMS` → `Master Switch + Fuse + Physical E-Stop` → `XL4005 Buck (~7.0–7.5 V)` → `L298N VS (+470 µF cap)` → `2x TT Motors`.
- **Logic & Sensor Path:** `5 V USB Power Bank (≥ 2 A)` feeds the `ESP32-S3`, `SG90` scanner servo (`+470 µF` cap), and `3x HC-SR04` sensors, while the `3.3 V` rail powers the `MPU6050`, `LM393` encoders, and `MH IR` tray sensor. *(Never connect the power bank and a laptop USB cable at the same time.)*

---

## System Design & Data Flow

Inside the ESP32-S3 chip, work is split cleanly across **two processor cores** so browsing the web dashboard on your phone never slows down obstacle detection or wheel balance:

<p align="center">
  <img src="docs_media/system_data_flow.svg" alt="Animated System Design and Dual-Core Data Flow Diagram" width="100%" />
</p>

1. **Phone / Browser → Core 0 (Network & Memory):** Handles Wi-Fi (`192.168.4.1`), REST APIs, WebSocket updates, and flash map files (`/map.bin`, `/demo_map.bin`, `/mapped_nav_map.bin`, `/tables.json`), placing incoming commands into a safe lock-free queue (`g_cmd_queue`).
2. **Sensors & Queue → Core 1 (100 Hz Real-Time Brain):** Runs priority safety checks first (E-Stop, sensor health, Wi-Fi heartbeat, `< 0.30 m` obstacle stop), updates position & the 5 cm floor map, advances the delivery state machine, plans smooth obstacle-free routes, and drives wheels at `50 Hz`.
3. **Core 1 → Actuators & Live View:** Sends `1 kHz` PWM speeds to the wheels, sweeps/parks the front servo, plays buzzer chimes on `GPIO 41`, and streams live pose, map, and logs back to the browser.

---

## Specification PDF
Want an easy, beginner-friendly walkthrough of every feature and term used in this project? Open [`documentation/Food_Serving_Robot_Easy_Guide.pdf`](documentation/Food_Serving_Robot_Easy_Guide.pdf).

---

## Project Folders

- **`firmware/`** — Main ESP32-S3 software (`src/`), core navigation/planning/safety logic (`lib/robot_core/`), hardware drivers, and 63 automated C++ unit tests (`test/`).
- **`web/`** — Built-in web dashboard (`index.html`, `app.js`, `expo_demo.js`, `map_renderer.js`, `joystick.js`, `style.css`) stored right on the chip's flash memory.
- **`arduino_sketch/`** — Ready-to-open Arduino IDE version of the finished firmware (`tools/export_arduino_sketch.py` keeps it synced).
- **`simulation/`** — Standalone browser simulator (`simulation/index.html`) for virtual room scanning and delivery testing.
- **`tools/`** — Automated test scripts, 10-route delivery benchmark (`benchmark_10_trials.js`), session log collector (`log_collector.py`), and log analyzer (`analyze_logs.py`).
- **`documentation/`** — Easy Guide PDF, A3 Expo Poster PDF/PNG, State Machine diagram (`state_machine.md`), Pin Map (`pin_mapping.md`), Power Schematic (`power_architecture.md`), and Testing Reports (`testing_10_trials.md`).

---

## Quick Start

### 1. Try the Simulator in Any Browser (No Hardware Needed)
Serve the folder locally and open `simulation/index.html`:

```bash
python -m http.server 8000
# Open http://localhost:8000/simulation/index.html
```

### 2. Upload Firmware & Web Files to the ESP32-S3 (PlatformIO)
From inside `firmware/`:

```bash
pio run -e esp32s3 -t upload
pio run -e esp32s3 -t uploadfs
```

Once powered on, connect your phone or laptop to the robot's Wi-Fi network and browse to `http://192.168.4.1/`.

### 3. Run the Automated Test Suite (On a Computer)
All core navigation, planning, tray detection, buzzer, and safety systems can be verified directly on a PC without connecting the robot:

```bash
# C++ core, safety supervisor, PID, sensors & smoke tests (63 / 63 passing)
pio test -d firmware -e native

# Web map editor, A* pathfinder & table delivery benchmark (10 / 10 routes passing)
node tools/test_expo_demo.js
node tools/benchmark_10_trials.js

# Python log collector & analyzer tests (2 / 2 passing)
python -m unittest discover -s tools
```

*(Note: Automated checks above verify software logic on the host computer; full 10-run physical floor trials are tracked separately in [`documentation/testing_10_trials.md`](documentation/testing_10_trials.md).)*
