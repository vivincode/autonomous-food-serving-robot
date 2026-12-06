#pragma once
#include <pgmspace.h>

static const char WEB_INDEX_HTML[] PROGMEM = R"WEBASSET(<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Food-Serving Robot Dashboard</title>
  <link rel="stylesheet" href="style.css" />
</head>
<body>
  <header>
    <div>
      <h1>Food-Serving Robot</h1>
      <span class="badge" id="hdr-conn">DISCONNECTED</span>
      <span class="badge" id="hdr-mode">IDLE</span>
      <span class="badge badge-hw" id="hdr-section-badge">DASHBOARD</span>
    </div>
    <div style="display:flex;gap:8px;flex-wrap:wrap;align-items:center;">
      <button id="btn-estop" class="danger">EMERGENCY STOP</button>
    </div>
  </header>

  <nav class="tabs">
    <button class="tab active" data-tab="dashboard">Dashboard</button>
    <button class="tab" data-tab="mapping">Autonomous Mapping</button>
    <button class="tab" data-tab="editor">Map Editor</button>
    <button class="tab" data-tab="demo">Robot Demo</button>
    <button class="tab" data-tab="mappednav">Mapped Table Nav</button>
    <button class="tab" data-tab="manual">Manual Control</button>
    <button class="tab" data-tab="settings">Settings</button>
  </nav>

  <main>
    <!-- 1. DASHBOARD OVERVIEW -->
    <section id="tab-dashboard" class="panel active">
      <div class="grid2">
        <div class="card">
          <h2>System Overview</h2>
          <div class="kv">
            <span>Core State / Nav Phase:</span><strong id="home-core-state">IDLE (<span id="home-nav-state">idle</span>)</strong>
            <span>Control Mode:</span><strong id="dash-ctrl-mode">STOPPED</strong>
            <span>IMU (MPU6050):</span><strong id="dash-imu">--</strong>
            <span>Localization Confidence <span class="tag tag-est">Est</span>:</span><strong id="home-loc-conf">--%</strong>
            <span>Pose (X, Y, H) <span class="tag tag-est">Est</span>:</span><strong id="home-pose">0.00, 0.00, 0.00</strong>
            <span>Autonomous Mapping Status:</span><strong id="dash-auto-state">READY</strong>
            <span>Saved Restaurant Tables:</span><strong id="dash-demo-tables">6 tables</strong>
            <span>Saved Mapped Nav Tables:</span><strong id="dash-mapped-tables">0 tables</strong>
          </div>
          <div class="row">
            <button id="btn-clear-estop">Confirm Clear E-Stop</button>
            <button id="btn-reset-home">Confirm Reset Home</button>
          </div>
        </div>

        <div class="card">
          <h2>Tray Status &amp; Return Home</h2>
          <div class="tray-badge" id="tray-status-badge">WAITING FOR ITEM</div>
          <div class="kv">
            <span>Raw Digital Reading <span class="tag tag-meas">Meas</span>:</span><strong id="tray-raw">--</strong>
            <span>Confirmed Sensor State:</span><strong id="tray-confirmed">UNKNOWN</strong>
            <span>Sensor Status:</span><strong id="tray-sensor-status">OK</strong>
            <span>Delivery State:</span><strong id="tray-delivery-state">WAITING_FOR_ITEM</strong>
            <span>Buzzer (GPIO 41):</span><strong id="tray-buzzer-status">READY</strong>
          </div>
          <div class="row">
            <label><input type="checkbox" id="chk-auto-return" /> Enable Automatic Return-Home</label>
            <button id="btn-dash-test-buzzer">Test Buzzer</button>
          </div>
          <div class="row">
            <button data-nav-shortcut="mapping" class="primary">Open Autonomous Mapping</button>
            <button data-nav-shortcut="editor" class="primary">Open Map Editor</button>
            <button data-nav-shortcut="demo" class="success">Open Robot Demo</button>
            <button data-nav-shortcut="mappednav" class="primary">Open Mapped Table Nav</button>
          </div>
        </div>
      </div>
    </section>

    <!-- 2. AUTONOMOUS MAPPING (INDEPENDENT SENSOR OCCUPANCY MAP — NO DEMO CONTROLS) -->
    <section id="tab-mapping" class="panel">
      <div class="demo-banner editor-active" id="auto-banner">
        <div>
          <strong>AUTONOMOUS MAPPING — SENSOR OCCUPANCY &amp; FRONTIER EXPLORATION</strong>
          <div class="hint" style="margin-top:2px;color:#e2e8f0;">
            Select <strong>Autonomous Mapping</strong> (or press <strong>Start Auto-Map</strong>) to scan with SG90 servo + 3 ultrasonics and autonomously explore unknown frontiers. Does not load or modify Robot Demo map.
          </div>
        </div>
        <span class="badge badge-demo" id="auto-state-badge">READY</span>
      </div>

      <div class="grid2">
        <div class="card">
          <h2>Sensor Occupancy Map</h2>
          <div class="row">
            <label>Map Type:
              <select id="sel-map-type">
                <option value="fixed">Fixed Map (3m × 4m)</option>
                <option value="dynamic">Dynamic Map</option>
              </select>
            </label>
            <label>Mapping Mode:
              <select id="sel-mapping-mode">
                <option value="manual">Manual Mapping</option>
                <option value="autonomous">Autonomous Mapping</option>
              </select>
            </label>
          </div>
          <div class="row">
            <button id="btn-auto-start" class="primary">Start Auto-Map</button>
            <button id="btn-auto-stop" class="warn">Stop Auto-Map</button>
            <button id="btn-auto-complete" class="success">Complete Mapping</button>
            <button id="btn-save-map">Save Sensor Map</button>
            <button id="btn-load-map">Load Sensor Map</button>
            <button id="btn-clear-map" class="danger">Clear Sensor Map</button>
          </div>
          <canvas id="map-canvas" width="460" height="520"></canvas>
          <p class="hint">
            Legend: Dark Slate = UNKNOWN | Blue = FREE | Red = OCCUPIED | Cyan Line = Exploration Path | Yellow X = Frontier | White = Robot Pose
          </p>
        </div>

        <div class="card">
          <h2>Mapping Diagnostics</h2>
          <div class="kv">
            <span>Mapping State:</span><strong id="auto-status">READY</strong>
            <span>Map Update Status:</span><strong id="auto-update-status">Waiting for scan</strong>
            <span>Save Status:</span><strong id="auto-save-status">Not saved yet</strong>
            <span>Frontier Target:</span><strong id="auto-frontier">none</strong>
            <span>Obstacle / Avoid Dir:</span><strong id="auto-obstacle">clear / none</strong>
            <span>Centre Ultrasonic (Servo) <span class="tag tag-meas">Meas</span>:</span><strong id="auto-us-c">--</strong>
            <span>Left Ultrasonic (+60°) <span class="tag tag-meas">Meas</span>:</span><strong id="auto-us-l">--</strong>
            <span>Right Ultrasonic (-60°) <span class="tag tag-meas">Meas</span>:</span><strong id="auto-us-r">--</strong>
            <span>Servo Angle <span class="tag tag-cfg">Cfg</span>:</span><strong id="auto-servo">0° (trim 0°)</strong>
            <span>IMU Heading Estimate <span class="tag tag-est">Est</span>:</span><strong id="auto-imu-est">--</strong>
            <span>Valid / Rejected Rays <span class="tag tag-meas">Meas</span>:</span><strong id="auto-rays">0 / 0 (0 sweeps)</strong>
            <span>Sensor Map Bounds <span class="tag tag-cfg">Cfg</span>:</span><strong id="auto-map-meta">3.00m × 4.00m (5 cm)</strong>
          </div>
          <p class="hint" style="margin-top:12px;">
            In Autonomous Mapping mode, the SG90 servo sweeps -90° to +90°, filters valid ultrasonic rays into the occupancy grid, picks reachable unknown frontiers, drives autonomously while avoiding obstacles, and saves to flash when you press <strong>Complete Mapping</strong>.
          </p>
        </div>
      </div>
    </section>

    <!-- 3. MAP EDITOR (EDITS RESTAURANT DEMO OR AUTONOMOUS MAPPED NAV MAP — MOTORS DISABLED) -->
    <section id="tab-editor" class="panel">
      <div class="demo-banner editor-active">
        <div>
          <strong id="ed-banner-title">MAP EDITOR — EDITING: ROBOT DEMO RESTAURANT MAP</strong>
          <div class="hint" id="ed-banner-sub" style="margin-top:2px;color:#e2e8f0;">
            Motors disabled. Choose whether to edit Robot Demo map or import the Autonomous Mapped flash map for Mapped Table Nav.
          </div>
        </div>
        <div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap;">
          <label style="font-size:0.85rem;">Target:
            <select id="sel-editor-target">
              <option value="demo" selected>Robot Demo (Restaurant Map)</option>
              <option value="mapped">Mapped Table Nav (Autonomous Map)</option>
            </select>
          </label>
          <span class="badge badge-demo" id="ed-state-badge">IDLE — MOTORS DISABLED</span>
        </div>
      </div>

      <div class="grid2">
        <div class="card">
          <h2>Visual Map Canvas (Mouse &amp; Touch)</h2>
          <div class="row" style="margin-top:4px;">
            <button id="btn-ed-load-auto-top" class="primary">Load Saved Autonomous Map</button>
            <span class="hint" id="ed-auto-map-badge" style="margin:0;">Flash /map.bin: Checking...</span>
          </div>
          <div class="row" id="editor-tool-bar">
            <button class="tool-btn active" data-editor-tool="select">Select / Drag</button>
            <button class="tool-btn" data-editor-tool="pan">Pan</button>
            <button class="tool-btn" data-editor-tool="obstacle">Brush (Obstacle)</button>
            <button class="tool-btn" data-editor-tool="eraser">Eraser</button>
            <button class="tool-btn" data-editor-tool="free">Free Space</button>
            <button class="tool-btn" data-editor-tool="wall_line">Straight Wall</button>
            <button class="tool-btn" data-editor-tool="rect_obstacle">Rectangle Obstacle</button>
            <button class="tool-btn" data-editor-tool="table">+ Add Table</button>
          </div>
          <div class="row">
            <label>Brush Size (cells): <input id="inp-brush-size" type="number" min="1" max="10" value="2" style="width:64px;" /></label>
            <span class="hint" id="lbl-brush-cm" style="margin:0;">(10 cm)</span>
            <label>Eraser Sets To:
              <select id="sel-erase-to">
                <option value="free" selected>Free Space</option>
                <option value="unknown">Unknown</option>
              </select>
            </label>
            <label><input type="checkbox" id="chk-editor-grid" checked /> Grid</label>
            <button id="btn-ed-zoom-in">+</button>
            <button id="btn-ed-zoom-out">-</button>
            <button id="btn-ed-zoom-reset">1:1</button>
          </div>
          <canvas id="editor-map-canvas" width="460" height="540"></canvas>
          <p class="hint">
            Legend: Dark Red = Wall | Red = Obstacle | Blue = Free | Slate = Unknown | Rotated Box + Dashed Halo = Table &amp; Clearance | Green Pad = HOME
          </p>
        </div>

        <div>
          <div class="card">
            <h2>Map Dimensions &amp; Resolution Resampling</h2>
            <div class="kv-form">
              <label for="inp-map-w-m">Map Width (m):</label>
              <input id="inp-map-w-m" type="number" min="1.5" max="10" step="0.25" value="3.0" />
              <label for="inp-map-h-m">Map Height (m):</label>
              <input id="inp-map-h-m" type="number" min="1.5" max="10" step="0.25" value="4.0" />
              <label for="inp-map-res-cm">Grid Resolution (cm):</label>
              <input id="inp-map-res-cm" type="number" min="3" max="20" step="1" value="5" />
            </div>
            <div class="row">
              <span class="hint" id="lbl-grid-dims">Grid: 60 cols × 80 rows</span>
              <button id="btn-map-resize" class="primary">Apply &amp; Resample</button>
            </div>
          </div>

          <div class="card">
            <h2 id="obj-prop-header">Table / Object Properties (Click Table or HOME)</h2>
            <div class="kv-form" id="editor-obj-form">
              <label for="obj-id">Table ID:</label>
              <input id="obj-id" type="number" min="1" step="1" />
              <label for="obj-code">Table Code:</label>
              <input id="obj-code" placeholder="T1" />
              <label for="obj-name">Name / Label:</label>
              <input id="obj-name" placeholder="T1 - Window" />
              <label for="obj-x">X (m):</label>
              <input id="obj-x" type="number" step="0.05" />
              <label for="obj-y">Y (m):</label>
              <input id="obj-y" type="number" step="0.05" />
              <label for="obj-w">Width (m):</label>
              <input id="obj-w" type="number" min="0.15" max="1.5" step="0.05" />
              <label for="obj-h">Height (m):</label>
              <input id="obj-h" type="number" min="0.15" max="1.5" step="0.05" />
              <label for="obj-rot-deg">Rotation (deg):</label>
              <input id="obj-rot-deg" type="number" min="-180" max="180" step="5" />
              <label for="obj-clearance">Clearance (m):</label>
              <input id="obj-clearance" type="number" min="0.14" max="0.50" step="0.01" value="0.19" />
              <label for="obj-color">Color:</label>
              <input id="obj-color" type="color" value="#f59e0b" />
            </div>
            <div class="row">
              <button id="btn-obj-apply" class="primary">Apply Properties</button>
              <button id="btn-obj-delete" class="danger">Delete Table</button>
            </div>
            <div id="editor-warning" class="warn-box hidden"></div>
          </div>

          <div class="card">
            <h2>History &amp; Persistent Storage</h2>
            <div class="row">
              <button id="btn-ed-load-auto-saved" class="primary">Add Autonomous Mapped Map (Flash)</button>
              <button id="btn-ed-save-mapped" class="success">Save to Mapped Table Nav</button>
            </div>
            <div class="row">
              <button id="btn-ed-undo">Undo</button>
              <button id="btn-ed-redo">Redo</button>
              <button id="btn-ed-save" class="success">Save Map</button>
              <button id="btn-ed-save-as" class="primary">Save As...</button>
            </div>
            <div class="row">
              <select id="sel-saved-maps" style="min-width:150px;"></select>
              <button id="btn-ed-load-named">Load Map</button>
              <button id="btn-ed-export">Export JSON</button>
              <button id="btn-ed-import">Import JSON</button>
              <input id="file-ed-import" type="file" accept=".json,application/json" class="hidden" />
            </div>
            <div class="row">
              <button id="btn-ed-reset-default" class="warn">Reset Default Restaurant</button>
              <button id="btn-ed-clear-map" class="danger">Clear Map</button>
            </div>
          </div>
        </div>
      </div>
    </section>

    <!-- 4. ROBOT DEMO (INDEPENDENT SAVED RESTAURANT MAP + PHYSICAL DELIVERY) -->
    <section id="tab-demo" class="panel">
      <div class="demo-banner" id="demo-banner">
        <div>
          <strong>ROBOT DEMO — PHYSICAL DELIVERY</strong>
          <div class="hint" style="margin-top:2px;color:#e2e8f0;">
            Uses saved Robot Demo restaurant map with A* pathfinding, PID/motor speed control, and ultrasonic obstacle detection. Switching away from this tab stops motors.
          </div>
        </div>
        <span class="badge badge-hw" id="demo-state-badge">IDLE</span>
      </div>

      <div class="grid2">
        <div class="card">
          <h2>Restaurant Map (Click Table to Deliver)</h2>
          <div class="row">
            <button id="btn-demo-load" class="primary">Reload Restaurant Map</button>
            <button id="btn-demo-find" class="primary" disabled>Find Path</button>
            <button id="btn-demo-start" class="success" disabled>Start Delivery</button>
            <button id="btn-demo-stop" class="danger">Stop Robot</button>
            <button id="btn-demo-home" class="primary">Return Home</button>
            <button id="btn-demo-reset" class="warn">Reset Pose</button>
          </div>
          <div class="row" style="margin-top:6px;">
            <label><input type="checkbox" id="chk-demo-require-ir" /> Require Tray Item (IR) to Start</label>
            <span class="badge" id="demo-tray-pill">TRAY: UNKNOWN</span>
          </div>
          <div class="table-grid" id="demo-table-grid"></div>
          <canvas id="demo-map-canvas" width="460" height="540"></canvas>
          <p class="hint">
            Legend: Cyan Line = A* Path | Green Circle = START | Yellow Ring = Target Table | Green Pad = HOME | White Dot = Robot Estimate
          </p>
        </div>

        <div>
          <div class="card">
            <h2>Starting Pose Calibration &amp; Speed</h2>
            <div class="kv-form">
              <label for="inp-start-x">Start X (m):</label>
              <input id="inp-start-x" type="number" step="0.05" value="0.00" />
              <label for="inp-start-y">Start Y (m):</label>
              <input id="inp-start-y" type="number" step="0.05" value="-1.45" />
              <label for="inp-start-deg">Heading (deg, 90=+Y):</label>
              <input id="inp-start-deg" type="number" step="5" value="90" />
              <label for="sel-expo-speed">Speed Limit <span class="tag tag-cfg">Cfg</span>:</label>
              <select id="sel-expo-speed">
                <option value="0.08">0.08 m/s (Conservative)</option>
                <option value="0.10" selected>0.10 m/s (Demo Default)</option>
                <option value="0.12">0.12 m/s (Moderate)</option>
                <option value="0.15">0.15 m/s (Fast)</option>
              </select>
            </div>
            <div class="row">
              <button id="btn-pick-start-pose">Click Map to Set Start</button>
              <button id="btn-pose-home">Set Pose = HOME</button>
              <button id="btn-apply-start-pose" class="primary">Apply Pose to Robot</button>
            </div>
          </div>

          <div class="card">
            <h2>Robot Demo Diagnostics</h2>
            <div class="tray-badge" id="demo-status-banner">IDLE — Select a Table</div>
            <div class="kv">
              <span>Demo State / Control Mode <span class="tag tag-cfg">Cfg</span>:</span><strong id="demo-mode-ctrl">IDLE / STOPPED</strong>
              <span>Target Table:</span><strong id="demo-dest">None</strong>
              <span>Path Status / Distance:</span><strong id="demo-path-status">Not planned (0.00 m)</strong>
              <span>Heading Estimate <span class="tag tag-est">Est</span>:</span><strong id="demo-est-h">--</strong>
              <span>Target Heading <span class="tag tag-cfg">Cfg</span>:</span><strong id="demo-tgt-h">--</strong>
              <span>Heading Error <span class="tag tag-est">Est</span>:</span><strong id="demo-h-err">--</strong>
              <span>Gyroscope Z Rate <span class="tag tag-meas">Meas</span>:</span><strong id="demo-gyro-z">--</strong>
              <span>IMU dt / Bias <span class="tag tag-meas">Meas</span>:</span><strong id="demo-imu-meta">--</strong>
              <span>Motor PWM (L / R) <span class="tag tag-cfg">Cfg</span>:</span><strong id="demo-pwm">--</strong>
              <span>Encoders L / R (No dir!) <span class="tag tag-meas">Meas</span>:</span><strong id="demo-enc">--</strong>
              <span>Ultrasonic L / C / R <span class="tag tag-meas">Meas</span>:</span><strong id="demo-us">--</strong>
              <span>Robot Position (X, Y) <span class="tag tag-est">Est</span>:</span><strong id="demo-xy">--</strong>
              <span>Delivery Progress:</span><strong id="demo-progress-text">0%</strong>
            </div>
            <div class="progress-wrap"><div class="progress-fill" id="demo-progress-bar"></div></div>
            <canvas id="demo-gyro-chart" width="440" height="145"></canvas>
            <p class="hint">Chart: Cyan = Heading Error (deg) | Amber = Gyro Z Rate (deg/s) | Dashed Gray = 0°</p>
          </div>
        </div>
      </div>
    </section>

    <!-- 5. MAPPED TABLE NAV (EDITED AUTONOMOUS MAP + PHYSICAL TABLE DELIVERY) -->
    <section id="tab-mappednav" class="panel">
      <div class="demo-banner" id="mappednav-banner">
        <div>
          <strong>MAPPED TABLE NAV — AUTONOMOUS MAPPED FLOOR DELIVERY</strong>
          <div class="hint" style="margin-top:2px;color:#e2e8f0;">
            Navigates using the edited Autonomous Mapping floor map (saved separately from Robot Demo). Load &amp; edit walls/tables in Map Editor first.
          </div>
        </div>
        <span class="badge badge-hw" id="mappednav-state-badge">IDLE</span>
      </div>

      <div class="grid2">
        <div class="card">
          <h2>Edited Autonomous Map (Click Table to Deliver)</h2>
          <div class="row">
            <button id="btn-mnav-load-editor" class="primary">Load Map from Map Editor</button>
            <button id="btn-mnav-load">Reload Saved Map (Flash)</button>
            <button id="btn-mnav-find" class="primary" disabled>Find Path</button>
            <button id="btn-mnav-start" class="success" disabled>Start Delivery</button>
            <button id="btn-mnav-stop" class="danger">Stop Robot</button>
            <button id="btn-mnav-home" class="primary">Return Home</button>
            <button id="btn-mnav-reset" class="warn">Reset Pose</button>
          </div>
          <div class="row" style="margin-top:6px;">
            <label><input type="checkbox" id="chk-mnav-require-ir" /> Require Tray Item (IR) to Start</label>
            <span class="badge" id="mnav-tray-pill">TRAY: UNKNOWN</span>
          </div>
          <div class="table-grid" id="mappednav-table-grid"></div>
          <canvas id="mappednav-map-canvas" width="460" height="540"></canvas>
          <p class="hint">
            Legend: Cyan Line = A* Path | Green Circle = START | Yellow Ring = Target Table | Green Pad = HOME | White Dot = Robot Estimate
          </p>
        </div>

        <div>
          <div class="card">
            <h2>Starting Pose Calibration &amp; Speed</h2>
            <div class="kv-form">
              <label for="inp-mnav-start-x">Start X (m):</label>
              <input id="inp-mnav-start-x" type="number" step="0.05" value="0.00" />
              <label for="inp-mnav-start-y">Start Y (m):</label>
              <input id="inp-mnav-start-y" type="number" step="0.05" value="0.00" />
              <label for="inp-mnav-start-deg">Heading (deg, 90=+Y):</label>
              <input id="inp-mnav-start-deg" type="number" step="5" value="90" />
              <label for="sel-mnav-speed">Speed Limit <span class="tag tag-cfg">Cfg</span>:</label>
              <select id="sel-mnav-speed">
                <option value="0.08">0.08 m/s (Conservative)</option>
                <option value="0.10" selected>0.10 m/s (Nav Default)</option>
                <option value="0.12">0.12 m/s (Moderate)</option>
                <option value="0.15">0.15 m/s (Fast)</option>
              </select>
            </div>
            <div class="row">
              <button id="btn-mnav-pick-start">Click Map to Set Start</button>
              <button id="btn-mnav-pose-home">Set Pose = HOME</button>
              <button id="btn-mnav-apply-pose" class="primary">Apply Pose to Robot</button>
            </div>
          </div>

          <div class="card">
            <h2>Mapped Navigation Diagnostics</h2>
            <div class="tray-badge" id="mappednav-status-banner">IDLE — Select a Table</div>
            <div class="kv">
              <span>Nav State / Control Mode <span class="tag tag-cfg">Cfg</span>:</span><strong id="mappednav-mode-ctrl">IDLE / STOPPED</strong>
              <span>Target Table:</span><strong id="mappednav-dest">None</strong>
              <span>Path Status / Distance:</span><strong id="mappednav-path-status">Not planned (0.00 m)</strong>
              <span>Heading Estimate <span class="tag tag-est">Est</span>:</span><strong id="mappednav-est-h">--</strong>
              <span>Target Heading <span class="tag tag-cfg">Cfg</span>:</span><strong id="mappednav-tgt-h">--</strong>
              <span>Heading Error <span class="tag tag-est">Est</span>:</span><strong id="mappednav-h-err">--</strong>
              <span>Gyroscope Z Rate <span class="tag tag-meas">Meas</span>:</span><strong id="mappednav-gyro-z">--</strong>
              <span>IMU dt / Bias <span class="tag tag-meas">Meas</span>:</span><strong id="mappednav-imu-meta">--</strong>
              <span>Motor PWM (L / R) <span class="tag tag-cfg">Cfg</span>:</span><strong id="mappednav-pwm">--</strong>
              <span>Encoders L / R (No dir!) <span class="tag tag-meas">Meas</span>:</span><strong id="mappednav-enc">--</strong>
              <span>Ultrasonic L / C / R <span class="tag tag-meas">Meas</span>:</span><strong id="mappednav-us">--</strong>
              <span>Robot Position (X, Y) <span class="tag tag-est">Est</span>:</span><strong id="mappednav-xy">--</strong>
              <span>Delivery Progress:</span><strong id="mappednav-progress-text">0%</strong>
            </div>
            <div class="progress-wrap"><div class="progress-fill" id="mappednav-progress-bar"></div></div>
            <canvas id="mappednav-gyro-chart" width="440" height="145"></canvas>
            <p class="hint">Chart: Cyan = Heading Error (deg) | Amber = Gyro Z Rate (deg/s) | Dashed Gray = 0°</p>
          </div>
        </div>
      </div>
    </section>

    <!-- 6. MANUAL CONTROL (ISOLATED FROM AUTO MAPPING & MAP EDITOR) -->
    <section id="tab-manual" class="panel">
      <div class="card">
        <h2>Manual Control (Touch / Mouse Joystick &amp; Trim)</h2>
        <div class="kv">
          <span>State / Safety:</span><strong id="drv-core-state">IDLE (ok)</strong>
          <span>IMU (MPU6050) <span class="tag tag-meas">Meas</span>:</span><strong id="drv-imu">--</strong>
          <span>Localization Conf <span class="tag tag-est">Est</span>:</span><strong id="drv-loc-conf">--%</strong>
          <span>Motor Output (L / R) <span class="tag tag-cfg">Cfg</span>:</span><strong id="drv-pwm">L: 0 (0) | R: 0 (0)</strong>
          <span>Encoders (L / R ticks) <span class="tag tag-meas">Meas</span>:</span><strong id="drv-enc">0 / 0</strong>
          <span>Ultrasonic (L / C / R) <span class="tag tag-meas">Meas</span>:</span><strong id="drv-us">-- / -- / -- m</strong>
          <span>Servo Center Trim <span class="tag tag-cfg">Cfg</span>:</span><strong id="drv-servo-trim">0°</strong>
        </div>
        <canvas id="joystick-canvas" width="220" height="220"></canvas>
        <div class="row">
          <button data-btn-drive="0.22,0">Forward</button>
          <button data-btn-drive="0,1.2">Turn Left</button>
          <button id="btn-drive-stop" class="warn">STOP</button>
          <button data-btn-drive="0,-1.2">Turn Right</button>
          <button data-btn-drive="-0.22,0">Reverse</button>
          <button id="btn-scan-now">Stationary Single Scan</button>
          <button id="btn-return-home">Manual Return Home</button>
        </div>
        <div class="row">
          <span>Align Servo Forward:</span>
          <button data-servo-trim="-90">-90°</button>
          <button data-servo-trim="-15" data-servo-delta="1">-15°</button>
          <button data-servo-trim="-5" data-servo-delta="1">-5°</button>
          <button data-servo-trim="0">0°</button>
          <button data-servo-trim="5" data-servo-delta="1">+5°</button>
          <button data-servo-trim="15" data-servo-delta="1">+15°</button>
          <button data-servo-trim="90">+90°</button>
        </div>
      </div>
    </section>

    <!-- 6. SETTINGS, HARDWARE BENCH TEST & LIVE LOGS -->
    <section id="tab-settings" class="panel">
      <div class="grid2">
        <div class="card">
          <h2>1. Hardware Calibration &amp; Component Check</h2>
          <div class="kv">
            <span>IMU (MPU6050) <span class="tag tag-meas">Meas</span>:</span><strong id="tune-imu">--</strong>
            <span>Encoders (L / R) <span class="tag tag-meas">Meas</span>:</span><strong id="tune-enc">0 / 0</strong>
            <span>Ultrasonic (L / C / R) <span class="tag tag-meas">Meas</span>:</span><strong id="tune-us">--</strong>
            <span>Servo (Angle / Trim):</span><strong id="tune-servo">0° / 0°</strong>
            <span>Tray IR (GPIO 40) <span class="tag tag-meas">Meas</span>:</span><strong id="tune-tray">--</strong>
            <span>Buzzer (GPIO 41) <span class="tag tag-cfg">Cfg</span>:</span><strong id="tune-buzzer">--</strong>
            <span>Last Sensor OK / Timeouts:</span><strong id="diag-sensor-health">-- ms / 0</strong>
            <span>Nav Failures / Last Cmd:</span><strong id="diag-nav-failures">0 / --</strong>
          </div>
          <div class="row">
            <button id="btn-tune-recal-imu" class="primary">Calibrate IMU Bias (Stationary)</button>
            <button id="btn-tune-reset-enc">Reset Encoders (0/0)</button>
            <button id="btn-tune-test-buzzer">Test Buzzer</button>
          </div>
          <div class="row">
            <label>Servo Test (<span id="lbl-test-servo">0</span>°):
              <input id="rng-test-servo" type="range" min="-90" max="90" step="5" value="0" />
            </label>
            <button id="btn-test-servo-go">Move Servo</button>
            <button id="btn-test-servo-zero">Center (0°)</button>
          </div>
        </div>

        <div class="card">
          <h2>2. Direct Motor Bench Test (Wheels Raised)</h2>
          <p class="hint">Verify left/right polarity and direction on a stand before floor movement.</p>
          <div class="row">
            <label>Test PWM (<span id="lbl-test-pwm">160</span>):
              <input id="rng-test-pwm" type="range" min="80" max="255" step="5" value="160" />
            </label>
            <label>Pulse ms:
              <select id="sel-test-ms">
                <option value="500">500 ms</option>
                <option value="1500" selected>1500 ms</option>
                <option value="3000">3000 ms</option>
              </select>
            </label>
          </div>
          <div class="row">
            <button data-test-motor="L,1">Left Fwd</button>
            <button data-test-motor="L,-1">Left Rev</button>
            <button data-test-motor="R,1">Right Fwd</button>
            <button data-test-motor="R,-1">Right Rev</button>
          </div>
          <div class="row">
            <button data-test-motor="B,1">Both Fwd</button>
            <button data-test-motor="B,-1">Both Rev</button>
            <button id="btn-test-motor-stop" class="danger">STOP MOTORS</button>
          </div>
        </div>
      </div>

      <div class="card">
        <h2>3. Drive Control &amp; Hardware Configuration</h2>
        <div class="kv">
          <label for="tun-min-pwm">Min Drive PWM (70–220):</label>
          <input id="tun-min-pwm" type="number" min="70" max="220" step="5" value="150" />

          <label for="tun-gyro-gain">Gyro Straight Assist Gain (0.0–4.0):</label>
          <input id="tun-gyro-gain" type="number" min="0.0" max="4.0" step="0.1" value="1.50" />

          <label for="tun-obs-dist">Obstacle Stop Distance (m):</label>
          <input id="tun-obs-dist" type="number" min="0.12" max="0.80" step="0.02" value="0.30" />

          <label for="tun-drv-spd">Manual Drive Speed (m/s):</label>
          <input id="tun-drv-spd" type="number" min="0.08" max="0.50" step="0.01" value="0.25" />

          <label for="tun-mot-bal">Motor Balance % (- slows R / + slows L):</label>
          <input id="tun-mot-bal" type="number" min="-35" max="35" step="1" value="0" />

          <label for="tun-imu-sign">IMU Gyro Z Sign:</label>
          <select id="tun-imu-sign">
            <option value="1">+1 (Normal: CCW = +)</option>
            <option value="-1">-1 (Inverted: Upside-down)</option>
          </select>

          <label for="tun-l-sign">Left Motor Polarity:</label>
          <select id="tun-l-sign">
            <option value="1">+1 (Normal)</option>
            <option value="-1">-1 (Inverted)</option>
          </select>

          <label for="tun-r-sign">Right Motor Polarity:</label>
          <select id="tun-r-sign">
            <option value="1">+1 (Normal)</option>
            <option value="-1">-1 (Inverted)</option>
          </select>

          <label for="tun-ir-lvl">Tray IR Active Level:</label>
          <select id="tun-ir-lvl">
            <option value="0">0 (Active LOW)</option>
            <option value="1">1 (Active HIGH)</option>
          </select>

          <label for="tun-kp">PID Kp (0.1–4.0):</label>
          <input id="tun-kp" type="number" min="0.1" max="4.0" step="0.05" value="1.10" />

          <label for="tun-ki">PID Ki (0.0–3.0):</label>
          <input id="tun-ki" type="number" min="0.0" max="3.0" step="0.05" value="1.80" />

          <label for="tun-map-spd">Legacy Map Speed (m/s):</label>
          <input id="tun-map-spd" type="number" min="0.08" max="0.28" step="0.01" value="0.22" />

          <label for="tun-drift-pen">Localization Drift Penalty (0=off):</label>
          <input id="tun-drift-pen" type="number" min="0" max="50" step="1" value="0" />

          <label for="tun-open-loop">Open-Loop Drive (Bypass PID):</label>
          <input id="tun-open-loop" type="checkbox" />

          <label for="tun-buz-en">Buzzer Alerts Enabled (GPIO 41):</label>
          <input id="tun-buz-en" type="checkbox" checked />

          <label for="tun-buz-tone">Buzzer Module Type:</label>
          <select id="tun-buz-tone">
            <option value="0" selected>Active Buzzer (HIGH DC)</option>
            <option value="1">Passive Piezo (2.4 kHz Tone)</option>
          </select>
        </div>
        <div class="row">
          <button id="btn-tun-apply" class="primary">Apply Live</button>
          <button id="btn-tun-save" class="success">Save to Flash</button>
          <button id="btn-tun-reset" class="warn">Reset Defaults</button>
        </div>
      </div>

      <div class="card">
        <h2>4. Live Logs &amp; Telemetry Markers</h2>
        <div class="row">
          <label>Log Profile:
            <select id="sel-log-profile">
              <option value="off">off</option>
              <option value="events">events</option>
              <option value="normal" selected>normal</option>
              <option value="verbose">verbose</option>
            </select>
          </label>
          <input id="inp-session-name" value="expo_run" placeholder="Session name" />
          <button id="btn-set-session">Set Session</button>
          <input id="inp-mark-note" placeholder="MARK note (e.g. obstacle test)" />
          <button id="btn-mark">MARK</button>
        </div>
        <pre id="diag-log"></pre>
      </div>
    </section>
  </main>

  <script src="map_renderer.js"></script>
  <script src="joystick.js"></script>
  <script src="expo_demo.js"></script>
  <script src="app.js"></script>
</body>
</html>
)WEBASSET";

static const char WEB_STYLE_CSS[] PROGMEM = R"WEBASSET(* { box-sizing: border-box; font-family: system-ui, -apple-system, sans-serif; }
body { margin: 0; background: #10151f; color: #edf2f7; }
header { display: flex; justify-content: space-between; align-items: center; padding: 12px 16px; background: #1a2232; border-bottom: 1px solid #2c384f; flex-wrap: wrap; gap: 8px; }
h1 { margin: 0 10px 0 0; font-size: 1.15rem; display: inline-block; }
.badge { padding: 3px 9px; border-radius: 999px; font-size: 0.78rem; background: #2b384e; font-weight: 600; }
.tabs { display: flex; gap: 4px; padding: 8px 16px; background: #151c29; overflow-x: auto; }
.tab { background: #222d42; color: #cbd5e1; border: none; padding: 8px 12px; border-radius: 6px; cursor: pointer; }
.tab.active { background: #2563eb; color: #fff; }
main { padding: 16px; }
.panel { display: none; }
.panel.active { display: block; }
.grid2 { display: grid; grid-template-columns: repeat(auto-fit, minmax(280px, 1fr)); gap: 14px; }
.card { background: #1a2232; border: 1px solid #2c384f; border-radius: 8px; padding: 14px; margin-bottom: 14px; }
.tray-badge { font-size: 1.1rem; font-weight: 700; padding: 8px 12px; border-radius: 6px; background: #1e3a5f; text-align: center; margin-bottom: 10px; }
.kv { display: grid; grid-template-columns: 1fr auto; gap: 6px 12px; font-size: 0.9rem; }
.row { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; margin-top: 10px; }
button, select, input { background: #26334a; color: #f8fafc; border: 1px solid #3c4f70; border-radius: 5px; padding: 7px 10px; font-size: 0.88rem; }
button { cursor: pointer; }
button.warn { background: #92400e; border-color: #d97706; }
button.danger { background: #991b1b; border-color: #ef4444; font-weight: 700; }
button.primary { background: #1d4ed8; border-color: #3b82f6; font-weight: 600; }
button.success { background: #15803d; border-color: #22c55e; font-weight: 600; }
button:disabled { opacity: 0.45; cursor: not-allowed; }
.badge-demo { background: #7c3aed; color: #fff; border: 1px solid #a78bfa; }
.badge-hw { background: #0f766e; color: #fff; border: 1px solid #2dd4bf; }
.badge-warn { background: #92400e; color: #fef08a; border: 1px solid #f59e0b; }
.badge-err { background: #991b1b; color: #fecaca; border: 1px solid #ef4444; }
.demo-banner { background: linear-gradient(90deg, #134e4a, #1e293b); border: 1px solid #14b8a6; border-radius: 8px; padding: 10px 14px; margin-bottom: 14px; display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 8px; }
.demo-banner.editor-active { background: linear-gradient(90deg, #4c1d95, #1e293b); border-color: #a78bfa; }
.table-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(78px, 1fr)); gap: 8px; margin-top: 8px; }
.table-btn { padding: 8px 6px; font-weight: 600; text-align: center; }
.table-btn.selected { background: #b45309; border-color: #facc15; color: #fef08a; box-shadow: 0 0 0 2px #facc1555; }
.tool-btn.active { background: #2563eb; border-color: #60a5fa; color: #fff; box-shadow: 0 0 0 2px #3b82f655; }
.kv-form { display: grid; grid-template-columns: 1fr 1fr; gap: 6px 10px; align-items: center; margin-top: 8px; }
.kv-form label { font-size: 0.82rem; color: #cbd5e1; }
.kv-form input, .kv-form select { width: 100%; }
.hidden { display: none !important; }
.tag { display: inline-block; font-size: 0.68rem; font-weight: 700; padding: 1px 6px; border-radius: 4px; margin-left: 4px; vertical-align: middle; }
.tag-meas { background: #0f766e; color: #ccfbf1; }
.tag-est { background: #1d4ed8; color: #dbeafe; }
.tag-cfg { background: #6d28d9; color: #ede9fe; }
.tag-unavail { background: #475569; color: #e2e8f0; }
.warn-box { margin-top: 8px; padding: 8px 10px; border-radius: 6px; background: #78350f; border: 1px solid #f59e0b; color: #fef3c7; font-size: 0.82rem; }
.progress-wrap { width: 100%; height: 14px; background: #0f172a; border: 1px solid #334155; border-radius: 999px; overflow: hidden; margin-top: 8px; }
.progress-fill { height: 100%; width: 0%; background: linear-gradient(90deg, #06b6d4, #22c55e); transition: width 0.12s linear; }
.hint { font-size: 0.8rem; color: #94a3b8; margin: 6px 0 0; }
canvas { background: #0a0e16; border: 1px solid #33415c; border-radius: 6px; margin-top: 10px; max-width: 100%; height: auto; }
#editor-map-canvas, #demo-map-canvas, #mappednav-map-canvas { cursor: crosshair; touch-action: none; user-select: none; }
#joystick-canvas { touch-action: none; user-select: none; }
pre#diag-log { background: #0a0d14; padding: 10px; border-radius: 6px; max-height: 220px; overflow-y: auto; font-size: 0.8rem; }
)WEBASSET";

static const char WEB_APP_JS[] PROGMEM = R"WEBASSET((() => {
  'use strict';

  const wsUrl = `ws://${window.location.host}/ws`;
  const E = window.ExpoDemo;
  let ws = null;
  let sse = null;
  let wsConnected = false;
  let heartbeatTimer = null;
  let currentTab = 'dashboard';
  let currentDriveSpeed = 0.24;
  let joystick = null;
  let latestStatus = null;
  let lastKnownMapType = 'fixed';
  let lastKnownMode = 'manual';
  const dirtyTuningIds = new Set();

  const TAB_TO_UI_MODE = {
    dashboard: 'DASHBOARD',
    mapping: 'AUTO_MAPPING',
    editor: 'MAP_EDITOR',
    demo: 'ROBOT_DEMO',
    mappednav: 'MAPPED_NAV',
    manual: 'MANUAL',
    settings: 'SETTINGS',
  };

  const LOCKED_MOTOR_CMDS = new Set([
    'drive', 'goto', 'return_home', 'test_motors',
  ]);

  function isMotorLockedSection() {
    return currentTab === 'mapping' || currentTab === 'editor';
  }

  function sendCmd(obj) {
    if (isMotorLockedSection() && LOCKED_MOTOR_CMDS.has(obj.cmd)) {
      showToast(`BLOCKED: "${obj.cmd}" is disabled in ${TAB_TO_UI_MODE[currentTab]} mode`, false);
      return false;
    }
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(obj));
      return true;
    }
    showToast(`NOT CONNECTED — command "${obj.cmd}" dropped`);
    return false;
  }

  function appendDiag(msg) {
    const el = document.getElementById('diag-log');
    if (el) el.textContent = `${msg}\n${el.textContent}`.slice(0, 4500);
  }

  let toastTimer = null;
  function showToast(msg, ok = false) {
    let el = document.getElementById('toast-popup');
    if (!el) {
      el = document.createElement('div');
      el.id = 'toast-popup';
      el.style.cssText = 'position:fixed;bottom:16px;left:50%;transform:translateX(-50%);' +
        'color:#fff;padding:10px 20px;border-radius:8px;font-weight:bold;' +
        'z-index:9999;max-width:90vw;text-align:center;box-shadow:0 4px 12px #0007;';
      document.body.appendChild(el);
    }
    el.style.background = ok ? '#15803d' : '#b91c1c';
    el.textContent = msg;
    el.style.display = 'block';
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { el.style.display = 'none'; }, 3400);
    appendDiag(`[TOAST] ${msg}`);
  }

  function playCompletionChime() {
    try {
      const AudioCtx = window.AudioContext || window.webkitAudioContext;
      if (!AudioCtx) return;
      const ctx = new AudioCtx();
      const now = ctx.currentTime;
      [587.33, 880].forEach((freq, idx) => {
        const osc = ctx.createOscillator();
        const gain = ctx.createGain();
        osc.type = 'sine';
        osc.frequency.value = freq;
        gain.gain.setValueAtTime(0.08, now + idx * 0.14);
        gain.gain.exponentialRampToValueAtTime(0.001, now + idx * 0.14 + 0.28);
        osc.connect(gain);
        gain.connect(ctx.destination);
        osc.start(now + idx * 0.14);
        osc.stop(now + idx * 0.14 + 0.3);
      });
    } catch (_e) { /* Ignore audio policy restrictions */ }
  }

  function fmtUs(m, st) {
    if (!wsConnected) return '-- (offline)';
    const d = (typeof m === 'number' && m >= 0) ? `${m.toFixed(2)} m` : '--';
    return st ? `${d} (${st})` : d;
  }

  function setText(id, txt) {
    const el = document.getElementById(id);
    if (el) el.textContent = txt;
  }

  // Independent Map Renderers:
  // 1) autoRenderer      -> ONLY Autonomous Mapping real sensor occupancy grid
  // 2) editorRenderer    -> Map Editor active target ('demo' or 'mapped')
  // 3) demoRenderer      -> ONLY Robot Demo saved Restaurant Map + A* + robot pose
  // 4) mappedNavRenderer -> ONLY Mapped Table Nav edited Autonomous Map + A* + robot pose
  const autoCanvas = document.getElementById('map-canvas');
  const autoRenderer = autoCanvas ? new window.MapRenderer(autoCanvas) : null;
  const editorCanvas = document.getElementById('editor-map-canvas');
  const editorRenderer = editorCanvas ? new window.MapRenderer(editorCanvas) : null;
  const demoCanvas = document.getElementById('demo-map-canvas');
  const demoRenderer = demoCanvas ? new window.MapRenderer(demoCanvas) : null;
  const mappedNavCanvas = document.getElementById('mappednav-map-canvas');
  const mappedNavRenderer = mappedNavCanvas ? new window.MapRenderer(mappedNavCanvas) : null;

  const demoWorkspace = E ? new E.MapWorkspace({
    target: 'demo',
    storageKey: 'expo_restaurant_map_v2',
    namedMapsKey: 'expo_saved_maps_v2',
    defaultName: 'Expo Bistro Floor Map',
  }) : null;
  const mappedWorkspace = E ? new E.MapWorkspace({
    target: 'mapped',
    storageKey: 'mapped_nav_map_v1',
    namedMapsKey: 'mapped_saved_maps_v1',
    defaultName: 'Autonomous Mapped Map',
  }) : null;

  let editorTarget = 'demo'; // 'demo' | 'mapped'
  let activeTool = 'select';
  let gyroHistory = [];
  let lastNavCoreState = '';
  let asyncTabGen = 0; // Guard against stale async fetch callbacks mutating wrong tab

  function createNavViewConfig(target, cfg) {
    return {
      target,
      scope: target,
      tab: cfg.tab,
      workspace: cfg.workspace,
      renderer: cfg.renderer,
      mapCanvas: cfg.mapCanvas,
      chartCanvas: document.getElementById(cfg.ids.chart),
      selectedTableId: null,
      previewPath: null,
      pickingStartPose: false,
      mapDirtyForEsp32: false,
      esp32TableIds: null,
      defaultStartY: cfg.defaultStartY,
      defaultBannerText: cfg.defaultBannerText,
      ids: cfg.ids,
    };
  }

  const navViews = {
    demo: createNavViewConfig('demo', {
      tab: 'demo',
      workspace: demoWorkspace,
      renderer: demoRenderer,
      mapCanvas: demoCanvas,
      defaultStartY: -1.45,
      defaultBannerText: 'READY — Select Table or Calibrate Start Pose',
      ids: {
        badge: 'demo-state-badge',
        tableGrid: 'demo-table-grid',
        dashCount: 'dash-demo-tables',
        btnLoad: 'btn-demo-load',
        btnFind: 'btn-demo-find',
        btnStart: 'btn-demo-start',
        btnStop: 'btn-demo-stop',
        btnHome: 'btn-demo-home',
        btnReset: 'btn-demo-reset',
        inpStartX: 'inp-start-x',
        inpStartY: 'inp-start-y',
        inpStartDeg: 'inp-start-deg',
        selSpeed: 'sel-expo-speed',
        btnPickStart: 'btn-pick-start-pose',
        btnPoseHome: 'btn-pose-home',
        btnApplyPose: 'btn-apply-start-pose',
        banner: 'demo-status-banner',
        modeCtrl: 'demo-mode-ctrl',
        dest: 'demo-dest',
        pathStatus: 'demo-path-status',
        estH: 'demo-est-h',
        tgtH: 'demo-tgt-h',
        hErr: 'demo-h-err',
        gyroZ: 'demo-gyro-z',
        imuMeta: 'demo-imu-meta',
        pwm: 'demo-pwm',
        enc: 'demo-enc',
        us: 'demo-us',
        xy: 'demo-xy',
        progText: 'demo-progress-text',
        progBar: 'demo-progress-bar',
        chart: 'demo-gyro-chart',
        chkRequireIr: 'chk-demo-require-ir',
        trayPill: 'demo-tray-pill',
      },
    }),
    mapped: createNavViewConfig('mapped', {
      tab: 'mappednav',
      workspace: mappedWorkspace,
      renderer: mappedNavRenderer,
      mapCanvas: mappedNavCanvas,
      defaultStartY: 0,
      defaultBannerText: 'READY — Load Edited Autonomous Map & Select Table',
      ids: {
        badge: 'mappednav-state-badge',
        tableGrid: 'mappednav-table-grid',
        dashCount: 'dash-mapped-tables',
        btnLoad: 'btn-mnav-load',
        btnFind: 'btn-mnav-find',
        btnStart: 'btn-mnav-start',
        btnStop: 'btn-mnav-stop',
        btnHome: 'btn-mnav-home',
        btnReset: 'btn-mnav-reset',
        inpStartX: 'inp-mnav-start-x',
        inpStartY: 'inp-mnav-start-y',
        inpStartDeg: 'inp-mnav-start-deg',
        selSpeed: 'sel-mnav-speed',
        btnPickStart: 'btn-mnav-pick-start',
        btnPoseHome: 'btn-mnav-pose-home',
        btnApplyPose: 'btn-mnav-apply-pose',
        banner: 'mappednav-status-banner',
        modeCtrl: 'mappednav-mode-ctrl',
        dest: 'mappednav-dest',
        pathStatus: 'mappednav-path-status',
        estH: 'mappednav-est-h',
        tgtH: 'mappednav-tgt-h',
        hErr: 'mappednav-h-err',
        gyroZ: 'mappednav-gyro-z',
        imuMeta: 'mappednav-imu-meta',
        pwm: 'mappednav-pwm',
        enc: 'mappednav-enc',
        us: 'mappednav-us',
        xy: 'mappednav-xy',
        progText: 'mappednav-progress-text',
        progBar: 'mappednav-progress-bar',
        chart: 'mappednav-gyro-chart',
        chkRequireIr: 'chk-mnav-require-ir',
        trayPill: 'mnav-tray-pill',
      },
    }),
  };

  function activeEditorView() {
    return navViews[editorTarget] || navViews.demo;
  }

  function activeEditorWorkspace() {
    return activeEditorView().workspace;
  }

  // ===========================================================================
  // SECTION SWITCHING & STRICT MODE ISOLATION
  // ===========================================================================
  function switchTab(nextTab) {
    if (!TAB_TO_UI_MODE[nextTab]) return;
    const prevTab = currentTab;
    ++asyncTabGen;

    // Stop robot safely when leaving active driving modes or entering Map Editor
    if (((prevTab === 'demo' || prevTab === 'mappednav' || prevTab === 'mapping') && nextTab !== prevTab) ||
        nextTab === 'editor') {
      if (wsConnected && ws && ws.readyState === WebSocket.OPEN) {
        if (prevTab === 'mapping' && latestStatus &&
            (latestStatus.coreState === 'AUTONOMOUS_MAPPING' || latestStatus.mode === 'autonomous')) {
          ws.send(JSON.stringify({ cmd: 'set_mode', mode: 'manual', confirm: true }));
        }
        if (latestStatus && (latestStatus.coreState === 'NAVIGATING' || latestStatus.coreState === 'PLANNING')) {
          ws.send(JSON.stringify({ cmd: 'pause' }));
        }
        ws.send(JSON.stringify({ cmd: 'drive', v: 0, omega: 0 }));
      }
      if (joystick) {
        joystick.active = false;
        joystick.knob = { x: joystick.canvas.width / 2, y: joystick.canvas.height / 2 };
        joystick.draw();
      }
    }

    currentTab = nextTab;
    navViews.demo.pickingStartPose = false;
    navViews.mapped.pickingStartPose = false;
    document.querySelectorAll('.tab').forEach((b) => b.classList.toggle('active', b.dataset.tab === nextTab));
    document.querySelectorAll('.panel').forEach((p) => p.classList.toggle('active', p.id === `tab-${nextTab}`));

    const badge = document.getElementById('hdr-section-badge');
    if (badge) {
      const labelMap = {
        dashboard: 'DASHBOARD',
        mapping: 'AUTONOMOUS MAPPING',
        editor: 'MAP EDITOR — MOTORS DISABLED',
        demo: 'ROBOT DEMO — PHYSICAL DELIVERY',
        mappednav: 'MAPPED TABLE NAV — AUTONOMOUS MAP',
        manual: 'MANUAL CONTROL',
        settings: 'SETTINGS',
      };
      badge.textContent = labelMap[nextTab] || nextTab.toUpperCase();
      badge.className = 'badge ' + (nextTab === 'editor' ? 'badge-demo' : 'badge-hw');
    }

    if (wsConnected && ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: 'set_ui_mode', mode: TAB_TO_UI_MODE[nextTab] }));
      ws.send(JSON.stringify({ cmd: 'set_editor_mode', active: nextTab === 'editor' }));
    }

    if (prevTab === 'editor' && nextTab !== 'editor') {
      if (navViews.demo.mapDirtyForEsp32) {
        syncWorkspaceToEsp32('demo', { saveToFlash: false, applyStartPose: false });
      }
      if (navViews.mapped.mapDirtyForEsp32) {
        syncWorkspaceToEsp32('mapped', { saveToFlash: false, applyStartPose: false });
      }
    }

    if (nextTab === 'mapping') {
      fetchSensorMapFromEsp32();
    } else if (nextTab === 'editor') {
      renderEditorView();
      refreshSavedMapsDropdown();
    } else if (nextTab === 'demo') {
      renderNavTableGrid(navViews.demo);
      renderNavView(navViews.demo);
    } else if (nextTab === 'mappednav') {
      renderNavTableGrid(navViews.mapped);
      renderNavView(navViews.mapped);
    } else if (nextTab === 'settings') {
      connectSseLogs();
    }
  }

  document.querySelectorAll('.tab').forEach((btn) => {
    btn.addEventListener('click', () => switchTab(btn.dataset.tab));
  });
  document.querySelectorAll('[data-nav-shortcut]').forEach((btn) => {
    btn.addEventListener('click', () => switchTab(btn.dataset.navShortcut));
  });

  // ===========================================================================
  // AUTONOMOUS MAPPING VIEW (INDEPENDENT SENSOR OCCUPANCY MAP ONLY)
  // ===========================================================================
  async function fetchSensorMapFromEsp32() {
    if (!autoRenderer || !E || !wsConnected) return;
    const myGen = asyncTabGen;
    try {
      const res = await fetch('/api/auto_map', { cache: 'no-store' });
      if (!res.ok || myGen !== asyncTabGen) return;
      const data = await res.json();
      if (myGen !== asyncTabGen || currentTab !== 'mapping') return;
      if (data.meta && Array.isArray(data.rle)) {
        const len = data.meta.w * data.meta.h;
        const arr = E.decodeRle(data.rle, len);
        autoRenderer.applyInt8Array(data.meta, arr);
        autoRenderer.setTables([]); // Never show restaurant demo tables on Autonomous Mapping canvas
        autoRenderer.setExpoExtras({ homeStation: null, obstaclesMeta: [], selectedObject: null });
        autoRenderer.render();
      }
    } catch (_e) { /* keep current sensor grid */ }
  }

  function updateAutoMappingUI(s) {
    if (!s) return;
    const aState = s.autoState || s.autoPhase || 'READY';
    setText('auto-state-badge', aState);
    setText('auto-status', aState);
    setText('dash-auto-state', aState);
    setText('auto-us-c', fmtUs(s.us && s.us.c, s.us && s.us.cs));
    setText('auto-us-l', fmtUs(s.us && s.us.l, s.us && s.us.ls));
    setText('auto-us-r', fmtUs(s.us && s.us.r, s.us && s.us.rs));
    setText('auto-servo', `${s.servoDeg ?? 0}° (trim ${s.servoTrim ?? 0}°)`);
    if (s.pose) {
      const deg = Math.round(((s.pose.h || 0) * 180) / Math.PI);
      setText('auto-imu-est', `${Number(s.pose.h || 0).toFixed(3)} rad (${deg}°) — gyro estimate`);
    }
    setText('auto-rays', `${s.autoValidRays ?? 0} / ${s.autoInvalidRays ?? 0} (${s.autoSweeps ?? 0} sweeps)`);
    if (s.mapMeta && currentTab === 'mapping') {
      setText('auto-map-meta', `${(s.mapMeta.w * s.mapMeta.res).toFixed(2)}m × ${(s.mapMeta.h * s.mapMeta.res).toFixed(2)}m (${Math.round(s.mapMeta.res * 100)} cm)`);
    }
    const selMap = document.getElementById('sel-map-type');
    if (selMap && document.activeElement !== selMap && s.mapType) {
      selMap.value = s.mapType;
    }
    const selMode = document.getElementById('sel-mapping-mode');
    if (selMode && document.activeElement !== selMode && s.mode) {
      selMode.value = s.mode;
    }
    const dynOpt = document.querySelector('#sel-map-type option[value="dynamic"]');
    if (dynOpt && s.capabilities) {
      dynOpt.disabled = !s.capabilities.dynamicMap;
      dynOpt.textContent = s.capabilities.dynamicMap ? 'Dynamic Map' : 'Dynamic Map (unavailable)';
    }
    const updMap = {
      SCANNING: 'Scanning surroundings with SG90 servo & ultrasonics...',
      DRIVING: 'Driving autonomously toward next frontier...',
      TURNING: 'Rotating to inspect unknown surroundings...',
      AVOID_SCAN: 'Obstacle detected — scanning for alternate route...',
      AVOID_TURN: 'Turning away from obstacle...',
      PROCESSING: 'Processing filtered ultrasonic rays...',
      SAVING: 'Saving sensor map to ESP32 flash...',
      COMPLETED: 'MAPPING COMPLETED',
      SENSOR_ERROR: 'SENSOR ERROR — check ultrasonic sensors',
      INCOMPLETE: 'MAPPING INCOMPLETE — run scan again',
      READY: (s.autoSweeps > 0) ? 'Exploration paused/done — select Autonomous Mapping or Complete Mapping' : 'Ready (select Autonomous Mapping or press Start Auto-Map)',
    };
    setText('auto-update-status', updMap[aState] || aState);
    setText('auto-frontier', (s.frontier && s.frontier.active)
      ? `(${Number(s.frontier.x).toFixed(2)}, ${Number(s.frontier.y).toFixed(2)})`
      : 'none');
    setText('auto-obstacle', (s.obstacle && s.obstacle.detected)
      ? `${Number(s.obstacle.dist).toFixed(2)}m (${s.obstacle.src || 'us'}) / ${s.avoidDir || 'none'}`
      : `clear / ${s.avoidDir || 'none'}`);
    if (aState === 'COMPLETED') {
      setText('auto-save-status', 'Saved to ESP32 flash (/map.bin)');
    }
    if (autoRenderer && currentTab === 'mapping') {
      if (s.pose) autoRenderer.setPose(s.pose);
      if (s.mapMeta) autoRenderer.setMeta(s.mapMeta);
      autoRenderer.setPath(s.path || []);
      autoRenderer.setFrontier(s.frontier);
      autoRenderer.setTables([]);
      autoRenderer.render();
    }
  }

  // ===========================================================================
  // MAP EDITOR & NAVIGATION WORKSPACE HELPERS (DEMO & MAPPED NAV ISOLATED)
  // ===========================================================================
  async function syncWorkspaceToEsp32(target, { saveToFlash = false, saveAsName = '', startPoseOverride = null, applyStartPose = true } = {}) {
    const view = navViews[target];
    if (!view || !view.workspace) return false;
    view.workspace.saveLocal();
    if (!window.location || !window.location.protocol.startsWith('http')) return true;
    try {
      const payload = view.workspace.buildEsp32SyncPayload(saveToFlash, saveAsName, startPoseOverride, {
        target,
        applyStartPose,
      });
      const res = await fetch('/api/map_sync', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      view.mapDirtyForEsp32 = false;
      return true;
    } catch (err) {
      if (wsConnected) showToast(`${target === 'mapped' ? 'Mapped nav' : 'Demo'} map sync failed: ${err.message || err}`);
      return false;
    }
  }

  function esp32TablesMatchView(view, tableIdToCheck = null) {
    if (!view || !view.esp32TableIds || !view.workspace) return false;
    if (tableIdToCheck !== null) return view.esp32TableIds.has(Number(tableIdToCheck));
    if (view.esp32TableIds.size !== view.workspace.tables.length) return false;
    return view.workspace.tables.every((t) => view.esp32TableIds.has(Number(t.id)));
  }

  async function ensureEsp32NavSynced(target, tableIdToCheck = null, startPoseOverride = null) {
    const view = navViews[target];
    if (!wsConnected || !view || !view.workspace) return true;
    const isMoving = latestStatus && (latestStatus.coreState === 'NAVIGATING' || latestStatus.coreState === 'PLANNING');
    if (isMoving && tableIdToCheck === null) return true;
    if (view.mapDirtyForEsp32 || !esp32TablesMatchView(view, tableIdToCheck)) {
      return syncWorkspaceToEsp32(target, { saveToFlash: false, startPoseOverride });
    }
    return true;
  }

  function populateStartPoseInputs(view, pose) {
    if (!view || !view.workspace) return;
    const p = pose || view.workspace.startPose || { x: 0, y: view.defaultStartY, h: Math.PI / 2 };
    const sxEl = document.getElementById(view.ids.inpStartX);
    const syEl = document.getElementById(view.ids.inpStartY);
    const shEl = document.getElementById(view.ids.inpStartDeg);
    if (sxEl) sxEl.value = Number(p.x || 0).toFixed(2);
    if (syEl) syEl.value = Number(p.y || 0).toFixed(2);
    if (shEl) shEl.value = Math.round(((Number(p.h || 0)) * 180) / Math.PI);
  }

  async function loadPersistedWorkspace(target, forceDefault = false) {
    const view = navViews[target];
    if (!view || !view.workspace || !E) return false;
    const myGen = asyncTabGen;
    let loaded = null;
    let fromFlash = false;
    const apiUrl = (target === 'mapped') ? '/api/mapped_nav_map' : '/api/expo_map';
    if (!forceDefault && window.location && window.location.protocol.startsWith('http')) {
      try {
        const res = await fetch(apiUrl, { cache: 'no-store' });
        if (res.ok) {
          loaded = await res.json();
          fromFlash = true;
        }
      } catch (_e) { /* fallback */ }
      if (!loaded && target === 'demo') {
        try {
          const res2 = await fetch('/expo_map.json', { cache: 'no-store' });
          if (res2.ok) {
            loaded = await res2.json();
            fromFlash = true;
          }
        } catch (_e) { /* fallback */ }
      }
    }
    if (myGen !== asyncTabGen && !forceDefault) return false;
    if (forceDefault) {
      view.workspace.loadDefaultOrSaved(true);
      view.workspace.saveLocal();
      view.mapDirtyForEsp32 = true;
      await syncWorkspaceToEsp32(target, { saveToFlash: true, startPoseOverride: view.workspace.startPose });
    } else if (loaded && view.workspace.loadData(loaded, false).ok) {
      view.workspace.saveLocal();
      view.mapDirtyForEsp32 = !esp32TablesMatchView(view);
    } else {
      view.workspace.loadDefaultOrSaved(false);
      view.mapDirtyForEsp32 = (target === 'demo') || view.workspace.tables.length > 0;
    }
    if (editorTarget === target) {
      populateDimensionInputs();
      populateObjectProperties();
      renderEditorView();
    }
    populateStartPoseInputs(view, view.workspace.startPose);
    renderNavTableGrid(view);
    renderNavView(view);
    return fromFlash;
  }

  function updateEditorAutoBadge(hasSaved, hasLive) {
    const el = document.getElementById('ed-auto-map-badge');
    if (!el) return;
    if (!wsConnected) {
      el.textContent = 'Connect to ESP32-S3 to load /map.bin';
      el.style.color = '#94a3b8';
      return;
    }
    if (hasSaved) {
      el.textContent = 'Saved Autonomous Map ready (/map.bin)';
      el.style.color = '#22c55e';
    } else if (hasLive) {
      el.textContent = 'Live scan ready (press Save Sensor Map to persist)';
      el.style.color = '#facc15';
    } else {
      el.textContent = 'No Autonomous Map saved on flash yet';
      el.style.color = '#94a3b8';
    }
  }

  async function refreshSavedMapsDropdown() {
    const sel = document.getElementById('sel-saved-maps');
    const edWs = activeEditorWorkspace();
    if (!sel || !edWs) return;
    const myGen = asyncTabGen;
    const names = new Set([
      ...(demoWorkspace ? demoWorkspace.listNamedLocal() : []),
      ...(mappedWorkspace ? mappedWorkspace.listNamedLocal() : []),
    ]);
    let hasAutoMap = Boolean(latestStatus && latestStatus.hasSavedAutoMap);
    let hasAutoLive = Boolean(latestStatus && latestStatus.autoValidRays > 0);
    if (wsConnected) {
      try {
        const r = await fetch('/api/maps', { cache: 'no-store' });
        if (r.ok && myGen === asyncTabGen) {
          const j = await r.json();
          if (typeof j.hasAutoMap === 'boolean') hasAutoMap = j.hasAutoMap;
          if (typeof j.hasAutoLive === 'boolean') hasAutoLive = j.hasAutoLive;
          if (Array.isArray(j.maps)) j.maps.forEach((n) => names.add(String(n)));
        }
      } catch (_e) { /* keep local list */ }
    }
    if (myGen !== asyncTabGen) return;
    updateEditorAutoBadge(hasAutoMap, hasAutoLive);
    const prev = sel.value;
    sel.innerHTML = '';
    const specialOpts = [];
    if (hasAutoMap) {
      specialOpts.push({ value: '__auto_saved__', label: 'Autonomous Mapped Map (Saved Flash /map.bin)' });
    }
    if (hasAutoLive) {
      specialOpts.push({ value: '__auto_live__', label: 'Autonomous Mapping Live Scan (Current RAM)' });
    }
    const arr = Array.from(names).sort();
    if (specialOpts.length === 0 && arr.length === 0) {
      const opt = document.createElement('option');
      opt.value = '';
      opt.textContent = '-- No saved maps --';
      sel.appendChild(opt);
      return;
    }
    for (const sp of specialOpts) {
      const opt = document.createElement('option');
      opt.value = sp.value;
      opt.textContent = sp.label;
      sel.appendChild(opt);
    }
    for (const n of arr) {
      const opt = document.createElement('option');
      opt.value = n;
      opt.textContent = n;
      sel.appendChild(opt);
    }
    if (prev && (arr.includes(prev) || specialOpts.some((s) => s.value === prev))) sel.value = prev;
  }

  function updateEditorBanner() {
    const sel = document.getElementById('sel-editor-target');
    if (sel && sel.value !== editorTarget) sel.value = editorTarget;
    if (editorTarget === 'mapped') {
      setText('ed-banner-title', 'MAP EDITOR — EDITING: MAPPED TABLE NAV (AUTONOMOUS MAP)');
      setText('ed-banner-sub', 'Motors disabled. Clean autonomous walls/free space, add tables & HOME, then save to Mapped Table Nav without altering Robot Demo.');
    } else {
      setText('ed-banner-title', 'MAP EDITOR — EDITING: ROBOT DEMO RESTAURANT MAP');
      setText('ed-banner-sub', 'Motors disabled. Choose whether to edit Robot Demo map or import the Autonomous Mapped flash map for Mapped Table Nav.');
    }
  }

  function switchEditorTarget(nextTarget) {
    if (nextTarget !== 'demo' && nextTarget !== 'mapped') return;
    editorTarget = nextTarget;
    updateEditorBanner();
    populateDimensionInputs();
    populateObjectProperties();
    renderEditorView();
  }

  function populateDimensionInputs() {
    const wsObj = activeEditorWorkspace();
    if (!wsObj) return;
    const m = wsObj.meta;
    const wEl = document.getElementById('inp-map-w-m');
    const hEl = document.getElementById('inp-map-h-m');
    const rEl = document.getElementById('inp-map-res-cm');
    if (wEl) wEl.value = (m.w * m.res).toFixed(2);
    if (hEl) hEl.value = (m.h * m.res).toFixed(2);
    if (rEl) rEl.value = Math.round(m.res * 100);
    setText('lbl-grid-dims', `Grid: ${m.w} cols × ${m.h} rows`);
    updateBrushCmLabel();
  }

  function updateBrushCmLabel() {
    const wsObj = activeEditorWorkspace();
    if (!wsObj) return;
    const cells = Math.max(1, Number(document.getElementById('inp-brush-size')?.value || 2));
    const cm = Math.round(cells * wsObj.meta.res * 100);
    setText('lbl-brush-cm', `(${cm} cm)`);
  }

  function populateObjectProperties() {
    const wsObj = activeEditorWorkspace();
    if (!wsObj) return;
    const header = document.getElementById('obj-prop-header');
    const idEl = document.getElementById('obj-id');
    const codeEl = document.getElementById('obj-code');
    const nameEl = document.getElementById('obj-name');
    const xEl = document.getElementById('obj-x');
    const yEl = document.getElementById('obj-y');
    const wEl = document.getElementById('obj-w');
    const hEl = document.getElementById('obj-h');
    const rotEl = document.getElementById('obj-rot-deg');
    const clrEl = document.getElementById('obj-clearance');
    const colEl = document.getElementById('obj-color');
    const warnEl = document.getElementById('editor-warning');

    const obj = wsObj.selectedObject;
    if (obj && obj.kind === 'table') {
      const tbl = wsObj.tables.find((t) => Number(t.id) === Number(obj.id));
      if (tbl) {
        header.textContent = `Editing Table: ${tbl.code || 'T' + tbl.id}`;
        [idEl, codeEl, nameEl, wEl, hEl, clrEl, colEl].forEach((el) => { if (el) el.disabled = false; });
        idEl.value = tbl.id;
        codeEl.value = tbl.code || `T${tbl.id}`;
        nameEl.value = tbl.name || '';
        xEl.value = Number(tbl.mx).toFixed(2);
        yEl.value = Number(tbl.my).toFixed(2);
        wEl.value = Number(tbl.w || 0.30).toFixed(2);
        hEl.value = Number(tbl.h || 0.30).toFixed(2);
        rotEl.value = Math.round(((tbl.rot || 0) * 180) / Math.PI);
        if (clrEl) clrEl.value = Number(tbl.clearance ?? E.INFLATION_RADIUS_M).toFixed(2);
        colEl.value = tbl.color || '#f59e0b';
        const wMsg = wsObj.checkTableOverlap(tbl);
        if (wMsg && warnEl) {
          warnEl.textContent = wMsg;
          warnEl.classList.remove('hidden');
        } else if (warnEl) {
          warnEl.classList.add('hidden');
        }
        return;
      }
    }
    if (obj && obj.kind === 'home') {
      header.textContent = 'Editing HOME / Charging Station';
      [idEl, codeEl, nameEl, wEl, hEl, clrEl, colEl].forEach((el) => { if (el) el.disabled = true; });
      idEl.value = ''; codeEl.value = 'HOME'; nameEl.value = 'Home Station';
      xEl.value = Number(wsObj.home.x).toFixed(2);
      yEl.value = Number(wsObj.home.y).toFixed(2);
      wEl.value = '0.25'; hEl.value = '0.25';
      if (clrEl) clrEl.value = '0.19';
      rotEl.value = Math.round(((wsObj.home.h || 0) * 180) / Math.PI);
      if (warnEl) warnEl.classList.add('hidden');
      return;
    }
    header.textContent = 'Table / Object Properties (Click Table or HOME)';
    idEl.value = ''; codeEl.value = ''; nameEl.value = '';
    xEl.value = ''; yEl.value = ''; wEl.value = ''; hEl.value = ''; rotEl.value = '';
    if (clrEl) clrEl.value = '0.19';
    if (warnEl) warnEl.classList.add('hidden');
  }

  function renderEditorView(hoverPreview = null) {
    const wsObj = activeEditorWorkspace();
    if (!wsObj || !editorRenderer) return;
    updateEditorBanner();
    editorRenderer.applyInt8Array(wsObj.meta, wsObj.cells);
    editorRenderer.setTables(wsObj.tables);
    editorRenderer.setPose(wsObj.startPose);
    editorRenderer.setPath([]);
    editorRenderer.setExpoExtras({
      selectedTableId: (wsObj.selectedObject && wsObj.selectedObject.kind === 'table') ? wsObj.selectedObject.id : null,
      selectedObject: wsObj.selectedObject,
      homeStation: wsObj.home,
      obstaclesMeta: wsObj.obstacles,
      showGrid: Boolean(document.getElementById('chk-editor-grid')?.checked),
      isEditorMode: true,
      hoverPreview,
      startMarker: null,
      goalMarker: null,
    });
    editorRenderer.render();
    if (demoWorkspace) setText('dash-demo-tables', `${demoWorkspace.tables.length} tables`);
    if (mappedWorkspace) setText('dash-mapped-tables', `${mappedWorkspace.tables.length} tables`);
  }

  // ===========================================================================
  // SHARED NAVIGATION VIEW (ROBOT DEMO & MAPPED TABLE NAV)
  // ===========================================================================
  function renderNavTableGrid(view) {
    if (!view || !view.workspace) return;
    const grid = document.getElementById(view.ids.tableGrid);
    if (!grid) return;
    grid.innerHTML = '';
    for (const t of view.workspace.tables) {
      const btn = document.createElement('button');
      btn.className = 'table-btn';
      btn.dataset.demoTable = String(t.id);
      btn.textContent = t.code || `T${t.id}`;
      btn.title = t.name || btn.textContent;
      if (view.selectedTableId !== null && Number(view.selectedTableId) === Number(t.id)) {
        btn.classList.add('selected');
      }
      btn.addEventListener('click', () => selectNavTable(view, t.id));
      grid.appendChild(btn);
    }
    if (view.ids.dashCount) setText(view.ids.dashCount, `${view.workspace.tables.length} tables`);
  }

  function selectNavTable(view, tableId) {
    if (!view || !view.workspace) return;
    const tbl = view.workspace.tables.find((t) => Number(t.id) === Number(tableId));
    if (!tbl) return;
    view.selectedTableId = tbl.id;
    view.previewPath = null;
    renderNavTableGrid(view);
    renderNavView(view);
    showToast(`Destination selected: ${tbl.name || tbl.code}. Press Find Path.`, true);
  }

  function getEffectiveStartPose(view) {
    if (wsConnected && latestStatus && latestStatus.pose) {
      return latestStatus.pose;
    }
    return (view && view.workspace) ? view.workspace.startPose : { x: 0, y: view ? view.defaultStartY : 0, h: Math.PI / 2 };
  }

  function renderGyroChart(canvas, history) {
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = '#0a0e16';
    ctx.fillRect(0, 0, w, h);

    const midY = h * 0.5;
    ctx.strokeStyle = '#334155';
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(28, midY);
    ctx.lineTo(w - 8, midY);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = '#64748b';
    ctx.font = '10px sans-serif';
    ctx.fillText('+60', 2, 16);
    ctx.fillText('  0', 2, midY + 3);
    ctx.fillText('-60', 2, h - 8);

    if (!history || history.length < 2) {
      ctx.fillStyle = '#64748b';
      ctx.fillText(wsConnected ? 'Waiting for navigation movement...' : 'Connect to ESP32-S3 for live IMU plot', 78, midY - 10);
      return;
    }
    const maxVal = 60.0;
    const toY = (v) => midY - Math.max(-maxVal, Math.min(maxVal, v)) / maxVal * (h * 0.42);
    const drawSeries = (key, color) => {
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      history.forEach((pt, idx) => {
        const x = 28 + (idx / Math.max(1, history.length - 1)) * (w - 36);
        const y = toY(pt[key] || 0);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    };
    drawSeries('errDeg', '#22d3ee');
    drawSeries('gyroDegS', '#f59e0b');
  }

  function mapToPart12NavState(view, s) {
    if (!wsConnected) return 'ERROR';
    const cs = s.coreState || 'IDLE';
    if (cs === 'EMERGENCY_STOP') return 'STOPPED';
    if (cs === 'SENSOR_ERROR' || cs === 'LOCALIZATION_ERROR') return 'ERROR';
    if (cs === 'OBSTACLE_DETECTED') return 'OBSTACLE_STOP';
    if (cs === 'PAUSED') return 'STOPPED';
    if (cs === 'NAVIGATING' || cs === 'PLANNING' || cs === 'REPLANNING') {
      return (s.deliveryState === 'RETURNING_HOME') ? 'RETURNING_HOME' : 'MOVING';
    }
    if (cs === 'ARRIVED') return 'ARRIVED';
    if (view.previewPath && view.previewPath.found) return 'PATH_PLANNED';
    if (view.previewPath && !view.previewPath.found && view.selectedTableId) return 'ERROR';
    if (view.selectedTableId) return 'DESTINATION_SELECTED';
    return 'READY';
  }

  function renderNavView(view) {
    if (!view || !view.workspace || !E) return;
    const wsObj = view.workspace;
    const ids = view.ids;
    const s = latestStatus || {};
    const navState = mapToPart12NavState(view, s);
    const ctrlMode = wsConnected ? (s.ctrlMode || 'STOPPED') : 'UNAVAILABLE';
    const badgeEl = document.getElementById(ids.badge);
    if (badgeEl) {
      badgeEl.textContent = navState;
      badgeEl.className = 'badge ' + (
        navState === 'ARRIVED' ? 'badge-hw'
          : (navState === 'ERROR' || navState === 'STOPPED' || navState === 'OBSTACLE_STOP') ? 'badge-err'
          : (navState === 'MOVING' || navState === 'RETURNING_HOME') ? 'badge-demo'
          : 'badge-hw'
      );
    }

    const selTbl = wsObj.tables.find((t) => Number(t.id) === Number(view.selectedTableId));
    setText(ids.modeCtrl, `${navState} / ${ctrlMode}`);
    setText(ids.dest, selTbl ? `${selTbl.name || selTbl.code} (clr ${Number(selTbl.clearance || 0.19).toFixed(2)}m)` : (s.deliveryState === 'RETURNING_HOME' ? 'HOME' : 'None'));

    const espPathPts = (s.path && s.path.length > 1) ? s.path.map((p) => ({ x: p[0], y: p[1] })) : null;
    const activePts = espPathPts || (view.previewPath && view.previewPath.found ? view.previewPath.waypoints : []);
    const activeDist = (typeof s.pathDistM === 'number' && s.pathDistM > 0) ? s.pathDistM : (view.previewPath ? view.previewPath.distanceM : 0);
    const remDist = (typeof s.distRemM === 'number') ? s.distRemM : activeDist;

    let pathTxt = 'Not planned (0.00 m)';
    if (view.previewPath && !view.previewPath.found) pathTxt = `NO PATH: ${view.previewPath.reason}`;
    else if (espPathPts) pathTxt = `ESP32 A* (${espPathPts.length} pts | ${activeDist.toFixed(2)}m / rem ${remDist.toFixed(2)}m)`;
    else if (view.previewPath && view.previewPath.found) pathTxt = `Ready (${view.previewPath.waypoints.length} pts | ${activeDist.toFixed(2)} m)`;
    setText(ids.pathStatus, pathTxt);

    let pct = 0;
    if (navState === 'ARRIVED') pct = 100;
    else if (activeDist > 0.05 && (navState === 'MOVING' || navState === 'RETURNING_HOME')) {
      pct = Math.max(0, Math.min(99, Math.round((1 - remDist / activeDist) * 100)));
    }
    setText(ids.progText, `${pct}%`);
    const bar = document.getElementById(ids.progBar);
    if (bar) bar.style.width = `${pct}%`;

    const bannerEl = document.getElementById(ids.banner);
    if (bannerEl) {
      const msg = !wsConnected ? 'UNAVAILABLE — Connect to ESP32-S3 AP for physical control'
        : navState === 'MOVING' ? `MOVING TO ${selTbl ? (selTbl.name || selTbl.code) : 'TABLE'}`
        : navState === 'RETURNING_HOME' ? 'RETURNING HOME'
        : navState === 'ARRIVED' ? (s.deliveryState === 'HOME_ARRIVED' ? 'ARRIVED AT HOME' : 'ARRIVED AT TABLE APPROACH POSE')
        : navState === 'OBSTACLE_STOP' ? 'OBSTACLE_STOP — Ultrasonic obstacle detected'
        : navState === 'ERROR' ? `ERROR: ${s.deliveryError || (view.previewPath && !view.previewPath.found ? view.previewPath.reason : 'Sensor / IMU fault')}`
        : navState === 'PATH_PLANNED' ? `PATH_PLANNED (${activeDist.toFixed(2)} m) — Press Start Delivery`
        : navState === 'DESTINATION_SELECTED' ? `Table ${selTbl ? selTbl.code : ''} selected — Press Find Path`
        : view.defaultBannerText;
      bannerEl.textContent = msg;
      bannerEl.style.background =
        navState === 'ARRIVED' ? '#166534'
          : (navState === 'ERROR' || navState === 'OBSTACLE_STOP' || navState === 'STOPPED') ? '#991b1b'
          : '#1e3a5f';
    }

    // Truthful telemetry with explicit offline/unavailable reporting
    if (wsConnected && latestStatus) {
      const hRad = Number(s.pose ? s.pose.h : 0);
      const tgtRad = Number(s.targetHeading || 0);
      const errRad = Number(s.hErr || 0);
      setText(ids.estH, `${hRad.toFixed(3)} rad (${Math.round(hRad * 180 / Math.PI)}°)`);
      setText(ids.tgtH, `${tgtRad.toFixed(3)} rad (${Math.round(tgtRad * 180 / Math.PI)}°)`);
      setText(ids.hErr, `${errRad.toFixed(3)} rad (${(errRad * 180 / Math.PI).toFixed(1)}°)`);
      setText(ids.gyroZ, s.imuReady
        ? `${Number(s.gyroZ || 0).toFixed(3)} rad/s (${(Number(s.gyroZ || 0) * 180 / Math.PI).toFixed(1)}°/s)`
        : 'UNAVAILABLE (MPU6050 offline)');
      setText(ids.imuMeta, `${s.imuDtMs ?? '--'} ms | bias ${Number(s.gyroBias || 0).toFixed(4)} r/s${s.imuStale ? ' (STALE!)' : ''}`);
      setText(ids.pwm, `L: ${s.pwmL ?? 0} (${s.dirL ?? 0}) | R: ${s.pwmR ?? 0} (${s.dirR ?? 0})`);
      setText(ids.enc, `${s.encL ?? 0} / ${s.encR ?? 0} ticks (single-ch)`);
      setText(ids.us, `${fmtUs(s.us && s.us.l, s.us && s.us.ls)} / ${fmtUs(s.us && s.us.c, s.us && s.us.cs)} / ${fmtUs(s.us && s.us.r, s.us && s.us.rs)}`);
      if (s.pose) setText(ids.xy, `${s.pose.x.toFixed(2)}, ${s.pose.y.toFixed(2)} m`);
    } else {
      [ids.estH, ids.tgtH, ids.hErr, ids.gyroZ, ids.imuMeta, ids.pwm, ids.enc, ids.us, ids.xy]
        .forEach((id) => setText(id, 'UNAVAILABLE (offline)'));
    }

    const busy = (s.coreState === 'NAVIGATING' || s.coreState === 'PLANNING' || s.coreState === 'REPLANNING');
    const findBtn = document.getElementById(ids.btnFind);
    const startBtn = document.getElementById(ids.btnStart);
    const homeBtn = document.getElementById(ids.btnHome);
    if (findBtn) findBtn.disabled = view.selectedTableId === null || busy;
    if (startBtn) startBtn.disabled = !wsConnected || view.selectedTableId === null || busy || (view.previewPath && !view.previewPath.found);
    if (homeBtn) homeBtn.disabled = !wsConnected || busy;

    if (view.renderer) {
      view.renderer.applyInt8Array(wsObj.meta, wsObj.cells);
      view.renderer.setTables(wsObj.tables);
      view.renderer.setPose(getEffectiveStartPose(view));
      view.renderer.setPath(activePts);
      view.renderer.setExpoExtras({
        selectedTableId: view.selectedTableId,
        selectedObject: null,
        homeStation: wsObj.home,
        obstaclesMeta: wsObj.obstacles,
        pathColor: navState === 'RETURNING_HOME' ? '#facc15' : '#22d3ee',
        showGrid: false,
        isEditorMode: false,
        startMarker: activePts.length > 0 ? activePts[0] : null,
        goalMarker: activePts.length > 1 ? activePts[activePts.length - 1] : null,
      });
      view.renderer.render();
    }
    renderGyroChart(view.chartCanvas, gyroHistory);
  }

  // ===========================================================================
  // COMMON STATUS HANDLER (ALL 6 SECTIONS)
  // ===========================================================================
  function updateStatus(s) {
    latestStatus = s;
    if (s.mapType) lastKnownMapType = s.mapType;
    if (s.mode) lastKnownMode = s.mode;
    setText('home-core-state', `${s.coreState || '--'} (${s.navState || 'idle'})`);
    setText('hdr-mode', s.coreState || 'IDLE');
    setText('dash-ctrl-mode', s.ctrlMode || 'STOPPED');
    setText('home-loc-conf', `${s.locConf ?? '--'}%`);
    if (s.pose) setText('home-pose', `${s.pose.x.toFixed(2)}, ${s.pose.y.toFixed(2)}, ${s.pose.h.toFixed(2)}`);

    const imuText = s.imuReady
      ? `OK (MPU6050 gyroZ: ${Number(s.gyroZ || 0).toFixed(3)} rad/s)`
      : 'UNAVAILABLE (check SDA=GPIO8, SCL=GPIO9)';
    ['dash-imu', 'drv-imu', 'tune-imu'].forEach((id) => {
      const el = document.getElementById(id);
      if (el) {
        el.textContent = imuText;
        el.style.color = s.imuReady ? '#22c55e' : '#ef4444';
      }
    });

    const blockReason = s.blockReason || 'ok';
    const drvStateEl = document.getElementById('drv-core-state');
    if (drvStateEl) {
      drvStateEl.textContent = `${s.coreState || '--'} (${blockReason})`;
      drvStateEl.style.color = blockReason === 'ok' ? '#22c55e' : '#ef4444';
    }
    if (blockReason !== 'ok' && blockReason !== updateStatus._lastBlock) {
      showToast(`SAFETY / BLOCK: ${blockReason}`);
    }
    updateStatus._lastBlock = blockReason;

    setText('drv-loc-conf', `${s.locConf ?? '--'}%`);
    const pwmText = `L: ${s.pwmL ?? 0} (${s.dirL ?? 0}) | R: ${s.pwmR ?? 0} (${s.dirR ?? 0})`;
    setText('drv-pwm', pwmText);
    const encText = `${s.encL ?? 0} / ${s.encR ?? 0}`;
    setText('drv-enc', encText);
    setText('tune-enc', `${s.encL ?? 0} (${Number(s.encLmps || 0).toFixed(2)} m/s) / ${s.encR ?? 0} (${Number(s.encRmps || 0).toFixed(2)} m/s)`);
    setText('drv-servo-trim', `${s.servoTrim ?? 0}°`);
    setText('tune-servo', `${s.servoDeg ?? 0}° / trim ${s.servoTrim ?? 0}°`);
    if (s.us) {
      const uTxt = `${fmtUs(s.us.l, s.us.ls)} / ${fmtUs(s.us.c, s.us.cs)} / ${fmtUs(s.us.r, s.us.rs)}`;
      setText('drv-us', uTxt);
      setText('tune-us', uTxt);
    }
    setText('diag-sensor-health', `${s.lastSensorOkMs ?? '--'} ms / ${s.sensorTimeouts ?? 0} timeouts`);
    setText('diag-nav-failures', `${s.navFailures ?? 0} / ${s.cmdMsg || '--'}`);

    if (s.tray) {
      const trayBadge = s.tray.badge || 'WAITING FOR ITEM';
      const trayBadgeEl = document.getElementById('tray-status-badge');
      if (trayBadgeEl) {
        trayBadgeEl.textContent = trayBadge;
        trayBadgeEl.style.background =
          s.tray.sensorStatus === 'SENSOR ERROR' ? '#991b1b'
            : s.tray.confirmedState === 'ITEM_PRESENT' ? '#166534'
            : '#1e3a5f';
      }
      setText('tray-raw', `${s.tray.raw} (${s.tray.raw === 0 ? 'LOW' : 'HIGH'})`);
      setText('tray-confirmed', s.tray.confirmedState || 'UNKNOWN');
      setText('tray-sensor-status', s.tray.sensorStatus || 'OK');
      setText('tray-delivery-state', s.tray.deliveryState || 'WAITING_FOR_ITEM');
      setText('tune-tray', `raw=${s.tray.raw} | ${s.tray.confirmedState || 'UNKNOWN'}`);
      const buzTxt = (s.tuning && s.tuning.buzEn === false)
        ? 'MUTED'
        : (s.tray.buzzerActive ? 'BEEPING!' : (s.tuning && s.tuning.buzTone ? 'READY (Passive Tone)' : 'READY (Active HIGH)'));
      setText('tray-buzzer-status', buzTxt);
      setText('tune-buzzer', buzTxt);
      [navViews.demo.ids.trayPill, navViews.mapped.ids.trayPill].forEach((pid) => {
        const pill = document.getElementById(pid);
        if (!pill) return;
        pill.textContent = `TRAY: ${s.tray.confirmedState || 'UNKNOWN'}${s.tray.buzzerActive ? ' (BEEP)' : ''}`;
        pill.className = 'badge ' + (
          s.tray.sensorStatus === 'SENSOR ERROR' ? 'badge-err'
            : s.tray.confirmedState === 'ITEM_PRESENT' ? 'badge-hw'
            : 'badge-warn'
        );
      });
      const chkAuto = document.getElementById('chk-auto-return');
      if (chkAuto) chkAuto.checked = Boolean(s.tray.autoReturnEnabled);
    }

    if (s.tuning) {
      if (typeof s.tuning.drvSpd === 'number') {
        currentDriveSpeed = s.tuning.drvSpd;
        if (joystick) joystick.setMaxV(currentDriveSpeed);
      }
      const syncInput = (id, val, isBool = false) => {
        const el = document.getElementById(id);
        if (!el || document.activeElement === el || dirtyTuningIds.has(id) || val === undefined) return;
        if (isBool) el.checked = Boolean(val);
        else el.value = String(val);
      };
      syncInput('tun-min-pwm', s.tuning.minPwm);
      syncInput('tun-kp', Number(s.tuning.kp).toFixed(2));
      syncInput('tun-ki', Number(s.tuning.ki).toFixed(2));
      syncInput('tun-drv-spd', Number(s.tuning.drvSpd).toFixed(2));
      syncInput('tun-map-spd', Number(s.tuning.mapSpd).toFixed(2));
      syncInput('tun-obs-dist', Number(s.tuning.obsDist).toFixed(2));
      syncInput('tun-gyro-gain', Number(s.tuning.gyroGain).toFixed(2));
      syncInput('tun-drift-pen', s.tuning.driftPen);
      syncInput('tun-ir-lvl', s.tuning.irLvl);
      syncInput('tun-l-sign', s.tuning.lSign);
      syncInput('tun-r-sign', s.tuning.rSign);
      syncInput('tun-imu-sign', s.tuning.imuSign);
      syncInput('tun-mot-bal', s.tuning.motBal);
      syncInput('tun-open-loop', s.tuning.openLoop, true);
      syncInput('tun-buz-en', s.tuning.buzEn, true);
      if (s.tuning.buzTone !== undefined) {
        syncInput('tun-buz-tone', s.tuning.buzTone ? '1' : '0');
      }
    }

    if (typeof s.cmdSeq === 'number' && s.cmdSeq > 0 && s.cmdSeq !== updateStatus._lastCmdSeq) {
      updateStatus._lastCmdSeq = s.cmdSeq;
      if (s.cmdMsg) {
        showToast(s.cmdMsg, Boolean(s.cmdOk));
        if (s.cmdOk && (s.cmdMsg.includes('/map.bin') || s.cmdMsg.includes('MAPPING COMPLETED'))) {
          setText('auto-save-status', 'Saved to ESP32 flash (/map.bin)');
          refreshSavedMapsDropdown();
        }
      }
    }
    if (s.hasSavedAutoMap !== undefined) {
      updateEditorAutoBadge(Boolean(s.hasSavedAutoMap), Boolean(s.autoValidRays > 0));
    }

    gyroHistory.push({
      errDeg: Number(s.hErr || 0) * 180 / Math.PI,
      gyroDegS: Number(s.gyroZ || 0) * 180 / Math.PI,
    });
    if (gyroHistory.length > 90) gyroHistory.shift();

    if (s.coreState === 'ARRIVED' && lastNavCoreState !== 'ARRIVED') {
      playCompletionChime();
      showToast(s.deliveryState === 'HOME_ARRIVED' ? 'HOME REACHED' : 'DELIVERY COMPLETED!', true);
    }
    lastNavCoreState = s.coreState || '';

    updateAutoMappingUI(s);
    if (currentTab === 'demo') renderNavView(navViews.demo);
    else if (currentTab === 'mappednav') renderNavView(navViews.mapped);
  }

  // ===========================================================================
  // WEBSOCKET & SSE CONNECTIONS
  // ===========================================================================
  function startHeartbeat() {
    stopHeartbeat();
    heartbeatTimer = setInterval(() => {
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ cmd: 'heartbeat' }));
      }
    }, 150);
  }

  function stopHeartbeat() {
    if (heartbeatTimer) { clearInterval(heartbeatTimer); heartbeatTimer = null; }
  }

  function connectWs() {
    ws = new WebSocket(wsUrl);
    ws.onopen = async () => {
      wsConnected = true;
      const badge = document.getElementById('hdr-conn');
      badge.textContent = 'CONNECTED';
      badge.style.background = '#15803d';
      startHeartbeat();
      ws.send(JSON.stringify({ cmd: 'set_ui_mode', mode: TAB_TO_UI_MODE[currentTab] }));
      ws.send(JSON.stringify({ cmd: 'set_editor_mode', active: currentTab === 'editor' }));
      await loadPersistedWorkspace('demo', false);
      await ensureEsp32NavSynced('demo', null, demoWorkspace ? demoWorkspace.startPose : null);
      await loadPersistedWorkspace('mapped', false);
      if (mappedWorkspace && (mappedWorkspace.tables.length > 0 || mappedWorkspace.terrainCells.some((v) => v !== 0))) {
        await ensureEsp32NavSynced('mapped', null, mappedWorkspace.startPose);
      }
      await refreshSavedMapsDropdown();
      if (currentTab === 'mapping') await fetchSensorMapFromEsp32();
      renderNavView(navViews.demo);
      renderNavView(navViews.mapped);
    };
    ws.onclose = () => {
      wsConnected = false;
      navViews.demo.esp32TableIds = null;
      navViews.mapped.esp32TableIds = null;
      stopHeartbeat();
      if (joystick) {
        joystick.active = false;
        joystick.knob = { x: joystick.canvas.width / 2, y: joystick.canvas.height / 2 };
        joystick.draw();
      }
      const badge = document.getElementById('hdr-conn');
      badge.textContent = 'RECONNECTING';
      badge.style.background = '#d97706';
      renderNavView(navViews.demo);
      renderNavView(navViews.mapped);
      setTimeout(connectWs, 1500);
    };
    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data);
        if (msg.type === 'status') {
          updateStatus(msg);
        } else if (msg.type === 'tables' && Array.isArray(msg.tables)) {
          const target = msg.scope === 'mapped' ? 'mapped' : 'demo';
          navViews[target].esp32TableIds = new Set(msg.tables.map((t) => Number(t.id)));
        } else if (msg.type === 'map_full') {
          // Strict map isolation: sensor WS updates go ONLY to autoRenderer; never touch Robot Demo workspace!
          if (msg.scope !== 'demo' && autoRenderer) {
            autoRenderer.applyFull(msg.meta, msg.cells, Boolean(msg.reset));
            autoRenderer.setTables([]);
            if (currentTab === 'mapping') autoRenderer.render();
          }
        } else if (msg.type === 'map_patch') {
          if (autoRenderer && currentTab === 'mapping') {
            autoRenderer.applyPatches(msg.cells);
            autoRenderer.render();
          }
        }
      } catch (err) {
        appendDiag(`Parse error: ${err}`);
      }
    };
  }

  function connectSseLogs() {
    if (sse || !window.EventSource) return;
    sse = new EventSource('/logs');
    sse.addEventListener('log', (ev) => appendDiag(ev.data));
    sse.onerror = () => appendDiag('[SSE log stream reconnecting]');
  }

  // ===========================================================================
  // SECTION BUTTON LISTENERS
  // ===========================================================================
  document.getElementById('btn-estop').addEventListener('click', () => sendCmd({ cmd: 'estop' }));
  document.getElementById('btn-clear-estop').addEventListener('click', () => sendCmd({ cmd: 'clear_estop', confirm: true }));
  document.getElementById('btn-reset-home').addEventListener('click', () => {
    if (window.confirm('Confirm robot is at Home (0,0,0) and reset localization estimate?')) {
      sendCmd({ cmd: 'reset_home', confirm: true });
    }
  });
  document.getElementById('chk-auto-return').addEventListener('change', (e) => {
    sendCmd({ cmd: 'set_auto_return', enabled: e.target.checked });
  });
  document.getElementById('btn-dash-test-buzzer')?.addEventListener('click', () => sendCmd({ cmd: 'test_buzzer' }));

  // Autonomous Mapping (Mode Select + Map Type Select + Exploration Controls)
  document.getElementById('sel-map-type').addEventListener('change', (e) => {
    const ok = e.target.value === 'fixed' ? window.confirm('Confirm switch to Fixed Map?') : true;
    if (ok) {
      sendCmd({ cmd: 'set_map_type', map_type: e.target.value, confirm: true });
    } else {
      e.target.value = lastKnownMapType;
    }
    e.target.blur();
  });
  document.getElementById('sel-mapping-mode').addEventListener('change', (e) => {
    const mode = e.target.value;
    const ok = mode === 'autonomous'
      ? window.confirm('Start Autonomous Mapping (robot will move and scan surroundings)?')
      : true;
    if (ok) {
      sendCmd({ cmd: 'set_mode', mode, confirm: true });
    } else {
      e.target.value = lastKnownMode;
    }
    e.target.blur();
  });
  document.getElementById('btn-auto-start').addEventListener('click', () => {
    if (window.confirm('Start Autonomous Mapping (robot will move and scan surroundings)?')) {
      sendCmd({ cmd: 'set_mode', mode: 'autonomous', confirm: true });
    }
  });
  document.getElementById('btn-auto-stop').addEventListener('click', () => sendCmd({ cmd: 'set_mode', mode: 'manual', confirm: true }));
  document.getElementById('btn-auto-complete').addEventListener('click', () => sendCmd({ cmd: 'complete_mapping' }));
  document.getElementById('btn-save-map').addEventListener('click', () => {
    if (sendCmd({ cmd: 'save' })) setText('auto-save-status', 'Saving sensor map...');
  });
  document.getElementById('btn-load-map').addEventListener('click', () => {
    sendCmd({ cmd: 'load' });
    setTimeout(fetchSensorMapFromEsp32, 300);
  });
  document.getElementById('btn-clear-map').addEventListener('click', () => {
    if (window.confirm('Clear Autonomous Mapping sensor occupancy grid? (Robot Demo map is unaffected)')) {
      if (sendCmd({ cmd: 'clear_map', confirm: true }) && autoRenderer) {
        autoRenderer.cells.clear();
        autoRenderer.render();
      }
    }
  });

  // Manual Control
  joystick = new window.VirtualJoystick(document.getElementById('joystick-canvas'), (v, omega) => {
    sendCmd({ cmd: 'drive', v, omega });
  });
  document.querySelectorAll('[data-btn-drive]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const [rawV, omega] = btn.dataset.btnDrive.split(',').map(Number);
      const v = rawV === 0 ? 0 : Math.sign(rawV) * currentDriveSpeed;
      sendCmd({ cmd: 'drive', v, omega });
    });
  });
  document.getElementById('btn-drive-stop').addEventListener('click', () => sendCmd({ cmd: 'drive', v: 0, omega: 0 }));
  document.getElementById('btn-scan-now').addEventListener('click', () => sendCmd({ cmd: 'scan' }));
  document.getElementById('btn-return-home').addEventListener('click', () => sendCmd({ cmd: 'return_home' }));
  document.querySelectorAll('[data-servo-trim]').forEach((btn) => {
    btn.addEventListener('click', () => {
      sendCmd({ cmd: 'set_servo_trim', deg: Number(btn.dataset.servoTrim), delta: btn.dataset.servoDelta === '1' });
    });
  });

  // Settings / Bench / Tuning / Logs
  document.getElementById('btn-tune-reset-enc').addEventListener('click', () => sendCmd({ cmd: 'reset_encoders' }));
  document.getElementById('btn-tune-recal-imu').addEventListener('click', () => sendCmd({ cmd: 'recal_imu' }));
  document.getElementById('btn-tune-test-buzzer')?.addEventListener('click', () => sendCmd({ cmd: 'test_buzzer' }));
  const rngServo = document.getElementById('rng-test-servo');
  rngServo.addEventListener('input', () => setText('lbl-test-servo', rngServo.value));
  document.getElementById('btn-test-servo-go').addEventListener('click', () => sendCmd({ cmd: 'test_servo', deg: Number(rngServo.value) }));
  document.getElementById('btn-test-servo-zero').addEventListener('click', () => {
    rngServo.value = '0'; setText('lbl-test-servo', '0'); sendCmd({ cmd: 'test_servo', deg: 0 });
  });

  const rngPwm = document.getElementById('rng-test-pwm');
  rngPwm.addEventListener('input', () => setText('lbl-test-pwm', rngPwm.value));
  document.querySelectorAll('[data-test-motor]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const [side, dirStr] = btn.dataset.testMotor.split(',');
      const signedPwm = Number(rngPwm.value) * Number(dirStr);
      const ms = Number(document.getElementById('sel-test-ms').value || 1500);
      sendCmd({ cmd: 'test_motors', l: (side === 'L' || side === 'B') ? signedPwm : 0, r: (side === 'R' || side === 'B') ? signedPwm : 0, ms, stop: false });
    });
  });
  document.getElementById('btn-test-motor-stop').addEventListener('click', () => sendCmd({ cmd: 'test_motors', l: 0, r: 0, ms: 0, stop: true }));

  ['tun-min-pwm', 'tun-kp', 'tun-ki', 'tun-drv-spd', 'tun-map-spd', 'tun-obs-dist',
    'tun-gyro-gain', 'tun-drift-pen', 'tun-ir-lvl', 'tun-l-sign', 'tun-r-sign',
    'tun-imu-sign', 'tun-mot-bal', 'tun-open-loop', 'tun-buz-en', 'tun-buz-tone'].forEach((id) => {
    const el = document.getElementById(id);
    if (!el) return;
    el.addEventListener('input', () => dirtyTuningIds.add(id));
    el.addEventListener('change', () => dirtyTuningIds.add(id));
  });
  function collectTuning(save) {
    return {
      cmd: 'apply_tuning',
      save: Boolean(save),
      minPwm: Number(document.getElementById('tun-min-pwm').value),
      kp: Number(document.getElementById('tun-kp').value),
      ki: Number(document.getElementById('tun-ki').value),
      drvSpd: Number(document.getElementById('tun-drv-spd').value),
      mapSpd: Number(document.getElementById('tun-map-spd').value),
      obsDist: Number(document.getElementById('tun-obs-dist').value),
      gyroGain: Number(document.getElementById('tun-gyro-gain').value),
      driftPen: Number(document.getElementById('tun-drift-pen').value),
      irLvl: Number(document.getElementById('tun-ir-lvl').value),
      lSign: Number(document.getElementById('tun-l-sign').value),
      rSign: Number(document.getElementById('tun-r-sign').value),
      imuSign: Number(document.getElementById('tun-imu-sign').value),
      motBal: Number(document.getElementById('tun-mot-bal').value),
      openLoop: document.getElementById('tun-open-loop').checked,
      buzEn: document.getElementById('tun-buz-en') ? document.getElementById('tun-buz-en').checked : true,
      buzTone: document.getElementById('tun-buz-tone') ? (document.getElementById('tun-buz-tone').value === '1') : false,
    };
  }
  document.getElementById('btn-tun-apply').addEventListener('click', () => { dirtyTuningIds.clear(); sendCmd(collectTuning(false)); });
  document.getElementById('btn-tun-save').addEventListener('click', () => { dirtyTuningIds.clear(); sendCmd(collectTuning(true)); });
  document.getElementById('btn-tun-reset').addEventListener('click', () => {
    if (window.confirm('Reset tuning parameters to defaults?')) { dirtyTuningIds.clear(); sendCmd({ cmd: 'reset_tuning' }); }
  });
  document.getElementById('sel-log-profile').addEventListener('change', (e) => sendCmd({ cmd: 'set_log_profile', profile: e.target.value }));
  document.getElementById('btn-set-session').addEventListener('click', () => sendCmd({ cmd: 'set_session_name', name: document.getElementById('inp-session-name').value }));
  document.getElementById('btn-mark').addEventListener('click', () => sendCmd({ cmd: 'mark', note: document.getElementById('inp-mark-note').value }));

  // ===========================================================================
  // MAP EDITOR, ROBOT DEMO & MAPPED TABLE NAV WIRING
  // ===========================================================================
  if (demoWorkspace && mappedWorkspace && E) {
    loadPersistedWorkspace('demo', false);
    loadPersistedWorkspace('mapped', false);
    refreshSavedMapsDropdown();
    updateEditorBanner();

    const syncEditorTargetUi = () => {
      const edView = activeEditorView();
      populateDimensionInputs();
      populateObjectProperties();
      renderNavTableGrid(edView);
      renderNavView(edView);
      renderEditorView();
    };

    const selEdTarget = document.getElementById('sel-editor-target');
    if (selEdTarget) {
      selEdTarget.addEventListener('change', async (e) => {
        switchEditorTarget(e.target.value);
        syncEditorTargetUi();
        if (editorTarget === 'mapped' &&
            mappedWorkspace.tables.length === 0 &&
            !mappedWorkspace.terrainCells.some((v) => v !== 0) &&
            wsConnected) {
          await loadAutonomousMapIntoEditor({ preferFlash: true, quietIfMissing: true });
        }
        showToast(
          editorTarget === 'mapped'
            ? 'Editor switched to Mapped Table Nav (Autonomous Map)'
            : 'Editor switched to Robot Demo (Restaurant Map)',
          true
        );
      });
    }

    async function loadAutonomousMapIntoEditor({ preferFlash = true, preferLive = false, quietIfMissing = false } = {}) {
      if (!window.location || !window.location.protocol.startsWith('http')) {
        showToast('Connect to ESP32-S3 AP to load the saved Autonomous Map');
        return false;
      }
      try {
        let data = null;
        let sourceLabel = 'flash (/map.bin)';
        if (!preferLive && preferFlash) {
          const rSaved = await fetch('/api/auto_map_saved', { cache: 'no-store' });
          if (rSaved.ok) {
            data = await rSaved.json();
          }
        }
        if (!data) {
          const rLive = await fetch('/api/auto_map', { cache: 'no-store' });
          if (rLive.ok) {
            const liveJson = await rLive.json();
            const liveHasCells = Array.isArray(liveJson.rle) && liveJson.rle.some((p) => Number(p[0]) !== 0);
            if (liveHasCells || preferLive) {
              data = liveJson;
              sourceLabel = 'live sensor map';
            }
          }
        }
        if (!data) {
          if (!quietIfMissing) {
            showToast('No saved or scanned Autonomous Map found yet. Run Autonomous Mapping & Save Sensor Map first.');
          }
          return false;
        }
        switchEditorTarget('mapped');
        const res = mappedWorkspace.importOccupancyRle(data, {
          name: 'Autonomous Mapped Floor',
          keepTables: false,
        });
        if (!res.ok) {
          showToast(`Import failed: ${res.error}`);
          return false;
        }
        navViews.mapped.selectedTableId = null;
        navViews.mapped.previewPath = null;
        navViews.mapped.mapDirtyForEsp32 = true;
        mappedWorkspace.saveLocal();
        populateStartPoseInputs(navViews.mapped, mappedWorkspace.startPose);
        syncEditorTargetUi();
        showToast(
          `Loaded Autonomous Map from ${sourceLabel} (${res.freeCells} free, ${res.occupiedCells} occupied). Edit & save for Mapped Table Nav!`,
          true
        );
        return true;
      } catch (err) {
        if (!quietIfMissing) showToast(`Failed loading Autonomous Map: ${err.message || err}`);
        return false;
      }
    }

    document.getElementById('btn-ed-load-auto-top').addEventListener('click', () => loadAutonomousMapIntoEditor({ preferFlash: true }));
    document.getElementById('btn-ed-load-auto-saved').addEventListener('click', () => loadAutonomousMapIntoEditor({ preferFlash: true }));

    document.getElementById('btn-ed-save-mapped').addEventListener('click', async () => {
      const srcWs = activeEditorWorkspace();
      if (!srcWs) return;
      if (srcWs !== mappedWorkspace) {
        const snapshotData = JSON.parse(srcWs.exportJson());
        snapshotData.name = snapshotData.name || 'Autonomous Mapped Floor';
        mappedWorkspace.loadData(snapshotData, true);
      }
      switchEditorTarget('mapped');
      navViews.mapped.selectedTableId = null;
      navViews.mapped.previewPath = null;
      mappedWorkspace.saveLocal();
      const ok = await syncWorkspaceToEsp32('mapped', { saveToFlash: true, applyStartPose: false });
      populateStartPoseInputs(navViews.mapped, mappedWorkspace.startPose);
      syncEditorTargetUi();
      showToast(
        ok
          ? 'Saved edited Autonomous Map to ESP32 flash for Mapped Table Nav!'
          : 'Saved Mapped Table Nav map locally (connect to ESP32 to write flash)',
        ok
      );
    });

    // Map Editor Tool Selection & Brush UI
    document.querySelectorAll('[data-editor-tool]').forEach((btn) => {
      btn.addEventListener('click', () => {
        activeTool = btn.dataset.editorTool;
        document.querySelectorAll('[data-editor-tool]').forEach((b) => b.classList.toggle('active', b === btn));
        renderEditorView();
      });
    });
    document.getElementById('inp-brush-size').addEventListener('input', updateBrushCmLabel);
    document.getElementById('chk-editor-grid').addEventListener('change', () => renderEditorView());
    document.getElementById('btn-ed-zoom-in').addEventListener('click', () => {
      if (editorRenderer) { editorRenderer.zoom = Math.min(3.0, editorRenderer.zoom * 1.2); renderEditorView(); }
    });
    document.getElementById('btn-ed-zoom-out').addEventListener('click', () => {
      if (editorRenderer) { editorRenderer.zoom = Math.max(0.4, editorRenderer.zoom / 1.2); renderEditorView(); }
    });
    document.getElementById('btn-ed-zoom-reset').addEventListener('click', () => {
      if (editorRenderer) { editorRenderer.resetView(); renderEditorView(); }
    });

    // Dimensions Resampling
    document.getElementById('btn-map-resize').addEventListener('click', () => {
      const wsObj = activeEditorWorkspace();
      const edView = activeEditorView();
      const wm = Number(document.getElementById('inp-map-w-m').value);
      const hm = Number(document.getElementById('inp-map-h-m').value);
      const rcm = Number(document.getElementById('inp-map-res-cm').value);
      if (!Number.isFinite(wm) || !Number.isFinite(hm) || !Number.isFinite(rcm) || wm < 1.5 || hm < 1.5 || rcm < 3) {
        showToast('Invalid map dimensions or resolution'); return;
      }
      const cols = Math.round(wm / (rcm / 100));
      const rows = Math.round(hm / (rcm / 100));
      if (cols * rows > 40000) { showToast(`Grid ${cols}x${rows} exceeds 40,000 cell ESP32 limit`); return; }
      if (!window.confirm(`Resize & resample map to ${wm.toFixed(2)}m × ${hm.toFixed(2)}m @ ${rcm}cm (${cols} × ${rows} cells)? Objects outside bounds will be clamped.`)) {
        populateDimensionInputs(); return;
      }
      wsObj.resizeAndResample(wm, hm, rcm);
      edView.previewPath = null;
      edView.mapDirtyForEsp32 = true;
      syncEditorTargetUi();
      showToast(`Map resampled to ${cols} × ${rows} cells`, true);
    });

    // Table / HOME Properties
    document.getElementById('btn-obj-apply').addEventListener('click', () => {
      const wsObj = activeEditorWorkspace();
      const edView = activeEditorView();
      const obj = wsObj.selectedObject;
      if (!obj) { showToast('Click a table or HOME first'); return; }
      const x = Number(document.getElementById('obj-x').value);
      const y = Number(document.getElementById('obj-y').value);
      const deg = Number(document.getElementById('obj-rot-deg').value || 0);
      const rot = (deg * Math.PI) / 180;
      if (obj.kind === 'home') {
        wsObj.pushUndo();
        wsObj.home.x = Number(E.clamp(x, wsObj.meta.ox + 0.2, wsObj.meta.ox + wsObj.meta.w * wsObj.meta.res - 0.2).toFixed(2));
        wsObj.home.y = Number(E.clamp(y, wsObj.meta.oy + 0.2, wsObj.meta.oy + wsObj.meta.h * wsObj.meta.res - 0.2).toFixed(2));
        wsObj.home.h = Number(E.normalizeAngle(rot).toFixed(3));
        edView.mapDirtyForEsp32 = true;
        syncEditorTargetUi();
        showToast('HOME station updated', true);
        return;
      }
      const res = wsObj.updateTable(obj.id, {
        id: document.getElementById('obj-id').value,
        code: document.getElementById('obj-code').value,
        name: document.getElementById('obj-name').value,
        mx: x,
        my: y,
        w: document.getElementById('obj-w').value,
        h: document.getElementById('obj-h').value,
        rot,
        clearance: document.getElementById('obj-clearance').value,
        color: document.getElementById('obj-color').value,
      }, true);
      edView.mapDirtyForEsp32 = true;
      syncEditorTargetUi();
      if (res && res.warning) showToast(res.warning, false);
      else showToast('Table properties applied', true);
    });

    document.getElementById('btn-obj-delete').addEventListener('click', () => {
      const wsObj = activeEditorWorkspace();
      const edView = activeEditorView();
      const obj = wsObj.selectedObject;
      if (!obj || obj.kind !== 'table') { showToast('Select a table to delete'); return; }
      if (wsObj.deleteTable(obj.id)) {
        if (Number(edView.selectedTableId) === Number(obj.id)) edView.selectedTableId = null;
        edView.previewPath = null;
        edView.mapDirtyForEsp32 = true;
        syncEditorTargetUi();
        showToast('Table deleted', true);
      }
    });

    // Undo / Redo / Save / Load / Export / Import / Reset / Clear
    document.getElementById('btn-ed-undo').addEventListener('click', () => {
      if (activeEditorWorkspace().undo()) {
        activeEditorView().mapDirtyForEsp32 = true;
        syncEditorTargetUi();
      }
    });
    document.getElementById('btn-ed-redo').addEventListener('click', () => {
      if (activeEditorWorkspace().redo()) {
        activeEditorView().mapDirtyForEsp32 = true;
        syncEditorTargetUi();
      }
    });
    document.getElementById('btn-ed-save').addEventListener('click', async () => {
      const wsObj = activeEditorWorkspace();
      wsObj.saveLocal();
      const ok = await syncWorkspaceToEsp32(editorTarget, { saveToFlash: true, applyStartPose: false });
      const label = editorTarget === 'mapped' ? 'Mapped Table Nav map' : 'Restaurant map';
      showToast(ok ? `${label} saved to browser + ESP32 flash!` : 'Saved locally (connect to ESP32 to write flash)', ok);
    });
    document.getElementById('btn-ed-save-as').addEventListener('click', async () => {
      const wsObj = activeEditorWorkspace();
      const defName = wsObj.name || (editorTarget === 'mapped' ? 'mapped_custom' : 'restaurant_custom');
      const name = window.prompt('Save Map As:', defName);
      if (!name || !name.trim()) return;
      wsObj.saveNamedLocal(name.trim());
      const ok = await syncWorkspaceToEsp32(editorTarget, { saveToFlash: false, saveAsName: name.trim(), applyStartPose: false });
      await refreshSavedMapsDropdown();
      showToast(ok ? `Saved "${name.trim()}" to ESP32 & browser` : `Saved "${name.trim()}" locally`, true);
    });
    document.getElementById('btn-ed-load-named').addEventListener('click', async () => {
      const name = document.getElementById('sel-saved-maps').value;
      if (!name) return;
      if (name === '__auto_saved__') {
        await loadAutonomousMapIntoEditor({ preferFlash: true });
        return;
      }
      if (name === '__auto_live__') {
        await loadAutonomousMapIntoEditor({ preferFlash: false, preferLive: true });
        return;
      }
      const wsObj = activeEditorWorkspace();
      const edView = activeEditorView();
      let loaded = false;
      if (wsConnected) {
        try {
          const r = await fetch(`/api/maps/load?name=${encodeURIComponent(name)}`, { cache: 'no-store' });
          if (r.ok) loaded = wsObj.loadData(await r.json(), true).ok;
        } catch (_e) { /* fallback */ }
      }
      if (!loaded) loaded = wsObj.loadNamedLocal(name).ok;
      if (!loaded) {
        const other = (wsObj === demoWorkspace) ? mappedWorkspace : demoWorkspace;
        const raw = other.loadNamedLocal(name);
        if (raw.ok) loaded = wsObj.loadData(JSON.parse(other.exportJson()), true).ok;
      }
      if (loaded) {
        edView.mapDirtyForEsp32 = true; edView.previewPath = null;
        syncEditorTargetUi();
        showToast(`Loaded "${name}" into ${editorTarget === 'mapped' ? 'Mapped Nav' : 'Restaurant Demo'}`, true);
      } else {
        showToast(`Could not load "${name}"`);
      }
    });
    document.getElementById('btn-ed-export').addEventListener('click', () => {
      const wsObj = activeEditorWorkspace();
      const blob = new Blob([wsObj.exportJson()], { type: 'application/json' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = `${(wsObj.name || 'robot_map').replace(/[^a-z0-9_-]/gi, '_')}.json`;
      document.body.appendChild(a); a.click(); a.remove(); URL.revokeObjectURL(url);
      showToast('Exported map JSON', true);
    });
    const fileImport = document.getElementById('file-ed-import');
    document.getElementById('btn-ed-import').addEventListener('click', () => fileImport.click());
    fileImport.addEventListener('change', () => {
      const f = fileImport.files && fileImport.files[0];
      if (!f) return;
      const reader = new FileReader();
      reader.onload = () => {
        const wsObj = activeEditorWorkspace();
        const edView = activeEditorView();
        const res = wsObj.importJson(String(reader.result || ''));
        if (!res.ok) { showToast(`Import rejected: ${res.error}`); return; }
        edView.mapDirtyForEsp32 = true; edView.previewPath = null;
        populateStartPoseInputs(edView, wsObj.startPose);
        syncEditorTargetUi();
        showToast('Imported & validated map JSON', true);
      };
      reader.readAsText(f);
      fileImport.value = '';
    });
    document.getElementById('btn-ed-reset-default').addEventListener('click', () => {
      const wsObj = activeEditorWorkspace();
      const edView = activeEditorView();
      if (editorTarget === 'mapped') {
        if (!window.confirm('Clear tables & reset Mapped Table Nav workspace to blank grid? (Use "Add Autonomous Mapped Map" to re-import flash scan)')) return;
        wsObj.pushUndo();
        wsObj.loadDefaultOrSaved(true);
      } else {
        if (!window.confirm('Reset Map Editor to default restaurant layout (T1–T6)?')) return;
        wsObj.pushUndo();
        wsObj.loadData(E.createDefaultRestaurantMap(), false);
      }
      edView.selectedTableId = null; edView.previewPath = null; edView.mapDirtyForEsp32 = true;
      syncEditorTargetUi();
      showToast(editorTarget === 'mapped' ? 'Reset Mapped Table Nav workspace' : 'Reset to default restaurant map', true);
    });
    document.getElementById('btn-ed-clear-map').addEventListener('click', () => {
      const wsObj = activeEditorWorkspace();
      const edView = activeEditorView();
      if (!window.confirm('Clear all interior obstacles, walls, and tables from the active editor map?')) return;
      wsObj.clearAll(true); edView.selectedTableId = null; edView.previewPath = null; edView.mapDirtyForEsp32 = true;
      syncEditorTargetUi();
      showToast('Active editor map cleared', true);
    });

    // Interactive Map Editor Canvas Pointer Events (Mouse + Touch + Hover Preview + Straight Wall / Rect / Pan)
    if (editorCanvas && editorRenderer) {
      let dragging = false;
      let dragMode = null; // 'paint' | 'line' | 'rect' | 'pan' | 'table' | 'home'
      let dragStartPt = null;
      let lastPaintPt = null;
      let panStartClient = null;
      let panStartOffset = null;
      let dragObjId = null;

      editorCanvas.addEventListener('pointerdown', (ev) => {
        editorCanvas.setPointerCapture(ev.pointerId);
        const wsObj = activeEditorWorkspace();
        const edView = activeEditorView();
        const wpt = editorRenderer.screenToWorld(ev.clientX, ev.clientY);
        const brushSize = Math.max(1, Number(document.getElementById('inp-brush-size')?.value || 2));
        const eraseTo = document.getElementById('sel-erase-to')?.value || 'free';

        if (activeTool === 'pan') {
          dragging = true; dragMode = 'pan';
          panStartClient = { x: ev.clientX, y: ev.clientY };
          panStartOffset = { x: editorRenderer.panX, y: editorRenderer.panY };
          return;
        }
        if (activeTool === 'select') {
          const hit = wsObj.hitTestObject(wpt.x, wpt.y, 0.36);
          if (hit) {
            wsObj.pushUndo();
            wsObj.selectedObject = { kind: hit.kind, id: hit.id };
            dragMode = hit.kind; dragObjId = hit.id; dragging = true;
            populateObjectProperties(); renderEditorView();
          } else {
            wsObj.selectedObject = null; populateObjectProperties(); renderEditorView();
          }
          return;
        }
        if (activeTool === 'table') {
          const res = wsObj.addTableAt(wpt.x, wpt.y);
          edView.selectedTableId = res.table.id; edView.mapDirtyForEsp32 = true;
          populateObjectProperties(); renderNavTableGrid(edView); renderEditorView();
          if (res.warning) showToast(res.warning, false);
          else showToast(`Added ${res.table.code}`, true);
          return;
        }
        if (activeTool === 'wall_line') {
          dragging = true; dragMode = 'line'; dragStartPt = wpt;
          renderEditorView({ kind: 'line', x0: wpt.x, y0: wpt.y, x1: wpt.x, y1: wpt.y, radiusCells: brushSize });
          return;
        }
        if (activeTool === 'rect_obstacle') {
          dragging = true; dragMode = 'rect'; dragStartPt = wpt;
          renderEditorView({ kind: 'rect', x0: wpt.x, y0: wpt.y, x1: wpt.x, y1: wpt.y });
          return;
        }

        // Continuous paint brush: obstacle / eraser / free
        wsObj.pushUndo();
        dragging = true; dragMode = 'paint'; lastPaintPt = wpt;
        wsObj.paintBrush(wpt.x, wpt.y, activeTool, brushSize, eraseTo);
        edView.mapDirtyForEsp32 = true;
        renderEditorView({ kind: 'brush', wx: wpt.x, wy: wpt.y, radiusCells: brushSize, tool: activeTool, eraseTo });
      });

      editorCanvas.addEventListener('pointermove', (ev) => {
        const wsObj = activeEditorWorkspace();
        const edView = activeEditorView();
        const wpt = editorRenderer.screenToWorld(ev.clientX, ev.clientY);
        const brushSize = Math.max(1, Number(document.getElementById('inp-brush-size')?.value || 2));
        const eraseTo = document.getElementById('sel-erase-to')?.value || 'free';

        if (!dragging) {
          if (activeTool === 'obstacle' || activeTool === 'eraser' || activeTool === 'free') {
            renderEditorView({ kind: 'brush', wx: wpt.x, wy: wpt.y, radiusCells: brushSize, tool: activeTool, eraseTo });
          }
          return;
        }
        if (dragMode === 'pan' && panStartClient) {
          const rect = editorCanvas.getBoundingClientRect();
          const sx = editorCanvas.width / Math.max(1, rect.width);
          const sy = editorCanvas.height / Math.max(1, rect.height);
          editorRenderer.panX = panStartOffset.x + (ev.clientX - panStartClient.x) * sx;
          editorRenderer.panY = panStartOffset.y + (ev.clientY - panStartClient.y) * sy;
          renderEditorView();
        } else if (dragMode === 'paint') {
          wsObj.paintLine(lastPaintPt.x, lastPaintPt.y, wpt.x, wpt.y, activeTool, brushSize, eraseTo);
          lastPaintPt = wpt; edView.mapDirtyForEsp32 = true;
          renderEditorView({ kind: 'brush', wx: wpt.x, wy: wpt.y, radiusCells: brushSize, tool: activeTool, eraseTo });
        } else if (dragMode === 'line' && dragStartPt) {
          renderEditorView({ kind: 'line', x0: dragStartPt.x, y0: dragStartPt.y, x1: wpt.x, y1: wpt.y, radiusCells: brushSize });
        } else if (dragMode === 'rect' && dragStartPt) {
          renderEditorView({ kind: 'rect', x0: dragStartPt.x, y0: dragStartPt.y, x1: wpt.x, y1: wpt.y });
        } else if (dragMode === 'table') {
          wsObj.updateTable(dragObjId, { mx: wpt.x, my: wpt.y }, false);
          edView.mapDirtyForEsp32 = true; populateObjectProperties(); renderEditorView();
        } else if (dragMode === 'home') {
          wsObj.home.x = Number(E.clamp(wpt.x, wsObj.meta.ox + 0.2, wsObj.meta.ox + wsObj.meta.w * wsObj.meta.res - 0.2).toFixed(2));
          wsObj.home.y = Number(E.clamp(wpt.y, wsObj.meta.oy + 0.2, wsObj.meta.oy + wsObj.meta.h * wsObj.meta.res - 0.2).toFixed(2));
          edView.mapDirtyForEsp32 = true; populateObjectProperties(); renderEditorView();
        }
      });

      const endEditorDrag = (ev) => {
        if (!dragging) return;
        const wsObj = activeEditorWorkspace();
        const edView = activeEditorView();
        const wpt = editorRenderer.screenToWorld(ev.clientX, ev.clientY);
        const brushSize = Math.max(1, Number(document.getElementById('inp-brush-size')?.value || 2));
        if (dragMode === 'line' && dragStartPt) {
          wsObj.pushUndo();
          wsObj.paintLine(dragStartPt.x, dragStartPt.y, wpt.x, wpt.y, 'wall_line', brushSize);
          edView.mapDirtyForEsp32 = true;
        } else if (dragMode === 'rect' && dragStartPt) {
          wsObj.pushUndo();
          wsObj.paintRect(dragStartPt.x, dragStartPt.y, wpt.x, wpt.y, 'rect_obstacle');
          edView.mapDirtyForEsp32 = true;
        }
        dragging = false; dragMode = null; dragStartPt = null; lastPaintPt = null;
        renderEditorView();
      };
      editorCanvas.addEventListener('pointerup', endEditorDrag);
      editorCanvas.addEventListener('pointercancel', endEditorDrag);
      editorCanvas.addEventListener('pointerleave', () => { if (!dragging) renderEditorView(null); });
    }

    // Shared Wiring for Robot Demo AND Mapped Table Nav Views
    function wireNavView(view) {
      if (!view || !view.workspace) return;
      const wsObj = view.workspace;
      const ids = view.ids;

      document.getElementById(ids.btnLoad)?.addEventListener('click', async () => {
        const fromFlash = await loadPersistedWorkspace(view.target, false);
        view.previewPath = null;
        renderNavView(view);
        if (view.target === 'mapped') {
          showToast(
            fromFlash
              ? 'Reloaded saved Mapped Table Nav map from ESP32 flash'
              : 'No saved Mapped Table Nav map on flash yet — click "Load Map from Map Editor" or save in Map Editor',
            fromFlash
          );
        } else {
          showToast('Loaded saved Restaurant Map', true);
        }
      });

      document.getElementById(ids.btnFind)?.addEventListener('click', async () => {
        if (view.selectedTableId === null) return;
        const tbl = wsObj.tables.find((t) => Number(t.id) === Number(view.selectedTableId));
        if (!tbl) return;
        const start = getEffectiveStartPose(view);
        view.previewPath = E.planAStar(wsObj.cells, wsObj.meta, start, { x: tbl.sx, y: tbl.sy });
        view.previewPath.isReturnHome = false;
        await ensureEsp32NavSynced(view.target, tbl.id);
        if (wsConnected) sendCmd({ cmd: 'plan_table', table_id: tbl.id, scope: view.scope });
        renderNavView(view);
        if (!view.previewPath.found) showToast(`NO PATH to ${tbl.code}: ${view.previewPath.reason}`);
        else showToast(`A* Path Planned (${view.previewPath.distanceM.toFixed(2)} m)`, true);
      });

      document.getElementById(ids.btnStart)?.addEventListener('click', async () => {
        if (view.selectedTableId === null) return;
        const tbl = wsObj.tables.find((t) => Number(t.id) === Number(view.selectedTableId));
        const label = tbl ? (tbl.name || tbl.code) : `T${view.selectedTableId}`;
        const speedCap = Number(document.getElementById(ids.selSpeed)?.value || E.SAFE_EXP_SPEED_MPS);
        const requireIr = Boolean(document.getElementById(ids.chkRequireIr)?.checked);
        if (!window.confirm(`Confirm physical robot movement to ${label} at max ${speedCap.toFixed(2)} m/s?`)) {
          return;
        }
        await ensureEsp32NavSynced(view.target, view.selectedTableId);
        sendCmd({ cmd: 'goto', table_id: view.selectedTableId, expo: !requireIr, maxSpeed: speedCap, scope: view.scope });
      });

      document.getElementById(ids.btnStop)?.addEventListener('click', () => {
        sendCmd({ cmd: 'pause' });
        sendCmd({ cmd: 'drive', v: 0, omega: 0 });
      });

      document.getElementById(ids.btnHome)?.addEventListener('click', async () => {
        const speedCap = Number(document.getElementById(ids.selSpeed)?.value || E.SAFE_EXP_SPEED_MPS);
        if (!window.confirm(`Confirm physical Return Home movement at max ${speedCap.toFixed(2)} m/s?`)) return;
        await ensureEsp32NavSynced(view.target, null);
        view.previewPath = E.planAStar(wsObj.cells, wsObj.meta, getEffectiveStartPose(view), wsObj.home);
        view.previewPath.isReturnHome = true;
        sendCmd({ cmd: 'return_home', maxSpeed: speedCap, scope: view.scope });
        renderNavView(view);
      });

      document.getElementById(ids.btnReset)?.addEventListener('click', () => {
        sendCmd({ cmd: 'pause' });
        sendCmd({ cmd: 'drive', v: 0, omega: 0 });
        const p = wsObj.startPose || { x: 0, y: view.defaultStartY, h: Math.PI / 2 };
        if (wsConnected) sendCmd({ cmd: 'set_start_pose', x: p.x, y: p.y, h: p.h, confirm: true });
        view.selectedTableId = null; view.previewPath = null; gyroHistory = [];
        renderNavTableGrid(view); renderNavView(view);
        showToast('Pose & route reset', true);
      });

      document.getElementById(ids.btnPickStart)?.addEventListener('click', () => {
        view.pickingStartPose = !view.pickingStartPose;
        showToast(view.pickingStartPose ? 'Click map to set Starting Pose (X, Y)' : 'Cancelled start pick', true);
      });

      document.getElementById(ids.btnPoseHome)?.addEventListener('click', () => {
        populateStartPoseInputs(view, wsObj.home);
      });

      document.getElementById(ids.btnApplyPose)?.addEventListener('click', () => {
        const x = Number(document.getElementById(ids.inpStartX)?.value);
        const y = Number(document.getElementById(ids.inpStartY)?.value);
        const deg = Number(document.getElementById(ids.inpStartDeg)?.value);
        const h = (deg * Math.PI) / 180;
        if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(h)) {
          showToast('Enter valid numeric X, Y, Heading values'); return;
        }
        wsObj.startPose = { x, y, h };
        wsObj.saveLocal();
        if (wsConnected) sendCmd({ cmd: 'set_start_pose', x, y, h, confirm: true });
        view.previewPath = null; renderNavView(view);
        showToast(`Robot start pose calibrated (${x.toFixed(2)}, ${y.toFixed(2)}, ${deg}°)`, true);
      });

      if (view.mapCanvas && view.renderer) {
        view.mapCanvas.addEventListener('click', (ev) => {
          const wpt = view.renderer.screenToWorld(ev.clientX, ev.clientY);
          if (view.pickingStartPose) {
            view.pickingStartPose = false;
            const xEl = document.getElementById(ids.inpStartX);
            const yEl = document.getElementById(ids.inpStartY);
            if (xEl) xEl.value = wpt.x.toFixed(2);
            if (yEl) yEl.value = wpt.y.toFixed(2);
            wsObj.startPose.x = Number(wpt.x.toFixed(2));
            wsObj.startPose.y = Number(wpt.y.toFixed(2));
            renderNavView(view);
            showToast(`Picked (${wpt.x.toFixed(2)}, ${wpt.y.toFixed(2)}) — press Apply Pose to Robot`, true);
            return;
          }
          const hit = wsObj.hitTestObject(wpt.x, wpt.y, 0.36);
          if (hit && hit.kind === 'table') selectNavTable(view, hit.id);
        });
      }
    }

    wireNavView(navViews.demo);
    wireNavView(navViews.mapped);

    document.getElementById('btn-mnav-load-editor')?.addEventListener('click', async () => {
      const srcWs = activeEditorWorkspace();
      if (!srcWs) return;
      if (srcWs !== mappedWorkspace) {
        const snapshotData = JSON.parse(srcWs.exportJson());
        snapshotData.name = snapshotData.name || 'Autonomous Mapped Floor';
        mappedWorkspace.loadData(snapshotData, true);
      }
      switchEditorTarget('mapped');
      const mView = navViews.mapped;
      if (mView.selectedTableId !== null && !mappedWorkspace.tables.some((t) => Number(t.id) === Number(mView.selectedTableId))) {
        mView.selectedTableId = null;
      }
      mView.previewPath = null;
      mView.mapDirtyForEsp32 = true;
      mappedWorkspace.saveLocal();
      populateStartPoseInputs(mView, mappedWorkspace.startPose);
      renderNavTableGrid(mView);
      renderNavView(mView);
      const ok = await syncWorkspaceToEsp32('mapped', { saveToFlash: true, applyStartPose: false });
      showToast(
        ok
          ? `Loaded edited map & ${mappedWorkspace.tables.length} tables from Map Editor (synced to ESP32)`
          : `Loaded edited map & ${mappedWorkspace.tables.length} tables from Map Editor locally`,
        true
      );
    });
  }

  if (window.location.host) connectWs();
  document.getElementById('hdr-conn').style.background = '#64748b';
})();
)WEBASSET";

static const char WEB_MAP_RENDERER_JS[] PROGMEM = R"WEBASSET(// Local occupancy-grid canvas renderer with world-coordinate alignment,
// table markers/stop poses, active path, frontier target, and zoom/pan support.
window.MapRenderer = class MapRenderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.zoom = 1.0;
    this.panX = 0;
    this.panY = 0;
    this.pose = { x: 0, y: 0, h: 0 };
    this.meta = { w: 60, h: 80, res: 0.05, ox: -1.5, oy: -2.0 };
    this.cells = new Map();
    this.tables = [];
    this.path = [];
    this.frontier = { active: false, x: 0, y: 0 };
    this.selectedTableId = null;
    this.homeStation = null;
    this.startMarker = null;
    this.goalMarker = null;
    this.obstaclesMeta = [];
    this.pathColor = '#22c55e';
    this.showGrid = false;
    this.selectedObject = null;
    this.isEditorMode = false;
    this.hoverPreview = null;
    this.lastDrawScale = { ppm: 120 };
  }

  setExpoExtras(extras = {}) {
    if ('selectedTableId' in extras) this.selectedTableId = extras.selectedTableId;
    if ('homeStation' in extras) this.homeStation = extras.homeStation;
    if ('startMarker' in extras) this.startMarker = extras.startMarker;
    if ('goalMarker' in extras) this.goalMarker = extras.goalMarker;
    if ('obstaclesMeta' in extras) this.obstaclesMeta = Array.isArray(extras.obstaclesMeta) ? extras.obstaclesMeta : [];
    if ('pathColor' in extras && extras.pathColor) this.pathColor = extras.pathColor;
    if ('showGrid' in extras) this.showGrid = Boolean(extras.showGrid);
    if ('selectedObject' in extras) this.selectedObject = extras.selectedObject;
    if ('isEditorMode' in extras) this.isEditorMode = Boolean(extras.isEditorMode);
    if ('hoverPreview' in extras) this.hoverPreview = extras.hoverPreview;
  }

  setHoverPreview(preview) {
    this.hoverPreview = preview;
  }

  resetView() {
    this.zoom = 1.0;
    this.panX = 0;
    this.panY = 0;
  }

  applyInt8Array(meta, arr) {
    if (meta) this.setMeta(meta);
    this.cells.clear();
    if (!arr) return;
    const w = this.meta.w;
    for (let i = 0; i < arr.length; i++) {
      const v = arr[i];
      if (v !== 0) {
        const gx = i % w;
        const gy = Math.floor(i / w);
        this.cells.set(`${gx},${gy}`, v);
      }
    }
  }

  screenToWorld(clientX, clientY) {
    const rect = this.canvas.getBoundingClientRect();
    const scaleX = this.canvas.width / Math.max(1, rect.width);
    const scaleY = this.canvas.height / Math.max(1, rect.height);
    const cx = (clientX - rect.left) * scaleX;
    const cy = (clientY - rect.top) * scaleY;
    const ppm = 120;
    const px = (cx - (this.canvas.width / 2 + this.panX)) / this.zoom;
    const py = (cy - (this.canvas.height / 2 + this.panY)) / this.zoom;
    return { x: px / ppm, y: -py / ppm };
  }

  setMeta(meta) {
    if (!meta || typeof meta.res !== 'number' || meta.res <= 0) return;
    this.meta = {
      w: Number(meta.w) || this.meta.w,
      h: Number(meta.h) || this.meta.h,
      res: Number(meta.res) || 0.05,
      ox: Number(meta.ox ?? -1.5),
      oy: Number(meta.oy ?? -2.0),
    };
  }

  setPose(pose) {
    if (pose) this.pose = pose;
  }

  setTables(tables) {
    if (Array.isArray(tables)) this.tables = tables;
  }

  setPath(path) {
    this.path = Array.isArray(path) ? path : [];
  }

  setFrontier(frontier) {
    if (frontier && typeof frontier.active === 'boolean') {
      this.frontier = frontier;
    } else {
      this.frontier = { active: false, x: 0, y: 0 };
    }
  }

  applyFull(meta, cells, reset) {
    if (reset) this.cells.clear();
    if (meta) this.setMeta(meta);
    this.applyPatches(cells);
  }

  applyPatches(patches) {
    if (!Array.isArray(patches)) return;
    for (const p of patches) {
      if (p.v === 0) this.cells.delete(`${p.gx},${p.gy}`);
      else this.cells.set(`${p.gx},${p.gy}`, p.v);
    }
  }

  render() {
    const { ctx, canvas, meta } = this;
    const ppm = 120; // pixels per metre (0.05 m cell = 6 px)
    const cellPx = meta.res * ppm;

    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.save();
    ctx.translate(canvas.width / 2 + this.panX, canvas.height / 2 + this.panY);
    ctx.scale(this.zoom, this.zoom);

    // Draw unknown map bounds background so FREE vs OCCUPIED vs UNKNOWN are clearly distinct
    const mapLeftPx = meta.ox * ppm;
    const mapTopPx = -(meta.oy + meta.h * meta.res) * ppm;
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(mapLeftPx, mapTopPx, meta.w * cellPx, meta.h * cellPx);
    ctx.strokeStyle = '#334155';
    ctx.lineWidth = 1;
    ctx.strokeRect(mapLeftPx, mapTopPx, meta.w * cellPx, meta.h * cellPx);

    // Draw known cells using exact grid origin/resolution (world y-up -> canvas y-down)
    for (const [k, v] of this.cells.entries()) {
      const [gx, gy] = k.split(',').map(Number);
      const wx = meta.ox + gx * meta.res;
      const wy = meta.oy + (gy + 1) * meta.res;
      ctx.fillStyle = v >= 90 ? '#991b1b'
        : v >= 20 ? '#ef4444'
        : v > 0 ? '#f97316'
        : v <= -15 ? '#2563eb'
        : v < 0 ? '#1e3a8a'
        : '#0f172a';
      ctx.fillRect(wx * ppm, -wy * ppm, cellPx, cellPx);
    }

    // Optional grid lines for Map Editor alignment
    if (this.showGrid) {
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
      ctx.lineWidth = 0.6;
      ctx.beginPath();
      for (let gx = 0; gx <= meta.w; gx++) {
        const px = (meta.ox + gx * meta.res) * ppm;
        ctx.moveTo(px, mapTopPx);
        ctx.lineTo(px, mapTopPx + meta.h * cellPx);
      }
      for (let gy = 0; gy <= meta.h; gy++) {
        const py = -(meta.oy + gy * meta.res) * ppm;
        ctx.moveTo(mapLeftPx, py);
        ctx.lineTo(mapLeftPx + meta.w * cellPx, py);
      }
      ctx.stroke();
    }

    // Optional labeled restaurant obstacles
    if (this.obstaclesMeta.length > 0) {
      ctx.font = 'bold 9px sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      for (const o of this.obstaclesMeta) {
        const cx = ((o.xMin + o.xMax) * 0.5) * ppm;
        const cy = -((o.yMin + o.yMax) * 0.5) * ppm;
        ctx.fillStyle = '#fef2f2';
        ctx.fillText(o.label || '', cx, cy);
      }
      ctx.textAlign = 'start';
      ctx.textBaseline = 'alphabetic';
    }

    // Optional Home / Charging Station pad
    if (this.homeStation) {
      const hx = this.homeStation.x * ppm;
      const hy = -this.homeStation.y * ppm;
      const homeSel = this.selectedObject && this.selectedObject.kind === 'home';
      ctx.fillStyle = '#065f46';
      ctx.strokeStyle = homeSel ? '#facc15' : '#34d399';
      ctx.lineWidth = homeSel ? 3 : 2;
      ctx.fillRect(hx - 14, hy - 14, 28, 28);
      ctx.strokeRect(hx - 14, hy - 14, 28, 28);
      const hh = Number(this.homeStation.h || 0);
      ctx.beginPath();
      ctx.moveTo(hx, hy);
      ctx.lineTo(hx + Math.cos(hh) * 14, hy - Math.sin(hh) * 14);
      ctx.stroke();
      ctx.fillStyle = '#a7f3d0';
      ctx.font = 'bold 9px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('HOME', hx, hy + 24);
      ctx.textAlign = 'start';
    }

    // Origin crosshair (0, 0)
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(-10, 0); ctx.lineTo(10, 0);
    ctx.moveTo(0, -10); ctx.lineTo(0, 10);
    ctx.stroke();

    // Planned A* path
    if (this.path.length > 1) {
      ctx.strokeStyle = this.pathColor || '#22c55e';
      ctx.lineWidth = 3;
      ctx.beginPath();
      this.path.forEach((pt, idx) => {
        const x = Array.isArray(pt) ? pt[0] : pt.x;
        const y = Array.isArray(pt) ? pt[1] : pt.y;
        const px = x * ppm;
        const py = -y * ppm;
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.fillStyle = this.pathColor || '#22c55e';
      for (const pt of this.path) {
        const x = Array.isArray(pt) ? pt[0] : pt.x;
        const y = Array.isArray(pt) ? pt[1] : pt.y;
        ctx.beginPath();
        ctx.arc(x * ppm, -y * ppm, 2.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // Optional Start & Destination markers
    if (this.startMarker) {
      const sx = this.startMarker.x * ppm;
      const sy = -this.startMarker.y * ppm;
      ctx.fillStyle = '#4ade80';
      ctx.beginPath();
      ctx.arc(sx, sy, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = '#dcfce7';
      ctx.font = 'bold 9px sans-serif';
      ctx.fillText('START', sx + 7, sy + 3);
    }
    if (this.goalMarker) {
      const gx = this.goalMarker.x * ppm;
      const gy = -this.goalMarker.y * ppm;
      ctx.strokeStyle = '#facc15';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(gx, gy, 9, 0, Math.PI * 2);
      ctx.stroke();
    }

    // Active frontier target
    if (this.frontier && this.frontier.active) {
      const fx = this.frontier.x * ppm;
      const fy = -this.frontier.y * ppm;
      ctx.strokeStyle = '#facc15';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(fx - 6, fy - 6); ctx.lineTo(fx + 6, fy + 6);
      ctx.moveTo(fx + 6, fy - 6); ctx.lineTo(fx - 6, fy + 6);
      ctx.stroke();
    }

    // Tables: rotated rectangular body + safe stopping point (circle + arrow)
    ctx.font = 'bold 11px sans-serif';
    for (const t of this.tables) {
      const isSelected = (this.selectedTableId !== null && Number(this.selectedTableId) === Number(t.id)) ||
        (this.selectedObject && this.selectedObject.kind === 'table' && Number(this.selectedObject.id) === Number(t.id));
      const mx = Number(t.mx ?? t.sx) * ppm;
      const my = -Number(t.my ?? t.sy) * ppm;
      const sx = Number(t.sx) * ppm;
      const sy = -Number(t.sy) * ppm;
      const sh = Number(t.sh || 0);
      const tw = Math.max(0.15, Number(t.w || 0.30)) * ppm;
      const th = Math.max(0.15, Number(t.h || 0.30)) * ppm;
      const trot = Number(t.rot || 0);

      ctx.strokeStyle = isSelected ? '#facc15' : '#38bdf8';
      ctx.lineWidth = isSelected ? 2 : 1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(mx, my);
      ctx.lineTo(sx, sy);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.save();
      ctx.translate(mx, my);
      ctx.rotate(-trot);
      if (this.isEditorMode) {
        const cl = Math.max(0.14, Number(t.clearance ?? 0.19)) * ppm;
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.35)';
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 3]);
        ctx.strokeRect(-tw / 2 - cl, -th / 2 - cl, tw + 2 * cl, th + 2 * cl);
        ctx.setLineDash([]);
      }
      if (isSelected) {
        ctx.strokeStyle = '#facc15';
        ctx.lineWidth = 2.5;
        ctx.strokeRect(-tw / 2 - 4, -th / 2 - 4, tw + 8, th + 8);
      }
      ctx.fillStyle = isSelected ? '#facc15' : (t.color || '#f59e0b');
      ctx.fillRect(-tw / 2, -th / 2, tw, th);
      ctx.strokeStyle = '#0f172a';
      ctx.lineWidth = 1.5;
      ctx.strokeRect(-tw / 2, -th / 2, tw, th);
      ctx.restore();

      ctx.fillStyle = '#0f172a';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(t.code || `T${t.id}`, mx, my);
      ctx.textAlign = 'start';
      ctx.textBaseline = 'alphabetic';

      ctx.fillStyle = isSelected ? '#facc15' : '#38bdf8';
      ctx.beginPath();
      ctx.arc(sx, sy, 4, 0, Math.PI * 2);
      ctx.fill();
      ctx.beginPath();
      ctx.moveTo(sx, sy);
      ctx.lineTo(sx + Math.cos(sh) * 9, sy - Math.sin(sh) * 9);
      ctx.strokeStyle = isSelected ? '#facc15' : '#38bdf8';
      ctx.stroke();
    }

    // Robot pose marker with heading arrow
    const rx = (this.pose.x || 0) * ppm;
    const ry = -(this.pose.y || 0) * ppm;
    const h = this.pose.h || 0;
    ctx.fillStyle = '#f8fafc';
    ctx.beginPath();
    ctx.arc(rx, ry, 7, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(rx + Math.cos(h) * 14, ry - Math.sin(h) * 14);
    ctx.stroke();

    // Live Map Editor hover / rubber-band tool preview
    if (this.hoverPreview && this.isEditorMode) {
      const hp = this.hoverPreview;
      if (hp.kind === 'brush') {
        const radM = Math.max(0.5, Number(hp.radiusCells || 1) * 0.5) * meta.res;
        ctx.strokeStyle = hp.tool === 'free' ? '#38bdf8' : hp.tool === 'eraser' ? '#94a3b8' : '#f87171';
        ctx.fillStyle = hp.tool === 'free' ? 'rgba(56,189,248,0.18)' : hp.tool === 'eraser' ? 'rgba(148,163,184,0.18)' : 'rgba(248,113,113,0.22)';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(hp.wx * ppm, -hp.wy * ppm, radM * ppm, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      } else if (hp.kind === 'line') {
        ctx.strokeStyle = '#f87171';
        ctx.lineWidth = Math.max(2, Number(hp.radiusCells || 2) * cellPx);
        ctx.globalAlpha = 0.55;
        ctx.beginPath();
        ctx.moveTo(hp.x0 * ppm, -hp.y0 * ppm);
        ctx.lineTo(hp.x1 * ppm, -hp.y1 * ppm);
        ctx.stroke();
        ctx.globalAlpha = 1.0;
      } else if (hp.kind === 'rect') {
        const rx0 = Math.min(hp.x0, hp.x1) * ppm;
        const ry0 = -Math.max(hp.y0, hp.y1) * ppm;
        const rw = Math.abs(hp.x1 - hp.x0) * ppm;
        const rh = Math.abs(hp.y1 - hp.y0) * ppm;
        ctx.fillStyle = 'rgba(239, 68, 68, 0.25)';
        ctx.strokeStyle = '#f87171';
        ctx.lineWidth = 1.5;
        ctx.fillRect(rx0, ry0, rw, rh);
        ctx.strokeRect(rx0, ry0, rw, rh);
      }
    }
    ctx.restore();
  }
};
)WEBASSET";

static const char WEB_JOYSTICK_JS[] PROGMEM = R"WEBASSET(// Touch/mouse virtual joystick emitting conservative linear/angular velocity commands.
window.VirtualJoystick = class VirtualJoystick {
  constructor(canvas, onDrive) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.onDrive = onDrive;
    this.maxV = 0.24;
    this.maxOmega = 1.2;
    this.active = false;
    this.lastSentMs = 0;
    this.knob = { x: canvas.width / 2, y: canvas.height / 2 };

    const emitDrive = (v, omega, force = false) => {
      const now = performance.now();
      if (!force && now - this.lastSentMs < 65) return;
      this.lastSentMs = now;
      this.onDrive(v, omega);
    };

    const update = (clientX, clientY, force = false) => {
      const rect = canvas.getBoundingClientRect();
      const scaleX = rect.width > 0 ? canvas.width / rect.width : 1;
      const scaleY = rect.height > 0 ? canvas.height / rect.height : 1;
      const cx = canvas.width / 2;
      const cy = canvas.height / 2;
      const maxR = canvas.width * 0.38;
      let dx = (clientX - rect.left) * scaleX - cx;
      let dy = (clientY - rect.top) * scaleY - cy;
      const d = Math.hypot(dx, dy);
      if (d > maxR) {
        dx = (dx / d) * maxR;
        dy = (dy / d) * maxR;
      }
      this.knob = { x: cx + dx, y: cy + dy };
      const v = (-dy / maxR) * this.maxV;
      const omega = (-dx / maxR) * this.maxOmega;
      emitDrive(Number(v.toFixed(3)), Number(omega.toFixed(3)), force);
      this.draw();
    };

    const release = () => {
      if (!this.active) return;
      this.active = false;
      this.knob = { x: canvas.width / 2, y: canvas.height / 2 };
      emitDrive(0, 0, true);
      this.draw();
    };

    canvas.addEventListener('pointerdown', (e) => {
      this.active = true;
      if (canvas.setPointerCapture) {
        try { canvas.setPointerCapture(e.pointerId); } catch {}
      }
      update(e.clientX, e.clientY, true);
    });
    window.addEventListener('pointermove', (e) => { if (this.active) update(e.clientX, e.clientY, false); });
    window.addEventListener('pointerup', release);
    window.addEventListener('pointercancel', release);
    this.draw();
  }

  setMaxV(v) {
    if (typeof v === 'number' && v >= 0.05 && v <= 0.50) this.maxV = v;
  }

  draw() {
    const { ctx, canvas } = this;
    const cx = canvas.width / 2;
    const cy = canvas.height / 2;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.strokeStyle = '#3b4f72';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(cx, cy, canvas.width * 0.38, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = '#38bdf8';
    ctx.beginPath();
    ctx.arc(this.knob.x, this.knob.y, 18, 0, Math.PI * 2);
    ctx.fill();
  }
};
)WEBASSET";

static const char WEB_EXPO_DEMO_JS[] PROGMEM = R"WEBASSET(// =============================================================================
// Unified Expo Restaurant Map Model, Interactive Map Editor, A* Planner & RLE Sync
// Used by both MAP EDITOR MODE and REAL ROBOT DEMO MODE (browser + Node tests).
// Does NOT fabricate sensor readings or send motor commands by itself.
// =============================================================================
(function (root, factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory();
  } else {
    root.ExpoDemo = factory();
  }
}(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  const DEFAULT_META = Object.freeze({
    w: 60,
    h: 80,
    res: 0.05,
    ox: -1.5,
    oy: -2.0,
  });

  // Matches firmware/src/config.h geometry
  const ROBOT_RADIUS_M = 0.14;
  const OBSTACLE_INFLATION_MARGIN_M = 0.05;
  const INFLATION_RADIUS_M = ROBOT_RADIUS_M + OBSTACLE_INFLATION_MARGIN_M; // 0.19 m
  const TRACK_WIDTH_M = 0.130;
  const STORAGE_KEY = 'expo_restaurant_map_v2';
  const NAMED_MAPS_KEY = 'expo_named_maps_v1';
  const SAFE_EXP_SPEED_MPS = 0.10;

  const MODES = Object.freeze({
    REAL_DEMO: 'REAL_DEMO',
    MAP_EDITOR: 'MAP_EDITOR',
  });

  const STATES = Object.freeze({
    IDLE: 'IDLE',
    MAP_EDITING: 'MAP_EDITING',
    TABLE_SELECTED: 'TABLE_SELECTED',
    PATH_PLANNED: 'PATH_PLANNED',
    READY: 'READY',
    DELIVERY_IN_PROGRESS: 'DELIVERY_IN_PROGRESS',
    PAUSED: 'PAUSED',
    STOPPED: 'STOPPED',
    NO_PATH: 'NO_PATH',
    OBSTACLE_DETECTED: 'OBSTACLE_DETECTED',
    LOCALIZATION_ERROR: 'LOCALIZATION_ERROR',
    COMMUNICATION_LOST: 'COMMUNICATION_LOST',
    DELIVERY_COMPLETED: 'DELIVERY_COMPLETED',
    RETURNING_HOME: 'RETURNING_HOME',
    HOME_REACHED: 'HOME_REACHED',
  });

  function normalizeAngle(rad) {
    let a = Number(rad) || 0;
    while (a > Math.PI) a -= 2 * Math.PI;
    while (a < -Math.PI) a += 2 * Math.PI;
    return a;
  }

  function clamp(v, lo, hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }

  function worldToGrid(meta, wx, wy) {
    const gx = Math.floor((wx - meta.ox) / meta.res);
    const gy = Math.floor((wy - meta.oy) / meta.res);
    const ok = gx >= 0 && gy >= 0 && gx < meta.w && gy < meta.h;
    return { gx, gy, ok };
  }

  function gridToWorld(meta, gx, gy) {
    return {
      x: meta.ox + (gx + 0.5) * meta.res,
      y: meta.oy + (gy + 0.5) * meta.res,
    };
  }

  function stampPerimeterWalls(cells, meta, wallVal = 60) {
    for (let gx = 0; gx < meta.w; gx++) {
      cells[0 * meta.w + gx] = wallVal;
      cells[(meta.h - 1) * meta.w + gx] = wallVal;
    }
    for (let gy = 0; gy < meta.h; gy++) {
      cells[gy * meta.w + 0] = wallVal;
      cells[gy * meta.w + (meta.w - 1)] = wallVal;
    }
  }

  function fillRectCells(cells, meta, xMin, yMin, xMax, yMax, val) {
    for (let gy = 0; gy < meta.h; gy++) {
      for (let gx = 0; gx < meta.w; gx++) {
        const pt = gridToWorld(meta, gx, gy);
        if (pt.x >= xMin && pt.x <= xMax && pt.y >= yMin && pt.y <= yMax) {
          cells[gy * meta.w + gx] = val;
        }
      }
    }
  }

  function stampRotatedTable(cells, meta, t, val = 60) {
    const cx = Number(t.mx);
    const cy = Number(t.my);
    const hw = Math.max(0.05, Number(t.w || 0.30) * 0.5);
    const hh = Math.max(0.05, Number(t.h || 0.30) * 0.5);
    const rot = Number(t.rot || 0);
    const cosR = Math.cos(-rot);
    const sinR = Math.sin(-rot);
    const bound = Math.hypot(hw, hh) + meta.res;

    const gMin = worldToGrid(meta, cx - bound, cy - bound);
    const gMax = worldToGrid(meta, cx + bound, cy + bound);
    const gx0 = clamp(gMin.gx, 0, meta.w - 1);
    const gy0 = clamp(gMin.gy, 0, meta.h - 1);
    const gx1 = clamp(gMax.gx, 0, meta.w - 1);
    const gy1 = clamp(gMax.gy, 0, meta.h - 1);

    for (let gy = gy0; gy <= gy1; gy++) {
      for (let gx = gx0; gx <= gx1; gx++) {
        const pt = gridToWorld(meta, gx, gy);
        const dx = pt.x - cx;
        const dy = pt.y - cy;
        const lx = dx * cosR - dy * sinR;
        const ly = dx * sinR + dy * cosR;
        if (Math.abs(lx) <= hw && Math.abs(ly) <= hh) {
          cells[gy * meta.w + gx] = val;
        }
      }
    }
  }

  function bakePlanningCells(terrainCells, meta, tables) {
    const out = Int8Array.from(terrainCells);
    if (Array.isArray(tables)) {
      for (const t of tables) {
        stampRotatedTable(out, meta, t, 60);
      }
    }
    return out;
  }

  function isCellNavigable(cells, meta, gx, gy, inflationM = INFLATION_RADIUS_M) {
    if (gx < 0 || gy < 0 || gx >= meta.w || gy >= meta.h) return false;
    const v = cells[gy * meta.w + gx];
    if (v >= 20) return false;
    if (v > -15 && v < 20) return false;

    const rCells = Math.max(1, Math.ceil(inflationM / meta.res));
    const rSq = (inflationM / meta.res) * (inflationM / meta.res);
    for (let dy = -rCells; dy <= rCells; dy++) {
      for (let dx = -rCells; dx <= rCells; dx++) {
        if (dx * dx + dy * dy > rSq) continue;
        const nx = gx + dx;
        const ny = gy + dy;
        if (nx < 0 || ny < 0 || nx >= meta.w || ny >= meta.h) return false;
        if (cells[ny * meta.w + nx] >= 20) return false;
      }
    }
    return true;
  }

  function isPointNavigable(cells, meta, wx, wy, inflationM = INFLATION_RADIUS_M) {
    const c = worldToGrid(meta, wx, wy);
    if (!c.ok) return false;
    return isCellNavigable(cells, meta, c.gx, c.gy, inflationM);
  }

  function computeTableApproachPose(planningCells, meta, t, home = { x: 0, y: -1.45 }) {
    const cx = Number(t.mx);
    const cy = Number(t.my);
    const hw = Math.max(0.05, Number(t.w || 0.30) * 0.5);
    const hh = Math.max(0.05, Number(t.h || 0.30) * 0.5);
    const rot = Number(t.rot || 0);
    const cosR = Math.cos(rot);
    const sinR = Math.sin(rot);
    const tblClear = Math.max(INFLATION_RADIUS_M, Number(t.clearance || INFLATION_RADIUS_M));
    const clearance = tblClear + 0.08; // safely outside table footprint + configurable clearance

    // Candidate offsets in table local frame (right, left, bottom, top, plus slightly wider fallback)
    const dirs = [
      { lx: -(hw + clearance), ly: 0, faceAngle: 0 },
      { lx: +(hw + clearance), ly: 0, faceAngle: Math.PI },
      { lx: 0, ly: -(hh + clearance), faceAngle: Math.PI / 2 },
      { lx: 0, ly: +(hh + clearance), faceAngle: -Math.PI / 2 },
    ];
    // Prefer side closest to origin/home first
    const candidates = dirs.map((d) => {
      const sx = cx + d.lx * cosR - d.ly * sinR;
      const sy = cy + d.lx * sinR + d.ly * cosR;
      const sh = normalizeAngle(Math.atan2(cy - sy, cx - sx));
      const score = Math.hypot(sx - home.x, sy - home.y);
      return { sx: Number(sx.toFixed(3)), sy: Number(sy.toFixed(3)), sh: Number(sh.toFixed(3)), score };
    }).sort((a, b) => a.score - b.score);

    for (const c of candidates) {
      if (isPointNavigable(planningCells, meta, c.sx, c.sy, INFLATION_RADIUS_M)) {
        return { sx: c.sx, sy: c.sy, sh: c.sh, valid: true };
      }
    }
    // Search radial ring around table if tight near wall
    const maxR = Math.max(hw, hh) + clearance + 0.20;
    for (let ring = 0; ring < 3; ring++) {
      const r = maxR + ring * 0.06;
      for (let i = 0; i < 16; i++) {
        const ang = (i * Math.PI) / 8;
        const sx = Number((cx + r * Math.cos(ang)).toFixed(3));
        const sy = Number((cy + r * Math.sin(ang)).toFixed(3));
        if (isPointNavigable(planningCells, meta, sx, sy, INFLATION_RADIUS_M)) {
          const sh = Number(normalizeAngle(Math.atan2(cy - sy, cx - sx)).toFixed(3));
          return { sx, sy, sh, valid: true };
        }
      }
    }
    return { sx: Number(t.sx ?? cx), sy: Number(t.sy ?? cy), sh: Number(t.sh ?? 0), valid: false };
  }

  function isSegmentClear(cells, meta, ax, ay, bx, by, inflationM = INFLATION_RADIUS_M) {
    const dist = Math.hypot(bx - ax, by - ay);
    const steps = Math.max(2, Math.ceil(dist / 0.02));
    for (let i = 0; i <= steps; i++) {
      const t = i / steps;
      const x = ax + (bx - ax) * t;
      const y = ay + (by - ay) * t;
      if (!isPointNavigable(cells, meta, x, y, inflationM)) return false;
    }
    return true;
  }

  function smoothPath(cells, meta, rawPts, inflationM = INFLATION_RADIUS_M) {
    if (!Array.isArray(rawPts) || rawPts.length <= 2) return rawPts ? rawPts.slice() : [];
    const out = [rawPts[0]];
    let anchor = 0;
    while (anchor < rawPts.length - 1) {
      let farthest = anchor + 1;
      for (let cand = rawPts.length - 1; cand > anchor + 1; cand--) {
        if (isSegmentClear(cells, meta, rawPts[anchor].x, rawPts[anchor].y, rawPts[cand].x, rawPts[cand].y, inflationM)) {
          farthest = cand;
          break;
        }
      }
      out.push(rawPts[farthest]);
      anchor = farthest;
    }
    return out;
  }

  function computePathDistance(pts) {
    let total = 0;
    for (let i = 1; i < pts.length; i++) {
      total += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
    return total;
  }

  function planAStar(cells, meta, start, goal, inflationM = INFLATION_RADIUS_M) {
    const s = worldToGrid(meta, start.x, start.y);
    const g = worldToGrid(meta, goal.x, goal.y);
    if (!s.ok || !g.ok) {
      return { found: false, reason: 'Start or destination is outside map bounds', waypoints: [], rawWaypoints: [], distanceM: 0 };
    }
    if (cells[g.gy * meta.w + g.gx] >= 20) {
      return { found: false, reason: 'Destination cell is occupied by a wall/table/obstacle', waypoints: [], rawWaypoints: [], distanceM: 0 };
    }
    if (!isCellNavigable(cells, meta, g.gx, g.gy, inflationM)) {
      return { found: false, reason: 'Destination lacks safe robot clearance', waypoints: [], rawWaypoints: [], distanceM: 0 };
    }
    if (cells[s.gy * meta.w + s.gx] >= 20 || (cells[s.gy * meta.w + s.gx] > -15 && cells[s.gy * meta.w + s.gx] < 20)) {
      return { found: false, reason: 'Robot starting pose is inside an obstacle or unknown cell', waypoints: [], rawWaypoints: [], distanceM: 0 };
    }

    const total = meta.w * meta.h;
    const gScore = new Float32Array(total).fill(Infinity);
    const parent = new Int32Array(total).fill(-1);
    const closed = new Uint8Array(total);
    const sIdx = s.gy * meta.w + s.gx;
    const gIdx = g.gy * meta.w + g.gx;
    gScore[sIdx] = 0;

    const h = (cx, cy) => Math.hypot(g.gx - cx, g.gy - cy) * meta.res;
    const open = [{ idx: sIdx, f: h(s.gx, s.gy) }];

    const dirs = [
      [1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1],
      [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2],
    ];

    let expansions = 0;
    const maxExpansions = 25000;
    while (open.length > 0 && expansions < maxExpansions) {
      let bestPos = 0;
      for (let i = 1; i < open.length; i++) {
        if (open[i].f < open[bestPos].f) bestPos = i;
      }
      const cur = open[bestPos];
      open[bestPos] = open[open.length - 1];
      open.pop();

      if (closed[cur.idx]) continue;
      closed[cur.idx] = 1;

      if (cur.idx === gIdx) {
        const rev = [];
        let trace = gIdx;
        while (trace !== -1) {
          const tx = trace % meta.w;
          const ty = Math.floor(trace / meta.w);
          rev.push(gridToWorld(meta, tx, ty));
          trace = parent[trace];
        }
        rev.reverse();
        rev[0] = { x: start.x, y: start.y };
        rev[rev.length - 1] = { x: goal.x, y: goal.y };
        const smoothed = smoothPath(cells, meta, rev, inflationM);
        return {
          found: true,
          reason: 'ok',
          rawWaypoints: rev,
          waypoints: smoothed,
          distanceM: computePathDistance(smoothed),
          expansions,
        };
      }

      expansions++;
      const cx = cur.idx % meta.w;
      const cy = Math.floor(cur.idx / meta.w);

      for (let k = 0; k < 8; k++) {
        const dx = dirs[k][0];
        const dy = dirs[k][1];
        const cost = dirs[k][2];
        const nx = cx + dx;
        const ny = cy + dy;
        if (!isCellNavigable(cells, meta, nx, ny, inflationM)) continue;
        if (k >= 4) {
          if (!isCellNavigable(cells, meta, cx + dx, cy, inflationM) ||
              !isCellNavigable(cells, meta, cx, cy + dy, inflationM)) {
            continue;
          }
        }
        const nIdx = ny * meta.w + nx;
        if (closed[nIdx]) continue;
        const ng = gScore[cur.idx] + cost * meta.res;
        if (ng < gScore[nIdx]) {
          gScore[nIdx] = ng;
          parent[nIdx] = cur.idx;
          open.push({ idx: nIdx, f: ng + h(nx, ny) });
        }
      }
    }

    return { found: false, reason: 'No valid path exists around obstacles', waypoints: [], rawWaypoints: [], distanceM: 0, expansions };
  }

  function createDefaultRestaurantMap() {
    const meta = { ...DEFAULT_META };
    const terrainCells = new Int8Array(meta.w * meta.h);
    terrainCells.fill(-40);
    stampPerimeterWalls(terrainCells, meta, 80);

    const obstacles = [
      { id: 'counter', label: 'Service Counter', xMin: -1.05, yMin: -0.90, xMax: -0.45, yMax: -0.65 },
      { id: 'pillar', label: 'Center Pillar', xMin: -0.20, yMin: 0.05, xMax: 0.20, yMax: 0.35 },
      { id: 'saladbar', label: 'Divider Bar', xMin: 0.45, yMin: -0.45, xMax: 1.05, yMax: -0.20 },
      { id: 'kitchenpass', label: 'Kitchen Pass', xMin: -0.25, yMin: 1.15, xMax: 0.25, yMax: 1.35 },
    ];
    for (const o of obstacles) {
      fillRectCells(terrainCells, meta, o.xMin, o.yMin, o.xMax, o.yMax, 60);
    }

    const home = { x: 0.0, y: -1.45, h: Math.PI / 2, label: 'HOME' };
    const startPose = { x: 0.0, y: -1.45, h: Math.PI / 2 };

    const tables = [
      { id: 1, code: 'T1', name: 'T1 - Window Left',  mx: -1.05, my: -0.15, w: 0.30, h: 0.30, rot: 0, clearance: 0.19, color: '#f59e0b', sx: -0.60, sy: -0.15, sh: Math.PI },
      { id: 2, code: 'T2', name: 'T2 - Patio Right',  mx:  1.05, my: -1.10, w: 0.30, h: 0.30, rot: 0, clearance: 0.19, color: '#f59e0b', sx:  0.55, sy: -1.10, sh: 0 },
      { id: 3, code: 'T3', name: 'T3 - Center Left',  mx: -1.05, my:  0.75, w: 0.30, h: 0.30, rot: 0, clearance: 0.19, color: '#f59e0b', sx: -0.60, sy:  0.75, sh: Math.PI },
      { id: 4, code: 'T4', name: 'T4 - Center Right', mx:  1.05, my:  0.55, w: 0.30, h: 0.30, rot: 0, clearance: 0.19, color: '#f59e0b', sx:  0.55, sy:  0.55, sh: 0 },
      { id: 5, code: 'T5', name: 'T5 - VIP Left',     mx: -1.05, my:  1.55, w: 0.30, h: 0.30, rot: 0, clearance: 0.19, color: '#f59e0b', sx: -0.65, sy:  1.55, sh: Math.PI },
      { id: 6, code: 'T6', name: 'T6 - VIP Right',    mx:  1.05, my:  1.55, w: 0.30, h: 0.30, rot: 0, clearance: 0.19, color: '#f59e0b', sx:  0.60, sy:  1.55, sh: 0 },
    ];

    const cells = bakePlanningCells(terrainCells, meta, tables);

    return {
      version: 2,
      name: 'Expo Bistro Floor Map',
      meta,
      home,
      startPose,
      obstacles,
      tables,
      terrainCells: Array.from(terrainCells),
      cells: Array.from(cells),
    };
  }

  function encodeRle(int8Arr) {
    const rle = [];
    if (!int8Arr || int8Arr.length === 0) return rle;
    let cur = int8Arr[0];
    let cnt = 1;
    for (let i = 1; i < int8Arr.length; i++) {
      if (int8Arr[i] === cur) {
        cnt++;
      } else {
        rle.push([cur, cnt]);
        cur = int8Arr[i];
        cnt = 1;
      }
    }
    rle.push([cur, cnt]);
    return rle;
  }

  function decodeRle(rle, expectedLen) {
    const out = new Int8Array(expectedLen);
    if (!Array.isArray(rle)) return out;
    let idx = 0;
    for (const pair of rle) {
      const v = clamp(Number(pair[0] || 0), -100, 100);
      const cnt = Math.max(0, Number(pair[1] || 0));
      for (let k = 0; k < cnt && idx < expectedLen; k++) out[idx++] = v;
    }
    return out;
  }

  class MapWorkspace {
    constructor(opts = {}) {
      this.storage = opts.storage || (typeof window !== 'undefined' && window.localStorage ? window.localStorage : null);
      this.storageKey = opts.storageKey || STORAGE_KEY;
      this.namedMapsKey = opts.namedMapsKey || NAMED_MAPS_KEY;
      this.target = opts.target || 'demo';
      this.meta = { ...DEFAULT_META };
      this.name = opts.defaultName || (this.target === 'mapped' ? 'Autonomous Mapped Map' : 'Expo Bistro Floor Map');
      this.terrainCells = new Int8Array(0);
      this.cells = new Int8Array(0); // terrainCells + stamped table footprints
      this.obstacles = [];
      this.tables = [];
      const defY = this.target === 'mapped' ? 0 : -1.45;
      this.home = { x: 0, y: defY, h: Math.PI / 2, label: 'HOME' };
      this.startPose = { x: 0, y: defY, h: Math.PI / 2 };
      this.selectedObject = null; // { kind: 'table'|'home', id?: number }
      this.undoStack = [];
      this.redoStack = [];
    }

    _snapshot() {
      return {
        name: this.name,
        meta: { ...this.meta },
        terrainCells: Array.from(this.terrainCells),
        obstacles: this.obstacles.map((o) => ({ ...o })),
        tables: this.tables.map((t) => ({ ...t })),
        home: { ...this.home },
        startPose: { ...this.startPose },
      };
    }

    pushUndo() {
      this.undoStack.push(this._snapshot());
      if (this.undoStack.length > 30) this.undoStack.shift();
      this.redoStack = [];
    }

    _restore(snap) {
      this.name = snap.name || 'Expo Bistro Floor Map';
      this.meta = { ...snap.meta };
      this.terrainCells = Int8Array.from(snap.terrainCells);
      this.obstacles = snap.obstacles.map((o) => ({ ...o }));
      this.tables = snap.tables.map((t) => ({ ...t }));
      this.home = { ...snap.home };
      this.startPose = snap.startPose ? { ...snap.startPose } : { ...this.home };
      this.recomputePlanningCells();
    }

    undo() {
      if (this.undoStack.length === 0) return false;
      this.redoStack.push(this._snapshot());
      this._restore(this.undoStack.pop());
      return true;
    }

    redo() {
      if (this.redoStack.length === 0) return false;
      this.undoStack.push(this._snapshot());
      this._restore(this.redoStack.pop());
      return true;
    }

    recomputePlanningCells() {
      this.cells = bakePlanningCells(this.terrainCells, this.meta, this.tables);
    }

    validateMapData(data) {
      if (!data || typeof data !== 'object') return 'Map payload must be an object';
      if (!data.meta || typeof data.meta !== 'object') return 'Missing map meta';
      const w = Number(data.meta.w);
      const h = Number(data.meta.h);
      const res = Number(data.meta.res);
      if (!Number.isInteger(w) || !Number.isInteger(h) || w < 10 || h < 10 || w * h > 40000) {
        return 'Invalid grid dimensions (supported 10x10 up to 40000 cells)';
      }
      if (!Number.isFinite(res) || res < 0.02 || res > 0.25) {
        return 'Invalid grid resolution (must be between 2 cm and 25 cm)';
      }
      const rawArr = Array.isArray(data.terrainCells) ? data.terrainCells : data.cells;
      if (!Array.isArray(rawArr) || rawArr.length !== w * h) {
        return `Grid cell count (${Array.isArray(rawArr) ? rawArr.length : 0}) does not match ${w}x${h}`;
      }
      if (!Array.isArray(data.tables)) return 'Missing tables array';
      return null;
    }

    loadData(data, pushHistory = false) {
      const err = this.validateMapData(data);
      if (err) return { ok: false, error: err };
      if (pushHistory && this.terrainCells.length > 0) this.pushUndo();

      this.name = String(data.name || 'Expo Bistro Floor Map');
      this.meta = {
        w: Number(data.meta.w),
        h: Number(data.meta.h),
        res: Number(data.meta.res),
        ox: Number(data.meta.ox ?? (-0.5 * Number(data.meta.w) * Number(data.meta.res))),
        oy: Number(data.meta.oy ?? (-0.5 * Number(data.meta.h) * Number(data.meta.res))),
      };
      const rawTerrain = Array.isArray(data.terrainCells) ? data.terrainCells : data.cells;
      this.terrainCells = Int8Array.from(rawTerrain);
      this.obstacles = Array.isArray(data.obstacles) ? data.obstacles.map((o) => ({ ...o })) : [];
      this.home = data.home ? { ...data.home, label: 'HOME' } : { x: 0, y: -1.45, h: Math.PI / 2, label: 'HOME' };
      this.startPose = data.startPose ? { ...data.startPose } : { x: this.home.x, y: this.home.y, h: this.home.h };
      this.tables = data.tables.map((t, idx) => ({
        id: Number(t.id || (idx + 1)),
        code: String(t.code || `T${t.id || (idx + 1)}`),
        name: String(t.name || t.code || `Table ${t.id || (idx + 1)}`),
        mx: Number(t.mx ?? t.x ?? 0),
        my: Number(t.my ?? t.y ?? 0),
        w: Number(t.w || 0.30),
        h: Number(t.h || 0.30),
        rot: Number(t.rot || 0),
        clearance: Number(t.clearance ?? INFLATION_RADIUS_M),
        color: String(t.color || '#f59e0b'),
        sx: Number(t.sx ?? t.mx ?? 0),
        sy: Number(t.sy ?? t.my ?? 0),
        sh: Number(t.sh ?? 0),
      }));
      this.recomputePlanningCells();
      return { ok: true };
    }

    loadDefaultOrSaved(preferDefault = false) {
      if (!preferDefault && this.storage) {
        try {
          const raw = this.storage.getItem(this.storageKey);
          if (raw) {
            const parsed = JSON.parse(raw);
            if (!this.validateMapData(parsed)) {
              return this.loadData(parsed, false);
            }
          }
        } catch (_e) { /* fall back to default */ }
      }
      if (this.target === 'mapped') {
        const emptyData = {
          version: 2,
          name: 'Autonomous Mapped Map',
          meta: { ...DEFAULT_META },
          home: { x: 0, y: 0, h: Math.PI / 2, label: 'HOME' },
          startPose: { x: 0, y: 0, h: Math.PI / 2 },
          obstacles: [],
          tables: [],
          terrainCells: new Array(DEFAULT_META.w * DEFAULT_META.h).fill(0),
        };
        const res = this.loadData(emptyData, false);
        this.undoStack = [];
        this.redoStack = [];
        return res;
      }
      const def = createDefaultRestaurantMap();
      const res = this.loadData(def, false);
      this.undoStack = [];
      this.redoStack = [];
      this.saveLocal();
      return res;
    }

    saveLocal() {
      if (!this.storage) return false;
      try {
        this.storage.setItem(this.storageKey, this.exportJson());
        return true;
      } catch (_e) {
        return false;
      }
    }

    saveNamedLocal(mapName) {
      if (!this.storage) return false;
      const key = String(mapName || '').trim();
      if (!key) return false;
      try {
        const list = JSON.parse(this.storage.getItem(this.namedMapsKey) || '{}');
        const exported = JSON.parse(this.exportJson());
        exported.name = key;
        list[key] = exported;
        this.storage.setItem(this.namedMapsKey, JSON.stringify(list));
        return true;
      } catch (_e) {
        return false;
      }
    }

    listNamedLocal() {
      if (!this.storage) return [];
      try {
        const list = JSON.parse(this.storage.getItem(this.namedMapsKey) || '{}');
        return Object.keys(list);
      } catch (_e) {
        return [];
      }
    }

    loadNamedLocal(mapName) {
      if (!this.storage) return { ok: false, error: 'Storage unavailable' };
      try {
        const list = JSON.parse(this.storage.getItem(this.namedMapsKey) || '{}');
        if (!list[mapName]) return { ok: false, error: `Map "${mapName}" not found` };
        return this.loadData(list[mapName], true);
      } catch (_e) {
        return { ok: false, error: 'Failed parsing saved map' };
      }
    }

    importOccupancyRle(rleData, opts = {}) {
      if (!rleData || typeof rleData !== 'object' || !rleData.meta || !Array.isArray(rleData.rle)) {
        return { ok: false, error: 'Invalid autonomous map payload' };
      }
      const w = Number(rleData.meta.w);
      const h = Number(rleData.meta.h);
      const res = Number(rleData.meta.res);
      if (!Number.isInteger(w) || !Number.isInteger(h) || w < 10 || h < 10 || w * h > 40000) {
        return { ok: false, error: 'Invalid map grid dimensions' };
      }
      if (!Number.isFinite(res) || res < 0.02 || res > 0.25) {
        return { ok: false, error: 'Invalid map resolution' };
      }
      if (this.terrainCells.length > 0) this.pushUndo();

      const meta = {
        w,
        h,
        res,
        ox: Number(rleData.meta.ox ?? (-0.5 * w * res)),
        oy: Number(rleData.meta.oy ?? (-0.5 * h * res)),
      };
      const terrain = decodeRle(rleData.rle, w * h);
      let freeCells = 0;
      let occupiedCells = 0;
      let unknownCells = 0;
      for (let i = 0; i < terrain.length; i++) {
        if (terrain[i] >= 20) occupiedCells++;
        else if (terrain[i] <= -15) freeCells++;
        else unknownCells++;
      }

      this.name = String(opts.name || 'Autonomous Mapped Map');
      this.meta = meta;
      this.terrainCells = terrain;
      this.obstacles = [];
      if (!opts.keepTables) this.tables = [];
      const defaultHome = opts.home || {
        x: clamp(0, meta.ox + 0.2, meta.ox + meta.w * meta.res - 0.2),
        y: clamp(0, meta.oy + 0.2, meta.oy + meta.h * meta.res - 0.2),
        h: Math.PI / 2,
        label: 'HOME',
      };
      this.home = { ...defaultHome, label: 'HOME' };
      this.startPose = { x: this.home.x, y: this.home.y, h: this.home.h };
      this.selectedObject = null;
      this.recomputePlanningCells();
      return { ok: true, freeCells, occupiedCells, unknownCells };
    }

    exportJson() {
      return JSON.stringify({
        version: 2,
        name: this.name,
        meta: this.meta,
        home: this.home,
        startPose: this.startPose,
        obstacles: this.obstacles,
        tables: this.tables,
        terrainCells: Array.from(this.terrainCells),
        cells: Array.from(this.cells),
      });
    }

    importJson(jsonStr) {
      try {
        const parsed = JSON.parse(jsonStr);
        const res = this.loadData(parsed, true);
        if (res.ok) this.saveLocal();
        return res;
      } catch (err) {
        return { ok: false, error: `Invalid JSON: ${err.message}` };
      }
    }

    clearAll(clearTables = true) {
      this.pushUndo();
      this.terrainCells.fill(-40);
      stampPerimeterWalls(this.terrainCells, this.meta, 80);
      this.obstacles = [];
      if (clearTables) this.tables = [];
      this.selectedObject = null;
      this.recomputePlanningCells();
    }

    paintBrush(wx, wy, tool, radiusCells = 1, eraseTo = 'free') {
      const center = worldToGrid(this.meta, wx, wy);
      if (!center.ok) return false;
      const val =
        tool === 'wall' || tool === 'wall_line' ? 80 :
        tool === 'obstacle' || tool === 'rect_obstacle' ? 60 :
        tool === 'free' ? -40 :
        tool === 'eraser' ? (eraseTo === 'unknown' ? 0 : -40) :
        tool === 'unknown' ? 0 : null;
      if (val === null) return false;

      const r = Math.max(0, Math.floor((radiusCells - 1) * 0.5));
      let changed = false;
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (dx * dx + dy * dy > (r + 0.5) * (r + 0.5)) continue;
          const gx = center.gx + dx;
          const gy = center.gy + dy;
          if (gx < 0 || gy < 0 || gx >= this.meta.w || gy >= this.meta.h) continue;
          const idx = gy * this.meta.w + gx;
          if (this.terrainCells[idx] !== val) {
            this.terrainCells[idx] = val;
            changed = true;
          }
        }
      }
      if (changed) this.recomputePlanningCells();
      return changed;
    }

    paintLine(x0, y0, x1, y1, tool = 'wall_line', radiusCells = 2, eraseTo = 'free') {
      const dist = Math.hypot(x1 - x0, y1 - y0);
      const step = Math.max(0.015, this.meta.res * 0.45);
      const steps = Math.max(1, Math.ceil(dist / step));
      let changed = false;
      for (let i = 0; i <= steps; i++) {
        const t = i / steps;
        if (this.paintBrush(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, tool, radiusCells, eraseTo)) {
          changed = true;
        }
      }
      if (changed) this.recomputePlanningCells();
      return changed;
    }

    paintRect(x0, y0, x1, y1, tool = 'rect_obstacle', eraseTo = 'free') {
      const val =
        tool === 'wall' || tool === 'wall_line' ? 80 :
        tool === 'obstacle' || tool === 'rect_obstacle' ? 60 :
        tool === 'free' ? -40 :
        tool === 'eraser' ? (eraseTo === 'unknown' ? 0 : -40) :
        tool === 'unknown' ? 0 : null;
      if (val === null) return false;

      const xMin = Math.min(x0, x1);
      const xMax = Math.max(x0, x1);
      const yMin = Math.min(y0, y1);
      const yMax = Math.max(y0, y1);
      let changed = false;
      for (let gy = 0; gy < this.meta.h; gy++) {
        for (let gx = 0; gx < this.meta.w; gx++) {
          const pt = gridToWorld(this.meta, gx, gy);
          if (pt.x >= xMin - this.meta.res * 0.5 && pt.x <= xMax + this.meta.res * 0.5 &&
              pt.y >= yMin - this.meta.res * 0.5 && pt.y <= yMax + this.meta.res * 0.5) {
            const idx = gy * this.meta.w + gx;
            if (this.terrainCells[idx] !== val) {
              this.terrainCells[idx] = val;
              changed = true;
            }
          }
        }
      }
      if (changed) this.recomputePlanningCells();
      return changed;
    }

    resizeAndResample(newWidthM, newHeightM, newResCm) {
      const wM = clamp(Number(newWidthM), 1.5, 10.0);
      const hM = clamp(Number(newHeightM), 1.5, 10.0);
      const res = clamp(Number(newResCm) / 100.0, 0.02, 0.25);
      const newW = Math.max(10, Math.round(wM / res));
      const newH = Math.max(10, Math.round(hM / res));
      if (newW * newH > 40000) {
        return { ok: false, error: `Resulting grid (${newW}x${newH}) exceeds 40,000 cell safety limit` };
      }

      this.pushUndo();
      const newMeta = {
        w: newW,
        h: newH,
        res: Number(res.toFixed(4)),
        ox: Number((-0.5 * newW * res).toFixed(4)),
        oy: Number((-0.5 * newH * res).toFixed(4)),
      };
      const newTerrain = new Int8Array(newW * newH);
      newTerrain.fill(-40);

      for (let gy = 0; gy < newH; gy++) {
        for (let gx = 0; gx < newW; gx++) {
          const pt = gridToWorld(newMeta, gx, gy);
          const oldC = worldToGrid(this.meta, pt.x, pt.y);
          if (oldC.ok) {
            const oldVal = this.terrainCells[oldC.gy * this.meta.w + oldC.gx];
            // Avoid copying old outer boundary perimeter wall into expanded interior if expanding outward
            const isOldBorder = oldC.gx === 0 || oldC.gy === 0 || oldC.gx === this.meta.w - 1 || oldC.gy === this.meta.h - 1;
            const expanded = (newW > this.meta.w || newH > this.meta.h);
            newTerrain[gy * newW + gx] = (isOldBorder && expanded && oldVal >= 60) ? -40 : oldVal;
          }
        }
      }
      stampPerimeterWalls(newTerrain, newMeta, 80);

      // Preserve home & tables inside safe bounds and warn if clamped
      const clampedNotes = [];
      const minX = newMeta.ox + newMeta.res * 2;
      const maxX = newMeta.ox + newW * newMeta.res - newMeta.res * 2;
      const minY = newMeta.oy + newMeta.res * 2;
      const maxY = newMeta.oy + newH * newMeta.res - newMeta.res * 2;

      const hx = clamp(this.home.x, minX + 0.15, maxX - 0.15);
      const hy = clamp(this.home.y, minY + 0.15, maxY - 0.15);
      if (hx !== this.home.x || hy !== this.home.y) clampedNotes.push('HOME');
      this.home.x = Number(hx.toFixed(2));
      this.home.y = Number(hy.toFixed(2));

      for (const t of this.tables) {
        const hw = Math.max(0.10, (t.w || 0.30) * 0.5);
        const hh = Math.max(0.10, (t.h || 0.30) * 0.5);
        const nx = clamp(t.mx, minX + hw, maxX - hw);
        const ny = clamp(t.my, minY + hh, maxY - hh);
        if (nx !== t.mx || ny !== t.my) clampedNotes.push(t.code || `T${t.id}`);
        t.mx = Number(nx.toFixed(2));
        t.my = Number(ny.toFixed(2));
      }

      this.meta = newMeta;
      this.terrainCells = newTerrain;
      this.recomputePlanningCells();
      for (const t of this.tables) {
        const app = computeTableApproachPose(this.cells, this.meta, t, this.home);
        t.sx = app.sx;
        t.sy = app.sy;
        t.sh = app.sh;
      }
      return { ok: true, clampedObjects: clampedNotes };
    }

    checkTableOverlap(table) {
      const tx = Number(table.mx);
      const ty = Number(table.my);
      const tr = Math.max(Number(table.w || 0.30), Number(table.h || 0.30)) * 0.5;
      for (const other of this.tables) {
        if (Number(other.id) === Number(table.id)) continue;
        const or = Math.max(Number(other.w || 0.30), Number(other.h || 0.30)) * 0.5;
        if (Math.hypot(tx - other.mx, ty - other.my) < (tr + or + 0.05)) {
          return `Overlaps ${other.code || 'T' + other.id}`;
        }
      }
      const c = worldToGrid(this.meta, tx, ty);
      if (!c.ok || c.gx <= 1 || c.gy <= 1 || c.gx >= this.meta.w - 2 || c.gy >= this.meta.h - 2) {
        return 'Too close to boundary wall';
      }
      if (this.terrainCells[c.gy * this.meta.w + c.gx] >= 20) {
        return 'Placed on top of a wall or obstacle';
      }
      return null;
    }

    addTableAt(wx, wy, opts = {}) {
      this.pushUndo();
      let maxId = 0;
      for (const t of this.tables) {
        if (Number(t.id) > maxId) maxId = Number(t.id);
      }
      const id = opts.id ? Number(opts.id) : (maxId + 1);
      const code = String(opts.code || `T${id}`);
      const table = {
        id,
        code,
        name: String(opts.name || `${code} - Table ${id}`),
        mx: Number(clamp(wx, this.meta.ox + 0.25, this.meta.ox + this.meta.w * this.meta.res - 0.25).toFixed(2)),
        my: Number(clamp(wy, this.meta.oy + 0.25, this.meta.oy + this.meta.h * this.meta.res - 0.25).toFixed(2)),
        w: Number(opts.w || 0.30),
        h: Number(opts.h || 0.30),
        rot: Number(opts.rot || 0),
        clearance: Number(clamp(Number(opts.clearance ?? INFLATION_RADIUS_M), 0.14, 0.50).toFixed(2)),
        color: String(opts.color || '#f59e0b'),
        sx: 0,
        sy: 0,
        sh: 0,
      };
      this.tables.push(table);
      this.recomputePlanningCells();
      const app = computeTableApproachPose(this.cells, this.meta, table, this.home);
      table.sx = app.sx;
      table.sy = app.sy;
      table.sh = app.sh;
      this.selectedObject = { kind: 'table', id: table.id };
      return { table, warning: this.checkTableOverlap(table), approachValid: app.valid };
    }

    updateTable(tableId, patch, recordUndo = false) {
      const tbl = this.tables.find((t) => Number(t.id) === Number(tableId));
      if (!tbl) return null;
      if (recordUndo) this.pushUndo();

      if (patch.id !== undefined) {
        const nextId = Math.max(1, parseInt(patch.id, 10) || tbl.id);
        const dup = this.tables.some((o) => o !== tbl && Number(o.id) === nextId);
        if (!dup) {
          tbl.id = nextId;
          if (this.selectedObject && this.selectedObject.kind === 'table') {
            this.selectedObject.id = nextId;
          }
        }
      }
      if (patch.code !== undefined) tbl.code = String(patch.code).trim() || `T${tbl.id}`;
      if (patch.name !== undefined) tbl.name = String(patch.name).trim() || tbl.code;
      if (patch.mx !== undefined) tbl.mx = Number(clamp(Number(patch.mx), this.meta.ox + 0.20, this.meta.ox + this.meta.w * this.meta.res - 0.20).toFixed(2));
      if (patch.my !== undefined) tbl.my = Number(clamp(Number(patch.my), this.meta.oy + 0.20, this.meta.oy + this.meta.h * this.meta.res - 0.20).toFixed(2));
      if (patch.w !== undefined) tbl.w = Number(clamp(Number(patch.w), 0.15, 1.50).toFixed(2));
      if (patch.h !== undefined) tbl.h = Number(clamp(Number(patch.h), 0.15, 1.50).toFixed(2));
      if (patch.rot !== undefined) tbl.rot = Number(normalizeAngle(Number(patch.rot)).toFixed(3));
      if (patch.clearance !== undefined) tbl.clearance = Number(clamp(Number(patch.clearance), 0.14, 0.50).toFixed(2));
      if (patch.color !== undefined) tbl.color = String(patch.color);

      this.recomputePlanningCells();
      const app = computeTableApproachPose(this.cells, this.meta, tbl, this.home);
      tbl.sx = app.sx;
      tbl.sy = app.sy;
      tbl.sh = app.sh;
      return { table: tbl, warning: this.checkTableOverlap(tbl), approachValid: app.valid };
    }

    deleteTable(tableId) {
      const idx = this.tables.findIndex((t) => Number(t.id) === Number(tableId));
      if (idx < 0) return false;
      this.pushUndo();
      this.tables.splice(idx, 1);
      if (this.selectedObject && this.selectedObject.kind === 'table' && Number(this.selectedObject.id) === Number(tableId)) {
        this.selectedObject = null;
      }
      this.recomputePlanningCells();
      return true;
    }

    hitTestObject(wx, wy, maxDistM = 0.34) {
      let best = null;
      let bestD = maxDistM;
      for (const t of this.tables) {
        const dBody = Math.hypot(wx - t.mx, wy - t.my);
        const dStop = Math.hypot(wx - t.sx, wy - t.sy);
        const d = Math.min(dBody, dStop);
        if (d <= bestD) {
          bestD = d;
          best = { kind: 'table', id: t.id, table: t };
        }
      }
      const dHome = Math.hypot(wx - this.home.x, wy - this.home.y);
      if (dHome <= bestD && !best) {
        best = { kind: 'home', home: this.home };
      }
      return best;
    }

    buildEsp32SyncPayload(saveToFlash = false, saveAsName = '', startPoseOverride = null, extraOpts = {}) {
      const payload = {
        target: extraOpts.target || this.target || 'demo',
        meta: this.meta,
        rle: encodeRle(this.cells),
        tables: this.tables.map((t) => ({
          id: t.id,
          code: t.code,
          name: t.name,
          mx: t.mx,
          my: t.my,
          sx: t.sx,
          sy: t.sy,
          sh: t.sh,
          w: t.w,
          h: t.h,
          rot: t.rot,
          clearance: t.clearance ?? INFLATION_RADIUS_M,
          color: t.color,
        })),
        home: this.home,
        saveToFlash: Boolean(saveToFlash),
        saveAsName: String(saveAsName || ''),
        applyStartPose: extraOpts.applyStartPose !== undefined ? Boolean(extraOpts.applyStartPose) : true,
      };
      if (startPoseOverride) payload.startPose = startPoseOverride;
      // Also preserve raw map snapshot fields when saving to ESP32 flash (/expo_map.json, /mapped_nav_map.json, or /maps/)
      if (saveToFlash || saveAsName) {
        payload.version = 2;
        payload.name = saveAsName || this.name;
        if (!payload.startPose) payload.startPose = this.startPose;
        payload.obstacles = this.obstacles;
        payload.terrainCells = Array.from(this.terrainCells);
        payload.cells = Array.from(this.cells);
      }
      return payload;
    }
  }

  // Computes human-readable status labels matching §10 & §14 Delivery State Machine
  function deriveDeliveryStatus({
    connected,
    mode,
    coreState,
    deliveryState,
    navState,
    selectedTable,
    previewPath,
    deliveryError,
  }) {
    if (mode === MODES.MAP_EDITOR) return STATES.MAP_EDITING;
    if (!connected) return STATES.COMMUNICATION_LOST;
    if (coreState === 'EMERGENCY_STOP') return STATES.STOPPED;
    if (coreState === 'LOCALIZATION_ERROR') return STATES.LOCALIZATION_ERROR;
    if (coreState === 'OBSTACLE_DETECTED') return STATES.OBSTACLE_DETECTED;
    if (coreState === 'PAUSED') return STATES.PAUSED;
    if (coreState === 'NAVIGATING' || coreState === 'PLANNING' || coreState === 'REPLANNING') {
      return deliveryState === 'RETURNING_HOME' ? STATES.RETURNING_HOME : STATES.DELIVERY_IN_PROGRESS;
    }
    if (coreState === 'ARRIVED') {
      if (deliveryState === 'HOME_ARRIVED') return STATES.HOME_REACHED;
      return STATES.DELIVERY_COMPLETED;
    }
    if (previewPath && previewPath.found) return STATES.PATH_PLANNED;
    if (previewPath && !previewPath.found && selectedTable) return STATES.NO_PATH;
    if (deliveryError && deliveryError !== 'none' && deliveryError !== '') return STATES.NO_PATH;
    if (selectedTable) return STATES.TABLE_SELECTED;
    return STATES.IDLE;
  }

  return {
    DEFAULT_META,
    ROBOT_RADIUS_M,
    OBSTACLE_INFLATION_MARGIN_M,
    INFLATION_RADIUS_M,
    TRACK_WIDTH_M,
    SAFE_EXP_SPEED_MPS,
    MODES,
    STATES,
    normalizeAngle,
    clamp,
    worldToGrid,
    gridToWorld,
    bakePlanningCells,
    isCellNavigable,
    isPointNavigable,
    isSegmentClear,
    computeTableApproachPose,
    smoothPath,
    computePathDistance,
    planAStar,
    createDefaultRestaurantMap,
    encodeRle,
    decodeRle,
    MapWorkspace,
    deriveDeliveryStatus,
  };
}));
)WEBASSET";

static const char WEB_EXPO_MAP_JSON[] PROGMEM = R"WEBASSET({"version":2,"name":"Expo Bistro Floor Map","meta":{"w":60,"h":80,"res":0.05,"ox":-1.5,"oy":-2},"home":{"x":0,"y":-1.45,"h":1.5707963267948966,"label":"HOME"},"startPose":{"x":0,"y":-1.45,"h":1.5707963267948966},"obstacles":[{"id":"counter","label":"Service Counter","xMin":-1.05,"yMin":-0.9,"xMax":-0.45,"yMax":-0.65},{"id":"pillar","label":"Center Pillar","xMin":-0.2,"yMin":0.05,"xMax":0.2,"yMax":0.35},{"id":"saladbar","label":"Divider Bar","xMin":0.45,"yMin":-0.45,"xMax":1.05,"yMax":-0.2},{"id":"kitchenpass","label":"Kitchen Pass","xMin":-0.25,"yMin":1.15,"xMax":0.25,"yMax":1.35}],"tables":[{"id":1,"code":"T1","name":"T1 - Window Left","mx":-1.05,"my":-0.15,"w":0.3,"h":0.3,"rot":0,"clearance":0.19,"color":"#f59e0b","sx":-0.6,"sy":-0.15,"sh":3.141592653589793},{"id":2,"code":"T2","name":"T2 - Patio Right","mx":1.05,"my":-1.1,"w":0.3,"h":0.3,"rot":0,"clearance":0.19,"color":"#f59e0b","sx":0.55,"sy":-1.1,"sh":0},{"id":3,"code":"T3","name":"T3 - Center Left","mx":-1.05,"my":0.75,"w":0.3,"h":0.3,"rot":0,"clearance":0.19,"color":"#f59e0b","sx":-0.6,"sy":0.75,"sh":3.141592653589793},{"id":4,"code":"T4","name":"T4 - Center Right","mx":1.05,"my":0.55,"w":0.3,"h":0.3,"rot":0,"clearance":0.19,"color":"#f59e0b","sx":0.55,"sy":0.55,"sh":0},{"id":5,"code":"T5","name":"T5 - VIP Left","mx":-1.05,"my":1.55,"w":0.3,"h":0.3,"rot":0,"clearance":0.19,"color":"#f59e0b","sx":-0.65,"sy":1.55,"sh":3.141592653589793},{"id":6,"code":"T6","name":"T6 - VIP Right","mx":1.05,"my":1.55,"w":0.3,"h":0.3,"rot":0,"clearance":0.19,"color":"#f59e0b","sx":0.6,"sy":1.55,"sh":0}],"terrainCells":[80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80],"cells":[80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,60,60,60,60,60,60,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,-40,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80,80]})WEBASSET";
