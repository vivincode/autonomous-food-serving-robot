// Browser Simulation (SIMULATED — NO HARDWARE)
// Mirrors firmware/lib/robot_core conventions: x forward (up on canvas), y left, heading CCW.

(() => {
  const ARENA_W = 3.0;
  const ARENA_H = 4.0;
  const RES = 0.05;
  const GW = Math.round(ARENA_W / RES);
  const GH = Math.round(ARENA_H / RES);
  const ORIGIN_X = -1.5;
  const ORIGIN_Y = -2.0;
  const SCALE = 120; // px per metre -> 360 x 480

  const arenaCanvas = document.getElementById('arena-canvas');
  const gridCanvas = document.getElementById('grid-canvas');
  const aCtx = arenaCanvas.getContext('2d');
  const gCtx = gridCanvas.getContext('2d');
  const simLog = document.getElementById('sim-log');

  const state = {
    robot: { x: 0, y: 0, heading: 0, v: 0, omega: 0, locConf: 100 },
    coreState: 'IDLE',
    deliveryState: 'WAITING_FOR_ITEM',
    autoReturnEnabled: false,
    tray: { raw: 1, activeLevel: 0, confirmed: 'ITEM_ABSENT', fault: false, presentSince: null, absentSince: 0 },
    obstacles: [
      { x: -0.6, y: 0.7, w: 0.45, h: 0.45 },
      { x: 0.55, y: 0.2, w: 0.40, h: 0.60 },
    ],
    tables: [
      { id: 1, name: 'Table 1', x: -0.7, y: 1.35 },
      { id: 2, name: 'Table 2', x: 0.75, y: 1.35 },
    ],
    grid: new Int8Array(GW * GH),
    path: [],
    rays: [],
    addTableMode: false,
    draggingObs: null,
    autoExplore: false,
  };

  function log(msg) {
    const line = `[SIMULATED ${new Date().toLocaleTimeString()}] ${msg}`;
    simLog.textContent = `${line}\n${simLog.textContent}`.slice(0, 4000);
  }

  function worldToCanvas(wx, wy) {
    return {
      px: (wx - ORIGIN_X) * SCALE,
      py: arenaCanvas.height - (wy - ORIGIN_Y) * SCALE,
    };
  }

  function canvasToWorld(px, py) {
    return {
      wx: px / SCALE + ORIGIN_X,
      wy: (arenaCanvas.height - py) / SCALE + ORIGIN_Y,
    };
  }

  function worldToGrid(wx, wy) {
    const gx = Math.floor((wx - ORIGIN_X) / RES);
    const gy = Math.floor((wy - ORIGIN_Y) / RES);
    return { gx, gy, ok: gx >= 0 && gy >= 0 && gx < GW && gy < GH };
  }

  function gridToWorld(gx, gy) {
    return {
      wx: ORIGIN_X + (gx + 0.5) * RES,
      wy: ORIGIN_Y + (gy + 0.5) * RES,
    };
  }

  function raycastArena(sx, sy, ang, maxRange = 2.5) {
    const step = 0.02;
    for (let d = 0.04; d <= maxRange; d += step) {
      const wx = sx + d * Math.cos(ang);
      const wy = sy + d * Math.sin(ang);
      if (wx <= ORIGIN_X || wx >= ORIGIN_X + ARENA_W || wy <= ORIGIN_Y || wy >= ORIGIN_Y + ARENA_H) {
        return { dist: Math.max(0.04, d + (Math.random() - 0.5) * 0.02), hit: true };
      }
      for (const o of state.obstacles) {
        if (wx >= o.x - o.w / 2 && wx <= o.x + o.w / 2 && wy >= o.y - o.h / 2 && wy <= o.y + o.h / 2) {
          return { dist: Math.max(0.04, d + (Math.random() - 0.5) * 0.02), hit: true };
        }
      }
    }
    return { dist: maxRange, hit: false };
  }

  function updateGridRay(sx, sy, ang, dist, hit) {
    const limit = hit ? Math.max(0, dist - 0.03) : dist;
    for (let d = 0; d < limit; d += RES * 0.5) {
      const c = worldToGrid(sx + d * Math.cos(ang), sy + d * Math.sin(ang));
      if (c.ok) {
        const idx = c.gy * GW + c.gx;
        state.grid[idx] = Math.max(-100, state.grid[idx] - 8);
      }
    }
    if (hit && dist <= 2.45) {
      const c = worldToGrid(sx + dist * Math.cos(ang), sy + dist * Math.sin(ang));
      if (c.ok) {
        const idx = c.gy * GW + c.gx;
        state.grid[idx] = Math.min(100, state.grid[idx] + 18);
      }
    }
  }

  function performServoScan() {
    if (state.coreState === 'EMERGENCY_STOP') return;
    state.rays = [];
    for (let deg = -90; deg <= 90; deg += 10) {
      const ang = state.robot.heading + (deg * Math.PI) / 180;
      const r = raycastArena(state.robot.x, state.robot.y, ang);
      updateGridRay(state.robot.x, state.robot.y, ang, r.dist, r.hit);
      state.rays.push({ ang, dist: r.dist, hit: r.hit });
    }
    log('Stationary servo scan (-90 to +90 deg) updated occupancy grid.');
  }

  function isNavigable(gx, gy) {
    if (gx < 0 || gy < 0 || gx >= GW || gy >= GH) return false;
    const val = state.grid[gy * GW + gx];
    if (val > -15 && val < 20) return false; // unknown blocked
    if (val >= 20) return false;
    const rCells = 3; // ~0.15m inflation
    for (let dy = -rCells; dy <= rCells; dy++) {
      for (let dx = -rCells; dx <= rCells; dx++) {
        if (dx * dx + dy * dy > rCells * rCells) continue;
        const nx = gx + dx, ny = gy + dy;
        if (nx < 0 || ny < 0 || nx >= GW || ny >= GH) return false;
        if (state.grid[ny * GW + nx] >= 20) return false;
      }
    }
    return true;
  }

  function planAStar(start, goal) {
    const s = worldToGrid(start.x, start.y);
    const g = worldToGrid(goal.x, goal.y);
    if (!s.ok || !g.ok || !isNavigable(g.gx, g.gy)) return null;
    const n = GW * GH;
    const gScore = new Float32Array(n).fill(Infinity);
    const parent = new Int32Array(n).fill(-1);
    const closed = new Uint8Array(n);
    const sIdx = s.gy * GW + s.gx;
    const gIdx = g.gy * GW + g.gx;
    gScore[sIdx] = 0;
    const open = [{ idx: sIdx, f: Math.hypot(g.gx - s.gx, g.gy - s.gy) * RES }];
    const dirs = [[1,0,1],[-1,0,1],[0,1,1],[0,-1,1],[1,1,1.414],[1,-1,1.414],[-1,1,1.414],[-1,-1,1.414]];
    while (open.length) {
      open.sort((a, b) => a.f - b.f);
      const cur = open.shift();
      if (closed[cur.idx]) continue;
      closed[cur.idx] = 1;
      if (cur.idx === gIdx) {
        const pts = [];
        let t = gIdx;
        while (t !== -1) {
          pts.push(gridToWorld(t % GW, Math.floor(t / GW)));
          t = parent[t];
        }
        return pts.reverse();
      }
      const cx = cur.idx % GW, cy = Math.floor(cur.idx / GW);
      for (const [dx, dy, c] of dirs) {
        const nx = cx + dx, ny = cy + dy;
        if (!isNavigable(nx, ny)) continue;
        const nIdx = ny * GW + nx;
        if (closed[nIdx]) continue;
        const ng = gScore[cur.idx] + c * RES;
        if (ng < gScore[nIdx]) {
          gScore[nIdx] = ng;
          parent[nIdx] = cur.idx;
          open.push({ idx: nIdx, f: ng + Math.hypot(g.gx - nx, g.gy - ny) * RES });
        }
      }
    }
    return null;
  }

  function refreshTablesDropdown() {
    const sel = document.getElementById('sel-table');
    sel.innerHTML = '';
    for (const t of state.tables) {
      const opt = document.createElement('option');
      opt.value = t.id;
      opt.textContent = `${t.name} (${t.x.toFixed(2)}, ${t.y.toFixed(2)})`;
      sel.appendChild(opt);
    }
  }

  function updateTrayUI() {
    document.getElementById('core-state-badge').textContent = state.coreState;
    document.getElementById('delivery-state-badge').textContent = state.deliveryState;
    document.getElementById('tray-raw').textContent = `${state.tray.raw} (${state.tray.raw === 0 ? 'DETECTED' : 'EMPTY'})`;
    document.getElementById('tray-confirmed').textContent = state.tray.confirmed;
    document.getElementById('tray-sensor-status').textContent = state.tray.fault ? 'SENSOR ERROR' : 'OK';
    document.getElementById('loc-conf').textContent = `${Math.round(state.robot.locConf)}%`;

    let badge = 'WAITING FOR ITEM';
    if (state.tray.fault) badge = 'SENSOR ERROR';
    else if (state.deliveryState === 'RETURNING_HOME') badge = 'RETURNING HOME';
    else if (state.deliveryState === 'WAITING_FOR_ITEM_REMOVAL') badge = 'WAITING FOR CUSTOMER';
    else if (state.tray.confirmed === 'ITEM_PRESENT') badge = 'ITEM PRESENT';
    else if (state.deliveryState === 'ITEM_REMOVED') badge = 'ITEM REMOVED';
    document.getElementById('tray-badge').textContent = badge;
  }

  function tickSim(dt) {
    if (state.coreState !== 'EMERGENCY_STOP' && state.coreState !== 'PAUSED') {
      // Fixed 3-sensor obstacle safety check when moving
      if (Math.abs(state.robot.v) > 0.01 || Math.abs(state.robot.omega) > 0.01) {
        const offsets = [0, (30 * Math.PI) / 180, (-30 * Math.PI) / 180];
        state.rays = [];
        for (const off of offsets) {
          const ang = state.robot.heading + off;
          const r = raycastArena(state.robot.x, state.robot.y, ang);
          state.rays.push({ ang, dist: r.dist, hit: r.hit });
          if (r.hit && r.dist < 0.30 && state.robot.v > 0) {
            state.robot.v = 0;
            state.robot.omega = 0;
            state.coreState = 'OBSTACLE_DETECTED';
            state.path = [];
            log('Obstacle within 0.30 m: motors stopped (OBSTACLE_DETECTED).');
            break;
          }
        }
      }

      if (state.coreState === 'NAVIGATING' && state.path.length) {
        const target = state.path[0];
        const dx = target.wx - state.robot.x;
        const dy = target.wy - state.robot.y;
        const dist = Math.hypot(dx, dy);
        if (dist < 0.08) {
          state.path.shift();
          if (!state.path.length) {
            state.robot.v = 0;
            state.robot.omega = 0;
            state.coreState = 'ARRIVED';
            if (state.deliveryState === 'NAVIGATING_TO_TABLE') {
              state.deliveryState = 'WAITING_FOR_ITEM_REMOVAL';
              log('Arrived at table; servo parked; waiting for customer to remove food.');
            } else if (state.deliveryState === 'RETURNING_HOME') {
              state.deliveryState = 'HOME_ARRIVED';
              log('Returned to home (HOME_ARRIVED).');
            }
          }
        } else {
          const desired = Math.atan2(dy, dx);
          let err = desired - state.robot.heading;
          while (err > Math.PI) err -= 2 * Math.PI;
          while (err < -Math.PI) err += 2 * Math.PI;
          state.robot.omega = Math.max(-1.2, Math.min(1.2, err * 2.5));
          state.robot.v = Math.abs(err) > 0.4 ? 0.05 : 0.20;
        }
      }

      state.robot.x += state.robot.v * Math.cos(state.robot.heading) * dt;
      state.robot.y += state.robot.v * Math.sin(state.robot.heading) * dt;
      state.robot.heading += state.robot.omega * dt;
      state.robot.locConf = Math.max(20, state.robot.locConf - Math.abs(state.robot.v) * dt * 2.0);
    }

    draw();
    updateTrayUI();
  }

  function draw() {
    aCtx.clearRect(0, 0, arenaCanvas.width, arenaCanvas.height);
    gCtx.clearRect(0, 0, gridCanvas.width, gridCanvas.height);

    // Draw occupancy grid
    if (document.getElementById('chk-show-grid').checked) {
      for (let gy = 0; gy < GH; gy++) {
        for (let gx = 0; gx < GW; gx++) {
          const v = state.grid[gy * GW + gx];
          gCtx.fillStyle = v >= 20 ? '#ef4444' : v <= -15 ? '#1e3a5f' : '#161b26';
          gCtx.fillRect(gx * RES * SCALE, gridCanvas.height - (gy + 1) * RES * SCALE, RES * SCALE, RES * SCALE);
        }
      }
    }

    // Obstacles on arena
    aCtx.fillStyle = '#d97706';
    for (const o of state.obstacles) {
      const p = worldToCanvas(o.x - o.w / 2, o.y + o.h / 2);
      aCtx.fillRect(p.px, p.py, o.w * SCALE, o.h * SCALE);
    }

    // Home marker
    const h = worldToCanvas(0, 0);
    aCtx.strokeStyle = '#10b981';
    aCtx.strokeRect(h.px - 10, h.py - 10, 20, 20);

    // Tables
    for (const t of state.tables) {
      for (const ctx of [aCtx, gCtx]) {
        const p = worldToCanvas(t.x, t.y);
        ctx.fillStyle = '#38bdf8';
        ctx.beginPath();
        ctx.arc(p.px, p.py, 7, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillText(t.name, p.px + 9, p.py + 3);
      }
    }

    // Planned path
    if (state.path.length) {
      for (const ctx of [aCtx, gCtx]) {
        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 2;
        ctx.beginPath();
        state.path.forEach((pt, idx) => {
          const c = worldToCanvas(pt.wx, pt.wy);
          if (idx === 0) ctx.moveTo(c.px, c.py);
          else ctx.lineTo(c.px, c.py);
        });
        ctx.stroke();
      }
    }

    // Ultrasonic rays
    if (document.getElementById('chk-show-rays').checked) {
      const rp = worldToCanvas(state.robot.x, state.robot.y);
      aCtx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
      for (const r of state.rays) {
        const ep = worldToCanvas(
          state.robot.x + r.dist * Math.cos(r.ang),
          state.robot.y + r.dist * Math.sin(r.ang)
        );
        aCtx.beginPath();
        aCtx.moveTo(rp.px, rp.py);
        aCtx.lineTo(ep.px, ep.py);
        aCtx.stroke();
      }
    }

    // Robot
    for (const ctx of [aCtx, gCtx]) {
      const rp = worldToCanvas(state.robot.x, state.robot.y);
      ctx.fillStyle = state.coreState === 'EMERGENCY_STOP' ? '#ef4444' : '#f8fafc';
      ctx.beginPath();
      ctx.arc(rp.px, rp.py, 12, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#0f172a';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(rp.px, rp.py);
      ctx.lineTo(rp.px + Math.cos(state.robot.heading) * 14, rp.py - Math.sin(state.robot.heading) * 14);
      ctx.stroke();
    }
  }

  // Event wiring
  document.querySelectorAll('[data-drive]').forEach((btn) => {
    btn.addEventListener('click', () => {
      if (state.coreState === 'EMERGENCY_STOP') return log('Blocked: EMERGENCY_STOP active.');
      const cmd = btn.dataset.drive;
      state.coreState = cmd === 'stop' ? 'IDLE' : 'MANUAL_MAPPING';
      state.path = [];
      state.robot.v = cmd === 'fwd' ? 0.2 : cmd === 'rev' ? -0.15 : 0;
      state.robot.omega = cmd === 'left' ? 1.0 : cmd === 'right' ? -1.0 : 0;
    });
  });

  document.getElementById('btn-scan').addEventListener('click', performServoScan);

  document.getElementById('btn-place-item').addEventListener('click', () => {
    state.tray.raw = 0;
    if (!state.tray.fault) {
      state.tray.confirmed = 'ITEM_PRESENT';
      if (state.deliveryState === 'WAITING_FOR_ITEM' || state.deliveryState === 'HOME_ARRIVED') {
        state.deliveryState = 'DELIVERY_READY';
      }
      log('Food placed -> confirmed ITEM_PRESENT (DELIVERY_READY).');
    }
  });

  document.getElementById('btn-remove-item').addEventListener('click', () => {
    state.tray.raw = 1;
    if (state.tray.fault) return log('Tray sensor fault active; removal not confirmed.');
    state.tray.confirmed = 'ITEM_ABSENT';
    if (state.deliveryState === 'NAVIGATING_TO_TABLE') {
      log('WARN: Item removed during transit! Destination unchanged per safety policy.');
      return;
    }
    if (state.deliveryState === 'WAITING_FOR_ITEM_REMOVAL') {
      state.deliveryState = 'ITEM_REMOVED';
      log('Customer removed food -> ITEM_REMOVED.');
      if (state.autoReturnEnabled) {
        const path = planAStar(state.robot, { x: 0, y: 0 });
        if (path) {
          state.path = path;
          state.coreState = 'NAVIGATING';
          state.deliveryState = 'RETURNING_HOME';
          log('Auto return-home initiated (RETURNING_HOME).');
        } else {
          log('Auto return-home failed: no safe A* path to home.');
        }
      }
    } else {
      state.deliveryState = 'WAITING_FOR_ITEM';
    }
  });

  document.getElementById('btn-tray-fault').addEventListener('click', () => {
    state.tray.fault = !state.tray.fault;
    log(`Tray sensor fault ${state.tray.fault ? 'INJECTED (SENSOR ERROR)' : 'CLEARED'}.`);
  });

  document.getElementById('chk-auto-return').addEventListener('change', (e) => {
    state.autoReturnEnabled = e.target.checked;
    log(`Automatic return-home ${state.autoReturnEnabled ? 'ENABLED' : 'DISABLED'}.`);
  });

  document.getElementById('btn-deliver').addEventListener('click', () => {
    if (state.coreState === 'EMERGENCY_STOP') return log('Blocked: EMERGENCY_STOP active.');
    if (state.tray.confirmed !== 'ITEM_PRESENT') return log('Blocked: place food on tray first.');
    const t = state.tables.find((x) => String(x.id) === document.getElementById('sel-table').value);
    if (!t) return;
    const p = planAStar(state.robot, { x: t.x, y: t.y });
    if (!p) return log('No known free A* path to table (scan room first!).');
    state.path = p;
    state.coreState = 'NAVIGATING';
    state.deliveryState = 'NAVIGATING_TO_TABLE';
    log(`Delivering to ${t.name}.`);
  });

  document.getElementById('btn-return-home').addEventListener('click', () => {
    if (state.coreState === 'EMERGENCY_STOP') return log('Blocked: EMERGENCY_STOP active.');
    const p = planAStar(state.robot, { x: 0, y: 0 });
    if (!p) return log('No safe A* path to home.');
    state.path = p;
    state.coreState = 'NAVIGATING';
    state.deliveryState = 'RETURNING_HOME';
    log('Manual return-home started (RETURNING_HOME).');
  });

  document.getElementById('btn-estop').addEventListener('click', () => {
    state.robot.v = 0;
    state.robot.omega = 0;
    state.path = [];
    state.coreState = 'EMERGENCY_STOP';
    log('EMERGENCY_STOP triggered! Explicit confirmation required to clear.');
  });

  document.getElementById('btn-clear-estop').addEventListener('click', () => {
    if (state.coreState === 'EMERGENCY_STOP') {
      state.coreState = 'IDLE';
      log('Operator confirmed E-stop clear -> IDLE.');
    }
  });

  document.getElementById('btn-add-table-mode').addEventListener('click', () => {
    state.addTableMode = !state.addTableMode;
    log(state.addTableMode ? 'Click arena or grid map to place a new table.' : 'Add table mode cancelled.');
  });

  document.getElementById('btn-inject-fail').addEventListener('click', () => {
    state.robot.v = 0;
    state.robot.omega = 0;
    state.coreState = 'LOCALIZATION_ERROR';
    log('Autonomous failure injected -> stopped safely; manual confirmation required.');
  });

  document.getElementById('btn-add-obstacle').addEventListener('click', () => {
    state.obstacles.push({ x: 0, y: 0.9, w: 0.35, h: 0.35 });
    log('Added movable box obstacle.');
  });

  document.getElementById('btn-reset-sim').addEventListener('click', () => {
    state.robot = { x: 0, y: 0, heading: 0, v: 0, omega: 0, locConf: 100 };
    state.coreState = 'IDLE';
    state.deliveryState = 'WAITING_FOR_ITEM';
    state.grid.fill(0);
    state.path = [];
    state.rays = [];
    log('Arena and occupancy grid reset.');
  });

  document.getElementById('btn-run-tests').addEventListener('click', () => {
    // Shared scenario checks matching firmware/test/test_robot_core
    const saved = new Int8Array(state.grid);
    state.grid.fill(-40);
    for (let gy = 30; gy <= 50; gy++) state.grid[gy * GW + 30] = 50;
    const p1 = planAStar({ x: -0.5, y: 0 }, { x: 0.5, y: 0 });
    const p2 = planAStar({ x: -0.5, y: 0 }, { x: 2.5, y: 2.5 });
    state.grid.set(saved);
    const ok = Boolean(p1 && p1.length > 2 && p2 === null);
    log(`Shared Core Tests: ${ok ? 'PASSED (A* detour & bounds check)' : 'FAILED'}`);
  });

  arenaCanvas.addEventListener('mousedown', (e) => {
    const rect = arenaCanvas.getBoundingClientRect();
    const { wx, wy } = canvasToWorld(e.clientX - rect.left, e.clientY - rect.top);
    if (state.addTableMode) {
      const id = state.tables.length + 1;
      state.tables.push({ id, name: `Table ${id}`, x: wx, y: wy });
      state.addTableMode = false;
      refreshTablesDropdown();
      log(`Added Table ${id} at (${wx.toFixed(2)}, ${wy.toFixed(2)}).`);
      return;
    }
    state.draggingObs = state.obstacles.find(
      (o) => Math.abs(wx - o.x) <= o.w / 2 && Math.abs(wy - o.y) <= o.h / 2
    ) || null;
  });

  arenaCanvas.addEventListener('mousemove', (e) => {
    if (!state.draggingObs) return;
    const rect = arenaCanvas.getBoundingClientRect();
    const { wx, wy } = canvasToWorld(e.clientX - rect.left, e.clientY - rect.top);
    state.draggingObs.x = wx;
    state.draggingObs.y = wy;
  });

  window.addEventListener('mouseup', () => { state.draggingObs = null; });

  refreshTablesDropdown();
  performServoScan();
  setInterval(() => tickSim(0.05), 50);
})();
