// =============================================================================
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
