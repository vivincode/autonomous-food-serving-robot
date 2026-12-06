#!/usr/bin/env node
'use strict';

const assert = require('assert');
const ExpoDemo = require('../web/expo_demo.js');

const {
  MapWorkspace,
  MODES,
  STATES,
  createDefaultRestaurantMap,
  encodeRle,
  planAStar,
  computeTableApproachPose,
  deriveDeliveryStatus,
} = ExpoDemo;

function createMemStorage() {
  const m = new Map();
  return {
    getItem: (k) => (m.has(k) ? m.get(k) : null),
    setItem: (k, v) => m.set(k, String(v)),
  };
}

const trials = [];
const ws = new MapWorkspace({ storage: createMemStorage() });
ws.loadData(createDefaultRestaurantMap(), false);

// Helper to run and record a pathfinding/delivery trial
function runPlanTrial(trialNo, taskName, gridCells, meta, startPose, goalPose, expectFound = true) {
  const t0 = process.hrtime.bigint();
  const path = planAStar(gridCells, meta, startPose, goalPose);
  const dtUs = Number(process.hrtime.bigint() - t0) / 1000.0;
  assert.strictEqual(path.found, expectFound, `Trial ${trialNo} (${taskName}) failed expectation`);
  const passed = path.found === expectFound;
  const dist = path.found ? Number(path.distanceM.toFixed(2)) : 0;
  const wps = path.found ? path.waypoints.length : 0;
  trials.push({
    trial: trialNo,
    task: taskName,
    distM: dist,
    waypoints: wps,
    planUs: Math.round(dtUs),
    status: passed ? 'PASS' : 'FAIL',
  });
  return path;
}

// Trials 1-6: Main Delivery Task from HOME to each Table T1..T6
for (let i = 0; i < 6; i++) {
  const tbl = ws.tables[i];
  const app = computeTableApproachPose(ws.cells, ws.meta, tbl, ws.home);
  assert.strictEqual(app.valid, true, `Approach pose invalid for ${tbl.code}`);
  runPlanTrial(
    i + 1,
    `Home -> ${tbl.code} Delivery`,
    ws.cells,
    ws.meta,
    ws.home,
    { x: app.sx, y: app.sy },
    true
  );
}

// Trial 7: Multi-stop T3 -> T6 then Return Home
const tbl3 = ws.tables.find((t) => t.id === 3);
const tbl6 = ws.tables.find((t) => t.id === 6);
runPlanTrial(
  7,
  'T3 -> T6 Handoff Route',
  ws.cells,
  ws.meta,
  { x: tbl3.sx, y: tbl3.sy },
  { x: tbl6.sx, y: tbl6.sy },
  true
);

// Trial 8: Return Home from farthest table (T6 -> HOME)
runPlanTrial(
  8,
  'Return Home (T6 -> HOME)',
  ws.cells,
  ws.meta,
  { x: tbl6.sx, y: tbl6.sy },
  ws.home,
  true
);

// Trial 9: Dynamic Obstacle Re-routing (place obstacle directly in central aisle and replan to T4)
const wsObs = new MapWorkspace({ storage: createMemStorage() });
wsObs.loadData(createDefaultRestaurantMap(), false);
wsObs.paintRect(-0.25, -0.30, 0.25, 0.10, 'rect_obstacle');
const tbl4 = wsObs.tables.find((t) => t.id === 4);
runPlanTrial(
  9,
  'Dynamic Obstacle Replan -> T4',
  wsObs.cells,
  wsObs.meta,
  wsObs.home,
  { x: tbl4.sx, y: tbl4.sy },
  true
);

// Trial 10: Imported Autonomous Flash Map -> Map Editor -> Mapped Table Nav Delivery (M1)
const wsMapped = new MapWorkspace({ storage: createMemStorage(), target: 'mapped' });
const scan = new Int8Array(60 * 80);
for (let gy = 20; gy < 65; gy++) {
  for (let gx = 16; gx < 44; gx++) {
    scan[gy * 60 + gx] = -40;
  }
}
const imp = wsMapped.importOccupancyRle({ meta: { w: 60, h: 80, res: 0.05, ox: -1.5, oy: -2.0 }, rle: encodeRle(scan) });
assert.strictEqual(imp.ok, true);
const m1 = wsMapped.addTableAt(0.0, 0.70, { code: 'M1', name: 'Mapped Table 1' });
runPlanTrial(
  10,
  'Mapped Floor Scan -> Table M1',
  wsMapped.cells,
  wsMapped.meta,
  wsMapped.home,
  { x: m1.table.sx, y: m1.table.sy },
  true
);

// Check Failsafe status derivations
assert.strictEqual(deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'EMERGENCY_STOP' }), STATES.STOPPED);
assert.strictEqual(deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'OBSTACLE_DETECTED' }), STATES.OBSTACLE_DETECTED);
assert.strictEqual(deriveDeliveryStatus({ connected: false, mode: MODES.REAL_DEMO }), STATES.COMMUNICATION_LOST);

const passedCount = trials.filter((t) => t.status === 'PASS').length;
const avgDist = (trials.reduce((s, t) => s + t.distM, 0) / trials.length).toFixed(2);
const avgPlanUs = Math.round(trials.reduce((s, t) => s + t.planUs, 0) / trials.length);

console.log(JSON.stringify({
  summary: {
    totalTrials: trials.length,
    passed: passedCount,
    passRatePct: Math.round((passedCount / trials.length) * 100),
    avgPathDistanceM: Number(avgDist),
    avgAStarTimeUs: avgPlanUs,
  },
  trials,
}, null, 2));
