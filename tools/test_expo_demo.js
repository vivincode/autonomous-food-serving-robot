#!/usr/bin/env node
'use strict';

const assert = require('assert');
const fs = require('fs');
const path = require('path');

const ROOT = path.resolve(__dirname, '..');
const WEB_DIR = path.join(ROOT, 'web');
const ExpoDemo = require(path.join(WEB_DIR, 'expo_demo.js'));

const {
  MODES,
  STATES,
  INFLATION_RADIUS_M,
  SAFE_EXP_SPEED_MPS,
  isPointNavigable,
  isSegmentClear,
  planAStar,
  createDefaultRestaurantMap,
  encodeRle,
  MapWorkspace,
  deriveDeliveryStatus,
} = ExpoDemo;

function createMockStorage() {
  const store = new Map();
  return {
    getItem: (k) => (store.has(k) ? store.get(k) : null),
    setItem: (k, v) => { store.set(k, String(v)); },
  };
}

function assertPathObstacleFree(cells, meta, waypoints, label) {
  assert(waypoints.length >= 2, `${label}: expected >= 2 waypoints`);
  for (let i = 0; i < waypoints.length; i++) {
    const p = waypoints[i];
    assert(
      isPointNavigable(cells, meta, p.x, p.y, INFLATION_RADIUS_M),
      `${label}: waypoint ${i} (${p.x.toFixed(2)}, ${p.y.toFixed(2)}) violates obstacle clearance`
    );
    if (i > 0) {
      const prev = waypoints[i - 1];
      assert(
        isSegmentClear(cells, meta, prev.x, prev.y, p.x, p.y, INFLATION_RADIUS_M),
        `${label}: segment ${i - 1}->${i} crosses inflated obstacle`
      );
    }
  }
}

// 1. Preloaded restaurant map JSON & MapWorkspace persistence
const mapJsonPath = path.join(WEB_DIR, 'expo_map.json');
assert(fs.existsSync(mapJsonPath), 'web/expo_map.json must exist');
const persistedJson = JSON.parse(fs.readFileSync(mapJsonPath, 'utf8'));
assert.strictEqual(persistedJson.tables.length, 6, 'Expected 6 tables T1..T6');
assert.deepStrictEqual(persistedJson.tables.map((t) => t.code), ['T1', 'T2', 'T3', 'T4', 'T5', 'T6']);
assert.strictEqual(SAFE_EXP_SPEED_MPS, 0.10, 'Supervised expo speed cap should default to 0.10 m/s');

const storage = createMockStorage();
const ws = new MapWorkspace({ storage });
assert.strictEqual(ws.loadData(persistedJson, false).ok, true);
assert.strictEqual(ws.saveLocal(), true);

// Refresh persistence check
const wsReloaded = new MapWorkspace({ storage });
assert.strictEqual(wsReloaded.loadDefaultOrSaved(false).ok, true);
assert.strictEqual(wsReloaded.tables.length, 6);
assert.deepStrictEqual(wsReloaded.meta, { w: 60, h: 80, res: 0.05, ox: -1.5, oy: -2.0 });

// 2. A* Pathfinding from Start/Home to every table T1..T6 & back Home
for (const t of ws.tables) {
  const hit = ws.hitTestObject(t.mx, t.my, 0.36);
  assert(hit && hit.kind === 'table' && hit.id === t.id, `hitTestObject failed for ${t.code}`);
  const plan = planAStar(ws.cells, ws.meta, ws.startPose, { x: t.sx, y: t.sy });
  assert.strictEqual(plan.found, true, `A* failed to find path to ${t.code}: ${plan.reason}`);
  assert.ok(plan.distanceM > 0.3, `Expected realistic distance for ${t.code}`);
  assertPathObstacleFree(ws.cells, ws.meta, plan.waypoints, `Route HOME -> ${t.code}`);

  const ret = planAStar(ws.cells, ws.meta, { x: t.sx, y: t.sy }, ws.home);
  assert.strictEqual(ret.found, true, `Return A* failed from ${t.code}`);
  assertPathObstacleFree(ws.cells, ws.meta, ret.waypoints, `Return ${t.code} -> HOME`);
}

// 3. Map Editor: Wall Brush + Eraser + Undo/Redo + NO_PATH detection
ws.pushUndo();
for (let x = -1.45; x <= 1.45; x += 0.05) {
  ws.paintBrush(x, 0.0, 'wall', 1);
}
ws.recomputePlanningCells();
const blockedPlan = planAStar(ws.cells, ws.meta, ws.startPose, { x: ws.tables[4].sx, y: ws.tables[4].sy });
assert.strictEqual(blockedPlan.found, false, 'Wall across room should block route to T5');
assert.strictEqual(ws.undo(), true);
const unblockedAfterUndo = planAStar(ws.cells, ws.meta, ws.startPose, { x: ws.tables[4].sx, y: ws.tables[4].sy });
assert.strictEqual(unblockedAfterUndo.found, true, 'Undo should remove painted wall and restore T5 path');
assert.strictEqual(ws.redo(), true);
const reblockedAfterRedo = planAStar(ws.cells, ws.meta, ws.startPose, { x: ws.tables[4].sx, y: ws.tables[4].sy });
assert.strictEqual(reblockedAfterRedo.found, false, 'Redo should restore painted wall');
assert.strictEqual(ws.undo(), true);

// 4. Table Editing: Add, Move, Resize, Rotate, Rename, Color, Overlap warning, Delete
const added = ws.addTableAt(-0.1, 0.25, { w: 0.4, h: 0.3, rot: Math.PI / 6, color: '#38bdf8' });
assert.strictEqual(added.table.id, 7);
assert.strictEqual(added.table.code, 'T7');
const updated = ws.updateTable(7, { name: 'VIP7', w: 0.45, rot: 0.5, mx: ws.tables[0].mx, my: ws.tables[0].my }, true);
assert(updated.warning && updated.warning.toLowerCase().includes('overlap'), 'Expected overlap warning when placed on T1');
assert.strictEqual(ws.deleteTable(7), true);
assert.strictEqual(ws.tables.length, 6);

// 5. Map Dimensions & Grid Resolution Resampling (e.g. 4m x 3m @ 5cm = 80x60)
const resizeRes = ws.resizeAndResample(4.0, 3.0, 5);
assert.strictEqual(resizeRes.ok, true);
const resized = ws.meta;
assert.strictEqual(resized.w, 80);
assert.strictEqual(resized.h, 60);
assert.strictEqual(ws.cells.length, 80 * 60);
for (const t of ws.tables) {
  assert(t.mx >= resized.ox && t.mx <= resized.ox + resized.w * resized.res, 'Table stays inside resized bounds');
  assert(t.my >= resized.oy && t.my <= resized.oy + resized.h * resized.res, 'Table stays inside resized bounds');
}

// 6. Export/Import validation & RLE ESP32 sync payload
const exported = ws.exportJson();
assert.strictEqual(ws.importJson('{"bad": true}').ok, false, 'Invalid JSON must be rejected');
assert.strictEqual(ws.importJson('{not json').ok, false, 'Malformed JSON must be rejected');
const wsImport = new MapWorkspace({ storage: createMockStorage() });
assert.strictEqual(wsImport.importJson(exported).ok, true, 'Valid exported JSON must import cleanly');

const rle = encodeRle(wsImport.cells);
const decodedLen = rle.reduce((sum, pair) => sum + pair[1], 0);
assert.strictEqual(decodedLen, wsImport.meta.w * wsImport.meta.h, 'RLE must round-trip exact cell count');
const syncPayload = wsImport.buildEsp32SyncPayload(true, 'expo_test');
assert.strictEqual(syncPayload.saveToFlash, true);
assert.strictEqual(syncPayload.saveAsName, 'expo_test');
assert.strictEqual(syncPayload.tables.length, 6);

// 7. Delivery State Machine status derivation checks
assert.strictEqual(
  deriveDeliveryStatus({ connected: true, mode: MODES.MAP_EDITOR }),
  STATES.MAP_EDITING
);
assert.strictEqual(
  deriveDeliveryStatus({ connected: false, mode: MODES.REAL_DEMO }),
  STATES.COMMUNICATION_LOST
);
assert.strictEqual(
  deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'NAVIGATING', deliveryState: 'DELIVERING_TO_TABLE' }),
  STATES.DELIVERY_IN_PROGRESS
);
assert.strictEqual(
  deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'NAVIGATING', deliveryState: 'RETURNING_HOME' }),
  STATES.RETURNING_HOME
);
assert.strictEqual(
  deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'ARRIVED', deliveryState: 'HOME_ARRIVED' }),
  STATES.HOME_REACHED
);
assert.strictEqual(
  deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'ARRIVED', deliveryState: 'WAITING_FOR_REMOVAL' }),
  STATES.DELIVERY_COMPLETED
);
assert.strictEqual(
  deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'OBSTACLE_DETECTED' }),
  STATES.OBSTACLE_DETECTED
);
assert.strictEqual(
  deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'LOCALIZATION_ERROR' }),
  STATES.LOCALIZATION_ERROR
);
assert.strictEqual(
  deriveDeliveryStatus({ connected: true, mode: MODES.REAL_DEMO, coreState: 'IDLE', selectedTable: { id: 1 }, previewPath: { found: false } }),
  STATES.NO_PATH
);

// Check straight wall line, rectangle obstacle, Free-vs-Unknown eraser, and table isolation
const wsTools = new MapWorkspace({ storage: createMockStorage() });
wsTools.loadDefaultOrSaved(true);
const tblCountBefore = wsTools.tables.length;
wsTools.pushUndo();
wsTools.paintLine(-0.5, -0.5, 0.5, -0.5, 'wall_line', 2);
wsTools.paintRect(0.2, 0.8, 0.5, 1.0, 'rect_obstacle');
const wallCheckIdx = Math.floor((-0.5 - wsTools.meta.oy) / wsTools.meta.res) * wsTools.meta.w +
  Math.floor((0.0 - wsTools.meta.ox) / wsTools.meta.res);
assert.strictEqual(wsTools.terrainCells[wallCheckIdx], 80, 'Straight wall line must paint occupied wall cells');
wsTools.paintBrush(0.0, -0.5, 'eraser', 3, 'unknown');
assert.strictEqual(wsTools.terrainCells[wallCheckIdx], 0, 'Eraser set to unknown must produce unknown cell (0)');
wsTools.paintBrush(0.0, -0.5, 'eraser', 3, 'free');
assert.strictEqual(wsTools.terrainCells[wallCheckIdx], -40, 'Eraser set to free must produce free cell (-40)');
assert.strictEqual(wsTools.tables.length, tblCountBefore, 'Erasing obstacles must never delete table objects');
assert.strictEqual(wsTools.undo(), true);
const rleDecoded = ExpoDemo.decodeRle(encodeRle(wsTools.cells), wsTools.cells.length);
assert.deepStrictEqual(Array.from(rleDecoded), Array.from(wsTools.cells), 'decodeRle must match encodeRle');

// 8. Importing saved Autonomous Mapped occupancy grid for Mapped Table Nav (isolated from Demo)
const mappedStorage = createMockStorage();
const wsMapped = new MapWorkspace({
  storage: mappedStorage,
  storageKey: 'mapped_nav_map_v1',
  namedMapsKey: 'mapped_saved_maps_v1',
  target: 'mapped',
});
wsMapped.loadDefaultOrSaved(false);
assert.strictEqual(wsMapped.tables.length, 0, 'Empty mapped workspace must not include Demo tables');

const autoRaw = new Int8Array(60 * 80);
for (let gy = 25; gy < 55; gy++) {
  for (let gx = 20; gx < 40; gx++) {
    autoRaw[gy * 60 + gx] = -40; // Scanned corridor
  }
}
const impRes = wsMapped.importOccupancyRle({
  meta: { w: 60, h: 80, res: 0.05, ox: -1.5, oy: -2.0 },
  rle: encodeRle(autoRaw),
}, { name: 'Lab Floor Scan' });
assert.strictEqual(impRes.ok, true, 'Importing valid autonomous RLE map must succeed');
assert.strictEqual(impRes.freeCells, 30 * 20, 'Imported free cell count must match scan');
assert.strictEqual(impRes.unknownCells, 60 * 80 - 600, 'Unscanned cells remain unknown');

const addedMappedTable = wsMapped.addTableAt(0.0, 0.55, { code: 'M1', name: 'Mapped Table 1' });
assert.strictEqual(wsMapped.tables.length, 1);
const mappedPlan = planAStar(
  wsMapped.cells,
  wsMapped.meta,
  { x: 0.0, y: 0.0 },
  { x: addedMappedTable.table.sx, y: addedMappedTable.table.sy }
);
assert.strictEqual(mappedPlan.found, true, 'A* must plan path on edited autonomous mapped floor');
const mappedSync = wsMapped.buildEsp32SyncPayload(true, '', null, { target: 'mapped', applyStartPose: false });
assert.strictEqual(mappedSync.target, 'mapped');
assert.strictEqual(mappedSync.applyStartPose, false);
assert.strictEqual(mappedSync.saveToFlash, true);

// Check HTML & 7-section separation (including Mapped Table Nav & Editor import controls)
const html = fs.readFileSync(path.join(WEB_DIR, 'index.html'), 'utf8');
assert(html.includes('id="btn-map-resize"'), 'Editor resize button missing');
assert(html.includes('id="btn-apply-start-pose"'), 'Start pose calibration button missing');
assert(html.includes('id="btn-auto-complete"'), 'Autonomous Mapping explicit Complete button missing');
assert(html.includes('id="demo-gyro-chart"'), 'Robot Demo gyro chart missing');
assert(html.includes('id="sel-editor-target"'), 'Editor target selector missing');
assert(html.includes('id="btn-ed-load-auto-top"'), 'Editor top Load Saved Autonomous Map button missing');
assert(html.includes('id="ed-auto-map-badge"'), 'Editor Autonomous Map status badge missing');
assert(html.includes('id="btn-ed-load-auto-saved"'), 'Editor Load Autonomous Mapped Map button missing');
assert(html.includes('id="btn-ed-save-mapped"'), 'Editor Save to Mapped Table Nav button missing');
assert(html.includes('id="mappednav-map-canvas"'), 'Mapped Table Nav canvas missing');
assert(html.includes('id="btn-mnav-load-editor"'), 'Mapped Table Nav Load Map from Map Editor button missing');
assert(html.includes('id="btn-mnav-start"'), 'Mapped Table Nav Start Delivery button missing');
assert(html.includes('id="btn-dash-test-buzzer"'), 'Dashboard Test Buzzer button missing');
assert(html.includes('id="btn-tune-test-buzzer"'), 'Settings Test Buzzer button missing');
assert(html.includes('id="chk-demo-require-ir"'), 'Demo Require Tray IR checkbox missing');
assert(html.includes('id="chk-mnav-require-ir"'), 'Mapped Nav Require Tray IR checkbox missing');
assert(html.includes('id="tun-buz-en"'), 'Settings Buzzer enable checkbox missing');
assert(html.includes('id="tun-buz-tone"'), 'Settings Buzzer module type select missing');
for (const sec of ['dashboard', 'mapping', 'editor', 'demo', 'mappednav', 'manual', 'settings']) {
  assert(html.includes(`data-tab="${sec}"`), `Missing top-level tab ${sec}`);
}

console.log('ALL EXPO DEMO, MAP EDITOR & A* TESTS PASSED');
