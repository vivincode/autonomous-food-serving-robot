(() => {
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
