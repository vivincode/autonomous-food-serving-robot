// Local occupancy-grid canvas renderer with world-coordinate alignment,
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
