// Touch/mouse virtual joystick emitting conservative linear/angular velocity commands.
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
