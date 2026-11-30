// viewer_input.js — mouse/touch/keyboard navigation + hover picking + two-point measure tool for a Viewer.
// Interface: const inp = new ViewerInput(viewer, canvas);   inp.mode ('orbit'|'measure'); inp.setMode(m); inp.cancel();
//   bus events out: 'hover' {p,px,py}|null, 'measure:new' {a,b,layer}, 'measure:pending' {a}|null, 'mode' m, 'traj:hover' idx
// Controls: LMB orbit, RMB/MMB/Shift+LMB pan, wheel zoom-at-cursor, dbl-click recentre, 1 finger orbit, 2 fingers pan+pinch, WASD/QE fly.
import { bus, UI } from './state.js';
import { pickBound } from './pick_bound.js';

export class ViewerInput {
  constructor(viewer, el) {
    this.v = viewer; this.el = el; this.mode = 'orbit'; this.ptrs = new Map(); this.A = null; this.hover = null; this.keys = new Set();
    this.drag = null; this.hoverTimer = 0; this.pending = null; this.lastPos = [0, 0];
    el.style.touchAction = 'none';
    el.addEventListener('pointerdown', (e) => this.down(e)); el.addEventListener('pointermove', (e) => this.move(e));
    el.addEventListener('pointerup', (e) => this.up(e)); el.addEventListener('pointercancel', (e) => this.up(e, true));
    el.addEventListener('pointerleave', () => { this.setHover(null); });
    el.addEventListener('wheel', (e) => this.wheel(e), { passive: false });
    el.addEventListener('dblclick', (e) => this.dbl(e)); el.addEventListener('contextmenu', (e) => e.preventDefault());
    window.addEventListener('keydown', (e) => this.key(e, true)); window.addEventListener('keyup', (e) => this.key(e, false));
    window.addEventListener('blur', () => this.keys.clear());
    viewer.fly = (now) => this.flyStep(now);
  }

  rel(e) { const r = this.el.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; }
  setMode(m) {
    if (m === this.mode) return; this.mode = m; this.cancel(); this.el.style.cursor = m === 'measure' ? 'crosshair' : '';
    this.v.setMeasureGeometry(m === 'measure'); bus.emit('mode', m);
  }
  cancel() { if (this.A) { this.A = null; this.pushProv(null); bus.emit('measure:pending', null); } }
  pushProv(hoverB) { this.v.setMeasureOverlay(this.v.meas.list, this.A ? { a: this.A, b: hoverB } : null, this.v.meas.sel); bus.emit('measure:preview', this.A && hoverB ? { a: this.A, b: hoverB } : null); }

  down(e) {
    this.el.focus({ preventScroll: true }); this.el.setPointerCapture(e.pointerId);
    const [x, y] = this.rel(e); this.ptrs.set(e.pointerId, { x, y, sx: x, sy: y, btn: e.button, shift: e.shiftKey, t: performance.now() });
    this.drag = { moved: 0, pinch: this.ptrs.size === 2 ? this.pinchState() : null };
    this.setHover(null);
  }
  pinchState() { const [a, b] = [...this.ptrs.values()]; return { d: Math.hypot(a.x - b.x, a.y - b.y), cx: (a.x + b.x) / 2, cy: (a.y + b.y) / 2 }; }

  move(e) {
    const [x, y] = this.rel(e), p = this.ptrs.get(e.pointerId); this.lastPos = [x, y];
    if (!p) { this.scheduleHover(x, y); return; }
    const dx = x - p.x, dy = y - p.y; p.x = x; p.y = y; const cam = this.v.cam, d = this.drag; d.moved += Math.abs(dx) + Math.abs(dy);
    if (this.ptrs.size === 1) {
      if (p.btn === 2 || p.btn === 1 || p.shift) cam.pan(dx, dy, this.v.cssH); else cam.orbit(dx, dy);
      this.v.touchMove();
    } else if (this.ptrs.size === 2 && d.pinch) {
      const s = this.pinchState(), r = this.el.getBoundingClientRect();
      cam.pan(s.cx - d.pinch.cx, s.cy - d.pinch.cy, this.v.cssH);
      if (d.pinch.d > 0 && s.d > 0) cam.zoomAt(s.d / d.pinch.d, (2 * s.cx / r.width) - 1, 1 - 2 * s.cy / r.height);
      this.drag.pinch = s; this.v.touchMove();
    }
  }
  up(e, cancelled) {
    const p = this.ptrs.get(e.pointerId); this.ptrs.delete(e.pointerId);
    if (this.ptrs.size === 1) this.drag.pinch = null;
    if (!p || cancelled) return;
    const click = this.drag && this.drag.moved < 5 && this.ptrs.size === 0 && p.btn === 0 && !p.shift;
    if (click && this.mode === 'measure') this.clickMeasure(...this.rel(e));
    else if (click) this.clickSelect(...this.rel(e));
  }

  wheel(e) {
    e.preventDefault(); const [x, y] = this.rel(e), r = this.el.getBoundingClientRect();
    let dy = e.deltaY; if (e.deltaMode === 1) dy *= 16; else if (e.deltaMode === 2) dy *= 100;
    const f = Math.exp(-dy * 0.0016 * (e.ctrlKey ? 3 : 1)), s = this.v.cam.shift;
    this.v.cam.anim = null; this.v.cam.zoomAt(f, (2 * x / r.width - 1) - s[0], (1 - 2 * y / r.height) - s[1]); this.v.touchMove(); this.setHover(null);
  }
  dbl(e) {
    const [x, y] = this.rel(e), h = this.v.pickAt(x, y, 6); if (!h) return;
    this.v.cam.animateTo({ target: h.p.map((c, i) => c - this.v.center[i]) , dist: this.v.cam.dist * 0.6 }, 250);
  }

  // ---- hover + coordinate readout (GPU pick after the mouse rests)
  scheduleHover(x, y) {
    clearTimeout(this.hoverTimer);
    const i = this.v.hoverTraj(x, y); if (i !== this.v.hoverIdx) { this.v.hoverIdx = i; this.v.dirty = true; bus.emit('traj:hover', i); }
    this.hoverTimer = setTimeout(() => this.doHover(x, y), 70);
  }
  doHover(x, y) {
    if (this.ptrs.size) return; const h = this.v.pickAt(x, y, this.mode === 'measure' ? 7 : 4);
    this.setHover(h); if (this.mode === 'measure' && this.A) this.pushProv(h ? h.p : null);
  }
  setHover(h) { this.hover = h; bus.emit('hover', h); }

  // ---- measurement
  clickMeasure(x, y) {
    const h = this.v.pickAt(x, y, 8); if (!h) return;
    const layer = UI.layers.mesh && this.v.levelObj('mesh', false) ? 'mesh' : 'points';
    if (!this.A) { this.A = h.p; this.pushProv(null); bus.emit('measure:pending', { a: h.p }); }
    else { const a = this.A; this.A = null; this.pushProv(null); bus.emit('measure:pending', null); bus.emit('measure:new', { a, b: h.p, layer, bound: pickBound(this.v, layer) }); }
  }
  clickSelect() { /* reserved: selecting measurement by clicking its label is handled in the HUD */ }

  // ---- keyboard fly (WASD move, Q/E down/up); ignored when typing
  key(e, down) {
    if (e.target.closest?.('input,textarea,select,[contenteditable]') || e.ctrlKey || e.metaKey || e.altKey) return;
    const k = e.key.toLowerCase(); if ('wasdqe'.includes(k) && k.length === 1) { if (down) this.keys.add(k); else this.keys.delete(k); }
    if (e.key === 'Escape' && down) this.cancel();
  }
  flyStep(now) {
    if (!this.keys.size) { this.lastFly = 0; return false; }
    const dt = this.lastFly ? Math.min(0.05, (now - this.lastFly) / 1000) : 0.016; this.lastFly = now;
    const s = this.v.cam.dist * 0.7 * dt * (this.keys.has('shift') ? 3 : 1), k = this.keys;
    this.v.cam.fly(((k.has('w') ? 1 : 0) - (k.has('s') ? 1 : 0)) * s, ((k.has('d') ? 1 : 0) - (k.has('a') ? 1 : 0)) * s, ((k.has('e') ? 1 : 0) - (k.has('q') ? 1 : 0)) * s);
    this.v.lastMove = now; return true;
  }
}
