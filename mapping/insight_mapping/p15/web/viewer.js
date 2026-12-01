// viewer.js — 3-D scene: renderer + orbit camera + layers + overlays + GPU picking.
// Interface:
//   const v = new Viewer(canvas, viewportEl)
//   v.setRun(runId, layersInfo)  v.clearRun()  v.invalidate()  v.fit()  v.preset('top'|'front'|'side'|'iso')
//   v.reloadLayer('points'|'mesh')        (after variant/LOD/visibility change)
//   v.setInsets({l,r,t,b})                (free area between floating panels; centres the scene there)
//   v.pickAt(x,y,radius) -> {p:[x,y,z] world, d, px, py} | null     (CSS px relative to canvas; GPU linear-depth pass)
//   v.project(p) -> [x,y,inFront]         v.screenshot() -> Promise<Blob>
//   v.setMeasureOverlay(list, provisional, selectedId)   v.setTrajFrame(i|null)   v.hoverTraj(x,y) -> index|-1
//   v.onFrame = [fn(v)]  called after each render (labels overlay)   bus events: 'viewer:stats','viewer:load','viewer:lost'
import { Renderer } from './gl.js';
import { OrbitCamera } from './camera.js';
import { LayerLoader } from './loader.js';
import { VBuf, buildStatic, buildTraj, frustum } from './scene_overlays.js';
import { UI, bus } from './state.js';
import { api } from './api.js';
import { exactLodMode } from './pick_bound.js';

export const BACKGROUNDS = { dark: ['#0a0e15', '#1b2433'], black: ['#000000', '#05070a'], gray: ['#3b4048', '#5b616c'], white: ['#dfe5ec', '#ffffff'] };
const D2R = Math.PI / 180;
const NO_CLIP = 1e9;

export class Viewer {
  constructor(canvas, viewportEl) {
    this.canvas = canvas; this.vp = viewportEl; this.cam = new OrbitCamera();
    this.r = new Renderer(canvas); this.ok = this.r.ok; this.error = this.r.error;
    this.dpr = Math.min(window.devicePixelRatio || 1, 2); this.cssW = 1; this.cssH = 1;
    this.bbox = null; this.center = [0, 0, 0]; this.diag = 5; this.traj = null; this.runId = null;
    this.rev = 1; this.dirty = true; this.lastMove = 0; this.wasMoving = false; this.onFrame = [];
    this.insets = { l: 0, r: 0, t: 0, b: 0 }; this.pickKey = ''; this.frameIdx = null;
    this.hoverIdx = -1; this.meas = { list: [], prov: null, sel: null };
    this.fps = 0; this.lastStat = 0; this.frames = 0; this.P = { view: this.cam.view, proj: this.cam.proj, clip: [-NO_CLIP, NO_CLIP], zr: [0, 1], dr: [0, 1], upv: [0, 0, 1] };
    this.bufs = { stat: new VBuf(512), traj: new VBuf(1024), trajDots: new VBuf(1024), frus: new VBuf(64), meas: new VBuf(128), measDots: new VBuf(64) };
    this.ov = {}; this.loadState = {};
    if (!this.ok) return;
    this.initGpuState();
    canvas.addEventListener('webglcontextlost', (e) => { e.preventDefault(); this.r.lost = true; bus.emit('viewer:lost', true); });
    canvas.addEventListener('webglcontextrestored', () => this.restoreContext());
    this.applyBackground();
    this.raf = requestAnimationFrame((t) => this.loop(t));
  }

  initGpuState() {
    const r = this.r;
    this.loader = new LayerLoader(r, (ev) => this.onLoad(ev));
    for (const [k, n] of Object.entries({ stat: 4096, traj: 1 << 17, trajDots: 1 << 12, frus: 64, meas: 2048, measDots: 512 })) this.ov[k] = r.makeOverlay(n);
    this.staticDirty = true; this.trajDirty = true; this.measDirty = true;
  }
  restoreContext() {
    try { this.r.lost = false; this.r.init(); this.initGpuState(); this.r.resize(this.cssW * this.dpr, this.cssH * this.dpr); this.r.pickFbo = null; this.r.makePickFbo(); }
    catch (e) { console.error('restore failed', e); return; }
    bus.emit('viewer:lost', false);
    if (this.runId) { this.reloadLayer('points'); this.reloadLayer('mesh'); }
    this.invalidate();
  }

  // ------------------------------------------------------------------ run / layers
  setRun(runId, info) {
    this.runId = runId; this.traj = null; this.frameIdx = null; this.loadState = {}; this.firstDraw = false;
    if (this.ok) this.loader.clearAll();
    this.bbox = info?.bbox || null; this.setBBox(this.bbox);
    this.trajDirty = true; this.staticDirty = true; this.bufs.traj.reset(); this.bufs.trajDots.reset();
    if (!runId || !this.ok) { this.invalidate(); return; }
    this.reloadLayer('points'); this.reloadLayer('mesh');
    api.trajectory(runId).then((t) => { if (this.runId !== runId) return; this.traj = t; this.trajDirty = true; bus.emit('viewer:traj', t); this.invalidate(); }).catch((e) => { bus.emit('viewer:load', { layer: 'trajectory', state: 'error', msg: e.message }); });
    if (this.bbox) this.cam.fit(this.cbox(), 0);
  }
  clearRun() { this.setRun(null, null); }
  setBBox(bb) {
    this.bbox = bb;
    if (bb) {
      this.center = [(bb[0][0] + bb[1][0]) / 2, (bb[0][1] + bb[1][1]) / 2, (bb[0][2] + bb[1][2]) / 2];
      this.diag = Math.max(0.5, Math.hypot(bb[1][0] - bb[0][0], bb[1][1] - bb[0][1], bb[1][2] - bb[0][2]));
    } else { this.center = [0, 0, 0]; this.diag = 5; }
    if (this.ok) this.r.center = this.center;
  }
  reloadLayer(layer) {
    if (!this.ok || !this.runId) return;
    if (layer !== 'points' && layer !== 'mesh') return;
    if (!UI.layers[layer]) { this.loader.clear(layer); this.loadState[layer] = { state: 'idle' }; bus.emit('viewer:load', { layer, state: 'idle' }); this.invalidate(); return; }
    const info = this.layers_info?.[layer];
    this.loader.start(this.runId, layer, { variant: layer === 'mesh' ? UI.layers.meshVariant : 'original', lodMode: this.lodOverride || UI.layers.lod, maxLod: 2 });
  }
  /** "测量时强制原始几何": while measuring, load the highest LOD (full original when it fits the memory budget); restore afterwards. */
  setMeasureGeometry(on) {
    const want = on && UI.measure.exact && !['auto', '2', 'full'].includes(String(UI.layers.lod)) ? exactLodMode() : null;
    if (want === (this.lodOverride || null)) return;
    this.lodOverride = want; this.reloadLayer('points'); this.reloadLayer('mesh');
  }
  onLoad(ev) {
    this.loadState[ev.layer] = ev;
    if (ev.state === 'level' || ev.state === 'done' || ev.state === 'error') (window.__p15perf ||= []).push({ layer: ev.layer, state: ev.state, lod: ev.lod, count: ev.count, tris: ev.tris, t: performance.now() });
    if (ev.state === 'level') {
      const s = this.loader.slot(ev.layer), o = s.levels[s.levels.length - 1]?.obj;
      if (o && !this.bbox) { this.setBBox([o.bmin, o.bmin.map((v, i) => v + o.ext[i])]); this.cam.fit(this.cbox(), 0); this.staticDirty = true; }
      this.rev++;
    }
    bus.emit('viewer:load', ev); this.invalidate();
  }
  /** Currently drawn GPU object of a layer (coarse proxy while moving). */
  levelObj(layer, moving) {
    if (!this.ok) return null; const lv = this.loader.slot(layer).levels; if (!lv.length) return null;
    return moving ? lv[0].obj : lv[lv.length - 1].obj;
  }

  // ------------------------------------------------------------------ geometry helpers
  setInsets(i) { Object.assign(this.insets, i); this.invalidate(); }
  invalidate() { this.dirty = true; this.rev++; }
  touchMove() { this.lastMove = performance.now(); this.dirty = true; }
  /** bbox in scene-centred coordinates (the camera works relative to this.center). */
  cbox() { const c = this.center, b = this.bbox; return [[b[0][0] - c[0], b[0][1] - c[1], b[0][2] - c[2]], [b[1][0] - c[0], b[1][1] - c[1], b[1][2] - c[2]]]; }
  fit() { if (this.bbox) this.cam.fit(this.cbox()); this.dirty = true; }
  preset(n) { this.cam.preset(n); this.dirty = true; }
  ndcShift() { const W = this.cssW, H = this.cssH, i = this.insets; return [(i.l - i.r) / W, (i.b - i.t) / H]; }
  zRange() { const b = this.bbox; return b ? [b[0][2], b[1][2]] : [0, 1]; }

  /** CSS px (relative to canvas) + eye depth -> world coordinates (z-up VIO world, absolute). */
  unproject(px, py, d, out = [0, 0, 0]) {
    const c = this.cam, th = Math.tan(c.fov / 2), s = this.cam.shift;
    const nx = (2 * px / this.cssW - 1) - s[0], ny = (1 - 2 * py / this.cssH) - s[1];
    const xv = nx * th * c.aspect * d, yv = ny * th * d;
    for (let i = 0; i < 3; i++) out[i] = c.eye[i] + c.right[i] * xv + c.upc[i] * yv + c.fwd[i] * d + this.center[i];
    return out;
  }
  /** world (absolute) -> [cssX, cssY, inFront(1/0)] */
  project(p, out = [0, 0, 0]) {
    const v = this.cam.view, q = this.cam.proj, x = p[0] - this.center[0], y = p[1] - this.center[1], z = p[2] - this.center[2];
    const vx = v[0] * x + v[4] * y + v[8] * z + v[12], vy = v[1] * x + v[5] * y + v[9] * z + v[13], vz = v[2] * x + v[6] * y + v[10] * z + v[14];
    const cx = q[0] * vx + q[8] * vz, cy = q[5] * vy + q[9] * vz, w = -vz;
    out[0] = (cx / (w || 1e-9) * 0.5 + 0.5) * this.cssW; out[1] = (1 - (cy / (w || 1e-9) * 0.5 + 0.5)) * this.cssH; out[2] = w > this.cam.near ? 1 : 0; return out;
  }
  worldPerPixel(p) { const d = this.depthOf(p); return 2 * d * Math.tan(this.cam.fov / 2) / this.cssH; }
  depthOf(p) { const e = this.cam.eye, c = this.center, f = this.cam.fwd; return (p[0] - c[0] - e[0]) * f[0] + (p[1] - c[1] - e[1]) * f[1] + (p[2] - c[2] - e[2]) * f[2]; }

  // ------------------------------------------------------------------ overlays
  setMeasureOverlay(list, prov, sel) { this.meas = { list, prov, sel }; this.measDirty = true; this.dirty = true; }
  setTrajFrame(i) { this.frameIdx = i; this.frustDirty = true; this.dirty = true; }
  hoverTraj(x, y) {
    const T = this.traj; if (!T || !UI.layers.trajectory) return -1; const P = T.positions, tmp = [0, 0, 0]; let best = -1, bd = 12 * 12;
    for (let i = 0; i < P.length; i++) { this.project(P[i], tmp); if (!tmp[2]) continue; const dd = (tmp[0] - x) ** 2 + (tmp[1] - y) ** 2; if (dd < bd) { bd = dd; best = i; } }
    return best;
  }
  rebuildOverlays() {
    const V = UI.view, c = this.center;
    if (this.staticDirty) { buildStatic(this.bufs.stat, this.bbox, c, { bbox: V.bbox, axes: V.axes, grid: false }); this.r.setOverlay(this.ov.stat, this.bufs.stat.a, this.bufs.stat.n, 'lines'); this.staticDirty = false; }
    if (this.trajDirty) {
      buildTraj(this.bufs.traj, this.bufs.trajDots, this.traj, c);
      this.r.setOverlay(this.ov.traj, this.bufs.traj.a, this.bufs.traj.n, 'strip'); this.r.setOverlay(this.ov.trajDots, this.bufs.trajDots.a, this.bufs.trajDots.n, 'points'); this.trajDirty = false;
    }
    if (this.frustDirty || this.hoverIdx !== this._hi) {
      const F = this.bufs.frus.reset(), T = this.traj, i = this.frameIdx ?? (this.hoverIdx >= 0 ? this.hoverIdx : null);
      if (T && i != null && T.positions[i]) {
        frustum(F, T.positions[i], T.quats[i], c, this.diag * 0.03);
        const p = T.positions[i]; F.v(p[0] - c[0], p[1] - c[1], p[2] - c[2], [1, 1, 1, 1], 11);
      }
      this.r.setOverlay(this.ov.frus, F.a, F.n, 'lines'); this.frustDirty = false; this._hi = this.hoverIdx;
    }
    if (this.measDirty) {
      const L = this.bufs.meas.reset(), D = this.bufs.measDots.reset(), m = this.meas;
      const add = (a, b, col, sz) => { L.line([a[0] - c[0], a[1] - c[1], a[2] - c[2]], [b[0] - c[0], b[1] - c[1], b[2] - c[2]], col); for (const p of [a, b]) D.v(p[0] - c[0], p[1] - c[1], p[2] - c[2], col, sz); };
      for (const it of m.list) { const approx = it.pending || (it.pick_source && !/^original/.test(it.pick_source)); add(it.a, it.b, it.id === m.sel ? [1, 0.85, 0.2, 1] : approx ? [1, 0.62, 0.2, 1] : [0.2, 0.9, 1, 1], it.id === m.sel ? 11 : 9); }
      if (m.prov) { if (m.prov.b) add(m.prov.a, m.prov.b, [1, 1, 1, 0.9], 9); else D.v(m.prov.a[0] - c[0], m.prov.a[1] - c[1], m.prov.a[2] - c[2], [1, 1, 1, 1], 11); }
      this.r.setOverlay(this.ov.meas, L.a, L.n, 'lines'); this.r.setOverlay(this.ov.measDots, D.a, D.n, 'points'); this.measDirty = false;
    }
  }

  // ------------------------------------------------------------------ frame
  frameParams() {
    const P = this.P, V = UI.view, c = this.cam, z = this.zRange(), ctz = this.center[2];
    P.view = c.view; P.proj = c.proj; P.near = c.near; P.far = c.far; P.dpr = this.dpr; P.dist = c.dist;
    P.pointSize = V.pointSize; P.atten = V.atten; P.light = V.light;
    P.cmode = { rgb: 0, height: 1, depth: 2, normal: 3, flat: 4 }[V.color] ?? 0;
    P.zr[0] = z[0] - ctz; P.zr[1] = z[1] - ctz; P.dr[0] = Math.max(0, c.dist - this.diag * 0.5); P.dr[1] = c.dist + this.diag * 0.5;
    const R = z[1] - z[0] || 1; P.clip[0] = V.zclip ? z[0] + V.zmin * R - ctz : -NO_CLIP; P.clip[1] = V.zclip ? z[0] + V.zmax * R - ctz : NO_CLIP;
    const v = c.view; P.upv[0] = v[8]; P.upv[1] = v[9]; P.upv[2] = v[10];
    return P;
  }
  applyBackground() { const b = BACKGROUNDS[UI.view.bg] || BACKGROUNDS.dark; this.vp.style.background = `radial-gradient(ellipse at 50% 35%, ${b[1]}, ${b[0]})`; }

  resize() {
    const w = this.vp.clientWidth || 1, h = this.vp.clientHeight || 1; this.dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (w === this.cssW && h === this.cssH && this.r.w === Math.round(w * this.dpr)) return;
    this.cssW = w; this.cssH = h; this.canvas.style.width = w + 'px'; this.canvas.style.height = h + 'px';
    if (this.ok) this.r.resize(w * this.dpr, h * this.dpr); this.dirty = true; this.rev++;
  }

  loop(now) {
    this.raf = requestAnimationFrame((t) => this.loop(t));
    if (!this.ok || this.r.lost) return;
    this.resize();
    const animating = this.cam.step(now), moving = now - this.lastMove < 160;
    if (this.fly) this.dirty = this.fly(now) || this.dirty;
    if (animating) { this.lastMove = now; this.dirty = true; }
    if (this.wasMoving && !moving) this.dirty = true; this.wasMoving = moving;
    if (!this.dirty) return;
    this.dirty = false; this.render(moving, now);
  }

  render(moving, now = performance.now()) {
    const r = this.r, V = UI.view, cam = this.cam, t0 = performance.now();
    cam.fov = (V.fov || 50) * D2R; cam.shift = this.ndcShift(); cam.update(this.cssW / this.cssH, this.diag);
    const P = this.frameParams(); this.rebuildOverlays();
    r.begin(P, [0, 0, 0, 0]);
    let pts = 0, tris = 0;
    const mesh = UI.layers.mesh && this.levelObj('mesh', moving), pc = UI.layers.points && this.levelObj('points', moving);
    if (mesh) { r.drawMesh(mesh, P, false, V.wire); tris = mesh.tris; }
    if (pc) { const n = moving && this.loader.slot('points').levels.length < 2 && pc.count > 3e6 ? (pc.count * 0.35) | 0 : pc.count; r.drawPoints(pc, P, false, n); pts = n; }
    r.drawOverlay(this.ov.stat, P, { depth: true });
    if (UI.layers.trajectory) { r.drawOverlay(this.ov.traj, P, { depth: true }); r.drawOverlay(this.ov.traj, P, { depth: false, alpha: 0.25 }); r.drawOverlay(this.ov.trajDots, P, { dots: true, depth: false }); }
    r.drawOverlay(this.ov.frus, P, { depth: false }); r.drawOverlay(this.ov.frus, P, { dots: 'plain', depth: false });
    r.drawOverlay(this.ov.meas, P, { depth: true }); r.drawOverlay(this.ov.meas, P, { depth: false, alpha: 0.35 }); r.drawOverlay(this.ov.measDots, P, { dots: true, depth: false });
    this.stats = { pts, tris, ms: performance.now() - t0, moving };
    if ((pts || tris) && !this.firstDraw) { this.firstDraw = true; (window.__p15perf ||= []).push({ layer: 'viewer', state: 'firstDraw', t: performance.now(), pts, tris }); }
    for (const f of this.onFrame) f(this);
    this.frames++; if (now - this.lastStat > 1000) { this.fps = this.frames * 1000 / (now - this.lastStat); this.frames = 0; this.lastStat = now; bus.emit('viewer:stats', { ...this.stats, fps: this.fps }); }
  }

  /** Force a synchronous render (tests, screenshots). */
  renderNow() { if (!this.ok) return; this.resize(); this.render(false); this.dirty = false; }

  // ------------------------------------------------------------------ picking
  /** GPU pick: linear depth pass at idle LOD; returns nearest hit within `radius` px. */
  pickAt(x, y, radius = 4) {
    if (!this.ok || this.r.lost) return null;
    const r = this.r, P = this.P, cam = this.cam; cam.update(this.cssW / this.cssH, this.diag); this.frameParams();
    const key = this.rev + '|' + cam.rev + '|' + this.cssW + 'x' + this.cssH;
    if (key !== this.pickKey) {
      r.beginPick();
      const mesh = UI.layers.mesh && this.levelObj('mesh', false), pc = UI.layers.points && this.levelObj('points', false);
      if (mesh) r.drawMesh(mesh, P, true); if (pc) r.drawPoints(pc, P, true);
      r.endPick(); this.pickKey = key;
    }
    const hit = r.readPick(x * this.dpr, y * this.dpr, Math.round(radius * this.dpr), P); if (!hit) return null;
    const px = hit.x / this.dpr, py = hit.y / this.dpr;
    return { p: this.unproject(px, py, hit.d), d: hit.d, px, py };
  }

  async screenshot() {
    this.renderNow();
    const c = document.createElement('canvas'); c.width = this.canvas.width; c.height = this.canvas.height; const g = c.getContext('2d');
    const b = BACKGROUNDS[UI.view.bg] || BACKGROUNDS.dark, grd = g.createRadialGradient(c.width / 2, c.height * 0.35, 10, c.width / 2, c.height * 0.35, Math.max(c.width, c.height) * 0.75);
    grd.addColorStop(0, b[1]); grd.addColorStop(1, b[0]); g.fillStyle = grd; g.fillRect(0, 0, c.width, c.height); g.drawImage(this.canvas, 0, 0);
    return new Promise((res) => c.toBlob(res, 'image/png'));
  }
}
