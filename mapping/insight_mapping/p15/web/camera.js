// camera.js — orbit camera (z-up) with smooth transitions; pure math, no GL.
// Interface: cam.target/az/el/dist/fov; cam.update(aspect,bboxDiag) fills cam.view/cam.proj/near/far/eye/right/upc/fwd;
// cam.orbit(dx,dy) cam.pan(dx,dy,w,h) cam.zoomAt(f,nx,ny) cam.fit(bbox) cam.preset(name) cam.animateTo(state,ms) cam.step(now)->bool(animating)
import { mat4, vec3, lookAt, perspective, clamp } from './math.js';

const D2R = Math.PI / 180;
export class OrbitCamera {
  constructor() {
    this.target = vec3(); this.az = -45 * D2R; this.el = 30 * D2R; this.dist = 5; this.fov = 50 * D2R;
    this.view = mat4(); this.proj = mat4(); this.near = 0.05; this.far = 100;
    this.eye = vec3(); this.right = vec3(1, 0, 0); this.upc = vec3(0, 0, 1); this.fwd = vec3(0, 1, 0);
    this.up = vec3(0, 0, 1); this.diag = 5; this.anim = null; this.aspect = 1; this.rev = 0; this.shift = [0, 0];
  }

  update(aspect, diag) {
    this.aspect = aspect; if (diag) this.diag = diag;
    const ce = Math.cos(this.el), e = this.eye, t = this.target;
    e[0] = t[0] + this.dist * ce * Math.cos(this.az); e[1] = t[1] + this.dist * ce * Math.sin(this.az); e[2] = t[2] + this.dist * Math.sin(this.el);
    lookAt(this.view, e, t, this.up);
    const v = this.view;
    this.right[0] = v[0]; this.right[1] = v[4]; this.right[2] = v[8];
    this.upc[0] = v[1]; this.upc[1] = v[5]; this.upc[2] = v[9];
    this.fwd[0] = -v[2]; this.fwd[1] = -v[6]; this.fwd[2] = -v[10];
    this.near = Math.max(this.dist * 0.01, this.diag * 1e-4, 1e-3);
    this.far = this.dist + this.diag * 3;
    perspective(this.proj, this.fov, aspect, this.near, this.far, this.shift[0], this.shift[1]);
    return this;
  }

  orbit(dx, dy) {
    this.az -= dx * 0.0065; this.el = clamp(this.el + dy * 0.0065, -89.5 * D2R, 89.5 * D2R); this.rev++;
  }
  /** Pan in screen pixels (dx,dy), canvas size (w,h) in css px. */
  pan(dx, dy, h) {
    const k = 2 * this.dist * Math.tan(this.fov / 2) / h;
    for (let i = 0; i < 3; i++) this.target[i] += (-dx * this.right[i] + dy * this.upc[i]) * k;
    this.rev++;
  }
  /** Zoom by factor f (>1 = closer) keeping the point under ndc (nx,ny) fixed on the target plane. */
  zoomAt(f, nx, ny) {
    const th = Math.tan(this.fov / 2), d0 = this.dist, d1 = clamp(d0 / f, this.diag * 1e-4, this.diag * 20);
    const dx = nx * th * this.aspect, dy = ny * th, s = d0 - d1;
    for (let i = 0; i < 3; i++) this.target[i] += (this.right[i] * dx + this.upc[i] * dy) * s;
    this.dist = d1; this.rev++;
  }
  /** Move along view direction/right/up by metres (fly mode). */
  fly(f, r, u) { for (let i = 0; i < 3; i++) this.target[i] += this.fwd[i] * f + this.right[i] * r + this.upc[i] * u; this.rev++; }

  fit(bb, ms = 300) {
    const c = [(bb[0][0] + bb[1][0]) / 2, (bb[0][1] + bb[1][1]) / 2, (bb[0][2] + bb[1][2]) / 2];
    const r = Math.max(0.5 * Math.hypot(bb[1][0] - bb[0][0], bb[1][1] - bb[0][1], bb[1][2] - bb[0][2]), 0.1);
    const dist = r / Math.sin(Math.min(this.fov, 1.2) / 2) * 0.95;
    this.animateTo({ target: c, dist }, ms);
  }
  preset(name, bb, ms = 300) {
    const P = { top: [this.az, 89.5 * D2R], front: [-90 * D2R, 0], side: [0, 0], back: [90 * D2R, 0], iso: [-45 * D2R, 30 * D2R] }[name];
    if (!P) return;
    const st = { az: P[0], el: P[1] }; if (bb) { /* keep distance, retarget to bbox centre */ }
    this.animateTo(st, ms);
  }
  animateTo(st, ms = 300) {
    if (!ms) { this.apply(st); return; }
    this.anim = { from: { target: [...this.target], az: this.az, el: this.el, dist: this.dist }, to: { ...st }, t0: performance.now(), ms };
    if (st.az != null) { // shortest azimuth path
      let d = (st.az - this.az) % (2 * Math.PI); if (d > Math.PI) d -= 2 * Math.PI; if (d < -Math.PI) d += 2 * Math.PI; this.anim.to.az = this.az + d;
    }
  }
  apply(st) { if (st.target) for (let i = 0; i < 3; i++) this.target[i] = st.target[i]; for (const k of ['az', 'el', 'dist']) if (st[k] != null) this[k] = st[k]; this.rev++; }
  step(now) {
    const a = this.anim; if (!a) return false;
    let k = Math.min(1, (now - a.t0) / a.ms); k = k * k * (3 - 2 * k);
    const o = {}, f = a.from, t = a.to;
    for (const key of ['az', 'el', 'dist']) o[key] = t[key] == null ? f[key] : f[key] + (t[key] - f[key]) * k;
    o.target = t.target ? f.target.map((v, i) => v + (t.target[i] - v) * k) : f.target;
    this.apply(o); if (k >= 1) this.anim = null; return true;
  }
  state() { return { target: [...this.target], az: this.az, el: this.el, dist: this.dist }; }
}
