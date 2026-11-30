// scene_overlays.js — builds interleaved overlay vertex data [x,y,z, r,g,b,a, size] (positions relative to scene centre).
// Pure functions + VBuf (growable Float32Array). Used by viewer.js; no GL access here.
import { quatRotate } from './math.js';

export class VBuf {
  constructor(cap = 256) { this.a = new Float32Array(cap * 8); this.n = 0; }
  reset() { this.n = 0; return this; }
  v(x, y, z, c, size = 1) {
    if ((this.n + 1) * 8 > this.a.length) { const b = new Float32Array(this.a.length * 2); b.set(this.a); this.a = b; }
    const o = this.n++ * 8; const a = this.a;
    a[o] = x; a[o + 1] = y; a[o + 2] = z; a[o + 3] = c[0]; a[o + 4] = c[1]; a[o + 5] = c[2]; a[o + 6] = c[3] ?? 1; a[o + 7] = size;
  }
  line(p, q, c) { this.v(p[0], p[1], p[2], c); this.v(q[0], q[1], q[2], c); }
}

const RAMP = [[0.20, 0.35, 0.95], [0.1, 0.8, 0.95], [0.3, 0.9, 0.4], [0.98, 0.85, 0.2], [0.95, 0.3, 0.2]];
export function ramp(t) {
  t = Math.min(1, Math.max(0, t)) * (RAMP.length - 1); const i = Math.min(RAMP.length - 2, Math.floor(t)), f = t - i;
  return [RAMP[i][0] + (RAMP[i + 1][0] - RAMP[i][0]) * f, RAMP[i][1] + (RAMP[i + 1][1] - RAMP[i][1]) * f, RAMP[i][2] + (RAMP[i + 1][2] - RAMP[i][2]) * f, 1];
}

/** bbox edges, XYZ axes at the bbox min corner, ground grid at z=min. */
export function buildStatic(out, bbox, ctr, opt) {
  out.reset(); if (!bbox) return out;
  const lo = [bbox[0][0] - ctr[0], bbox[0][1] - ctr[1], bbox[0][2] - ctr[2]], hi = [bbox[1][0] - ctr[0], bbox[1][1] - ctr[1], bbox[1][2] - ctr[2]];
  const diag = Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]);
  if (opt.bbox) {
    const c = [0.9, 0.75, 0.3, 0.8];
    for (let i = 0; i < 8; i++) for (let b = 0; b < 3; b++) {
      if (i & (1 << b)) continue; const j = i | (1 << b);
      out.line([i & 1 ? hi[0] : lo[0], i & 2 ? hi[1] : lo[1], i & 4 ? hi[2] : lo[2]], [j & 1 ? hi[0] : lo[0], j & 2 ? hi[1] : lo[1], j & 4 ? hi[2] : lo[2]], c);
    }
  }
  if (opt.axes) {
    const L = Math.max(0.2, Math.pow(10, Math.floor(Math.log10(diag * 0.12)))), o = lo;
    out.line(o, [o[0] + L, o[1], o[2]], [1, 0.3, 0.3, 1]); out.line(o, [o[0], o[1] + L, o[2]], [0.3, 0.9, 0.35, 1]); out.line(o, [o[0], o[1], o[2] + L], [0.35, 0.55, 1, 1]);
  }
  if (opt.grid) {
    const step = Math.max(0.1, Math.pow(10, Math.floor(Math.log10(diag / 8)))), c = [0.5, 0.58, 0.68, 0.22];
    const gx0 = Math.floor((lo[0] + ctr[0]) / step) * step - ctr[0], gy0 = Math.floor((lo[1] + ctr[1]) / step) * step - ctr[1];
    const nx = Math.min(80, Math.ceil((hi[0] - gx0) / step) + 1), ny = Math.min(80, Math.ceil((hi[1] - gy0) / step) + 1);
    for (let i = 0; i <= nx; i++) out.line([gx0 + i * step, gy0, lo[2]], [gx0 + i * step, gy0 + ny * step, lo[2]], c);
    for (let j = 0; j <= ny; j++) out.line([gx0, gy0 + j * step, lo[2]], [gx0 + nx * step, gy0 + j * step, lo[2]], c);
  }
  return out;
}

/** Trajectory polyline (strip) + vertex dots, gradient by time; start/end markers go to the dot buffer. */
export function buildTraj(line, dots, traj, ctr) {
  line.reset(); dots.reset(); if (!traj || !traj.positions || !traj.positions.length) return;
  const P = traj.positions, n = P.length;
  for (let i = 0; i < n; i++) {
    const c = ramp(i / Math.max(1, n - 1)); const p = P[i];
    line.v(p[0] - ctr[0], p[1] - ctr[1], p[2] - ctr[2], c);
    if (i % Math.max(1, Math.floor(n / 600)) === 0) dots.v(p[0] - ctr[0], p[1] - ctr[1], p[2] - ctr[2], c, 3);
  }
  const s = P[0], e = P[n - 1];
  dots.v(s[0] - ctr[0], s[1] - ctr[1], s[2] - ctr[2], [0.2, 0.95, 0.45, 1], 13);
  dots.v(e[0] - ctr[0], e[1] - ctr[1], e[2] - ctr[2], [1, 0.3, 0.3, 1], 13);
}

/** Camera frustum (pose quat in optical convention: +z forward, x right, y down) drawn as 8 lines + apex. */
export function frustum(out, pos, quat, ctr, scale, c = [1, 0.85, 0.2, 1]) {
  const a = [pos[0] - ctr[0], pos[1] - ctr[1], pos[2] - ctr[2]], w = scale * 0.8, h = scale * 0.6, f = scale * 1.4, tmp = [0, 0, 0];
  const cs = [[-w, -h], [w, -h], [w, h], [-w, h]].map(([x, y]) => { quatRotate(tmp, quat, [x, y, f]); return [a[0] + tmp[0], a[1] + tmp[1], a[2] + tmp[2]]; });
  for (let i = 0; i < 4; i++) { out.line(a, cs[i], c); out.line(cs[i], cs[(i + 1) % 4], c); }
  quatRotate(tmp, quat, [0, 0, f * 1.6]); out.line(a, [a[0] + tmp[0], a[1] + tmp[1], a[2] + tmp[2]], [1, 1, 1, 0.9]);
}
