// math.js — tiny column-major mat4/vec3 helpers (Float64 on the CPU, uploaded as float32).
// Interface: mat4 = Float64Array(16); all functions write into `out` (no per-frame allocations).

export const mat4 = () => new Float64Array(16);
export const vec3 = (x = 0, y = 0, z = 0) => new Float64Array([x, y, z]);

export function identity(o) { o.fill(0); o[0] = o[5] = o[10] = o[15] = 1; return o; }

/** Perspective with optional principal-point shift (ndc units) used to centre the scene in the free viewport area. */
export function perspective(o, fovy, aspect, near, far, sx = 0, sy = 0) {
  const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
  o.fill(0);
  o[0] = f / aspect; o[5] = f; o[8] = -sx; o[9] = -sy;
  o[10] = (far + near) * nf; o[11] = -1; o[14] = 2 * far * near * nf;
  return o;
}

export function lookAt(o, e, t, up) {
  let zx = e[0] - t[0], zy = e[1] - t[1], zz = e[2] - t[2];
  let l = Math.hypot(zx, zy, zz) || 1; zx /= l; zy /= l; zz /= l;
  let xx = up[1] * zz - up[2] * zy, xy = up[2] * zx - up[0] * zz, xz = up[0] * zy - up[1] * zx;
  l = Math.hypot(xx, xy, xz) || 1; xx /= l; xy /= l; xz /= l;
  const yx = zy * xz - zz * xy, yy = zz * xx - zx * xz, yz = zx * xy - zy * xx;
  o[0] = xx; o[1] = yx; o[2] = zx; o[3] = 0;
  o[4] = xy; o[5] = yy; o[6] = zy; o[7] = 0;
  o[8] = xz; o[9] = yz; o[10] = zz; o[11] = 0;
  o[12] = -(xx * e[0] + xy * e[1] + xz * e[2]);
  o[13] = -(yx * e[0] + yy * e[1] + yz * e[2]);
  o[14] = -(zx * e[0] + zy * e[1] + zz * e[2]);
  o[15] = 1; return o;
}

export function mul(o, a, b) { // o = a*b (o must not alias a/b)
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
    o[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
  }
  return o;
}

/** Transform point by mat4 returning clip coords in `o` (vec4). */
export function transform4(o, m, x, y, z) {
  o[0] = m[0] * x + m[4] * y + m[8] * z + m[12];
  o[1] = m[1] * x + m[5] * y + m[9] * z + m[13];
  o[2] = m[2] * x + m[6] * y + m[10] * z + m[14];
  o[3] = m[3] * x + m[7] * y + m[11] * z + m[15];
  return o;
}

export const sub = (o, a, b) => { o[0] = a[0] - b[0]; o[1] = a[1] - b[1]; o[2] = a[2] - b[2]; return o; };
export const len = (a) => Math.hypot(a[0], a[1], a[2]);
export const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
export const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

/** Rotate vector v by unit quaternion [x,y,z,w] into o. */
export function quatRotate(o, q, v) {
  const [x, y, z, w] = q, vx = v[0], vy = v[1], vz = v[2];
  const tx = 2 * (y * vz - z * vy), ty = 2 * (z * vx - x * vz), tz = 2 * (x * vy - y * vx);
  o[0] = vx + w * tx + (y * tz - z * ty);
  o[1] = vy + w * ty + (z * tx - x * tz);
  o[2] = vz + w * tz + (x * ty - y * tx);
  return o;
}
