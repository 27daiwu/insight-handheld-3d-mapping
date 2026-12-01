// shaders.js — GLSL ES 3.00 sources for the WebGL2 renderer.
// Programs: points / mesh (each with a PICK variant writing packed linear eye depth) and line / dot overlays.
// Positions arrive as normalised uint16 in [0,1]: p = u_org + a_q*u_ext, where u_org = bbox_min - scene_center (float32-safe).

const HEAD = '#version 300 es\nprecision highp float;\nprecision highp int;\n';

const COMMON_FS = `
uniform int u_cmode;      // 0 rgb 1 height 2 depth 3 normal 4 flat
uniform vec2 u_zr;        // height colour range (centred world z)
uniform vec2 u_dr;        // depth colour range (eye distance)
uniform float u_light;    // 1 = lit
uniform vec3 u_upv;       // world up in view space (hemisphere light)
uniform vec2 u_clip;      // z clip (centred world): keep u_clip.x <= z <= u_clip.y
uniform float u_hasN;
vec3 turbo(float x){
  x = clamp(x,0.,1.);
  vec4 v4 = vec4(1.0, x, x*x, x*x*x); vec2 v2 = v4.zw * v4.z;
  return clamp(vec3(
    dot(v4, vec4(0.13572138, 4.61539260, -42.66032258, 132.13108234)) + dot(v2, vec2(-152.94239396, 59.28637943)),
    dot(v4, vec4(0.09140261, 2.19418839, 4.84296658, -14.18503333)) + dot(v2, vec2(4.27729857, 2.82956604)),
    dot(v4, vec4(0.10667330, 12.64194608, -60.58204836, 110.36276771)) + dot(v2, vec2(-89.90310912, 27.34824973))), 0., 1.);
}
vec3 colorize(vec3 rgb, float wz, float d, vec3 nw){
  if (u_cmode == 1) return turbo((wz - u_zr.x) / max(u_zr.y - u_zr.x, 1e-6));
  if (u_cmode == 2) return turbo((d - u_dr.x) / max(u_dr.y - u_dr.x, 1e-6));
  if (u_cmode == 3) return nw * 0.5 + 0.5;
  if (u_cmode == 4) return vec3(0.74, 0.76, 0.80);
  return rgb;
}
vec3 shade(vec3 c, vec3 nv){
  if (u_light < 0.5) return c;
  float hemi = dot(nv, u_upv) * 0.5 + 0.5;
  float head = abs(nv.z);
  return c * (0.28 + 0.30 * hemi + 0.50 * head);
}
vec4 packDepth(float d, vec2 nf){
  float v = floor(clamp((d - nf.x) / (nf.y - nf.x), 0., 1.) * 16777215. + 0.5);
  float r = floor(v / 65536.), g = floor(mod(v, 65536.) / 256.), b = mod(v, 256.);
  return vec4(r, g, b, 255.) / 255.;
}
`;

const VS_COMMON = `
layout(location=0) in vec3 a_q;
layout(location=1) in vec3 a_col;
layout(location=2) in vec3 a_nrm;
uniform mat4 u_view, u_proj;
uniform vec3 u_org, u_ext;
out vec3 v_col; out vec3 v_nw; out float v_d; out float v_z; out vec3 v_pw;
vec4 place(){
  vec3 p = u_org + a_q * u_ext;
  vec4 vp = u_view * vec4(p, 1.0);
  v_col = a_col; v_nw = a_nrm; v_d = -vp.z; v_z = p.z; v_pw = p;
  return u_proj * vp;
}
`;

export function pointsVS() {
  return HEAD + VS_COMMON + `
uniform float u_size, u_atten, u_ref, u_maxsz;
void main(){
  gl_Position = place();
  float s = u_size;
  if (u_atten > 0.5) s = u_size * u_ref / max(v_d, 1e-3);
  gl_PointSize = clamp(s, 1.0, u_maxsz);
}`;
}
export function pointsFS(pick) {
  return HEAD + (pick ? '#define PICK\n' : '') + COMMON_FS + `
uniform mat4 u_view; uniform vec2 u_nf;
in vec3 v_col; in vec3 v_nw; in float v_d; in float v_z; in vec3 v_pw;
out vec4 o;
void main(){
  if (v_z < u_clip.x || v_z > u_clip.y) discard;
  vec2 c = gl_PointCoord * 2.0 - 1.0; float r2 = dot(c, c);
  if (r2 > 1.0) discard;
#ifdef PICK
  o = packDepth(v_d, u_nf);
#else
  vec3 nw = u_hasN > 0.5 ? normalize(v_nw) : vec3(0.0, 0.0, 1.0);
  vec3 nv = u_hasN > 0.5 ? normalize(mat3(u_view) * nw) : vec3(c.x, -c.y, sqrt(1.0 - r2));
  vec3 col = colorize(v_col, v_z, v_d, nw);
  o = vec4(shade(col, nv), 1.0);
#endif
}`;
}

export function meshVS() { return HEAD + VS_COMMON + 'void main(){ gl_Position = place(); }'; }
export function meshFS(pick) {
  return HEAD + (pick ? '#define PICK\n' : '') + COMMON_FS + `
uniform mat4 u_view; uniform vec2 u_nf; uniform vec4 u_flat;
in vec3 v_col; in vec3 v_nw; in float v_d; in float v_z; in vec3 v_pw;
out vec4 o;
void main(){
  if (v_z < u_clip.x || v_z > u_clip.y) discard;
#ifdef PICK
  o = packDepth(v_d, u_nf);
#else
  if (u_flat.a > 0.0) { o = vec4(u_flat.rgb, 1.0); return; }
  vec3 nw = u_hasN > 0.5 ? normalize(v_nw) : normalize(cross(dFdx(v_pw), dFdy(v_pw)));
  vec3 nv = normalize(mat3(u_view) * nw);
  if (nv.z < 0.0) { nv = -nv; nw = -nw; }
  vec3 col = colorize(v_col, v_z, v_d, nw);
  o = vec4(shade(col, nv), 1.0);
#endif
}`;
}

// Overlay lines / dots (positions already centred float32, colour RGBA)
export const LINE_VS = HEAD + `
layout(location=0) in vec3 a_pos; layout(location=1) in vec4 a_col; layout(location=2) in float a_size;
uniform mat4 u_view, u_proj; uniform float u_alpha, u_dpr;
out vec4 v_c;
void main(){ gl_Position = u_proj * u_view * vec4(a_pos, 1.0); v_c = vec4(a_col.rgb, a_col.a * u_alpha); gl_PointSize = a_size * u_dpr; }`;
export const LINE_FS = HEAD + `
in vec4 v_c; out vec4 o; uniform float u_dot;
void main(){
  float a = v_c.a;
  if (u_dot > 0.5) { vec2 c = gl_PointCoord * 2.0 - 1.0; float r = length(c); if (r > 1.0) discard;
    vec3 col = (u_dot < 1.5 && r > 0.68) ? vec3(0.04, 0.05, 0.07) : v_c.rgb; o = vec4(col, a); return; }
  o = vec4(v_c.rgb, a);
}`;
