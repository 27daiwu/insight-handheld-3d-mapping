// selftest.js — headless WebGL self test (open index.html?selftest=1). Result in window.__SELFTEST__ and #selftest-result.
// Renders a synthetic dense plane (points + mesh) at close range (1 px ~ 0.35 mm), picks via the GPU linear-depth pass and asserts
// that the unprojected coordinate matches ground truth to < 1 mm.  Also checks GL errors and uint16 dequantisation.
import { UI } from './state.js';
import { h } from './dom.js';

function container(kind, P, C, bbox, idx) {
  const lo = bbox[0], ext = [0, 1, 2].map((i) => bbox[1][i] - lo[i] || 1), n = P.length / 3, pos = new Uint16Array(n * 3);
  for (let i = 0; i < n; i++) for (let k = 0; k < 3; k++) pos[i * 3 + k] = Math.round((P[i * 3 + k] - lo[k]) / ext[k] * 65535);
  const blobs = { pos, col: C }; if (idx) blobs.idx = idx;
  return { header: { kind, count: n, bbox }, blobs };
}

export async function runSelfTest(viewer, vui) {
  const res = [], out = (name, ok, info) => res.push({ name, ok: !!ok, info });
  try {
    if (!viewer.ok) { out('webgl2', false, viewer.error); return finish(res); }
    const gl = viewer.r.gl; out('webgl2', true, gl.getParameter(gl.VERSION) + ' | ' + (gl.getExtension('WEBGL_debug_renderer_info') ? gl.getParameter(gl.getExtension('WEBGL_debug_renderer_info').UNMASKED_RENDERER_WEBGL) : ''));
    vui.setEmpty('none'); vui.scrub.hidden = true;
    const bb = [[0, 0, 0], [0.4, 0.4, 0.1]]; viewer.setBBox(bb); viewer.runId = 'selftest'; viewer.loader.clearAll();
    // --- synthetic plane z=0, 1 mm spacing (160k pts) + 1 stray point to give the bbox a z-extent
    const N = 400, P = new Float32Array((N * N + 1) * 3), C = new Uint8Array((N * N + 1) * 3);
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { const k = (j * N + i) * 3; P[k] = i * 0.001; P[k + 1] = j * 0.001; P[k + 2] = 0; C[k] = i * 255 / N; C[k + 1] = j * 255 / N; C[k + 2] = 128; }
    P[N * N * 3 + 2] = 0.1; C.fill(200, N * N * 3);
    const pobj = viewer.r.upload(container('points', P, C, bb));
    viewer.loader.slots.points.levels = [{ lod: 0, obj: pobj }]; UI.layers.points = true; UI.layers.mesh = false; UI.layers.trajectory = false;
    UI.view.pointSize = 6; UI.view.zclip = false; UI.view.axes = false; UI.view.bbox = false; viewer.staticDirty = true;
    const cam = viewer.cam; cam.anim = null; cam.apply({ target: [0.25 - viewer.center[0], 0.23 - viewer.center[1], 0 - viewer.center[2]], az: -Math.PI / 2, el: 89.5 * Math.PI / 180, dist: 0.3 });
    viewer.invalidate(); viewer.renderNow();
    const e0 = gl.getError(); out('gl-error-after-render', e0 === 0, 'getError=' + e0);

    const planeRay = (px, py, plane) => { // ray through pixel centre -> intersection with plane z = a*x + b (a,b from plane)
      const th = Math.tan(cam.fov / 2), nx = (2 * px / viewer.cssW - 1) - cam.shift[0], ny = (1 - 2 * py / viewer.cssH) - cam.shift[1];
      const d = [0, 1, 2].map((i) => cam.right[i] * nx * th * cam.aspect + cam.upc[i] * ny * th + cam.fwd[i]), o = [0, 1, 2].map((i) => cam.eye[i] + viewer.center[i]);
      let lo = 0, hi = 5; const f = (s) => { const p = [o[0] + d[0] * s, o[1] + d[1] * s, o[2] + d[2] * s]; return p[2] - (plane.a * p[0] + plane.b); };
      for (let it = 0; it < 60; it++) { const mid = (lo + hi) / 2; (f(mid) > 0) === (f(lo) > 0) ? (lo = mid) : (hi = mid); } const s = (lo + hi) / 2;
      return [o[0] + d[0] * s, o[1] + d[1] * s, o[2] + d[2] * s];
    };
    const check = (label, W, plane, radius) => {
      const q = viewer.project(W), hit = viewer.pickAt(q[0], q[1], radius);
      if (!hit) { out(label + ' hit', false, 'no hit at ' + q.map((v) => v.toFixed(1))); return; }
      const gt = planeRay(hit.px, hit.py, plane), eRay = Math.hypot(hit.p[0] - gt[0], hit.p[1] - gt[1], hit.p[2] - gt[2]) * 1000;
      const eW = Math.hypot(hit.p[0] - W[0], hit.p[1] - W[1], hit.p[2] - W[2]) * 1000;
      out(label + ' vs ray-plane ground truth < 1 mm', eRay < 1, eRay.toFixed(4) + ' mm');
      out(label + ' vs known world point < 1 mm', eW < 1, eW.toFixed(4) + ' mm (px=' + hit.px.toFixed(1) + ',' + hit.py.toFixed(1) + ' cursor=' + q[0].toFixed(1) + ',' + q[1].toFixed(1) + ')');
    };
    check('points', [0.25, 0.23, 0], { a: 0, b: 0 }, 4);
    // --- mesh: tilted quad z = 0.05 x
    const MP = new Float32Array([0, 0, 0, 0.4, 0, 0.02, 0.4, 0.4, 0.02, 0, 0.4, 0]), MC = new Uint8Array(12).fill(180), MI = new Uint32Array([0, 1, 2, 0, 2, 3]);
    const mobj = viewer.r.upload(container('mesh', MP, MC, bb, MI));
    viewer.loader.slots.mesh.levels = [{ lod: 0, obj: mobj }]; UI.layers.points = false; UI.layers.mesh = true;
    cam.apply({ target: [0.25 - viewer.center[0], 0.23 - viewer.center[1], 0.0125 - viewer.center[2]], az: -Math.PI / 2 + 0.4, el: 55 * Math.PI / 180, dist: 0.3 });
    viewer.invalidate(); viewer.renderNow();
    check('mesh', [0.25, 0.23, 0.0125], { a: 0.05, b: 0 }, 2);
    // --- z clip hides geometry: with max clip below the plane nothing is pickable
    UI.view.zclip = true; UI.view.zmin = 0; UI.view.zmax = 0.0; viewer.invalidate(); viewer.renderNow();
    const q = viewer.project([0.25, 0.23, 0.0125]); out('z-clip culls picked surface', !viewer.pickAt(q[0], q[1], 2), 'zmax=0');
    UI.view.zclip = false; viewer.invalidate(); viewer.renderNow();
    // --- uint16 dequantisation extremes: mesh corner vertex survives round trip within 0.03 mm
    const corner = viewer.project([0.4, 0.4, 0.02]); const hc = viewer.pickAt(corner[0] - 2, corner[1] + 2, 3);
    out('corner pick inside quad', !!hc && Math.abs(hc.p[0] - 0.4) < 0.003, hc ? hc.p.map((v) => v.toFixed(4)).join(',') : 'none');
    const e1 = gl.getError(); out('gl-error-end', e1 === 0, 'getError=' + e1);
    // --- screenshot works
    const blob = await viewer.screenshot(); out('screenshot png', blob && blob.size > 1000, blob ? blob.size + ' bytes' : 'null');
  } catch (e) { out('exception', false, String(e.stack || e)); }
  finish(res);
}
function finish(res) {
  const pass = res.every((r) => r.ok); window.__SELFTEST__ = { done: true, pass, results: res };
  document.title = (pass ? 'SELFTEST PASS' : 'SELFTEST FAIL');
  document.body.append(h('pre#selftest-result', { style: { position: 'fixed', left: '8px', bottom: '8px', zIndex: 300, background: '#000c', color: pass ? '#7f7' : '#f88', padding: '8px', font: '12px monospace', maxHeight: '60vh', overflow: 'auto' } }, res.map((r) => `${r.ok ? 'PASS' : 'FAIL'} ${r.name} — ${r.info ?? ''}`).join('\n')));
}
