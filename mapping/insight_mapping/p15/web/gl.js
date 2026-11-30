// gl.js — minimal WebGL2 renderer for P15 containers (no libraries).
//
// Interface (used by viewer.js):
//   const r = new Renderer(canvas);                 r.ok / r.error
//   r.resize(wPx, hPx)                              resize canvas + pick FBO
//   r.center = [cx,cy,cz]                           scene origin subtracted from world coords (float32 safety)
//   obj = r.upload(container)                       container = parseContainer() result -> GPU object {kind,count,tris,bytes,...}
//   r.free(obj)
//   r.begin(P, clearRGBA)                           P = frame params (see viewer.frameParams)
//   r.drawPoints(obj,P) / r.drawMesh(obj,P,wire)    / r.drawOverlay(ov,P,{dots,alpha,depth})
//   r.beginPick(P) -> draw* with pick=true -> r.readPick(x,y,radius,P) -> {x,y,d} | null  (linear eye depth, px coords)
//   ov = r.makeOverlay(maxVerts); r.setOverlay(ov, Float32Array(n*8), n, mode)   interleaved pos3 rgba4 size1
// All GPU data stays uint16-quantised; dequantisation happens in the vertex shader.
import * as SH from './shaders.js';

const UNI = ['u_view', 'u_proj', 'u_org', 'u_ext', 'u_size', 'u_atten', 'u_ref', 'u_maxsz', 'u_cmode', 'u_zr', 'u_dr', 'u_light', 'u_upv',
  'u_clip', 'u_hasN', 'u_nf', 'u_flat', 'u_alpha', 'u_dot', 'u_dpr'];

export class Renderer {
  constructor(canvas) {
    this.canvas = canvas; this.center = [0, 0, 0]; this.ok = false; this.error = null;
    this.f32 = new Float32Array(16); this.w = 1; this.h = 1; this.pickFbo = null; this.lost = false;
    this.gl = canvas.getContext('webgl2', { antialias: true, alpha: true, premultipliedAlpha: true, preserveDrawingBuffer: false, powerPreference: 'high-performance' });
    if (!this.gl) { this.error = 'WebGL2 not available'; return; }
    try { this.init(); this.ok = true; } catch (e) { this.error = String(e.message || e); console.error(e); }
  }

  init() {
    const gl = this.gl;
    this.progs = {
      points: this.prog(SH.pointsVS(), SH.pointsFS(false)), pointsPick: this.prog(SH.pointsVS(), SH.pointsFS(true)),
      mesh: this.prog(SH.meshVS(), SH.meshFS(false)), meshPick: this.prog(SH.meshVS(), SH.meshFS(true)),
      line: this.prog(SH.LINE_VS, SH.LINE_FS),
    };
    gl.vertexAttrib3f(2, 0, 0, 0); // absent-normal default
    gl.vertexAttrib3f(1, 1, 1, 1);
    this.maxPoint = gl.getParameter(gl.ALIASED_POINT_SIZE_RANGE)[1];
    this.makePickFbo();
  }

  prog(vs, fs) {
    const gl = this.gl, p = gl.createProgram();
    for (const [type, src] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs]]) {
      const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error('shader: ' + gl.getShaderInfoLog(s));
      gl.attachShader(p, s);
    }
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error('link: ' + gl.getProgramInfoLog(p));
    const loc = {}; for (const n of UNI) loc[n] = gl.getUniformLocation(p, n);
    return { p, loc };
  }

  resize(w, h) {
    w = Math.max(1, Math.round(w)); h = Math.max(1, Math.round(h));
    if (w === this.w && h === this.h && this.canvas.width === w) return;
    this.w = this.canvas.width = w; this.h = this.canvas.height = h;
    if (this.ok) this.makePickFbo();
  }

  makePickFbo() {
    const gl = this.gl;
    if (this.pickFbo) { gl.deleteFramebuffer(this.pickFbo); gl.deleteTexture(this.pickTex); gl.deleteRenderbuffer(this.pickDepth); }
    this.pickTex = gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D, this.pickTex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, this.w, this.h, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST); gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    this.pickDepth = gl.createRenderbuffer(); gl.bindRenderbuffer(gl.RENDERBUFFER, this.pickDepth);
    gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT24, this.w, this.h);
    this.pickFbo = gl.createFramebuffer(); gl.bindFramebuffer(gl.FRAMEBUFFER, this.pickFbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, this.pickTex, 0);
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, this.pickDepth);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    this.pickPatch = new Uint8Array(4 * 15 * 15);
  }

  // ------------------------------------------------------------------ resources
  /** Upload a parsed container ({header, blobs:{pos,col,nrm?,idx?}}). Typed arrays are views over the response buffer. */
  upload(c) {
    const gl = this.gl, hd = c.header, B = c.blobs;
    const vao = gl.createVertexArray(); gl.bindVertexArray(vao);
    const bufs = [];
    const attr = (loc, data, size, type, norm) => {
      const b = gl.createBuffer(); bufs.push(b); gl.bindBuffer(gl.ARRAY_BUFFER, b);
      gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, size, type, norm, 0, 0); return b;
    };
    attr(0, B.pos, 3, gl.UNSIGNED_SHORT, true);
    attr(1, B.col, 3, gl.UNSIGNED_BYTE, true);
    if (B.nrm) attr(2, B.nrm, 3, gl.BYTE, true); else gl.disableVertexAttribArray(2);
    let ibuf = null, tris = 0;
    if (B.idx) {
      ibuf = gl.createBuffer(); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibuf);
      gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, B.idx, gl.STATIC_DRAW); tris = B.idx.length / 3;
    }
    gl.bindVertexArray(null);
    return this.gpuObject(c, vao, bufs, ibuf, tris);
  }
  gpuObject(c, vao, bufs, ibuf, tris) {
    const hd = c.header, B = c.blobs, bb = hd.bbox;
    return {
      kind: hd.kind, vao, bufs, ibuf, count: hd.count, tris, hasN: !!B.nrm,
      bmin: bb[0].slice(), ext: [bb[1][0] - bb[0][0], bb[1][1] - bb[0][1], bb[1][2] - bb[0][2]],
      bytes: B.pos.byteLength + B.col.byteLength + (B.nrm ? B.nrm.byteLength : 0) + (B.idx ? B.idx.byteLength : 0),
      idxCpu: B.idx && tris <= 2.5e6 ? B.idx : null, wire: null,
    };
  }

  /**
   * Same as upload() but large containers are copied to the GPU in <=4 ms slices per animation frame (bufferData(size) + bufferSubData chunks),
   * so a 200 MB LOD never blocks the main thread / orbit interaction. The object is only returned (and drawable) when complete. signal aborts.
   */
  async uploadAsync(c, signal, sliceMs = 4) {
    const B = c.blobs, total = B.pos.byteLength + B.col.byteLength + (B.nrm ? B.nrm.byteLength : 0) + (B.idx ? B.idx.byteLength : 0);
    if (total < (6 << 20)) return this.upload(c);
    const gl = this.gl, vao = gl.createVertexArray(), bufs = []; let ibuf = null, tris = 0, t0 = performance.now();
    const cancel = () => { for (const b of bufs) gl.deleteBuffer(b); if (ibuf) gl.deleteBuffer(ibuf); gl.deleteVertexArray(vao); };
    const fill = async (target, data, bind) => {
      gl.bufferData(target, data.byteLength, gl.STATIC_DRAW); const step = (4 << 20) / data.BYTES_PER_ELEMENT;
      for (let o = 0; o < data.length; o += step) {
        if (performance.now() - t0 > sliceMs) { await new Promise((r) => requestAnimationFrame(r)); t0 = performance.now(); if (signal?.aborted || this.lost) throw new DOMException('aborted', 'AbortError'); bind(); }
        gl.bufferSubData(target, o * data.BYTES_PER_ELEMENT, data, o, Math.min(step, data.length - o));
      }
    };
    try {
      const attr = async (loc, data, size, type, norm) => {
        const b = gl.createBuffer(); bufs.push(b); const bind = () => gl.bindBuffer(gl.ARRAY_BUFFER, b); bind(); await fill(gl.ARRAY_BUFFER, data, bind);
        gl.bindVertexArray(vao); bind(); gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, size, type, norm, 0, 0); gl.bindVertexArray(null);
      };
      await attr(0, B.pos, 3, gl.UNSIGNED_SHORT, true); await attr(1, B.col, 3, gl.UNSIGNED_BYTE, true);
      if (B.nrm) await attr(2, B.nrm, 3, gl.BYTE, true); else { gl.bindVertexArray(vao); gl.disableVertexAttribArray(2); gl.bindVertexArray(null); }
      if (B.idx) {
        ibuf = gl.createBuffer(); const bind = () => { gl.bindVertexArray(vao); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibuf); }; bind();
        await fill(gl.ELEMENT_ARRAY_BUFFER, B.idx, bind); gl.bindVertexArray(null); tris = B.idx.length / 3;
      }
    } catch (e) { cancel(); throw e; }
    return this.gpuObject(c, vao, bufs, ibuf, tris);
  }

  /** Lazily build the edge index buffer for wireframe (mesh <= 2.5 M triangles). Returns false if too large. */
  ensureWire(o) {
    if (o.wire) return true;
    if (!o.idxCpu) return false;
    const gl = this.gl, I = o.idxCpu, n = o.tris, E = new Uint32Array(n * 6);
    for (let t = 0, k = 0; t < n; t++, k += 6) {
      const a = I[3 * t], b = I[3 * t + 1], c = I[3 * t + 2];
      E[k] = a; E[k + 1] = b; E[k + 2] = b; E[k + 3] = c; E[k + 4] = c; E[k + 5] = a;
    }
    const vao = gl.createVertexArray(); gl.bindVertexArray(vao);
    const rebind = [[0, 3, gl.UNSIGNED_SHORT, true], [1, 3, gl.UNSIGNED_BYTE, true], [2, 3, gl.BYTE, true]];
    rebind.forEach(([loc, size, type, norm], i) => {
      if (!o.bufs[i]) return; gl.bindBuffer(gl.ARRAY_BUFFER, o.bufs[i]); gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, size, type, norm, 0, 0);
    });
    const ib = gl.createBuffer(); gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ib); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, E, gl.STATIC_DRAW);
    gl.bindVertexArray(null); o.wire = { vao, ib, n: n * 6 }; return true;
  }

  free(o) {
    if (!o || !this.ok || this.lost) return;
    const gl = this.gl; gl.deleteVertexArray(o.vao); o.bufs.forEach((b) => gl.deleteBuffer(b)); if (o.ibuf) gl.deleteBuffer(o.ibuf);
    if (o.wire) { gl.deleteVertexArray(o.wire.vao); gl.deleteBuffer(o.wire.ib); }
    o.vao = null;
  }

  makeOverlay(maxVerts) {
    const gl = this.gl, vao = gl.createVertexArray(), buf = gl.createBuffer();
    gl.bindVertexArray(vao); gl.bindBuffer(gl.ARRAY_BUFFER, buf); gl.bufferData(gl.ARRAY_BUFFER, maxVerts * 32, gl.DYNAMIC_DRAW);
    gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 32, 0);
    gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 32, 12);
    gl.enableVertexAttribArray(2); gl.vertexAttribPointer(2, 1, gl.FLOAT, false, 32, 28);
    gl.bindVertexArray(null);
    return { vao, buf, n: 0, max: maxVerts, mode: gl.LINES };
  }
  /** data: Float32Array of n interleaved vertices [x,y,z (centred), r,g,b,a, size]; mode: 'lines'|'strip'|'points' */
  setOverlay(ov, data, n, mode = 'lines') {
    const gl = this.gl; n = Math.min(n, ov.max);
    gl.bindBuffer(gl.ARRAY_BUFFER, ov.buf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, data, 0, n * 8);
    ov.n = n; ov.mode = mode === 'strip' ? gl.LINE_STRIP : mode === 'points' ? gl.POINTS : gl.LINES;
  }

  // ------------------------------------------------------------------ drawing
  begin(P, clear) {
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, null); gl.viewport(0, 0, this.w, this.h);
    gl.clearColor(clear[0], clear[1], clear[2], clear[3]); gl.clearDepth(1);
    gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL); gl.disable(gl.BLEND); gl.enable(gl.CULL_FACE); gl.disable(gl.CULL_FACE);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  }
  beginPick() {
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.pickFbo); gl.viewport(0, 0, this.w, this.h);
    gl.clearColor(0, 0, 0, 0); gl.clearDepth(1); gl.disable(gl.BLEND); gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LEQUAL);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  }
  endPick() { this.gl.bindFramebuffer(this.gl.FRAMEBUFFER, null); }

  common(pr, P, o) {
    const gl = this.gl, L = pr.loc, f = this.f32;
    gl.useProgram(pr.p);
    f.set(P.view); gl.uniformMatrix4fv(L.u_view, false, f); f.set(P.proj); gl.uniformMatrix4fv(L.u_proj, false, f);
    if (o) {
      const c = this.center;
      gl.uniform3f(L.u_org, o.bmin[0] - c[0], o.bmin[1] - c[1], o.bmin[2] - c[2]); gl.uniform3f(L.u_ext, o.ext[0], o.ext[1], o.ext[2]);
      gl.uniform1f(L.u_hasN, o.hasN ? 1 : 0);
    }
    gl.uniform2f(L.u_clip, P.clip[0], P.clip[1]); gl.uniform2f(L.u_nf, P.near, P.far);
    gl.uniform1i(L.u_cmode, P.cmode); gl.uniform2f(L.u_zr, P.zr[0], P.zr[1]); gl.uniform2f(L.u_dr, P.dr[0], P.dr[1]);
    gl.uniform1f(L.u_light, P.light ? 1 : 0); gl.uniform3f(L.u_upv, P.upv[0], P.upv[1], P.upv[2]);
  }

  drawPoints(o, P, pick = false, count = o.count) {
    if (!o.vao) return; const gl = this.gl, pr = pick ? this.progs.pointsPick : this.progs.points;
    this.common(pr, P, o);
    gl.uniform1f(pr.loc.u_size, P.pointSize * P.dpr); gl.uniform1f(pr.loc.u_atten, P.atten ? 1 : 0);
    gl.uniform1f(pr.loc.u_ref, P.dist); gl.uniform1f(pr.loc.u_maxsz, Math.min(this.maxPoint, 64));
    gl.bindVertexArray(o.vao); gl.drawArrays(gl.POINTS, 0, count); gl.bindVertexArray(null);
  }

  drawMesh(o, P, pick = false, wire = false) {
    if (!o.vao) return; const gl = this.gl, pr = pick ? this.progs.meshPick : this.progs.mesh;
    this.common(pr, P, o);
    gl.uniform4f(pr.loc.u_flat, 0, 0, 0, 0);
    const doWire = wire && !pick && this.ensureWire(o); // builds a second VAO: must happen before binding o.vao
    gl.bindVertexArray(o.vao);
    if (doWire) { gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1, 1); }
    gl.drawElements(gl.TRIANGLES, o.tris * 3, gl.UNSIGNED_INT, 0);
    gl.disable(gl.POLYGON_OFFSET_FILL);
    if (wire && !pick && o.wire) {
      gl.uniform4f(pr.loc.u_flat, 0.03, 0.05, 0.08, 1); gl.bindVertexArray(o.wire.vao);
      gl.drawElements(gl.LINES, o.wire.n, gl.UNSIGNED_INT, 0);
    }
    gl.bindVertexArray(null);
  }

  /** opts: {dots:boolean, alpha:number, depth:boolean} */
  drawOverlay(ov, P, { dots = false, alpha = 1, depth = true } = {}) {
    if (!ov || !ov.n) return; const gl = this.gl, pr = this.progs.line;
    gl.useProgram(pr.p);
    this.f32.set(P.view); gl.uniformMatrix4fv(pr.loc.u_view, false, this.f32); this.f32.set(P.proj); gl.uniformMatrix4fv(pr.loc.u_proj, false, this.f32);
    gl.uniform1f(pr.loc.u_alpha, alpha); gl.uniform1f(pr.loc.u_dpr, P.dpr); gl.uniform1f(pr.loc.u_dot, dots ? (dots === 'plain' ? 2 : 1) : 0);
    if (depth) gl.enable(gl.DEPTH_TEST); else gl.disable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.bindVertexArray(ov.vao); gl.drawArrays(dots ? gl.POINTS : ov.mode, 0, ov.n); gl.bindVertexArray(null);
    gl.disable(gl.BLEND); gl.enable(gl.DEPTH_TEST);
  }

  /** Read a (2r+1)^2 patch around canvas pixel (x,y) from the pick FBO; returns nearest-to-centre hit {x,y,d} or null. */
  readPick(x, y, r, P) {
    const gl = this.gl; r = Math.min(r, 7); const n = 2 * r + 1;
    const x0 = Math.max(0, Math.min(this.w - n, Math.round(x) - r)), y0 = Math.max(0, Math.min(this.h - n, Math.round(this.h - 1 - y) - r));
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.pickFbo);
    gl.readPixels(x0, y0, n, n, gl.RGBA, gl.UNSIGNED_BYTE, this.pickPatch);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    let best = null, bd = 1e9; const px = Math.round(x), py = Math.round(this.h - 1 - y);
    for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
      const k = 4 * (j * n + i); if (this.pickPatch[k + 3] === 0) continue;
      const dd = (x0 + i - px) ** 2 + (y0 + j - py) ** 2; if (dd >= bd) continue; bd = dd;
      const v = this.pickPatch[k] * 65536 + this.pickPatch[k + 1] * 256 + this.pickPatch[k + 2];
      best = { x: x0 + i + 0.5, y: this.h - (y0 + j + 0.5), d: P.near + v / 16777215 * (P.far - P.near) };
    }
    return best;
  }
}
