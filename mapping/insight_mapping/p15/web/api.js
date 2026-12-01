// api.js — REST/SSE client for the P15 console backend (contract: mapping/work/p15/contract/API.md).
// All URLs are relative to the page origin. Errors throw ApiError(message, status).
import { bus, S } from './state.js';

export class ApiError extends Error { constructor(msg, status) { super(msg); this.status = status; } }

async function req(method, url, body, signal) {
  let r;
  try {
    r = await fetch(url, { method, signal, headers: body ? { 'Content-Type': 'application/json' } : undefined, body: body ? JSON.stringify(body) : undefined });
  } catch (e) { if (e.name === 'AbortError') throw e; throw new ApiError('网络错误: ' + e.message, 0); }
  if (!r.ok) {
    let m = r.statusText; try { m = (await r.json()).error || m; } catch { /* not json */ }
    throw new ApiError(m, r.status);
  }
  return r.status === 204 ? null : r.json();
}
const get = (u, s) => req('GET', u, null, s);
const enc = encodeURIComponent;

export const api = {
  datasets: () => get('/api/datasets'),
  dataset: (id) => get(`/api/datasets/${enc(id)}`),
  /** -> {params:[...], modes:[...], default_mode}; tolerates the legacy plain-list schema. */
  schema: () => get('/api/params/schema').then((s) => (Array.isArray(s) ? { params: s, modes: [], default_mode: 'standard' } : { params: s.params || [], modes: s.modes || [], default_mode: s.default_mode || 'standard' })),
  jobs: () => get('/api/jobs'),
  startJob: (dataset, params, tag) => req('POST', '/api/jobs', { dataset, params, ...(tag ? { tag } : {}) }),
  cancelJob: (id) => req('POST', `/api/jobs/${enc(id)}/cancel`),
  logs: (run = '*', since = 0, level = '', q = '') => get(`/api/logs?run=${enc(run)}&since=${since}${level ? '&level=' + level : ''}${q ? '&q=' + enc(q) : ''}`),
  resources: () => get('/api/resources'),
  runs: () => get('/api/runs'),
  run: (id) => get(`/api/runs/${enc(id)}`),
  layers: (id) => get(`/api/runs/${enc(id)}/layers`),
  trajectory: (id, signal) => get(`/api/runs/${enc(id)}/layer/trajectory`, signal),
  measurements: (id) => get(`/api/runs/${enc(id)}/measurements`),
  addMeasurement: (id, m) => req('POST', `/api/runs/${enc(id)}/measurements`, m),
  delMeasurement: (id, mid) => req('DELETE', `/api/runs/${enc(id)}/measurements/${enc(mid)}`),
  patchMeasurement: (id, mid, p) => req('PATCH', `/api/runs/${enc(id)}/measurements/${enc(mid)}`, p),
  postprocess: (id, options) => req('POST', `/api/runs/${enc(id)}/postprocess`, { options: options || {} }),
  accuracy: (id) => get(`/api/runs/${enc(id)}/accuracy`),
  /** Exact snap on the ORIGINAL geometry. Polls while the server builds the raycasting scene (HTTP 202). */
  async refine(id, points, { radius_m = 0.05, source = 'auto', signal, onBuilding } = {}) {
    for (let i = 0; i < 400; i++) {
      let r; try { r = await fetch(`/api/runs/${enc(id)}/pick/refine`, { method: 'POST', signal, headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ points, radius_m, source }) }); }
      catch (e) { if (e.name === 'AbortError') throw e; throw new ApiError('网络错误: ' + e.message, 0); }
      if (r.status === 202) { let j = {}; try { j = await r.json(); } catch { /* */ } onBuilding?.(j); await sleep(Math.max(500, Math.min(4000, (j.retry_after_s || Number(r.headers.get('Retry-After')) || 1) * 1000)), signal); continue; }
      if (!r.ok) { let m = r.statusText; try { m = (await r.json()).error || m; } catch { /* */ } throw new ApiError(m, r.status); }
      return r.json();
    }
    throw new ApiError('精确吸附超时', 202);
  },
  deleteRun: (id) => req('DELETE', `/api/runs/${enc(id)}`),
  exportUrl(id, { layer, variant, format, frame }) {
    const q = new URLSearchParams({ layer }); if (variant) q.set('variant', variant); if (format) q.set('format', format); if (frame) q.set('frame', frame);
    return `/api/runs/${enc(id)}/export?${q}`;
  },
  layerUrl(id, layer, params) { return `/api/runs/${enc(id)}/layer/${layer}?${new URLSearchParams(params)}`; },
};

// ------------------------------------------------------------------ binary container
/** Parse a P15 container ArrayBuffer -> {header, blobs:{pos:Uint16Array,col:Uint8Array,nrm?:Int8Array,idx?:Uint32Array}}. Zero-copy views. */
export function parseContainer(buf) {
  const dv = new DataView(buf), hl = dv.getUint32(0, true);
  const header = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, hl)));
  const base = 4 + hl + ((4 - ((4 + hl) % 4)) % 4);
  const T = { uint16: Uint16Array, uint8: Uint8Array, int8: Int8Array, uint32: Uint32Array, int16: Int16Array, float32: Float32Array };
  const blobs = {};
  for (const [k, d] of Object.entries(header.blobs || {})) {
    const C = T[d.dtype]; if (!C) throw new ApiError('unsupported blob dtype ' + d.dtype, 0);
    blobs[k] = new C(buf, base + d.offset, d.length / C.BYTES_PER_ELEMENT);
  }
  if (!blobs.pos || !blobs.col) throw new ApiError('container missing pos/col', 0);
  return { header, blobs };
}

/**
 * Fetch a container with progress, abort and HTTP 202 "building" polling.
 * onProgress({loaded,total,building}) ; resolves parsed container.
 */
export async function fetchContainer(url, { signal, onProgress, maxWaitMs = 600000 } = {}) {
  const t0 = performance.now();
  for (;;) {
    let r;
    try { r = await fetch(url, { signal }); } catch (e) { if (e.name === 'AbortError') throw e; throw new ApiError('网络错误: ' + e.message, 0); }
    if (r.status === 202) {
      let ra = Number(r.headers.get('Retry-After')) || 0; try { const j = await r.json(); ra = ra || j.retry_after_s || 0; onProgress?.({ loaded: 0, total: 0, building: true, info: j }); } catch { onProgress?.({ loaded: 0, total: 0, building: true }); }
      if (performance.now() - t0 > maxWaitMs) throw new ApiError('服务端构建超时', 202);
      await sleep(Math.max(500, Math.min(5000, (ra || 1.5) * 1000)), signal); continue;
    }
    if (!r.ok) { let m = r.statusText; try { m = (await r.json()).error || m; } catch { /* */ } throw new ApiError(m, r.status); }
    const total = Number(r.headers.get('Content-Length')) || 0;
    if (!r.body) { const b = await r.arrayBuffer(); return parseContainer(b); }
    const reader = r.body.getReader(); let loaded = 0, out = total ? new Uint8Array(total) : null; const chunks = [];
    for (;;) {
      const { done, value } = await reader.read(); if (done) break;
      if (out && loaded + value.length <= out.length) out.set(value, loaded); else { if (out) { chunks.push(out.subarray(0, loaded)); out = null; } chunks.push(value); }
      loaded += value.length; onProgress?.({ loaded, total, building: false });
    }
    let buf;
    if (out) buf = out.buffer; else { const all = new Uint8Array(loaded); let o = 0; for (const c of chunks) { all.set(c, o); o += c.length; } buf = all.buffer; }
    return parseContainer(buf);
  }
}
function sleep(ms, signal) {
  return new Promise((res, rej) => {
    const id = setTimeout(res, ms);
    signal?.addEventListener('abort', () => { clearTimeout(id); rej(new DOMException('aborted', 'AbortError')); }, { once: true });
  });
}

// ------------------------------------------------------------------ SSE with fallback polling
let es = null, pollTimer = null, logSince = 0, lastRes = 0;
export function getLogSince() { return logSince; }
export function setLogSince(n) { logSince = n; }

/** Start live updates: EventSource(/api/events) -> bus events 'log','job','resources','run'; falls back to polling. */
export function startLive() {
  const setConn = (c) => { if (S.conn !== c) { S.conn = c; bus.emit('conn', c); } };
  let fails = 0;
  const open = () => {
    if (typeof EventSource === 'undefined') { startPolling(setConn); return; }
    es = new EventSource('/api/events');
    es.onopen = () => { fails = 0; stopPolling(); setConn('live'); };
    for (const ev of ['log', 'job', 'resources', 'run']) {
      es.addEventListener(ev, (m) => { let d; try { d = JSON.parse(m.data); } catch { return; } if (ev === 'log' && d.seq) logSince = Math.max(logSince, d.seq); bus.emit('live:' + ev, d); });
    }
    es.onerror = () => {
      fails++; setConn(fails > 2 ? 'polling' : 'reconnecting');
      if (fails > 2) { startPolling(setConn); } // EventSource keeps retrying by itself; polling covers the gap
    };
  };
  open();
}
function stopPolling() { if (pollTimer) { clearInterval(pollTimer); pollTimer = null; } }
function startPolling(setConn) {
  if (pollTimer) return; setConn('polling');
  pollTimer = setInterval(async () => {
    try {
      const l = await api.logs('*', logSince); logSince = l.next ?? logSince; for (const it of l.items || []) bus.emit('live:log', it);
      const jobs = await api.jobs(); for (const j of jobs) bus.emit('live:job', j);
      const r = await api.resources(); if (r.t !== lastRes) { lastRes = r.t; bus.emit('live:resources', r); }
      if (S.conn === 'offline') setConn('polling');
    } catch { setConn('offline'); }
  }, 2000);
}
