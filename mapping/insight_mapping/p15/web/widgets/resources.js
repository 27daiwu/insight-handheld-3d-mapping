// widgets/resources.js — 资源 dock tab (sparklines CPU / RAM / GPU util / VRAM / disk) + topbar mini meters.
// Data: GET /api/resources history, SSE 'resources' (bus 'live:resources').
import { h, fmtNum } from '../dom.js';
import { t } from '../i18n.js';
import { bus } from '../state.js';
import { api } from '../api.js';

const HIST = 180;
const cssVar = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim() || '#888';
export const hist = [];
const pct = (a, b) => (b ? a / b * 100 : 0);
const METRICS = [
  { id: 'cpu', label: 'CPU', get: (s) => s.cpu_pct, max: 100, unit: '%', fmt: (v, s) => `${v.toFixed(0)}% · ${s.cpu_cores ?? '?'} ${t('res.cores')}`, color: '--c-info' },
  { id: 'ram', label: 'RAM', get: (s) => pct(s.ram_used_mib, s.ram_total_mib), max: 100, unit: '%', fmt: (v, s) => `${(s.ram_used_mib / 1024).toFixed(1)} / ${(s.ram_total_mib / 1024).toFixed(0)} GiB`, color: '--c-accent' },
  { id: 'gpu', label: 'GPU', get: (s) => s.gpu?.util_pct, max: 100, unit: '%', fmt: (v, s) => `${v.toFixed(0)}% · ${s.gpu?.temp_c ?? '—'}°C · ${s.gpu?.power_w != null ? Math.round(s.gpu.power_w) + ' W' : ''}`, color: '--c-ok' },
  { id: 'vram', label: 'VRAM', get: (s) => (s.gpu ? pct(s.gpu.mem_used_mib, s.gpu.mem_total_mib) : undefined), max: 100, unit: '%', fmt: (v, s) => `${(s.gpu.mem_used_mib / 1024).toFixed(1)} / ${(s.gpu.mem_total_mib / 1024).toFixed(0)} GiB`, color: '--c-warn' },
  { id: 'disk', label: t('res.disk'), get: (s) => s.disk_free_gib, max: null, unit: 'GiB', fmt: (v) => `${v.toFixed(0)} GiB ${t('res.free')}`, color: '--c-mute' },
];

function draw(cv, vals, max, color) {
  const dpr = window.devicePixelRatio || 1, w = cv.clientWidth, hh = cv.clientHeight; if (!w || !hh) return;
  if (cv.width !== Math.round(w * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(hh * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, hh);
  g.strokeStyle = cssVar('--border'); g.lineWidth = 1; g.beginPath(); for (let i = 1; i < 4; i++) { const y = Math.round(hh * i / 4) + 0.5; g.moveTo(0, y); g.lineTo(w, y); } g.stroke();
  const pts = vals.filter((v) => v != null); if (pts.length < 2) return;
  const hi = max ?? Math.max(1, ...pts) * 1.1, lo = max ? 0 : Math.min(...pts) * 0.9, n = vals.length, step = w / (HIST - 1), x0 = w - (n - 1) * step;
  const Y = (v) => hh - 2 - (Math.min(hi, Math.max(lo, v)) - lo) / (hi - lo || 1) * (hh - 4);
  g.beginPath(); let first = true; vals.forEach((v, i) => { if (v == null) { first = true; return; } const x = x0 + i * step, y = Y(v); if (first) { g.moveTo(x, y); first = false; } else g.lineTo(x, y); });
  g.strokeStyle = cssVar(color); g.lineWidth = 1.6; g.stroke();
  g.lineTo(w, hh); g.lineTo(x0, hh); g.closePath(); g.globalAlpha = 0.16; g.fillStyle = cssVar(color); g.fill(); g.globalAlpha = 1;
}

export function resourcesWidget() {
  const cards = METRICS.map((m) => { const cv = h('canvas', { 'aria-label': m.label }), val = h('span.val.mono'); return { m, cv, val, el: h('div.rcard', h('div.rh', h('span.nm', m.label), val), cv) }; });
  const extra = h('div.rextra.mono'), gname = h('div.gname.mono');
  const root = h('div.resources', h('div.rgrid', cards.map((c) => c.el)), gname, extra);
  const paint = () => {
    const last = hist[hist.length - 1]; if (!last) return;
    for (const c of cards) { const v = c.m.get(last); c.val.textContent = v == null ? t('res.na') : c.m.fmt(v, last); draw(c.cv, hist.map(c.m.get), c.m.max, c.m.color); }
    gname.textContent = last.gpu ? last.gpu.name : t('res.nogpu');
    extra.textContent = [last.job_rss_mib != null && `${t('res.jobrss')}: ${(last.job_rss_mib / 1024).toFixed(2)} GiB`, last.job_gpu_mib != null && `${t('res.jobgpu')}: ${(last.job_gpu_mib / 1024).toFixed(2)} GiB`].filter(Boolean).join('   ');
  };
  function push(s) { if (hist.length && hist[hist.length - 1].t === s.t) return; hist.push(s); if (hist.length > HIST) hist.shift(); bus.emit('resources', s); if (root.isConnected && root.offsetParent) paint(); }
  bus.on('live:resources', push); bus.on('dock:shown', () => requestAnimationFrame(paint)); new ResizeObserver(() => requestAnimationFrame(paint)).observe(root);
  api.resources().then((r) => { for (const s of r.history || []) push(s); push(r); }).catch(() => {});
  return root;
}

/** Topbar mini meters: GPU / CPU / VRAM. */
export function miniMeters() {
  const mk = (label, title) => { const i = h('i'), v = h('span.v.mono', '—'); return { el: h('div.meter', { title }, h('span.l', label), h('div.mb', i), v), i, v }; };
  const gpu = mk('GPU', t('res.gpu.tip')), cpu = mk('CPU', t('res.cpu.tip')), vram = mk('VRAM', t('res.vram.tip'));
  const set = (m, p, txt) => { m.i.style.width = (p ?? 0) + '%'; m.i.className = p > 90 ? 'hi' : p > 70 ? 'mid' : ''; m.v.textContent = txt; };
  bus.on('resources', (s) => {
    set(cpu, s.cpu_pct, s.cpu_pct.toFixed(0) + '%');
    if (s.gpu) { set(gpu, s.gpu.util_pct, s.gpu.util_pct.toFixed(0) + '%'); const vp = pct(s.gpu.mem_used_mib, s.gpu.mem_total_mib); set(vram, vp, (s.gpu.mem_used_mib / 1024).toFixed(1) + 'G'); }
    else { set(gpu, 0, '—'); set(vram, 0, '—'); }
  });
  return h('div.meters', gpu.el, vram.el, cpu.el);
}
