// app.js — bootstrap: builds the shell, loads server state, wires panels <-> viewer through the bus.
// bus in : select:dataset {id}, select:run {id}, runs:refresh, job:started, layout:toggle k, live:job, live:run, toast
// bus out: datasets, schema, runs, jobs, select:dataset:done, select:run:done, run:updated (layers/manifest reloaded, viewer untouched), layout, conn
// Auto-display: the run of a job started from the UI is selected as soon as it is `viewable` (core done) — post-processing keeps running.
// URL: ?run=<id> or #run=<id> deep-link; ?empty=1 skip auto-load; ?selftest=1 run WebGL self test.
import { h, $, toast } from './dom.js';
import { t } from './i18n.js';
import { S, UI, bus, saveUI } from './state.js';
import { api, startLive, ApiError } from './api.js';
import { Viewer } from './viewer.js';
import { ViewerInput } from './viewer_input.js';
import { ViewportUI } from './viewport_ui.js';
import { installShortcuts } from './shortcuts.js';
import { section, tabs } from './widgets/controls.js';
import { upsertJob } from './widgets/jobs.js';
import { topbar } from './panels/topbar.js';
import { datasetsPanel } from './panels/datasets.js';
import { paramsPanel } from './panels/params.js';
import { runsPanel } from './panels/runs.js';
import { layersPanel } from './panels/layers.js';
import { measurePanel } from './panels/measure_panel.js';
import { qualityPanel } from './panels/quality.js';
import { exportPanel } from './panels/export_panel.js';
import { dock } from './panels/dock.js';
import { runbar } from './panels/runbar.js';
import { helpOverlay } from './panels/help.js';

const Q = new URLSearchParams(location.search);

function build() {
  document.title = t('app.title') + ' · ' + t('app.sub');
  const root = $('#app');
  const canvas = h('canvas#gl', { tabindex: 0, 'aria-label': t('vp.canvas') });
  const hud = h('div#hud'); const vp = h('main#viewport', canvas, hud);
  const viewer = new Viewer(canvas, vp), input = viewer.ok ? new ViewerInput(viewer, canvas) : { mode: 'orbit', setMode() {}, cancel() {}, A: null };
  const vui = new ViewportUI(viewer, input, hud);

  const left = h('aside#left.panel', { 'aria-label': t('left.title') },
    section('① ' + t('ds.title'), datasetsPanel(), { key: 'dataset' }), section('② ' + t('form.title'), paramsPanel(), { key: 'form2' }), section('③ ' + t('runs.title'), runsPanel(), { key: 'runs' }));
  const rt = tabs([{ id: 'layers', label: t('tab.layers'), el: layersPanel(viewer) }, { id: 'measure', label: t('tab.measure'), el: measurePanel(viewer, input) },
    { id: 'quality', label: t('tab.quality'), el: qualityPanel() }, { id: 'export', label: t('tab.export'), el: exportPanel(viewer) }], UI.layout.rightTab, (id) => { UI.layout.rightTab = id; saveUI(); });
  const right = h('aside#right.panel', { 'aria-label': t('right.title') }, runbar(), rt.bar, rt.body);
  bus.on('right:tab', (id) => rt.select(id));
  const dk = dock();
  root.append(vp, topbar(), left, right, dk, helpOverlay());
  installShortcuts(viewer, input, vui);
  return { viewer, input, vui, dk };
}

// ------------------------------------------------------------------ layout (floating panels; viewer is told the free area)
function layout(viewer) {
  const L = UI.layout, d = document.documentElement.style, TOP = 52, W = window.innerWidth;
  const dockH = L.dock ? Math.min(L.dockH, window.innerHeight * 0.75) : 38;
  const l = L.left ? L.leftW + 16 : 8, r = L.right ? L.rightW + 16 : 8, b = dockH + 14;
  d.setProperty('--left-w', L.leftW + 'px'); d.setProperty('--right-w', L.rightW + 'px'); d.setProperty('--dock-h', dockH + 'px');
  d.setProperty('--inset-l', l + 'px'); d.setProperty('--inset-r', r + 'px'); d.setProperty('--inset-t', TOP + 'px'); d.setProperty('--inset-b', b + 'px');
  document.body.classList.toggle('no-left', !L.left); document.body.classList.toggle('no-right', !L.right); document.body.classList.toggle('no-dock', !L.dock);
  if (viewer.ok) viewer.setInsets({ l: W < 900 ? 0 : l, r: W < 900 ? 0 : r, t: TOP, b });
}

// ------------------------------------------------------------------ data loading
async function loadAll() {
  const guard = (p, fallback) => p.catch((e) => { console.warn(e); if (e instanceof ApiError && e.status === 0) S.offline = true; return fallback; });
  const [ds, sc, runs, jobs] = await Promise.all([guard(api.datasets(), []), guard(api.schema().catch((e) => { S.schemaError = e.message; throw e; }), { params: [], modes: [] }), guard(api.runs(), []), guard(api.jobs(), [])]);
  S.datasets = ds; S.datasetsLoaded = true; S.schema = sc.params || sc; S.modes = sc.modes || []; S.defaultMode = sc.default_mode || 'standard'; S.runs = runs; S.jobs = jobs;
  bus.emit('datasets'); bus.emit('schema'); bus.emit('runs'); bus.emit('jobs');
}
async function refreshRuns() { try { S.runs = await api.runs(); bus.emit('runs'); } catch (e) { console.warn(e); } try { S.datasets = await api.datasets(); bus.emit('datasets'); } catch { /* */ } }

export const isViewable = (r) => !!r && (r.viewable ?? ['done', 'core_done'].includes(r.state));
async function selectRun(id, viewer, vui) {
  if (!id) return;
  const run = S.runs.find((r) => r.run_id === id); if (run) S.datasetId = run.dataset_id;
  S.runId = id; S.run = null; S.layers = null; history.replaceState(null, '', '#run=' + encodeURIComponent(id));
  bus.emit('select:dataset:done'); bus.emit('select:run:done');
  if (run && !isViewable(run)) { // still in the core phase: wait for the `viewable` event (auto-loads), never show a half-built model
    viewer.clearRun(); vui.setEmpty(run.state === 'failed' || run.state === 'cancelled' ? 'empty' : 'wait', run.state === 'failed' ? (run.error || t('vp.run.failed')) : t('vp.wait.sub')); return;
  }
  vui.setEmpty('load');
  try {
    const [info, layers] = await Promise.all([api.run(id), api.layers(id)]); if (S.runId !== id) return;
    S.run = info; S.layers = layers; bus.emit('select:run:done');
    viewer.setRun(id, layers); viewer.fit(); vui.syncClip();
  } catch (e) { vui.setEmpty('err', t('vp.run.fail') + ': ' + e.message); toast(e.message, 'err'); }
}
/** Reload run summary + layer manifest (new variants / fusion path / post state) without touching the 3-D scene or measurements. */
async function refreshRunInfo(id) {
  if (!id || id !== S.runId || !S.layers) return;
  try { const [info, layers] = await Promise.all([api.run(id), api.layers(id)]); if (S.runId !== id) return; S.run = info; S.layers = layers; bus.emit('run:updated'); } catch (e) { console.warn(e); }
}

function pickDefaultRun() {
  const h0 = decodeURIComponent((location.hash.match(/run=([^&]+)/) || [])[1] || Q.get('run') || '');
  if (h0 && S.runs.some((r) => r.run_id === h0)) return h0;
  const done = S.runs.filter((r) => r.state === 'done'); const small = done.filter((r) => (r.triangles || 0) < 3e6 && (r.points || 0) < 3e6);
  return (small.length ? small : done).slice().sort((a, b) => String(b.created).localeCompare(String(a.created)))[0]?.run_id;
}

async function main() {
  const { viewer, vui, dk } = build();
  window.__p15 = { viewer, S, UI, bus };
  layout(viewer); window.addEventListener('resize', () => layout(viewer)); bus.on('layout', () => layout(viewer));
  bus.on('layout:toggle', (k) => { UI.layout[k] = !UI.layout[k]; saveUI(); bus.emit('layout'); if (k === 'dock' && UI.layout.dock) bus.emit('dock:shown'); });
  bus.on('toast', (e) => toast(e.msg, e.kind));
  bus.on('select:dataset', ({ id }) => { S.datasetId = id; bus.emit('select:dataset:done'); const d = S.datasets.find((x) => x.id === id); const r = d?.runs?.length ? d.runs[d.runs.length - 1] : null; if (r && S.runs.some((x) => x.run_id === r) && r !== S.runId) selectRun(r, viewer, vui); });
  bus.on('select:run', ({ id }) => selectRun(id, viewer, vui));
  bus.on('log:focus', () => {}); bus.on('form:focus', () => { if (!UI.layout.left) bus.emit('layout:toggle', 'left'); document.querySelector('.params')?.scrollIntoView({ block: 'start' }); });
  bus.on('runs:refresh', async () => { await refreshRuns(); if (S.runId && !S.runs.some((r) => r.run_id === S.runId)) { S.runId = null; S.run = null; S.layers = null; viewer.clearRun(); vui.setEmpty('empty'); bus.emit('select:run:done'); } });
  const prev = new Map(); let ready = false; // ready: initial job snapshot recorded -> only real transitions toast / auto-load
  const maybeAutoLoad = (rid) => { const r = S.runs.find((x) => x.run_id === rid); if (r && isViewable(r) && (S.autoLoad === rid || !S.runId) && S.runId !== rid) { S.autoLoad = null; return selectRun(rid, viewer, vui); } if (rid === S.runId && r && isViewable(r) && !S.layers) return selectRun(rid, viewer, vui); return refreshRunInfo(rid); };
  bus.on('live:job', (j) => {
    const old = prev.get(j.job_id), key = j.state + '|' + !!j.viewable; prev.set(j.job_id, key); upsertJob(j);
    if (!ready || old === undefined || old === key) return;
    const post = j.kind === 'post';
    if (j.viewable && !post && !old?.endsWith('|true')) { toast(t('job.viewable.toast', { id: j.run_id }), 'ok'); refreshRuns().then(() => maybeAutoLoad(j.run_id)); }
    if (old && old.split('|')[0] !== j.state) {
      if (j.state === 'done') { if (post) toast(t('post.done', { id: j.run_id }), 'ok'); refreshRuns().then(() => maybeAutoLoad(j.run_id)); }
      else if (j.state === 'failed') { toast(t(post ? 'post.failed' : 'job.failed', { id: j.run_id }) + (j.failure?.stage ? ' @' + j.failure.stage : '') + (j.error ? ': ' + j.error : ''), 'err', 9000); refreshRuns(); }
    }
  });
  bus.on('live:run', (d) => refreshRuns().then(() => (d?.run_id ? maybeAutoLoad(d.run_id) : null)));
  bus.on('job:started', (r) => { if (!r.post) S.autoLoad = r.run_id; bus.emit('dock:tab', 'jobs'); if (!UI.layout.dock) bus.emit('layout:toggle', 'dock'); api.jobs().then((j) => { S.jobs = j; bus.emit('jobs'); }).catch(() => {}); refreshRuns().then(() => { if (!r.post && S.runs.some((x) => x.run_id === r.run_id)) selectRun(r.run_id, viewer, vui); }); });
  startLive();
  await loadAll();
  for (const j of S.jobs) if (!prev.has(j.job_id)) prev.set(j.job_id, j.state + '|' + !!j.viewable);
  ready = true;
  vui.setEmpty(viewer.ok ? 'empty' : 'err', viewer.ok ? '' : viewer.error);
  if (Q.get('selftest')) { const m = await import('./selftest.js'); m.runSelfTest(viewer, vui); return; }
  if (!Q.get('empty')) { const id = pickDefaultRun(); if (id) await selectRun(id, viewer, vui); }
  bus.emit('select:dataset:done');
}
window.addEventListener('error', (e) => { if (/ResizeObserver loop/.test(e.message)) { e.stopImmediatePropagation(); return; } console.error('[p15] uncaught', e.message); });
main().catch((e) => { console.error(e); document.body.append(h('pre.fatal', 'Startup failed: ' + (e.stack || e))); });
