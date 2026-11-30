// panels/measure_panel.js — 测量 tab. Flow: two clicks on LOD geometry -> provisional (amber, spinner) -> POST /pick/refine (exact snap on the
// ORIGINAL mesh/points) -> measurement saved by the server (distance from refined points) -> badge "精确（原始网格）".
// Failure -> flagged "近似(LOD) ±bound" + retry. List shows pick_source, refined a/b, distance (mm), reference / error %.
// Listens: 'measure:new' {a,b,layer,bound}; 'measure:select' id. Keeps S.measurements and pushes them to the viewer overlay.
import { h, setChildren, fmtLen, toast, saveBlob } from '../dom.js';
import { t } from '../i18n.js';
import { S, UI, bus, setUI } from '../state.js';
import { api } from '../api.js';
import { empty, toggleRow, chip } from '../widgets/controls.js';
import { pickBadge, isExact, fmtBound } from '../widgets/pickbadge.js';
import { icon } from '../icons.js';

export function csvOf(list) {
  const q = (s) => '"' + String(s ?? '').replace(/"/g, '""') + '"', f = (a) => (a ? a.join(' ') : '');
  const head = 'id,label,ax,ay,az,bx,by,bz,dx,dy,dz,distance_m,distance_mm,reference_m,error_pct,pick_source,pick_error_bound_m,a_input,b_input,layer,run_id,created';
  return [head, ...list.map((m) => {
    const d = m.distance_m ?? Math.hypot(...m.a.map((v, i) => v - m.b[i])), ref = m.reference_m, err = ref ? (d - ref) / ref * 100 : '';
    return [m.id, q(m.label), ...m.a, ...m.b, ...m.b.map((v, i) => v - m.a[i]), d, (d * 1000).toFixed(3), ref ?? '', err === '' ? '' : err.toFixed(3), m.pick_source ?? '', m.pick_error_bound_m ?? '', q(f(m.a_input)), q(f(m.b_input)), m.layer ?? '', m.run_id ?? S.runId, m.created ?? ''].join(',');
  })].join('\n');
}
const c3 = (p) => p.map((v) => v.toFixed(4)).join(', ');

export function measurePanel(viewer, input) {
  const root = h('div.panel-measure'), list = h('div.mlist'), status = h('div.pending');
  let sel = null, n = 0;
  const push = () => viewer.setMeasureOverlay(S.measurements, viewer.meas.prov, sel);
  const startBtn = h('button.btn.primary', { type: 'button', onclick: () => input.setMode(input.mode === 'measure' ? 'orbit' : 'measure') });
  const csvBtn = h('button.btn', { type: 'button', onclick: exportCsv }, icon('csv', 14), t('meas.csv'));
  const clrBtn = h('button.btn', { type: 'button', onclick: clearAll }, icon('trash', 14), t('meas.clear'));
  const exact = toggleRow(t('meas.exactgeo'), UI.measure.exact, (v) => { setUI('measure', 'exact', v); bus.emit('measure:geom'); }, t('meas.exactgeo.tip'));
  const acc = h('div.accbox');
  root.append(h('div.notice', { role: 'note' }, h('b', t('meas.disclaimer.title')), h('span', t('meas.disclaimer'))), acc, exact,
    h('div.actions', startBtn, csvBtn, clrBtn), status, list);

  function modeUI() { const on = input.mode === 'measure'; startBtn.textContent = on ? t('meas.stop') : t('meas.start'); startBtn.classList.toggle('active', on); status.textContent = on ? (input.A ? t('vp.hint.b') : t('vp.hint.a')) : t('meas.idle'); }
  function render() {
    if (!S.measurements.length) { setChildren(list, empty(S.runId ? t('meas.none') : t('meas.norun'))); push(); return; }
    setChildren(list, S.measurements.map((m, i) => {
      const d = m.distance_m, ref = m.reference_m, err = ref ? (d - ref) / ref * 100 : null, approx = !m.pending && !isExact(m);
      const label = h('input.lab', { type: 'text', value: m.label || '', placeholder: t('meas.label.ph') + ' #' + (i + 1), 'aria-label': t('meas.label'), maxLength: 60, onchange: (e) => patch(m, { label: e.target.value }), onclick: (e) => e.stopPropagation() });
      const refIn = h('input.mono', { type: 'number', min: 0, step: 'any', value: ref ?? '', placeholder: t('meas.ref.ph'), 'aria-label': t('meas.ref'), title: t('meas.ref.tip'), onclick: (e) => e.stopPropagation(), onchange: (e) => patch(m, { reference_m: e.target.value === '' ? null : +e.target.value, reference_source: e.target.value === '' ? null : 'user' }) });
      return h('div.mitem' + (m.id === sel ? '.sel' : '') + (approx ? '.approx' : '') + (m.pending ? '.pend' : ''), { tabindex: 0, onclick: () => select(m.id), dataset: { id: m.id, src: m.pending ? 'pending' : m.pick_source || '' } },
        h('div.l1', h('span.idx', '#' + (i + 1)), label, pickBadge(m), h('button.iconbtn.sm', { title: t('meas.delete'), 'aria-label': t('meas.delete'), onclick: (e) => { e.stopPropagation(); del(m); } }, icon('trash', 14))),
        h('div.dist.mono', m.pending ? '…' : (d * 1000).toFixed(2) + ' mm', h('small', ' ' + fmtLen(d))),
        h('div.l2.mono', h('div', 'A ', c3(m.a)), h('div', 'B ', c3(m.b))),
        h('div.srcline', h('span', t('meas.source') + ': ' + (m.pending ? '…' : t('pick.src.' + (m.pick_source || 'lod_unrefined')))), approx && h('span.errv.mono.mid', fmtBound(m.pick_error_bound_m)),
          approx && h('button.btn.sm', { type: 'button', onclick: (e) => { e.stopPropagation(); retry(m); } }, t('meas.retry'))),
        approx && m.refine_error && h('div.hint.err', m.refine_error),
        h('div.l3', h('label', t('meas.ref') + ' (m)'), refIn, err != null ? h('span.errv.mono' + (Math.abs(err) > 5 ? '.bad' : Math.abs(err) > 1 ? '.mid' : '.good'), (err >= 0 ? '+' : '') + err.toFixed(2) + '%') : h('span.hint', t('meas.unverified'))));
    }));
    push();
  }
  function select(id) { sel = id; viewer.meas.sel = id; render(); viewer.dirty = true; }
  const upd = (m, nm) => { const i = S.measurements.indexOf(m); if (i >= 0) S.measurements[i] = Object.assign(m, nm); };
  async function patch(m, p) {
    try { upd(m, await api.patchMeasurement(S.runId, m.id, p)); } catch (e) { if (!String(m.id).startsWith('local')) toast(t('meas.err') + ': ' + e.message, 'err'); else Object.assign(m, p); }
    render();
  }
  async function del(m) {
    try { if (!/^(local|tmp)/.test(String(m.id))) await api.delMeasurement(S.runId, m.id); } catch (e) { toast(e.message, 'err'); return; }
    S.measurements = S.measurements.filter((x) => x !== m); if (sel === m.id) sel = null; render();
  }
  async function clearAll() {
    if (!S.measurements.length || !confirm(t('meas.clear.confirm'))) return;
    for (const m of [...S.measurements]) { try { if (!/^(local|tmp)/.test(String(m.id))) await api.delMeasurement(S.runId, m.id); } catch { /* keep going */ } }
    S.measurements = []; sel = null; render();
  }
  function exportCsv() { if (!S.measurements.length) return toast(t('meas.none'), 'warn'); saveBlob(new Blob(['\ufeff' + csvOf(S.measurements)], { type: 'text/csv' }), `${S.runId}_measurements.csv`); }

  const radiusFor = (bound) => Math.min(0.5, Math.max(0.05, 4 * (bound || 0) + 0.02));
  /** Exact snap through the API; returns {a,b,err}. Both endpoints must snap on the surface, else it is a failure. */
  async function snap(a, b, bound) {
    try {
      const r = await api.refine(S.runId, [a, b], { radius_m: radiusFor(bound) }), [ra, rb] = r.results || [];
      if (!ra || !rb || ra.snap === 'none' || rb.snap === 'none') return { err: t('pick.nosnap', { r: Math.round(radiusFor(bound) * 100) }) };
      return { a: ra.point, b: rb.point, src: ra.source === 'original_points' ? 'original_points' : 'original_mesh' };
    } catch (e) { return { err: e.message }; }
  }
  async function create({ a, b, layer, bound }) {
    if (!S.runId) return;
    const rid = S.runId, m = { id: 'tmp' + (++n), a, b, a_input: a, b_input: b, layer, label: '', pending: true, pick_source: 'lod_unrefined', pick_error_bound_m: bound ?? null, distance_m: Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]), run_id: rid, reference_m: null };
    S.measurements.push(m); sel = m.id; viewer.meas.sel = sel; render(); bus.emit('right:tab', 'measure');
    const sn = await snap(a, b, bound); if (rid !== S.runId) return;
    if (sn.a) { m.a = sn.a; m.b = sn.b; m.distance_m = Math.hypot(...sn.a.map((v, i) => v - sn.b[i])); render(); }
    const body = { a, b, layer, refine: !sn.err }; if (sn.err) body.pick_error_bound_m = bound;
    try {
      const sv = await api.addMeasurement(rid, body); if (rid !== S.runId) return;
      delete m.pending; Object.assign(m, sv); if (sn.err && !sv.refine_error) m.refine_error = sn.err; if (!isExact(m) && !m.pick_error_bound_m) m.pick_error_bound_m = bound ?? null;
    } catch (e) { delete m.pending; m.id = 'local' + n; m.refine_error = sn.err || e.message; toast(t('meas.save.fail') + ': ' + e.message, 'warn', 5000); if (sn.a) m.pick_source = sn.src; }
    if (sn.err) toast(t('pick.failed', { e: sn.err }), 'warn', 6000);
    sel = m.id; viewer.meas.sel = sel; render();
  }
  async function retry(m) {
    m.pending = true; render(); delete m.refine_error; const bound = m.pick_error_bound_m;
    try {
      if (/^(local|tmp)/.test(String(m.id))) { const sn = await snap(m.a_input || m.a, m.b_input || m.b, bound); if (sn.err) throw new Error(sn.err); Object.assign(m, { a: sn.a, b: sn.b, pick_source: sn.src, distance_m: Math.hypot(...sn.a.map((v, i) => v - sn.b[i])) }); }
      else { const sv = await api.patchMeasurement(S.runId, m.id, { refine: true }); Object.assign(m, sv); if (!isExact(m)) m.refine_error = sv.refine_error || t('pick.stillapprox'); }
    } catch (e) { m.refine_error = e.message; toast(t('pick.failed', { e: e.message }), 'warn', 5000); }
    delete m.pending; render();
  }
  async function loadAcc() {
    const rid = S.runId; setChildren(acc, null); if (!rid) return;
    try {
      const a = await api.accuracy(rid); if (rid !== S.runId) return; const lv = String(a.level || a.grade || '?'), bad = /NOT|FAIL|D/.test(lv);
      setChildren(acc, h('div.acc-h', h('b', t('meas.acc.title')), chip(lv.replace(/_/g, ' '), bad ? 'warn' : 'ok', t('meas.acc.tip'))), h('div.hint', a.statement || (a.n_reference_items ? '' : t('meas.acc.noref'))));
    } catch { /* endpoint absent (501) -> nothing shown */ }
  }
  bus.on('select:run:done', loadAcc); bus.on('measure:new', () => setTimeout(loadAcc, 1500));
  bus.on('measure:new', create); bus.on('measure:select', select); bus.on('mode', modeUI); bus.on('measure:pending', modeUI);
  bus.on('select:run:done', async () => {
    S.measurements = []; sel = null; render();
    if (!S.runId) return; const rid = S.runId;
    try { const ms = await api.measurements(rid); if (rid === S.runId) { S.measurements = Array.isArray(ms) ? ms : ms.items || []; render(); } } catch { /* no measurements yet */ }
  });
  bus.on('key:delete', () => { const m = S.measurements.find((x) => x.id === sel); if (m) del(m); });
  modeUI(); render();
  return root;
}
