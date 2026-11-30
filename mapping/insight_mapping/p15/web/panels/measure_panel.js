// panels/measure_panel.js — 测量 tab: measurement list (labels, reference -> error %), delete, CSV export, disclaimer.
// Listens: 'measure:new' {a,b,layer}; 'measure:select' id. Keeps S.measurements and pushes them to the viewer overlay.
import { h, setChildren, fmtLen, toast, saveBlob } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api } from '../api.js';
import { empty } from '../widgets/controls.js';
import { icon } from '../icons.js';

export function csvOf(list) {
  const q = (s) => '"' + String(s ?? '').replace(/"/g, '""') + '"';
  const head = 'id,label,ax,ay,az,bx,by,bz,dx,dy,dz,distance_m,reference_m,error_pct,layer,run_id,created';
  return [head, ...list.map((m) => {
    const d = m.distance_m ?? Math.hypot(...m.a.map((v, i) => v - m.b[i])), ref = m.reference_m, err = ref ? (d - ref) / ref * 100 : '';
    return [m.id, q(m.label), ...m.a, ...m.b, ...m.b.map((v, i) => v - m.a[i]), d, ref ?? '', err === '' ? '' : err.toFixed(3), m.layer ?? '', m.run_id ?? S.runId, m.created ?? ''].join(',');
  })].join('\n');
}

export function measurePanel(viewer, input) {
  const root = h('div.panel-measure'), list = h('div.mlist'), status = h('div.pending');
  let sel = null, n = 0;
  const push = () => viewer.setMeasureOverlay(S.measurements, viewer.meas.prov, sel);
  const startBtn = h('button.btn.primary', { type: 'button', onclick: () => input.setMode(input.mode === 'measure' ? 'orbit' : 'measure') });
  const csvBtn = h('button.btn', { type: 'button', onclick: exportCsv }, icon('csv', 14), t('meas.csv'));
  const clrBtn = h('button.btn', { type: 'button', onclick: clearAll }, icon('trash', 14), t('meas.clear'));
  root.append(h('div.notice', { role: 'note' }, h('b', t('meas.disclaimer.title')), h('span', t('meas.disclaimer'))),
    h('div.actions', startBtn, csvBtn, clrBtn), status, list);

  function modeUI() { const on = input.mode === 'measure'; startBtn.textContent = on ? t('meas.stop') : t('meas.start'); startBtn.classList.toggle('active', on); status.textContent = on ? (input.A ? t('vp.hint.b') : t('vp.hint.a')) : t('meas.idle'); }
  function render() {
    if (!S.measurements.length) { setChildren(list, empty(S.runId ? t('meas.none') : t('meas.norun'))); push(); return; }
    setChildren(list, S.measurements.map((m, i) => {
      const d = m.distance_m, ref = m.reference_m, err = ref ? (d - ref) / ref * 100 : null, dx = m.b[0] - m.a[0], dy = m.b[1] - m.a[1], dz = m.b[2] - m.a[2];
      const label = h('input.lab', { type: 'text', value: m.label || '', placeholder: t('meas.label.ph') + ' #' + (i + 1), 'aria-label': t('meas.label'), maxLength: 60, onchange: (e) => patch(m, { label: e.target.value }), onclick: (e) => e.stopPropagation() });
      const refIn = h('input.mono', { type: 'number', min: 0, step: 'any', value: ref ?? '', placeholder: t('meas.ref.ph'), 'aria-label': t('meas.ref'), title: t('meas.ref.tip'), onclick: (e) => e.stopPropagation(), onchange: (e) => patch(m, { reference_m: e.target.value === '' ? null : +e.target.value, reference_source: e.target.value === '' ? null : 'user' }) });
      return h('div.mitem' + (m.id === sel ? '.sel' : ''), { tabindex: 0, onclick: () => select(m.id) },
        h('div.l1', h('span.idx', '#' + (i + 1)), label, h('button.iconbtn.sm', { title: t('meas.delete'), 'aria-label': t('meas.delete'), onclick: (e) => { e.stopPropagation(); del(m); } }, icon('trash', 14))),
        h('div.dist.mono', fmtLen(d), h('small', ' ' + d.toFixed(4) + ' m')),
        h('div.l2.mono', `Δx ${dx.toFixed(3)}  Δy ${dy.toFixed(3)}  Δz ${dz.toFixed(3)}`),
        h('div.l3', h('label', t('meas.ref') + ' (m)'), refIn, err != null ? h('span.errv.mono' + (Math.abs(err) > 5 ? '.bad' : Math.abs(err) > 1 ? '.mid' : '.good'), (err >= 0 ? '+' : '') + err.toFixed(2) + '%') : h('span.hint', t('meas.unverified'))));
    }));
    push();
  }
  function select(id) { sel = id; viewer.meas.sel = id; render(); viewer.dirty = true; }
  async function patch(m, p) {
    try { Object.assign(m, await api.patchMeasurement(S.runId, m.id, p)); } catch (e) { if (!String(m.id).startsWith('local')) toast(t('meas.err') + ': ' + e.message, 'err'); else Object.assign(m, p); }
    render();
  }
  async function del(m) {
    try { if (!String(m.id).startsWith('local')) await api.delMeasurement(S.runId, m.id); } catch (e) { toast(e.message, 'err'); return; }
    S.measurements = S.measurements.filter((x) => x !== m); if (sel === m.id) sel = null; render();
  }
  async function clearAll() {
    if (!S.measurements.length || !confirm(t('meas.clear.confirm'))) return;
    for (const m of [...S.measurements]) { try { if (!String(m.id).startsWith('local')) await api.delMeasurement(S.runId, m.id); } catch { /* keep going */ } }
    S.measurements = []; sel = null; render();
  }
  function exportCsv() {
    if (!S.measurements.length) return toast(t('meas.none'), 'warn');
    saveBlob(new Blob(['\ufeff' + csvOf(S.measurements)], { type: 'text/csv' }), `${S.runId}_measurements.csv`);
  }
  async function create({ a, b, layer }) {
    if (!S.runId) return;
    const body = { a, b, layer }; let m;
    try { m = await api.addMeasurement(S.runId, body); }
    catch (e) { toast(t('meas.save.fail') + ': ' + e.message, 'warn', 5000); m = { id: 'local' + (++n), a, b, layer, label: '', distance_m: Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]), run_id: S.runId, reference_m: null }; }
    S.measurements.push(m); sel = m.id; viewer.meas.sel = sel; render(); bus.emit('right:tab', 'measure');
  }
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
