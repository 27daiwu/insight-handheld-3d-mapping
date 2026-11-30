// panels/export_panel.js — 导出 tab: model/report export via GET /api/runs/<run>/export (browser download).
import { h, setChildren, download, toast, saveBlob } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api } from '../api.js';
import { selectRow, section } from '../widgets/controls.js';
import { csvOf } from './measure_panel.js';

const FORMATS = { points: ['ply', 'pcd'], mesh: ['ply', 'obj', 'glb', 'stl'], trajectory: ['tum', 'csv'], report: ['json'], measurements: ['csv', 'json'], bundle: ['zip'] };
export function exportPanel(viewer) {
  const root = h('div.panel-export'); const st = { layer: 'mesh', variant: 'original', format: 'ply', frame: 'world' };
  const render = () => {
    const mesh = S.layers?.layers?.find((l) => l.id === 'mesh'), vs = mesh?.variants?.map((v) => v.id) || ['original'];
    if (!FORMATS[st.layer].includes(st.format)) st.format = FORMATS[st.layer][0];
    if (!vs.includes(st.variant)) st.variant = vs[0];
    const go = h('button.btn.primary.big', { type: 'button', disabled: !S.runId, onclick: doExport }, t('exp.go'));
    const note = st.format === 'glb' ? t('exp.glb') : (st.layer === 'mesh' && st.variant === 'original' && ['ply'].includes(st.format)) ? t('exp.exact') : '';
    setChildren(root, h('div.notice.info', t('exp.frame.note')),
      selectRow(t('exp.layer'), Object.keys(FORMATS).map((k) => ({ v: k, l: t('exp.l.' + k) })), st.layer, (v) => { st.layer = v; render(); }),
      st.layer === 'mesh' && selectRow(t('mesh.variant'), vs.map((v) => ({ v, l: t('variant.' + v) === 'variant.' + v ? v : t('variant.' + v) })), st.variant, (v) => { st.variant = v; render(); }),
      selectRow(t('exp.format'), FORMATS[st.layer].map((f) => ({ v: f, l: f.toUpperCase() })), st.format, (v) => { st.format = v; render(); }),
      ['points', 'mesh', 'trajectory'].includes(st.layer) && st.format !== 'glb' && selectRow(t('exp.frame'), [{ v: 'world', l: t('exp.frame.world') }, { v: 'yup', l: t('exp.frame.yup') }], st.frame, (v) => { st.frame = v; render(); }, t('exp.frame.tip')),
      note && h('div.hint', note), h('div.actions', go),
      section(t('exp.quick'), h('div.actions.wrap',
        h('button.btn', { type: 'button', onclick: () => quick({ layer: 'bundle', format: 'zip' }) }, t('exp.l.bundle')),
        h('button.btn', { type: 'button', onclick: () => quick({ layer: 'report', format: 'json' }) }, t('exp.l.report')),
        h('button.btn', { type: 'button', onclick: () => saveBlob(new Blob(['\ufeff' + csvOf(S.measurements)], { type: 'text/csv' }), `${S.runId}_measurements.csv`) }, t('meas.csv')),
        h('button.btn', { type: 'button', onclick: async () => { const b = await viewer.screenshot(); saveBlob(b, `${S.runId}_view.png`); } }, t('vp.shot'))), { key: 'e.quick' }));
  };
  function quick(o) { if (!S.runId) return toast(t('q.norun'), 'warn'); download(api.exportUrl(S.runId, o)); }
  function doExport() {
    if (!S.runId) return; const o = { layer: st.layer, format: st.format }; if (st.layer === 'mesh') o.variant = st.variant;
    if (['points', 'mesh', 'trajectory'].includes(st.layer) && st.frame === 'yup' && st.format !== 'glb') o.frame = 'yup';
    download(api.exportUrl(S.runId, o)); toast(t('exp.started'), 'info');
  }
  bus.on('select:run:done', render); render();
  return root;
}
