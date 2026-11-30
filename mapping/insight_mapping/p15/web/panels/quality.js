// panels/quality.js — 质量 tab: generic, depth-limited rendering of run.mapping_report and run.mesh_quality.
import { h, setChildren, fmtNum } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { chip, empty, section, kv } from '../widgets/controls.js';
import { fusionDetails } from '../widgets/fusion.js';
import { api } from '../api.js';

const LEVEL = { PASS: 'ok', OK: 'ok', WARN: 'warn', FAIL: 'err' };
function fmtVal(v) {
  if (v == null) return '—'; if (typeof v === 'boolean') return v ? '✓' : '✗';
  if (typeof v === 'number') return Number.isInteger(v) ? String(v) : Math.abs(v) < 1e-3 || Math.abs(v) >= 1e5 ? v.toExponential(3) : fmtNum(v, 4).replace(/0+$/, '').replace(/\.$/, '');
  return String(v);
}
function tree(o, depth = 0, maxDepth = 2) {
  if (Array.isArray(o)) return o.length && typeof o[0] !== 'object' ? h('span.mono', o.slice(0, 8).map(fmtVal).join(', ') + (o.length > 8 ? ` … (${o.length})` : '')) : h('span.mute', `[${o.length}]`);
  if (o && typeof o === 'object') {
    const keys = Object.keys(o); if (!keys.length) return h('span.mute', '{}');
    if (depth >= maxDepth) return h('span.mute', `{${keys.length}}`);
    return h('dl.kv.nest', keys.map((k) => [h('dt', k), h('dd', tree(o[k], depth + 1, maxDepth))]));
  }
  return h('span.mono', fmtVal(o));
}
export function qualityPanel() {
  const root = h('div.panel-quality');
  const render = () => {
    const r = S.run; if (!r) { setChildren(root, empty(t('q.norun'))); return; }
    const rep = r.mapping_report, mq = r.mesh_quality, kids = [], fd = fusionDetails({ ...(S.runs.find((x) => x.run_id === S.runId) || {}), ...r });
    if (fd) kids.push(section(t('fusion.title'), fd, { key: 'q.fusion', open: true }));
    if (rep?.verdict?.level) kids.push(h('div.verdict', chip(rep.verdict.level, LEVEL[rep.verdict.level] || 'mute'), (rep.verdict.fail || []).map((x) => h('div.vmsg.err', x)), (rep.verdict.warn || []).map((x) => h('div.vmsg.warn', x))));
    if (rep?.accuracy_note) kids.push(h('div.notice', h('b', t('q.acc')), h('span', rep.accuracy_note)));
    if (rep) {
      const skip = ['verdict', 'accuracy_note', 'tool', 'session', 'fusion_path'], scal = [], objs = [];
      for (const [k, v] of Object.entries(rep)) { if (skip.includes(k)) continue; (v && typeof v === 'object' ? objs : scal).push([k, v]); }
      if (scal.length) kids.push(section(t('q.summary'), kv(scal.map(([k, v]) => [k, fmtVal(v)])), { key: 'q.summary' }));
      for (const [k, v] of objs) kids.push(section(k, tree(v, 0, 2), { key: 'q.' + k, open: ['timings_s'].includes(k) }));
    }
    if (mq) kids.push(section(t('q.mesh'), tree(mq, 0, 3), { key: 'q.mesh', open: true }));
    else kids.push(h('div.hint', t('q.nomesh')));
    setChildren(root, rep || mq || fd ? kids : empty(t('q.none')));
    const acc = h('div.acc'), btn = h('button.btn.sm', { type: 'button', onclick: async () => { btn.disabled = true; try { const a = await api.accuracy(S.runId); setChildren(acc, tree(a, 0, 3)); } catch (e) { setChildren(acc, h('div.hint', e.status === 501 ? t('q.acc.na') : e.message)); } btn.disabled = false; } }, t('q.acc.load'));
    root.append(section(t('q.accuracy'), [btn, acc], { key: 'q.accuracy', open: false }));
  };
  bus.on('select:run:done', render); bus.on('run:updated', render); render();
  return root;
}
