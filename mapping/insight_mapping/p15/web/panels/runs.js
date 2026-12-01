// panels/runs.js — run history list. Emits 'select:run' {id}, calls DELETE on confirm.
import { h, setChildren, fmtCount, fmtTime, toast } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api } from '../api.js';
import { chip, empty } from '../widgets/controls.js';
import { icon } from '../icons.js';
import { fusionChip } from '../widgets/fusion.js';

const SK = { done: 'ok', core_done: 'ok', running: 'info', queued: 'mute', failed: 'err', cancelled: 'warn' };
export function runsPanel() {
  const box = h('div.list.runs');
  const render = () => {
    const runs = S.runs.filter((r) => !S.datasetId || r.dataset_id === S.datasetId || S.showAllRuns).slice().sort((a, b) => String(b.created).localeCompare(String(a.created)));
    if (!runs.length) { setChildren(box, empty(S.datasetId ? t('runs.none.ds') : t('runs.none'))); return; }
    setChildren(box, runs.map((r) => h('div.item' + (r.run_id === S.runId ? '.sel' : ''), {
      tabindex: 0, role: 'option', 'aria-selected': r.run_id === S.runId, onclick: () => bus.emit('select:run', { id: r.run_id }),
      onkeydown: (e) => { if (e.key === 'Enter') bus.emit('select:run', { id: r.run_id }); },
    }, h('div.l1', h('span.nm', r.run_id.replace(/^\d{8}_\d{6}_/, '')), chip(t('state.' + r.state), SK[r.state] || 'mute'), r.post_state && ['queued', 'running'].includes(r.post_state) && chip(t('job.post.' + r.post_state), 'info', t('job.post.tip')),
      h('button.iconbtn.sm', { title: t('runs.delete'), 'aria-label': t('runs.delete'), onclick: (e) => { e.stopPropagation(); del(r); } }, icon('trash', 14))),
    r.fusion_path && h('div.l2', fusionChip(r)),
    h('div.l2.mono', h('span', fmtTime(r.created)), r.points != null && h('span', fmtCount(r.points) + ' pts'), r.triangles != null && h('span', fmtCount(r.triangles) + ' tri'), r.imported && h('span.mute', t('runs.imported'))))));
  };
  async function del(r) {
    if (!confirm(t('runs.confirm', { id: r.run_id }))) return;
    try { await api.deleteRun(r.run_id); toast(t('runs.deleted'), 'ok'); bus.emit('runs:refresh'); } catch (e) { toast(e.message, 'err'); }
  }
  bus.on('runs', render); bus.on('select:dataset:done', render); bus.on('select:run:done', render); render();
  return box;
}
