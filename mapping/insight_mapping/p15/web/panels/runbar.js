// panels/runbar.js — run summary card above the right-panel tabs: state, mode, fusion-path badge (honest voxel/GPU numbers),
// and the separate post-processing action ("精细后处理": own job, independently cancellable, never blocks the viewer).
import { h, setChildren, toast, fmtDur } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api } from '../api.js';
import { chip } from '../widgets/controls.js';
import { fusionChip, voxelWarning } from '../widgets/fusion.js';
import { toSec } from '../widgets/jobs.js';

const RK = { done: 'ok', core_done: 'ok', running: 'info', queued: 'mute', failed: 'err', cancelled: 'warn' };
const PK = { queued: 'mute', running: 'info', done: 'ok', failed: 'err', cancelled: 'warn', skipped: 'mute' };
export const postStateOf = (r) => r?.post_state || r?.post?.state || 'none';

export function runbar() {
  const root = h('div.runbar', { hidden: true });
  let busy = false;
  function render() {
    const r = S.run || S.runs.find((x) => x.run_id === S.runId); if (!S.runId || !r) { root.hidden = true; return; }
    root.hidden = false;
    const sm = S.runs.find((x) => x.run_id === S.runId) || {}, run = { ...sm, ...r }, ps = postStateOf(run), pj = S.jobs.find((j) => j.job_id === (run.post_job_id || run.post?.job_id)) || null;
    const viewable = run.viewable ?? (run.state === 'done' || run.state === 'core_done'), imported = run.imported;
    const canPost = viewable && !imported && ['none', 'failed', 'cancelled', 'skipped'].includes(ps) && run.state !== 'failed';
    const active = ps === 'queued' || ps === 'running';
    const pct = pj ? Math.round((pj.progress || 0) * 100) : 0, st = pj && toSec(pj.started);
    setChildren(root,
      h('div.rb-1', h('span.nm', { title: S.runId }, S.runId.replace(/^\d{8}_\d{6}_/, '')), chip(t('state.' + run.state) === 'state.' + run.state ? run.state : t('state.' + run.state), RK[run.state] || 'mute'),
        run.mode && chip(t('mode.' + run.mode) === 'mode.' + run.mode ? run.mode : t('mode.' + run.mode), 'mute')),
      h('div.rb-2', fusionChip(run, { long: true }) || h('span.mute', t('fusion.none'))), voxelWarning(run),
      h('div.rb-3', h('span.lbl', t('post.title')), chip(ps === 'none' ? t('post.none') : t('job.post.' + ps), PK[ps] || 'mute', t('post.tip')),
        active && pj && h('span.mono.mute', `${pct}% · ${pj.stage || ''} · ${fmtDur(st ? Date.now() / 1000 - st : null)}`), h('div.grow'),
        active && h('button.btn.sm.danger', { type: 'button', disabled: busy, onclick: () => cancel(pj, run) }, t('post.cancel')),
        canPost && h('button.btn.sm.primary', { type: 'button', disabled: busy, title: t('post.tip'), onclick: () => start(run) }, t('post.start'))),
      !viewable && run.state !== 'failed' && run.state !== 'cancelled' && h('div.hint', t('run.notready')));
  }
  async function start(run) {
    busy = true; render();
    try { const r = await api.postprocess(run.run_id, {}); toast(t('post.started'), 'ok'); bus.emit('job:started', { ...r, post: true }); }
    catch (e) { toast(t('post.fail') + ': ' + e.message, 'err', 6000); } finally { busy = false; render(); }
  }
  async function cancel(pj, run) {
    if (!pj) return toast(t('post.nojob'), 'warn'); busy = true; render();
    try { await api.cancelJob(pj.job_id); toast(t('job.cancelled'), 'warn'); } catch (e) { toast(e.message, 'err'); } finally { busy = false; render(); }
  }
  for (const ev of ['runs', 'jobs', 'select:run:done', 'run:updated']) bus.on(ev, render);
  render(); return root;
}
