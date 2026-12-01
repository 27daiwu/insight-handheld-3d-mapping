// widgets/jobs.js — 任务 dock tab: job queue (kind recon|post) with stage stepper, per-stage progress, ETA, independent cancel,
// "可查看" chip once the core is done, fusion-path line and structured failure block (stage / last lines / suggestion / jump to log).
// Data: S.jobs (GET /api/jobs, updated by SSE 'job' events). Emits 'select:run', 'log:jump' {run, level}.
import { h, setChildren, fmtDur, toast } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api } from '../api.js';
import { chip, empty } from './controls.js';
import { fusionChip } from './fusion.js';

const JK = { queued: 'mute', running: 'info', done: 'ok', failed: 'err', cancelled: 'warn' };
export const toSec = (v) => (v == null ? null : typeof v === 'number' ? (v > 1e11 ? v / 1000 : v) : Date.parse(v) / 1000);
const isPost = (j) => j.kind === 'post';

export function upsertJob(j) {
  const i = S.jobs.findIndex((x) => x.job_id === j.job_id); if (i >= 0) S.jobs[i] = { ...S.jobs[i], ...j }; else S.jobs.unshift(j);
  bus.emit('jobs');
}
/** Failure block, also used by the viewport when a selected run failed. */
export function failureBlock(j) {
  const f = j.failure, msg = f?.message || j.error; if (!msg && !f) return null;
  return h('div.jfail', { role: 'alert' },
    h('div.jf-h', h('b', t('job.fail.title')), f?.stage && chip(t('job.fail.stage', { s: f.stage }), 'err'), f?.code && h('span.mono.mute', f.code), h('div.grow'),
      h('button.btn.sm', { type: 'button', onclick: () => bus.emit('log:jump', { run: j.run_id, level: 'error' }) }, t('job.fail.log'))),
    h('div.jf-m', msg), f?.last_lines?.length > 0 && h('pre.jf-l.mono', f.last_lines.slice(-12).join('\n')),
    f?.suggestion && h('div.jf-s', h('b', t('job.fail.fix')), ' ', f.suggestion));
}
export function jobsWidget() {
  const root = h('div.jobs');
  const cards = new Map();
  function card() { const el = h('div.job'), r = { el }; r.head = h('div.jh'); r.bar = h('div.bar', r.fill = h('i')); r.steps = h('div.steps'); r.info = h('div.jinfo'); r.err = h('div.jerr'); el.append(r.head, r.bar, r.steps, r.info, r.err); return r; }
  function paint(j, r) {
    const run = j.state === 'running', now = Date.now() / 1000, st = toSec(j.started), fin = toSec(j.finished);
    const elapsed = st ? (fin || now) - st : null, pct = Math.round((j.state === 'done' ? 1 : j.progress || 0) * 100), post = isPost(j);
    r.el.className = 'job ' + j.state + (post ? ' post' : '');
    setChildren(r.head, chip(post ? t('job.kind.post') : t('job.kind.recon'), post ? 'info' : 'mute'), chip(t('state.' + j.state), JK[j.state] || 'mute'),
      h('a.run.mono', { href: '#', onclick: (e) => { e.preventDefault(); bus.emit('select:run', { id: j.run_id }); } }, j.run_id),
      j.mode && !post && chip(t('mode.' + j.mode) === 'mode.' + j.mode ? j.mode : t('mode.' + j.mode), 'mute'),
      j.viewable && !post && chip(t('job.viewable'), 'ok', t('job.viewable.tip')),
      h('span.meta.mono', j.state === 'queued' && j.waiting_gpu ? t('job.waiting') + ' · ' : '', t('job.elapsed') + ' ' + fmtDur(elapsed), run ? ' · ' + t('job.eta') + ' ' + fmtDur(j.eta_s) : ''), h('span.pct.mono', pct + '%'),
      (j.state === 'running' || j.state === 'queued') && h('button.btn.sm.danger', { type: 'button', onclick: () => cancel(j) }, post ? t('job.cancel.post') : t('job.cancel')));
    r.fill.style.width = pct + '%';
    setChildren(r.steps, (j.stages || []).map((s) => h('div.step.' + s.state + (s.name === j.stage && run ? '.cur' : ''), { title: s.name + ' · ' + s.state + (s.msg ? ' · ' + s.msg : '') },
      h('span.dot'), h('span.nm', s.name), h('div.mini', h('i', { style: { width: Math.round((s.state === 'done' ? 1 : s.progress || 0) * 100) + '%' } })), h('span.el.mono', s.elapsed_s ? fmtDur(s.elapsed_s) : s.state === 'skipped' ? t('job.skipped') : ''))));
    const runInfo = S.runs.find((x) => x.run_id === j.run_id), fc = !post && runInfo && fusionChip(runInfo), ps = j.post?.state;
    setChildren(r.info, fc, !post && ps && ps !== 'none' && chip(t('job.post.' + ps) === 'job.post.' + ps ? ps : t('job.post.' + ps), ps === 'failed' ? 'err' : ps === 'done' ? 'ok' : 'info', t('job.post.tip')));
    r.info.hidden = !r.info.childNodes.length;
    setChildren(r.err, j.state === 'failed' || j.failure ? failureBlock(j) : j.error && j.state !== 'done' ? h('div.jf-m', j.error) : null); r.err.hidden = !r.err.childNodes.length;
  }
  async function cancel(j) {
    if (!confirm(t('job.cancel.confirm', { id: j.run_id }))) return;
    try { await api.cancelJob(j.job_id); toast(t('job.cancelled'), 'warn'); } catch (e) { toast(e.message, 'err'); }
  }
  const render = () => {
    if (!S.jobs.length) { cards.clear(); setChildren(root, empty(t('job.none'))); return; }
    const ord = (j) => ({ running: 0, queued: 1 }[j.state] ?? 2);
    const order = S.jobs.slice().sort((a, b) => ord(a) - ord(b) || (toSec(b.started) || toSec(b.created) || 1e12) - (toSec(a.started) || toSec(a.created) || 1e12));
    setChildren(root, order.map((j) => { let r = cards.get(j.job_id); if (!r) { r = card(); cards.set(j.job_id, r); } paint(j, r); return r.el; }));
  };
  bus.on('jobs', render); bus.on('runs', render); setInterval(() => { if (S.jobs.some((j) => j.state === 'running') && root.isConnected) render(); }, 1000); render();
  return root;
}
