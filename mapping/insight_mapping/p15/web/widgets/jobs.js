// widgets/jobs.js — 任务 dock tab: job queue with stage stepper, per-stage progress, elapsed, ETA, cancel.
// Data: S.jobs (GET /api/jobs, updated by SSE 'job' events). Emits 'select:run' when a finished job's run link is clicked.
import { h, setChildren, fmtDur, toast } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api } from '../api.js';
import { chip, empty } from './controls.js';

const JK = { queued: 'mute', running: 'info', done: 'ok', failed: 'err', cancelled: 'warn' };
export const toSec = (v) => (v == null ? null : typeof v === 'number' ? (v > 1e11 ? v / 1000 : v) : Date.parse(v) / 1000);

export function upsertJob(j) {
  const i = S.jobs.findIndex((x) => x.job_id === j.job_id); if (i >= 0) S.jobs[i] = { ...S.jobs[i], ...j }; else S.jobs.unshift(j);
  bus.emit('jobs');
}
export function jobsWidget() {
  const root = h('div.jobs');
  const cards = new Map();
  function card(j) {
    const el = h('div.job'), r = {};
    r.head = h('div.jh'); r.bar = h('div.bar', r.fill = h('i')); r.steps = h('div.steps'); r.err = h('div.jerr');
    el.append(r.head, r.bar, r.steps, r.err); r.el = el; return r;
  }
  function paint(j, r) {
    const run = j.state === 'running', now = Date.now() / 1000, st = toSec(j.started), fin = toSec(j.finished);
    const elapsed = st ? (fin || now) - st : null, pct = Math.round((j.state === 'done' ? 1 : j.progress || 0) * 100);
    r.el.className = 'job ' + j.state;
    setChildren(r.head, chip(t('state.' + j.state), JK[j.state] || 'mute'), h('a.run.mono', { href: '#', onclick: (e) => { e.preventDefault(); bus.emit('select:run', { id: j.run_id }); } }, j.run_id),
      h('span.meta.mono', run || j.state === 'queued' ? '' : '', t('job.elapsed') + ' ' + fmtDur(elapsed), run ? ' · ' + t('job.eta') + ' ' + fmtDur(j.eta_s) : ''), h('span.pct.mono', pct + '%'),
      (j.state === 'running' || j.state === 'queued') && h('button.btn.sm.danger', { type: 'button', onclick: () => cancel(j) }, t('job.cancel')));
    r.fill.style.width = pct + '%';
    setChildren(r.steps, (j.stages || []).map((s) => h('div.step.' + s.state + (s.name === j.stage && run ? '.cur' : ''), { title: s.name + ' · ' + s.state },
      h('span.dot'), h('span.nm', s.name), h('div.mini', h('i', { style: { width: Math.round((s.state === 'done' ? 1 : s.progress || 0) * 100) + '%' } })), h('span.el.mono', s.elapsed_s ? fmtDur(s.elapsed_s) : s.state === 'skipped' ? t('job.skipped') : ''))));
    r.err.textContent = j.error || ''; r.err.hidden = !j.error;
  }
  async function cancel(j) {
    if (!confirm(t('job.cancel.confirm', { id: j.run_id }))) return;
    try { await api.cancelJob(j.job_id); toast(t('job.cancelled'), 'warn'); } catch (e) { toast(e.message, 'err'); }
  }
  const render = () => {
    if (!S.jobs.length) { cards.clear(); setChildren(root, empty(t('job.none'))); return; }
    const order = S.jobs.slice().sort((a, b) => ({ running: 0, queued: 1 }[a.state] ?? 2) - ({ running: 0, queued: 1 }[b.state] ?? 2) || (toSec(b.started) || 1e12) - (toSec(a.started) || 1e12));
    const kids = order.map((j) => { let r = cards.get(j.job_id); if (!r) { r = card(j); cards.set(j.job_id, r); } paint(j, r); return r.el; });
    setChildren(root, kids);
  };
  bus.on('jobs', render); setInterval(() => { if (S.jobs.some((j) => j.state === 'running') && root.isConnected) render(); }, 1000); render();
  return root;
}
