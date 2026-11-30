// widgets/logs.js — 日志 dock tab: unified log, virtual scrolled (fixed row height), level filter, text search, run filter, autoscroll.
// Data: bus 'live:log' items {seq,t,level,src,stage,msg,run?}; initial backlog + run-filter reloads via GET /api/logs.
import { h, setChildren, fmtTime, saveBlob, toast, debounce } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api, setLogSince } from '../api.js';

const ROW = 20, CAP = 20000, LV = { DEBUG: 0, INFO: 1, WARN: 2, WARNING: 2, ERROR: 3, CRITICAL: 3 };

export function logsWidget() {
  const all = []; let view = [], runFilter = '*', minLevel = 0, query = '', auto = true, raf = 0, ignoreScroll = false;
  const levelSel = h('select', { 'aria-label': t('log.level'), onchange: (e) => { minLevel = +e.target.value; refilter(); } }, [['0', t('log.all')], ['1', 'INFO+'], ['2', 'WARN+'], ['3', 'ERROR']].map(([v, l]) => h('option', { value: v }, l)));
  const runSel = h('select', { 'aria-label': t('log.run'), onchange: (e) => { runFilter = e.target.value; reload(); } });
  const search = h('input', { type: 'search', placeholder: t('log.search'), 'aria-label': t('log.search'), oninput: debounce((e) => { query = e.target.value.toLowerCase(); refilter(); }, 120) });
  const autoCb = h('input', { type: 'checkbox', checked: true, id: 'log-auto', onchange: (e) => { auto = e.target.checked; if (auto) scrollEnd(); } });
  const count = h('span.mono.cnt');
  const scroller = h('div.vscroll', { tabindex: 0, role: 'log', 'aria-live': 'off', 'aria-label': t('log.title') }), spacer = h('div.spacer'), rowsEl = h('div.rows');
  scroller.append(spacer, rowsEl);
  const bar = h('div.toolbar', levelSel, runSel, search, h('label.chk', { for: 'log-auto' }, autoCb, t('log.auto')), count,
    h('button.btn.sm', { type: 'button', onclick: () => { all.length = 0; refilter(); } }, t('log.clear')), h('button.btn.sm', { type: 'button', onclick: save }, t('log.save')));
  const root = h('div.logs', bar, scroller);

  const passes = (it) => (LV[String(it.level).toUpperCase()] ?? 1) >= minLevel && (!query || (it.msg + ' ' + (it.src || '') + ' ' + (it.stage || '')).toLowerCase().includes(query));
  function refilter() { view = all.filter(passes); layout(); if (auto) scrollEnd(); }
  function layout() {
    spacer.style.height = view.length * ROW + 'px'; count.textContent = view.length + (view.length !== all.length ? ' / ' + all.length : ''); paint();
  }
  function scrollEnd() { ignoreScroll = true; scroller.scrollTop = scroller.scrollHeight; requestAnimationFrame(() => { ignoreScroll = false; }); }
  function paint() {
    const top = scroller.scrollTop, vh = scroller.clientHeight || 200, a = Math.max(0, Math.floor(top / ROW) - 6), b = Math.min(view.length, Math.ceil((top + vh) / ROW) + 6);
    rowsEl.style.transform = `translateY(${a * ROW}px)`;
    const kids = []; for (let i = a; i < b; i++) {
      const it = view[i], lv = String(it.level).toUpperCase();
      kids.push(h('div.lrow.' + lv.toLowerCase(), { title: it.msg }, h('span.t.mono', fmtTime(it.t)), h('span.lv', lv.slice(0, 4)), h('span.src.mono', (it.src || '') + (it.stage && !String(it.src).includes(it.stage) ? ':' + it.stage : '')), h('span.msg.mono', it.msg)));
    }
    setChildren(rowsEl, kids);
  }
  scroller.addEventListener('scroll', () => {
    if (!raf) raf = requestAnimationFrame(() => { raf = 0; paint(); });
    if (ignoreScroll) return; const atEnd = scroller.scrollHeight - scroller.scrollTop - scroller.clientHeight < ROW * 2;
    if (!atEnd && auto) { auto = autoCb.checked = false; } else if (atEnd && !auto) { auto = autoCb.checked = true; }
  });
  let pend = false;
  function add(it) {
    if (runFilter !== '*' && (it.run ? it.run !== runFilter : !S.jobs.some((j) => j.run_id === runFilter && j.state === 'running'))) return;
    all.push(it); if (all.length > CAP) all.splice(0, all.length - CAP * 0.8);
    if (passes(it)) view.push(it);
    if (!pend) { pend = true; requestAnimationFrame(() => { pend = false; if (all.length > CAP) view = all.filter(passes); layout(); if (auto) scrollEnd(); }); }
  }
  async function reload() {
    try {
      const r = await api.logs(runFilter, 0); all.length = 0; all.push(...(r.items || []).slice(-5000)); if (runFilter === '*') setLogSince(r.next ?? 0);
      refilter();
    } catch (e) { all.length = 0; refilter(); }
  }
  function save() { saveBlob(new Blob([view.map((i) => `${i.t} ${i.level} ${i.src || ''} ${i.msg}`).join('\n')], { type: 'text/plain' }), 'p15_log.txt'); toast(t('log.saved', { n: view.length }), 'ok'); }
  function syncRuns() {
    const cur = runFilter; const ids = ['*', ...(S.runId ? [S.runId] : []), ...S.runs.map((r) => r.run_id).filter((x) => x !== S.runId)];
    setChildren(runSel, [...new Set(ids)].map((id) => h('option', { value: id, selected: id === cur }, id === '*' ? t('log.run.all') : id + (id === S.runId ? ' ★' : ''))));
  }
  bus.on('live:log', add); bus.on('runs', syncRuns); bus.on('select:run:done', syncRuns);
  new ResizeObserver(() => requestAnimationFrame(paint)).observe(scroller);
  syncRuns(); reload();
  return Object.assign(root, { reload });
}
