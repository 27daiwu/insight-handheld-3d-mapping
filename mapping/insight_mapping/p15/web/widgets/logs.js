// widgets/logs.js — the ONE log dock tab: run-scoped by default (follows the selected run; "全部运行" toggle), level filter, search,
// copy / save, jump-to-error (cycles through ERROR lines). Virtual scrolled (fixed row height).
// Data: bus 'live:log' {seq,t,level,src,stage,msg,run?}; backlog via GET /api/logs. bus 'log:jump' {run, level} focuses a run (used by job failures).
import { h, setChildren, fmtTime, saveBlob, toast, debounce } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api, setLogSince } from '../api.js';

const ROW = 20, CAP = 20000, LV = { DEBUG: 0, INFO: 1, WARN: 2, WARNING: 2, ERROR: 3, CRITICAL: 3 };

export function logsWidget() {
  const all = []; let view = [], scope = S.runId || '*', allRuns = false, minLevel = 0, query = '', auto = true, raf = 0, ignoreScroll = false, errCur = -1;
  const levelSel = h('select', { 'aria-label': t('log.level'), onchange: (e) => { minLevel = +e.target.value; refilter(); } }, [['0', t('log.all')], ['1', 'INFO+'], ['2', 'WARN+'], ['3', 'ERROR']].map(([v, l]) => h('option', { value: v }, l)));
  const search = h('input', { type: 'search', placeholder: t('log.search'), 'aria-label': t('log.search'), oninput: debounce((e) => { query = e.target.value.toLowerCase(); refilter(); }, 120) });
  const allCb = h('input', { type: 'checkbox', id: 'log-all', onchange: (e) => { allRuns = e.target.checked; setScope(); } });
  const autoCb = h('input', { type: 'checkbox', checked: true, id: 'log-auto', onchange: (e) => { auto = e.target.checked; if (auto) scrollEnd(); } });
  const count = h('span.mono.cnt'), scopeLab = h('span.scope.mono');
  const scroller = h('div.vscroll', { tabindex: 0, role: 'log', 'aria-live': 'off', 'aria-label': t('log.title') }), spacer = h('div.spacer'), rowsEl = h('div.rows');
  scroller.append(spacer, rowsEl);
  const errBtn = h('button.btn.sm', { type: 'button', title: t('log.err.tip'), onclick: () => jumpError() }, t('log.err'));
  const bar = h('div.toolbar', levelSel, search, h('label.chk', { for: 'log-all', title: t('log.allruns.tip') }, allCb, t('log.allruns')), h('label.chk', { for: 'log-auto' }, autoCb, t('log.auto')), scopeLab, count,
    errBtn, h('button.btn.sm', { type: 'button', onclick: copy }, t('log.copy')), h('button.btn.sm', { type: 'button', onclick: save }, t('log.save')),
    h('button.btn.sm', { type: 'button', onclick: () => { all.length = 0; refilter(); } }, t('log.clear')));
  const root = h('div.logs', bar, scroller);

  const passes = (it) => (LV[String(it.level).toUpperCase()] ?? 1) >= minLevel && (!query || (it.msg + ' ' + (it.src || '') + ' ' + (it.stage || '')).toLowerCase().includes(query));
  const isErr = (it) => (LV[String(it.level).toUpperCase()] ?? 1) >= 3;
  function refilter() { view = all.filter(passes); layout(); if (auto) scrollEnd(); }
  function layout() {
    spacer.style.height = view.length * ROW + 'px'; const ne = view.reduce((n, i) => n + (isErr(i) ? 1 : 0), 0);
    count.textContent = view.length + (view.length !== all.length ? ' / ' + all.length : ''); errBtn.classList.toggle('danger', ne > 0); errBtn.textContent = t('log.err') + (ne ? ` (${ne})` : ''); paint();
  }
  function scrollEnd() { ignoreScroll = true; scroller.scrollTop = scroller.scrollHeight; requestAnimationFrame(() => { ignoreScroll = false; }); }
  function jumpError(fromEnd = false) {
    const idx = []; view.forEach((it, i) => { if (isErr(it)) idx.push(i); }); if (!idx.length) return toast(t('log.err.none'), 'info');
    errCur = fromEnd ? idx.length - 1 : (errCur + 1) % idx.length; auto = autoCb.checked = false; ignoreScroll = true;
    scroller.scrollTop = Math.max(0, idx[errCur] * ROW - scroller.clientHeight / 2); paint(); requestAnimationFrame(() => { ignoreScroll = false; });
  }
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
    if (scope !== '*' && (it.run ? it.run !== scope : false)) return;
    all.push(it); if (all.length > CAP) all.splice(0, all.length - CAP * 0.8);
    if (passes(it)) view.push(it);
    if (!pend) { pend = true; requestAnimationFrame(() => { pend = false; if (all.length > CAP) view = all.filter(passes); layout(); if (auto) scrollEnd(); }); }
  }
  async function reload() {
    scopeLab.textContent = scope === '*' ? t('log.run.all') : scope.replace(/^\d{8}_\d{6}_/, ''); scopeLab.title = scope;
    try {
      const r = await api.logs(scope, 0); all.length = 0; all.push(...(r.items || []).slice(-5000)); if (scope === '*') setLogSince(r.next ?? 0);
      errCur = -1; refilter();
    } catch (e) { all.length = 0; refilter(); }
  }
  function setScope(run) { const s = allRuns || !(run ?? S.runId) ? '*' : (run ?? S.runId); if (s !== scope) { scope = s; reload(); } else scopeLab.textContent = scope === '*' ? t('log.run.all') : scope.replace(/^\d{8}_\d{6}_/, ''); }
  const text = () => view.map((i) => `${i.t} ${String(i.level).padEnd(5)} ${i.src || ''}${i.stage ? ':' + i.stage : ''} ${i.msg}`).join('\n');
  async function copy() { try { await navigator.clipboard.writeText(text()); toast(t('log.copied', { n: view.length }), 'ok'); } catch { saveBlob(new Blob([text()], { type: 'text/plain' }), 'p15_log.txt'); } }
  function save() { saveBlob(new Blob([text()], { type: 'text/plain' }), `${scope === '*' ? 'p15' : scope}_log.txt`); toast(t('log.saved', { n: view.length }), 'ok'); }
  bus.on('live:log', add); bus.on('select:run:done', () => setScope());
  bus.on('log:jump', async ({ run, level }) => {
    bus.emit('dock:tab', 'logs'); if (document.body.classList.contains('no-dock')) bus.emit('layout:toggle', 'dock');
    allRuns = false; allCb.checked = false; if (run) { scope = run; await reload(); }
    if (level === 'error') { levelSel.value = '0'; minLevel = 0; refilter(); jumpError(true); }
  });
  new ResizeObserver(() => requestAnimationFrame(paint)).observe(scroller);
  reload();
  return Object.assign(root, { reload });
}
