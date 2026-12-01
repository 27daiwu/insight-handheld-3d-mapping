// panels/params.js — 新建重建: 模式选择 (快速/标准/精细, from schema.modes) + 开始重建 + collapsed "高级参数" form (from schema.params).
// A mode is only a named preset; the job is submitted as {mode, ...only user overrides} (server applies preset first).
// Emits 'job:started' {job_id,run_id}. Field types: float|int|bool|choice|string.
import { h, setChildren, toast } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api } from '../api.js';
import { segmented, empty } from '../widgets/controls.js';

/** Fallback when an older backend serves no `modes`. */
const FALLBACK_MODES = [
  { id: 'fast', label: '快速', summary: '20 mm 体素，不做后处理', expected_time_hint: '约 1–2 分钟', params: { voxel: 0.02 } },
  { id: 'standard', label: '标准', summary: '10 mm 体素，核心完成即可查看', expected_time_hint: '约 3–6 分钟', params: { voxel: 0.01 } },
  { id: 'fine', label: '精细', summary: '10 mm 体素 + 自动精细后处理', expected_time_hint: '约 10–20 分钟', params: { voxel: 0.01 } }];
export const modeList = () => (S.modes?.length ? S.modes : FALLBACK_MODES);

export function paramsPanel() {
  const root = h('div.params'), vals = {}, errs = {}, fieldEls = {};
  let mode = null;
  const tag = h('input', { type: 'text', placeholder: t('form.tag.ph'), maxLength: 40, 'aria-label': t('form.tag'), pattern: '[A-Za-z0-9_\\-]*' });
  const runBtn = h('button.btn.primary.big#run-btn', { type: 'button', onclick: () => submit() }, t('form.run'));
  const modeBox = h('div.modebox'), modeInfo = h('div.modeinfo'), summary = h('div.form-hint'), body = h('div.groups');
  const adv = h('details.advroot', h('summary', t('form.adv.title')), h('div.advbody', body, h('div.row.tagrow', h('label', t('form.tag')), tag),
    h('div.actions', h('button.btn.sm', { type: 'button', onclick: () => resetAll() }, t('form.reset')))));
  const advCount = h('span.cnt');
  adv.firstChild.append(advCount);
  root.append(modeBox, modeInfo, h('div.actions', runBtn), summary, adv);

  const curMode = () => modeList().find((m) => m.id === mode) || modeList()[0];
  const defaults = (p) => { const mp = curMode()?.params || {}; return Object.prototype.hasOwnProperty.call(mp, p.key) ? mp[p.key] : (p.default ?? (p.type === 'bool' ? false : p.type === 'string' ? '' : 0)); };
  function validate(p, v) {
    if (p.type === 'int' || p.type === 'float') {
      if (v === '' || v == null || isNaN(v)) return t('v.required');
      if (p.type === 'int' && !Number.isInteger(+v)) return t('v.int');
      if (p.min != null && +v < p.min) return t('v.min', { v: p.min }); if (p.max != null && +v > p.max) return t('v.max', { v: p.max });
    }
    return '';
  }
  const overrides = () => S.schema.filter((p) => p.key !== 'mode' && String(vals[p.key]) !== String(defaults(p)));
  function setVal(p, v, silent) {
    vals[p.key] = v; errs[p.key] = validate(p, v); const f = fieldEls[p.key];
    if (f) { f.err.textContent = errs[p.key]; f.row.classList.toggle('invalid', !!errs[p.key]); f.row.classList.toggle('changed', String(v) !== String(defaults(p))); }
    if (!silent) syncState();
  }
  function syncState() {
    const bad = Object.values(errs).filter(Boolean).length, noDs = !S.datasetId, ch = overrides().length;
    runBtn.disabled = !!bad || noDs; runBtn.title = noDs ? t('form.pick') : bad ? t('form.invalid') : '';
    summary.textContent = S.datasetId ? t('form.target', { id: S.datasetId }) : t('form.pick'); summary.classList.toggle('warn', noDs);
    advCount.textContent = ch ? ' · ' + t('form.changed', { n: ch }) : '';
  }
  function input(p) {
    const id = 'p_' + p.key, v = vals[p.key];
    if (p.type === 'bool') return h('span.switch', h('input', { type: 'checkbox', id, checked: !!v, onchange: (e) => setVal(p, e.target.checked) }), h('i'));
    if (p.type === 'choice') return h('select', { id, onchange: (e) => setVal(p, e.target.value) }, (p.choices || []).map((c) => h('option', { value: c, selected: c === v }, c)));
    if (p.type === 'int' || p.type === 'float') return h('input.mono', { id, type: 'number', value: v, min: p.min ?? undefined, max: p.max ?? undefined, step: p.step ?? (p.type === 'int' ? 1 : 'any'), inputMode: 'decimal', oninput: (e) => setVal(p, e.target.value === '' ? '' : +e.target.value) });
    return h('input', { id, type: 'text', value: v ?? '', oninput: (e) => setVal(p, e.target.value) });
  }
  function field(p) {
    const err = h('div.err', { role: 'alert' });
    const row = h('div.field', { dataset: { key: p.key } }, h('label', { for: 'p_' + p.key, title: p.help }, p.label || p.key, p.unit && h('small', ' (' + p.unit + ')')), input(p), h('button.reset', { type: 'button', title: t('form.reset1'), 'aria-label': t('form.reset1'), onclick: () => { setVal(p, defaults(p)); renderForm(); } }, '↺'), h('div.help', p.help || ''), err);
    fieldEls[p.key] = { row, err }; return row;
  }
  function renderForm() {
    for (const k of Object.keys(fieldEls)) delete fieldEls[k];
    const ps = S.schema.filter((p) => p.key !== 'mode');
    if (!ps.length) { setChildren(body, empty(S.schemaError || t('common.loading'))); return; }
    const groups = new Map(); for (const p of ps) { const g = p.group || '—'; if (!groups.has(g)) groups.set(g, []); groups.get(g).push(p); }
    setChildren(body, [...groups].map(([g, list]) => h('fieldset.grp', h('legend', g), list.map(field))));
    for (const p of ps) setVal(p, vals[p.key], true); syncState();
  }
  function renderModes() {
    const ms = modeList(); if (!mode || !ms.some((m) => m.id === mode)) mode = S.mode && ms.some((m) => m.id === S.mode) ? S.mode : (ms.some((m) => m.id === S.defaultMode) ? S.defaultMode : ms[0].id);
    S.mode = mode;
    const seg = segmented(ms.map((m) => ({ v: m.id, l: m.label, tip: m.summary })), mode, (id) => pickMode(id)); seg.classList.add('modeseg');
    setChildren(modeBox, seg); showInfo();
  }
  function showInfo() {
    const m = curMode(); setChildren(modeInfo, h('div.ms', m.summary), m.expected_time_hint && h('div.mt', '⏱ ' + m.expected_time_hint), m.auto_post && h('div.mp', t('mode.autopost')), m.id === 'fast' && h('div.mp', t('mode.nopost')));
  }
  function resetAll() { for (const p of S.schema) vals[p.key] = defaults(p); renderForm(); }
  function pickMode(id) { mode = id; S.mode = id; resetAll(); showInfo(); }
  async function submit() {
    if (!S.datasetId) return toast(t('form.pick'), 'warn');
    const params = { mode: curMode().id }; for (const p of overrides()) params[p.key] = p.type === 'int' || p.type === 'float' ? +vals[p.key] : vals[p.key];
    runBtn.disabled = true; runBtn.classList.add('busy');
    try {
      const r = await api.startJob(S.datasetId, params, tag.value.trim() || undefined);
      toast(t('form.started', { id: r.run_id }), 'ok'); bus.emit('job:started', r);
    } catch (e) { toast(t('form.fail') + ': ' + e.message, 'err', 6000); }
    finally { runBtn.classList.remove('busy'); syncState(); }
  }
  bus.on('schema', () => { for (const p of S.schema) if (!(p.key in vals)) vals[p.key] = defaults(p); renderModes(); resetAll(); });
  bus.on('select:dataset:done', syncState);
  renderModes(); renderForm();
  return root;
}
