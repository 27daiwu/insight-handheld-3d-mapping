// panels/params.js — "新建重建" form generated from GET /api/params/schema, presets, validation, Run button.
// Emits 'job:started' {job_id,run_id}. Field types: float|int|bool|choice|string.
import { h, setChildren, toast, $$ } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { api } from '../api.js';
import { segmented, empty } from '../widgets/controls.js';

/** Presets: key alternatives -> value; keys not present in the schema are ignored. */
const PRESETS = {
  default: {},
  quick: { voxel: 0.02, voxel_m: 0.02, frame_stride: 3, mesh_post: false, evaluate: false, export_figures: false },
  large: { fusion_mode: 'blocks', voxel: 0.015, voxel_m: 0.015, frame_stride: 2, depth_max: 4, mesh_post: true },
};

export function paramsPanel() {
  const root = h('div.params'), vals = {}, errs = {}, fieldEls = {};
  const presetBar = segmented(['default', 'quick', 'large'].map((k) => ({ v: k, l: t('preset.' + k), tip: t('preset.' + k + '.tip') })), '', (k) => applyPreset(k));
  const tag = h('input', { type: 'text', placeholder: t('form.tag.ph'), maxLength: 40, 'aria-label': t('form.tag'), pattern: '[A-Za-z0-9_\\-]*' });
  const runBtn = h('button.btn.primary.big', { type: 'button', onclick: () => submit() }, t('form.run'));
  const summary = h('div.form-hint');
  const body = h('div.groups');
  root.append(h('div.presets', h('span.lbl', t('preset.title')), presetBar), body, h('div.row.tagrow', h('label', t('form.tag')), tag), summary, h('div.actions', runBtn, h('button.btn', { type: 'button', onclick: () => applyPreset('default') }, t('form.reset'))));

  function defaults(p) { return p.default ?? (p.type === 'bool' ? false : p.type === 'string' ? '' : 0); }
  function validate(p, v) {
    if (p.type === 'int' || p.type === 'float') {
      if (v === '' || v == null || isNaN(v)) return t('v.required');
      if (p.type === 'int' && !Number.isInteger(+v)) return t('v.int');
      if (p.min != null && +v < p.min) return t('v.min', { v: p.min }); if (p.max != null && +v > p.max) return t('v.max', { v: p.max });
    }
    return '';
  }
  function setVal(p, v, silent) {
    vals[p.key] = v; errs[p.key] = validate(p, v); const f = fieldEls[p.key];
    if (f) { f.err.textContent = errs[p.key]; f.row.classList.toggle('invalid', !!errs[p.key]); f.row.classList.toggle('changed', String(v) !== String(defaults(p))); if (!silent) syncState(); }
  }
  function syncState() {
    const bad = Object.values(errs).filter(Boolean).length, noDs = !S.datasetId;
    runBtn.disabled = !!bad || noDs; runBtn.title = noDs ? t('form.pick') : bad ? t('form.invalid') : '';
    const ch = S.schema.filter((p) => String(vals[p.key]) !== String(defaults(p))).length;
    summary.textContent = (S.datasetId ? t('form.target', { id: S.datasetId }) : t('form.pick')) + (ch ? ' · ' + t('form.changed', { n: ch }) : '');
    summary.classList.toggle('warn', noDs);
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
    const row = h('div.field', { dataset: { key: p.key } }, h('label', { for: 'p_' + p.key, title: p.help }, p.label || p.key, p.unit && h('small', ' (' + p.unit + ')')), input(p), h('button.reset', { type: 'button', title: t('form.reset1'), 'aria-label': t('form.reset1'), onclick: () => { setVal(p, defaults(p)); render(); } }, '↺'), h('div.help', p.help || ''), err);
    fieldEls[p.key] = { row, err }; return row;
  }
  function render() {
    for (const k of Object.keys(fieldEls)) delete fieldEls[k];
    if (!S.schema.length) { setChildren(body, empty(S.schemaError || t('common.loading'))); return; }
    const groups = new Map(); for (const p of S.schema) { if (!groups.has(p.group || '—')) groups.set(p.group || '—', []); groups.get(p.group || '—').push(p); }
    setChildren(body, [...groups].map(([g, ps]) => {
      const basic = ps.filter((p) => !p.advanced), adv = ps.filter((p) => p.advanced);
      return h('fieldset.grp', h('legend', g), basic.map(field), adv.length > 0 && h('details.adv', h('summary', t('form.advanced', { n: adv.length })), adv.map(field)));
    }));
    for (const p of S.schema) setVal(p, vals[p.key], true); syncState();
  }
  function applyPreset(name) {
    const pr = PRESETS[name] || {};
    for (const p of S.schema) vals[p.key] = Object.prototype.hasOwnProperty.call(pr, p.key) ? pr[p.key] : defaults(p);
    presetBar.set(name); render();
  }
  async function submit() {
    if (!S.datasetId) return toast(t('form.pick'), 'warn');
    const params = {}; for (const p of S.schema) params[p.key] = p.type === 'int' || p.type === 'float' ? +vals[p.key] : vals[p.key];
    runBtn.disabled = true; runBtn.classList.add('busy');
    try {
      const r = await api.startJob(S.datasetId, params, tag.value.trim() || undefined);
      toast(t('form.started', { id: r.run_id }), 'ok'); bus.emit('job:started', r);
    } catch (e) { toast(t('form.fail') + ': ' + e.message, 'err', 6000); }
    finally { runBtn.classList.remove('busy'); syncState(); }
  }
  bus.on('schema', () => { for (const p of S.schema) if (!(p.key in vals)) vals[p.key] = defaults(p); render(); });
  bus.on('select:dataset:done', syncState);
  render();
  return root;
}
