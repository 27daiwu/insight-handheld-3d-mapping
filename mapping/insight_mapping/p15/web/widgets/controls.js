// widgets/controls.js — small reusable UI building blocks (chips, switches, sliders, tabs, collapsible sections).
import { h } from '../dom.js';
import { t } from '../i18n.js';
import { UI, saveUI } from '../state.js';

/** Status chip: kind = ok|warn|err|info|mute */
export const chip = (text, kind = 'mute', title) => h('span.chip.' + kind, { title }, text);

export function toggleRow(label, checked, onchange, tip) {
  const id = 'sw' + Math.random().toString(36).slice(2, 8);
  const inp = h('input', { type: 'checkbox', id, checked: !!checked, onchange: (e) => onchange(e.target.checked) });
  return Object.assign(h('div.row', { title: tip }, h('label', { for: id }, label), h('span.switch', inp, h('i'))), { input: inp });
}
export function selectRow(label, options, value, onchange, tip) {
  const sel = h('select', { onchange: (e) => onchange(e.target.value), 'aria-label': label }, options.map((o) => h('option', { value: o.v, selected: String(o.v) === String(value) }, o.l)));
  return Object.assign(h('div.row', { title: tip }, h('label', label), sel), { select: sel });
}
export function sliderRow(label, { min, max, step = 1, value, fmt = (v) => v }, onchange, tip) {
  const out = h('output.mono', fmt(value));
  const inp = h('input', { type: 'range', min, max, step, value, 'aria-label': label, oninput: (e) => { out.textContent = fmt(+e.target.value); onchange(+e.target.value); } });
  return Object.assign(h('div.row.slider', { title: tip }, h('label', label), inp, out), { input: inp, out });
}
/** Segmented button group. options [{v,l,tip}] */
export function segmented(options, value, onchange) {
  const el = h('div.seg', { role: 'group' }, options.map((o) => h('button', { type: 'button', title: o.tip, class: String(o.v) === String(value) ? 'on' : '', dataset: { v: o.v }, onclick: () => { set(o.v); onchange(o.v); } }, o.l)));
  const set = (v) => el.querySelectorAll('button').forEach((b) => b.classList.toggle('on', b.dataset.v === String(v)));
  return Object.assign(el, { set });
}
/** Collapsible section; open state persisted in UI.layout.sec[key]. */
export function section(title, body, { key, open = true, actions = null } = {}) {
  const st = (UI.layout.sec ||= {}); if (key && key in st) open = st[key];
  const head = h('summary', h('span.caret'), h('span.ttl', title), actions && h('span.acts', { onclick: (e) => e.stopPropagation() }, actions));
  const d = h('details.sec', { open }, head, h('div.sec-body', body));
  d.addEventListener('toggle', () => { if (key) { st[key] = d.open; saveUI(); } });
  return d;
}
/** Tab strip + panes. defs [{id,label,el}] ; remembers selection through onSelect callback */
export function tabs(defs, active, onSelect) {
  const bar = h('div.tabs', { role: 'tablist' }), body = h('div.tabbody');
  const btns = {}, panes = {};
  for (const d of defs) {
    btns[d.id] = h('button.tab', { role: 'tab', type: 'button', onclick: () => select(d.id) }, d.label);
    panes[d.id] = h('div.pane', { role: 'tabpanel', hidden: true }, d.el); bar.append(btns[d.id]); body.append(panes[d.id]);
  }
  function select(id) {
    if (!panes[id]) id = defs[0].id;
    for (const k of Object.keys(panes)) { panes[k].hidden = k !== id; btns[k].classList.toggle('on', k === id); btns[k].setAttribute('aria-selected', k === id); }
    onSelect?.(id);
  }
  select(active);
  return { bar, body, select, btns };
}
export function empty(msg) { return h('div.empty', msg); }
export function kv(rows) { return h('dl.kv', rows.filter(Boolean).map(([k, v]) => [h('dt', k), h('dd.mono', v ?? '—')])); }
export const T = t;
