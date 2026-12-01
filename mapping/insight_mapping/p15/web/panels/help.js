// panels/help.js — keyboard shortcut table (single source for shortcuts.js) + help overlay.
import { h, setChildren } from '../dom.js';
import { t } from '../i18n.js';
import { bus } from '../state.js';

export const SHORTCUTS = [
  ['F', 'sc.fit'], ['1', 'sc.top'], ['2', 'sc.front'], ['3', 'sc.side'], ['4', 'sc.iso'],
  ['M', 'sc.measure'], ['Esc', 'sc.cancel'], ['Del', 'sc.delete'], ['P', 'sc.points'], ['G', 'sc.mesh'], ['T', 'sc.traj'],
  ['B', 'sc.bbox'], ['L', 'sc.light'], ['V', 'sc.wire'], ['C', 'sc.color'], ['Z', 'sc.clip'],
  ['W A S D / Q E', 'sc.fly'], ['Shift+S', 'sc.shot'], ['[ / ] / `', 'sc.panels'], ['?', 'sc.help'],
  [t('sc.mouse.k'), 'sc.mouse'],
];
export function helpOverlay() {
  const box = h('div#help', { role: 'dialog', 'aria-modal': 'true', 'aria-label': t('help.title'), hidden: true, onclick: (e) => { if (e.target === box) toggle(false); } },
    h('div.card', h('div.hd', h('b', t('help.title')), h('button.iconbtn', { 'aria-label': t('common.close'), onclick: () => toggle(false) }, '✕')),
      h('div.grid', SHORTCUTS.map(([k, d]) => [h('kbd', k), h('span', t(d))])), h('div.foot', t('help.foot'))));
  function toggle(on) { box.hidden = on === undefined ? !box.hidden : !on; if (!box.hidden) box.querySelector('button').focus(); }
  bus.on('help:toggle', () => toggle()); return box;
}
