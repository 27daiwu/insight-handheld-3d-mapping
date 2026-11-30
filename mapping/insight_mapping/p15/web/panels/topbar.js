// panels/topbar.js — top bar: title, dataset/run selectors, GPU/CPU/VRAM meters, connection chip, panel toggles, help.
import { h, setChildren } from '../dom.js';
import { t } from '../i18n.js';
import { S, UI, bus, setUI } from '../state.js';
import { icon } from '../icons.js';
import { miniMeters } from '../widgets/resources.js';

export function topbar() {
  const conn = h('span.chip.mute.conn', { role: 'status', title: t('conn.tip') }, h('i.dotc'), h('span', t('conn.connecting')));
  const cur = h('div.cur.mono', { title: t('top.run') });
  const tog = (key, ico, k) => h('button.iconbtn.toggle' + (UI.layout[k] ? '.on' : ''), { id: 'tg-' + k, title: t(key), 'aria-label': t(key), 'aria-pressed': UI.layout[k], onclick: () => bus.emit('layout:toggle', k) }, icon(ico, 17));
  const el = h('header#topbar', h('div.brand', h('span.logo', icon('box', 18)), h('span.title', t('app.title')), h('span.sub', t('app.sub'))),
    cur, h('div.grow'), miniMeters(), conn,
    h('div.tgs', tog('top.toggle.left', 'panelL', 'left'), tog('top.toggle.dock', 'panelB', 'dock'), tog('top.toggle.right', 'panelR', 'right')),
    h('button.iconbtn', { title: t('vp.help'), 'aria-label': t('vp.help'), onclick: () => bus.emit('help:toggle') }, icon('help', 17)));
  const fillCur = () => setChildren(cur, S.runId ? [h('span.mute', t('top.run') + ' '), h('b', S.runId.replace(/^\d{8}_\d{6}_/, ''))] : null);
  bus.on('select:run:done', fillCur);
  bus.on('layout', () => { for (const k of ['left', 'right', 'dock']) { const b = el.querySelector('#tg-' + k); b.classList.toggle('on', UI.layout[k]); b.setAttribute('aria-pressed', UI.layout[k]); } });
  const CONN = { live: ['ok', 'conn.live'], connecting: ['mute', 'conn.connecting'], reconnecting: ['warn', 'conn.reconnecting'], polling: ['warn', 'conn.polling'], offline: ['err', 'conn.offline'] };
  bus.on('conn', (c) => { const [k, key] = CONN[c] || CONN.offline; conn.className = 'chip conn ' + k; conn.lastChild.textContent = t(key); });
  fillCur(); return el;
}
