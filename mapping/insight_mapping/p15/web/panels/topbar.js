// panels/topbar.js — top bar: title, dataset/run selectors, GPU/CPU/VRAM meters, connection chip, panel toggles, help.
import { h, setChildren } from '../dom.js';
import { t } from '../i18n.js';
import { S, UI, bus, setUI } from '../state.js';
import { icon } from '../icons.js';
import { miniMeters } from '../widgets/resources.js';
import { shortId } from './datasets.js';

export function topbar() {
  const dsSel = h('select', { 'aria-label': t('top.dataset'), title: t('top.dataset'), onchange: (e) => e.target.value && bus.emit('select:dataset', { id: e.target.value }) });
  const runSel = h('select', { 'aria-label': t('top.run'), title: t('top.run'), onchange: (e) => e.target.value && bus.emit('select:run', { id: e.target.value }) });
  const conn = h('span.chip.mute.conn', { role: 'status', title: t('conn.tip') }, h('i.dotc'), h('span', t('conn.connecting')));
  const tog = (key, ico, k) => h('button.iconbtn.toggle' + (UI.layout[k] ? '.on' : ''), { id: 'tg-' + k, title: t(key), 'aria-label': t(key), 'aria-pressed': UI.layout[k], onclick: () => bus.emit('layout:toggle', k) }, icon(ico, 17));
  const el = h('header#topbar', h('div.brand', h('span.logo', icon('box', 18)), h('span.title', t('app.title')), h('span.sub', t('app.sub'))),
    h('div.sel', h('label', t('top.dataset')), dsSel), h('div.sel', h('label', t('top.run')), runSel), h('div.grow'), miniMeters(), conn,
    h('div.tgs', tog('top.toggle.left', 'panelL', 'left'), tog('top.toggle.dock', 'panelB', 'dock'), tog('top.toggle.right', 'panelR', 'right')),
    h('button.iconbtn', { title: t('vp.help'), 'aria-label': t('vp.help'), onclick: () => bus.emit('help:toggle') }, icon('help', 17)));
  const fillDs = () => setChildren(dsSel, [h('option', { value: '' }, S.datasets.length ? t('top.pick') : t('ds.none')), ...S.datasets.map((d) => h('option', { value: d.id, selected: d.id === S.datasetId }, shortId(d.id)))]);
  const fillRuns = () => { const rs = S.runs.filter((r) => !S.datasetId || r.dataset_id === S.datasetId); const list = rs.length ? rs : S.runs; setChildren(runSel, [h('option', { value: '' }, list.length ? t('top.pick') : t('runs.none')), ...list.map((r) => h('option', { value: r.run_id, selected: r.run_id === S.runId }, r.run_id.replace(/^\d{8}_\d{6}_/, '') + (r.state !== 'done' ? ` (${t('state.' + r.state)})` : '')))]); };
  bus.on('datasets', () => { fillDs(); fillRuns(); }); bus.on('runs', fillRuns); bus.on('select:dataset:done', () => { fillDs(); fillRuns(); }); bus.on('select:run:done', fillRuns);
  bus.on('layout', () => { for (const k of ['left', 'right', 'dock']) { const b = el.querySelector('#tg-' + k); b.classList.toggle('on', UI.layout[k]); b.setAttribute('aria-pressed', UI.layout[k]); } });
  const CONN = { live: ['ok', 'conn.live'], connecting: ['mute', 'conn.connecting'], reconnecting: ['warn', 'conn.reconnecting'], polling: ['warn', 'conn.polling'], offline: ['err', 'conn.offline'] };
  bus.on('conn', (c) => { const [k, key] = CONN[c] || CONN.offline; conn.className = 'chip conn ' + k; conn.lastChild.textContent = t(key); });
  fillDs(); fillRuns(); return el;
}
