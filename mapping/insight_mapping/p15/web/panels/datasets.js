// panels/datasets.js — dataset list (quality chip, size, duration, #runs). Emits bus 'select:dataset' {id}.
import { h, setChildren, fmtBytes, fmtDur } from '../dom.js';
import { t } from '../i18n.js';
import { S, bus } from '../state.js';
import { chip, empty } from '../widgets/controls.js';

const QK = { ok: 'ok', warn: 'warn', fail: 'err', unknown: 'mute' };
export function shortId(id) { return id.replace(/^\d{8}_\d{6}_/, ''); }

export function datasetsPanel() {
  const box = h('div.list.datasets', { role: 'listbox', 'aria-label': t('ds.title') });
  const render = () => {
    if (!S.datasets.length) { setChildren(box, empty(S.datasetsLoaded ? t('ds.none') : t('common.loading'))); return; }
    setChildren(box, S.datasets.map((d) => h('div.item' + (d.id === S.datasetId ? '.sel' : ''), {
      role: 'option', tabindex: 0, 'aria-selected': d.id === S.datasetId, title: d.path,
      onclick: () => bus.emit('select:dataset', { id: d.id }), onkeydown: (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); bus.emit('select:dataset', { id: d.id }); } },
    }, h('div.l1', h('span.nm', shortId(d.id)), chip(t('quality.' + (d.quality || 'unknown')), QK[d.quality] || 'mute', t('ds.quality.tip') + (d.sha256_ok === false ? ' · sha256 ✗' : ''))),
    h('div.l2.mono', h('span', fmtBytes(d.size_bytes)), h('span', fmtDur(d.duration_s)), h('span', d.storage || ''), h('span', t('ds.runs', { n: (d.runs || []).length })), d.has_cache && h('span.cache', { title: t('ds.cache') }, '◆')))));
  };
  bus.on('datasets', render); bus.on('select:dataset:done', render); render();
  return box;
}
