// panels/layers.js — 图层 tab: layer toggles, mesh variant / LOD, point size, colour mode, lighting, background, overlays, z-clip.
import { h, setChildren, fmtCount, fmtBytes } from '../dom.js';
import { t } from '../i18n.js';
import { S, UI, bus, setUI } from '../state.js';
import { toggleRow, selectRow, sliderRow, segmented, section, kv } from '../widgets/controls.js';

export function layersPanel(viewer) {
  const root = h('div.panel-layers');
  const info = h('div.layer-info.mono');
  const rows = {};
  const L = (k, v) => { setUI('layers', k, v); if (k !== 'trajectory') viewer.reloadLayer(k === 'points' || k === 'mesh' ? k : 'mesh'); viewer.invalidate(); };
  const V = (k, v) => { setUI('view', k, v); if (k === 'bg') viewer.applyBackground(); if (k === 'bbox' || k === 'axes') viewer.staticDirty = true; viewer.invalidate(); bus.emit('view:sync'); };

  rows.points = toggleRow(t('layer.points'), UI.layers.points, (v) => { setUI('layers', 'points', v); viewer.reloadLayer('points'); viewer.invalidate(); }, t('layer.points.tip'));
  rows.mesh = toggleRow(t('layer.mesh'), UI.layers.mesh, (v) => { setUI('layers', 'mesh', v); viewer.reloadLayer('mesh'); viewer.invalidate(); }, t('layer.mesh.tip'));
  rows.traj = toggleRow(t('layer.trajectory'), UI.layers.trajectory, (v) => { setUI('layers', 'trajectory', v); viewer.invalidate(); }, t('layer.traj.tip'));
  const variantBox = h('div'), lodBox = h('div');
  const lodSeg = segmented([{ v: 'auto', l: t('lod.auto'), tip: t('lod.auto.tip') }, { v: '0', l: 'LOD0', tip: t('lod.0.tip') }, { v: '1', l: 'LOD1' }, { v: '2', l: 'LOD2' }, { v: 'full', l: t('lod.full'), tip: t('lod.full.tip') }], UI.layers.lod, (v) => { setUI('layers', 'lod', v); viewer.reloadLayer('points'); viewer.reloadLayer('mesh'); });
  lodBox.append(h('div.row', h('label', { title: t('lod.tip') }, t('lod.title'))), lodSeg);

  function renderVariants() {
    const mesh = S.layers?.layers?.find((l) => l.id === 'mesh'), vs = (mesh?.variants || [{ id: 'original' }]);
    if (!vs.some((v) => v.id === UI.layers.meshVariant)) UI.layers.meshVariant = vs[0].id;
    const have = new Set(vs.map((v) => v.id)), missing = ['clean', 'lod1', 'lod2'].filter((k) => !have.has(k));
    setChildren(variantBox, selectRow(t('mesh.variant'), vs.map((v) => ({ v: v.id, l: `${t('variant.' + v.id) === 'variant.' + v.id ? v.id : t('variant.' + v.id)}${v.triangles ? ' · ' + fmtCount(v.triangles) : ''}` })), UI.layers.meshVariant, (v) => { setUI('layers', 'meshVariant', v); viewer.reloadLayer('mesh'); }, t('mesh.variant.tip')),
      missing.length > 0 && h('div.hint.variants-missing', t('mesh.variant.missing', { list: missing.map((k) => t('variant.' + k)).join(' / ') })));
  }

  const colorSeg = segmented(['rgb', 'height', 'depth', 'normal', 'flat'].map((k) => ({ v: k, l: t('color.' + k), tip: t('color.' + k + '.tip') })), UI.view.color, (v) => V('color', v));
  const psize = sliderRow(t('view.pointsize'), { min: 1, max: 12, step: 0.5, value: UI.view.pointSize, fmt: (v) => v.toFixed(1) + ' px' }, (v) => V('pointSize', v));
  const atten = toggleRow(t('view.atten'), UI.view.atten, (v) => V('atten', v), t('view.atten.tip'));
  const light = toggleRow(t('view.light'), UI.view.light, (v) => V('light', v), t('view.light.tip'));
  const wire = toggleRow(t('view.wire'), UI.view.wire, (v) => { V('wire', v); if (v && viewer.levelObj('mesh', false) && !viewer.levelObj('mesh', false).idxCpu) bus.emit('toast', { msg: t('view.wire.big'), kind: 'warn' }); }, t('view.wire.tip'));
  const bg = selectRow(t('view.bg'), ['dark', 'black', 'gray', 'white'].map((k) => ({ v: k, l: t('bg.' + k) })), UI.view.bg, (v) => V('bg', v));
  const bbox = toggleRow(t('view.bbox'), UI.view.bbox, (v) => V('bbox', v)), axes = toggleRow(t('view.axes'), UI.view.axes, (v) => V('axes', v));
  const fov = sliderRow(t('view.fov'), { min: 20, max: 90, step: 1, value: UI.view.fov, fmt: (v) => v + '°' }, (v) => V('fov', v));
  const zclip = toggleRow(t('clip.title'), UI.view.zclip, (v) => { V('zclip', v); }, t('clip.tip'));
  const zmax = sliderRow(t('clip.max'), { min: 0, max: 100, step: 1, value: UI.view.zmax * 100, fmt: (v) => v + '%' }, (v) => V('zmax', Math.max(v / 100, UI.view.zmin)));
  const zmin = sliderRow(t('clip.min'), { min: 0, max: 100, step: 1, value: UI.view.zmin * 100, fmt: (v) => v + '%' }, (v) => V('zmin', Math.min(v / 100, UI.view.zmax)));
  const ceiling = h('button.btn.sm', { type: 'button', title: t('clip.ceiling.tip'), onclick: () => { V('zclip', true); V('zmax', 0.8); } }, t('clip.ceiling'));

  root.append(
    section(t('sec.layers'), [rows.points, rows.mesh, rows.traj, variantBox, lodBox, info], { key: 'l.layers' }),
    section(t('sec.render'), [h('div.row', h('label', t('view.color'))), colorSeg, psize, atten, light, wire], { key: 'l.render' }),
    section(t('sec.clip'), [zclip, zmax, zmin, h('div.row.right', ceiling)], { key: 'l.clip' }),
    section(t('sec.scene'), [bg, bbox, axes, fov], { key: 'l.scene' }));

  const updateInfo = () => {
    const rowsI = [];
    for (const k of ['points', 'mesh']) {
      const s = viewer.loader?.slot(k); if (!s || !s.levels.length) continue; const o = s.levels[s.levels.length - 1];
      rowsI.push([t('layer.' + k), `${k === 'mesh' ? fmtCount(o.obj.tris) + ' tri / ' : ''}${fmtCount(o.obj.count)} ${k === 'mesh' ? 'v' : 'pts'} · LOD${o.lod} · ${fmtBytes(o.obj.bytes)}`]);
    }
    if (viewer.traj) rowsI.push([t('layer.trajectory'), `${viewer.traj.positions.length} · ${(viewer.traj.length_m ?? 0).toFixed(1)} m`]);
    setChildren(info, rowsI.length ? kv(rowsI) : null);
  };
  bus.on('viewer:load', updateInfo); bus.on('viewer:traj', updateInfo);
  bus.on('select:run:done', () => { renderVariants(); updateInfo(); }); bus.on('run:updated', renderVariants);
  bus.on('view:sync', () => { rows.points.input.checked = UI.layers.points; rows.mesh.input.checked = UI.layers.mesh; rows.traj.input.checked = UI.layers.trajectory; zclip.input.checked = UI.view.zclip; zmax.input.value = UI.view.zmax * 100; zmax.out.textContent = Math.round(UI.view.zmax * 100) + '%'; zmin.input.value = UI.view.zmin * 100; zmin.out.textContent = Math.round(UI.view.zmin * 100) + '%'; wire.input.checked = UI.view.wire; bbox.input.checked = UI.view.bbox; light.input.checked = UI.view.light; colorSeg.set(UI.view.color); });
  renderVariants();
  return root;
}
