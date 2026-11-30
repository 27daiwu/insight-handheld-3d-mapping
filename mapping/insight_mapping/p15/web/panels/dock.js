// panels/dock.js — bottom dock (tabs 任务 / 日志 / 资源): collapsible + resizable, state remembered in UI.layout.
import { h } from '../dom.js';
import { t } from '../i18n.js';
import { UI, bus, setUI, saveUI } from '../state.js';
import { tabs } from '../widgets/controls.js';
import { jobsWidget } from '../widgets/jobs.js';
import { logsWidget } from '../widgets/logs.js';
import { resourcesWidget } from '../widgets/resources.js';
import { icon } from '../icons.js';

export function dock() {
  const el = h('section#dock', { 'aria-label': t('dock.title') });
  const jobs = jobsWidget(), logs = logsWidget(), res = resourcesWidget();
  const tb = tabs([{ id: 'jobs', label: t('dock.jobs'), el: jobs }, { id: 'logs', label: t('dock.logs'), el: logs }, { id: 'res', label: t('dock.res'), el: res }], UI.layout.dockTab, (id) => { setUI('layout', 'dockTab', id); if (id === 'res') requestAnimationFrame(() => bus.emit('dock:shown')); });
  const grip = h('div.grip', { role: 'separator', 'aria-orientation': 'horizontal', title: t('dock.resize'), tabindex: 0 });
  const colBtn = h('button.iconbtn.sm', { title: t('dock.collapse'), 'aria-label': t('dock.collapse'), onclick: () => bus.emit('layout:toggle', 'dock') }, icon('chevron', 15));
  el.append(grip, h('div.dock-head', tb.bar, h('div.grow'), h('span.badge.mono#job-badge'), colBtn), tb.body);
  grip.addEventListener('pointerdown', (e) => {
    grip.setPointerCapture(e.pointerId); const y0 = e.clientY, h0 = UI.layout.dockH;
    const mv = (ev) => { UI.layout.dockH = Math.max(120, Math.min(window.innerHeight * 0.75, h0 + (y0 - ev.clientY))); bus.emit('layout'); };
    const up = () => { grip.removeEventListener('pointermove', mv); grip.removeEventListener('pointerup', up); saveUI(); };
    grip.addEventListener('pointermove', mv); grip.addEventListener('pointerup', up);
  });
  grip.addEventListener('keydown', (e) => { if (e.key === 'ArrowUp' || e.key === 'ArrowDown') { UI.layout.dockH = Math.max(120, UI.layout.dockH + (e.key === 'ArrowUp' ? 20 : -20)); saveUI(); bus.emit('layout'); } });
  bus.on('dock:tab', (id) => tb.select(id));
  bus.on('layout', () => { colBtn.style.transform = UI.layout.dock ? '' : 'rotate(180deg)'; });
  return Object.assign(el, { logs });
}
