// widgets/pickbadge.js — measurement provenance badge shared by the measurement list and the viewport labels.
//   精确（原始网格） / 精确（原始点云）: both endpoints snapped on the ORIGINAL geometry by POST /pick/refine
//   近似(LOD) ±x mm: clicked on display LOD, not refined (error bound = LOD display error estimate)    ⟳: refine pending
import { h } from '../dom.js';
import { t } from '../i18n.js';
import { chip } from './controls.js';

export const isExact = (m) => m.pick_source === 'original_mesh' || m.pick_source === 'original_points';
export const fmtBound = (b) => (b == null ? '' : ' ±' + (b * 1000 < 10 ? (b * 1000).toFixed(1) : Math.round(b * 1000)) + ' mm');
/** -> {kind:'ok'|'warn'|'info', text, tip} */
export function pickInfo(m) {
  if (m.pending) return { kind: 'info', text: t('pick.pending'), tip: t('pick.pending.tip'), spin: true };
  if (m.pick_source === 'original_mesh') return { kind: 'ok', text: t('pick.exact.mesh'), tip: t('pick.exact.tip') };
  if (m.pick_source === 'original_points') return { kind: 'ok', text: t('pick.exact.points'), tip: t('pick.exact.tip') };
  return { kind: 'warn', text: t('pick.approx') + fmtBound(m.pick_error_bound_m), tip: t('pick.approx.tip') + (m.refine_error ? ' · ' + m.refine_error : '') };
}
export function pickBadge(m) { const i = pickInfo(m); const c = chip(i.text, i.kind, i.tip); c.classList.add('pickb'); if (i.spin) c.prepend(h('i.spin')); return c; }
