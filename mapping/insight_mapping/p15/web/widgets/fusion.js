// widgets/fusion.js — "fusion path honesty" helpers: normalises run.fusion_path (list item / run summary shape) or
// mapping_report.fusion_path ({requested,decision,actual}) into one summary and renders badge / detail table.
import { h } from '../dom.js';
import { t } from '../i18n.js';
import { chip, kv } from './controls.js';

/** -> {path, voxel_m, gpu_mib, changed, req_voxel, full} | null */
export function fusionSummary(run) {
  if (!run) return null;
  const full = run.mapping_report?.fusion_path, fp = full || run.fusion_path; if (!fp) return null;
  const a = fp.actual || fp, req = fp.requested?.voxel_m ?? null;
  const voxel = a.voxel_m ?? run.voxel_m ?? null, gpu = a.gpu_peak_mib ?? null;
  const changed = a.voxel_changed === true || (req != null && voxel != null && Math.abs(req - voxel) > 1e-6);
  return { path: a.path || fp.path || '?', voxel_m: voxel, gpu_mib: gpu, changed, req_voxel: req, full: full || null };
}
export function fusionText(s) {
  if (!s) return '';
  const mm = s.voxel_m != null ? +(s.voxel_m * 1000).toFixed(2) : '?', gb = s.gpu_mib != null ? (s.gpu_mib / 1024).toFixed(1) : '?';
  return t('fusion.badge', { path: s.path, mm, gb });
}
/** Chip for run lists / run bar. Red + warning text when the voxel differs from the one requested. */
export function fusionChip(run, { long = false } = {}) {
  const s = fusionSummary(run); if (!s) return null;
  const txt = long ? fusionText(s) : `${s.path} · ${s.voxel_m != null ? +(s.voxel_m * 1000).toFixed(2) : '?'} mm${s.gpu_mib != null ? ' · ' + (s.gpu_mib / 1024).toFixed(1) + ' GB' : ''}`;
  return chip((s.changed ? '⚠ ' : '') + txt, s.changed ? 'err' : 'info', s.changed ? t('fusion.changed.tip', { req: s.req_voxel != null ? s.req_voxel * 1000 : '?', act: s.voxel_m * 1000 }) : t('fusion.tip'));
}
export function voxelWarning(run) {
  const s = fusionSummary(run); if (!s?.changed) return null;
  return h('div.notice.err', { role: 'alert' }, h('b', t('fusion.changed.title')), h('span', t('fusion.changed.tip', { req: s.req_voxel != null ? +(s.req_voxel * 1000).toFixed(2) : '?', act: +(s.voxel_m * 1000).toFixed(2) })));
}
const num = (v, d = 1) => (v == null ? '—' : Number(v).toFixed(d));
const gib = (m) => (m == null ? '—' : (m / 1024).toFixed(2) + ' GB');
/** Detail block for the 质量 panel / job dock. */
export function fusionDetails(run) {
  const s = fusionSummary(run); if (!s) return null; const f = s.full || {}, rq = f.requested || {}, dc = f.decision || {}, ac = f.actual || {};
  return h('div.fusion-detail', voxelWarning(run), h('div.fusion-head', fusionChip(run, { long: true })),
    kv([[t('fusion.requested'), rq.mode ? `${rq.mode} · ${num((rq.voxel_m ?? 0) * 1000, 2)} mm · ${rq.budget_mib ? gib(rq.budget_mib) : t('fusion.auto')}` : null],
      [t('fusion.decision'), dc.path ? `${dc.path}${dc.units ? ' · ' + dc.units + ' ' + t('fusion.units') : ''} — ${dc.reason ?? ''}` : null],
      [t('fusion.predicted'), dc.predicted_peak_mib != null ? `${gib(dc.predicted_peak_mib)} / ${gib(dc.budget_mib)}` + (dc.monolithic_predicted_mib != null ? ` (${t('fusion.mono')} ${gib(dc.monolithic_predicted_mib)})` : '') : null],
      [t('fusion.actual'), ac.path ? `${ac.path} · ${num((ac.voxel_m ?? 0) * 1000, 2)} mm · voxel_changed=${ac.voxel_changed ? 'true' : 'false'}` : null],
      [t('fusion.gpu'), ac.gpu_peak_mib != null ? `${gib(ac.gpu_peak_mib)}${ac.gpu_peak_source ? ' (' + ac.gpu_peak_source + ')' : ''}` : null],
      [t('fusion.host'), ac.host_peak_rss_mib != null ? gib(ac.host_peak_rss_mib) : null],
      [t('fusion.frames'), ac.frames != null ? `${ac.frames} · ${ac.points ?? '—'} pts · ${ac.triangles ?? '—'} tri · ${num(ac.seconds, 0)} s` : null]]));
}
