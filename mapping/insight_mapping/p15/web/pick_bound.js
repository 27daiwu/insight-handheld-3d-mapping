// pick_bound.js — display-error bound estimate (metres) of a GPU pick on the currently drawn LOD (used for "近似(LOD)" flags).
// bound = uint16 quantisation half-step + (decimation sag ≈ half the display edge length when the shown level is coarser than the original).
// Edge length of the original ≈ run voxel; a level with k× fewer primitives has ≈ sqrt(k)× longer edges.
import { S, UI } from './state.js';

export function originalCount(layer) {
  const L = S.layers?.layers?.find((l) => l.id === layer), v = L?.variants?.find((x) => x.id === 'original') || L?.variants?.[0];
  return (layer === 'mesh' ? v?.triangles : v?.points) || 0;
}
/** Server-provided geometric display error of the variant currently drawn (layers[].variants[].display_error_bound_m), if any. */
function serverBound(layer) {
  const L = S.layers?.layers?.find((l) => l.id === layer); if (!L) return null;
  const vid = layer === 'mesh' ? UI.layers.meshVariant : 'original', v = L.variants?.find((x) => x.id === vid);
  return typeof v?.display_error_bound_m === 'number' ? v.display_error_bound_m : null;
}
export function pickBound(viewer, layer) {
  const o = viewer.levelObj(layer, false); if (!o) return null;
  const sb = serverBound(layer); if (sb != null) return sb;
  const vox = S.run?.voxel_m ?? S.run?.fusion_path?.voxel_m ?? S.runs.find((r) => r.run_id === S.runId)?.voxel_m ?? 0.01;
  const orig = originalCount(layer), shown = layer === 'mesh' ? o.tris : o.count;
  const quant = Math.max(...o.ext) / 65535 / 2;
  const variantLod = layer === 'mesh' && !['original', 'clean'].includes(UI.layers.meshVariant);
  const ratio = orig && shown ? Math.max(1, orig / shown) : variantLod ? 4 : 1;
  return quant + (ratio > 1.02 ? 0.5 * vox * Math.sqrt(ratio) : 0);
}
/** Memory-bounded "highest LOD" decision for measuring: full original when it fits the budget, else LOD2. */
export const FULL_TRI_BUDGET = 14e6;
export function exactLodMode() { const n = originalCount('mesh'); return n && n > FULL_TRI_BUDGET ? '2' : 'full'; }
