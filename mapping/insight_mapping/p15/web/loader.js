// loader.js — progressive layer loading (LOD0 first, upgrade in background) into GPU objects.
// Interface:
//   const L = new LayerLoader(renderer, onEvent);   onEvent({layer, state:'loading'|'building'|'done'|'error'|'idle', lod, loaded, total, msg})
//   L.start(runId, 'points'|'mesh', {variant, lodMode:'auto'|'0'|'1'|'2'|'full', maxLod})   (cancels previous load of that layer)
//   L.slot(layer) -> {levels:[{lod,obj}], status}   levels sorted coarse -> fine; viewer draws levels[0] while moving, last when idle
//   L.clear(layer) / L.clearAll() / L.dispose()
import { fetchContainer, api } from './api.js';

export class LayerLoader {
  constructor(renderer, onEvent) {
    this.r = renderer; this.emit = onEvent || (() => {});
    this.slots = { points: { levels: [], status: 'idle', ctl: null, key: '' }, mesh: { levels: [], status: 'idle', ctl: null, key: '' } };
  }
  slot(layer) { return this.slots[layer]; }

  clear(layer) {
    const s = this.slots[layer]; s.ctl?.abort(); s.ctl = null;
    for (const l of s.levels) this.r.free(l.obj);
    s.levels = []; s.status = 'idle'; s.key = '';
  }
  clearAll() { this.clear('points'); this.clear('mesh'); }
  dispose() { this.clearAll(); }

  /** Sequence of lod parameter values for a given mode. */
  sequence(layer, variant, lodMode, maxLod = 2) {
    if (layer === 'mesh' && variant !== 'original' && variant !== 'clean') return [null]; // lodN variants are already decimated
    if (lodMode === 'full') return layer === 'mesh' ? ['full'] : [2];
    if (lodMode === 'auto') return Array.from({ length: maxLod + 1 }, (_, i) => i);
    return [Math.min(Number(lodMode) || 0, maxLod)];
  }

  async start(runId, layer, { variant = 'original', lodMode = 'auto', maxLod = 2 } = {}) {
    const key = `${runId}|${layer}|${variant}|${lodMode}`, s = this.slots[layer];
    if (s.key === key && (s.status === 'loading' || s.status === 'done' || s.status === 'building')) return;
    this.clear(layer); s.key = key;
    const ctl = s.ctl = new AbortController(), seq = this.sequence(layer, variant, lodMode, maxLod);
    s.status = 'loading';
    try {
      for (let i = 0; i < seq.length; i++) {
        const lod = seq[i], params = {};
        if (layer === 'mesh') params.variant = variant;
        if (lod != null) params.lod = lod;
        this.emit({ layer, state: 'loading', lod, step: i, steps: seq.length, loaded: 0, total: 0 });
        const c = await fetchContainer(api.layerUrl(runId, layer, params), {
          signal: ctl.signal,
          onProgress: (p) => { s.status = p.building ? 'building' : 'loading'; this.emit({ layer, state: s.status, lod, step: i, steps: seq.length, loaded: p.loaded, total: p.total }); },
        });
        if (ctl.signal.aborted) return;
        // the next finer level replaces the previous one, except the coarsest which stays as the "moving" proxy
        const obj = await this.r.uploadAsync(c, ctl.signal); if (ctl.signal.aborted) { this.r.free(obj); return; }
        if (s.levels.length > 1) this.r.free(s.levels.pop().obj);
        s.levels.push({ lod: lod ?? 'x', obj });
        // skip redundant refinement when the server returned the same count (e.g. small clouds)
        if (s.levels.length === 2 && s.levels[0].obj.count === obj.count && s.levels[0].obj.tris === obj.tris) { this.r.free(s.levels.shift().obj); }
        this.emit({ layer, state: 'level', lod, step: i, steps: seq.length, count: obj.count, tris: obj.tris, bytes: obj.bytes });
      }
      s.status = 'done'; this.emit({ layer, state: 'done' });
    } catch (e) {
      if (e.name === 'AbortError') return;
      s.status = 'error'; console.warn('layer load failed', layer, e);
      this.emit({ layer, state: 'error', msg: e.message || String(e) });
    }
  }
}
