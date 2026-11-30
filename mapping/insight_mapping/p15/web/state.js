// state.js — global app state + tiny pub/sub bus + persisted UI settings (localStorage "p15.ui").
export const bus = {
  _l: {},
  on(ev, fn) { (this._l[ev] ||= []).push(fn); return () => this.off(ev, fn); },
  off(ev, fn) { this._l[ev] = (this._l[ev] || []).filter((f) => f !== fn); },
  emit(ev, data) { for (const f of this._l[ev] || []) { try { f(data); } catch (e) { console.error('bus handler', ev, e); } } },
};

/** Server-derived state (not persisted). */
export const S = {
  datasets: [], runs: [], jobs: [], schema: [], modes: [], defaultMode: 'standard', mode: null,
  datasetId: null, runId: null, run: null, layers: null,
  measurements: [], conn: 'connecting', resources: null,
};

const DEFAULT_UI = {
  layers: { points: true, mesh: true, trajectory: true, meshVariant: 'original', lod: 'auto' },
  measure: { exact: true },
  view: { pointSize: 2.5, atten: false, color: 'rgb', light: true, bg: 'dark', bbox: false, axes: true, wire: false, zclip: false, zmin: 0, zmax: 1, fov: 50 },
  layout: { left: true, right: true, dock: true, dockH: 260, rightTab: 'layers', dockTab: 'jobs', leftW: 320, rightW: 300 },
};
function load() {
  try { const o = JSON.parse(localStorage.getItem('p15.ui') || '{}'); return { layers: { ...DEFAULT_UI.layers, ...o.layers }, measure: { ...DEFAULT_UI.measure, ...o.measure }, view: { ...DEFAULT_UI.view, ...o.view }, layout: { ...DEFAULT_UI.layout, ...o.layout } }; }
  catch { return structuredClone(DEFAULT_UI); }
}
export const UI = load();
let saveT;
export function saveUI() { clearTimeout(saveT); saveT = setTimeout(() => { try { localStorage.setItem('p15.ui', JSON.stringify(UI)); } catch { /* quota */ } }, 200); }
export function setUI(group, key, value) { UI[group][key] = value; saveUI(); bus.emit('ui:' + group, { key, value }); }
