// viewport_ui.js — HUD overlays inside the viewport: view toolbar, hover readout, loading bars, z-clip slider,
// trajectory scrubber, measurement labels, empty/error state.   new ViewportUI(viewer, input, container)
import { h, fmtLen, fmtCount, fmtBytes, saveBlob, toast, setChildren } from './dom.js';
import { t } from './i18n.js';
import { bus, UI, S, setUI } from './state.js';
import { icon } from './icons.js';
import { pickInfo } from './widgets/pickbadge.js';
import { fusionChip } from './widgets/fusion.js';

export class ViewportUI {
  constructor(viewer, input, root) {
    this.v = viewer; this.inp = input; this.root = root; this.labels = new Map(); this.playing = false; this.preview = null; this.loads = {};
    const btn = (ico, key, fn, cls = '') => h('button.iconbtn' + cls, { title: t(key), 'aria-label': t(key), onclick: fn }, icon(ico, 17));
    this.measBtn = btn('ruler', 'vp.measure', () => input.setMode(input.mode === 'measure' ? 'orbit' : 'measure'));
    this.toolbar = h('div.vp-toolbar', { role: 'toolbar' },
      btn('fit', 'vp.fit', () => viewer.fit()), h('span.sep'),
      btn('top', 'vp.top', () => viewer.preset('top')), btn('front', 'vp.front', () => viewer.preset('front')), btn('side', 'vp.side', () => viewer.preset('side')), btn('iso', 'vp.iso', () => viewer.preset('iso')),
      h('span.sep'), this.measBtn, btn('camera', 'vp.shot', () => this.shot()));
    this.readout = h('div.vp-readout.mono', { 'aria-live': 'off' }); this.stats = h('div.vp-stats.mono');
    this.loadBox = h('div.vp-loading', { hidden: true }); this.empty = h('div.vp-empty');
    this.hint = h('div.vp-hint', { hidden: true }); this.runBadge = h('div.vp-runbadge', { hidden: true });
    this.ring = h('div.vp-ring', { hidden: true }); this.labelLayer = h('div.vp-labels');
    this.buildClip(); this.buildScrub();
    viewer.vp.append(this.labelLayer, this.ring); // canvas-relative coordinates: attach to the viewport, not to the inset HUD
    root.append(this.toolbar, this.runBadge, this.readout, this.stats, this.loadBox, this.empty, this.hint, this.clip, this.scrub);
    viewer.onFrame.push(() => this.frame());
    bus.on('hover', (hv) => this.onHover(hv)); bus.on('viewer:load', (e) => this.onLoad(e)); bus.on('viewer:stats', (s) => this.onStats(s));
    bus.on('viewer:traj', (tr) => this.onTraj(tr)); bus.on('mode', (m) => { this.measBtn.classList.toggle('on', m === 'measure'); this.updateHint(); });
    bus.on('measure:pending', () => this.updateHint()); bus.on('measure:preview', (p) => { this.preview = p; viewer.dirty = true; });
    bus.on('traj:hover', (i) => this.onTrajHover(i)); for (const e of ['runs', 'select:run:done']) bus.on(e, () => this.syncRunBadge()); bus.on('jobs', () => this.syncWait()); bus.on('viewer:lost', (l) => this.showEmpty(l ? t('vp.lost') : null));
    this.setEmpty(!viewer.ok ? 'err' : 'none', viewer.error);
  }

  setEmpty(kind, msg) {
    if (kind === 'none') { this.empty.hidden = true; return; }
    this.empty.hidden = false; this.empty.className = 'vp-empty ' + kind; this.isWait = kind === 'wait'; if (kind === 'wait' || kind === 'empty') { this.loads = {}; this.loadBox.hidden = true; }
    const title = { empty: t('vp.empty.title'), err: t('vp.err.title'), load: t('vp.loading'), wait: t('vp.wait') }[kind];
    setChildren(this.empty, h('div.big', title), h('div.sub', msg || (kind === 'empty' ? t('vp.empty.sub') : '')));
  }
  /** progress text of the building run while the viewport waits for `viewable` */
  syncWait() {
    if (!this.isWait) return; const j = S.jobs.find((x) => x.run_id === S.runId && x.kind !== 'post'); const sub = this.empty.querySelector('.sub'); if (!j || !sub) return;
    sub.textContent = j.state === 'queued' ? t('vp.wait.queued') : `${j.stage || ''} · ${Math.round((j.progress || 0) * 100)}% — ${t('vp.wait.sub')}`;
  }
  syncRunBadge() {
    const r = S.run ? { ...(S.runs.find((x) => x.run_id === S.runId) || {}), ...S.run } : null, c = r && fusionChip(r, { long: true });
    setChildren(this.runBadge, c); this.runBadge.hidden = !c;
  }
  showEmpty(msg) { this.setEmpty(msg ? 'err' : 'none', msg); }

  onHover(hv) {
    if (!hv) { this.ring.hidden = true; this.readout.textContent = ''; return; }
    this.ring.hidden = false; this.ring.style.transform = `translate(${hv.px}px,${hv.py}px)`;
    this.ring.classList.toggle('meas', this.inp.mode === 'measure');
    const p = hv.p; this.readout.textContent = `X ${p[0].toFixed(3)}  Y ${p[1].toFixed(3)}  Z ${p[2].toFixed(3)} m`;
  }
  onStats(s) {
    this.stats.textContent = `${s.ms.toFixed(1)} ms/frame · ${fmtCount(s.pts)} pts · ${fmtCount(s.tris)} tri${s.moving ? ' · LOD↓' : ''}`;
  }
  updateHint() {
    const m = this.inp.mode === 'measure'; this.hint.hidden = !m;
    this.hint.textContent = m ? (this.inp.A ? t('vp.hint.b') : t('vp.hint.a')) : '';
  }
  async shot() {
    try { const b = await this.v.screenshot(); saveBlob(b, `${S.runId || 'view'}_${new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)}.png`); toast(t('vp.shot.ok'), 'ok'); }
    catch (e) { toast(t('vp.shot.err') + ': ' + e.message, 'err'); }
  }

  // ------------------------------------------------------------------ loading indicator
  onLoad(ev) {
    this.loads[ev.layer] = ev; const rows = [];
    for (const [layer, e] of Object.entries(this.loads)) {
      if (!e || e.state === 'idle' || e.state === 'done' || e.state === 'level' && e.step + 1 >= e.steps) continue;
      const name = t('layer.' + layer);
      if (e.state === 'error') { rows.push(h('div.ld.err', `${name}: ${e.msg || t('vp.err.title')}`, h('button.link', { onclick: () => this.v.reloadLayer(layer) }, t('vp.retry')))); continue; }
      const building = e.state === 'building', pct = e.total ? Math.min(1, e.loaded / e.total) : 0, lodTxt = e.lod != null ? ` LOD${e.lod}` : '';
      const info = building ? t('vp.building') : e.state === 'level' ? t('vp.upgrading') : `${fmtBytes(e.loaded)}${e.total ? ' / ' + fmtBytes(e.total) : ''}`;
      rows.push(h('div.ld', h('span.nm', `${name}${lodTxt}`), h('span.inf.mono', info), h('div.bar' + (building ? '.indet' : ''), h('i', { style: { width: (pct * 100).toFixed(0) + '%' } }))));
    }
    setChildren(this.loadBox, rows); this.loadBox.hidden = !rows.length;
    const any = ['points', 'mesh'].some((k) => this.v.loader?.slot(k).levels.length);
    if (S.runId) this.setEmpty(any || !rows.length && this.v.traj ? 'none' : (rows.some((r) => r.classList.contains('err')) ? 'none' : 'load'), '');
  }

  // ------------------------------------------------------------------ z-clip slider
  buildClip() {
    const V = UI.view, mk = (k) => h('input', { type: 'range', min: 0, max: 1000, value: Math.round(V[k] * 1000), 'aria-label': t(k === 'zmax' ? 'clip.max' : 'clip.min'), oninput: (e) => { setUI('view', k, e.target.value / 1000); if (k === 'zmin' && UI.view.zmin > UI.view.zmax) setUI('view', 'zmax', UI.view.zmin); if (k === 'zmax' && UI.view.zmax < UI.view.zmin) setUI('view', 'zmin', UI.view.zmax); this.syncClip(); this.v.invalidate(); } });
    this.cMax = mk('zmax'); this.cMin = mk('zmin'); this.cLabMax = h('div.v.mono'); this.cLabMin = h('div.v.mono');
    this.cOn = h('input', { type: 'checkbox', checked: V.zclip, id: 'zclip-on', onchange: (e) => { setUI('view', 'zclip', e.target.checked); this.syncClip(); this.v.invalidate(); bus.emit('view:sync'); } });
    this.clip = h('div.vp-clip', h('label', { for: 'zclip-on', title: t('clip.tip') }, this.cOn, h('span', t('clip.title'))), this.cLabMax, h('div.sl', this.cMax, this.cMin), this.cLabMin);
    bus.on('view:sync', () => { this.cOn.checked = UI.view.zclip; this.cMax.value = UI.view.zmax * 1000; this.cMin.value = UI.view.zmin * 1000; this.syncClip(); });
    this.syncClip();
  }
  syncClip() {
    const V = UI.view, z = this.v.zRange(), on = V.zclip; this.clip.classList.toggle('off', !on); this.cMax.disabled = this.cMin.disabled = !on;
    this.cLabMax.textContent = (z[0] + V.zmax * (z[1] - z[0])).toFixed(2); this.cLabMin.textContent = (z[0] + V.zmin * (z[1] - z[0])).toFixed(2);
  }

  // ------------------------------------------------------------------ trajectory scrubber
  buildScrub() {
    this.sPlay = h('button.iconbtn', { title: t('traj.play'), 'aria-label': t('traj.play'), onclick: () => this.togglePlay() }, icon('play', 14));
    this.sRange = h('input', { type: 'range', min: 0, max: 0, value: 0, 'aria-label': t('traj.scrub'), oninput: (e) => this.setFrame(+e.target.value) });
    this.sInfo = h('span.mono.info'); this.sOff = h('button.iconbtn', { title: t('traj.clear'), onclick: () => { this.setFrame(null); } }, icon('x', 14));
    this.scrub = h('div.vp-scrub', { hidden: true }, this.sPlay, this.sRange, this.sInfo, this.sOff);
  }
  /** time of frame i relative to the first stamp (backend may deliver absolute stamps) */
  rel(T, i) { return T.stamps_s ? T.stamps_s[i] - T.stamps_s[0] : 0; }
  onTraj(tr) { this.scrub.hidden = !tr; if (!tr) return; this.sRange.max = tr.positions.length - 1; this.sRange.value = 0; this.sInfo.textContent = t('traj.hint', { n: tr.n ?? tr.positions.length, len: (tr.length_m ?? 0).toFixed(1) }); }
  setFrame(i) {
    this.v.setTrajFrame(i); const T = this.v.traj; if (i == null || !T) { this.sInfo.textContent = T ? t('traj.hint', { n: T.positions.length, len: (T.length_m ?? 0).toFixed(1) }) : ''; this.stop(); return; }
    this.sRange.value = i; const p = T.positions[i]; this.sInfo.textContent = `#${i}/${T.positions.length - 1} · t=${this.rel(T, i).toFixed(2)} s · ${p.map((x) => x.toFixed(2)).join(', ')}`;
  }
  onTrajHover(i) { if (i >= 0 && this.v.traj && this.v.frameIdx == null) { const T = this.v.traj, p = T.positions[i]; this.sInfo.textContent = `${t('traj.hover')} #${i} · t=${this.rel(T, i).toFixed(2)} s · ${p.map((x) => x.toFixed(2)).join(', ')}`; } }
  togglePlay() { this.playing ? this.stop() : this.play(); }
  play() {
    const T = this.v.traj; if (!T) return; this.playing = true; setChildren(this.sPlay, icon('pause', 14)); let i = +this.sRange.value >= T.positions.length - 1 ? 0 : +this.sRange.value, t0 = performance.now(), s0 = this.rel(T, i);
    const tick = () => {
      if (!this.playing) return; const el = (performance.now() - t0) / 1000 + s0; const S_ = T.stamps_s;
      if (S_) { while (i < S_.length - 1 && this.rel(T, i) < el) i++; } else i++;
      if (i >= T.positions.length - 1) { this.setFrame(T.positions.length - 1); this.stop(); return; }
      this.setFrame(i); this.timer = requestAnimationFrame(tick);
    }; this.timer = requestAnimationFrame(tick);
  }
  stop() { this.playing = false; cancelAnimationFrame(this.timer); setChildren(this.sPlay, icon('play', 14)); }

  // ------------------------------------------------------------------ measurement labels (called after each render)
  frame() {
    const v = this.v, seen = new Set(), items = [...v.meas.list];
    if (this.preview) items.push({ id: '__prev', a: this.preview.a, b: this.preview.b, prev: true });
    const tmp = [0, 0, 0];
    for (const m of items) {
      seen.add(m.id); let el = this.labels.get(m.id);
      if (!el) { el = h('div.mlabel.mono', { onclick: () => bus.emit('measure:select', m.id) }); this.labels.set(m.id, el); this.labelLayer.append(el); }
      const mid = [(m.a[0] + m.b[0]) / 2, (m.a[1] + m.b[1]) / 2, (m.a[2] + m.b[2]) / 2]; v.project(mid, tmp);
      el.style.display = tmp[2] ? '' : 'none'; el.style.transform = `translate(${tmp[0].toFixed(1)}px,${tmp[1].toFixed(1)}px) translate(-50%,-130%)`;
      el.classList.toggle('sel', m.id === v.meas.sel); el.classList.toggle('prev', !!m.prev);
      const d = m.distance_m ?? Math.hypot(m.a[0] - m.b[0], m.a[1] - m.b[1], m.a[2] - m.b[2]);
      const pi = m.prev ? null : pickInfo(m), txt = (m.label ? m.label + ': ' : '') + (m.pending ? '…' : fmtLen(d)), key = txt + (m.id === v.meas.sel) + (pi ? pi.text : '') + d.toFixed(5);
      el.classList.toggle('approx', !!pi && pi.kind === 'warn'); el.classList.toggle('pend', !!pi && !!pi.spin);
      if (el._t !== key) {
        el._t = key;
        const dx = m.b[0] - m.a[0], dy = m.b[1] - m.a[1], dz = m.b[2] - m.a[2];
        setChildren(el, h('b', txt), pi && h('small.pk.' + pi.kind, (pi.spin ? '⟳ ' : '') + pi.text), (m.id === v.meas.sel || m.prev) && h('small', `Δx ${dx.toFixed(4)} Δy ${dy.toFixed(4)} Δz ${dz.toFixed(4)}`));
      }
    }
    for (const [id, el] of this.labels) if (!seen.has(id)) { el.remove(); this.labels.delete(id); }
  }
}
