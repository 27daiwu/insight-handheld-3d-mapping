"""P1.7 R2 — weighted / exposure-normalised vertex re-colouring of a vertex-coloured mesh from RGB keyframes (additional file only) + held-out validation.

NOT part of the default pipeline (the P1.7 R2 validation decides whether it is worth wiring in; see work/p17/reports/R2/REPORT.md).
The base mesh is only READ; the output is ``mesh_recolor.ply`` (same geometry, new vertex colours) + ``mesh_recolor.manifest.json``
(``p16.manifest.v1``: base sha256 + parameters).

Observation model.  Every (vertex, key-frame) pair that is visible (depth test against the occluder scene, incidence cos >= ``min_cos``, range, border) gives
one colour sample from the half-resolution RGB image at the vertex projection (bilinear; optionally from a Gaussian-pre-filtered copy whose sigma is
``prefilter_k`` x the pixel footprint of one vertex cell, so that a 1 cm vertex colour is an area average instead of an aliased point sample).
Components (each can be switched off for the ablation, ``ABLATIONS``):

``cos``         weight cos(incidence)^cos_pow                    (oblique views carry foreshortened, smeared texture)
``dist``        weight 1/max(z, 0.3 m)                           (pixel footprint grows with range)
``sharp_frame`` weight clip(s_f, .25, 1.5), s_f = frame sharpness / median over the +-``window`` neighbouring key-frames; the frame sharpness is the median
                of the local (11x11 box of |Laplacian|) sharpness at the frame's own observation pixels, so image content cancels in the ratio
``drop_blur``   frames with s_f < ``blur_frac`` are discarded (motion blur)
``sharp_local`` per observation weight clip((lap+1)/(mean lap of that vertex over all its observations+1), .25, 1.6)^local_gamma
``exposure``    per-frame, per-channel gain g_f = median_v log(sample / consensus) (robust, over vertices seen by >= 3 frames), iterated ``gain_iters`` times,
                clipped to ``gain_clip`` and normalised to unit geometric mean over frames; samples are divided by g_f
``robust``      Huber IRLS around the current estimate (``huber_k`` x ``huber_sigma`` grey levels), ``robust_iters`` passes (suppresses ghosting / dynamic objects)
``prefilter``   area-average sampling described above

Optional ``densify`` (off): adaptive conforming 1->4 / 1->3 / 1->2 midpoint subdivision of the faces whose recoloured vertex colours vary strongly (geometry is
unchanged, flat midpoints), then re-colouring on the finer vertices (changes the triangle count).

CLI:
  python -m insight_mapping.p16.recolor run  --mesh <mesh.ply> --cache <extracted dir> --traj <trajectory.csv> --out <dir> [--box x0,y0,z0,x1,y1,z1] [--params '{...}']
  python -m insight_mapping.p16.recolor eval --mesh ... --cache ... --traj ... --box ... [--plane nx,ny,nz,d,band] --out <dir> --name <n>   (held-out validation incl. ablations)
"""
from __future__ import annotations

import argparse
import json
import time
from dataclasses import dataclass, asdict, field
from pathlib import Path

import cv2
import numpy as np

from . import common as Cm
from . import uvtex as U
from ..p15 import meshq_topo as T

LEVEL_SIGMAS = (0.0, 0.75, 1.5, 3.0)       # pre-filter levels (sigma in px of the sampled image)


@dataclass
class RecolorParams:
    # geometry / observation gates
    scale: float = 0.5                  # image scale sampled (0.5 = the half resolution used by P1.4 colouring / P1.5 recolor)
    min_cos: float = 0.3
    min_range: float = 0.35
    max_range: float = 3.2
    border_px: float = 4.0
    vis_tol: tuple = (0.02, 0.015)
    stride: int = 1                     # key-frame stride when ``frames`` is not given
    # components (defaults = the best configuration of the R2 validation: exposure + robust; ``preset('all')`` switches everything on)
    cos: bool = False
    cos_pow: float = 2.0
    dist: bool = False
    sharp_frame: bool = False
    drop_blur: bool = False
    blur_frac: float = 0.5
    window: int = 7
    sharp_local: bool = False
    local_gamma: float = 1.0
    exposure: bool = True
    gain_iters: int = 2
    gain_clip: tuple = (0.6, 1.6)
    robust: bool = True
    huber_k: float = 1.5
    huber_sigma: float = 12.0
    robust_iters: int = 2
    prefilter: bool = False
    prefilter_k: float = 0.3
    # optional densification
    densify: str = "off"                # off | adaptive | all
    densify_frac: float = 0.3           # adaptive: fraction of faces (highest colour variation) that are subdivided
    # memory
    chunk_vertices: int = 150_000       # observations of one chunk are held in RAM: measured peak RSS ~320 B per observation (scale_test: 57 M obs -> 18 GB)
    vertex_spacing_mm: float | None = None


COMPONENTS = ("cos", "dist", "sharp_frame", "drop_blur", "sharp_local", "exposure", "robust", "prefilter")


def preset(name: str, **kw) -> RecolorParams:
    """'all' | 'none' | '<component>' (that component alone) | 'no_<component>' (all but that component)"""
    if name == "all":
        on = set(COMPONENTS)
    elif name == "none":
        on = set()
    elif name.startswith("no_"):
        on = set(COMPONENTS) - {name[3:]}
    else:
        on = set(name.split("+"))          # 'a+b' = exactly these components
    d = {c: (c in on) for c in COMPONENTS}
    d.update(kw)
    return RecolorParams(**d)


# ------------------------------------------------------------------------------------------------ observations
class Obs:
    """Concatenated observations of one vertex chunk: vid (index into the chunk), fid (local frame slot), colour levels (n,4,3) RGB 0..255 float16, cos, z, lap."""

    def __init__(self):
        self.vid, self.fid, self.col, self.cos, self.z, self.lap = [], [], [], [], [], []
        self.nframes = 0
        self.frame_lap = []
        self.frame_ids = []

    def add(self, k, vid, col, cs, z, lap, frame_id):
        self.vid.append(vid.astype(np.int32)); self.fid.append(np.full(len(vid), k, np.int32)); self.col.append(col.astype(np.float16))
        self.cos.append(cs.astype(np.float32)); self.z.append(z.astype(np.float32)); self.lap.append(lap.astype(np.float32))
        self.frame_lap.append(float(np.median(lap)) if len(lap) >= 50 else np.nan)
        self.frame_ids.append(frame_id)

    def finish(self):
        self.vid = np.concatenate(self.vid) if self.vid else np.zeros(0, np.int32)
        self.fid = np.concatenate(self.fid) if self.fid else np.zeros(0, np.int32)
        self.col = np.concatenate(self.col) if self.col else np.zeros((0, 4, 3), np.float16)
        self.cos = np.concatenate(self.cos) if self.cos else np.zeros(0, np.float32)
        self.z = np.concatenate(self.z) if self.z else np.zeros(0, np.float32)
        self.lap = np.concatenate(self.lap) if self.lap else np.zeros(0, np.float32)
        self.frame_lap = np.asarray(self.frame_lap, np.float64)
        self.nframes = len(self.frame_ids)
        return self

    @property
    def n(self):
        return len(self.vid)


def _levels(img_bgr):
    """4 pre-filtered copies (BGR float32) of the sampled image."""
    out = [img_bgr.astype(np.float32)]
    for s in LEVEL_SIGMAS[1:]:
        out.append(cv2.GaussianBlur(img_bgr, (0, 0), s).astype(np.float32))
    return out


def _remap(img, u, v):
    n = len(u)
    w = 2048
    rows = -(-n // w)
    m1 = np.zeros(rows * w, np.float32); m2 = np.zeros(rows * w, np.float32)
    m1[:n] = u; m2[:n] = v
    return cv2.remap(img, m1.reshape(rows, w), m2.reshape(rows, w), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).reshape(-1, img.shape[2] if img.ndim == 3 else 1)[:n]


def build_obs(Vc, Nc, views, occ: Cm.Scene, p: RecolorParams, log=print, need_levels=True) -> Obs:
    """Observations of the vertices ``Vc`` (n,3) with normals ``Nc`` in ``views`` (list of uvtex.View at the sampling scale; the occluder depth buffer is cast per view)."""
    ob = Obs()
    Vc32 = np.asarray(Vc, np.float32)
    Nc32 = np.asarray(Nc, np.float32)
    lo, hi = Vc32.min(0) - p.max_range, Vc32.max(0) + p.max_range
    t0 = time.time()
    for k, v in enumerate(views):
        if np.any(v.centre < lo) or np.any(v.centre > hi):
            ob.add(k, np.zeros(0, np.int32), np.zeros((0, 4, 3)), np.zeros(0), np.zeros(0), np.zeros(0), v.idx)
            continue
        Tcw = v.T_cw
        R = Tcw[:3, :3].astype(np.float32); t = Tcw[:3, 3].astype(np.float32)
        Q = Vc32 @ R.T + t
        z = Q[:, 2]
        zs = np.where(z > 1e-3, z, 1.0)
        u = Q[:, 0] / zs * float(v.K[0, 0]) + float(v.K[0, 2]); w_ = Q[:, 1] / zs * float(v.K[1, 1]) + float(v.K[1, 2])
        ok = (z > p.min_range) & (z < p.max_range) & (u >= p.border_px) & (u < v.W - 1 - p.border_px) & (w_ >= p.border_px) & (w_ < v.H - 1 - p.border_px)
        sel = np.nonzero(ok)[0]
        if not len(sel):
            ob.add(k, np.zeros(0, np.int32), np.zeros((0, 4, 3)), np.zeros(0), np.zeros(0), np.zeros(0), v.idx); continue
        ray = v.centre.astype(np.float32) - Vc32[sel]
        dist = np.linalg.norm(ray, axis=1)
        cs = np.abs(np.einsum("ij,ij->i", Nc32[sel], ray)) / np.maximum(dist, 1e-6)
        g = cs >= p.min_cos
        sel = sel[g]; cs = cs[g]
        if not len(sel):
            ob.add(k, np.zeros(0, np.int32), np.zeros((0, 4, 3)), np.zeros(0), np.zeros(0), np.zeros(0), v.idx); continue
        zb = occ.cast(v.K, v.T_wc, v.W, v.H)["z"]
        ui = np.round(u[sel]).astype(int); vi = np.round(w_[sel]).astype(int)
        vis = np.abs(zb[vi, ui] - z[sel]) < p.vis_tol[0] + p.vis_tol[1] * z[sel]
        sel = sel[vis]; cs = cs[vis]
        if not len(sel):
            ob.add(k, np.zeros(0, np.int32), np.zeros((0, 4, 3)), np.zeros(0), np.zeros(0), np.zeros(0), v.idx); continue
        img = v.image()
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
        lap = cv2.boxFilter(np.abs(cv2.Laplacian(cv2.GaussianBlur(gray, (0, 0), 0.8), cv2.CV_32F)), -1, (11, 11))
        uu = u[sel].astype(np.float32); vv = w_[sel].astype(np.float32)
        lv = lap[np.clip(np.round(vv).astype(int), 0, v.H - 1), np.clip(np.round(uu).astype(int), 0, v.W - 1)]
        imgs = _levels(img) if need_levels else [img.astype(np.float32)]
        col = np.zeros((len(sel), 4, 3), np.float32)
        for li, im in enumerate(imgs):
            col[:, li] = _remap(im, uu, vv)[:, ::-1]               # BGR -> RGB
        for li in range(len(imgs), 4):
            col[:, li] = col[:, 0]
        ob.add(k, sel, col, cs, z[sel], lv, v.idx)
        if (k + 1) % 100 == 0:
            log(f"  observations {k + 1}/{len(views)} frames, {sum(len(a) for a in ob.vid) / 1e6:.2f} M obs ({time.time() - t0:.0f}s)")
    return ob.finish()


# ------------------------------------------------------------------------------------------------ solving
def _frame_sharp(ob: Obs, window):
    """s_f = frame lap / median of the +-window neighbouring frames (nan frames ignored); frames without a statistic get 1."""
    fl = ob.frame_lap
    n = len(fl)
    s = np.ones(n)
    for i in range(n):
        if not np.isfinite(fl[i]):
            continue
        w = fl[max(i - window, 0): i + window + 1]
        w = w[np.isfinite(w)]
        s[i] = fl[i] / max(np.median(w), 1e-6) if len(w) >= 3 else 1.0
    return s


def _wmean(vid, w, col, nv):
    num = np.zeros((nv, 3)); den = np.bincount(vid, weights=w, minlength=nv)
    for c in range(3):
        num[:, c] = np.bincount(vid, weights=w * col[:, c], minlength=nv)
    return num / np.maximum(den, 1e-12)[:, None], den


def solve(ob: Obs, nv: int, p: RecolorParams, spacing_mm: float, F_px: float, C0=None, collect=None):
    """-> colours (nv,3) float32 0..1 RGB (vertices without usable observations: C0 or mid-grey), observed bool (nv,), info."""
    info = {"observations": int(ob.n), "frames": int(ob.nframes)}
    if ob.n == 0:
        out = np.full((nv, 3), 0.5, np.float32) if C0 is None else np.asarray(C0, np.float32).copy()
        return out, np.zeros(nv, bool), info
    vid, fid = ob.vid, ob.fid
    w = np.ones(ob.n)
    if p.cos:
        w *= np.maximum(ob.cos.astype(np.float64), 1e-3) ** p.cos_pow
    if p.dist:
        w /= np.maximum(ob.z.astype(np.float64), 0.3)
    sf = _frame_sharp(ob, p.window)
    keep = np.ones(ob.n, bool)
    if p.sharp_frame:
        w *= np.clip(sf, 0.25, 1.5)[fid]
    if p.drop_blur:
        bad = sf < p.blur_frac
        keep &= ~bad[fid]
        info["frames_dropped_blur"] = int(bad.sum())
        info["observations_dropped_blur"] = int((~keep).sum())
    if p.sharp_local:
        lsum = np.bincount(vid, weights=ob.lap, minlength=nv); cnt = np.bincount(vid, minlength=nv)
        lmean = lsum / np.maximum(cnt, 1)
        rel = np.clip((ob.lap + 1.0) / (lmean[vid] + 1.0), 0.25, 1.6)
        w *= rel ** p.local_gamma
    # sampled colour: level interpolation by cell footprint
    if p.prefilter:
        cell_px = spacing_mm * 1e-3 * F_px / np.maximum(ob.z.astype(np.float64), 0.2)
        sig = np.clip(p.prefilter_k * cell_px, 0, LEVEL_SIGMAS[-1])
        lv = np.interp(sig, LEVEL_SIGMAS, np.arange(len(LEVEL_SIGMAS)))
        l0 = np.minimum(np.floor(lv).astype(int), len(LEVEL_SIGMAS) - 2); fr = (lv - l0)[:, None]
        ii = np.arange(ob.n)
        col = ob.col[ii, l0].astype(np.float32) * (1 - fr) + ob.col[ii, l0 + 1].astype(np.float32) * fr
        info["prefilter_sigma_px_median"] = float(np.median(sig))
    else:
        col = ob.col[:, 0].astype(np.float32)
    col = col.astype(np.float64)
    wk = w * keep
    mu, den = _wmean(vid, wk, col, nv)
    nobs_v = np.bincount(vid, weights=keep.astype(np.float64), minlength=nv)
    gains = np.ones((ob.nframes, 3))
    if p.exposure:
        multi = (nobs_v >= 3)[vid] & keep
        order = np.argsort(fid, kind="stable")
        starts = np.searchsorted(fid[order], np.arange(ob.nframes + 1))
        for it in range(p.gain_iters):
            cur = np.clip(col / gains[fid], 0, 255)
            lg = np.log(cur + 4.0) - np.log(mu[vid] + 4.0)            # residual log gain of every observation w.r.t. the consensus
            inc = np.zeros((ob.nframes, 3)); have = np.zeros(ob.nframes, bool)
            for f in range(ob.nframes):
                idx = order[starts[f]:starts[f + 1]]
                idx = idx[multi[idx]]
                if len(idx) >= 200:
                    inc[f] = np.median(lg[idx], axis=0); have[f] = True
            lgn = np.log(gains) + inc
            if have.any():
                lgn -= lgn[have].mean(0)                               # unit geometric mean over the frames with an estimate
            gains = np.clip(np.exp(lgn), p.gain_clip[0], p.gain_clip[1])
            mu, den = _wmean(vid, wk, np.clip(col / gains[fid], 0, 255), nv)
        col = np.clip(col / gains[fid], 0, 255)
        info["gain_range"] = [float(gains.min()), float(gains.max())]; info["gain_std"] = float(gains.std(0).mean())
    if p.robust:
        for it in range(p.robust_iters):
            dev = np.linalg.norm(col - mu[vid], axis=1)
            k_ = p.huber_k * p.huber_sigma
            mu, den = _wmean(vid, wk * np.where(dev < k_, 1.0, k_ / np.maximum(dev, 1e-6)), col, nv)
    obs_mask = den > 0
    out = np.zeros((nv, 3), np.float32)
    out[obs_mask] = np.clip(mu[obs_mask] / 255.0, 0, 1).astype(np.float32)
    if C0 is not None:
        out[~obs_mask] = np.asarray(C0, np.float32)[~obs_mask]
    else:
        out[~obs_mask] = 0.5
    info["vertices_observed_fraction"] = float(obs_mask.mean())
    info["views_per_vertex_median"] = float(np.median(nobs_v[obs_mask])) if obs_mask.any() else 0.0
    if collect is not None:
        collect["gains"] = gains; collect["frame_sharp"] = sf
    return out, obs_mask, info


# ------------------------------------------------------------------------------------------------ densification
def subdivide(V, F, face_mask):
    """Conforming midpoint subdivision: every edge of a selected face is split; faces with 3/2/1 split edges become 4/3/2 triangles. -> V2, F2, orig_face (n2,), parents (n_new,2) = the two original vertices each new midpoint lies between"""
    nF = len(F)
    e = np.stack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]], 1)                 # (nF,3,2) edge k = (v_k, v_k+1)
    lo = np.minimum(e[..., 0], e[..., 1]); hi = np.maximum(e[..., 0], e[..., 1])
    key = lo.astype(np.int64) * (int(F.max()) + 1) + hi
    split_face_edges = np.repeat(face_mask[:, None], 3, 1)
    uk, inv = np.unique(key.ravel(), return_inverse=True)
    es = np.zeros(len(uk), bool)
    es[inv[split_face_edges.ravel()]] = True
    s = es[inv].reshape(nF, 3)
    first = np.zeros(len(uk), np.int64)
    first[inv] = np.arange(nF * 3)
    ea = F.ravel()[first]                                                          # first vertex of the representative edge
    eb = np.roll(F, -1, axis=1).ravel()[first]
    mid_id = np.full(len(uk), -1, np.int64)
    sp = np.nonzero(es)[0]
    mid_id[sp] = len(V) + np.arange(len(sp))
    V2 = np.concatenate([V, 0.5 * (V[ea[sp]] + V[eb[sp]])])
    m = mid_id[inv].reshape(nF, 3)
    nsp = s.sum(1)
    out, orig = [], []
    z0 = nsp == 0
    out.append(F[z0]); orig.append(np.nonzero(z0)[0])
    i3 = np.nonzero(nsp == 3)[0]
    if len(i3):
        a, b, c = F[i3, 0], F[i3, 1], F[i3, 2]; m0, m1, m2 = m[i3, 0], m[i3, 1], m[i3, 2]
        for tri in (np.stack([a, m0, m2], 1), np.stack([m0, b, m1], 1), np.stack([m2, m1, c], 1), np.stack([m0, m1, m2], 1)):
            out.append(tri); orig.append(i3)
    i1 = np.nonzero(nsp == 1)[0]
    if len(i1):
        k = s[i1].argmax(1)
        r = np.stack([F[i1, (k + j) % 3] for j in range(3)], 1)                   # split edge = (r0, r1)
        mm = m[i1, k]
        out.append(np.stack([r[:, 0], mm, r[:, 2]], 1)); orig.append(i1)
        out.append(np.stack([mm, r[:, 1], r[:, 2]], 1)); orig.append(i1)
    i2 = np.nonzero(nsp == 2)[0]
    if len(i2):
        u = (~s[i2]).argmax(1)                                                    # unsplit edge index
        a = F[i2, (u + 1) % 3]; b = F[i2, (u + 2) % 3]; c = F[i2, u]
        m_ab = m[i2, (u + 1) % 3]; m_bc = m[i2, (u + 2) % 3]
        out.append(np.stack([m_ab, b, m_bc], 1)); orig.append(i2)
        out.append(np.stack([a, m_ab, m_bc], 1)); orig.append(i2)
        out.append(np.stack([a, m_bc, c], 1)); orig.append(i2)
    F2 = np.concatenate(out).astype(np.int64)
    return V2, F2, np.concatenate(orig), np.stack([ea[sp], eb[sp]], 1)


def face_texture(F, C):
    """max over the 3 vertex pairs of the colour distance (0..255 RGB) = texture strength of every face"""
    c = C * 255.0
    d = [np.linalg.norm(c[F[:, a]] - c[F[:, b]], axis=1) for a, b in ((0, 1), (1, 2), (2, 0))]
    return np.maximum(np.maximum(d[0], d[1]), d[2])


# ------------------------------------------------------------------------------------------------ production API
def make_views(sess: Cm.Session, frames, scale):
    K, W, H = sess.K_rgb(scale)
    return [U.View(int(i), K, sess.T_wc_rgb[i], W, H, (lambda i=int(i): sess.rgb_image(i, scale))) for i in frames]


def recolor(V, F, C0, sess: Cm.Session, frames=None, params: RecolorParams | None = None, occ: Cm.Scene | None = None, log=print, collect=None):
    """Re-colour the vertices of (V, F) from the RGB key-frames ``frames`` (local indices into ``sess``; default every ``params.stride``-th).

    V (n,3) float64/32, F (m,3) int, C0 (n,3) float32 0..1 (fallback for unobserved vertices; may be None) -> (colours (n,3) float32 0..1 RGB, info dict)
    ``occ`` = ray-casting scene used for the visibility test (default: the mesh itself).  Vertices are processed in spatial chunks of ``params.chunk_vertices``.
    With ``params.densify != 'off'`` the returned mesh differs: use ``recolor_mesh``."""
    p = params or RecolorParams()
    V = np.asarray(V, np.float64)
    F = np.asarray(F, np.int64)
    if frames is None:
        frames = np.arange(0, len(sess.rgb_idx), p.stride)
    frames = np.asarray(frames)
    occ = occ or Cm.Scene(V, F)
    N = T.vertex_normals(V, F)
    e = np.linalg.norm(V[F[:, 0]] - V[F[:, 1]], axis=1)
    spacing = float(np.median(e) * 1e3) if p.vertex_spacing_mm is None else p.vertex_spacing_mm
    views = make_views(sess, frames, p.scale)
    F_px = float(views[0].K[0, 0])
    out = np.zeros((len(V), 3), np.float32)
    seen = np.zeros(len(V), bool)
    infos = []
    t0 = time.time()
    ax = int(np.argmax(np.ptp(V, axis=0)))
    order = np.argsort(V[:, ax], kind="stable")
    nch = max(1, int(np.ceil(len(V) / p.chunk_vertices)))
    need_levels = p.prefilter
    for ci, vsel in enumerate(np.array_split(order, nch)):
        ob = build_obs(V[vsel], N[vsel], views, occ, p, log, need_levels)
        col, om, inf = solve(ob, len(vsel), p, spacing, F_px, None if C0 is None else np.asarray(C0)[vsel], collect=collect if nch == 1 else None)
        out[vsel] = col; seen[vsel] = om
        inf["chunk"] = ci; infos.append({k: v for k, v in inf.items() if not k.startswith("_")})
        log(f"recolor chunk {ci + 1}/{nch}: {inf['observations'] / 1e6:.2f} M obs, observed {inf['vertices_observed_fraction']:.3f} ({time.time() - t0:.0f}s)")
    info = {"seconds": time.time() - t0, "vertices": int(len(V)), "frames": int(len(frames)), "spacing_mm": spacing, "observations": int(sum(i["observations"] for i in infos)),
            "vertices_observed_fraction": float(seen.mean()), "chunks": infos}
    return out, info


def recolor_mesh(V, F, C0, sess, frames=None, params: RecolorParams | None = None, occ=None, log=print):
    """Like ``recolor`` but honouring ``params.densify``. -> (V2, F2, C2, info)"""
    p = params or RecolorParams()
    occ = occ or Cm.Scene(V, F)
    C1, info = recolor(V, F, C0, sess, frames, p, occ, log)
    if p.densify == "off":
        return np.asarray(V), np.asarray(F), C1, info
    tex = face_texture(F, C1)
    mask = np.ones(len(F), bool) if p.densify == "all" else tex >= np.quantile(tex, 1 - p.densify_frac)
    V2, F2, _, par = subdivide(np.asarray(V, np.float64), np.asarray(F, np.int64), mask)
    C0_2 = np.concatenate([C1, 0.5 * (C1[par[:, 0]] + C1[par[:, 1]])]).astype(np.float32)      # fallback for unobserved vertices: the coarse recolour
    p2 = RecolorParams(**{**asdict(p), "densify": "off", "vertex_spacing_mm": info["spacing_mm"]})
    C2, info2 = recolor(V2, F2, C0_2, sess, frames, p2, occ, log)
    info["densify"] = {"mode": p.densify, "faces_selected": int(mask.sum()), "triangles_before": int(len(F)), "triangles_after": int(len(F2)), "vertices_after": int(len(V2)), "second_pass": info2}
    return V2, F2, C2, info


def write_recolor(mesh_in, out_dir, cache_dir, traj_csv, params: RecolorParams | None = None, box=None, plane=None, frames=None, log=print):
    """CLI/pipeline helper: read ``mesh_in`` (never modified), write ``out_dir/mesh_recolor.ply`` + ``mesh_recolor.manifest.json`` (base sha256 + params)."""
    p = params or RecolorParams()
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    V, F, C = Cm.load_mesh(mesh_in, colors=True)
    occ = None
    if box is not None:
        Vp, Fp, Cp, fi = U.extract_patch(V, F, C, box, plane)
        cen = V[F].mean(1)
        m = np.all((cen >= np.array(box[:3]) - 3.5) & (cen <= np.array(box[3:]) + 3.5), axis=1)
        occ = Cm.Scene(V, F[m])
        V, F, C = Vp, Fp, Cp
    sess = Cm.Session(cache_dir, traj_csv)
    V2, F2, C2, info = recolor_mesh(V, F, C, sess, frames, p, occ, log)
    ply = out / "mesh_recolor.ply"
    Cm.save_mesh(ply, V2, F2, C2)
    man = Cm.write_manifest(out / "mesh_recolor.manifest.json", mesh_in, {"mesh_recolor": ply}, {"params": asdict(p), "box": box, "plane": plane}, "p16.recolor.write_recolor", extra={"info": Cm.jsonable(info)})
    return info, man


# ------------------------------------------------------------------------------------------------ held-out evaluation
def _mask_for(rt_scene: Cm.Scene, occ: Cm.Scene, v):
    r = rt_scene.cast(v.K, v.T_wc, v.W, v.H)
    hit = r["hit"]
    if hit.mean() < 0.004:
        return None, r
    zb = occ.cast(v.K, v.T_wc, v.W, v.H)["z"]
    ok = hit & (np.abs(zb - r["z"]) < 0.015 + 0.01 * r["z"])
    zz = np.where(hit, r["z"], 0).astype(np.float32)
    jump = (cv2.dilate(zz, np.ones((3, 3), np.uint8)) - cv2.erode(np.where(hit, zz, 9e3).astype(np.float32), np.ones((3, 3), np.uint8))) > 0.02 * np.maximum(zz, 0.3)
    ok &= ~(cv2.dilate((jump | ~hit).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0)
    return ok, r


def _render(scene: Cm.Scene, r, C):
    h = r["hit"]
    tri = scene.F[r["tri"][h]]
    b1, b2 = r["b1"][h], r["b2"][h]; b0 = 1 - b1 - b2
    col = np.zeros(h.shape + (3,), np.float32)
    col[h] = (b0[:, None] * C[tri[:, 0]] + b1[:, None] * C[tri[:, 1]] + b2[:, None] * C[tri[:, 2]]) * 255.0
    return col


def fast_metrics(rgb, img_bgr, ok):
    """grey PSNR / SSIM raw and after ONE scalar gain per frame (median ratio), per-channel gain-corrected RGB PSNR, gradient-magnitude ratios (render/image). Crop to the mask bbox."""
    ys, xs = np.nonzero(ok)
    if len(ys) < 3000:
        return None
    y0, y1, x0, x1 = max(ys.min() - 8, 0), ys.max() + 9, max(xs.min() - 8, 0), xs.max() + 9
    m = ok[y0:y1, x0:x1]
    r = np.clip(rgb[y0:y1, x0:x1], 0, 255)
    im = img_bgr[y0:y1, x0:x1, ::-1].astype(np.float32)
    gi = cv2.cvtColor(img_bgr[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY).astype(np.float32)
    gr = cv2.cvtColor(r.astype(np.uint8)[:, :, ::-1], cv2.COLOR_BGR2GRAY).astype(np.float32)
    psnr = lambda a, b: float(10 * np.log10(255 ** 2 / max(float(((a - b)[m] ** 2).mean()), 1e-6)))
    gain = float(np.median(gi[m]) / max(np.median(gr[m]), 1.0))
    grc = np.clip(gr * gain, 0, 255)
    gch = np.median(im[m], axis=0) / np.maximum(np.median(r[m], axis=0), 1.0)
    rc = np.clip(r * gch, 0, 255)
    mse_rgb = float(((rc - im)[m] ** 2).mean())
    ga, gb = U._gradmag(gr), U._gradmag(gi)
    return {"psnr": psnr(gr, gi), "ssim": U._ssim(gr, gi, m), "psnr_gc": psnr(grc, gi), "ssim_gc": U._ssim(grc, gi, m),
            "psnr_rgb_gc": float(10 * np.log10(255 ** 2 / max(mse_rgb, 1e-6))), "gain": gain,
            "grad_ratio": float(np.median(ga[m]) / max(np.median(gb[m]), 1e-6)), "grad_p90_ratio": float(np.percentile(ga[m], 90) / max(np.percentile(gb[m], 90), 1e-6)),
            "grad_mean_ratio": float(ga[m].mean() / max(gb[m].mean(), 1e-6)),
            "grad_top_ratio": float(ga[m & (gb >= np.percentile(gb[m], 90))].mean() / max(gb[m & (gb >= np.percentile(gb[m], 90))].mean(), 1e-6)),   # sharpness where the IMAGE has structure
            "pixels": int(m.sum())}


def p15_literal(V, F, C0, patch_vid, occ_V, occ_F, occ_C, cache_dir, traj_csv, train, exposure_comp=False, log=print):
    """The REAL P1.5 ``meshq_photo.recolor`` (defaults: stride 1, cos^2 x frame-sharpness x 1/z x border ramp, 2-pass Huber) on the TRAINING frames only, run on the
    occluder sub-mesh but visibility-restricted to the patch vertices.  patch_vid: indices of the patch vertices in the sub-mesh. -> colours of the patch vertices."""
    from ..p15 import meshq_photo as P
    ph = P.Photo(occ_V, occ_F, occ_C, cache_dir, traj_csv, scale=0.5, log=log)
    ph.frames = ph.frames[train]; ph.T_wc = ph.T_wc[train]; ph.stamps = ph.stamps[train]
    orig = ph.visible_samples
    ph.visible_samples = lambda i, z_img, vis_tol=0.02, min_cos=0.25, border=4, idx=None: orig(i, z_img, vis_tol, min_cos, border, idx=patch_vid)
    col, info = P.recolor(ph, stride=1, exposure_comp=exposure_comp, log=lambda *a: None)
    return col[patch_vid], info


ABLATIONS = ["none"] + list(COMPONENTS) + ["all"] + ["no_" + c for c in COMPONENTS] + ["exposure+robust", "exposure+robust+prefilter", "exposure+robust+cos"]


def _clusters(frames):
    """block id of each held-out frame (consecutive indices within 4 = same block)"""
    f = np.asarray(frames)
    return np.concatenate([[0], np.cumsum(np.diff(f) > 4)])


def eval_patch(mesh_ply, cache_dir, traj_csv, box, out_dir, name, plane=None, ablations=ABLATIONS, extra_methods=(), uvp: U.UVParams | None = None, log=print, split_seed=0):
    """Held-out validation on one patch.  Training / held-out frames from ``uvtex.choose_frames`` (same split as the P1.6 UV experiments); every method uses ONLY the
    training frames except ``current`` (the P1.4 colours in the base mesh, which used ALL frames -> leaky, favourable to the baseline)."""
    uvp = uvp or U.UVParams()
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    t_all = time.time()
    V, F, C = Cm.load_mesh(mesh_ply, colors=True)
    Vp, Fp, Cp, fi = U.extract_patch(V, F, C, box, plane)
    cen = V[F].mean(1)
    mocc = np.all((cen >= np.array(box[:3]) - uvp.occluder_margin) & (cen <= np.array(box[3:]) + uvp.occluder_margin), axis=1)
    occ = Cm.Scene(V, F[mocc])
    sess = Cm.Session(cache_dir, traj_csv)
    train, hold, finfo = U.choose_frames(sess, Vp.mean(0), uvp)
    log(f"{name}: patch {len(Fp)} tris; frames {finfo}")
    rep = {"name": name, "mesh": str(mesh_ply), "box": list(box), "plane": plane, "patch_triangles": len(Fp), "patch_vertices": len(Vp), "frames": finfo,
           "area_m2": float(T.face_normals_area(Vp, Fp)[1].sum()), "train_frames": [int(i) for i in train], "hold_frames": [int(i) for i in hold]}
    methods = {}                       # name -> (V, F, colours)
    timing = {}
    methods["current"] = (Vp, Fp, Cp)
    spacing = float(np.median(np.linalg.norm(Vp[Fp[:, 0]] - Vp[Fp[:, 1]], axis=1)) * 1e3)
    P_all = preset("all")
    # ablations
    views = make_views(sess, train, P_all.scale)
    N = T.vertex_normals(Vp, Fp)
    t0 = time.time()
    ob = build_obs(Vp, N, views, occ, P_all, log, True)
    timing["build_obs_s"] = time.time() - t0
    rep["observations"] = int(ob.n)
    F_px = float(views[0].K[0, 0])
    solve_info = {}
    for ab in ablations:
        p = preset(ab)
        t0 = time.time()
        col, om, inf = solve(ob, len(Vp), p, spacing, F_px, Cp)
        timing[f"solve_{ab}_s"] = time.time() - t0
        methods[f"ab:{ab}"] = (Vp, Fp, col); solve_info[ab] = inf
        if ab == "none":
            obs_vertex = om
    obs_face = obs_vertex[Fp].all(1)
    rep["faces_observed_by_training_frames"] = float(obs_face.mean())
    rep["solve_info"] = solve_info
    # baselines: P1.5 literal, B's same-views recolour
    sub_ids, inv = np.unique(F[mocc].ravel(), return_inverse=True)
    occ_V = V[sub_ids]; occ_F = inv.reshape(-1, 3); occ_C = C[sub_ids]
    pid = np.searchsorted(sub_ids, np.unique(F[fi].ravel()))
    assert len(pid) == len(Vp), (len(pid), len(Vp))
    tr = np.asarray(train)
    t0 = time.time(); c15, i15 = p15_literal(Vp, Fp, Cp, pid, occ_V, occ_F, occ_C, cache_dir, traj_csv, tr, False, log); timing["p15_literal_s"] = time.time() - t0
    methods["p15"] = (Vp, Fp, c15.astype(np.float32))
    t0 = time.time(); c15e, _ = p15_literal(Vp, Fp, Cp, pid, occ_V, occ_F, occ_C, cache_dir, traj_csv, tr, True, log); timing["p15_exposure_s"] = time.time() - t0
    methods["p15_exp"] = (Vp, Fp, c15e.astype(np.float32))
    fullviews = U.session_views(sess, train)
    t0 = time.time(); cB, has = U.vertex_colour_recolor(Vp, Fp, fullviews, occ, uvp); cB[~has] = Cp[~has]; timing["b_same_views_s"] = time.time() - t0
    methods["b_same_views"] = (Vp, Fp, cB.astype(np.float32))
    # densification
    for mode in extra_methods:
        t0 = time.time()
        V2, F2, C2, inf = recolor_mesh(Vp, Fp, Cp, sess, train, RecolorParams(densify=mode), occ, lambda *a: None)
        timing[f"densify_{mode}_s"] = time.time() - t0
        methods[f"dens_{mode}"] = (V2, F2, C2)
        rep.setdefault("densify", {})[mode] = inf["densify"]
    # held-out evaluation
    scenes = {n: (Cm.Scene(Vv, Ff) if (Vv is not Vp) else None) for n, (Vv, Ff, _) in methods.items()}
    dense = Cm.Scene(Vp, Fp)
    hv = U.session_views(sess, hold)
    rows = []
    t0 = time.time()
    for v in hv:
        img = v.image()
        ok, r = _mask_for(dense, occ, v)
        if ok is None:
            continue
        ok_obs = ok & obs_face[np.maximum(r["tri"], 0)]
        row = {"frame": int(v.idx), "z_med": float(np.median(r["z"][r["hit"]])), "obs": {}}
        good = True
        for n, (Vv, Ff, Cc) in methods.items():
            if scenes[n] is None:
                rgb = _render(dense, r, Cc)
            else:
                rr = scenes[n].cast(v.K, v.T_wc, v.W, v.H)
                rgb = _render(scenes[n], rr, Cc)
            m = fast_metrics(rgb, img, ok)
            if m is None:
                good = False; break
            row[n] = m
            mo = fast_metrics(rgb, img, ok_obs)
            if mo is not None:
                row["obs"][n] = mo
        if good:
            row["obs_pixels"] = int(ok_obs.sum())
            rows.append(row)
    timing["evaluate_s"] = time.time() - t0
    rep["timing"] = timing
    rep["holdout_rows"] = rows
    rep["summary"] = summarize(rows, list(methods))
    rows_o = [{"frame": r["frame"], **r["obs"]} for r in rows if len(r["obs"]) == len(methods)]
    rep["summary_observed_faces_only"] = summarize(rows_o, list(methods))
    rep["frames_observed_only"] = len(rows_o)
    rep["total_s"] = time.time() - t_all
    Cm.dump_json(out / f"{name}_eval.json", rep)
    # additional PLY: best default config colours + manifest
    ply = out / f"{name}_mesh_recolor.ply"
    Cm.save_mesh(ply, Vp, Fp, methods["ab:all"][2])
    Cm.write_manifest(out / f"{name}_mesh_recolor.manifest.json", mesh_ply, {"mesh_recolor_patch": ply}, {"params": asdict(P_all), "box": list(box), "plane": plane, "train_frames": rep["train_frames"], "note": "patch only (extract_patch), colours from training frames only"}, "p16.recolor.eval_patch")
    return rep


KEYS = ["psnr", "ssim", "psnr_gc", "ssim_gc", "psnr_rgb_gc", "grad_ratio", "grad_p90_ratio", "grad_mean_ratio", "grad_top_ratio"]


def summarize(rows, methods):
    out = {}
    for m in methods:
        d = {"frames": len(rows)}
        for k in KEYS:
            v = [r[m][k] for r in rows if m in r]
            d[k] = float(np.mean(v)) if v else None
        out[m] = d
    return out


def paired(rows, a, b, key, n_boot=2000, seed=0):
    """mean(a-b) over frames with a cluster (block) bootstrap 95 % CI. -> dict"""
    d = np.array([r[a][key] - r[b][key] for r in rows])
    cl = _clusters([r["frame"] for r in rows])
    ids = np.unique(cl)
    rng = np.random.default_rng(seed)
    bs = []
    for _ in range(n_boot):
        pick = rng.choice(ids, len(ids))
        bs.append(np.mean(np.concatenate([d[cl == c] for c in pick])))
    return {"mean": float(d.mean()), "ci95": [float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))], "frames": int(len(d)), "blocks": int(len(ids)),
            "frames_better": int((d > 0).sum())}


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m insight_mapping.p16.recolor")
    sp = ap.add_subparsers(dest="cmd", required=True)
    for nm in ("run", "eval"):
        a = sp.add_parser(nm)
        a.add_argument("--mesh", required=True); a.add_argument("--cache", required=True); a.add_argument("--traj", required=True); a.add_argument("--out", required=True)
        a.add_argument("--box"); a.add_argument("--plane"); a.add_argument("--params", default="{}")
        if nm == "eval":
            a.add_argument("--name", default="patch"); a.add_argument("--densify", action="store_true"); a.add_argument("--holdout-blocks", type=int, default=6, help="number of held-out blocks (changes the split)"); a.add_argument("--ablations", default=None, help="comma list of presets (default: all ABLATIONS)")
    ns = ap.parse_args(argv)
    box = [float(x) for x in ns.box.split(",")] if ns.box else None
    plane = None
    if ns.plane:
        q = [float(x) for x in ns.plane.split(",")]; plane = (q[:3], q[3], q[4])
    if ns.cmd == "run":
        info, man = write_recolor(ns.mesh, ns.out, ns.cache, ns.traj, RecolorParams(**json.loads(ns.params)), box, plane)
        print(json.dumps(Cm.jsonable({k: v for k, v in info.items() if k != "chunks"}), indent=1))
    else:
        r = eval_patch(ns.mesh, ns.cache, ns.traj, box, ns.out, ns.name, plane, ablations=ns.ablations.split(",") if ns.ablations else ABLATIONS, extra_methods=("adaptive", "all") if ns.densify else (), uvp=U.UVParams(holdout_blocks=ns.holdout_blocks))
        print(json.dumps(Cm.jsonable(r["summary"]), indent=1))


if __name__ == "__main__":
    main()
