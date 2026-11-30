"""P1.6 B4 — SMALL-SCALE UV texture feasibility: patch -> decimation -> UV atlas -> best-view texture baking -> OBJ/MTL/PNG + GLB -> held-out evaluation.

NOT part of the main pipeline.  Every product is an additional file.  The reusable core works on abstract ``View`` objects
(K, T_wc, image loader) so that it can be tested on synthetic data (see tests/test_p16_visual.py).

Pipeline (``run_patch``):
  1. ``extract_patch``     faces of the clean mesh inside a box (+ optional plane band), largest connected component.
  2. ``decimate_patch``    quadric decimation to a target mean edge length (``edge_mm``), non-manifold edges removed; geometric error vs dense.
  3. ``make_atlas``        open3d ``TriangleMesh.compute_uvatlas`` (xatlas-like iso-charts), atlas size from the target texel size.
                           Texel -> triangle map by ``bake_triangle_attr_textures`` (triangle id texture incl. gutter margin).
  4. ``score_views``       score(tri, view) = visibility x cos(incidence)^1.5 x min(1, texel/footprint) x local sharpness x exposure consistency
                           x border ramp; visibility = depth test against the dense scene (occluders included) at 4 samples per triangle.
  5. ``label_views``       best view per triangle + ICM smoothing with a Potts term (fewer seams).
  6. ``bake``              texel colour from the label view (bilinear, full-resolution RGB), per-view exposure gains solved from the seam pairs
                           (log-domain least squares), feathered blending over ``blend_mm`` of triangle edges whose neighbour uses another view,
                           fallbacks: next-best views, then the dense vertex colours.
  7. export (OBJ/MTL/PNG, GLB) and ``evaluate_holdout``: textured render vs vertex-colour renders on held-out RGB frames.

Texture conventions: texture row r, col c <-> (u, v) = ((c+.5)/S, 1-(r+.5)/S)  (OBJ / OpenGL: v up).  GLB stores v' = 1-v (glTF: v down) and y-up positions.
CLI: python -m insight_mapping.p16.uvtex patch --mesh <mesh_clean.ply> --cache <work> --traj <traj.csv> --box x0,y0,z0,x1,y1,z1 --out <dir> [--edge-mm 25 --texel-mm 3]
"""
from __future__ import annotations

import argparse
import json
import resource
import struct
import time
from dataclasses import dataclass, field, asdict
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
import open3d.core as o3c
from scipy import sparse
from scipy.sparse.linalg import lsqr
from scipy.spatial import cKDTree

from . import common as Cm
from ..p15 import meshq_topo as T


@dataclass
class UVParams:
    edge_mm: float = 25.0            # target mean edge length of the decimated patch
    texel_mm: float = 3.0            # target texel size on the surface
    max_atlas: int = 8192
    gutter_px: float = 2.0
    max_stretch: float = 1 / 6
    train_stride: int = 3            # use every n-th candidate frame for texturing
    holdout_blocks: int = 6
    holdout_len: int = 12            # frames per held-out block
    holdout_gap: int = 15            # frames removed from the training set on each side of a block
    min_range: float = 0.35
    max_range: float = 3.2
    beta: float = 0.15               # Potts weight of the view labelling
    blend_mm: float = 6.0
    min_cos: float = 0.2
    min_vis: float = 0.5
    mv_k: int = 1                    # 1 = single best view per texel (sharpest); 2-3 = score-weighted blend of the top-k views (robust, softer)
    consistency: bool = True         # photo-consistency check: views whose colour deviates from the per-face median (transient objects, bad pose) are down-weighted
    cons_tau: float = 35.0
    pose_noise_px: float = 0.0       # synthetic misalignment study: random per-view image shift (px, full res) applied to the TRAINING views only
    occluder_margin: float = 3.5
    exposure_comp: bool = True
    seed: int = 0


class View:
    """One RGB frame: K (3x3, pixel centre at integer coordinates, full resolution), T_wc, size and a loader returning BGR uint8."""

    def __init__(self, idx, K, T_wc, W, H, loader):
        self.idx, self.K, self.T_wc, self.W, self.H, self._load = idx, np.asarray(K, np.float64), np.asarray(T_wc, np.float64), W, H, loader
        self.T_cw = np.linalg.inv(self.T_wc)
        self.centre = self.T_wc[:3, 3]

    def image(self):
        return self._load()

    def project(self, P):
        Q = P @ self.T_cw[:3, :3].T + self.T_cw[:3, 3]
        z = Q[:, 2]
        zs = np.where(z > 1e-3, z, 1.0)
        return Q[:, 0] / zs * self.K[0, 0] + self.K[0, 2], Q[:, 1] / zs * self.K[1, 1] + self.K[1, 2], z


def session_views(sess: Cm.Session, idxs) -> list:
    K, W, H = sess.K_rgb(1.0)
    return [View(int(i), K, sess.T_wc_rgb[i], W, H, (lambda i=int(i): sess.rgb_image(i, 1.0))) for i in idxs]


# ------------------------------------------------------------------------------------------------ patch & decimation
def extract_patch(V, F, C, box, plane=None):
    """Faces whose centroid lies in box=(x0,y0,z0,x1,y1,z1) (and |n.x+d| < band for plane=(n,d,band)); largest connected component, compacted.
    -> Vp, Fp, Cp, face_index_in_F"""
    cen = V[F].mean(1)
    m = np.all((cen >= np.array(box[:3])) & (cen <= np.array(box[3:])), axis=1)
    if plane is not None:
        n, d, band = plane
        m &= np.abs(V[F].mean(1) @ np.asarray(n) + d) < band
    fi = np.nonzero(m)[0]
    Fp = F[fi]
    u, inv = np.unique(Fp.ravel(), return_inverse=True)
    Vp, Fp, Cp = V[u], inv.reshape(-1, 3), (C[u] if C is not None else None)
    nc, _, lab = T.face_components(Fp, len(Vp))
    if nc > 1:
        big = np.bincount(lab).argmax()
        keep = lab == big
        fi = fi[keep]
        Vp, Fp, Cp = _compact(Vp, Fp[keep], Cp)
    return Vp, Fp, Cp, fi


def _compact(V, F, C=None):
    u, inv = np.unique(F.ravel(), return_inverse=True)
    return V[u], inv.reshape(-1, 3), (C[u] if C is not None else None)


def _make_manifold(d, iters=8):
    """Iteratively remove degenerate/duplicate faces, non-manifold edges AND non-manifold (bow-tie) vertices (Open3D's UV atlas rejects both)."""
    for _ in range(iters):
        d.remove_degenerate_triangles(); d.remove_duplicated_triangles(); d.remove_duplicated_vertices(); d.remove_non_manifold_edges(); d.remove_unreferenced_vertices()
        nv = np.asarray(d.get_non_manifold_vertices())
        if len(nv) == 0 and d.is_edge_manifold(allow_boundary_edges=True):
            break
        if len(nv):
            Fd = np.asarray(d.triangles)
            bad = np.isin(Fd, nv).any(1)
            d.remove_triangles_by_mask(bad)
            d.remove_unreferenced_vertices()
    return d


def decimate_patch(Vp, Fp, edge_mm):
    """Quadric decimation to the triangle count of equilateral triangles with edge ``edge_mm``; non-manifold edges/degenerates removed.
    -> Vd, Fd, info (chamfer/Hausdorff p99 vs dense, mm)"""
    m = T.to_o3d(Vp, Fp)
    area = m.get_surface_area()
    tgt = max(int(area / (0.433 * (edge_mm / 1000) ** 2)), 200)
    d = m.simplify_quadric_decimation(tgt) if tgt < len(Fp) else m
    d = _make_manifold(d)
    Vd = np.asarray(d.vertices).copy(); Fd = np.asarray(d.triangles).astype(np.int64)
    sc_dense = Cm.Scene(Vp, Fp)
    P, *_ = _sample(Vd, Fd, 60000)
    dd, _ = sc_dense.closest(P)
    sd = Cm.Scene(Vd, Fd)
    P2, *_ = _sample(Vp, Fp, 60000)
    d2, _ = sd.closest(P2)
    return Vd, Fd, {"target_triangles": tgt, "triangles": len(Fd), "dense_triangles": len(Fp), "area_m2": float(area),
                    "dev_dec_to_dense_mm": {"mean": float(dd.mean() * 1e3), "p99": float(np.percentile(dd, 99) * 1e3), "max": float(dd.max() * 1e3)},
                    "dev_dense_to_dec_mm": {"mean": float(d2.mean() * 1e3), "p99": float(np.percentile(d2, 99) * 1e3), "max": float(d2.max() * 1e3)}}


def _sample(V, F, n, seed=0):
    from .surfq import sample_surface
    P, fid, N = sample_surface(V, F, per_m2=1, max_n=n, seed=seed) if False else _sample_n(V, F, n, seed)
    return P, fid, N


def _sample_n(V, F, n, seed=0):
    fn, area = T.face_normals_area(V, F)
    rng = np.random.default_rng(seed)
    cum = np.cumsum(area)
    fid = np.minimum(np.searchsorted(cum, rng.random(n) * cum[-1]), len(F) - 1)
    r1, r2 = rng.random(n), rng.random(n); s = np.sqrt(r1)
    b = np.stack([1 - s, s * (1 - r2), s * r2], 1)
    return np.einsum("nk,nkd->nd", b, V[F[fid]]), fid, fn[fid]


# ------------------------------------------------------------------------------------------------ atlas
def make_atlas(Vd, Fd, p: UVParams, log=print):
    """-> uv (F,3,2) in [0,1] (v up), S (atlas size px), tid (S,S) float32 triangle-id texture (-1 = empty; gutter margin filled), info."""
    t0 = time.time()
    tm = o3d.t.geometry.TriangleMesh(o3c.Tensor(Vd.astype(np.float32)), o3c.Tensor(Fd.astype(np.int64)))
    S0 = 2048
    stretch, charts, parts = tm.compute_uvatlas(size=S0, gutter=p.gutter_px, max_stretch=p.max_stretch)
    uv = tm.triangle["texture_uvs"].numpy().astype(np.float64)
    t_atlas = time.time() - t0
    fn, area = T.face_normals_area(Vd, Fd)
    a_uv = 0.5 * np.abs((uv[:, 1, 0] - uv[:, 0, 0]) * (uv[:, 2, 1] - uv[:, 0, 1]) - (uv[:, 2, 0] - uv[:, 0, 0]) * (uv[:, 1, 1] - uv[:, 0, 1]))
    uv_frac = a_uv.sum()                                    # fraction of the unit square covered by charts
    texel0 = np.sqrt(area.sum() / (uv_frac * S0 * S0))     # m at S0
    S = int(np.ceil(S0 * texel0 / (p.texel_mm / 1000) / 64) * 64)
    S = int(np.clip(S, 256, p.max_atlas))
    texel = np.sqrt(area.sum() / (uv_frac * S * S))
    tm.triangle["tid"] = o3c.Tensor(np.arange(len(Fd), dtype=np.float32))
    t1 = time.time()
    tid = tm.bake_triangle_attr_textures(S, {"tid"}, margin=max(p.gutter_px * S / S0, 2.0), fill=-1.0, update_material=False)["tid"].numpy()
    info = {"atlas_size": S, "texel_mm": float(texel * 1e3), "target_texel_mm": p.texel_mm, "charts": int(charts), "stretch": float(stretch), "uv_area_fraction": float(uv_frac),
            "texel_limited_by_max_atlas": bool(S >= p.max_atlas), "seconds_atlas": t_atlas, "seconds_tid": time.time() - t1,
            "valid_texel_fraction": float((tid >= 0).mean()), "surface_texels_at_target": float(area.sum() / (p.texel_mm / 1000) ** 2)}
    log(f"uv atlas: {charts} charts, stretch {stretch:.3f}, S={S}, texel {texel * 1e3:.2f} mm, fill {info['valid_texel_fraction']:.2f}, {t_atlas:.1f}+{info['seconds_tid']:.1f} s")
    return uv, S, tid, info


def texel_geometry(Vd, Fd, uv, tid):
    """For all valid texels (incl. gutter): -> dict(ys, xs, tri, b (n,3) clamped barycentrics, inside bool, P (n,3))."""
    S = tid.shape[0]
    ys, xs = np.nonzero(tid >= 0)
    tri = tid[ys, xs].astype(np.int64)
    up = np.stack([(xs + 0.5) / S, 1 - (ys + 0.5) / S], 1)
    a, b_, c = uv[tri, 0], uv[tri, 1], uv[tri, 2]
    v0, v1, v2 = b_ - a, c - a, up - a
    d = v0[:, 0] * v1[:, 1] - v0[:, 1] * v1[:, 0]
    d = np.where(np.abs(d) < 1e-18, 1e-18, d)
    l1 = (v2[:, 0] * v1[:, 1] - v2[:, 1] * v1[:, 0]) / d
    l2 = (v0[:, 0] * v2[:, 1] - v0[:, 1] * v2[:, 0]) / d
    b = np.stack([1 - l1 - l2, l1, l2], 1)
    inside = np.all(b >= -1e-3, axis=1)
    b = np.clip(b, 0, None); b /= np.maximum(b.sum(1, keepdims=True), 1e-12)
    P = np.einsum("nk,nkd->nd", b, Vd[Fd[tri]])
    return {"ys": ys, "xs": xs, "tri": tri, "b": b, "inside": inside, "P": P}


def face_neighbours(Fd):
    """(nF,3) neighbouring face across the edge opposite corner k (-1 = boundary / non-manifold)."""
    nF = len(Fd)
    he_a = np.stack([Fd[:, 1], Fd[:, 2], Fd[:, 0]], 1)        # edge opposite corner k goes from corner k+1 to k+2
    he_b = np.stack([Fd[:, 2], Fd[:, 0], Fd[:, 1]], 1)
    key = np.minimum(he_a, he_b).astype(np.int64) * (Fd.max() + 1) + np.maximum(he_a, he_b)
    key = key.ravel()
    o = np.argsort(key, kind="stable")
    ks = key[o]
    nb = np.full(nF * 3, -1, np.int64)
    same = ks[1:] == ks[:-1]
    i0 = o[:-1][same]; i1 = o[1:][same]
    cnt = np.bincount(np.searchsorted(ks, key), minlength=0) if False else None
    nb[i0] = i1 // 3; nb[i1] = i0 // 3
    # non-manifold (3+ faces per edge): drop
    trip = np.zeros(len(ks), bool); trip[1:-1] = same[1:] & same[:-1]
    if trip.any():
        bad_keys = np.unique(ks[1:-1][trip[1:-1]]) if False else np.unique(ks[np.nonzero(trip)[0]])
        bad = np.isin(key, bad_keys); nb[bad] = -1
    return nb.reshape(nF, 3)


# ------------------------------------------------------------------------------------------------ view scoring
def _tri_samples(Vd, Fd):
    w = np.array([[1 / 3, 1 / 3, 1 / 3], [0.7, 0.15, 0.15], [0.15, 0.7, 0.15], [0.15, 0.15, 0.7]])
    return np.einsum("sk,fkd->fsd", w, Vd[Fd])        # (nF,4,3)


def depth_buffer(scene: Cm.Scene, view: View, scale=0.5):
    K = view.K.copy(); K[:2] *= scale
    W, H = int(round(view.W * scale)), int(round(view.H * scale))
    r = scene.cast(K, view.T_wc, W, H)
    return r["z"], scale


def score_views(Vd, Fd, views, occ: Cm.Scene, p: UVParams, texel_mm, log=print):
    """-> scores (nF, nV) float32, per-view info rows.  See module doc for the score definition."""
    nF = len(Fd); nV = len(views)
    fn, area = T.face_normals_area(Vd, Fd)
    S4 = _tri_samples(Vd, Fd)                                # (nF,4,3)
    P = S4.reshape(-1, 3)
    scores = np.zeros((nF, nV), np.float32)
    loc = np.zeros((nF, nV), np.float32)
    colf = np.zeros((nF, nV, 3), np.float16)
    grey_mean = np.zeros(nV)
    rows = []
    t0 = time.time()
    for k, v in enumerate(views):
        zb, sc = depth_buffer(occ, v)
        Hb, Wb = zb.shape
        u, w_, z = v.project(P)
        ui = np.round(u * sc).astype(int); vi = np.round(w_ * sc).astype(int)
        inb = (z > p.min_range) & (z < p.max_range) & (ui >= 1) & (ui < Wb - 1) & (vi >= 1) & (vi < Hb - 1)
        ok = np.zeros(len(P), bool)
        sel = np.nonzero(inb)[0]
        # 3x3 min of the buffer tolerates the half-pixel quantisation at silhouettes
        zmin = zb[vi[sel], ui[sel]]
        ok[sel] = np.abs(zmin - z[sel]) < 0.02 + 0.015 * z[sel]
        okf = ok.reshape(nF, 4)
        vis = okf.mean(1)
        if vis.max() < 0.5:
            rows.append({"view": v.idx, "visible_faces": 0}); continue
        ray = S4[:, 0] - v.centre
        dist = np.linalg.norm(ray, axis=1)
        cosv = np.abs(np.einsum("fd,fd->f", ray / np.maximum(dist, 1e-9)[:, None], fn))
        footprint = dist / v.K[0, 0] * 1e3 / np.maximum(cosv, 0.3)
        s_res = np.minimum(1.0, texel_mm / np.maximum(footprint, 1e-6))
        # local sharpness + exposure from a half-res grey image (read once)
        g_color = cv2.resize(v.image(), (Wb, Hb), interpolation=cv2.INTER_AREA).astype(np.float32)
        g = Cm.gray(g_color)
        lap = np.abs(cv2.Laplacian(cv2.GaussianBlur(g, (0, 0), 0.8), cv2.CV_32F))
        lapb = cv2.boxFilter(lap, -1, (11, 11))
        uc = np.clip(np.round(u.reshape(nF, 4)[:, 0] * sc).astype(int), 0, Wb - 1); vc = np.clip(np.round(w_.reshape(nF, 4)[:, 0] * sc).astype(int), 0, Hb - 1)
        sl = lapb[vc, uc]
        gv = g[vc, uc]
        sat = gv > 247
        border = np.minimum(np.minimum(u.reshape(nF, 4)[:, 0], v.W - 1 - u.reshape(nF, 4)[:, 0]), np.minimum(w_.reshape(nF, 4)[:, 0], v.H - 1 - w_.reshape(nF, 4)[:, 0]))
        s_border = np.clip(border / 60.0, 0.15, 1.0)
        good = (vis >= p.min_vis) & (cosv >= p.min_cos)
        scores[:, k] = np.where(good, vis * cosv ** 1.5 * s_res * s_border * np.where(sat, 0.3, 1.0), 0).astype(np.float32)
        loc[:, k] = np.where(good, sl, 0)
        cs_ = cv2.resize(v.image(), (Wb, Hb), interpolation=cv2.INTER_AREA) if False else None
        colf[:, k] = np.where(good[:, None], _bgr_at(g_color, vc, uc), 0).astype(np.float16)
        grey_mean[k] = float(gv[good].mean()) if good.any() else 0.0
        rows.append({"view": v.idx, "visible_faces": int(good.sum()), "grey_mean": grey_mean[k]})
        if (k + 1) % 50 == 0:
            log(f"score views {k + 1}/{nV} ({time.time() - t0:.0f}s)")
    # relative local sharpness (per face, vs the median of the views that see it) and exposure consistency (per view)
    vis_mask = scores > 0
    med = np.zeros(nF, np.float32)
    for f0 in range(0, nF, 20000):
        blk = np.where(vis_mask[f0:f0 + 20000], loc[f0:f0 + 20000], np.nan)
        with np.errstate(all="ignore"):
            md = np.nanmedian(blk, axis=1)
        med[f0:f0 + 20000] = np.nan_to_num(md, nan=1.0)
    rel = np.clip((loc + 1.0) / (med[:, None] + 1.0), 0.25, 1.6)
    gm = grey_mean[grey_mean > 0]
    gmed = np.median(gm) if len(gm) else 128
    s_exp = np.exp(-(((grey_mean - gmed) / 35.0) ** 2))
    scores = scores * rel * s_exp[None, :].astype(np.float32)
    if p.consistency:
        scores = _consistency(scores, colf, grey_mean, p)
    return scores, rows


def _bgr_at(img, vc, uc):
    return img[vc, uc]


def _consistency(scores, colf, grey_mean, p: UVParams, topn=8):
    """Photo-consistency: per face, the median colour of its ``topn`` best-scored views is the reference; a view whose colour (exposure-normalised by the
    view's mean grey) deviates by d gets weight exp(-(max(d-15,0)/tau)^2).  Removes transient occluders that are not in the geometry (people) and views with large
    projection errors, as long as they are not the majority of the best views."""
    nF, nV = scores.shape
    gm = np.where(grey_mean > 0, grey_mean, np.nan)
    gref = np.nanmedian(gm) if np.isfinite(gm).any() else 128.0
    norm = np.where(np.isfinite(gm), gref / gm, 1.0).astype(np.float32)
    out = scores.copy()
    for f0 in range(0, nF, 4000):
        sl = slice(f0, min(f0 + 4000, nF))
        sc = scores[sl]
        col = colf[sl].astype(np.float32) * norm[None, :, None]
        tp = np.argsort(-sc, axis=1)[:, :topn]
        ct = np.take_along_axis(col, tp[:, :, None], 1)
        st = np.take_along_axis(sc, tp, 1)
        ct = np.where((st > 0)[:, :, None], ct, np.nan)
        with np.errstate(all="ignore"):
            med = np.nanmedian(ct, axis=1)
        med = np.where(np.isfinite(med), med, 0.0)
        d = np.linalg.norm(col - med[:, None, :], axis=2) / np.sqrt(3)
        w = np.exp(-(np.maximum(d - 15.0, 0.0) / p.cons_tau) ** 2)
        out[sl] = sc * np.where(sc > 0, w, 0).astype(np.float32)
    return out


def label_views(scores, Fd, nb, p: UVParams, iters=6):
    """Best view per face (-1: unseen) with Potts-regularised ICM over face adjacency. -> label (nF,), ranking (nF,3) top-3 views."""
    nF, nV = scores.shape
    best = scores.max(1)
    seen = best > 0
    top = np.argsort(-scores, axis=1)[:, :3]
    top = np.where(np.take_along_axis(scores, top, 1) > 0, top, -1)
    label = np.where(seen, top[:, 0], -1)
    rng = np.random.default_rng(p.seed)
    par = rng.integers(0, 2, nF)
    bsafe = np.maximum(best, 1e-9)
    for it in range(iters):
        for phase in (0, 1):
            m = seen & (par == phase)
            fi = np.nonzero(m)[0]
            cand = np.stack([label[fi]] + [np.where(nb[fi, k] >= 0, label[np.maximum(nb[fi, k], 0)], label[fi]) for k in range(3)], 1)
            cost = np.zeros(cand.shape)
            for c in range(4):
                lab_c = cand[:, c]
                u = np.where(lab_c >= 0, 1 - scores[fi, np.maximum(lab_c, 0)] / bsafe[fi], 5.0)
                sm = np.zeros(len(fi))
                for k in range(3):
                    nl = np.where(nb[fi, k] >= 0, label[np.maximum(nb[fi, k], 0)], lab_c)
                    sm += (nl != lab_c) & (nl >= 0)
                cost[:, c] = u + p.beta * sm
            label[fi] = cand[np.arange(len(fi)), cost.argmin(1)]
    return label, top


# ------------------------------------------------------------------------------------------------ baking
def _sample_bgr(img, u, v):
    n = len(u)
    w = 2048
    rows = -(-n // w)
    m1 = np.zeros(rows * w, np.float32); m2 = np.zeros(rows * w, np.float32)
    m1[:n] = u; m2[:n] = v
    out = cv2.remap(img, m1.reshape(rows, w), m2.reshape(rows, w), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return out.reshape(-1, 3)[:n].astype(np.float32)


class Sampler:
    """Samples colours of a view with an occlusion test; caches the image and depth buffer of the current view only."""

    def __init__(self, views, occ):
        self.views, self.occ = views, occ
        self._k = None

    def _load(self, k):
        if self._k != k:
            self._img = self.views[k].image()
            self._zb, self._sc = depth_buffer(self.occ, self.views[k])
            self._k = k

    def sample(self, k, P, tol=(0.02, 0.015), require_front=None):
        """-> BGR float (n,3), ok bool (n,)"""
        self._load(k)
        v = self.views[k]
        u, w_, z = v.project(P)
        Hb, Wb = self._zb.shape
        ui = np.round(u * self._sc).astype(int); vi = np.round(w_ * self._sc).astype(int)
        inb = (z > 0.2) & (u >= 1) & (u < v.W - 2) & (w_ >= 1) & (w_ < v.H - 2) & (ui >= 0) & (ui < Wb) & (vi >= 0) & (vi < Hb)
        ok = np.zeros(len(P), bool)
        s = np.nonzero(inb)[0]
        ok[s] = np.abs(self._zb[vi[s], ui[s]] - z[s]) < tol[0] + tol[1] * z[s]
        col = np.zeros((len(P), 3), np.float32)
        s = np.nonzero(ok)[0]
        if len(s):
            col[s] = _sample_bgr(self._img, u[s].astype(np.float32), w_[s].astype(np.float32))
        return col, ok


def solve_gains(views_n, pairs, lam=0.05):
    """pairs: list of (a, b, diff(3), weight): log colA - log colB for samples seen by labels a and b.  -> gains (nV,3) with colour/gain levelled."""
    if not pairs:
        return np.ones((views_n, 3))
    agg = {}
    for a, b, d, w in pairs:
        k = (a, b)
        s = agg.setdefault(k, [np.zeros(3), 0.0]); s[0] += d * w; s[1] += w
    rows, cols, vals = [], [], []
    Y = []; Wt = []
    for i, ((a, b), (d, w)) in enumerate(agg.items()):
        rows += [i, i]; cols += [a, b]; vals += [1.0, -1.0]
        Y.append(d / w); Wt.append(np.sqrt(w))
    n = len(agg)
    Wt = np.array(Wt)
    A = sparse.coo_matrix((np.array(vals) * np.repeat(Wt, 2), (rows, cols)), shape=(n, views_n)).tocsr()
    R = sparse.diags(np.full(views_n, np.sqrt(lam * max(Wt.mean(), 1e-6) ** 2)))
    M = sparse.vstack([A, R]).tocsr()
    g = np.ones((views_n, 3))
    Yv = np.array(Y) * Wt[:, None]
    for c in range(3):
        rhs = np.concatenate([Yv[:, c], np.zeros(views_n)])
        x = lsqr(M, rhs, atol=1e-8, btol=1e-8)[0]
        g[:, c] = np.exp(np.clip(x, -0.4, 0.4))
    return g


class Batch:
    """Collect sampling requests (view, points) and execute them with ONE image load + depth buffer per view."""

    def __init__(self, views, occ):
        self.smp = Sampler(views, occ)
        self.req = {}
        self.n = 0
        self.res = {}

    def add(self, k, P):
        h = self.n; self.n += 1
        self.req.setdefault(int(k), []).append((h, P))
        return h

    def run(self):
        for k, lst in self.req.items():
            Pc = np.concatenate([P for _, P in lst])
            c, ok = self.smp.sample(k, Pc)
            o = 0
            for h, P in lst:
                self.res[h] = (c[o:o + len(P)], ok[o:o + len(P)]); o += len(P)
        self.req = {}


def bake(Vd, Fd, uv, S, tid, views, occ, label, top, nb, p: UVParams, scores=None, dense_colour=None, log=print):
    """-> texture (S,S,3) uint8 RGB, info, gains.  ``dense_colour`` = (points, colours 0..1) of the dense patch for the last-resort fallback."""
    t0 = time.time()
    G = texel_geometry(Vd, Fd, uv, tid)
    tri = G["tri"]; P = G["P"]
    n = len(tri)
    B = Batch(views, occ)
    K3 = 3
    vr = [np.where(r == 0, label[tri], top[tri, r]) if r > 0 else label[tri] for r in range(K3)]
    h_rank = []
    for r in range(K3):
        hh = []
        for k in np.unique(vr[r][vr[r] >= 0]):
            idx = np.nonzero(vr[r] == k)[0]
            hh.append((idx, B.add(k, P[idx])))
        h_rank.append(hh)
    # seam pairs (exposure) : points on shared edges whose two faces use different views
    seam = []
    if p.exposure_comp:
        fa = np.nonzero(label >= 0)[0]
        for kk in range(3):
            nbf = nb[fa, kk]
            m = nbf >= 0
            fa_k, nbf = fa[m], nbf[m]
            m = (label[nbf] >= 0) & (label[nbf] != label[fa_k]) & (fa_k < nbf)
            fa_k, nbf = fa_k[m], nbf[m]
            if not len(fa_k):
                continue
            ea = Vd[Fd[fa_k, (kk + 1) % 3]]; eb = Vd[Fd[fa_k, (kk + 2) % 3]]
            for t in (0.25, 0.5, 0.75):
                Pe = ea * (1 - t) + eb * t
                ha = [(np.nonzero(label[fa_k] == k)[0], None) for k in np.unique(label[fa_k])]
                ha = [(ii, B.add(label[fa_k][ii[0]], Pe[ii])) for ii, _ in ha]
                hb = [(np.nonzero(label[nbf] == k)[0], None) for k in np.unique(label[nbf])]
                hb = [(ii, B.add(label[nbf][ii[0]], Pe[ii])) for ii, _ in hb]
                seam.append((fa_k, nbf, len(fa_k), ha, hb))
    # blending requests: texels close to an edge whose neighbour face uses another view
    blend = []
    wsum_t = None
    if p.blend_mm > 0:
        r_ = p.blend_mm / 1000.0
        e_len = np.stack([np.linalg.norm(Vd[Fd[:, (k + 1) % 3]] - Vd[Fd[:, (k + 2) % 3]], axis=1) for k in range(3)], 1)
        _, area = T.face_normals_area(Vd, Fd)
        hgt = 2 * area[:, None] / np.maximum(e_len, 1e-9)
        for kk in range(3):
            nbf = nb[tri, kk]
            d_k = G["b"][:, kk] * hgt[tri, kk]
            m = (nbf >= 0) & (d_k < r_) & G["inside"]
            m &= (label[np.maximum(nbf, 0)] != label[tri]) & (label[np.maximum(nbf, 0)] >= 0) & (label[tri] >= 0)
            idx = np.nonzero(m)[0]
            if not len(idx):
                continue
            lab_n = label[nbf[idx]]
            for k in np.unique(lab_n):
                ii = idx[lab_n == k]
                blend.append((ii, int(k), d_k[ii], B.add(k, P[ii])))
    B.run()
    # ---- per-rank colours
    colr = np.zeros((K3, n, 3), np.float32); okr = np.zeros((K3, n), bool)
    for r in range(K3):
        for idx, h in h_rank[r]:
            c, ok = B.res[h]
            colr[r, idx] = c; okr[r, idx] = ok
    # ---- exposure gains from seam pairs
    gains = np.ones((len(views), 3))
    pairs = []
    for fa_k, nbf, m_, ha, hb in seam:
        ca = np.zeros((m_, 3), np.float32); oa = np.zeros(m_, bool); cb = ca.copy(); ob = oa.copy()
        for ii, h in ha:
            c, ok = B.res[h]; ca[ii] = c; oa[ii] = ok
        for ii, h in hb:
            c, ok = B.res[h]; cb[ii] = c; ob[ii] = ok
        good = oa & ob & (ca.min(1) > 8) & (cb.min(1) > 8)
        gi = np.nonzero(good)[0]
        d = np.log(ca[gi]) - np.log(cb[gi])
        for i, dd in zip(gi, d):
            pairs.append((int(label[fa_k[i]]), int(label[nbf[i]]), dd, 1.0))
    seam_before = seam_after = None
    if p.exposure_comp and pairs:
        gains = solve_gains(len(views), pairs)
        seam_before = float(np.mean([np.abs(d).mean() for _, _, d, _ in pairs]))
        seam_after = float(np.mean([np.abs(d - (np.log(gains[a]) - np.log(gains[b]))).mean() for a, b, d, _ in pairs]))
    # ---- combine ranks
    vsel = np.stack([np.maximum(vr[r], 0) for r in range(K3)], 0)                       # (K3,n) view index per rank
    colr = colr / gains[vsel]
    sc_top = np.zeros((K3, n))
    if scores is not None and p.mv_k > 1:
        for r in range(K3):
            sc_top[r] = np.where(vr[r] >= 0, scores[tri, np.maximum(vr[r], 0)], 0)
    else:
        sc_top[0] = 1.0
    col = np.zeros((n, 3)); got = np.zeros(n, bool); src = np.full(n, -1, np.int8)
    use = min(p.mv_k, K3)
    w = np.where(okr[:use], sc_top[:use] ** 2 + 1e-6 * okr[:use], 0.0)
    ws = w.sum(0)
    has = ws > 0
    col[has] = (w[:, has, None] * colr[:use][:, has]).sum(0) / ws[has, None]
    got |= has; src[has] = 0
    for r in range(use, K3):                          # fallbacks
        m = ~got & okr[r]
        col[m] = colr[r][m]; got |= m; src[m] = r
    # ---- feathered blending
    if p.blend_mm > 0 and blend:
        num = np.zeros((n, 3)); wsum = np.zeros(n)
        for ii, k, d_, h in blend:
            c, ok = B.res[h]
            ii2 = ii[ok]; c = c[ok] / gains[k]
            w_ = 0.5 * (1 - d_[ok] / (p.blend_mm / 1000.0))
            num[ii2] += w_[:, None] * c; wsum[ii2] += w_
        W = np.minimum(wsum, 0.6) * got
        nbc = num / np.maximum(wsum, 1e-9)[:, None]
        col = np.where((W > 0)[:, None], (1 - W)[:, None] * col + W[:, None] * nbc, col)
        wsum_t = wsum
    # ---- last resort: dense vertex colours
    nofill = ~got
    if nofill.any():
        if dense_colour is not None:
            kd = cKDTree(dense_colour[0])
            _, j = kd.query(P[nofill])
            col[nofill] = dense_colour[1][j][:, ::-1] * 255.0
        else:
            col[nofill] = 128
        src[nofill] = 3
    tex = np.zeros((S, S, 3), np.uint8)
    tex[G["ys"], G["xs"]] = np.clip(col[:, ::-1], 0, 255).astype(np.uint8)
    ins = G["inside"]
    info = {"texels_valid": int(n), "texels_inside_charts": int(ins.sum()), "seconds_bake": time.time() - t0,
            "source_rank_fraction_inside": {str(r): float(np.mean(src[ins] == r)) for r in range(4)}, "views_used": int(len(np.unique(label[label >= 0]))),
            "seam_pairs": len(pairs), "seam_log_diff_before": seam_before, "seam_log_diff_after": seam_after,
            "gain_range": [float(gains.min()), float(gains.max())], "blended_texel_fraction": float(np.mean(wsum_t > 0)) if wsum_t is not None else 0.0, "blend_mm": p.blend_mm, "mv_k": p.mv_k}
    return tex, info, gains


def dilate_gutter(tex, tid, iters=4):
    """Push the texel colours into empty texels (mip-map safety) with a cheap iterative dilation."""
    valid = (tid >= 0)
    out = tex.copy()
    m = valid.copy()
    k = np.ones((3, 3), np.uint8)
    for _ in range(iters):
        dil = cv2.dilate(out, k)
        nm = cv2.dilate(m.astype(np.uint8), k) > 0
        add = nm & ~m
        out[add] = dil[add]
        m = nm
    return out


# ------------------------------------------------------------------------------------------------ export
def write_obj(path, Vd, Fd, uv, tex, name="patch"):
    """OBJ + MTL + PNG (z-up world, v up). Texture is saved as <name>.png next to the OBJ."""
    path = Path(path); base = path.with_suffix("")
    cv2.imwrite(str(base) + ".png", tex[:, :, ::-1])
    Path(str(base) + ".mtl").write_text(f"newmtl {name}_mat\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nillum 1\nmap_Kd {base.name}.png\n")
    n = len(Fd)
    uvf = uv.reshape(-1, 2)
    with open(path, "w") as f:
        f.write(f"mtllib {base.name}.mtl\nusemtl {name}_mat\n")
        np.savetxt(f, Vd, fmt="v %.6f %.6f %.6f")
        np.savetxt(f, uvf, fmt="vt %.6f %.6f")
        idx = np.arange(1, n * 3 + 1).reshape(-1, 3)
        fs = np.stack([Fd[:, 0] + 1, idx[:, 0], Fd[:, 1] + 1, idx[:, 1], Fd[:, 2] + 1, idx[:, 2]], 1)
        np.savetxt(f, fs, fmt="f %d/%d %d/%d %d/%d")
    return str(path)


def write_glb(path, Vd, Fd, uv, tex_rgb, yup=True):
    """Binary glTF 2.0: positions (y-up by default: (x,y,z)->(x,z,-y)), unindexed corner UVs (v flipped), embedded PNG, unlit-looking default material."""
    V = Vd[Fd].reshape(-1, 3).astype(np.float32)           # unindexed: UV per corner
    if yup:
        V = np.stack([V[:, 0], V[:, 2], -V[:, 1]], 1)
    fn = np.cross(V[1::3] - V[0::3], V[2::3] - V[0::3]); fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
    N = np.repeat(fn, 3, axis=0).astype(np.float32)
    U = uv.reshape(-1, 2).astype(np.float32).copy(); U[:, 1] = 1 - U[:, 1]
    ok, png = cv2.imencode(".png", tex_rgb[:, :, ::-1])
    png = png.tobytes()
    def pad(b, c=b"\x00"):
        return b + c * ((4 - len(b) % 4) % 4)
    blobs = [V.tobytes(), N.tobytes(), U.astype(np.float32).tobytes(), png]
    offs = []; o = 0
    bin_ = b""
    for b in blobs:
        offs.append(o); pb = pad(b); bin_ += pb; o += len(pb)
    n = len(V)
    js = {"asset": {"version": "2.0", "generator": "insight_mapping.p16.uvtex"},
          "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
          "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1, "TEXCOORD_0": 2}, "material": 0, "mode": 4}]}],
          "materials": [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}, "metallicFactor": 0.0, "roughnessFactor": 1.0}, "doubleSided": True}],
          "textures": [{"source": 0, "sampler": 0}], "samplers": [{"magFilter": 9729, "minFilter": 9987, "wrapS": 33071, "wrapT": 33071}],
          "images": [{"bufferView": 3, "mimeType": "image/png"}],
          "buffers": [{"byteLength": len(bin_)}],
          "bufferViews": [{"buffer": 0, "byteOffset": offs[0], "byteLength": len(blobs[0]), "target": 34962}, {"buffer": 0, "byteOffset": offs[1], "byteLength": len(blobs[1]), "target": 34962},
                          {"buffer": 0, "byteOffset": offs[2], "byteLength": len(blobs[2]), "target": 34962}, {"buffer": 0, "byteOffset": offs[3], "byteLength": len(png)}],
          "accessors": [{"bufferView": 0, "componentType": 5126, "count": n, "type": "VEC3", "min": V.min(0).tolist(), "max": V.max(0).tolist()},
                        {"bufferView": 1, "componentType": 5126, "count": n, "type": "VEC3"}, {"bufferView": 2, "componentType": 5126, "count": n, "type": "VEC2"}]}
    jb = pad(json.dumps(js, separators=(",", ":")).encode(), b" ")
    total = 12 + 8 + len(jb) + 8 + len(bin_)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total))
        f.write(struct.pack("<II", len(jb), 0x4E4F534A)); f.write(jb)
        f.write(struct.pack("<II", len(bin_), 0x004E4942)); f.write(bin_)
    return str(path)


def read_glb_summary(path):
    """Minimal GLB parser used by the tests: -> dict(json, positions (n,3), uvs (n,2), png bytes)."""
    b = Path(path).read_bytes()
    magic, ver, total = struct.unpack("<III", b[:12])
    assert magic == 0x46546C67 and ver == 2 and total == len(b)
    jl, jt = struct.unpack("<II", b[12:20]); js = json.loads(b[20:20 + jl])
    o = 20 + jl
    bl, bt = struct.unpack("<II", b[o:o + 8]); binb = b[o + 8:o + 8 + bl]
    bv = js["bufferViews"]
    def arr(i, dt, w):
        v = bv[i]; return np.frombuffer(binb[v["byteOffset"]:v["byteOffset"] + v["byteLength"]], dt).reshape(-1, w)
    return {"json": js, "positions": arr(0, np.float32, 3), "normals": arr(1, np.float32, 3), "uvs": arr(2, np.float32, 2),
            "png": binb[bv[3]["byteOffset"]:bv[3]["byteOffset"] + bv[3]["byteLength"]]}


# ------------------------------------------------------------------------------------------------ rendering / evaluation
def render_textured(scene_d: Cm.Scene, uv, pyr, view: View, scale=1.0, tex_texel_mm=3.0):
    """Ray-cast the decimated patch into ``view`` and sample the texture (mip level from the footprint). -> dict(rgb (H,W,3) float 0..255, hit, z)"""
    K = view.K.copy(); K[:2] *= scale
    W, H = int(round(view.W * scale)), int(round(view.H * scale))
    r = scene_d.cast(K, view.T_wc, W, H)
    hit = r["hit"]
    out = np.zeros((H, W, 3), np.float32)
    if not hit.any():
        return {"rgb": out, "hit": hit, "z": r["z"]}
    tri = r["tri"][hit]; b1 = r["b1"][hit]; b2 = r["b2"][hit]; b0 = 1 - b1 - b2
    uvh = b0[:, None] * uv[tri, 0] + b1[:, None] * uv[tri, 1] + b2[:, None] * uv[tri, 2]
    zmed = float(np.median(r["z"][hit]))
    foot = zmed / (K[0, 0]) * 1e3
    lvl = int(np.clip(np.floor(np.log2(max(foot / tex_texel_mm, 1.0))), 0, len(pyr) - 1))
    tx = pyr[lvl]; S = tx.shape[0]
    mx = (uvh[:, 0] * S - 0.5).astype(np.float32); my = ((1 - uvh[:, 1]) * S - 0.5).astype(np.float32)
    n = len(mx); w = 2048; rows = -(-n // w)
    m1 = np.zeros(rows * w, np.float32); m2 = np.zeros(rows * w, np.float32); m1[:n] = mx; m2[:n] = my
    c = cv2.remap(tx, m1.reshape(rows, w), m2.reshape(rows, w), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).reshape(-1, 3)[:n]
    out[hit] = c
    return {"rgb": out, "hit": hit, "z": r["z"], "mip": lvl}


def tex_pyramid(tex, levels=4):
    p = [tex.astype(np.float32)]
    for _ in range(levels - 1):
        p.append(cv2.pyrDown(p[-1]))
    return p


def _ssim(a, b, mask):
    C1, C2 = (0.01 * 255) ** 2, (0.03 * 255) ** 2
    g = lambda x: cv2.GaussianBlur(x, (0, 0), 1.5)
    mu_a, mu_b = g(a), g(b)
    saa = g(a * a) - mu_a ** 2; sbb = g(b * b) - mu_b ** 2; sab = g(a * b) - mu_a * mu_b
    s = ((2 * mu_a * mu_b + C1) * (2 * sab + C2)) / ((mu_a ** 2 + mu_b ** 2 + C1) * (saa + sbb + C2))
    return float(s[mask].mean())


def _gradmag(g):
    return np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3))


def image_metrics(rgb_render, img_bgr, mask):
    """Held-out comparison on ``mask`` (bool HxW): grey PSNR/SSIM raw, gain-corrected, shift-compensated; sharpness ratios; edge alignment."""
    gi = Cm.gray(img_bgr).astype(np.float32)
    gr = cv2.cvtColor(np.clip(rgb_render, 0, 255).astype(np.uint8)[:, :, ::-1], cv2.COLOR_BGR2GRAY).astype(np.float32)
    if mask.sum() < 3000:
        return None
    out = {"pixels": int(mask.sum())}
    def psnr(a, b):
        mse = float(((a - b)[mask] ** 2).mean()); return float(10 * np.log10(255 ** 2 / max(mse, 1e-6)))
    out["psnr"] = psnr(gr, gi); out["ssim"] = _ssim(gr, gi, mask)
    gain = float(np.median(gi[mask]) / max(np.median(gr[mask]), 1.0))
    grc = np.clip(gr * gain, 0, 255)
    out["gain"] = gain; out["psnr_gain_corrected"] = psnr(grc, gi); out["ssim_gain_corrected"] = _ssim(grc, gi, mask)
    # global shift (render relative to image) by phase correlation of gradient magnitudes
    a = _gradmag(cv2.GaussianBlur(grc, (0, 0), 1.0)) * mask; b = _gradmag(cv2.GaussianBlur(gi, (0, 0), 1.0)) * mask
    sh = (0.0, 0.0)
    if a.std() > 1e-3 and b.std() > 1e-3:
        win = cv2.createHanningWindow((a.shape[1], a.shape[0]), cv2.CV_32F)
        (dx, dy), resp = cv2.phaseCorrelate(a.astype(np.float32), b.astype(np.float32), win)
        if resp > 0.05 and np.hypot(dx, dy) < 12:
            sh = (float(dx), float(dy))
        out["shift_px"] = [float(dx), float(dy)]; out["shift_response"] = float(resp)
    M = np.float32([[1, 0, -sh[0]], [0, 1, -sh[1]]])
    gis = cv2.warpAffine(gi, M, (gi.shape[1], gi.shape[0]), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    out["psnr_shift_compensated"] = float(10 * np.log10(255 ** 2 / max(float(((grc - gis)[mask] ** 2).mean()), 1e-6)))
    out["ssim_shift_compensated"] = _ssim(grc, gis, mask)
    # sharpness: gradient energy and Laplacian variance ratios
    ga, gb = _gradmag(gr), _gradmag(gi)
    out["grad_ratio"] = float(np.median(ga[mask]) / max(np.median(gb[mask]), 1e-6))
    out["grad_p90_ratio"] = float(np.percentile(ga[mask], 90) / max(np.percentile(gb[mask], 90), 1e-6))
    la = cv2.Laplacian(gr, cv2.CV_32F)[mask].var(); lb = cv2.Laplacian(gi, cv2.CV_32F)[mask].var()
    out["lapvar_ratio"] = float(la / max(lb, 1e-6))
    # edge alignment (strong-gradient edges of the render vs the image, chamfer in px)
    def edges(g):
        gg = _gradmag(cv2.GaussianBlur(g, (0, 0), 1.0))
        t = np.percentile(gg[mask], 90)
        e = cv2.Canny(np.clip(g, 0, 255).astype(np.uint8), 0.5 * t / 4, 1.5 * t / 4)       # Sobel(3x3) ~ 4x per-pixel step
        return (e > 0) & mask
    ea, eb = edges(grc), edges(gi)
    if ea.sum() > 50 and eb.sum() > 50:
        da = cv2.distanceTransform((~ea).astype(np.uint8), cv2.DIST_L2, 3); db = cv2.distanceTransform((~eb).astype(np.uint8), cv2.DIST_L2, 3)
        out["edge_dist_img_to_render_px_median"] = float(np.median(da[eb])); out["edge_dist_render_to_img_px_median"] = float(np.median(db[ea]))
        out["edge_f1_2px"] = float(2 * (db[ea] <= 2).mean() * (da[eb] <= 2).mean() / max((db[ea] <= 2).mean() + (da[eb] <= 2).mean(), 1e-9))
    return out


def vertex_colour_recolor(Vp, Fp, views, occ, p: UVParams, normals=None):
    """Baseline B: dense-patch vertex colours re-estimated from the SAME training views (visibility-tested, weight cos^2 / z). -> (n,3) 0..1 RGB"""
    N = normals if normals is not None else T.vertex_normals(Vp, Fp)
    num = np.zeros((len(Vp), 3)); den = np.zeros(len(Vp))
    smp = Sampler(views, occ)
    for k, v in enumerate(views):
        d = v.centre - Vp
        dist = np.linalg.norm(d, axis=1)
        cs = np.abs(np.einsum("ij,ij->i", N, d / np.maximum(dist, 1e-9)[:, None]))
        sel = np.nonzero((dist > p.min_range) & (dist < p.max_range) & (cs > 0.3))[0]
        if not len(sel):
            continue
        c, ok = smp.sample(k, Vp[sel])
        sel = sel[ok]; c = c[ok]
        w = cs[sel] ** 2 / np.maximum(dist[sel], 0.3)
        num[sel] += w[:, None] * c; den[sel] += w
    out = np.zeros((len(Vp), 3)); has = den > 0
    out[has] = num[has] / den[has, None]
    return out[:, ::-1] / 255.0, has


def evaluate_holdout(dec_scene, uv, tex, dense_scene_patch: Cm.Scene, dense_cols_variants: dict, occ: Cm.Scene, hold_views, p: UVParams, texel_mm, tag="", log=print, save_dir=None, fig_n=3):
    """Per held-out frame metrics for the textured patch and each dense-vertex-colour variant."""
    pyr = tex_pyramid(tex)
    rows = []
    figs = 0
    for k, v in enumerate(hold_views):
        img = v.image()
        rt = render_textured(dec_scene, uv, pyr, v, 1.0, texel_mm)
        if rt["hit"].mean() < 0.004:
            continue
        zb = occ.cast(v.K, v.T_wc, v.W, v.H)["z"]
        ok = rt["hit"] & (np.abs(zb - rt["z"]) < 0.015 + 0.01 * rt["z"])
        # drop geometric silhouettes / depth edges (render differs from the image there for geometry reasons)
        zz = np.where(rt["hit"], rt["z"], 0).astype(np.float32)
        jump = (cv2.dilate(zz, np.ones((3, 3), np.uint8)) - cv2.erode(np.where(rt["hit"], zz, 9e3).astype(np.float32), np.ones((3, 3), np.uint8))) > 0.02 * np.maximum(zz, 0.3)
        ok &= ~(cv2.dilate((jump | ~rt["hit"]).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0)
        row = {"frame": v.idx, "z_med": float(np.median(rt["z"][rt["hit"]])), "mask_px": int(ok.sum()), "mip": rt.get("mip")}
        m_tex = image_metrics(rt["rgb"], img, ok)
        if m_tex is None:
            continue
        row["uv_texture"] = m_tex
        rend = {"uv_texture": rt["rgb"]}
        for name, (Vc, Fc, Cc, scn) in dense_cols_variants.items():
            from .texq import render_colour
            rr = render_colour(scn, Cc, v.K, v.T_wc, v.W, v.H)
            m = image_metrics(rr["col"], img, ok)
            if m is not None:
                row[name] = m
            rend[name] = rr["col"]
        rows.append(row)
        if save_dir and figs < fig_n and k % max(len(hold_views) // fig_n, 1) == 0:
            _crop_fig(Path(save_dir) / f"holdout_{tag}_f{v.idx}.jpg", img, rend, ok)
            figs += 1
        if (k + 1) % 10 == 0:
            log(f"holdout {k + 1}/{len(hold_views)}")
    return rows


def _crop_fig(path, img, rend, ok, pad=20, max_side=520):
    ys, xs = np.nonzero(ok)
    y0, y1 = max(ys.min() - pad, 0), min(ys.max() + pad, img.shape[0]); x0, x1 = max(xs.min() - pad, 0), min(xs.max() + pad, img.shape[1])
    # crop to the densest 480 px window to keep figures readable
    cy, cx = int(np.median(ys)), int(np.median(xs))
    h = max_side // 2
    y0, y1 = max(cy - h, y0), min(cy + h, y1); x0, x1 = max(cx - h, x0), min(cx + h, x1)
    tiles = [img[y0:y1, x0:x1].copy()]
    names = ["RGB held-out"]
    for k, r in rend.items():
        t = np.clip(r[y0:y1, x0:x1], 0, 255).astype(np.uint8)[:, :, ::-1].copy()
        t[~ok[y0:y1, x0:x1]] = (t[~ok[y0:y1, x0:x1]] * 0.4).astype(np.uint8)
        tiles.append(t); names.append(k)
    for t, nme in zip(tiles, names):
        Cm.label(t, nme, (6, 20), 0.5)
    Cm.fig_save(path, np.concatenate(tiles, 1))


# ------------------------------------------------------------------------------------------------ driver
def choose_frames(sess, centre, p: UVParams, box_pts=None):
    """Candidate frames that see the patch centre between min/max range (and in front of the camera); -> (train_idx, hold_idx, info)"""
    K, W, H = sess.K_rgb(1.0)
    T = sess.T_wc_rgb
    Tcw = np.linalg.inv(T)
    Q = (Tcw[:, :3, :3] @ centre) + Tcw[:, :3, 3]
    z = Q[:, 2]
    u = Q[:, 0] / np.where(z > 0.1, z, 1) * K[0, 0] + K[0, 2]; v = Q[:, 1] / np.where(z > 0.1, z, 1) * K[1, 1] + K[1, 2]
    ok = (z > p.min_range) & (z < p.max_range) & (u > -0.3 * W) & (u < 1.3 * W) & (v > -0.3 * H) & (v < 1.3 * H)
    cand = np.nonzero(ok)[0]
    if len(cand) < 20:
        raise RuntimeError(f"only {len(cand)} candidate frames see the patch")
    rng = np.random.default_rng(p.seed)
    # held-out blocks: evenly spaced contiguous runs inside the candidate set
    runs = np.split(cand, np.nonzero(np.diff(cand) > 3)[0] + 1)
    runs = [r for r in runs if len(r) >= p.holdout_len + 4]
    blocks = []
    if runs:
        pos = np.linspace(0, sum(len(r) for r in runs) - p.holdout_len, p.holdout_blocks + 2)[1:-1]
        flat = np.concatenate(runs)
        for q in pos:
            s = int(q); b = flat[s:s + p.holdout_len]
            if len(b) == p.holdout_len and b[-1] - b[0] <= p.holdout_len + 4:
                blocks.append(b)
    hold = np.unique(np.concatenate([b[::3] for b in blocks])) if blocks else cand[::max(len(cand) // 10, 1)]
    excl = np.zeros(len(T), bool)
    for b in blocks:
        excl[max(b[0] - p.holdout_gap, 0): b[-1] + p.holdout_gap + 1] = True
    train = cand[~excl[cand]][::p.train_stride]
    # distance of every held-out camera to the nearest training camera (m, deg)
    from scipy.spatial.transform import Rotation as R
    tc = T[train][:, :3, 3]; kd = cKDTree(tc)
    dist, j = kd.query(T[hold][:, :3, 3])
    ang = []
    for i, jj in zip(hold, j):
        Rr = T[i][:3, :3].T @ T[train[jj]][:3, :3]
        ang.append(np.degrees(np.linalg.norm(R.from_matrix(Rr).as_rotvec())))
    info = {"candidates": int(len(cand)), "train": int(len(train)), "holdout": int(len(hold)), "blocks": len(blocks),
            "holdout_to_nearest_train_cam_m": {"median": float(np.median(dist)), "p90": float(np.percentile(dist, 90))},
            "holdout_to_nearest_train_cam_deg": {"median": float(np.median(ang)), "p90": float(np.percentile(ang, 90))}}
    return train, hold, info


def summarize(rows, methods):
    out = {}
    keys = ["psnr", "ssim", "psnr_gain_corrected", "ssim_gain_corrected", "psnr_shift_compensated", "ssim_shift_compensated", "grad_ratio", "grad_p90_ratio", "lapvar_ratio",
            "edge_dist_img_to_render_px_median", "edge_dist_render_to_img_px_median", "edge_f1_2px"]
    for m in methods:
        d = {"frames": int(sum(1 for r in rows if m in r))}
        for k in keys:
            v = [r[m][k] for r in rows if m in r and k in r[m]]
            if v:
                d[k] = float(np.median(v))
        sh = [np.hypot(*r[m]["shift_px"]) for r in rows if m in r and "shift_px" in r[m]]
        if sh:
            d["shift_px_median"] = float(np.median(sh))
        out[m] = d
    return out


def perturb_views(views, sigma_px, seed=0):
    """Return copies of the views with a random principal-point shift (gaussian, sigma px per axis) = pure image-plane misalignment."""
    if sigma_px <= 0:
        return views
    rng = np.random.default_rng(seed)
    out = []
    for v in views:
        K = v.K.copy(); K[0, 2] += rng.normal(0, sigma_px); K[1, 2] += rng.normal(0, sigma_px)
        out.append(View(v.idx, K, v.T_wc, v.W, v.H, v._load))
    return out


def run_patch(mesh_ply, cache_dir, traj_csv, box, out_dir, name="patch", plane=None, params: UVParams | None = None, log=print, figures=True, variants: dict | None = None) -> dict:
    """``variants``: {label: {UVParams overrides}}; the first one is exported (OBJ/MTL/PNG/GLB); all are evaluated on the held-out frames against the dense
    vertex-colour baselines.  Decimation, atlas and (per pose_noise/consistency setting) view scores are shared."""
    p0 = params or UVParams()
    variants = variants or {"uv": {}}
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    t_all = time.time()
    V, F, C = Cm.load_mesh(mesh_ply, colors=True)
    Vp, Fp, Cp, fi = extract_patch(V, F, C, box, plane)
    rep = {"name": name, "mesh": str(mesh_ply), "box": list(box), "params": asdict(p0), "patch": {"dense_triangles": len(Fp), "dense_vertices": len(Vp), "area_m2": float(T.face_normals_area(Vp, Fp)[1].sum())}}
    log(f"patch {name}: {len(Fp)} tris, {rep['patch']['area_m2']:.2f} m2")
    tm = {}
    t0 = time.time(); Vd, Fd, dinfo = decimate_patch(Vp, Fp, p0.edge_mm); tm["decimate"] = time.time() - t0; rep["decimation"] = dinfo
    log(f"decimated -> {len(Fd)} tris, dev p99 {dinfo['dev_dec_to_dense_mm']['p99']:.2f} mm")
    uv, S, tid, ainfo = make_atlas(Vd, Fd, p0, log); rep["atlas"] = ainfo; tm["atlas"] = ainfo["seconds_atlas"] + ainfo["seconds_tid"]
    nb = face_neighbours(Fd)
    cen = V[F].mean(1)
    lo = np.array(box[:3]) - p0.occluder_margin; hi = np.array(box[3:]) + p0.occluder_margin
    occ = Cm.Scene(V, F[np.all((cen >= lo) & (cen <= hi), axis=1)])
    sess = Cm.Session(cache_dir, traj_csv)
    train, hold, finfo = choose_frames(sess, Vp.mean(0), p0); rep["frames"] = finfo
    tv0 = session_views(sess, train); hv = session_views(sess, hold)
    log(f"frames: {finfo}")
    dec_scene = Cm.Scene(Vd, Fd); dense_scene = Cm.Scene(Vp, Fp)
    score_cache = {}
    vtex = {}
    vinfo = {}
    base_variants = {}
    for vi, (vname, ov) in enumerate(variants.items()):
        p = UVParams(**{**asdict(p0), **ov})
        key = (p.pose_noise_px, p.consistency, p.min_cos, p.min_vis)
        tv = perturb_views(tv0, p.pose_noise_px, p.seed)
        if key not in score_cache:
            t0 = time.time(); sc_, vrows = score_views(Vd, Fd, tv, occ, p, ainfo["texel_mm"], log); score_cache[key] = (sc_, time.time() - t0)
            tm[f"score_views_{len(score_cache)}"] = score_cache[key][1]
        scores = score_cache[key][0]
        t0 = time.time(); label, top = label_views(scores, Fd, nb, p)
        seen = label >= 0
        vinfo[vname] = {"overrides": ov, "faces_seen_fraction": float(seen.mean()), "views_used": int(len(np.unique(label[seen]))),
                        "seam_edge_fraction": float(np.mean((label[np.maximum(nb, 0)] != label[:, None])[(nb >= 0) & seen[:, None]])) if seen.any() else None}
        tex, binfo, gains = bake(Vd, Fd, uv, S, tid, tv, occ, label, top, nb, p, scores=scores, dense_colour=(Vp, Cp), log=log)
        tex = dilate_gutter(tex, tid)
        vinfo[vname]["bake"] = binfo; vinfo[vname]["seconds_label_bake"] = time.time() - t0
        vtex[vname] = tex
        if vi == 0:
            t0 = time.time()
            obj = write_obj(out / f"{name}.obj", Vd, Fd, uv, tex, name)
            glb = write_glb(out / f"{name}.glb", Vd, Fd, uv, tex)
            tm["export"] = time.time() - t0
            rep["files"] = {"obj": obj, "mtl": str(out / f"{name}.mtl"), "png": str(out / f"{name}.png"), "glb": glb,
                            "png_bytes": (out / f"{name}.png").stat().st_size, "glb_bytes": Path(glb).stat().st_size, "obj_bytes": Path(obj).stat().st_size}
            t0 = time.time()
            colB, has = vertex_colour_recolor(Vp, Fp, tv, occ, p)
            colB[~has] = Cp[~has]
            tm["vertex_baseline"] = time.time() - t0
            base_variants = {"vertex_p14": (Vp, Fp, Cp, dense_scene), "vertex_same_views": (Vp, Fp, colB.astype(np.float32), dense_scene)}
    rep["variants"] = vinfo
    t0 = time.time()
    rows = evaluate_holdout_multi(dec_scene, uv, vtex, base_variants, occ, hv, p0, ainfo["texel_mm"], tag=name, log=log, save_dir=out if figures else None)
    tm["evaluate"] = time.time() - t0
    rep["holdout"] = summarize(rows, list(vtex) + list(base_variants))
    rep["holdout_frames"] = rows
    rep["timing_s"] = tm; rep["total_s"] = time.time() - t_all
    rep["peak_rss_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    if figures:
        first = next(iter(vtex))
        Cm.fig_save(out / f"{name}_atlas_preview.jpg", cv2.resize(vtex[first][:, :, ::-1], (1024, 1024), interpolation=cv2.INTER_AREA))
    Cm.dump_json(out / f"{name}_report.json", rep)
    np.savez_compressed(out / f"{name}_arrays.npz", V=Vd, F=Fd, uv=uv)
    Cm.write_manifest(out / f"{name}_manifest.json", mesh_ply, {"obj": rep["files"]["obj"], "png": rep["files"]["png"], "glb": rep["files"]["glb"]}, {"box": list(box), **asdict(p0), "variants": variants}, "p16.uvtex.run_patch")
    return rep


def evaluate_holdout_multi(dec_scene, uv, texs: dict, dense_variants: dict, occ, hold_views, p, texel_mm, tag="", log=print, save_dir=None, fig_n=3):
    from .texq import render_colour
    pyrs = {k: tex_pyramid(t) for k, t in texs.items()}
    rows = []; figs = 0
    for k, v in enumerate(hold_views):
        img = v.image()
        rts = {n: render_textured(dec_scene, uv, py, v, 1.0, texel_mm) for n, py in pyrs.items()}
        r0 = next(iter(rts.values()))
        if r0["hit"].mean() < 0.004:
            continue
        zb = occ.cast(v.K, v.T_wc, v.W, v.H)["z"]
        ok = r0["hit"] & (np.abs(zb - r0["z"]) < 0.015 + 0.01 * r0["z"])
        zz = np.where(r0["hit"], r0["z"], 0).astype(np.float32)
        jump = (cv2.dilate(zz, np.ones((3, 3), np.uint8)) - cv2.erode(np.where(r0["hit"], zz, 9e3).astype(np.float32), np.ones((3, 3), np.uint8))) > 0.02 * np.maximum(zz, 0.3)
        ok &= ~(cv2.dilate((jump | ~r0["hit"]).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0)
        row = {"frame": v.idx, "z_med": float(np.median(r0["z"][r0["hit"]])), "mask_px": int(ok.sum()), "mip": r0.get("mip")}
        rend = {}
        good = True
        for n, rt in rts.items():
            m = image_metrics(rt["rgb"], img, ok)
            if m is None:
                good = False; break
            row[n] = m; rend[n] = rt["rgb"]
        if not good:
            continue
        for n, (Vc, Fc, Cc, scn) in dense_variants.items():
            rr = render_colour(scn, Cc, v.K, v.T_wc, v.W, v.H)
            m = image_metrics(rr["col"], img, ok)
            if m is not None:
                row[n] = m
            rend[n] = rr["col"]
        rows.append(row)
        if save_dir and figs < fig_n and k % max(len(hold_views) // fig_n, 1) == 0:
            _crop_fig(Path(save_dir) / f"holdout_{tag}_f{v.idx}.jpg", img, rend, ok)
            figs += 1
        if (k + 1) % 10 == 0:
            log(f"holdout {k + 1}/{len(hold_views)}")
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m insight_mapping.p16.uvtex")
    sp = ap.add_subparsers(dest="cmd", required=True)
    a = sp.add_parser("patch"); a.add_argument("--mesh", required=True); a.add_argument("--cache", required=True); a.add_argument("--traj", required=True)
    a.add_argument("--box", required=True, help="x0,y0,z0,x1,y1,z1"); a.add_argument("--plane", help="nx,ny,nz,d,band"); a.add_argument("--out", required=True); a.add_argument("--name", default="patch")
    a.add_argument("--params", default="{}", help="json overrides of UVParams"); a.add_argument("--variants", default=None, help="json {label:{overrides}}; first is exported")
    ns = ap.parse_args(argv)
    box = [float(x) for x in ns.box.split(",")]
    plane = None
    if ns.plane:
        q = [float(x) for x in ns.plane.split(",")]; plane = (q[:3], q[3], q[4])
    p = UVParams(**json.loads(ns.params))
    r = run_patch(ns.mesh, ns.cache, ns.traj, box, ns.out, ns.name, plane, p, variants=json.loads(ns.variants) if ns.variants else None)
    print(json.dumps(Cm.jsonable({k: r[k] for k in ("patch", "decimation", "atlas", "variants", "holdout", "timing_s", "total_s", "peak_rss_mib")}), indent=1))


if __name__ == "__main__":
    main()
