"""P1.7 R1 — attribution research helpers (read-only reuse of frozen p14 depthq/tsdf; no pipeline parameter is changed).

Question: where do plane waviness, edge erosion and thin-object loss come from?  Sources separated here:
  (a) native depth       -> ``wall_*``  (real wall_test depth against the fused map plane) and ``synth_*`` (known-truth scene)
  (b) trajectory error   -> ``perturb_poses`` (known-magnitude jitter / drift) + ``route_disagreement`` (real route differences)
  (c) depth filtering    -> ``stage_counts`` (per-stage pixel counts on real frames, edge / thin pixels split out)
  (d) TSDF fusion        -> ``fuse_frames`` (same WeightedTSDF / weight_map / trunc_map / prefilter code as p14.tsdf) with variants,
                            compared against the no-TSDF reference ``plane_mean_map`` (trimmed mean of re-projected raw depth)

Everything is additive: reads caches / meshes only.  CPU numpy/scipy/cv2/open3d; ``fuse_frames`` needs CUDA (wrap in ``flock /tmp/p15_gpu.lock``).
Maintenance notes: docs/P16_VISUAL_QUALITY.md §5.
"""
from __future__ import annotations

import json
import time
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np
from scipy import ndimage

from ..p14 import depthq as dq
from . import common as Cm

# ------------------------------------------------------------------------------------------------ small geometry helpers


def plane_basis(n):
    """Orthonormal in-plane axes (e1, e2) for unit normal n."""
    n = np.asarray(n, float)
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(n, a); e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    return e1, e2


def fit_plane_lsq(X):
    """Least-squares plane through points X (N,3) -> (n, d) with n.x + d = 0."""
    c = X.mean(0)
    _, _, Vt = np.linalg.svd(X - c, full_matrices=False)
    n = Vt[2]
    return n, float(-n @ c)


def plane_waviness(V, n, d, center=None, radius=0.5, band=0.03):
    """B2 definition: vertices within ``band`` of the plane (n,d) and within ``radius`` (in-plane) of ``center``;
    returns dict(n, rms_to_ref plane, std_after_single_plane_fit, local_sigma_2cm_median).  Residuals in metres."""
    V = np.asarray(V, float)
    r = V @ n + d
    m = np.abs(r) < band
    P = V[m]
    if center is None:
        center = np.median(P, 0)
    q = P - center
    q -= np.outer(q @ n, n)
    s = np.linalg.norm(q, axis=1) < radius
    X = P[s]
    if len(X) < 50:
        return {"n": int(len(X))}
    n2, d2 = fit_plane_lsq(X)
    res = X @ n2 + d2
    ref = X @ n + d
    out = {"n": int(len(X)), "std_fit": float(res.std()), "mad_fit": float(1.4826 * np.median(np.abs(res - np.median(res)))),
           "rms_ref": float(np.sqrt(np.mean(ref ** 2))), "bias_ref": float(ref.mean())}
    # local 2 cm PCA sigma on a subsample
    from scipy.spatial import cKDTree
    t = cKDTree(X)
    idx = np.random.default_rng(0).choice(len(X), min(1500, len(X)), replace=False)
    sig = []
    for i in idx:
        nb = X[t.query_ball_point(X[i], 0.02)]
        if len(nb) >= 8:
            sig.append(np.sqrt(max(np.linalg.eigvalsh(np.cov(nb.T))[0], 0)))
    out["local_sigma_2cm"] = float(np.median(sig)) if sig else None
    return out


# ------------------------------------------------------------------------------------------------ (a)+(b) wall analysis on re-projected raw depth
class WallField:
    """Raw depth frames of a plane-dominated session re-projected onto a reference plane.

    For every selected depth frame stores sub-sampled pixels: residual r = n.X_w + d (m), camera depth z, pixel (u,v), in-plane coords (s,t)
    and frame id.  ``poses`` (T_world_depth, (N,4,4)) may be replaced to test trajectory variants without re-reading depth."""

    def __init__(self, seq: dq.DepthSeq, n, d, stride_frames=1, stride_px=4, zmin=0.25, zmax=3.0, flt=None, sigma=None):
        self.n, self.d = np.asarray(n, float), float(d)
        self.e1, self.e2 = plane_basis(self.n)
        self.K = seq.K
        self.frames = np.arange(0, len(seq), stride_frames)
        self.z, self.u, self.v, self.fi = [], [], [], []
        self.P = []                       # camera-frame points
        for i in self.frames:
            z = seq.depth(i)
            z[(z < zmin) | (z > zmax)] = 0
            if flt is not None:
                z = flt(z)
            P, v, u = dq.backproject(z, seq.K, stride_px)
            self.P.append(P.astype(np.float32)); self.u.append(u.astype(np.int16)); self.v.append(v.astype(np.int16))
            self.fi.append(np.full(len(P), i, np.int32))
        self.P = np.concatenate(self.P); self.u = np.concatenate(self.u); self.v = np.concatenate(self.v); self.fi = np.concatenate(self.fi)
        self.z = self.P[:, 2]
        self.T0 = np.asarray(seq.T_wd)

    def world(self, T=None):
        T = self.T0 if T is None else T
        Tf = T[self.fi]
        return np.einsum("nij,nj->ni", Tf[:, :3, :3], self.P.astype(np.float64)) + Tf[:, :3, 3]

    def resid(self, T=None):
        """-> (r, s, t)"""
        W = self.world(T)
        return W @ self.n + self.d, W @ self.e1, W @ self.e2


def trimmed_cell_map(r, s, t, tau, cell=0.01, bounds=None, min_count=3, weights=None, iters=2):
    """No-TSDF reference: per in-plane cell the trimmed mean of the residuals (|r - est| < tau around the cell median, like a
    TSDF's truncation band).  Returns (est (nx,ny) NaN where < min_count, count, (s0,t0))."""
    ok = np.abs(r) < 3 * tau if np.isscalar(tau) else np.abs(r) < 3 * tau
    s0, s1, t0, t1 = bounds if bounds is not None else (s[ok].min(), s[ok].max(), t[ok].min(), t[ok].max())
    nx, ny = int(np.ceil((s1 - s0) / cell)) + 1, int(np.ceil((t1 - t0) / cell)) + 1
    ix = np.floor((s - s0) / cell).astype(np.int64); iy = np.floor((t - t0) / cell).astype(np.int64)
    ok &= (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    flat = ix[ok] * ny + iy[ok]
    rr = r[ok]
    tt = tau[ok] if not np.isscalar(tau) else tau
    ww = np.ones(len(rr)) if weights is None else np.asarray(weights)[ok].astype(np.float64)
    order = np.argsort(flat, kind="stable")
    flat, rr, ww = flat[order], rr[order], ww[order]
    tt = tt[order] if not np.isscalar(tt) else tt
    uniq, st, cnt = np.unique(flat, return_index=True, return_counts=True)
    est = np.full(nx * ny, np.nan); count = np.zeros(nx * ny, np.int32)
    med = np.empty(len(uniq))
    for k, (a, c) in enumerate(zip(st, cnt)):
        med[k] = np.median(rr[a:a + c])
    medfull = np.repeat(med, cnt)
    for _ in range(iters):
        keep = np.abs(rr - medfull) < (tt if np.isscalar(tt) else tt)
        sums = np.add.reduceat(np.where(keep, rr * ww, 0.0), st); ks = np.add.reduceat(np.where(keep, ww, 0.0), st)
        med = np.where(ks > 0, sums / np.maximum(ks, 1), med)
        medfull = np.repeat(med, cnt)
    est[uniq] = np.where(cnt >= min_count, med, np.nan); count[uniq] = cnt
    return est.reshape(nx, ny), count.reshape(nx, ny), (s0, t0, cell)


def region_waviness(est, geo, center_st, radius=0.5):
    """Plane-fit residual std of a 2-D cell map (nan = empty) inside a disc (single plane fit over the disc, B2 metric)."""
    s0, t0, cell = geo
    nx, ny = est.shape
    S, T = np.meshgrid(s0 + (np.arange(nx) + .5) * cell, t0 + (np.arange(ny) + .5) * cell, indexing="ij")
    m = np.isfinite(est) & ((S - center_st[0]) ** 2 + (T - center_st[1]) ** 2 < radius ** 2)
    if m.sum() < 30:
        return {"n": int(m.sum())}
    A = np.stack([np.ones(m.sum()), S[m], T[m]], 1)
    z = est[m]
    c, *_ = np.linalg.lstsq(A, z, rcond=None)
    res = z - A @ c
    # fraction of the disc that is populated
    full = ((S - center_st[0]) ** 2 + (T - center_st[1]) ** 2 < radius ** 2).sum()
    return {"n": int(m.sum()), "fill": float(m.sum() / full), "std_fit": float(res.std()), "rms_ref": float(np.sqrt(np.mean(z ** 2))), "bias_ref": float(z.mean())}


def per_frame_plane_align(r, s, t, fi, gate=0.1, iters=3):
    """'Oracle pose' for rigid (3-dof: offset + 2 tilts) errors: robustly fit r = a + b s + c t per frame and subtract.
    Returns aligned residual and the per-frame (a,b,c)."""
    out = r.copy()
    coef = {}
    order = np.argsort(fi, kind="stable")
    f_sorted = fi[order]
    uniq, st, cnt = np.unique(f_sorted, return_index=True, return_counts=True)
    for f, a0, c0 in zip(uniq, st, cnt):
        ii = order[a0:a0 + c0]
        rr, ss, tt = r[ii], s[ii] - s[ii].mean(), t[ii] - t[ii].mean()
        m = np.abs(rr - np.median(rr)) < gate
        c = np.zeros(3)
        for _ in range(iters):
            if m.sum() < 50:
                break
            A = np.stack([np.ones(m.sum()), ss[m], tt[m]], 1)
            c, *_ = np.linalg.lstsq(A, rr[m], rcond=None)
            res = rr - (c[0] + c[1] * ss + c[2] * tt)
            sg = 1.4826 * np.median(np.abs(res[m])) + 1e-4
            m = np.abs(res) < max(3 * sg, 0.01)
        out[ii] = rr - (c[0] + c[1] * ss + c[2] * tt)
        coef[int(f)] = c
    return out, coef


def split_half_persistence(est_a, est_b, geo, center_st, radius=0.5):
    """Two independent (time-block interleaved) cell maps -> waviness shared by both halves (persistent, survives averaging more frames)
    vs the part that is not shared.  Uses plane-detrended maps inside the disc.  Returns dict(std_a, std_b, shared, unshared)."""
    s0, t0, cell = geo
    nx, ny = est_a.shape
    S, T = np.meshgrid(s0 + (np.arange(nx) + .5) * cell, t0 + (np.arange(ny) + .5) * cell, indexing="ij")
    m = np.isfinite(est_a) & np.isfinite(est_b) & ((S - center_st[0]) ** 2 + (T - center_st[1]) ** 2 < radius ** 2)
    if m.sum() < 50:
        return {"n": int(m.sum())}
    A = np.stack([np.ones(m.sum()), S[m], T[m]], 1)
    ra = est_a[m] - A @ np.linalg.lstsq(A, est_a[m], rcond=None)[0]
    rb = est_b[m] - A @ np.linalg.lstsq(A, est_b[m], rcond=None)[0]
    cov = float(np.mean(ra * rb))
    return {"n": int(m.sum()), "std_a": float(ra.std()), "std_b": float(rb.std()), "shared_std": float(np.sqrt(max(cov, 0))),
            "unshared_std_each": float(np.sqrt(max(0.5 * (ra.var() + rb.var()) - max(cov, 0), 0))), "corr": float(cov / (ra.std() * rb.std() + 1e-12))}


# ------------------------------------------------------------------------------------------------ (b) trajectory perturbation
def _expm_so3(w):
    th = np.linalg.norm(w, axis=-1, keepdims=True)
    k = w / np.maximum(th, 1e-12)
    K = np.zeros(w.shape[:-1] + (3, 3))
    K[..., 0, 1], K[..., 0, 2] = -k[..., 2], k[..., 1]
    K[..., 1, 0], K[..., 1, 2] = k[..., 2], -k[..., 0]
    K[..., 2, 0], K[..., 2, 1] = -k[..., 1], k[..., 0]
    th = th[..., None]
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def perturb_poses(T, kind="white", sigma_t=0.0, sigma_r_deg=0.0, corr_frames=1, seed=0, drift_per_m=0.0):
    """Known-magnitude pose error added to T (N,4,4) world<-sensor: R' = dR R (small rotation about the sensor centre, world-frame axes), t' = t + dt.
    kind  white : independent per frame;
          corr  : smooth AR noise, correlation length ``corr_frames`` frames (std preserved);
          drift : random-walk translation with std ``drift_per_m`` metre per metre travelled (+ rotation sigma_r_deg per metre).
    Returns T' (N,4,4)."""
    rng = np.random.default_rng(seed)
    N = len(T)
    if kind == "white":
        dt = rng.normal(0, sigma_t, (N, 3)); dw = np.radians(rng.normal(0, sigma_r_deg, (N, 3)))
    elif kind == "corr":
        def sm(x):
            if corr_frames <= 1:
                return x
            y = ndimage.gaussian_filter1d(x, corr_frames, axis=0, mode="nearest")
            return y / (y.std(0, keepdims=True) + 1e-12) * x.std(0, keepdims=True) if False else y / (y.std() + 1e-12) * x.std()
        dt = sm(rng.normal(0, 1, (N, 3))) * sigma_t; dw = np.radians(sm(rng.normal(0, 1, (N, 3))) * sigma_r_deg)
    elif kind == "drift":
        step = np.linalg.norm(np.diff(T[:, :3, 3], axis=0), axis=1)
        dist = np.r_[0, np.cumsum(step)]
        inc = np.sqrt(np.maximum(np.diff(dist, prepend=0), 0))[:, None]
        dt = np.cumsum(rng.normal(0, 1, (N, 3)) * inc, axis=0) * drift_per_m
        dw = np.radians(np.cumsum(rng.normal(0, 1, (N, 3)) * inc, axis=0) * sigma_r_deg)
    else:
        raise ValueError(kind)
    dR = _expm_so3(dw)
    out = T.copy()
    out[:, :3, :3] = dR @ T[:, :3, :3]          # rotation error about the SENSOR centre (world-frame axes)
    out[:, :3, 3] = T[:, :3, 3] + dt
    return out


def relative_pose_error(A, B, gaps=(1, 5, 15, 45)):
    """Disagreement of the RELATIVE motion between two pose arrays (N,4,4) over frame gaps: translation (mm) and rotation (deg)
    of D = (A_i^-1 A_j)^-1 (B_i^-1 B_j); global rigid offsets cancel.  Returns {gap: {t_mm_med_p90_p99, r_deg_med_p90_p99, n}}."""
    out = {}
    p = lambda x: [float(np.median(x)), float(np.percentile(x, 90)), float(np.percentile(x, 99))]
    for g in gaps:
        if len(A) <= g:
            continue
        RA = np.linalg.inv(A[:-g]) @ A[g:]
        RB = np.linalg.inv(B[:-g]) @ B[g:]
        D = np.linalg.inv(RA) @ RB
        dt = np.linalg.norm(D[:, :3, 3], axis=1) * 1e3
        c = np.clip((np.trace(D[:, :3, :3], axis1=1, axis2=2) - 1) / 2, -1, 1)
        out[int(g)] = {"t_mm_med_p90_p99": p(dt), "r_deg_med_p90_p99": p(np.degrees(np.arccos(c))), "n": int(len(dt))}
    return out


def route_disagreement(traj_a, traj_b, gaps=(1, 5, 15, 45), stamps=None):
    """Relative-pose disagreement between two trajectory csvs (P1.3 csv: T_world_rgb) at their common stamps (see relative_pose_error),
    plus the absolute position difference after mean removal.  NOTE two routes built on the same VIO share their common-mode error:
    this is a LOWER bound of the real pose uncertainty."""
    from ..slam import pipeline as sp
    ta, Ta = sp.read_trajectory_csv(traj_a)
    tb, Tb = sp.read_trajectory_csv(traj_b)
    st = np.intersect1d(ta, tb) if stamps is None else stamps
    A_, B_ = Ta[np.searchsorted(ta, st)], Tb[np.searchsorted(tb, st)]
    out = relative_pose_error(A_, B_, gaps)
    dpos = (A_[:, :3, 3] - B_[:, :3, 3]); dpos -= dpos.mean(0)
    out["abs_pos_diff_mm_after_mean_removal"] = {"rms": float(np.sqrt((dpos ** 2).sum(1).mean()) * 1e3), "max": float(np.linalg.norm(dpos, axis=1).max() * 1e3)}
    return out


# ------------------------------------------------------------------------------------------------ (c) per-stage mask counts
def edge_thin_masks(z, jump_abs=0.02, jump_rel=0.03, edge_px=3, thin_px=12):
    """Masks on a RAW depth frame: valid, edge band (<= edge_px of a jump edge) and thin components (inscribed width <= thin_px)."""
    from . import edgeq
    p = {**edgeq.DEFAULTS, "jump_abs": jump_abs, "jump_rel": jump_rel}
    ed = edgeq.raw_edges(z, p)
    valid = ed["valid"]
    je = ed["jump_near"] | ed["jump_far"]
    near_edge = ndimage.binary_dilation(je, iterations=edge_px) & valid if je.any() else np.zeros_like(valid)
    surf = valid & ~je
    nlab, lab = cv2.connectedComponents(surf.astype(np.uint8), connectivity=4)
    thin = np.zeros_like(valid)
    if nlab > 1:
        dt = cv2.distanceTransform(surf.astype(np.uint8), cv2.DIST_L2, 3)
        area = np.bincount(lab.ravel(), minlength=nlab)
        wmax = ndimage.maximum(dt, lab, index=np.arange(nlab))
        tc = (2 * np.asarray(wmax) <= thin_px) & (area >= 30); tc[0] = False
        thin = tc[lab]
    return {"valid": valid, "edge": near_edge, "thin": thin, "thick": valid & ~thin}


def stage_counts(z_raw, cfg: dq.FilterConfig | None = None, sigma: dq.SigmaModel | None = None, K=None, fB=None):
    """Instrumented copy of ``dq.prefilter`` (same order, same functions): count of pixels removed at each stage, split into
    all / edge-band / thin-component / thick pixels (classes defined on the RAW frame, not on the already filtered one).
    Returns {stage: {cls: removed_count}, 'raw': {cls: n}} — stages: range, border, flying_mixed (mixed vs isolated rule), spatial, grazing."""
    cfg = cfg or dq.FilterConfig(); sigma = sigma or dq.SigmaModel()
    z0 = z_raw.astype(np.float32)
    m = edge_thin_masks(z0)
    cls = {"all": m["valid"], "edge": m["edge"], "thin": m["thin"], "thick": m["thick"]}
    out = {"raw": {k: int(v.sum()) for k, v in cls.items()}}
    z = z0.copy()
    cur = z > 0

    def rec(name, znew):
        nonlocal cur
        now = znew > 0
        gone = cur & ~now
        out[name] = {k: int((gone & v).sum()) for k, v in cls.items()}
        cur = now
    z[(z < cfg.depth_min) | (z > cfg.depth_max)] = 0
    rec("range", z)
    if cfg.border_px > 0:
        b = cfg.border_px; z[:b] = 0; z[-b:] = 0; z[:, :b] = 0; z[:, -b:] = 0
    rec("border", z)
    if cfg.flying == "mixed":
        valid = z > 0
        t = (cfg.flying_k * sigma(z) + cfg.flying_abs).astype(np.float32)
        big = np.where(valid, z, 0).astype(np.float32); small = np.where(valid, z, 1e6).astype(np.float32)
        ker = np.ones((3, 3), np.uint8)
        mixed = (cv2.dilate(big, ker) - z > t) & (z - cv2.erode(small, ker) > t)
        cnt = np.zeros(z.shape, np.int32); zp = np.pad(z, 1); H, W = z.shape
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy == 0 and dx == 0:
                    continue
                nb = zp[1 + dy:1 + dy + H, 1 + dx:1 + dx + W]
                cnt += ((nb > 0) & (np.abs(nb - z) < t)).astype(np.int32)
        iso = cnt < 3
        zm = z.copy(); zm[valid & mixed] = 0
        rec("flying_mixed_rule", zm)
        zi = zm.copy(); zi[(zm > 0) & iso] = 0   # isolated rule evaluated after the mixed rule (order only affects attribution of overlap)
        rec("flying_isolated_rule", zi)
        z = zi
    elif cfg.flying == "span":
        z = dq.flying_span(z, cfg.flying_rel); rec("flying_span", z)
    out["kept"] = {k: int(((z > 0) & v).sum()) for k, v in cls.items()}
    return out


def merge_counts(a, b):
    if a is None:
        return b
    return {s: {k: a[s][k] + b[s][k] for k in a[s]} for s in a}


# ------------------------------------------------------------------------------------------------ (d) multi-view support (observation count)
def warp_depth_weight(z_src, w_src, T_dst_src, K, shape):
    """Forward z-buffer warp of depth AND a per-pixel weight image into a camera with the same intrinsics (nearest sample wins)."""
    H, W = shape
    P, v, u = dq.backproject(z_src, K)
    Q = P @ T_dst_src[:3, :3].T + T_dst_src[:3, 3]
    ok = Q[:, 2] > 0.05
    Q, ww = Q[ok], w_src[v[ok], u[ok]]
    uu = np.round(Q[:, 0] / Q[:, 2] * K[0, 0] + K[0, 2]).astype(int); vv = np.round(Q[:, 1] / Q[:, 2] * K[1, 1] + K[1, 2]).astype(int)
    m = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
    uu, vv, zz, ww = uu[m], vv[m], Q[m, 2].astype(np.float32), ww[m]
    order = np.argsort(-zz)            # far first; later writes (nearer) win
    zo = np.zeros((H, W), np.float32); wo = np.zeros((H, W), np.float32)
    zo[vv[order], uu[order]] = zz[order]; wo[vv[order], uu[order]] = ww[order]
    return zo, wo


def support_counts(seq: dq.DepthSeq, i, neighbours, cfg: dq.FilterConfig | None = None, sigma=None, tcfg=None, cache=None):
    """For reference frame i: for every filtered valid pixel count the neighbour frames (indices ``neighbours``) whose re-projected
    filtered depth agrees (|dz| < 1 cm + 2 % z) and the accumulated TSDF weight sum (own weight + weights of the agreeing neighbour pixels,
    p14.tsdf.weight_map).  This is the multi-view support the extraction threshold (min_weight, default 5) works on.
    Returns dict(zf, z_raw, count (H,W) int, wsum (H,W) float)."""
    from ..p14 import tsdf
    cfg = cfg or dq.FilterConfig(); sigma = sigma or dq.SigmaModel(); tcfg = tcfg or tsdf.TSDFConfig()
    K = seq.K
    cache = {} if cache is None else cache

    def filt(j):
        if j not in cache:
            zf_ = dq.prefilter(seq.depth(j), cfg, sigma, K, seq.fB)
            cache[j] = (zf_, tsdf.weight_map(zf_, tcfg, K))
        return cache[j]
    z0 = seq.depth(i)
    zf, wf_ = filt(i)
    cnt = np.zeros(zf.shape, np.int32); ws = wf_.copy()
    tol = 0.01 + 0.02 * zf
    Ti = np.linalg.inv(seq.T_wd[i])
    for j in neighbours:
        if j == i or j < 0 or j >= len(seq):
            continue
        zn, wn = filt(j)
        w, ww = warp_depth_weight(zn, wn, Ti @ seq.T_wd[j], K, zf.shape)
        agree = (w > 0) & (zf > 0) & (np.abs(w - zf) < tol)
        cnt += agree; ws += np.where(agree, ww, 0)
    return {"zf": zf, "z_raw": z0, "count": cnt, "wsum": ws}


def effective_weight_map(shape, K, cfg=None):
    """Per-pixel TSDF observation weight under the default config (border ramp x radial Gaussian; const base) — p14.tsdf.weight_map."""
    from ..p14 import tsdf
    z = np.ones(shape, np.float32)
    return tsdf.weight_map(z, cfg or tsdf.TSDFConfig(), K)


# ------------------------------------------------------------------------------------------------ synthetic known-truth scene
def synth_scene(plane_n, plane_d, centre_w, rods_mm=(5, 10, 20, 40), rod_h=0.5, rod_off=0.12, step=True, rod_gap=0.14, texture=True):
    """Wall (plane n.x + d = 0 with unit n pointing TOWARD the camera side) + vertical rods standing ``rod_off`` in front of it +
    a rectangular step (table-edge like) slab.  ``centre_w`` = world point on the wall around which the objects are arranged.
    Returns dict(V, F, parts{name: (V, F)}, objs[list of dict(name, width_mm, gt_pts)]) with the union mesh for ray casting.
    The rods are cylinders (12 facets) -> width = diameter; the slab is a 0.30 x 0.25 x 0.12 box (edge/step test)."""
    import open3d as o3d
    n = np.asarray(plane_n, float)
    e1, e2 = plane_basis(n)
    up = np.array([0, 0, 1.0]); up_in = up - (up @ n) * n
    e_up = up_in / np.linalg.norm(up_in); e_h = np.cross(n, e_up); e_h /= np.linalg.norm(e_h)
    c = np.asarray(centre_w, float); c = c - (c @ n + plane_d) * n
    parts = {}
    # wall = big quad (4 m x 4 m), subdivided so that nothing is sensitive to long triangles
    S = 2.5
    corners = np.array([c + a * e_h * S + b * e_up * S for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    Fw = np.array([[0, 1, 2], [0, 2, 3]])
    parts["wall"] = (corners, Fw)
    gts = []
    x = -0.45
    for w in rods_mm:
        r = w / 2000.0
        cyl = o3d.geometry.TriangleMesh.create_cylinder(radius=r, height=rod_h, resolution=16, split=1)
        V = np.asarray(cyl.vertices).copy()
        # cylinder axis is z: map z -> e_up, x -> e_h, y -> n
        R = np.stack([e_h, n, e_up], 1)           # columns: image of x, y, z
        pos = c + e_h * x + n * rod_off + e_up * (-0.05)
        parts[f"rod_{w}mm"] = (V @ R.T + pos, np.asarray(cyl.triangles).copy())
        gts.append({"name": f"rod_{w}mm", "width_mm": float(w), "kind": "rod", "centre": (pos).tolist(), "radius": r, "axis": e_up.tolist(), "length": rod_h})
        x += rod_gap
    if step:
        box = o3d.geometry.TriangleMesh.create_box(0.30, 0.12, 0.25)
        V = np.asarray(box.vertices).copy() - np.array([0.15, 0.06, 0.125])
        R = np.stack([e_h, n, e_up], 1)
        pos = c + e_h * 0.05 + n * (rod_off * 0.8) + e_up * (-0.28)
        parts["slab"] = (V @ R.T + pos, np.asarray(box.triangles).copy())
        gts.append({"name": "slab", "width_mm": 300.0, "kind": "slab", "centre": pos.tolist()})
    Vs, Fs, off = [], [], 0
    for k, (V, F) in parts.items():
        Vs.append(V); Fs.append(F + off); off += len(V)
    return {"V": np.concatenate(Vs), "F": np.concatenate(Fs), "parts": parts, "objs": gts, "n": n, "e_h": e_h, "e_up": e_up, "centre": c}


def render_depth(scene_cast: Cm.Scene, K, T_wd, W, H):
    r = scene_cast.cast(K, T_wd, W, H)
    z = np.where(r["hit"], r["z"], 0).astype(np.float32)
    return z, r


def sim_native_noise(z, rng, z_true_valid=None, hf_b=0.00122, hf_a=0.00005, fB=30.78, K=None, shape=None, lf_bowl=0.0, lf_patch=0.0,
                     patch_corr_px=70, persistent=None, persistent_amp=0.0, dropout=0.0):
    """Stereo-like depth corruption of an ideal depth image z (m):
      * high-frequency: Gaussian, sigma_z = hf_a + hf_b z^2 (P1.4 §4.1 fit);  disparity quantisation not simulated
      * lf_bowl : fixed-in-image smooth field  eps(rho) = lf_bowl*(0.45 - 0.9 rho^2)   (relative to z)  [P1.4: edge near / centre far]
      * lf_patch: per-frame smooth random field (Gaussian-filtered noise, correlation ``patch_corr_px``), std = lf_patch (relative to z)
      * persistent: optional field defined on the wall (same for every frame) given as an image-space function by caller -> ``persistent`` (H,W) * persistent_amp
    Pixels with z=0 stay 0."""
    H, W = z.shape
    valid = z > 0
    out = z.astype(np.float64).copy()
    out[valid] += rng.normal(0, 1, valid.sum()) * (hf_a + hf_b * z[valid] ** 2)
    if lf_bowl > 0:
        uu, vv = np.meshgrid(np.arange(W), np.arange(H))
        rho2 = ((uu - W / 2) / (W / 2)) ** 2 + ((vv - H / 2) / (H / 2)) ** 2
        out += z * lf_bowl * (0.45 - 0.9 * rho2 / 2)
    if lf_patch > 0:
        g = ndimage.gaussian_filter(rng.normal(0, 1, (H, W)), patch_corr_px / 2.0, mode="reflect")
        g = g / (g.std() + 1e-12)
        out += z * lf_patch * g
    if persistent is not None and persistent_amp > 0:
        out += z * persistent_amp * persistent
    out = np.where(valid, out, 0)
    if dropout > 0:
        out[rng.random(out.shape) < dropout] = 0
    return np.clip(out, 0, 65.0).astype(np.float32)


def sim_stereo_sgbm(scene_cast, tex_fn, K, T_wd, W, H, baseline, rng, ir_noise=2.0, block=5, num_disp=128, wall_mask_fn=None):
    """Render a rectified IR pair of the synthetic scene with procedural texture ``tex_fn(world_xyz)->[0,255]`` and match it with
    cv2 StereoSGBM (same parameters as p14 explore/depth_vs_sgbm.py) -> depth in the LEFT camera (m, 0 invalid).
    The right camera sits ``baseline`` m along +x of the left camera (camera frame)."""
    T_r = T_wd.copy()
    T_r[:3, 3] = T_wd[:3, 3] + T_wd[:3, 0] * baseline
    imgs = []
    zs = []
    for T in (T_wd, T_r):
        r = scene_cast.cast(K, T, W, H)
        hit = r["hit"]
        z = np.where(hit, r["z"], 0)
        uu, vv = np.meshgrid(np.arange(W), np.arange(H))
        P = np.stack([(uu - K[0, 2]) * z / K[0, 0], (vv - K[1, 2]) * z / K[1, 1], z], -1)
        Pw = P @ T[:3, :3].T + T[:3, 3]
        im = np.where(hit, tex_fn(Pw), 20.0)
        im = im + rng.normal(0, ir_noise, im.shape)
        imgs.append(np.clip(im, 0, 255).astype(np.uint8)); zs.append(z)
    sg = cv2.StereoSGBM_create(0, num_disp, block, P1=8 * block * block, P2=32 * block * block, uniquenessRatio=10,
                               speckleWindowSize=100, speckleRange=2, mode=cv2.STEREO_SGBM_MODE_HH)
    d = sg.compute(imgs[0], imgs[1]).astype(np.float32) / 16.0
    fB = float(K[0, 0] * baseline)
    z = np.where(d > 2.0, fB / np.maximum(d, 1e-3), 0).astype(np.float32)
    z[:, :num_disp + 4] = np.where(z[:, :num_disp + 4] > 0, z[:, :num_disp + 4], 0)
    return z, zs[0]


def procedural_texture(scale_mm=(3.0, 8.0, 25.0), amp=(30, 25, 20), seed=0, base=128.0):
    """Smooth multi-scale value-noise texture on world xyz (fixed by the object, independent of viewpoint)."""
    rng = np.random.default_rng(seed)
    G = [rng.normal(0, 1, (48, 48, 48)).astype(np.float32) for _ in scale_mm]

    def fn(P):
        out = np.full(P.shape[:-1], base, np.float32)
        for g, s, a in zip(G, scale_mm, amp):
            c = (P / (s / 1000.0)) % 47.0
            out += a * ndimage.map_coordinates(g, [c[..., 0].ravel(), c[..., 1].ravel(), c[..., 2].ravel()], order=1, mode="wrap").reshape(P.shape[:-1])
        return out
    return fn


# ------------------------------------------------------------------------------------------------ fusion with the production code
def fuse_frames(depths, poses, K, cfg=None, log=None, colour=False):
    """Fuse a list of RAW float32-metre depth images with world<-depth poses via the frozen p14 pipeline pieces
    (``dq.prefilter`` -> ``weight_map`` / ``trunc_map`` -> ``WeightedTSDF.integrate`` -> ``prune`` -> marching cubes -> ``recon.fusion.clean_mesh``).
    ``cfg`` is a p14.tsdf.TSDFConfig (variants are for attribution only).  Returns dict(V, F, cfg, n_blocks, stage_px (raw/kept), gpu_mib)."""
    from ..p14 import tsdf
    from ..recon import fusion as F
    import open3d.core as o3c
    cfg = cfg or tsdf.TSDFConfig()
    H, W = depths[0].shape
    sigma = cfg.sigma()
    vol = tsdf.WeightedTSDF(cfg, np.asarray(K, np.float64), (H, W))
    px_raw = px_kept = 0
    for z_raw, T in zip(depths, poses):
        z = dq.prefilter(z_raw, cfg.filt, sigma, K, 30.78)
        px_raw += int(((z_raw >= cfg.filt.depth_min) & (z_raw <= cfg.filt.depth_max)).sum()); px_kept += int((z > 0).sum())
        vol.integrate(z, T, tsdf.weight_map(z, cfg, K), tsdf.trunc_map(z, cfg), None, None)
    o3c.cuda.synchronize()
    vol.prune()
    mesh = vol.mesh()
    mesh = F.clean_mesh(mesh, cfg.mesh_min_triangles)
    V = np.asarray(mesh.vertices).copy(); Fc = np.asarray(mesh.triangles).copy()
    nb = vol.active_blocks()
    gpu = tsdf.gpu_mem_this_process_mib()
    del vol
    o3c.cuda.release_cache()
    return {"V": V, "F": Fc, "blocks": nb, "px_raw": px_raw, "px_kept": px_kept, "gpu_mib": gpu}


def thin_recall(mesh_V, mesh_F, obj, tol=(0.005, 0.01, 0.02), n=4000, seed=0):
    """Known-truth completeness of one synthetic object: sample its surface points visible from the camera side (normal toward -n of
    the wall side... all samples used, 'rod' = cylinder surface half facing the wall normal), recall(tol) = fraction with a mesh surface
    point within tol, plus mean/median unsigned distance."""
    rng = np.random.default_rng(seed)
    sc = Cm.Scene(mesh_V, mesh_F) if len(mesh_F) else None
    pts = obj["gt_pts"]
    if sc is None or len(pts) == 0:
        return {f"recall_{int(t * 1000)}mm": 0.0 for t in tol} | {"n": int(len(pts))}
    if len(pts) > n:
        pts = pts[rng.choice(len(pts), n, replace=False)]
    d, _ = sc.closest(pts)
    out = {f"recall_{int(round(t * 1000))}mm": float((d < t).mean()) for t in tol}
    out.update({"d_median_mm": float(np.median(d) * 1e3), "d_p90_mm": float(np.percentile(d, 90) * 1e3), "n": int(len(pts))})
    return out


def sample_object_surface(part_V, part_F, n_per_m2=400000, seed=0):
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(part_V), o3d.utility.Vector3iVector(part_F))
    area = m.get_surface_area()
    pc = m.sample_points_uniformly(int(min(max(area * n_per_m2, 2000), 200000)))
    return np.asarray(pc.points)


def visible_gt_points(scene_cast, pts, cam_centres, tol=0.004):
    """Subset of GT surface points visible from at least one camera centre (not occluded by the union scene)."""
    vis = np.zeros(len(pts), bool)
    for c in cam_centres:
        d = pts - c
        dist = np.linalg.norm(d, axis=1)
        dirs = d / dist[:, None]
        import open3d.core as o3c
        rays = np.concatenate([np.broadcast_to(c, pts.shape), dirs], 1).astype(np.float32)
        ans = scene_cast.sc.cast_rays(o3c.Tensor(rays))
        vis |= ans["t_hit"].numpy() > dist - tol
    return vis


def dump(path, obj):
    Cm.dump_json(path, obj)
