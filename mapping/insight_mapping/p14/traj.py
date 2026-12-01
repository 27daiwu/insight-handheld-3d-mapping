"""P1.4 B/D — trajectory fusion: VIO rotation + metric IR+Depth visual translation (+ loop closures).

Nodes = depth frames (depth stamp == left-IR stamp, pixel aligned).  Camera frame of a node = the depth/left optical frame.

Stage 0  VIO poses at node stamps.  `vio_image` is stamped exactly at the camera frames (≥ 99 % of depth frames), so it is
         used directly; `vio_100hz` interpolation only as fallback (its IMU-propagated samples show a saw-tooth on slow motion).
         Position jumps (> 4 cm in one step at < 30 ms spacing, i.e. > 1.3 m/s instantaneous) are removed P1.3-style first.
Stage 1  Visual edges: ORB on the left IR image, 3-D from the native depth, PnP-RANSAC between node pairs at several gaps.
         For local edges the rotation is TAKEN FROM VIO (gyro-accurate, gravity aligned) and only the translation is
         re-estimated linearly from the PnP inliers ("VIO rotation + visual translation").
         Loop edges (time separation ≥ loop_min_dt, VIO positions ≤ loop_radius, similar view direction) keep the full
         PnP pose and are verified by an inlier count / ratio and a forward-backward check.
Stage 2  Rotation correction (only when loops exist): small per-node world-frame corrections δ_i (rotation vectors),
         linear robust LS on  δ_j − δ_i = Log(R_i R_ij R_j^T)  (odometry: 0 with high weight; loops: measured), with a
         roll/pitch prior (VIO is gravity aligned) so mainly yaw drift is corrected.
Stage 3  Translation: linear robust LS (IRLS, Cauchy) over node positions p_i and one global VIO scale s:
           p_j − p_i = R_i' t_ij^vis            (visual, metric from depth)
           p_j − p_i = s · ΔR_i (pv_j − pv_i)    (VIO, consecutive nodes, ΔR_i = correction rotation)
         The result is rigidly anchored to the VIO world at node 0.
Stage 4  Correction C_i = T_new_i T_vio_i^-1 is interpolated (lerp/slerp) to any query stamp (RGB, all frames).

No unconstrained depth ICP is used (P1.3 negative result).  Everything is relative; no absolute accuracy is claimed.
"""
from __future__ import annotations

import json
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, asdict, field
from pathlib import Path

import cv2
import numpy as np
import scipy.sparse as sps
import scipy.sparse.linalg as spla
from scipy.spatial.transform import Rotation, Slerp

from .. import se3
from ..calib import rectified_model
from ..extract import Extracted
from ..p13 import fuse as p13fuse
from ..slam import pipeline as sp


@dataclass
class TrajConfig:
    vio_source: str = "image"          # image (exact camera-stamped VIO) | 100hz (interpolated, P1.3)
    fix_jumps: bool = True
    jump_step_m: float = 0.04
    gaps: tuple = (1, 2, 3, 5, 8, 13, 21)
    n_features: int = 2000
    depth_min: float = 0.3
    depth_max: float = 4.0
    min_inliers: int = 30
    min_inlier_ratio: float = 0.25
    reproj_px: float = 2.0
    max_rot_disagree_deg: float = 20.0  # local edge: gross gate PnP vs VIO rotation (VIO can glitch, see room_loop t=130 s)
    sigma_visrot_deg: float = 0.15     # local visual rotation edge
    sigma_vis_m: float = 0.006         # visual translation edge: sigma = sigma_vis + rel_vis*|t|  (per axis)
    rel_vis: float = 0.01
    sigma_vio_m: float = 0.002         # VIO consecutive edge: sigma = sigma_vio + rel_vio*|dp|
    rel_vio: float = 0.01
    estimate_scale: bool = True
    loops: bool = True
    loop_min_dt_s: float = 8.0
    loop_radius_m: float = 2.5
    loop_max_view_deg: float = 45.0
    loop_node_step: int = 2
    loop_max_per_node: int = 3
    loop_min_inliers: int = 45
    loop_max_rot_vs_vio_deg: float = 12.0
    sigma_loop_m: float = 0.02
    sigma_loop_rot_deg: float = 1.0
    sigma_odo_rot_deg: float = 0.05    # per consecutive node pair
    sigma_rp_prior_deg: float = 0.5
    irls_iters: int = 8
    cauchy_c: float = 2.5              # in sigmas
    vio_glitch_rot_deg: float = 1.0      # VIO step rotation vs PnP (gap ≤ 2, ≥ 60 inliers)
    fixrot_max_deg: float = 0.5          # use VIO/corrected rotation for the translation only if PnP agrees within this
    vio_glitch_m: float = 0.015          # VIO step translation vs PnP
    cv_folds: int = 3                  # k-fold cross-validation of loop closures (reported, final solve uses all)
    seed: int = 0
    threads: int = 16


# ----------------------------------------------------------------------------- nodes / VIO
def _jumpfix(v, step, max_dt=0.03):
    j = p13fuse.detect_vio_jumps(v, max_step_m=step, max_dt_s=max_dt)
    v2, info = p13fuse.remove_vio_jumps(v, j)
    return v2, info


def vio_at(ex: Extracted, stamps, cfg: TrajConfig):
    """T_world_left at `stamps` and info.  VIO pose = T_world_<child> (child from the extracted CSV)."""
    v100 = ex.vio("vio_100hz"); vim = ex.vio("vio_image")
    info = {}
    if cfg.fix_jumps:
        v100, info["jumps_100hz"] = _jumpfix(v100, cfg.jump_step_m)
        if vim is not None:
            vim, info["jumps_image"] = _jumpfix(vim, cfg.jump_step_m * 1.5, 0.05)   # 30 Hz spacing: allow a bit more per step
    q = np.asarray(stamps, np.int64)
    T = np.tile(np.eye(4), (len(q), 1, 1)); valid = np.zeros(len(q), bool); src = np.zeros(len(q), int)
    if cfg.vio_source == "image" and vim is not None:
        pos = {int(s): i for i, s in enumerate(vim["stamp_ns"])}
        for k, s in enumerate(q):
            i = pos.get(int(s))
            if i is not None:
                T[k] = vim["T"][i]; valid[k] = True; src[k] = 1
    rest = ~valid
    if rest.any():
        s = v100["stamp_ns"]; m = rest & (q >= s[0]) & (q <= s[-1])
        if m.any():
            Ti, *_ = se3.interpolate_poses(s.astype(float), v100["T"], q[m].astype(float))
            if cfg.vio_source == "image" and vim is not None:
                # keep continuity with the image-rate VIO: apply the local offset between the two streams
                si = vim["stamp_ns"]; mi = (q[m] >= si[0]) & (q[m] <= si[-1])
                if mi.any():
                    Tim, *_ = se3.interpolate_poses(si.astype(float), vim["T"], q[m][mi].astype(float))
                    Ti[mi] = Tim
            T[m] = Ti; valid[m] = True; src[m] = 2
    child = (vim or v100)["child"]
    T_bl = ex.tf.lookup(child, ex.cams["depth_info"].frame_id)
    info.update(child=child, from_image=int((src == 1).sum()), interpolated=int((src == 2).sum()), invalid=int((~valid).sum()))
    return T @ T_bl, valid, info


# ----------------------------------------------------------------------------- features / PnP
class FeatCache:
    def __init__(self, ex: Extracted, nodes_k, cfg: TrajConfig):
        self.ex, self.cfg = ex, cfg
        di, li = ex.index("depth"), ex.index("left")
        lmap = {int(s): f for s, f in zip(li["stamp_ns"], li["file"])}
        self.cam = rectified_model(ex.cams["depth_info"])
        self.K = self.cam.K_mat
        self.files = [(lmap.get(int(di["stamp_ns"][k])), di["file"][k]) for k in nodes_k]
        self.f = [None] * len(nodes_k)
        self.clahe = cv2.createCLAHE(2.0, (8, 8))

    def _make(self, i):
        lf, dfile = self.files[i]
        if lf is None:
            return (np.zeros((0, 2)), np.zeros((0, 32), np.uint8), np.zeros((0, 3)))
        g = self.clahe.apply(self.ex.read(lf, 0))
        z = self.ex.read(dfile).astype(np.float32) / 1000.0
        orb = cv2.ORB_create(nfeatures=self.cfg.n_features, scaleFactor=1.2, nlevels=8, fastThreshold=12)
        kps, des = orb.detectAndCompute(g, None)
        if des is None:
            return (np.zeros((0, 2)), np.zeros((0, 32), np.uint8), np.zeros((0, 3)))
        xy = np.array([k.pt for k in kps])
        u = np.clip(np.round(xy[:, 0]).astype(int), 0, z.shape[1] - 1); v = np.clip(np.round(xy[:, 1]).astype(int), 0, z.shape[0] - 1)
        # depth from a 3x3 median to reject edge pixels; reject if the neighbourhood is not flat (depth discontinuity)
        zs = np.stack([z[np.clip(v + dv, 0, z.shape[0] - 1), np.clip(u + du, 0, z.shape[1] - 1)] for dv in (-1, 0, 1) for du in (-1, 0, 1)], 1)
        zm = np.median(zs, 1); span = zs.max(1) - zs.min(1)
        ok = (zm >= self.cfg.depth_min) & (zm <= self.cfg.depth_max) & (zs.min(1) > 0) & (span < 0.03 * zm + 0.01)
        zz = np.where(ok, zm, np.nan)
        P = np.stack([(xy[:, 0] - self.cam.cx) * zz / self.cam.fx, (xy[:, 1] - self.cam.cy) * zz / self.cam.fy, zz], 1)
        return (xy, des, P)

    def prepare(self, idx):
        todo = [i for i in idx if self.f[i] is None]
        with ThreadPoolExecutor(self.cfg.threads) as pool:
            for i, r in zip(todo, pool.map(self._make, todo)):
                self.f[i] = r

    def get(self, i):
        if self.f[i] is None:
            self.f[i] = self._make(i)
        return self.f[i]


_BF = cv2.BFMatcher(cv2.NORM_HAMMING)


def _match(da, db, ratio=0.8):
    if len(da) < 8 or len(db) < 8:
        return np.zeros(0, int), np.zeros(0, int)
    m = cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(da, db, k=2)
    ia = [p[0].queryIdx for p in m if len(p) == 2 and p[0].distance < ratio * p[1].distance]
    ib = [p[0].trainIdx for p in m if len(p) == 2 and p[0].distance < ratio * p[1].distance]
    return np.array(ia, int), np.array(ib, int)


def pnp(fa, fb, K, cfg: TrajConfig, min_inl):
    """T_a_b from a's 3-D points and b's pixels.  -> (T_a_b, inliers(Xa, xb), n_inl, n_match) or None."""
    xa, da, Pa = fa; xb, db, Pb = fb
    ia, ib = _match(da, db)
    if len(ia) < min_inl:
        return None
    g = np.isfinite(Pa[ia]).all(1); ia, ib = ia[g], ib[g]
    if len(ia) < min_inl:
        return None
    ok, rv, tv, inl = cv2.solvePnPRansac(Pa[ia], xb[ib], K, None, iterationsCount=400, reprojectionError=cfg.reproj_px,
                                         confidence=0.999, flags=cv2.SOLVEPNP_EPNP)
    if not ok or inl is None or len(inl) < min_inl or len(inl) < cfg.min_inlier_ratio * len(ia):
        return None
    inl = inl[:, 0]
    rv, tv = cv2.solvePnPRefineLM(Pa[ia][inl], xb[ib][inl], K, None, rv, tv)
    T_b_a = np.eye(4); T_b_a[:3, :3] = cv2.Rodrigues(rv)[0]; T_b_a[:3, 3] = tv[:, 0]
    return se3.inv(T_b_a), (Pa[ia][inl], xb[ib][inl]), int(len(inl)), int(len(ia))


def translation_given_rotation(Xa, xb, K, R_b_a, t0, iters=3):
    """Linear (then reweighted) estimate of t_b_a for fixed R_b_a from normalised-image cross-product constraints."""
    xn = np.c_[(xb[:, 0] - K[0, 2]) / K[0, 0], (xb[:, 1] - K[1, 2]) / K[1, 1]]
    Y = Xa @ R_b_a.T                       # R X
    t = t0.copy(); w = np.ones(len(Xa))
    for _ in range(iters):
        # u*(Y_z + t_z) - (Y_x + t_x) = 0 ;  v*(Y_z + t_z) - (Y_y + t_y) = 0
        A = np.zeros((2 * len(Xa), 3)); b = np.zeros(2 * len(Xa))
        A[0::2, 0] = -1; A[0::2, 2] = xn[:, 0]; b[0::2] = Y[:, 0] - xn[:, 0] * Y[:, 2]
        A[1::2, 1] = -1; A[1::2, 2] = xn[:, 1]; b[1::2] = Y[:, 1] - xn[:, 1] * Y[:, 2]
        ww = np.repeat(w, 2)
        t = np.linalg.lstsq(A * ww[:, None], b * ww, rcond=None)[0]
        Z = Y + t
        r = np.hypot(Z[:, 0] / Z[:, 2] - xn[:, 0], Z[:, 1] / Z[:, 2] - xn[:, 1]) * K[0, 0]
        w = 1.0 / (1.0 + (r / 1.5) ** 2)
    return t, float(np.median(r))


# ----------------------------------------------------------------------------- edges
def build_edges(fc: FeatCache, Tv, valid, stamps, cfg: TrajConfig, log=print):
    N = len(Tv); K = fc.K
    fc.prepare(range(N))
    local, rej = [], {"rot": 0, "fail": 0}

    def do_local(ij):
        i, j = ij
        if not (valid[i] and valid[j]):
            return None
        r = pnp(fc.get(i), fc.get(j), K, cfg, cfg.min_inliers)
        if r is None:
            return ("fail",)
        T_ab, (Xa, xb), n, m = r
        Rv = se3.relative(Tv[i], Tv[j])[:3, :3]
        dang = np.degrees(se3.rot_angle(T_ab[:3, :3].T @ Rv))
        if dang > cfg.max_rot_disagree_deg:
            return ("rot",)
        return (i, j, T_ab, n, Xa.astype(np.float32), xb.astype(np.float32), dang)
    pairs = [(i, i + g) for g in cfg.gaps for i in range(N - g)]
    t0 = time.time()
    with ThreadPoolExecutor(cfg.threads) as pool:
        for r in pool.map(do_local, pairs):
            if r is None:
                continue
            if len(r) == 1:
                rej[r[0]] += 1; continue
            local.append(r)
    log(f"traj: local edges {len(local)} / {len(pairs)} (rejected {rej}) {time.time() - t0:.0f}s")
    loops = []
    if cfg.loops:
        P = Tv[:, :3, 3]; Z = Tv[:, :3, 2]; t = stamps / 1e9
        cand = []
        for i in range(0, N, cfg.loop_node_step):
            if not valid[i]:
                continue
            far = np.nonzero((t - t[i] >= cfg.loop_min_dt_s) & valid)[0]
            if not len(far):
                continue
            d = np.linalg.norm(P[far] - P[i], axis=1)
            ang = np.degrees(np.arccos(np.clip(Z[far] @ Z[i], -1, 1)))
            ok = far[(d < cfg.loop_radius_m) & (ang < cfg.loop_max_view_deg)]
            if len(ok):
                # spread candidates over time: best-aligned per 2-second bucket, then the closest few
                sc = np.linalg.norm(P[ok] - P[i], axis=1) + 0.02 * np.degrees(np.arccos(np.clip(Z[ok] @ Z[i], -1, 1)))
                buckets = {}
                for k, s in zip(ok, sc):
                    b = int(t[k] // 2)
                    if b not in buckets or s < buckets[b][1]:
                        buckets[b] = (k, s)
                best = sorted(buckets.values(), key=lambda x: x[1])[: cfg.loop_max_per_node * 2]
                cand += [(i, int(k)) for k, _ in best]

        def do_loop(ij):
            i, j = ij
            r = pnp(fc.get(i), fc.get(j), K, cfg, cfg.loop_min_inliers)
            if r is None:
                return None
            rb = pnp(fc.get(j), fc.get(i), K, cfg, cfg.loop_min_inliers)       # forward-backward consistency
            if rb is None:
                return None
            E = r[0] @ rb[0]
            if np.linalg.norm(E[:3, 3]) > 0.05 or np.degrees(se3.rot_angle(E[:3, :3])) > 2.0:
                return None
            # VIO yaw drift over a loop is a few degrees, never tens: reject loops that rotate far from the VIO prediction
            if np.degrees(se3.rot_angle(r[0][:3, :3].T @ se3.relative(Tv[i], Tv[j])[:3, :3])) > cfg.loop_max_rot_vs_vio_deg:
                return None
            return (i, j, r[0], r[2], r[3])
        t0 = time.time()
        with ThreadPoolExecutor(cfg.threads) as pool:
            res = [r for r in pool.map(do_loop, cand) if r is not None]
        per = {}
        for r in sorted(res, key=lambda r: -r[3]):
            if per.get(r[0], 0) < cfg.loop_max_per_node:
                loops.append(r); per[r[0]] = per.get(r[0], 0) + 1
        log(f"traj: loop candidates {len(cand)} verified {len(res)} kept {len(loops)} {time.time() - t0:.0f}s")
    return local, loops, rej


# ----------------------------------------------------------------------------- solvers
def _cauchy_w(r, c):
    return 1.0 / (1.0 + (r / c) ** 2)


def _rel_edges_rows(I, J, E, w, r0):
    """Rows for  x_j - x_i = e  (3 rows per edge), weights w (already 1/sigma*sqrt(irls))."""
    n = len(I); r = r0 + np.arange(3 * n)
    ax = np.tile(np.arange(3), n); ii = np.repeat(I, 3); jj = np.repeat(J, 3); ww = np.repeat(w, 3)
    rows = np.r_[r, r]; cols = np.r_[3 * jj + ax, 3 * ii + ax]; vals = np.r_[ww, -ww]
    return rows, cols, vals, (E.reshape(-1) * ww), r0 + 3 * n


def solve_rotations(Tv, valid, local, loops, cfg: TrajConfig):
    """Per-node world rotation corrections δ (N,3), robust linear LS (Cauchy IRLS) with
       VIO odometry (consecutive, σ_odo, re-weighted: VIO may glitch), local visual rotations (σ_visrot),
       loop rotations (σ_loop_rot), roll/pitch prior (gravity) and a yaw anchor at node 0."""
    N = len(Tv); R = Tv[:, :3, :3]
    delta = np.zeros((N, 3))
    so = np.radians(cfg.sigma_odo_rot_deg); sv = np.radians(cfg.sigma_visrot_deg)
    sl = np.radians(cfg.sigma_loop_rot_deg); srp = np.radians(cfg.sigma_rp_prior_deg)
    oi = np.arange(N - 1); oj = oi + 1; Ro = np.einsum("nji,njk->nik", R[:-1], R[1:])
    vi = np.array([e[0] for e in local], int); vj = np.array([e[1] for e in local], int)
    Rvis = np.stack([e[2][:3, :3] for e in local]) if local else np.zeros((0, 3, 3))
    li = np.array([e[0] for e in loops], int); lj = np.array([e[1] for e in loops], int)
    Rl = np.stack([e[2][:3, :3] for e in loops]) if loops else np.zeros((0, 3, 3))
    w_o, w_v, w_l = np.ones(len(oi)), np.ones(len(vi)), np.ones(len(li))
    # pre-check (IRLS initialisation): VIO steps whose rotation disagrees with a well-supported gap-1/2 PnP rotation
    # by > vio_glitch_rot_deg are glitches (room_loop t=130 s: 7.6 deg) and start with a tiny weight
    for k, e in enumerate(local):
        i, j, T_ab, n = e[0], e[1], e[2], e[3]
        if j - i <= 2 and n >= 60:
            dv = np.degrees(se3.rot_angle(T_ab[:3, :3].T @ (R[i].T @ R[j])))
            if dv > cfg.vio_glitch_rot_deg:
                w_o[i:j] = 1e-3
    hist = []
    for it in range(cfg.irls_iters):
        Rc = Rotation.from_rotvec(delta).as_matrix() @ R
        def res(I, J, Rm):
            if not len(I):
                return np.zeros((0, 3))
            E = Rc[I] @ Rm @ np.swapaxes(Rc[J], 1, 2)
            return Rotation.from_matrix(E).as_rotvec()
        eo, ev, el = res(oi, oj, Ro), res(vi, vj, Rvis), res(li, lj, Rl)
        if it > 0:      # IRLS weights from the residuals of the current solution (iteration 0 keeps the pre-check weights)
            w_o = _cauchy_w(np.linalg.norm(eo, axis=1) / so, cfg.cauchy_c * 2)     # odometry: only gross glitches
            w_v = _cauchy_w(np.linalg.norm(ev, axis=1) / sv, cfg.cauchy_c) if len(vi) else w_v
            w_l = _cauchy_w(np.linalg.norm(el, axis=1) / sl, cfg.cauchy_c) if len(li) else w_l
        parts = []; r = 0
        for I, J, E, s_, w in ((oi, oj, eo, so, w_o), (vi, vj, ev, sv, w_v), (li, lj, el, sl, w_l)):
            if len(I):
                ro, co, va, rh, r = _rel_edges_rows(I, J, E, np.sqrt(w) / s_, r); parts.append((ro, co, va, rh))
        # roll/pitch prior on the total correction and yaw anchor
        rr = r + np.arange(2 * N); cc = np.repeat(np.arange(N), 2) * 3 + np.tile([0, 1], N)
        parts.append((rr, cc, np.full(2 * N, 1 / srp), -delta[:, :2].reshape(-1) / srp)); r += 2 * N
        parts.append((np.array([r]), np.array([2]), np.array([1e3]), np.array([-delta[0, 2] * 1e3]))); r += 1
        rows = np.concatenate([p[0] for p in parts]); cols = np.concatenate([p[1] for p in parts])
        vals = np.concatenate([p[2] for p in parts]); rhs = np.concatenate([p[3] for p in parts])
        A = sps.csr_matrix((vals, (rows, cols)), shape=(r, 3 * N))
        x = spla.lsqr(A, rhs, atol=1e-12, btol=1e-12, iter_lim=50000)[0].reshape(N, 3)
        delta = (Rotation.from_rotvec(x) * Rotation.from_rotvec(delta)).as_rotvec()
        hist.append({"odo_med": float(np.median(np.linalg.norm(eo, axis=1)) / so),
                     "vis_med": float(np.median(np.linalg.norm(ev, axis=1)) / sv) if len(vi) else None,
                     "loop_med": float(np.median(np.linalg.norm(el, axis=1)) / sl) if len(li) else None})
    bad_odo = np.nonzero(w_o < 0.5)[0]
    return delta, {"loops_used": len(loops), "iterations": hist[-1], "odo_glitches": [[int(k), float(np.degrees(np.linalg.norm(eo[k])))] for k in bad_odo[:30]],
                   "vis_downweighted": int((w_v < 0.5).sum()), "loop_downweighted": int((w_l < 0.5).sum()),
                   "max_correction_deg": float(np.degrees(np.linalg.norm(delta, axis=1).max()))}, bad_odo


def solve_translations(Tv, Rn, valid, local, loops, cfg: TrajConfig, local_K=(None,)):
    """Robust linear LS for positions + VIO scale. Rn = corrected rotations (N,3,3)."""
    N = len(Tv); pv = Tv[:, :3, 3]
    dR = np.einsum("nij,nkj->nik", Rn, Tv[:, :3, :3])     # correction rotation per node (world)
    nvar = 3 * N + (1 if cfg.estimate_scale else 0)
    edges = []      # (i, j, meas (3,), sigma, kind)
    K = local_K[0]; n_fullpnp = 0
    for (i, j, T_ab, n, Xa, xb, dang) in local:
        Rab = Rn[i].T @ Rn[j]                                   # corrected relative rotation (VIO + fixes)
        if np.degrees(se3.rot_angle(T_ab[:3, :3].T @ Rab)) <= cfg.fixrot_max_deg:
            t_ba, _ = translation_given_rotation(Xa.astype(float), xb.astype(float), K, Rab.T, se3.inv(T_ab)[:3, 3])
            t_ab = -Rab @ t_ba
            edges.append((i, j, Rn[i] @ t_ab, cfg.sigma_vis_m + cfg.rel_vis * np.linalg.norm(t_ab), "vis"))
        else:   # rotation not trustworthy here: a fixed wrong rotation would be absorbed as a large false translation
            n_fullpnp += 1
            edges.append((i, j, Rn[i] @ T_ab[:3, 3], 2 * (cfg.sigma_vis_m + cfg.rel_vis * np.linalg.norm(T_ab[:3, 3])), "vis"))
    for (i, j, T_ij, n, m) in loops:
        edges.append((i, j, Rn[i] @ T_ij[:3, 3], cfg.sigma_loop_m, "loop"))
    vio_e = []
    for i in range(N - 1):
        if valid[i] and valid[i + 1]:
            d = dR[i] @ (pv[i + 1] - pv[i])
            vio_e.append((i, i + 1, d, cfg.sigma_vio_m + cfg.rel_vio * np.linalg.norm(d)))
    w = np.ones(len(edges)); wv = np.ones(len(vio_e))
    # pre-check: VIO steps that disagree with the visual gap-1/2 translation (≥ 60 inliers) by more than
    # max(vio_glitch_m, 30 %) start with a tiny weight, so IRLS cannot lock onto a stalled / jumping VIO segment
    vpos = {e[0]: k for k, e in enumerate(vio_e)}
    nflag = 0
    for (i, j, m, sg, kind), e in zip(edges, list(local) + [None] * (len(edges) - len(local))):
        if kind != "vis" or j - i > 2 or e[3] < 60:
            continue
        ks = [vpos.get(q) for q in range(i, j)]
        if any(k is None for k in ks):
            continue
        dv = sum(vio_e[k][2] for k in ks)
        if np.linalg.norm(dv - m) > max(cfg.vio_glitch_m, 0.3 * np.linalg.norm(m)):
            for k in ks:
                if wv[k] == 1:
                    nflag += 1
                wv[k] = 1e-3
    hist = []
    for it in range(cfg.irls_iters):
        rows, cols, vals, rhs = [], [], [], []
        r = 0
        for k, (i, j, m, s, kind) in enumerate(edges):
            ww = np.sqrt(w[k]) / s
            for a in range(3):
                rows += [r, r]; cols += [3 * j + a, 3 * i + a]; vals += [ww, -ww]; rhs.append(ww * m[a]); r += 1
        for k, (i, j, d, s) in enumerate(vio_e):
            ww = np.sqrt(wv[k]) / s
            for a in range(3):
                if cfg.estimate_scale:
                    rows += [r, r, r]; cols += [3 * j + a, 3 * i + a, 3 * N]; vals += [ww, -ww, -ww * d[a]]; rhs.append(0.0)
                else:
                    rows += [r, r]; cols += [3 * j + a, 3 * i + a]; vals += [ww, -ww]; rhs.append(ww * d[a])
                r += 1
        for a in range(3):            # anchor node 0 at its VIO position
            rows.append(r); cols.append(a); vals.append(1e4); rhs.append(1e4 * pv[0, a]); r += 1
        if cfg.estimate_scale:        # weak prior s = 1 (keeps the problem well posed for nearly static clips)
            rows.append(r); cols.append(3 * N); vals.append(1.0 / 0.05); rhs.append(1.0 / 0.05); r += 1
        A = sps.csr_matrix((vals, (rows, cols)), shape=(r, nvar))
        x = spla.lsqr(A, np.array(rhs), atol=1e-14, btol=1e-14, iter_lim=50000)[0]
        P = x[:3 * N].reshape(N, 3); s = x[3 * N] if cfg.estimate_scale else 1.0
        res = np.array([np.linalg.norm(P[j] - P[i] - m) / sg for (i, j, m, sg, _) in edges]) if edges else np.zeros(0)
        resv = np.array([np.linalg.norm(P[j] - P[i] - s * d) / sg for (i, j, d, sg) in vio_e])
        w = _cauchy_w(res, cfg.cauchy_c); wv = _cauchy_w(resv, cfg.cauchy_c)
        hist.append({"scale": float(s), "vis_med": float(np.median(res)) if len(res) else None, "vio_med": float(np.median(resv))})
    kinds = np.array([e[4] for e in edges], dtype=object)
    info = {"scale_vio_to_vis": float(s), "iterations": hist[-1], "edges_vis": int((kinds == "vis").sum()), "edges_loop": int((kinds == "loop").sum()),
            "edges_vio": len(vio_e), "downweighted_vis": int(((w < 0.5) & (kinds == "vis")).sum()) if len(w) else 0,
            "downweighted_loop": int(((w < 0.5) & (kinds == "loop")).sum()) if len(w) else 0,
            "downweighted_vio": int((wv < 0.5).sum()), "vio_steps_flagged_by_precheck": nflag, "vis_edges_full_pnp_translation": n_fullpnp,
            "vio_outlier_edges": [[int(vio_e[k][0]), float(resv[k])] for k in np.nonzero(wv < 0.2)[0][:20]]}
    info["_edges"] = {"i": np.array([e[0] for e in edges], int), "j": np.array([e[1] for e in edges], int), "res": res, "w": w,
                      "meas": np.array([e[2] for e in edges]).reshape(-1, 3), "vio_res": resv, "vio_w": wv}
    return P, info, np.array([vio_e[k][0] for k in np.nonzero(wv < 0.5)[0]], int)


def _interp_correction(node_ns, C, q_ns):
    q = np.clip(np.asarray(q_ns, np.int64), node_ns[0], node_ns[-1]).astype(float)
    hi = np.clip(np.searchsorted(node_ns, q), 1, len(node_ns) - 1); lo = hi - 1
    a = (q - node_ns[lo]) / np.maximum(node_ns[hi] - node_ns[lo], 1)
    out = np.tile(np.eye(4), (len(q), 1, 1))
    rl = Rotation.from_matrix(C[lo, :3, :3]); rh = Rotation.from_matrix(C[hi, :3, :3])
    rel = (rl.inv() * rh).as_rotvec()
    out[:, :3, :3] = (rl * Rotation.from_rotvec(rel * a[:, None])).as_matrix()
    out[:, :3, 3] = (1 - a)[:, None] * C[lo, :3, 3] + a[:, None] * C[hi, :3, 3]
    return out


def run(ex: Extracted, out_dir, cfg: TrajConfig | None = None, log=print) -> dict:
    cfg = cfg or TrajConfig()
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    t_all = time.time()
    di = ex.index("depth"); stamps = di["stamp_ns"]
    Tv, valid, vinfo = vio_at(ex, stamps, cfg)
    nodes = np.nonzero(valid)[0]
    Tv, st = Tv[nodes], stamps[nodes]; valid = np.ones(len(nodes), bool)
    fc = FeatCache(ex, nodes, cfg)
    local, loops, rej = build_edges(fc, Tv, valid, st, cfg, log)
    if loops:
        np.savez(out / "loops.npz", i=np.array([l[0] for l in loops]), j=np.array([l[1] for l in loops]),
                 T_ij=np.stack([l[2] for l in loops]), inliers=np.array([l[3] for l in loops]),
                 stamp_i=st[[l[0] for l in loops]], stamp_j=st[[l[1] for l in loops]])

    def solve(lps):
        delta, rinfo, bad_odo = solve_rotations(Tv, valid, local, lps, cfg)
        Rn = np.stack([Rotation.from_rotvec(delta[i]).as_matrix() @ Tv[i, :3, :3] for i in range(len(Tv))])
        P, tinfo, bad_vio = solve_translations(Tv, Rn, valid, local, lps, cfg, local_K=(fc.K,))
        Tn = np.tile(np.eye(4), (len(Tv), 1, 1)); Tn[:, :3, :3] = Rn; Tn[:, :3, 3] = P
        return Tn, rinfo, tinfo, bad_odo, bad_vio
    cv = None
    if cfg.cv_folds > 1 and len(loops) >= 2 * cfg.cv_folds:
        # k-fold cross-validation of the loop closures: every loop is predicted by a solve that did not see it
        fold = np.random.default_rng(cfg.seed).permutation(len(loops)) % cfg.cv_folds
        pred = np.zeros((len(loops), 4, 4))
        for f in range(cfg.cv_folds):
            Tf, _, ti, *_ = solve([l for l, k in zip(loops, fold) if k != f]); ti.pop("_edges", None)
            for q in np.nonzero(fold == f)[0]:
                pred[q] = se3.relative(Tf[loops[q][0]], Tf[loops[q][1]])
        np.save(out / "loops_cv_pred.npy", pred)
        cv = _pose_err([l[2] for l in loops], pred)
        cv["vio_before"] = _pose_err([l[2] for l in loops], [se3.relative(Tv[l[0]], Tv[l[1]]) for l in loops])
    t0 = time.time()
    Tn, rinfo, tinfo, bad_odo, bad_vio = solve(loops)
    solve_s = time.time() - t0
    np.savez(out / "edges_diag.npz", **tinfo.pop("_edges"))
    # node trajectory in the LEFT/depth frame, and the correction for any stamp
    C = Tn @ se3.inv(Tv)
    vio_bad = np.zeros(len(st), bool); vio_bad[np.r_[bad_odo, bad_vio].astype(int)] = True   # interval (i, i+1) where VIO is not trusted
    np.savez(out / "nodes.npz", stamps=st, T_vio=Tv, T_fused=Tn, C=C, vio_bad=vio_bad)
    sp.trajectory_to_csv(out / "trajectory_depth_nodes.csv", st, Tn, np.ones(len(st), bool))
    rep = {"config": asdict(cfg), "vio": vinfo, "nodes": int(len(st)), "edges_rejected": rej, "rotation": rinfo, "translation": tinfo,
           "solve_s": solve_s, "elapsed_s": time.time() - t_all}
    rep["loop_edges"] = [[int(i), int(j), int(n)] for (i, j, _, n, _) in loops]
    if cv:
        rep["loop_crossval"] = cv
    if loops:
        rep["loop_fit"] = loop_residuals(loops, Tv, Tn); rep["loop_fit"]["vio_before"] = loop_residuals(loops, Tv, Tv)
    (out / "traj_report.json").write_text(json.dumps(rep, indent=1, default=float))
    log(f"traj: scale {tinfo['scale_vio_to_vis']:.4f} rot-corr max {rinfo.get('max_correction_deg', 0):.2f} deg  solve {solve_s:.1f}s total {rep['elapsed_s']:.0f}s")
    return rep


def _pose_err(meas, pred):
    e_t = np.array([np.linalg.norm((se3.inv(m) @ p)[:3, 3]) for m, p in zip(meas, pred)])
    e_r = np.array([np.degrees(se3.rot_angle((se3.inv(m) @ p)[:3, :3])) for m, p in zip(meas, pred)])
    return {"n": len(e_t), "trans_median_m": float(np.median(e_t)), "trans_p90_m": float(np.percentile(e_t, 90)), "trans_max_m": float(e_t.max()),
            "rot_median_deg": float(np.median(e_r)), "rot_p90_deg": float(np.percentile(e_r, 90))}


def loop_residuals(loops, Tv, Tn):
    e_t, e_r = [], []
    for (i, j, T_ij, n, m) in loops:
        E = se3.inv(T_ij) @ se3.relative(Tn[i], Tn[j])
        e_t.append(np.linalg.norm(E[:3, 3])); e_r.append(np.degrees(se3.rot_angle(E[:3, :3])))
    e_t, e_r = np.array(e_t), np.array(e_r)
    return {"n": len(e_t), "trans_median_m": float(np.median(e_t)), "trans_p90_m": float(np.percentile(e_t, 90)),
            "rot_median_deg": float(np.median(e_r)), "rot_p90_deg": float(np.percentile(e_r, 90))}


def camera_trajectory(ex: Extracted, traj_dir, query_ns, cam_frame=None, cfg: TrajConfig | None = None):
    """Fused T_world_<cam_frame> at arbitrary stamps (RGB): VIO (same source / jump fix) × interpolated node correction.
    Inside node intervals where the VIO was found inconsistent (glitch / jump), the fused node poses are interpolated
    directly instead, so a VIO glitch cannot leak into frames between two nodes."""
    cfg = cfg or TrajConfig()
    z = np.load(Path(traj_dir) / "nodes.npz")
    ns = z["stamps"]; q = np.asarray(query_ns, np.int64)
    m = (q >= ns[0]) & (q <= ns[-1])
    Tv, valid, _ = vio_at(ex, q, cfg)          # T_world_left
    T = _interp_correction(ns, z["C"], q) @ Tv
    hi = np.clip(np.searchsorted(ns, q), 1, len(ns) - 1); lo = hi - 1
    bad = z["vio_bad"][lo] if "vio_bad" in z.files else np.zeros(len(q), bool)
    bad = bad | ~valid
    if bad.any():
        Td, *_ = se3.interpolate_poses(ns.astype(float), z["T_fused"], q[bad].astype(float))
        T[bad] = Td; valid = valid | bad
    if cam_frame:
        T = T @ ex.tf.lookup(ex.cams["depth_info"].frame_id, cam_frame)
    return T, valid & m
