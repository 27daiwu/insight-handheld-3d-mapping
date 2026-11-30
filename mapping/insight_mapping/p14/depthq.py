"""P1.4 C — Insight 9 stereo-depth noise analysis and depth pre-filters.

Conventions
-----------
* depth images: float32 metres, 0 = invalid (uint16 mm on disk).  The depth image lives in the LEFT IR camera
  (depth_info == left_info intrinsics, frame ``camera_camera_depth``).
* ``DepthSeq`` gives per-depth-frame world poses T_world_depth, interpolated from a P1.3 style trajectory csv
  (T_world_rgb at RGB stamps, as written by ``p13.fuse.write_traj``) and composed with the static TF RGB<-depth.
* Noise model: active/passive stereo -> sigma_z(z) = a + b*z^2 (b = sigma_disp / (f*B)).  ``SigmaModel`` holds it.

Everything here is CPU numpy/cv2 (544x640 frames: a few ms per filter).
"""
from __future__ import annotations

from dataclasses import dataclass, asdict

import cv2
import numpy as np

from .. import se3
from ..calib import rectified_model
from ..slam import pipeline as sp


# ----------------------------------------------------------------------------------------------- data access
class DepthSeq:
    """Depth frames + poses + nearest left-IR frame for an ``Extracted`` session.

    ``T_wd[i]`` is the 4x4 world<-depth pose of depth frame ``items[i]``; frames outside the trajectory span are dropped.
    """

    def __init__(self, ex, traj_csv, stride: int = 1, max_ir_dt_ms: float = 20.0):
        self.ex = ex
        self.cam = rectified_model(ex.cams["depth_info"])
        self.K = self.cam.K_mat.astype(np.float64)
        self.di, self.li = ex.index("depth"), ex.index("left")
        ts, T = sp.read_trajectory_csv(traj_csv)
        rgb_frame = ex.cams["rgb_info"].frame_id
        self.T_rd = ex.tf.lookup(rgb_frame, ex.cams["depth_info"].frame_id)
        st = np.asarray(self.di["stamp_ns"], np.int64)
        idx = np.arange(0, len(st), stride)
        idx = idx[(st[idx] >= ts[0]) & (st[idx] <= ts[-1])]
        self.k = idx
        self.stamps = st[idx]
        Ti, *_ = se3.interpolate_poses(ts.astype(np.float64), T, self.stamps.astype(np.float64))
        self.T_wd = Ti @ self.T_rd
        self.max_ir_dt_ms = max_ir_dt_ms
        self.fB = None
        ri = ex.cams.get("right_info")
        if ri is not None and ri.P is not None and abs(ri.P[3]) > 0:
            self.fB = float(-ri.P[3])                      # f * baseline [m*px]

    def __len__(self):
        return len(self.k)

    def depth(self, i) -> np.ndarray:
        return self.ex.read(self.di["file"][self.k[i]]).astype(np.float32) / 1000.0

    def ir(self, i):
        """Nearest left IR image (uint8) or None if > max_ir_dt_ms away."""
        if self.li is None:
            return None
        t = self.stamps[i]
        j = int(np.argmin(np.abs(self.li["stamp_ns"] - t)))
        if abs(int(self.li["stamp_ns"][j]) - int(t)) / 1e6 > self.max_ir_dt_ms:
            return None
        im = self.ex.read(self.li["file"][j])
        return im if im.ndim == 2 else cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)


def backproject(z: np.ndarray, K, stride: int = 1, mask=None):
    """-> (P (N,3) camera frame, v (N,), u (N,))."""
    zz = z[::stride, ::stride]
    m = zz > 0 if mask is None else (zz > 0) & mask[::stride, ::stride]
    v, u = np.nonzero(m)
    v, u = v * stride, u * stride
    d = z[v, u].astype(np.float64)
    P = np.stack([(u - K[0, 2]) * d / K[0, 0], (v - K[1, 2]) * d / K[1, 1], d], 1)
    return P, v, u


# ----------------------------------------------------------------------------------------------- robust planes
def robust_plane(P: np.ndarray, ransac_thresh: float = 0.03, iters: int = 200, irls: int = 8, seed: int = 0,
                 max_pts: int = 60000):
    """RANSAC + Tukey-IRLS plane.  Returns (n (3,), d, inlier_mask) with n.x + d = 0 (unit n).

    The IRLS stage refines on all points with Tukey weights (c = 4.685*1.4826*MAD) so the plane is unbiased by the
    RANSAC threshold; ``inlier_mask`` = |r| < max(ransac_thresh, 3*robust sigma)."""
    rng = np.random.default_rng(seed)
    Q = P if len(P) <= max_pts else P[rng.choice(len(P), max_pts, replace=False)]
    best, bn, bd = -1, None, None
    for _ in range(iters):
        a = Q[rng.choice(len(Q), 3, replace=False)]
        n = np.cross(a[1] - a[0], a[2] - a[0]); nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn; d = -n @ a[0]
        c = int((np.abs(Q @ n + d) < ransac_thresh).sum())
        if c > best:
            best, bn, bd = c, n, d
    if bn is None:
        return np.array([0, 0, 1.0]), 0.0, np.zeros(len(P), bool)
    n, d = bn, bd
    m = np.abs(Q @ n + d) < ransac_thresh
    w = m.astype(np.float64)
    for _ in range(irls):
        c0 = (Q * w[:, None]).sum(0) / max(w.sum(), 1e-9)
        X = (Q - c0) * np.sqrt(w)[:, None]
        _, _, Vt = np.linalg.svd(X, full_matrices=False)
        n = Vt[2]; d = -n @ c0
        r = Q @ n + d
        s = 1.4826 * np.median(np.abs(r[m])) + 1e-6
        c = 4.685 * s
        u = np.clip(r / c, -1, 1)
        w = (1 - u ** 2) ** 2 * (np.abs(r) < c)
        m = np.abs(r) < max(ransac_thresh, 3 * s)
    r = P @ n + d
    s = 1.4826 * np.median(np.abs(r[np.abs(r) < ransac_thresh])) if np.any(np.abs(r) < ransac_thresh) else 0.0
    return n, float(d), np.abs(r) < max(ransac_thresh, 3 * s)


def mad_sigma(x):
    x = np.asarray(x)
    return float(1.4826 * np.median(np.abs(x - np.median(x)))) if len(x) else float("nan")


# ----------------------------------------------------------------------------------------------- noise model
@dataclass
class SigmaModel:
    """sigma_z(z) = a + b*z^2 [m]; default = high-frequency per-pixel noise measured on wall_test (see depth_study)."""
    a: float = 0.0005
    b: float = 0.0015

    def __call__(self, z):
        return self.a + self.b * np.asarray(z) ** 2


def fit_sigma_model(z_bins, sig, w=None) -> dict:
    """Weighted LSQ fit sigma = a + b z^2 (and the pure quadratic sigma = b z^2, and a + c z) -> dict with rmse."""
    z, s = np.asarray(z_bins, float), np.asarray(sig, float)
    w = np.ones_like(z) if w is None else np.sqrt(np.asarray(w, float))
    out = {}
    for name, A in (("a+b*z^2", np.stack([np.ones_like(z), z ** 2], 1)), ("b*z^2", z[:, None] ** 2),
                    ("a+b*z", np.stack([np.ones_like(z), z], 1))):
        coef, *_ = np.linalg.lstsq(A * w[:, None], s * w, rcond=None)
        pred = A @ coef
        out[name] = {"coef": coef.tolist(), "rmse_m": float(np.sqrt(np.mean((pred - s) ** 2)))}
    return out


def highpass_residual(z: np.ndarray, sigma_px: float = 3.0, grad_rel: float = 0.02):
    """Per-pixel high-frequency depth noise: z - Gaussian(z) (a Gaussian blur leaves planar ramps unchanged, so on smooth
    surfaces this isolates pixel noise).  Pixels near depth discontinuities / invalid pixels are masked out.
    Returns (r, mask)."""
    valid = (z > 0).astype(np.float32)
    k = int(2 * round(3 * sigma_px) + 1)
    num = cv2.GaussianBlur(z * valid, (k, k), sigma_px); den = cv2.GaussianBlur(valid, (k, k), sigma_px)
    sm = np.where(den > 0.99, num / np.maximum(den, 1e-6), 0)
    big = np.where(z > 0, z, 0).astype(np.float32); small = np.where(z > 0, z, 1e6).astype(np.float32)
    ker = np.ones((5, 5), np.uint8)
    span = cv2.dilate(big, ker) - cv2.erode(small, ker)
    m = (z > 0) & (sm > 0) & (span < grad_rel * np.maximum(z, 1e-3) + 0.01)
    return z - sm, m


def warp_depth(z_src, T_dst_src, K, shape=None):
    """Forward z-buffer warp of a depth image into another camera with the same intrinsics -> depth in dst (0 = hole)."""
    H, W = z_src.shape if shape is None else shape
    P, v, u = backproject(z_src, K)
    Q = P @ T_dst_src[:3, :3].T + T_dst_src[:3, 3]
    ok = Q[:, 2] > 0.05
    Q = Q[ok]
    uu = np.round(Q[:, 0] / Q[:, 2] * K[0, 0] + K[0, 2]).astype(int); vv = np.round(Q[:, 1] / Q[:, 2] * K[1, 1] + K[1, 2]).astype(int)
    m = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H)
    out = np.full((H, W), np.inf, np.float32)
    np.minimum.at(out, (vv[m], uu[m]), Q[m, 2].astype(np.float32))
    out[~np.isfinite(out)] = 0
    return out


# ----------------------------------------------------------------------------------------------- filters
@dataclass
class FilterConfig:
    """Depth pre-filter chain (applied per frame before TSDF integration).  Defaults = recommended (see depth_study)."""
    depth_min: float = 0.25
    depth_max: float = 3.0
    border_px: int = 0                  # crop unreliable image border (stereo matcher margin)
    spatial: str = "none"               # none | median3 | median5 | bilateral | jbf_ir
    bil_d: int = 7                      # bilateral / joint-bilateral diameter [px]
    bil_sigma_space: float = 3.0
    bil_sigma_disp: float = 0.5         # range sigma in DISPARITY px (noise is ~constant in disparity)
    flying: str = "mixed"               # none | span (P1.3 rule) | mixed (edge-preserving: drop only in-between pixels)
    flying_rel: float = 0.04            # P1.3 'span' threshold (fraction of z)
    flying_k: float = 4.0               # 'mixed': discontinuity threshold = flying_k * sigma(z) + flying_abs
    flying_abs: float = 0.01
    grazing_deg: float = 0.0            # >0: drop pixels whose surface normal is > this angle from the viewing ray
    temporal: int = 0                   # half window of neighbour frames warped in for a consistency check (0 = off)
    temporal_k: float = 3.0             # keep pixel if >= temporal_min neighbours agree within temporal_k*sigma(z)+1 cm
    temporal_min: int = 1
    temporal_avg: bool = False          # also replace z by the weighted mean of the agreeing samples


def _disp(z, fB):
    return np.where(z > 0, fB / np.maximum(z, 1e-6), 0).astype(np.float32)


def _undisp(d, fB):
    return np.where(d > 0, fB / np.maximum(d, 1e-6), 0).astype(np.float32)


def flying_mixed(z, sigma: SigmaModel, k=4.0, abs_m=0.01):
    """Edge-preserving flying-pixel removal: a pixel is 'mixed' if its 3x3 neighbourhood contains BOTH a clearly
    nearer and a clearly farther neighbour (it lies between two surfaces), or if it is an isolated sample sticking out
    on one side with no supporting neighbour.  Both true surfaces of a step edge are kept (unlike the P1.3 span rule,
    which erodes ~1-2 px on each side of every discontinuity)."""
    valid = z > 0
    t = (k * sigma(z) + abs_m).astype(np.float32)
    big = np.where(valid, z, 0).astype(np.float32); small = np.where(valid, z, 1e6).astype(np.float32)
    ker = np.ones((3, 3), np.uint8)
    zmax, zmin = cv2.dilate(big, ker), cv2.erode(small, ker)
    mixed = (zmax - z > t) & (z - zmin > t)
    # isolated: fewer than 3 of 8 neighbours within t
    cnt = np.zeros_like(z, np.int32)
    zp = np.pad(z, 1)
    H, W = z.shape
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dy == 0 and dx == 0:
                continue
            nb = zp[1 + dy:1 + dy + H, 1 + dx:1 + dx + W]
            cnt += ((nb > 0) & (np.abs(nb - z) < t)).astype(np.int32)
    iso = cnt < 3
    out = z.copy(); out[valid & (mixed | iso)] = 0
    return out


def flying_span(z, rel=0.04):
    """P1.3 rule: drop pixels whose 3x3 span exceeds rel*z (removes both sides of every edge)."""
    valid = z > 0
    big = np.where(valid, z, 0).astype(np.float32); small = np.where(valid, z, 1e6).astype(np.float32)
    k = np.ones((3, 3), np.uint8)
    out = z.copy(); out[(cv2.dilate(big, k) - cv2.erode(small, k)) > rel * z] = 0
    return out


def grazing_mask(z, K, max_deg):
    """True where the local surface normal (from depth gradients) is within max_deg of the viewing ray."""
    H, W = z.shape
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    X = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], -1).astype(np.float32)
    dx = np.zeros_like(X); dy = np.zeros_like(X)
    dx[:, 1:-1] = X[:, 2:] - X[:, :-2]; dy[1:-1] = X[2:] - X[:-2]
    n = np.cross(dx, dy); n /= np.linalg.norm(n, axis=-1, keepdims=True) + 1e-12
    ray = X / (np.linalg.norm(X, axis=-1, keepdims=True) + 1e-12)
    c = np.abs((n * ray).sum(-1))
    return c >= np.cos(np.radians(max_deg))


def spatial_filter(z, cfg: FilterConfig, fB: float, ir=None):
    """Spatial smoothing in the disparity domain (constant noise there).  Invalid pixels are not filled."""
    if cfg.spatial == "none":
        return z
    valid = z > 0
    if cfg.spatial in ("median3", "median5"):
        k = 3 if cfg.spatial == "median3" else 5
        out = cv2.medianBlur(z.astype(np.float32), k)
        return np.where(valid & (out > 0), out, 0).astype(np.float32)
    d = _disp(z, fB)
    if cfg.spatial == "bilateral":
        f = cv2.bilateralFilter(d, cfg.bil_d, cfg.bil_sigma_disp, cfg.bil_sigma_space)
    elif cfg.spatial == "jbf_ir":
        if ir is None:
            f = cv2.bilateralFilter(d, cfg.bil_d, cfg.bil_sigma_disp, cfg.bil_sigma_space)
        else:
            f = cv2.ximgproc.jointBilateralFilter(ir.astype(np.float32), d, cfg.bil_d, 8.0, cfg.bil_sigma_space)
            # guard: do not smooth across depth edges the IR does not see
            f = np.where(np.abs(f - d) < 4 * cfg.bil_sigma_disp, f, d)
    else:
        raise ValueError(cfg.spatial)
    # the filters above treat invalid (0) as data: renormalise with a filtered validity mask
    if not valid.all():
        f = np.where(valid, f, 0)
    return np.where(valid, _undisp(f, fB), 0).astype(np.float32)


def prefilter(z, cfg: FilterConfig, sigma: SigmaModel, K, fB: float | None, ir=None, neighbours=None) -> np.ndarray:
    """Full per-frame chain: range gate -> border crop -> flying pixels -> grazing -> spatial -> temporal check.

    neighbours: optional list of (z_nb, T_this_nb) for the temporal consistency check (cfg.temporal > 0)."""
    z = z.astype(np.float32).copy()
    z[(z < cfg.depth_min) | (z > cfg.depth_max)] = 0
    if cfg.border_px > 0:
        b = cfg.border_px; z[:b] = 0; z[-b:] = 0; z[:, :b] = 0; z[:, -b:] = 0
    if cfg.flying == "span":
        z = flying_span(z, cfg.flying_rel)
    elif cfg.flying == "mixed":
        z = flying_mixed(z, sigma, cfg.flying_k, cfg.flying_abs)
    if cfg.grazing_deg > 0:
        z[~grazing_mask(z, K, cfg.grazing_deg)] = 0
    if fB is None:
        fB = 30.0
    z = spatial_filter(z, cfg, fB, ir)
    if cfg.temporal > 0 and neighbours:
        z = temporal_check(z, neighbours, K, sigma, cfg)
    return z


def temporal_check(z, neighbours, K, sigma: SigmaModel, cfg: FilterConfig):
    """Warp neighbour depths into this frame; keep pixels confirmed by >= temporal_min neighbours
    (|dz| < temporal_k*sigma(z) + 1 cm); optional averaging of the agreeing samples (inverse-variance = equal here)."""
    tol = cfg.temporal_k * sigma(z) + 0.01
    cnt = np.zeros(z.shape, np.int32); acc = z.copy(); nacc = (z > 0).astype(np.float32)
    seen = np.zeros(z.shape, bool)
    for zn, T in neighbours:
        w = warp_depth(zn, T, K, z.shape)
        has = (w > 0) & (z > 0)
        seen |= has
        ok = has & (np.abs(w - z) < tol)
        cnt += ok
        if cfg.temporal_avg:
            acc += np.where(ok, w, 0); nacc += ok
    out = z.copy()
    # only reject where neighbours SAW the pixel and disagreed (holes in the neighbours are not evidence)
    out[seen & (cnt < cfg.temporal_min)] = 0
    if cfg.temporal_avg:
        out = np.where(out > 0, acc / np.maximum(nacc, 1), 0).astype(np.float32)
    return out


def config_dict(cfg) -> dict:
    return asdict(cfg)
