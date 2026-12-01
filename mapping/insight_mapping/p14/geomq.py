"""P1.4 C — non-saturating geometric quality metrics for fused maps (point clouds / mesh vertices).

All functions take an (N,3) float array in metres (use ``load_points`` for .ply/.pcd/mesh files) and are
scene-agnostic: they work on wall_test (one dominant wall), scale_test and room_loop (many planes).  Distances are
reported in millimetres (``*_mm``) and histograms use 1 mm bins, so nothing saturates at the voxel size or at a
fixed band (the P1.3 ``plane_thickness`` FWHM was quantised to 2 cm and polluted by neighbouring structure).

Main entry point
----------------
    m = evaluate_map(P, session=(ex, traj_csv), ref_points=None)   # -> dict, all sub-metrics below

Sub-metrics
-----------
* ``patch_thickness``  local planar patches (default 20 cm cubes): robust IRLS plane per patch, signed residuals ->
                       MAD-sigma, p90|r|, FWHM of the 1 mm histogram; summarised over patches (median / p75 / p90).
                       This is the local "how thick is the surface" figure.  Non-planar patches (corners, objects) are
                       reported separately via a planarity test, not mixed in.
* ``double_layer``     per patch: bimodality of the 1 mm signed-distance histogram (two peaks >= ``min_sep_mm`` apart,
                       valley < 60 % of the smaller peak) -> fraction of ghosted patches + median layer separation.
* ``global_planes``    sequential RANSAC + IRLS for the dominant planes: residual MAD/p90/RMS within a +-band, plus
                       ``waviness_mm`` = std of 20 cm patch offsets from the global plane (low-frequency non-flatness,
                       e.g. stereo bias blobs that survive fusion) and covered area.
* ``coverage_retention`` fraction of raw-valid depth pixels (8x8 px cells, sampled frames) that the map still covers
                       -> 'effective point retention relative to the raw valid depth'.
* ``detail``           corner sharpness of plane pairs (RMS/p90 distance of points near the intersection line to the
                       nearer plane: rounding by over-smoothing raises it) and curvature percentiles (surface variation
                       at 3 cm): an over-filtered map loses high-curvature points.
* ``split_half``       wrapper of the P1.3 even/odd sub-map distance (pass two clouds).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import open3d as o3d

from . import depthq as dq


# ------------------------------------------------------------------------------------------------ io
def load_points(src, max_points: int | None = None, seed: int = 0) -> np.ndarray:
    """(N,3) float64 from a path (.ply/.pcd point cloud, or mesh .ply -> vertices), an Open3D geometry or an array."""
    if isinstance(src, np.ndarray):
        P = src
    elif isinstance(src, o3d.geometry.PointCloud):
        P = np.asarray(src.points)
    elif isinstance(src, o3d.geometry.TriangleMesh):
        P = np.asarray(src.vertices)
    else:
        p = Path(src)
        pc = o3d.io.read_point_cloud(str(p))
        P = np.asarray(pc.points)
        if len(P) == 0:
            P = np.asarray(o3d.io.read_triangle_mesh(str(p)).vertices)
    P = np.asarray(P, np.float64)
    if max_points and len(P) > max_points:
        P = P[np.random.default_rng(seed).choice(len(P), max_points, replace=False)]
    return P


# ------------------------------------------------------------------------------------------------ helpers
def _irls_plane(Q, iters=4):
    c = Q.mean(0)
    _, s, Vt = np.linalg.svd(Q - c, full_matrices=False)
    n = Vt[2]; w = np.ones(len(Q))
    for _ in range(iters):
        r = (Q - c) @ n
        sc = 1.4826 * np.median(np.abs(r)) + 1e-5
        u = np.clip(r / (4.685 * sc), -1, 1); w = (1 - u ** 2) ** 2
        if w.sum() < 3:
            break
        c = (Q * w[:, None]).sum(0) / w.sum()
        _, s, Vt = np.linalg.svd((Q - c) * np.sqrt(w)[:, None], full_matrices=False)
        n = Vt[2]
    ev = s ** 2
    return n, c, (Q - c) @ n, ev


def _hist(r_mm, half=100, smooth=1.0):
    h, e = np.histogram(r_mm, bins=np.arange(-half, half + 1, 1.0))
    if smooth > 0:
        k = np.exp(-0.5 * (np.arange(-4, 5) / smooth) ** 2); k /= k.sum()
        h = np.convolve(h.astype(float), k, mode="same")
    return h.astype(float), 0.5 * (e[1:] + e[:-1])


def fwhm_mm(r_mm, half=100):
    """FWHM of the (1 mm-bin, lightly smoothed) histogram around its main peak [mm]."""
    h, c = _hist(r_mm, half, 1.0)
    if h.max() <= 0:
        return float("nan")
    i = int(np.argmax(h)); t = h[i] / 2
    lo = i
    while lo > 0 and h[lo - 1] >= t:
        lo -= 1
    hi = i
    while hi < len(h) - 1 and h[hi + 1] >= t:
        hi += 1
    # linear sub-bin interpolation at both flanks
    l = lo - (h[lo] - t) / max(h[lo] - h[lo - 1], 1e-9) if lo > 0 else lo
    r = hi + (h[hi] - t) / max(h[hi] - h[hi + 1], 1e-9) if hi < len(h) - 1 else hi
    return float(r - l)


def bimodality(r_mm, min_sep_mm=6.0, rel_peak=0.25, valley=0.6, half=100):
    """-> (is_bimodal, separation_mm).  Peaks of the 2 mm-smoothed 1 mm histogram."""
    h, c = _hist(r_mm, half, 2.0)
    if h.max() <= 0:
        return False, 0.0
    pk = [i for i in range(1, len(h) - 1) if h[i] >= h[i - 1] and h[i] > h[i + 1] and h[i] >= rel_peak * h.max()]
    best = (False, 0.0)
    for a in range(len(pk)):
        for b in range(a + 1, len(pk)):
            i, j = pk[a], pk[b]
            if c[j] - c[i] < min_sep_mm:
                continue
            if h[i:j + 1].min() < valley * min(h[i], h[j]):
                if c[j] - c[i] > best[1]:
                    best = (True, float(c[j] - c[i]))
    return best


def _cells(P, size):
    key = np.floor(P / size).astype(np.int64)
    key -= key.min(0)
    k = (key[:, 0] * 1_000_003 + key[:, 1]) * 1_000_033 + key[:, 2]
    order = np.argsort(k, kind="stable")
    ks = k[order]
    starts = np.r_[0, np.nonzero(np.diff(ks))[0] + 1]
    ends = np.r_[starts[1:], len(ks)]
    return order, starts, ends


def _q(x, qs=(50, 75, 90)):
    x = np.asarray(x, float); x = x[np.isfinite(x)]
    if not len(x):
        return {f"p{q}": None for q in qs}
    return {f"p{q}": float(np.percentile(x, q)) for q in qs}


# ------------------------------------------------------------------------------------------------ metrics
def patch_thickness(P, patch: float = 0.20, min_points: int = 60, planar_ratio: float = 0.10, min_sep_mm: float = 6.0,
                    return_patches: bool = False) -> dict:
    """Local surface thickness on ``patch``-sized cubes (robust per-patch plane, 1 mm histograms).

    A patch is 'planar' if its robust-inlier eigenvalue ratio lambda_min/lambda_mid < planar_ratio (0.10 accepts a
    20 cm patch up to ~18 mm sigma thick) AFTER removing the outer 10 % of |r| (so a ghosted double layer still counts
    as planar: it is a thick plane, not a corner), and lambda_mid/lambda_max > 0.05 (2-D extent, not a line).
    Returns summary over planar patches: mad_mm / p90_mm / fwhm_mm quantiles, bimodal fraction + separation, and the
    number of patches; plus 'all_patches' summary including non-planar ones."""
    P = np.asarray(P, np.float64)
    order, st, en = _cells(P, patch)
    rows = []
    for a, b in zip(st, en):
        if b - a < min_points:
            continue
        Q = P[order[a:b]]
        n, c, r, ev = _irls_plane(Q)
        r_mm = 1000 * r
        core = np.abs(r_mm) <= np.percentile(np.abs(r_mm), 90)
        Qc = Q[core]
        if len(Qc) < 10:
            continue
        evc = np.linalg.svd(Qc - Qc.mean(0), compute_uv=False) ** 2
        planar = evc[2] / max(evc[1], 1e-12) < planar_ratio and evc[1] / max(evc[0], 1e-12) > 0.05
        bm, sep = bimodality(r_mm, min_sep_mm)
        rows.append((len(Q), dq.mad_sigma(r_mm), float(np.percentile(np.abs(r_mm - np.median(r_mm)), 90)), fwhm_mm(r_mm),
                     bm, sep, planar, float(np.sqrt(np.mean(r_mm ** 2)))))
    if not rows:
        return {"patches": 0}
    R = np.array(rows, dtype=object)
    pl = R[:, 6].astype(bool)

    def summ(m):
        if not m.any():
            return {"patches": 0}
        return {"patches": int(m.sum()), "points": int(R[m, 0].astype(int).sum()),
                "mad_mm": _q(R[m, 1]), "p90_abs_mm": _q(R[m, 2]), "fwhm_mm": _q(R[m, 3]), "rms_mm": _q(R[m, 7]),
                "bimodal_fraction": float(R[m, 4].astype(bool).mean()),
                "bimodal_sep_mm_median": float(np.median(R[m, 5][R[m, 4].astype(bool)].astype(float))) if R[m, 4].astype(bool).any() else 0.0}
    out = {"patch_m": patch, "planar": summ(pl), "all_patches": summ(np.ones(len(R), bool)),
           "planar_patch_fraction": float(pl.mean())}
    if return_patches:
        out["_rows"] = R
    return out


def double_layer(P, patch: float = 0.20, min_points: int = 60, min_sep_mm: float = 6.0) -> dict:
    """Ghosting / double-surface detector (alias view of ``patch_thickness`` bimodality on planar patches)."""
    t = patch_thickness(P, patch, min_points, min_sep_mm=min_sep_mm)
    s = t.get("planar", {})
    return {"patches": s.get("patches", 0), "bimodal_fraction": s.get("bimodal_fraction"),
            "bimodal_sep_mm_median": s.get("bimodal_sep_mm_median")}


def global_planes(P, n_planes: int = 4, ransac_thresh: float = 0.04, band: float = 0.10, min_frac: float = 0.03,
                  waviness_patch: float = 0.20, seed: int = 0, max_points: int = 400000, grid: float = 0.01) -> list:
    """Dominant planes by sequential RANSAC+IRLS (depthq.robust_plane).  For each plane, statistics of the signed
    distance of points within +-band of it, restricted to the largest connected footprint (2 cm grid in-plane):
    mad_mm, p90_abs_mm, rms_mm, fwhm_mm (1 mm bins), waviness_mm (std of per-patch median offsets), area_m2.
    The cloud is first voxel-averaged on a `grid` (1 cm) lattice so maps of different density are comparable."""
    P = load_points(P)
    P = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P)).voxel_down_sample(grid).points)
    P = load_points(P, max_points, seed)
    rest = np.ones(len(P), bool); out = []
    for k in range(n_planes):
        Q = P[rest]
        if len(Q) < max(2000, min_frac * len(P)):
            break
        n, d, inl = dq.robust_plane(Q, ransac_thresh, iters=300, seed=seed + k)
        if inl.sum() < min_frac * len(P):
            break
        r_all = P @ n + d
        m = (np.abs(r_all) < band) & rest
        # in-plane footprint: keep cells (5 cm) dense in inliers to avoid neighbouring structure crossing the band
        e1 = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
        uv = np.stack([P @ e1, P @ e2], 1)
        cell = np.floor(uv / 0.05).astype(np.int64)
        ci = np.abs(r_all) < ransac_thresh
        keyall = cell[:, 0] * 1_000_003 + cell[:, 1]
        ku, cnt_in = np.unique(keyall[ci & rest], return_counts=True)
        dense = set(ku[cnt_in >= 5].tolist())
        foot = np.isin(keyall, list(dense))
        m &= foot
        if m.sum() < 100:
            rest[np.nonzero(rest)[0][inl]] = False
            continue
        r = r_all[m] * 1000
        # orient normal so that most observers... (sign arbitrary): report |values|
        # waviness: per in-plane 20 cm cell median offset
        wc = np.floor(uv[m] / waviness_patch).astype(np.int64); wk = wc[:, 0] * 1_000_003 + wc[:, 1]
        uk, inv, cnt = np.unique(wk, return_inverse=True, return_counts=True)
        med = np.array([np.median(r[inv == i]) for i in range(len(uk)) if cnt[i] >= 30])
        out.append({"normal": n.tolist(), "d": d, "points_in_band": int(m.sum()), "inliers_ransac": int(inl.sum()),
                    "mad_mm": dq.mad_sigma(r), "p90_abs_mm": float(np.percentile(np.abs(r - np.median(r)), 90)),
                    "rms_mm": float(np.sqrt(np.mean((r - np.median(r)) ** 2))), "fwhm_mm": fwhm_mm(r, half=int(band * 1000)),
                    "waviness_mm": float(np.std(med)) if len(med) > 2 else None,
                    "waviness_p2p_mm": float(np.ptp(med)) if len(med) > 2 else None,
                    "area_m2": len(dense) * 0.05 ** 2,
                    "kind": "horizontal" if abs(n[2]) > 0.9 else ("vertical" if abs(n[2]) < 0.2 else "oblique")})
        rest &= ~(np.abs(r_all) < max(ransac_thresh, 0.03))
    return out


def coverage_retention(P_map, ex, traj_csv, n_frames: int = 40, cell_px: int = 8, depth_min: float = 0.25,
                       depth_max: float = 3.0, tol_abs: float = 0.10, tol_rel: float = 0.10) -> dict:
    """Effective point retention relative to the raw valid depth.

    For ``n_frames`` evenly sampled depth frames, raw-valid pixels (depth_min..depth_max) are grouped into
    cell_px x cell_px cells; a cell is 'retained' if a map point projects into it (pose from the trajectory) with depth
    within tol_abs + tol_rel*z of the cell's raw median depth.  Returns the retained fraction (overall + per frame
    quantiles).  Independent of how the map was made (point accumulation or TSDF)."""
    P = load_points(P_map)
    seq = dq.DepthSeq(ex, traj_csv)
    K = seq.K; H, W = seq.cam.height, seq.cam.width
    gh, gw = H // cell_px, W // cell_px
    idx = np.linspace(0, len(seq) - 1, min(n_frames, len(seq))).astype(int)
    fr = []; tot_c = tot_r = 0
    for i in idx:
        z = seq.depth(i)[:gh * cell_px, :gw * cell_px]
        v = (z >= depth_min) & (z <= depth_max)
        zz = np.where(v, z, np.nan).reshape(gh, cell_px, gw, cell_px)
        cnt = v.reshape(gh, cell_px, gw, cell_px).sum((1, 3))
        with np.errstate(all="ignore"):
            import warnings
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                med = np.nanmedian(zz, axis=(1, 3))
        has = cnt >= cell_px * cell_px // 4
        T = np.linalg.inv(seq.T_wd[i])
        Q = P @ T[:3, :3].T + T[:3, 3]
        ok = Q[:, 2] > 0.05
        Q = Q[ok]
        u = Q[:, 0] / Q[:, 2] * K[0, 0] + K[0, 2]; vv = Q[:, 1] / Q[:, 2] * K[1, 1] + K[1, 2]
        cu, cv = np.floor(u / cell_px).astype(int), np.floor(vv / cell_px).astype(int)
        m = (cu >= 0) & (cu < gw) & (cv >= 0) & (cv < gh)
        cu, cv, qz = cu[m], cv[m], Q[m, 2]
        mz = med[cv, cu]
        good = np.isfinite(mz) & (np.abs(qz - mz) < tol_abs + tol_rel * mz)
        cov = np.zeros((gh, gw), bool); cov[cv[good], cu[good]] = True
        c, r = int(has.sum()), int((has & cov).sum())
        tot_c += c; tot_r += r
        if c:
            fr.append(r / c)
    return {"frames": len(idx), "cell_px": cell_px, "retention": tot_r / max(tot_c, 1), "per_frame": _q(fr, (10, 50, 90))}


def curvature_stats(P, radius: float = 0.03, max_nn: int = 60, n_query: int = 30000, seed: int = 0) -> dict:
    """Surface variation lambda0/(l0+l1+l2) of the radius neighbourhood (full-density cloud) at n_query random points:
    percentiles (p50 = flat-area noise, p95/p99 = edges / details).  Lower p99 after filtering = details smoothed
    away; higher p50 = noise.  Points with < 5 neighbours are skipped (reported as frac_sparse)."""
    P = load_points(P)
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    tree = o3d.geometry.KDTreeFlann(pc)
    q = np.random.default_rng(seed).choice(len(P), min(n_query, len(P)), replace=False)
    sv = []; sparse = 0
    for i in q:
        k, idx, _ = tree.search_hybrid_vector_3d(P[i], radius, max_nn)
        if k < 5:
            sparse += 1; continue
        X = P[np.asarray(idx)]; X = X - X.mean(0)
        ev = np.linalg.eigvalsh(X.T @ X)
        sv.append(ev[0] / max(ev.sum(), 1e-15))
    sv = np.asarray(sv)
    if not len(sv):
        return {"radius_m": radius, "p50": None, "p90": None, "p95": None, "p99": None, "frac_sparse": 1.0}
    return {"radius_m": radius, **{f"p{q_}": float(np.percentile(sv, q_)) for q_ in (50, 90, 95, 99)},
            "frac_gt_0.05": float((sv > 0.05).mean()), "frac_sparse": sparse / len(q)}


def corner_sharpness(P, planes: list, max_dist: float = 0.06, min_angle_deg: float = 45.0, min_points: int = 200) -> list:
    """For every pair of fitted planes meeting at >= min_angle_deg whose intersection line is populated: points within
    max_dist of the line (and within the band of both planes) -> distance to the NEARER plane.  A sharp corner gives
    ~noise level; over-smoothing (filters / large voxels / truncation) rounds it and raises rms/p90."""
    P = load_points(P)
    out = []
    for i in range(len(planes)):
        for j in range(i + 1, len(planes)):
            n1, d1 = np.array(planes[i]["normal"]), planes[i]["d"]; n2, d2 = np.array(planes[j]["normal"]), planes[j]["d"]
            ang = np.degrees(np.arccos(np.clip(abs(n1 @ n2), -1, 1)))
            if ang < min_angle_deg:
                continue
            r1, r2 = P @ n1 + d1, P @ n2 + d2
            # distance to the intersection line (in the 2-D frame spanned by n1, n2 for near-perpendicular planes)
            near = (np.abs(r1) < max_dist) & (np.abs(r2) < max_dist)
            if near.sum() < min_points:
                continue
            dn = np.minimum(np.abs(r1[near]), np.abs(r2[near])) * 1000
            out.append({"planes": [i, j], "angle_deg": float(ang), "points": int(near.sum()),
                        "rms_mm": float(np.sqrt(np.mean(dn ** 2))), "p90_mm": float(np.percentile(dn, 90)),
                        "median_mm": float(np.median(dn))})
    return out


def split_half(a, b, voxel: float = 0.01) -> dict:
    from ..p13.fuse import split_half_distance
    return split_half_distance(a, b, voxel)


def evaluate_map(src, session=None, patch: float = 0.20, n_planes: int = 4, retention_frames: int = 40,
                 depth_max: float = 3.0, curvature_radius: float = 0.03, plane_thresh: float = 0.06,
                 plane_band: float = 0.15) -> dict:
    """All metrics for one map.  src: path / geometry / array.  session: optional (Extracted, traj_csv) for the
    coverage-retention metric.  Returns a JSON-serialisable dict; ``headline`` holds the few numbers to compare:
      thick_mad_mm      median over planar 20 cm patches of the robust residual sigma      (lower = thinner surface)
      thick_p90_mm      median over planar patches of p90 |r|                              (lower)
      thick_fwhm_mm     median over planar patches of the 1 mm-bin FWHM                    (lower)
      bimodal_frac      fraction of planar patches with two layers                         (lower = less ghosting)
      plane0_mad_mm / plane0_waviness_mm  dominant plane residual / low-frequency flatness (lower)
      retention         coverage of raw-valid depth                                        (higher)
      corner_rms_mm     sharpness of plane-plane corners if any                            (lower = sharper)
      curv_p99          99th pct surface variation                                         (detail; compare to raw)
    """
    P = load_points(src)
    rep = {"points": int(len(P))}
    rep["patch_thickness"] = patch_thickness(P, patch)
    rep["global_planes"] = global_planes(P, n_planes, ransac_thresh=plane_thresh, band=plane_band)
    rep["corners"] = corner_sharpness(P, rep["global_planes"])
    rep["curvature"] = curvature_stats(P, curvature_radius)
    if session is not None:
        rep["coverage"] = coverage_retention(P, session[0], session[1], retention_frames, depth_max=depth_max)
    pl = rep["patch_thickness"].get("planar", {})
    g0 = rep["global_planes"][0] if rep["global_planes"] else {}
    rep["headline"] = {
        "points": rep["points"],
        "thick_mad_mm": (pl.get("mad_mm") or {}).get("p50"), "thick_p90_mm": (pl.get("p90_abs_mm") or {}).get("p50"),
        "thick_fwhm_mm": (pl.get("fwhm_mm") or {}).get("p50"), "planar_patches": pl.get("patches"),
        "bimodal_frac": pl.get("bimodal_fraction"),
        "plane0_mad_mm": g0.get("mad_mm"), "plane0_p90_mm": g0.get("p90_abs_mm"), "plane0_waviness_mm": g0.get("waviness_mm"),
        "plane0_area_m2": g0.get("area_m2"),
        "retention": rep.get("coverage", {}).get("retention"),
        "corner_rms_mm": float(np.median([c["rms_mm"] for c in rep["corners"]])) if rep["corners"] else None,
        "curv_p50": rep["curvature"]["p50"], "curv_p99": rep["curvature"]["p99"]}
    return rep
