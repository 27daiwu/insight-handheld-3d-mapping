"""P1.3 route-comparison metrics.  None needs ground truth; none is an absolute accuracy.
 * trajectory continuity (steps, accelerations, rotation rates, jumps, gaps)
 * multi-view depth reprojection consistency (geometric self-consistency of poses + depth)
 * plane thickness of the fused map (ghosting: double walls / smeared surfaces)
 * pairwise trajectory agreement after Sim(3) alignment (relative, NOT accuracy)
"""
from __future__ import annotations

import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation

from .. import se3
from ..calib import rectified_model
from ..extract import Extracted
from ..slam import pipeline as sp


def traj_continuity(csv_path, expect_dt_ms=33.3) -> dict:
    ts, T = sp.read_trajectory_csv(csv_path)
    t = ts / 1e9
    dt = np.diff(t)
    p = T[:, :3, 3]
    step = np.linalg.norm(np.diff(p, axis=0), axis=1)
    v = step / np.maximum(dt, 1e-6)
    rot = np.array([np.degrees(se3.rot_angle(se3.relative(T[i], T[i + 1])[:3, :3])) for i in range(len(T) - 1)])
    w = rot / np.maximum(dt, 1e-6)
    acc = np.linalg.norm(np.diff(np.diff(p, axis=0) / dt[:, None], axis=0), axis=1) / np.maximum(0.5 * (dt[1:] + dt[:-1]), 1e-6)
    # jerk-free smoothness: deviation from a local 5-point moving average of positions
    k = 5
    pm = np.stack([np.convolve(p[:, i], np.ones(k) / k, mode="valid") for i in range(3)], 1)
    dev = np.linalg.norm(p[k // 2: len(p) - k // 2] - pm, axis=1)
    return {"frames": int(len(ts)), "duration_s": float(t[-1] - t[0]), "path_length_m": float(step.sum()),
            "gaps_gt_100ms": int((dt > 0.1).sum()), "max_gap_ms": float(dt.max() * 1e3),
            "speed_mps": {"median": float(np.median(v)), "p99": float(np.percentile(v, 99)), "max": float(v.max())},
            "max_step_m": float(step.max()), "jumps_speed_gt_3mps": int((v > 3.0).sum()),
            "ang_rate_dps": {"median": float(np.median(w)), "p99": float(np.percentile(w, 99)), "max": float(w.max())},
            "accel_mps2": {"median": float(np.median(acc)), "p99": float(np.percentile(acc, 99)), "max": float(acc.max())},
            "local_roughness_m": {"median": float(np.median(dev)), "p99": float(np.percentile(dev, 99))},
            "start_end_gap_m": float(np.linalg.norm(p[-1] - p[0]))}


def select_pairs(ex: Extracted, ref_csv, min_trans=0.12, min_rot_deg=8.0, max_dt=1.5, per_frame=4, stride=1):
    """Depth-frame index pairs (a,b) with significant camera motion according to the REFERENCE trajectory (fixed across routes,
    so every route is judged on the same pairs).  Static pairs cannot discriminate poses."""
    ts, T = sp.read_trajectory_csv(ref_csv)
    di = ex.index("depth")
    ids = np.nonzero((di["stamp_ns"] >= ts[0]) & (di["stamp_ns"] <= ts[-1]))[0]
    Tw, *_ = se3.interpolate_poses(ts.astype(float), T, di["stamp_ns"][ids].astype(float))
    t = di["stamp_ns"][ids] / 1e9
    pairs = []
    for a in range(0, len(ids), stride):
        c = 0
        for b in range(a + 1, len(ids)):
            if t[b] - t[a] > max_dt:
                break
            rel = se3.relative(Tw[a], Tw[b])
            if np.linalg.norm(rel[:3, 3]) >= min_trans or np.degrees(se3.rot_angle(rel[:3, :3])) >= min_rot_deg:
                pairs.append((int(ids[a]), int(ids[b]))); c += 1
                if c >= per_frame:
                    break
    return pairs


def depth_consistency(ex: Extracted, traj_csv, pairs=None, max_pairs_per_frame=4, n_px=6000, depth_min=0.4, depth_max=5.0, seed=0, stride=2) -> dict:
    """Reproject depth i into depth frame j (j = i+gap, 0.15..1.2 s later): fraction of visible pixels with |dz| < max(3 cm, 3 % z)
    and the median |dz|/z.  Depends only on pose quality and depth, so it compares routes fairly."""
    rng = np.random.default_rng(seed)
    ts, T = traj_csv if isinstance(traj_csv, tuple) else sp.read_trajectory_csv(traj_csv)
    di = ex.index("depth"); cam = rectified_model(ex.cams["depth_info"])
    T_rd = ex.tf.lookup(ex.cams["rgb_info"].frame_id, ex.cams["depth_info"].frame_id)
    ok = (di["stamp_ns"] >= ts[0]) & (di["stamp_ns"] <= ts[-1])
    ids = np.nonzero(ok)[0]
    Tw, *_ = se3.interpolate_poses(ts.astype(float), T, di["stamp_ns"][ids].astype(float))
    Tw = Tw @ T_rd
    t = di["stamp_ns"][ids] / 1e9
    pos = {int(g): i for i, g in enumerate(ids)}
    by_a = {}
    for (ga, gb) in (pairs or []):
        if ga in pos and gb in pos:
            by_a.setdefault(pos[ga], []).append(pos[gb])
    cache = {}

    def dep(a):
        if a not in cache:
            z = ex.read(di["file"][ids[a]]).astype(np.float32) / 1000.0
            z[(z < depth_min) | (z > depth_max)] = 0
            cache[a] = z
        return cache[a]
    inl, tot, rel_all, per_pair, trunc = 0, 0, [], [], []
    for a in (sorted(by_a) if pairs is not None else range(0, len(ids), stride)):
        za = dep(a)
        v, u = np.nonzero(za > 0)
        if len(v) < 500:
            continue
        sel = rng.choice(len(v), min(n_px, len(v)), replace=False)
        v, u = v[sel], u[sel]; z = za[v, u].astype(np.float64)
        Xa = np.stack([(u - cam.cx) * z / cam.fx, (v - cam.cy) * z / cam.fy, z], 1)
        Xw = Xa @ Tw[a][:3, :3].T + Tw[a][:3, 3]
        partners = by_a[a] if pairs is not None else [b for b in range(a + 1, len(ids)) if 0.15 <= t[b] - t[a] <= 1.2][:max_pairs_per_frame]
        for b in partners:
            Xb = (Xw - Tw[b][:3, 3]) @ Tw[b][:3, :3]
            zb = Xb[:, 2]
            with np.errstate(divide="ignore", invalid="ignore"):
                ub = np.round(Xb[:, 0] * cam.fx / zb + cam.cx).astype(int); vb = np.round(Xb[:, 1] * cam.fy / zb + cam.cy).astype(int)
            m = (zb > depth_min) & (ub >= 2) & (ub < cam.width - 2) & (vb >= 2) & (vb < cam.height - 2)
            if m.sum() < 200:
                continue
            zm = dep(b)[vb[m], ub[m]]
            vis = zm > 0
            if vis.sum() < 200:
                continue
            dz = np.abs(zm[vis] - zb[m][vis])
            # only count pixels whose depth agrees to within 30 cm as "visible, same surface candidate" to exclude occlusions
            cand = dz < 0.3
            if cand.sum() < 100:
                continue
            thr = np.maximum(0.03, 0.03 * zb[m][vis][cand])
            i_ok = dz[cand] < thr
            inl += int(i_ok.sum()); tot += int(cand.sum())
            rel_all.append(dz[cand] / zb[m][vis][cand])
            trunc.append(np.minimum(dz[cand] / zb[m][vis][cand], 0.05))
            per_pair.append(float(i_ok.mean()))
    rel = np.concatenate(rel_all) if rel_all else np.array([1.0])
    return {"pairs": len(per_pair), "trunc_cost": float(np.concatenate(trunc).mean()) if trunc else 0.05,
            "inlier_fraction_3cm_3pct": inl / max(tot, 1), "median_abs_rel_err": float(np.median(rel)),
            "p90_abs_rel_err": float(np.percentile(rel, 90)), "pair_inlier_fraction_p10": float(np.percentile(per_pair, 10)) if per_pair else None}


def plane_thickness(pcd_path, n_planes=8, dist=0.04, band=0.10, seed=0, min_inliers=8000) -> dict:
    """Ghosting proxy. Iteratively RANSAC the dominant planes of the map (walls / floor / ceiling / table tops), refit each by least
    squares, and histogram the signed distance of all points within +-`band` (1 cm bins).  Reported per plane:
    FWHM of the histogram (thickness; a double wall or drifting surface widens it / makes two peaks) and the fraction of
    in-band points within 2 cm of the plane.  Aggregates are point-weighted.  Depends on sensor noise too, so it compares routes
    on the SAME data, it is not an accuracy figure."""
    o3d.utility.random.seed(seed)
    pcd = o3d.io.read_point_cloud(str(pcd_path))
    if len(pcd.points) > 800_000:
        pcd = pcd.voxel_down_sample(0.025)
    P_all = np.asarray(pcd.points)
    rest = pcd
    out = []
    for _ in range(n_planes):
        if len(rest.points) < min_inliers:
            break
        model, inl = rest.segment_plane(distance_threshold=dist, ransac_n=3, num_iterations=2000)
        if len(inl) < min_inliers:
            break
        Pi = np.asarray(rest.points)[inl]
        c = Pi.mean(0); u, sv, vt = np.linalg.svd(Pi - c, full_matrices=False)
        n = vt[2] / np.linalg.norm(vt[2])
        sd = (P_all - c) @ n
        # restrict to the plane's lateral support (inlier bounding region, dilated) so unrelated objects do not count
        lat = P_all - np.outer(sd, n)
        e1, e2 = vt[0], vt[1]
        a1, a2 = (Pi - c) @ e1, (Pi - c) @ e2
        l1, l2 = (lat - c) @ e1, (lat - c) @ e2
        sup = (l1 > a1.min() - 0.1) & (l1 < a1.max() + 0.1) & (l2 > a2.min() - 0.1) & (l2 < a2.max() + 0.1) & (np.abs(sd) < band)
        d = sd[sup]
        h, edges = np.histogram(d, bins=np.arange(-band, band + 1e-9, 0.01))
        pk = h.max(); half = np.nonzero(h >= pk / 2)[0]
        fwhm = (half.max() - half.min() + 1) * 0.01
        out.append({"inliers_4cm": int(len(inl)), "points_in_band": int(sup.sum()), "normal": n.tolist(),
                    "kind": "horizontal" if abs(n[2]) > 0.9 else ("vertical" if abs(n[2]) < 0.2 else "oblique"),
                    "fwhm_m": float(fwhm), "frac_within_2cm": float((np.abs(d) < 0.02).mean()), "std_in_band_m": float(d.std())})
        rest = rest.select_by_index(inl, invert=True)
    w = np.array([o["points_in_band"] for o in out], float) if out else np.array([1.0])
    agg = {}
    if out:
        agg = {"weighted_fwhm_m": float(np.average([o["fwhm_m"] for o in out], weights=w)),
               "weighted_frac_within_2cm": float(np.average([o["frac_within_2cm"] for o in out], weights=w)),
               "planes_found": len(out)}
    return {"planes": out, **agg}


def traj_agreement(csv_a, csv_b) -> dict:
    """Sim(3) and rigid alignment of b onto a on shared stamps. Reports relative disagreement only."""
    ta, Ta = sp.read_trajectory_csv(csv_a); tb, Tb = sp.read_trajectory_csv(csv_b)
    common, ia, ib = np.intersect1d(ta, tb, return_indices=True)
    if len(common) < 10:
        return {"common_frames": int(len(common))}
    pa, pb = Ta[ia][:, :3, 3], Tb[ib][:, :3, 3]
    out = {"common_frames": int(len(common))}
    for name, ws in (("rigid", False), ("sim3", True)):
        A = se3.umeyama_align(pb, pa, with_scale=ws)
        s = np.cbrt(np.linalg.det(A[:3, :3])) if ws else 1.0
        e = np.linalg.norm((pb @ A[:3, :3].T + A[:3, 3]) - pa, axis=1)
        out[name] = {"rmse_m": float(np.sqrt((e ** 2).mean())), "max_m": float(e.max()), **({"scale_b_to_a": float(s)} if ws else {})}
    la, lb = np.linalg.norm(np.diff(pa, axis=0), axis=1).sum(), np.linalg.norm(np.diff(pb, axis=0), axis=1).sum()
    out["path_length_ratio_b_over_a"] = float(lb / la)
    return out
