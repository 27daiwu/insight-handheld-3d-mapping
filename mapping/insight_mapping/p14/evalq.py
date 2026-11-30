"""P1.4 evaluation helpers that need no ground truth (all are relative / self-consistency figures).

* `pairs_local`  : depth-frame pairs 0.15–1.5 s apart with real motion (fixed from the raw VIO, identical for all routes)
* `pairs_long`   : long-range revisits (time separation ≥ 8 s) taken from visually verified loop candidates, shifted by
                   one frame so that the exact feature edges used by the optimiser are not re-used
* `depth_consistency` : dense depth reprojection agreement between frame pairs for a given trajectory (node stamps)
* `drift_proxy`  : median dense misalignment of long-range pairs = accumulated drift / repeated-wall indicator
"""
from __future__ import annotations

import numpy as np

from .. import se3
from ..calib import rectified_model
from ..extract import Extracted


def node_poses(stamps_ns, traj):
    """traj: (stamps, T) at nodes or any stamps -> poses at `stamps_ns` (interpolated, clamped)."""
    ts, T = traj
    ts = np.asarray(ts); q = np.asarray(stamps_ns)
    pos = {int(s): i for i, s in enumerate(ts)}
    if all(int(s) in pos for s in q):
        return T[[pos[int(s)] for s in q]]
    Ti, *_ = se3.interpolate_poses(ts.astype(float), T, q.astype(float))
    return Ti


def pairs_local(stamps_ns, T, min_trans=0.10, min_rot_deg=8.0, max_dt=1.5, per_frame=3, stride=2):
    t = np.asarray(stamps_ns) / 1e9; out = []
    for a in range(0, len(t), stride):
        c = 0
        for b in range(a + 1, len(t)):
            if t[b] - t[a] > max_dt:
                break
            if t[b] - t[a] < 0.15:
                continue
            rel = se3.relative(T[a], T[b])
            if np.linalg.norm(rel[:3, 3]) >= min_trans or np.degrees(se3.rot_angle(rel[:3, :3])) >= min_rot_deg:
                out.append((a, b)); c += 1
                if c >= per_frame:
                    break
    return out


def pairs_long(loop_edges, n_nodes, shift=1, max_pairs=400, seed=0):
    rng = np.random.default_rng(seed)
    out = sorted({(min(i + shift, n_nodes - 1), min(j + shift, n_nodes - 1)) for i, j, *_ in loop_edges})
    if len(out) > max_pairs:
        out = [out[k] for k in sorted(rng.choice(len(out), max_pairs, replace=False))]
    return out


def depth_consistency(ex: Extracted, node_stamps, T_nodes, pairs, depth_fn=None, n_px=5000, zmin=0.4, zmax=5.0, seed=0) -> dict:
    """T_nodes: T_world_depth at node_stamps.  Fraction of reprojected depth pixels agreeing within max(2 cm, 2 % z) (among
    those within 30 cm, i.e. same-surface candidates) and the median |dz|/z.  depth_fn(z) optionally transforms depth."""
    rng = np.random.default_rng(seed)
    di = ex.index("depth"); cam = rectified_model(ex.cams["depth_info"])
    pos = {int(s): k for k, s in enumerate(di["stamp_ns"])}
    cache = {}

    def dep(a):
        if a not in cache:
            z = ex.read(di["file"][pos[int(node_stamps[a])]]).astype(np.float32) / 1000.0
            z[(z < zmin) | (z > zmax)] = 0
            if depth_fn is not None:
                z = depth_fn(z)
            cache[a] = z
            if len(cache) > 300:
                cache.pop(next(iter(cache)))
        return cache[a]
    inl = tot = 0; rel_all = []; per_pair = []
    for a, b in pairs:
        za = dep(a); v, u = np.nonzero(za > 0)
        if len(v) < 500:
            continue
        s = rng.choice(len(v), min(n_px, len(v)), replace=False); v, u = v[s], u[s]; z = za[v, u].astype(np.float64)
        X = np.stack([(u - cam.cx) * z / cam.fx, (v - cam.cy) * z / cam.fy, z], 1)
        Tba = se3.inv(T_nodes[b]) @ T_nodes[a]
        Xb = X @ Tba[:3, :3].T + Tba[:3, 3]; zb = Xb[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            ub = np.round(Xb[:, 0] * cam.fx / zb + cam.cx); vb = np.round(Xb[:, 1] * cam.fy / zb + cam.cy)
        m = (zb > zmin) & (ub >= 1) & (ub < cam.width - 1) & (vb >= 1) & (vb < cam.height - 1)
        if m.sum() < 200:
            continue
        zm = dep(b)[vb[m].astype(int), ub[m].astype(int)]; vis = zm > 0
        dz = np.abs(zm[vis] - zb[m][vis]); zz = zb[m][vis]
        cand = dz < 0.3
        if cand.sum() < 100:
            continue
        ok = dz[cand] < np.maximum(0.02, 0.02 * zz[cand])
        inl += int(ok.sum()); tot += int(cand.sum()); rel_all.append(dz[cand] / zz[cand]); per_pair.append(float(ok.mean()))
    rel = np.concatenate(rel_all) if rel_all else np.array([np.nan])
    return {"pairs": len(per_pair), "inlier_2cm_2pct": inl / max(tot, 1), "median_abs_rel": float(np.median(rel)),
            "p90_abs_rel": float(np.percentile(rel, 90)) if rel_all else None,
            "pair_inlier_p10": float(np.percentile(per_pair, 10)) if per_pair else None,
            "pair_inlier_median": float(np.median(per_pair)) if per_pair else None}


def disparity_offset_fn(fx, B, delta_px):
    """Depth correction for a constant disparity bias: z' = fx B / (fx B / z + delta)."""
    def f(z):
        out = np.zeros_like(z); m = z > 0
        out[m] = fx * B / (fx * B / z[m] + delta_px)
        return out
    return f


def traj_smoothness(stamps_ns, T) -> dict:
    t = np.asarray(stamps_ns) / 1e9; p = T[:, :3, 3]; dt = np.diff(t)
    st = np.linalg.norm(np.diff(p, axis=0), axis=1); v = st / np.maximum(dt, 1e-6)
    acc = np.linalg.norm(np.diff(np.diff(p, axis=0) / dt[:, None], axis=0), axis=1) / np.maximum(0.5 * (dt[1:] + dt[:-1]), 1e-6)
    k = 5
    pm = np.stack([np.convolve(p[:, i], np.ones(k) / k, mode="valid") for i in range(3)], 1)
    dev = np.linalg.norm(p[k // 2: len(p) - k // 2] - pm, axis=1)
    rot = np.array([np.degrees(se3.rot_angle(T[i, :3, :3].T @ T[i + 1, :3, :3])) for i in range(len(T) - 1)])
    return {"path_m": float(st.sum()), "max_step_m": float(st.max()), "speed_p99": float(np.percentile(v, 99)), "speed_max": float(v.max()),
            "jumps_gt_2mps": int((v > 2.0).sum()), "accel_p99": float(np.percentile(acc, 99)), "accel_max": float(acc.max()),
            "roughness_p50_mm": float(np.median(dev) * 1e3), "roughness_p99_mm": float(np.percentile(dev, 99) * 1e3),
            "rot_step_max_deg": float(rot.max()), "start_end_m": float(np.linalg.norm(p[-1] - p[0]))}


def revisit_consistency(ex: Extracted, traj_csv, early=(0.0, 0.3), late=(0.7, 1.0), voxel=0.02, zmax=3.0, stride=2, overlap=0.15) -> dict:
    """Repeated-wall / drift check at map level: point clouds from the EARLY and the LATE part of the session (same place
    revisited on a loop) are compared in their overlap (points with a counterpart within `overlap`).  Any loop drift shows
    up as a systematic offset between the two sub-maps (double walls).  Depth noise is the same for every route."""
    import open3d as o3d
    from ..slam import pipeline as sp
    ts, T = sp.read_trajectory_csv(traj_csv)
    di = ex.index("depth"); cam = rectified_model(ex.cams["depth_info"])
    T_rd = ex.tf.lookup(ex.cams["rgb_info"].frame_id, ex.cams["depth_info"].frame_id)
    m = (di["stamp_ns"] >= ts[0]) & (di["stamp_ns"] <= ts[-1]); ids = np.nonzero(m)[0]
    Tw, *_ = se3.interpolate_poses(ts.astype(float), T, di["stamp_ns"][ids].astype(float)); Tw = Tw @ T_rd
    n = len(ids); out = []
    for lo, hi in (early, late):
        pts = []
        for k in range(int(lo * n), int(hi * n), stride):
            z = ex.read(di["file"][ids[k]]).astype(np.float32) / 1000.0
            v, u = np.nonzero((z > 0.3) & (z < zmax)); v, u = v[::3], u[::3]; zz = z[v, u]
            X = np.stack([(u - cam.cx) * zz / cam.fx, (v - cam.cy) * zz / cam.fy, zz], 1)
            pts.append(X @ Tw[k][:3, :3].T + Tw[k][:3, 3])
        pc = o3d.geometry.PointCloud(); pc.points = o3d.utility.Vector3dVector(np.concatenate(pts))
        out.append(pc.voxel_down_sample(voxel))
    d1 = np.asarray(out[0].compute_point_cloud_distance(out[1])); d2 = np.asarray(out[1].compute_point_cloud_distance(out[0]))
    d = np.r_[d1, d2]; ov = d < overlap
    if ov.sum() < 100:
        return {"overlap_fraction": float(ov.mean())}
    return {"overlap_fraction": float(ov.mean()), "median_mm": float(np.median(d[ov]) * 1e3), "p90_mm": float(np.percentile(d[ov], 90) * 1e3),
            "within_1cm": float((d[ov] < 0.01).mean()), "within_2cm": float((d[ov] < 0.02).mean())}
