"""P1.3 depth-driven RGB-D fusion for the real Insight 9 stream (depth 13 Hz irregular, RGB 30 Hz, not pixel aligned).

Geometry comes from every depth frame in the DEPTH camera frame at the depth stamp (pose interpolated from the trajectory);
colour is attached from the nearest RGB frame (<= max_rgb_dt) via calibration + z-buffer visibility (RGB is never assumed
aligned with Depth). Output: coloured point cloud (map.ply / map.pcd) and a TSDF mesh.
"""
from __future__ import annotations

import csv
import json
import time
from dataclasses import dataclass, asdict
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d

from .. import se3
from ..calib import rectified_model
from ..extract import Extracted
from ..recon import fusion as F
from ..slam import pipeline as sp, vio, vo


@dataclass
class FuseConfig:
    voxel: float = 0.02
    sdf_trunc: float = 0.08
    depth_min: float = 0.3
    depth_max: float = 5.0
    pixel_stride: int = 2
    max_rgb_dt_ms: float = 20.0
    rgb_scale: float = 0.5            # RGB resolution used for colour sampling / visibility
    flying_px_rel: float = 0.04       # drop depth pixels whose 3x3 neighbourhood spans > this fraction of z (edges / flying pixels)
    stride: int = 1                   # every Nth depth frame
    tsdf_backend: str = "tensor-cuda"
    mesh: bool = True
    min_weight: float = 2.0
    stat_outlier: bool = True


def clean_depth(z, cfg: FuseConfig):
    z = z.copy()
    z[(z < cfg.depth_min) | (z > cfg.depth_max)] = 0
    valid = z > 0
    zz = np.where(valid, z, np.float32(np.nan)).astype(np.float32)
    k = np.ones((3, 3), np.uint8)
    big = np.where(valid, z, np.float32(0))
    small = np.where(valid, z, np.float32(1e6))
    span = cv2.dilate(big, k) - cv2.erode(small, k)
    bad = span > cfg.flying_px_rel * z
    z[bad] = 0
    return z


def detect_vio_jumps(v, max_step_m=0.04, max_dt_s=0.03):
    """Indices i where |p[i+1]-p[i]| > max_step_m within a normal sample interval (speed > ~4 m/s: not hand motion)."""
    p = v["T"][:, :3, 3]; dt = np.diff(v["stamp_ns"]) / 1e9
    st = np.linalg.norm(np.diff(p, axis=0), axis=1)
    return np.nonzero((st > max_step_m) & (dt < max_dt_s))[0]


def remove_vio_jumps(v, jumps):
    """Make the VIO position continuous: the excess step at each jump (step minus the median of the neighbouring steps) is
    subtracted from every later sample.  Orientation is left untouched.  This assumes the pre-jump pose is the reference."""
    out = dict(v); T = v["T"].copy(); p = T[:, :3, 3]
    steps = np.diff(p, axis=0)
    shift = np.zeros(3); info = []
    for j in jumps:
        nb = np.r_[steps[max(j - 5, 0):j], steps[j + 1:j + 6]]
        expect = np.median(nb, axis=0) if len(nb) else np.zeros(3)
        excess = steps[j] - expect
        info.append({"index": int(j), "stamp_ns": int(v["stamp_ns"][j]), "excess_m": excess.tolist(), "excess_norm_m": float(np.linalg.norm(excess))})
        T[j + 1:, :3, 3] -= excess
    out["T"] = T
    return out, info


class _ExView:
    """Extracted proxy with a replaced vio_100hz / vio_image (for jump-corrected trajectories)."""
    def __init__(self, ex, repl):
        self._ex, self._repl = ex, repl
        self.tf, self.cams = ex.tf, ex.cams

    def vio(self, k):
        return self._repl.get(k, self._ex.vio(k))

    def __getattr__(self, n):
        return getattr(self._ex, n)


def vio_camera_trajectory(ex: Extracted, cam_frame: str, stamps, scale: float = 1.0, fix_jumps: bool = False):
    """T_world_cam from the VIO, optionally with the VIO translation scaled by `scale` about the world origin
    (the camera lever arm T_body_cam is NOT scaled). Returns (T (N,4,4), valid (N,), info)."""
    extra = {}
    if fix_jumps:
        v100 = ex.vio("vio_100hz")
        jumps = detect_vio_jumps(v100)
        v100c, jinfo = remove_vio_jumps(v100, jumps)
        # vio_image is dropped from pairing (its 30 Hz stamps rarely coincide with RGB/depth stamps; 100 Hz interpolation is used)
        ex = _ExView(ex, {"vio_100hz": v100c, "vio_image": None})
        extra["jumps_removed"] = jinfo
    T_ob, valid, src, dt, parent, child = vio.body_poses(ex, stamps)
    T_bc = ex.tf.lookup(child, cam_frame)
    T = T_ob.copy()
    T[:, :3, 3] *= scale
    return T @ T_bc, valid, {"parent": parent, "child": child, "src": {s: src.count(s) for s in set(src)}, "scale": scale, **extra}


def split_half_distance(a, b, voxel) -> dict:
    """Cloud-to-cloud nearest-neighbour distance between the even-frame and odd-frame sub-maps, restricted to points that have
    a counterpart within 15 cm (overlap).  Sensor noise is the same for every route, so differences come from pose
    consistency (ghosting / drift / jitter).  Not an accuracy figure."""
    if len(a.points) < 1000 or len(b.points) < 1000:
        return {}
    d1 = np.asarray(a.compute_point_cloud_distance(b)); d2 = np.asarray(b.compute_point_cloud_distance(a))
    d = np.concatenate([d1, d2]); ov = d < 0.15
    return {"overlap_fraction": float(ov.mean()), "median_m": float(np.median(d[ov])), "p90_m": float(np.percentile(d[ov], 90)),
            "p99_m": float(np.percentile(d[ov], 99)), "mean_m": float(d[ov].mean()), "within_2cm": float((d[ov] < 0.02).mean())}


def write_traj(path, stamps, T, valid=None):
    sp.trajectory_to_csv(path, stamps, T, valid)


def write_tum(path, csv_path):
    a = np.loadtxt(csv_path, delimiter=",", skiprows=1, ndmin=2)
    with open(path, "w") as f:
        for r in a:
            f.write(f"{r[0]/1e9:.9f} {r[1]:.6f} {r[2]:.6f} {r[3]:.6f} {r[4]:.7f} {r[5]:.7f} {r[6]:.7f} {r[7]:.7f}\n")


class Frames:
    def __init__(self, ex: Extracted, traj_csv, cfg: FuseConfig):
        self.ex, self.cfg = ex, cfg
        self.ts, self.T = sp.read_trajectory_csv(traj_csv)
        self.di, self.ri = ex.index("depth"), ex.index("rgb")
        self.cam_d = rectified_model(ex.cams["depth_info"])
        c = rectified_model(ex.cams["rgb_info"])
        self.cam_c = c.scaled(int(round(c.width * cfg.rgb_scale)), int(round(c.height * cfg.rgb_scale)))
        self.rgb_frame = ex.cams["rgb_info"].frame_id
        self.T_rd = ex.tf.lookup(self.rgb_frame, ex.cams["depth_info"].frame_id)     # depth pts -> rgb frame
        self.items = []
        lo, hi = self.ts[0], self.ts[-1]
        self.skipped_traj = 0
        for k in range(0, len(self.di["stamp_ns"]), cfg.stride):
            t = int(self.di["stamp_ns"][k])
            if not (lo <= t <= hi):
                self.skipped_traj += 1
                continue
            j = int(np.argmin(np.abs(self.ri["stamp_ns"] - t)))
            dt = abs(int(self.ri["stamp_ns"][j]) - t) / 1e6
            self.items.append((k, j if dt <= cfg.max_rgb_dt_ms else None, t))

    def pose(self, t):
        T, *_ = se3.interpolate_poses(self.ts.astype(np.float64), self.T, np.array([t], np.float64))
        return T[0]

    def colour(self, n, z, P_w):
        k, j, t = self.items[n]
        if j is None:
            return None
        img = self.ex.read(self.ri["file"][j])
        img = cv2.resize(img, (self.cam_c.width, self.cam_c.height), interpolation=cv2.INTER_AREA)
        tr = int(self.ri["stamp_ns"][j])
        T_wc = self.pose(tr)
        regd = vo.register_depth_to_rgb(z, self.cam_d, self.cam_c, self.T_rd)
        # visibility test uses the registered depth expressed at the depth stamp pose; compare in the RGB frame at the RGB stamp
        col, w = F.sample_colors(P_w, T_wc, self.cam_c, img, regd, None, tol=0.06)
        return col, w


def fuse(ex: Extracted, traj_csv, out_dir, cfg: FuseConfig | None = None, log=print) -> dict:
    cfg = cfg or FuseConfig()
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    fr = Frames(ex, traj_csv, cfg)
    rep = {"config": asdict(cfg), "trajectory": str(traj_csv), "depth_frames_used": len(fr.items),
           "depth_frames_outside_traj": fr.skipped_traj,
           "rgb_paired": int(sum(1 for i in fr.items if i[1] is not None))}
    gpu0 = F.gpu_mem_used_mib()
    t_all = time.time(); tm = {"tsdf_s": 0.0, "points_s": 0.0, "color_s": 0.0}
    rc = F.ReconConfig(voxel=cfg.voxel, sdf_trunc=cfg.sdf_trunc, depth_max=cfg.depth_max, depth_min=cfg.depth_min,
                       backend=cfg.tsdf_backend, min_weight=cfg.min_weight)
    vol = F.TSDF(rc, fr.cam_d) if cfg.mesh else None
    acc = o3d.geometry.PointCloud()
    halves = [o3d.geometry.PointCloud(), o3d.geometry.PointCloud()]    # even/odd depth frames, for the split-half consistency metric
    n_pts_raw = 0
    gpu_peak = gpu0 or 0
    for n in range(len(fr.items)):
        k, j, t = fr.items[n]
        z = clean_depth(ex.read(fr.di["file"][k]).astype(np.float32) / 1000.0, cfg)
        T_wd = fr.pose(t) @ fr.T_rd
        t0 = time.time()
        if vol is not None:
            vol.integrate(z, T_wd)
        tm["tsdf_s"] += time.time() - t0
        t0 = time.time()
        P = F.backproject(z, fr.cam_d, cfg.pixel_stride)
        n_pts_raw += len(P)
        if len(P):
            Pw = P @ T_wd[:3, :3].T + T_wd[:3, 3]
            t1 = time.time()
            res = fr.colour(n, z, Pw) if j is not None else None
            tm["color_s"] += time.time() - t1
            if res is not None:
                col, w = res
                keep = w > 0
            else:
                col, keep = np.full((len(Pw), 3), 0.5), np.ones(len(Pw), bool)
            p = o3d.geometry.PointCloud(); p.points = o3d.utility.Vector3dVector(Pw[keep]); p.colors = o3d.utility.Vector3dVector(col[keep])
            pd = p.voxel_down_sample(cfg.voxel)
            acc += pd
            halves[n % 2] += pd
            if n % 15 == 14:
                acc = acc.voxel_down_sample(cfg.voxel)
                halves = [h.voxel_down_sample(cfg.voxel) for h in halves]
        tm["points_s"] += time.time() - t0
        if n % 40 == 0:
            g = F.gpu_mem_used_mib(); gpu_peak = max(gpu_peak, g or 0)
    halves = [h.voxel_down_sample(cfg.voxel) for h in halves]
    rep["split_half"] = split_half_distance(halves[0], halves[1], cfg.voxel)
    pcd = acc.voxel_down_sample(cfg.voxel)
    n_before = len(pcd.points)
    if cfg.stat_outlier:
        pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.5)
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=cfg.voxel * 3, max_nn=30))
    o3d.io.write_point_cloud(str(out / "map.ply"), pcd)
    o3d.io.write_point_cloud(str(out / "map.pcd"), pcd)
    rep["points"] = len(pcd.points); rep["points_before_outlier_filter"] = n_before; rep["raw_backprojected_points"] = n_pts_raw
    if vol is not None:
        t0 = time.time()
        mesh = F.clean_mesh(vol.mesh(), 200)
        tm["mesh_extract_s"] = time.time() - t0
        tree = o3d.geometry.KDTreeFlann(pcd)
        V = np.asarray(mesh.vertices); pc = np.asarray(pcd.colors)
        cols = np.full((len(V), 3), 0.5)
        for i in range(len(V)):
            _, idx, d2 = tree.search_knn_vector_3d(V[i], 1)
            if d2[0] < (3 * cfg.voxel) ** 2:
                cols[i] = pc[idx[0]]
        mesh.vertex_colors = o3d.utility.Vector3dVector(cols)
        mesh.compute_vertex_normals()
        o3d.io.write_triangle_mesh(str(out / "mesh.ply"), mesh)
        rep["mesh_vertices"], rep["mesh_triangles"] = len(mesh.vertices), len(mesh.triangles)
    g1 = F.gpu_mem_used_mib()
    bb = pcd.get_axis_aligned_bounding_box()
    rep.update({"timings_s": tm, "elapsed_s": time.time() - t_all, "peak_rss_mib": F.rss_mib(),
                "gpu_mem_used_mib": {"before": gpu0, "peak_sampled": gpu_peak, "after": g1},
                "map_extent_m": (bb.get_max_bound() - bb.get_min_bound()).tolist()})
    log(f"fuse: {rep['points']} pts in {rep['elapsed_s']:.1f}s")
    return rep
