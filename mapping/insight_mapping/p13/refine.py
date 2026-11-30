"""Depth frame-to-model ICP refinement on top of an initial trajectory (Insight VIO).

Each depth frame (13 Hz) is registered point-to-plane against a local model built from the previously accepted frames; the
VIO (+ accumulated correction) is the initial guess and the safety net: a result is accepted only if it overlaps well and stays
within a few cm / degrees of the guess.  The world correction C(t) = T_icp T_init^-1 is interpolated (slerp/lerp) to every
trajectory sample, so the output keeps the VIO's 30 Hz continuity.  No IMU / loop closure is used here.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, asdict

import numpy as np
import open3d as o3d

from .. import se3
from ..extract import Extracted
from ..recon import fusion as F
from ..slam import pipeline as sp
from .fuse import FuseConfig, Frames, clean_depth


@dataclass
class RefineConfig:
    depth_max: float = 3.0
    pixel_stride: int = 3
    model_frames: int = 10
    model_voxel: float = 0.03
    max_corr: float = 0.10
    icp_iters: int = 30
    min_fitness: float = 0.45
    max_dtrans: float = 0.12         # accepted correction relative to the (VIO + accumulated) guess, per frame
    max_drot_deg: float = 6.0
    min_frames_in_model: int = 2


def refine(ex: Extracted, traj_csv, out_csv, cfg: RefineConfig | None = None, log=print) -> dict:
    cfg = cfg or RefineConfig()
    fcfg = FuseConfig(depth_max=cfg.depth_max, pixel_stride=cfg.pixel_stride)
    fr = Frames(ex, traj_csv, fcfg)
    t0 = time.time()
    N = len(fr.items)
    T_init = np.stack([fr.pose(it[2]) @ fr.T_rd for it in fr.items])         # depth camera pose from the VIO
    T_ref = T_init.copy()
    C = np.eye(4)
    window = []                       # (points world, normals)
    acc = []
    stats = {"accepted": 0, "rejected_no_model": 0, "rejected_low_fitness": 0, "rejected_large": 0, "no_points": 0}
    corr_trans, corr_rot, fit = [], [], []
    ok = np.zeros(N, bool)
    for n in range(N):
        k, j, t = fr.items[n]
        z = clean_depth(ex.read(fr.di["file"][k]).astype(np.float32) / 1000.0, fcfg)
        P = F.backproject(z, fr.cam_d, cfg.pixel_stride)
        if len(P) < 500:
            stats["no_points"] += 1
            T_ref[n] = C @ T_init[n]
            acc.append(None)
            continue
        src = o3d.geometry.PointCloud(); src.points = o3d.utility.Vector3dVector(P)
        guess = C @ T_init[n]
        res_T = guess
        if len(window) >= cfg.min_frames_in_model:
            model = o3d.geometry.PointCloud()
            for w in window:
                model += w
            model = model.voxel_down_sample(cfg.model_voxel)
            model.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=cfg.model_voxel * 3, max_nn=30))
            r = o3d.pipelines.registration.registration_icp(
                src, model, cfg.max_corr, guess, o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=cfg.icp_iters))
            d = se3.inv(guess) @ r.transformation
            dt, dr = np.linalg.norm(d[:3, 3]), np.degrees(se3.rot_angle(d[:3, :3]))
            if r.fitness < cfg.min_fitness:
                stats["rejected_low_fitness"] += 1
            elif dt > cfg.max_dtrans or dr > cfg.max_drot_deg:
                stats["rejected_large"] += 1
            else:
                res_T = r.transformation
                C = res_T @ se3.inv(T_init[n])
                stats["accepted"] += 1; ok[n] = True
                corr_trans.append(dt); corr_rot.append(dr); fit.append(r.fitness)
        else:
            stats["rejected_no_model"] += 1
        T_ref[n] = res_T
        w = o3d.geometry.PointCloud(); w.points = o3d.utility.Vector3dVector(P @ res_T[:3, :3].T + res_T[:3, 3])
        window.append(w.voxel_down_sample(cfg.model_voxel))
        window = window[-cfg.model_frames:]
    # world corrections at depth stamps -> interpolate to every trajectory sample
    Cn = T_ref @ se3.inv(T_init)
    ds = np.array([it[2] for it in fr.items], np.float64)
    ts, T = sp.read_trajectory_csv(traj_csv)
    q = np.clip(ts.astype(np.float64), ds[0], ds[-1])
    Ci, *_ = se3.interpolate_poses(ds, Cn, q)
    T_out = Ci @ T
    sp.trajectory_to_csv(out_csv, ts, T_out)
    rep = {"config": asdict(cfg), "depth_frames": N, **stats, "elapsed_s": time.time() - t0,
           "correction_trans_m": {"median": float(np.median(corr_trans)) if corr_trans else None, "p95": float(np.percentile(corr_trans, 95)) if corr_trans else None},
           "correction_rot_deg": {"median": float(np.median(corr_rot)) if corr_rot else None, "p95": float(np.percentile(corr_rot, 95)) if corr_rot else None},
           "icp_fitness_median": float(np.median(fit)) if fit else None}
    log(f"refine: {stats} in {rep['elapsed_s']:.1f}s")
    return rep
