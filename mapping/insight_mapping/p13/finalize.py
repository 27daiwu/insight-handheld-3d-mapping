"""Collect P1.3 deliverables: final/ (map.pcd/ply, trajectory.tum, mapping_report.json, RTAB-Map DBs), figures, comparison table."""
from __future__ import annotations

import json
import shutil
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d

from ..slam import pipeline as sp
from . import viz

ROUTES = [("vio_raw", "VIO raw + RGB-D"), ("vio_jumpfix", "VIO (jump-fixed) + RGB-D  [PRIMARY]"), ("vio_jumpfix_icp", "VIO + depth-ICP refine (negative)"),
          ("rtab_vio_rgbd_opt", "RTAB-Map ext. VIO (RGB+D)"), ("rtab_vio_left_opt", "RTAB-Map ext. VIO (IR+D)"),
          ("rtab_odom_rgbd_opt", "RTAB-Map own RGB-D odom (RGB+D)"), ("rtab_odom_left_opt", "RTAB-Map own RGB-D odom (IR+D)"),
          ("rtab_odom_left_f2f_opt", "RTAB-Map own odom F2F (IR+D)")]


def load_cloud(p, n=900_000, seed=0):
    pc = o3d.io.read_point_cloud(str(p)); P = np.asarray(pc.points); C = (np.asarray(pc.colors)[:, ::-1] * 255).astype(np.uint8)
    if len(P) > n:
        i = np.random.default_rng(seed).choice(len(P), n, replace=False); P, C = P[i], C[i]
    return P, C


def screenshots(run: Path, fig: Path, title: str, ref_extent=None):
    P, C = load_cloud(run / "map.ply")
    ts, T = sp.read_trajectory_csv(run / "trajectory.csv")
    xyz = T[:, :3, 3]
    # crop to the dense core for display: 1..99 percentile box (a few far flyers would shrink everything)
    lo, hi = np.percentile(P, 0.5, axis=0), np.percentile(P, 99.5, axis=0)
    k = np.all((P >= lo) & (P <= hi), 1); Pc, Cc = P[k], C[k]
    ext = ref_extent or (lo[[0, 1]], hi[[0, 1]])
    top, pr = viz.render_ortho(Pc, Cc, axes=(0, 1), size=(900, 900), extent=ext, zaxis=2)
    viz.draw_traj(top, xyz, pr, axes=(0, 1)); viz.label(top, f"{title}: top view (x,y), trajectory yellow")
    ext2 = ((lo[0], lo[2]), (hi[0], hi[2]))
    side, ps = viz.render_ortho(Pc, Cc, axes=(0, 2), size=(900, 900), extent=ext2, zaxis=1)
    viz.draw_traj(side, xyz, ps, axes=(0, 2)); viz.label(side, "side view (x,z)")
    # perspective from the camera pose at 1/3 of the run, backed off 0.4 m, and an oblique overview
    i = len(T) // 3; R = T[i, :3, :3]; p = T[i, :3, 3]
    eye = p - 0.4 * R[:, 2]; tgt = p + 1.5 * R[:, 2]
    persp = viz.render_persp(Pc, Cc, eye, tgt, size=(900, 900), fov=85, splat=1); viz.label(persp, "inside view (camera pose @ 1/3, z up)")
    cen = (lo + hi) / 2
    ov = viz.render_persp(Pc, Cc, cen + np.array([-(hi - lo)[0] * 0.9, -(hi - lo)[1] * 0.9, (hi - lo)[2] * 0.9]), cen, size=(900, 900), fov=60, splat=1)
    viz.label(ov, "oblique overview")
    fig.mkdir(parents=True, exist_ok=True)
    name = run.name
    cv2.imwrite(str(fig / f"{name}_top_side.png"), np.hstack([top, side]))
    cv2.imwrite(str(fig / f"{name}_views.png"), np.hstack([persp, ov]))
    return ext


def trajectory_figure(runs: Path, fig: Path):
    f, ax = plt.subplots(2, 3, figsize=(18, 9))
    for key, lab in ROUTES:
        p = runs / key / "trajectory.csv"
        if not p.exists():
            continue
        ts, T = sp.read_trajectory_csv(p); t = (ts - ts[0]) / 1e9; xyz = T[:, :3, 3]
        ax[0, 0].plot(xyz[:, 0], xyz[:, 1], label=lab, lw=1.2)
        ax[0, 1].plot(t, xyz[:, 2], lw=1)
        sp_ = np.linalg.norm(np.diff(xyz, axis=0), axis=1) / np.maximum(np.diff(t), 1e-3)
        ax[0, 2].plot(t[1:], sp_, lw=0.8)
        ang = np.array([np.degrees(np.linalg.norm(__import__("scipy.spatial.transform", fromlist=["Rotation"]).Rotation.from_matrix(np.linalg.inv(T[i, :3, :3]) @ T[i + 1, :3, :3]).as_rotvec())) for i in range(len(T) - 1)])
        ax[1, 0].plot(t[1:], ang / np.maximum(np.diff(t), 1e-3), lw=0.8)
        ax[1, 1].plot(t, xyz[:, 0], lw=1)
    ax[0, 0].set_title("trajectory x-y (VIO world, z up)"); ax[0, 0].axis("equal"); ax[0, 0].legend(fontsize=7)
    ax[0, 1].set_title("height z [m]"); ax[0, 2].set_title("speed [m/s] (log)"); ax[0, 2].set_yscale("log")
    ax[1, 0].set_title("angular rate [deg/s]"); ax[1, 1].set_title("x [m]")
    ax[1, 2].axis("off")
    for a in ax.ravel()[1:5]:
        a.set_xlabel("t [s]")
    f.tight_layout(); fig.mkdir(parents=True, exist_ok=True); f.savefig(fig / "trajectories_compare.png", dpi=110); plt.close(f)


def table(runs: Path):
    rows = []
    for key, lab in ROUTES:
        p = runs / key / "route_report.json"
        if not p.exists():
            continue
        r = json.loads(p.read_text()); m = r["metrics"]; fu = r["fusion"]; sh = fu.get("split_half", {})
        rt = r.get("rtabmap")
        rows.append({"route": key, "label": lab,
                     "trajectory_stage_s": r["trajectory_stage_s"] if not rt else rt["elapsed_s"],
                     "fusion_s": fu["elapsed_s"], "peak_rss_fusion_mib": fu["peak_rss_mib"],
                     "peak_rss_rtabmap_mib": rt["peak_rss_children_mib"] if rt else None,
                     "gpu_mem_peak_mib": fu["gpu_mem_used_mib"]["peak_sampled"], "points": fu["points"],
                     "mesh_triangles": fu.get("mesh_triangles"),
                     "path_length_m": m["trajectory"]["path_length_m"], "max_step_m": m["trajectory"]["max_step_m"],
                     "speed_jumps_gt_3mps": m["trajectory"]["jumps_speed_gt_3mps"], "accel_p99": m["trajectory"]["accel_mps2"]["p99"],
                     "roughness_p99_m": m["trajectory"]["local_roughness_m"]["p99"], "frames": m["trajectory"]["frames"],
                     "ghost_split_half_median_m": sh.get("median_m"), "ghost_split_half_p90_m": sh.get("p90_m"), "split_half_within_2cm": sh.get("within_2cm"),
                     "depth_reproj_inlier": m["depth_reprojection_consistency"]["inlier_fraction_3cm_3pct"],
                     "depth_reproj_median_rel": m["depth_reprojection_consistency"]["median_abs_rel_err"],
                     "plane_fwhm_m": m["plane_thickness"].get("weighted_fwhm_m"), "plane_within_2cm": m["plane_thickness"].get("weighted_frac_within_2cm"),
                     "loop_closures": rt["db"]["loop_closures"] if rt else None, "rtabmap_keyframes": rt["keyframes"] if rt else None,
                     "rigid_rmse_vs_vio_raw_m": m["agreement_with_vio_raw_rigid_rmse_m"].get("rigid", {}).get("rmse_m"),
                     "path_ratio_vs_vio_raw": m["agreement_with_vio_raw_rigid_rmse_m"].get("path_length_ratio_b_over_a")})
    return rows


def comparison_figure(rows, fig):
    f, ax = plt.subplots(2, 3, figsize=(18, 8))
    labs = [r["route"].replace("rtab_", "R:").replace("_opt", "") for r in rows]
    def bar(a, key, title, scale=1.0):
        a.bar(range(len(rows)), [(r[key] or 0) * scale for r in rows], color=["tab:green" if r["route"] == "vio_jumpfix" else "tab:blue" for r in rows])
        a.set_xticks(range(len(rows))); a.set_xticklabels(labs, rotation=60, ha="right", fontsize=8); a.set_title(title)
    bar(ax[0, 0], "ghost_split_half_median_m", "split-half map distance, median [cm]  (lower = less ghosting)", 100)
    bar(ax[0, 1], "split_half_within_2cm", "split-half within 2 cm  (higher better)")
    bar(ax[0, 2], "depth_reproj_inlier", "depth reprojection inliers 3cm/3% (higher better)")
    bar(ax[1, 0], "path_length_m", "path length [m]  (jitter inflates it)")
    bar(ax[1, 1], "accel_p99", "trajectory accel p99 [m/s^2] (continuity)")
    bar(ax[1, 2], "trajectory_stage_s", "trajectory stage wall time [s]")
    f.tight_layout(); f.savefig(fig / "route_comparison.png", dpi=110); plt.close(f)


def plotly_html(run: Path, out: Path, n=350_000):
    import plotly.graph_objects as go
    P, C = load_cloud(run / "map.ply", n)
    ts, T = sp.read_trajectory_csv(run / "trajectory.csv"); xyz = T[:, :3, 3]
    col = [f"rgb({r},{g},{b})" for b, g, r in C]
    fig = go.Figure([go.Scatter3d(x=P[:, 0], y=P[:, 1], z=P[:, 2], mode="markers", marker=dict(size=1.2, color=col), name="map"),
                     go.Scatter3d(x=xyz[:, 0], y=xyz[:, 1], z=xyz[:, 2], mode="lines", line=dict(color="yellow", width=5), name="trajectory")])
    fig.update_layout(scene=dict(aspectmode="data", bgcolor="rgb(24,24,24)"), title=f"{run.name}: map + trajectory (VIO world, z up)")
    fig.write_html(str(out), include_plotlyjs="cdn")


def build_final(work: Path, raw_dir: str, primary="vio_jumpfix", db_vio="vio_rgbd", db_own="odom_left"):
    """Assemble final/: primary route files + RTAB-Map databases + mapping_report.json."""
    fin = work / "final"; fin.mkdir(exist_ok=True)
    run = work / "runs" / primary
    for f in ("map.pcd", "map.ply", "mesh.ply", "trajectory.tum", "trajectory.csv"):
        shutil.copy(run / f, fin / f)
    for src, dst in ((db_vio, "rtabmap_vio_external_vio.db"), (db_own, "rtabmap_own_rgbd_odometry.db")):
        shutil.copy(work / "rtab" / src / "rtabmap.db", fin / dst)
    if (work / "base" / "figs" / "registration_check.png").exists():
        shutil.copy(work / "base" / "figs" / "registration_check.png", fin / "figures" / "registration_check.png")
    rows = json.loads((fin / "route_table.json").read_text())
    L = lambda p: json.loads((work / "base" / p).read_text())
    raw = Path(raw_dir)
    cm = json.loads((raw / "manifest.json").read_text())
    q = json.loads((raw / "quality_report.json").read_text())
    pr = json.loads((run / "route_report.json").read_text())
    rep = {
        "task": "P1.3 first 3D reconstruction from real Insight 9 data", "dataset": str(raw), "session_id": cm["session_id"],
        "dataset_status": {"capture_quality": q.get("findings") and "warn", "sha256_verified_before_use": True, "raw_data_modified": False,
                           "duration_s": cm["time"]["duration_s"], "firmware": cm["camera"]["firmware"], "profile_verified": cm["camera"]["profile_verified"]},
        "primary_result": {"route": primary, "description": "Insight VIO (100 Hz interpolation, 2 position jumps removed) + depth-driven RGB-D point-cloud/TSDF fusion",
                           "files": {f: str(fin / f) for f in ("map.pcd", "map.ply", "mesh.ply", "trajectory.tum", "trajectory.csv")},
                           "rtabmap_databases": {"external_vio_rgbd": str(fin / "rtabmap_vio_external_vio.db"), "own_rgbd_odometry_left_ir_depth": str(fin / "rtabmap_own_rgbd_odometry.db")},
                           "points": pr["fusion"]["points"], "mesh_triangles": pr["fusion"].get("mesh_triangles"), "map_extent_m": pr["fusion"]["map_extent_m"],
                           "fusion_config": pr["fusion"]["config"], "frame": "VIO world (gravity-aligned, z up, origin at VIO start); trajectory = T_world_rgbcam optical frame",
                           "scale": "metric ONLY under the assumption that VIO/depth are metric; no external scale reference -> absolute accuracy NOT claimed"},
        "input_checks": {"frames_and_registration": L("frames_report.json"), "scale_evidence": L("scale_evidence.json"),
                         "vio_scale_scan_depth_consistency": L("scale_scan.json"), "handeye_timing_selfcalibration": L("handeye_opt.json")},
        "routes": rows,
        "route_reports": {k: str(work / "runs" / k / "route_report.json") for k, _ in ROUTES},
        "figures": sorted(str(p) for p in (fin / "figures").glob("*.png")),
        "interactive_html": str(fin / "map_trajectory_vio_jumpfix.html"),
    }
    (fin / "mapping_report.json").write_text(json.dumps(rep, indent=1, default=float))
    return rep
