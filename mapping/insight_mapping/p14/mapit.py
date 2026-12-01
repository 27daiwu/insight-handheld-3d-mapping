"""P1.4 E — one-click reconstruction of any capture Session.

    python -m insight_mapping.p14.mapit <raw_session_dir> --out <out_dir> [--voxel 0.01] [--route fused|vio|p13]
                                        [--work <cache_dir>] [--no-loops] [--baseline]

Pipeline (best configuration found in P1.4, see docs/P14_QUALITY_REPORT.md):
  1. ingest   : SHA256 + read-only SQLite3/MCAP read, empty/decode-failure accounting, calibration/time checks,
                extraction (cached in <work>, re-used when the raw SHA256SUMS digest is unchanged)
  2. trajectory: p14.traj — VIO (camera-stamped, jump-fixed) rotation + IR/depth visual translation + verified loop
                closures, robust (VIO glitch detection), loop closures cross-validated
  3. fusion   : p14.tsdf — CUDA TSDF with depth-adaptive weights / truncation, calibrated RGB colour
  4. outputs  : map.pcd  map.ply  mesh.ply  map.glb  trajectory.tum  mapping_report.json  viewer.html  figures/*.png
Raw data is never written.  Nothing here claims absolute accuracy (no ground truth in the sessions).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import resource
import shutil
import time
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d

from ..extract import Extracted
from ..p13 import fuse as p13fuse
from ..p13 import viz
from ..slam import pipeline as sp
from . import evalq, ingest, traj, viewer


def _digest(raw: Path) -> str:
    p = raw / "SHA256SUMS"
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else "no-sha256sums"


def auto_gpu_budget(reserve_mib=3500, cap_mib=14000, floor_mib=3000) -> int:
    """Voxel-data GPU budget from the currently free GPU memory (the process peak is ~2 GB above the budget)."""
    import subprocess
    try:
        free = int(subprocess.run(["nvidia-smi", "--query-gpu=memory.free", "--format=csv,noheader,nounits"], capture_output=True,
                                  text=True, timeout=20).stdout.split()[0])
    except Exception:
        return 6000
    return int(max(floor_mib, min(cap_mib, free - reserve_mib)))


def export_glb(mesh_ply: Path, glb: Path, max_triangles=2_000_000, voxel=0.01) -> dict:
    """mesh.ply (VIO world, z up) -> glTF binary (y up, +z towards viewer), vertex colours kept.  Large meshes are reduced by
    vertex clustering (2x, 3x, 4x voxel) to <= max_triangles so the GLB stays usable in web viewers; mesh.ply keeps full detail."""
    m = o3d.io.read_triangle_mesh(str(mesh_ply))
    n0 = len(m.triangles); cluster = None
    for f in (2, 3, 4, 6):
        if len(m.triangles) <= max_triangles:
            break
        cluster = voxel * f
        m = o3d.io.read_triangle_mesh(str(mesh_ply)).simplify_vertex_clustering(voxel_size=cluster, contraction=o3d.geometry.SimplificationContraction.Average)
    R = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)      # z-up -> y-up
    m.rotate(R, center=(0, 0, 0))
    m.compute_vertex_normals()
    ok = o3d.io.write_triangle_mesh(str(glb), m, write_vertex_colors=True)
    return {"ok": bool(ok), "bytes": glb.stat().st_size if glb.exists() else 0, "frame": "glTF y-up (VIO world z-up rotated -90 deg about x)",
            "triangles_mesh_ply": n0, "triangles_glb": len(m.triangles), "vertex_clustering_m": cluster}


def render_figures(map_ply: Path, traj_csv: Path, fig_dir: Path, title: str, n=1_200_000, extent=None):
    fig_dir.mkdir(parents=True, exist_ok=True)
    pc = o3d.io.read_point_cloud(str(map_ply)); P = np.asarray(pc.points); C = (np.asarray(pc.colors)[:, ::-1] * 255).astype(np.uint8)
    if len(P) > n:
        i = np.random.default_rng(0).choice(len(P), n, replace=False); P, C = P[i], C[i]
    ts, T = sp.read_trajectory_csv(traj_csv); xyz = T[:, :3, 3]
    lo, hi = np.percentile(P, 0.5, axis=0), np.percentile(P, 99.5, axis=0)
    k = np.all((P >= lo) & (P <= hi), 1); Pc, Cc = P[k], C[k]
    # top view without the ceiling (points above the 85th height percentile) so the floor plan is visible
    zc = np.percentile(Pc[:, 2], 85)
    kt = Pc[:, 2] < zc
    ext = extent or (lo[[0, 1]], hi[[0, 1]])
    top, pr = viz.render_ortho(Pc[kt], Cc[kt], axes=(0, 1), size=(1000, 1000), extent=ext, zaxis=2)
    viz.draw_traj(top, xyz, pr, axes=(0, 1)); viz.label(top, f"{title}: top view (ceiling cut), trajectory yellow")
    side, ps = viz.render_ortho(Pc, Cc, axes=(0, 2), size=(1000, 1000), extent=((lo[0], lo[2]), (hi[0], hi[2])), zaxis=1)
    viz.draw_traj(side, xyz, ps, axes=(0, 2)); viz.label(side, "side view (x,z)")
    i = len(T) // 3; Rm = T[i, :3, :3]; p = T[i, :3, 3]
    persp = viz.render_persp(Pc, Cc, p - 0.5 * Rm[:, 2], p + 1.5 * Rm[:, 2], size=(1000, 800), fov=80, splat=1)
    viz.label(persp, "inside view (camera pose @ 1/3)")
    cen = (lo + hi) / 2; d = hi - lo
    ov = viz.render_persp(Pc[kt], Cc[kt], cen + np.array([-d[0] * 0.8, -d[1] * 0.8, d[2] * 1.6 + 1.0]), cen, size=(1000, 800), fov=60, splat=1)
    viz.label(ov, "oblique overview (ceiling cut)")
    cv2.imwrite(str(fig_dir / "top_side.png"), np.hstack([top, side]))
    cv2.imwrite(str(fig_dir / "views.png"), np.hstack([persp, ov]))
    return {"top_side": str(fig_dir / "top_side.png"), "views": str(fig_dir / "views.png"), "extent": [list(map(float, e)) for e in ext]}


def run(raw_dir, out_dir, work_dir=None, voxel=0.01, route="fused", loops=True, baseline=False, eval_map=True, log=print) -> dict:
    from . import tsdf, geomq           # CUDA TSDF / metrics (P1.4-C)
    raw = Path(raw_dir).resolve(); out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    work = Path(work_dir or out / "cache"); work.mkdir(parents=True, exist_ok=True)
    t_all = time.time(); timings = {}
    rep = {"tool": "insight_mapping.p14.mapit", "session": str(raw), "session_id": raw.name, "route": route, "voxel_m": voxel}
    # 1. ingest (cached)
    t0 = time.time(); dig = _digest(raw); stamp = work / "ingest.digest"
    if (work / "ingest_report.json").exists() and stamp.exists() and stamp.read_text() == dig:
        ing = json.loads((work / "ingest_report.json").read_text())
        log("ingest: cache hit (SHA256SUMS digest unchanged); re-verifying SHA256")
        ing["sha256"] = ingest.sha256_check(raw)
    else:
        ing = ingest.ingest(raw, work, log=log); stamp.write_text(dig)
    timings["ingest_s"] = time.time() - t0
    if ing["verdict"]["level"] == "FAIL" or ing.get("sha256", {}).get("ok") is False:
        raise SystemExit(f"session rejected: {ing['verdict']}")
    rep["input"] = {"verdict": ing["verdict"], "sha256": ing.get("sha256"), "storage": ing["storage"], "sync": ing["sync"],
                    "calibration": {k: v for k, v in ing["calibration"].items() if k in ("stereo_baseline_m", "T_rgb_depth", "depth_info")},
                    "depth": ing["depth"], "topics": {k: {x: e.get(x) for x in ("count", "empty", "decode_fail", "size_mismatch", "stamp_rate_hz", "est_missing", "max_gap_ms")}
                                                      for k, e in ing["topics"].items()}, "raw_untouched": ing.get("raw_untouched")}
    ex = Extracted(work)
    st = ex.index("rgb")["stamp_ns"]; rgbf = ex.cams["rgb_info"].frame_id
    # 2. trajectory
    t0 = time.time(); tcsv = out / "trajectory.csv"
    if route == "fused":
        cfg = traj.TrajConfig(loops=loops)
        trep = traj.run(ex, work / "traj_fused", cfg, log=log)
        T, valid = traj.camera_trajectory(ex, work / "traj_fused", st, rgbf, cfg)
        rep["trajectory"] = {k: trep.get(k) for k in ("vio", "nodes", "rotation", "translation", "loop_fit", "loop_crossval", "elapsed_s")}
        rep["trajectory"]["config"] = asdict(cfg)
    elif route == "vio":
        T, valid, vinfo = traj.vio_at(ex, st, traj.TrajConfig()); T = T @ ex.tf.lookup(ex.cams["depth_info"].frame_id, rgbf)
        rep["trajectory"] = {"vio": vinfo}
    elif route == "p13":
        T, valid, info = p13fuse.vio_camera_trajectory(ex, rgbf, st, fix_jumps=True); rep["trajectory"] = {"p13": info}
    else:
        raise ValueError(route)
    sp.trajectory_to_csv(tcsv, st, T, valid); p13fuse.write_tum(out / "trajectory.tum", tcsv)
    ts_, T_ = sp.read_trajectory_csv(tcsv)
    rep["trajectory"]["smoothness_rgb_rate"] = evalq.traj_smoothness(ts_, T_)
    rep["trajectory"]["frame"] = "T_world_rgbcam (optical), VIO world (gravity aligned, z up); TUM: t tx ty tz qx qy qz qw"
    timings["trajectory_s"] = time.time() - t0
    # 3. fusion
    t0 = time.time()
    fcfg = tsdf.TSDFConfig(voxel=voxel, gpu_budget_mib=auto_gpu_budget())
    log(f"fusion: voxel {voxel * 1000:.0f} mm, GPU budget {fcfg.gpu_budget_mib} MiB (voxel is enlarged automatically if the map does not fit)")
    frep = tsdf.fuse_session(ex, tcsv, out, fcfg, log=log)
    rep["fusion"] = {k: v for k, v in frep.items() if not k.startswith("_")}
    timings["fusion_s"] = time.time() - t0
    # 4. exports
    t0 = time.time()
    rep["glb"] = export_glb(out / "mesh.ply", out / "map.glb", voxel=rep["fusion"].get("voxel_used", voxel))
    pc = o3d.io.read_point_cloud(str(out / "map.ply"))
    rep["viewer"] = viewer.write_viewer(out / "viewer.html", np.asarray(pc.points), np.asarray(pc.colors), T_[:, :3, 3],
                                        title=f"{raw.name} — P1.4 map", info=f"{len(pc.points):,} points, voxel {voxel * 1000:.0f} mm, route {route}")
    rep["figures"] = render_figures(out / "map.ply", tcsv, out / "figures", raw.name)
    timings["export_s"] = time.time() - t0
    if eval_map:
        t0 = time.time()
        rep["map_quality"] = geomq.evaluate_map(out / "map.ply", session=(ex, tcsv))
        timings["evaluation_s"] = time.time() - t0
    if baseline:
        from . import baseline as bl
        t0 = time.time(); b = bl.run(work, out=out / "p13_baseline", log=log)
        rep["p13_baseline"] = {"points": b["fusion"]["points"], "dir": str(out / "p13_baseline")}
        if eval_map:
            rep["p13_baseline"]["map_quality"] = geomq.evaluate_map(out / "p13_baseline" / "map.ply", session=(ex, out / "p13_baseline" / "trajectory.csv"))
        timings["baseline_s"] = time.time() - t0
    timings["total_s"] = time.time() - t_all
    rep["timings_s"] = timings
    rep["peak_rss_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    rep["outputs"] = {f: str(out / f) for f in ("map.pcd", "map.ply", "mesh.ply", "map.glb", "trajectory.tum", "mapping_report.json", "viewer.html")}
    rep["accuracy_note"] = ("No ground truth / measured reference exists in the session: all quality numbers are relative or self-consistency "
                            "figures; scale is metric only as far as VIO (IMU) and the depth calibration are.")
    (out / "mapping_report.json").write_text(json.dumps(rep, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
    log(f"mapit: done in {timings['total_s']:.0f}s -> {out}")
    return rep


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session"); ap.add_argument("--out", required=True); ap.add_argument("--work")
    ap.add_argument("--voxel", type=float, default=0.01); ap.add_argument("--route", default="fused", choices=["fused", "vio", "p13"])
    ap.add_argument("--no-loops", action="store_true"); ap.add_argument("--baseline", action="store_true", help="also run the frozen P1.3 baseline")
    ap.add_argument("--no-eval", action="store_true")
    a = ap.parse_args()
    run(a.session, a.out, a.work, a.voxel, a.route, not a.no_loops, a.baseline, not a.no_eval)


if __name__ == "__main__":
    main()
