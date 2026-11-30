"""One reconstruction route end-to-end: trajectory -> RGB-D fusion (map.pcd/ply, mesh) -> metrics.json.   (own process => clean RSS)
usage: python -m insight_mapping.p13.route <route> [--work work/p13] [--depth-max 3.0]
routes: vio_raw | vio_jumpfix | vio_jumpfix_icp | rtab:<rtabmap_run_dir_name>[:opt|odom]"""
from __future__ import annotations

import argparse
import json
import resource
import shutil
import time
from pathlib import Path

import numpy as np

from ..extract import Extracted
from . import fuse, metrics, refine


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("route"); ap.add_argument("--work", default="work/p13"); ap.add_argument("--depth-max", type=float, default=3.0)
    a = ap.parse_args()
    work = Path(a.work); out = work / "runs" / a.route.replace(":", "_"); out.mkdir(parents=True, exist_ok=True)
    ex = Extracted(work / "base")
    st = ex.index("rgb")["stamp_ns"]; fr = ex.cams["rgb_info"].frame_id
    t0 = time.time(); rep = {"route": a.route}
    traj = out / "trajectory.csv"
    if a.route == "vio_raw":
        T, valid, info = fuse.vio_camera_trajectory(ex, fr, st); fuse.write_traj(traj, st, T, valid); rep["trajectory_info"] = info
    elif a.route in ("vio_jumpfix", "vio_jumpfix_icp") or a.route.startswith("vio_jumpfix_s"):
        scale = float(a.route.split("_s")[-1]) if a.route.startswith("vio_jumpfix_s") else 1.0
        T, valid, info = fuse.vio_camera_trajectory(ex, fr, st, fix_jumps=True, scale=scale)
        tmp = out / "trajectory_vio_jumpfix.csv"; fuse.write_traj(tmp, st, T, valid); rep["trajectory_info"] = info
        if a.route == "vio_jumpfix_icp":
            rep["icp_refine"] = refine.refine(ex, tmp, traj)
        else:
            shutil.copy(tmp, traj)
    elif a.route.startswith("rtab:"):
        _, name, *kind = a.route.split(":")
        kind = kind[0] if kind else "opt"
        rd = work / "rtab" / name
        shutil.copy(rd / f"trajectory_{kind}.csv", traj)
        r = json.loads((rd / "rtabmap_report.json").read_text())
        rep["rtabmap"] = {"config": {k: r["config"][k] for k in ("odom", "sensor", "rgb_scale", "optimizer")}, "frames_fed": r["frames_fed"],
                          "keyframes": r["keyframes"], "db": r["db"], "elapsed_s": r["elapsed_s"], "feed_wall_s": r["feed"]["wall_s"],
                          "peak_rss_children_mib": r["peak_rss_children_mib"], "own_odometry": r.get("own_odometry"),
                          "max_keyframe_correction_m": r["max_keyframe_correction_m"], "db_file": str(rd / "rtabmap.db"),
                          "db_mib": (rd / "rtabmap.db").stat().st_size / 2**20}
        rep["trajectory_info"] = {"kind": kind}
    else:
        raise SystemExit("unknown route")
    rep["trajectory_stage_s"] = time.time() - t0
    fuse.write_tum(out / "trajectory.tum", traj)
    rep["fusion"] = fuse.fuse(ex, traj, out, fuse.FuseConfig(depth_max=a.depth_max))
    ref = work / "base" / "ref_vio_trajectory.csv"
    pairs = metrics.select_pairs(ex, ref)
    rep["metrics"] = {"trajectory": metrics.traj_continuity(traj),
                      "depth_reprojection_consistency": metrics.depth_consistency(ex, traj, pairs=pairs),
                      "plane_thickness": metrics.plane_thickness(out / "map.ply"),
                      "agreement_with_vio_raw_rigid_rmse_m": metrics.traj_agreement(ref, traj)}
    rep["total_wall_s"] = time.time() - t0
    rep["peak_rss_mib_this_process"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    (out / "route_report.json").write_text(json.dumps(rep, indent=1, default=float))
    m = rep["metrics"]
    print(f"{a.route}: pts {rep['fusion']['points']} fuse {rep['fusion']['elapsed_s']:.0f}s cons {m['depth_reprojection_consistency']['inlier_fraction_3cm_3pct']:.4f} "
          f"fwhm {m['plane_thickness'].get('weighted_fwhm_m')} path {m['trajectory']['path_length_m']:.2f}")


if __name__ == "__main__":
    main()
