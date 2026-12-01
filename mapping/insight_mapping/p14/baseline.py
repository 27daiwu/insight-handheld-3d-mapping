"""P1.4 A — frozen P1.3 baseline (b083b94 algorithm, unchanged code paths) on any ingested session.

route = P1.3 `vio_jumpfix`: VIO (100 Hz interp., jump removal) -> p13.fuse (2 cm TSDF/voxel, 0.3–3 m, flying-pixel filter)
+ P1.3 metrics.   usage: python -m insight_mapping.p14.baseline <work_dir> [--route vio_jumpfix|vio_raw]
"""
from __future__ import annotations

import argparse
import json
import resource
import shutil
import time
from pathlib import Path

from ..extract import Extracted
from ..p13 import fuse, metrics


def ref_trajectory(work: Path, ex: Extracted) -> Path:
    ref = work / "ref_vio_trajectory.csv"
    if not ref.exists():
        st = ex.index("rgb")["stamp_ns"]; fr = ex.cams["rgb_info"].frame_id
        T, valid, _ = fuse.vio_camera_trajectory(ex, fr, st)
        fuse.write_traj(ref, st, T, valid)
    return ref


def run(work, route="vio_jumpfix", out=None, depth_max=3.0, log=print) -> dict:
    work = Path(work); ex = Extracted(work)
    out = Path(out or work / "runs" / f"p13_{route}"); out.mkdir(parents=True, exist_ok=True)
    st = ex.index("rgb")["stamp_ns"]; fr = ex.cams["rgb_info"].frame_id
    t0 = time.time(); rep = {"route": f"P1.3 {route} (frozen b083b94)"}
    T, valid, info = fuse.vio_camera_trajectory(ex, fr, st, fix_jumps=(route == "vio_jumpfix"))
    traj = out / "trajectory.csv"; fuse.write_traj(traj, st, T, valid); rep["trajectory_info"] = info
    rep["trajectory_stage_s"] = time.time() - t0
    fuse.write_tum(out / "trajectory.tum", traj)
    rep["fusion"] = fuse.fuse(ex, traj, out, fuse.FuseConfig(depth_max=depth_max), log=log)
    ref = ref_trajectory(work, ex)
    pairs = metrics.select_pairs(ex, ref)
    rep["metrics"] = {"trajectory": metrics.traj_continuity(traj),
                      "depth_reprojection_consistency": metrics.depth_consistency(ex, traj, pairs=pairs),
                      "plane_thickness": metrics.plane_thickness(out / "map.ply")}
    rep["total_wall_s"] = time.time() - t0
    rep["peak_rss_mib_this_process"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    (out / "route_report.json").write_text(json.dumps(rep, indent=1, default=float))
    m = rep["metrics"]
    log(f"{out}: pts {rep['fusion']['points']} fuse {rep['fusion']['elapsed_s']:.0f}s split-half {rep['fusion']['split_half'].get('median_m')} "
        f"cons {m['depth_reprojection_consistency']['inlier_fraction_3cm_3pct']:.4f} fwhm {m['plane_thickness'].get('weighted_fwhm_m')} "
        f"path {m['trajectory']['path_length_m']:.2f}")
    return rep


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("work"); ap.add_argument("--route", default="vio_jumpfix")
    a = ap.parse_args(); run(a.work, a.route)
