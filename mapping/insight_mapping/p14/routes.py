"""P1.4 B/D — build route trajectories (RGB-camera frame at RGB stamps, the fusion contract) and compare them with
GT-free metrics on the depth nodes.

routes:
  p13_vio_jumpfix   frozen P1.3 trajectory (vio_100hz interpolation + position jump removal)
  vio_image         camera-stamped VIO (vio_image) + jump removal, no fusion
  fused             p14.traj: VIO rotation + IR/D visual translation + loops (robust)
  fused_noloop      same without loop closures
  rtab_odom_left    RTAB-Map own odometry on IR+D (trajectory_opt.csv), if run
usage: python -m insight_mapping.p14.routes <work_dir> [route ...]
"""
from __future__ import annotations

import json
import sys
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .. import se3
from ..extract import Extracted
from ..p13 import fuse as p13fuse
from ..slam import pipeline as sp
from . import evalq, traj


def make_route(ex: Extracted, work: Path, name: str, log=print) -> Path | None:
    out = work / "routes" / name; out.mkdir(parents=True, exist_ok=True)
    csv = out / "trajectory.csv"
    st = ex.index("rgb")["stamp_ns"]; rgbf = ex.cams["rgb_info"].frame_id
    if name == "p13_vio_jumpfix":
        T, valid, _ = p13fuse.vio_camera_trajectory(ex, rgbf, st, fix_jumps=True)
    elif name == "vio_raw":
        T, valid, _ = p13fuse.vio_camera_trajectory(ex, rgbf, st, fix_jumps=False)
    elif name == "vio_image":
        T, valid, _ = traj.vio_at(ex, st, traj.TrajConfig())
        T = T @ ex.tf.lookup(ex.cams["depth_info"].frame_id, rgbf)
    elif name.startswith("fused"):
        cfg = traj.TrajConfig(loops=(name != "fused_noloop"), estimate_scale=(name != "fused_fixscale"))
        if "@" in name:      # fused@key=val,key=val  (parameter study)
            for kv in name.split("@", 1)[1].split(","):
                k, v = kv.split("="); setattr(cfg, k, type(getattr(cfg, k))(v))
        tdir = work / "traj" / name
        if not (tdir / "nodes.npz").exists():
            traj.run(ex, tdir, cfg, log=log)
        T, valid = traj.camera_trajectory(ex, tdir, st, rgbf, cfg)
    elif name.startswith("rtab_"):
        src = work / "rtab" / name[5:] / "trajectory_opt.csv"
        if not src.exists():
            return None
        ts, Tr = sp.read_trajectory_csv(src)
        m = (st >= ts[0]) & (st <= ts[-1])
        T = np.tile(np.eye(4), (len(st), 1, 1)); valid = m.copy()
        T[m], *_ = se3.interpolate_poses(ts.astype(float), Tr, st[m].astype(float))
        # anchor RTAB-Map's own odometry frame to the VIO world at the first common frame (relative metrics are unaffected)
        Tv0, v0, _ = p13fuse.vio_camera_trajectory(ex, rgbf, st[m], fix_jumps=True)
        k = int(np.argmax(v0)); Tm = T[m]
        T[m] = (Tv0[k] @ se3.inv(Tm[k])) @ Tm
    else:
        raise ValueError(name)
    sp.trajectory_to_csv(csv, st, T, valid)
    p13fuse.write_tum(out / "trajectory.tum", csv)
    return csv


def depth_node_poses(ex: Extracted, csv, node_stamps):
    ts, T = sp.read_trajectory_csv(csv)
    T_rd = ex.tf.lookup(ex.cams["rgb_info"].frame_id, ex.cams["depth_info"].frame_id)
    Ti, *_ = se3.interpolate_poses(ts.astype(float), T, np.asarray(node_stamps, float))
    return Ti @ T_rd


def compare(work, routes, log=print) -> dict:
    work = Path(work); ex = Extracted(work)
    di = ex.index("depth")
    csvs = {r: make_route(ex, work, r, log) for r in routes}
    csvs = {k: v for k, v in csvs.items() if v is not None}
    # fixed evaluation pairs: local pairs from the raw VIO; long-range pairs from the verified loop candidates (shifted)
    ref = csvs.get("p13_vio_jumpfix") or next(iter(csvs.values()))
    ts_ref, _ = sp.read_trajectory_csv(ref)
    node_st = di["stamp_ns"][(di["stamp_ns"] >= ts_ref[0]) & (di["stamp_ns"] <= ts_ref[-1])]
    for c in csvs.values():
        ts, _ = sp.read_trajectory_csv(c)
        node_st = node_st[(node_st >= ts[0]) & (node_st <= ts[-1])]
    T_ref = depth_node_poses(ex, ref, node_st)
    loc = evalq.pairs_local(node_st, T_ref)
    if len(loc) < 50:     # slow clips (wall_test: lateral sweep at ~5 cm/s): relax the motion requirement
        loc = evalq.pairs_local(node_st, T_ref, min_trans=0.04, min_rot_deg=4.0, max_dt=3.0)
    tr = json.loads((work / "traj" / "fused" / "traj_report.json").read_text()) if (work / "traj" / "fused" / "traj_report.json").exists() else {}
    nodes_npz = work / "traj" / "fused" / "nodes.npz"
    long = []
    if tr.get("loop_edges") and nodes_npz.exists():
        fst = np.load(nodes_npz)["stamps"]; pos = {int(s): k for k, s in enumerate(node_st)}
        le = [(pos.get(int(fst[min(i + 1, len(fst) - 1)])), pos.get(int(fst[min(j + 1, len(fst) - 1)]))) for i, j, _ in tr["loop_edges"]]
        long = sorted({(a, b) for a, b in le if a is not None and b is not None})
    rep = {"pairs_local": len(loc), "pairs_long": len(long), "routes": {}}
    for r, c in csvs.items():
        t0 = time.time()
        T = depth_node_poses(ex, c, node_st)
        e = {"smooth_rgb": evalq.traj_smoothness(*sp.read_trajectory_csv(c)),
             "smooth_nodes": evalq.traj_smoothness(node_st, T),
             "cons_local": evalq.depth_consistency(ex, node_st, T, loc)}
        if long:
            e["cons_long"] = evalq.depth_consistency(ex, node_st, T, long)
        lp = work / "traj" / "fused" / "loops.npz"
        if lp.exists():
            L = np.load(lp)
            Ti = depth_node_poses(ex, c, L["stamp_i"]); Tj = depth_node_poses(ex, c, L["stamp_j"])
            pred = [se3.relative(a, b) for a, b in zip(Ti, Tj)]
            e["loop_err"] = traj._pose_err(list(L["T_ij"]), pred)
            if r == "fused" and (work / "traj" / "fused" / "loops_cv_pred.npy").exists():
                e["loop_err_in_sample"] = e["loop_err"]
                e["loop_err"] = traj._pose_err(list(L["T_ij"]), list(np.load(work / "traj" / "fused" / "loops_cv_pred.npy")))
                e["loop_err"]["note"] = "3-fold cross-validated: each loop predicted by a solve that did not use it"
        if long:   # revisit sessions only: map-level repeated-wall check (early vs late sub-maps, and the last 3.5 %)
            e["revisit"] = evalq.revisit_consistency(ex, c)
            e["revisit_tail"] = evalq.revisit_consistency(ex, c, early=(0, 0.965), late=(0.965, 1.0), stride=3)
        e["eval_s"] = time.time() - t0
        rep["routes"][r] = e
        cl = e.get("cons_long", {})
        log(f"{r:18s} path {e['smooth_nodes']['path_m']:.2f} maxstep {e['smooth_rgb']['max_step_m']:.3f} jumps {e['smooth_rgb']['jumps_gt_2mps']} "
            f"rough99 {e['smooth_rgb']['roughness_p99_mm']:.1f}mm  local {e['cons_local']['inlier_2cm_2pct']:.4f}/{e['cons_local']['median_abs_rel']:.4f}  "
            f"long {cl.get('inlier_2cm_2pct', float('nan')):.4f}/{cl.get('median_abs_rel', float('nan')):.4f}  "
            f"loop err {e.get('loop_err', {}).get('trans_median_m', float('nan')) * 100:.2f}/{e.get('loop_err', {}).get('trans_p90_m', float('nan')) * 100:.2f}cm "
            f"{e.get('loop_err', {}).get('rot_median_deg', float('nan')):.2f}deg")
    (work / "routes" / "route_compare.json").write_text(json.dumps(rep, indent=1, default=float))
    return rep


if __name__ == "__main__":
    compare(sys.argv[1], sys.argv[2:] or ["p13_vio_jumpfix", "vio_image", "fused_noloop", "fused", "rtab_odom_left"])
