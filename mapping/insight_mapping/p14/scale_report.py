"""P1.4 B — scale / jump / drift summary per session (relative numbers only; no ground truth).
usage: python -m insight_mapping.p14.scale_report <work_dir> [...]"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

from .. import se3
from ..extract import Extracted
from ..p13 import fuse as p13fuse


def summarize(work) -> dict:
    work = Path(work); ex = Extracted(work); out = {"session": work.name}
    a = ex.vio("vio_100hz"); b = ex.vio("vio_image")
    for k, v in (("vio_100hz", a), ("vio_image", b)):
        p = v["T"][:, :3, 3]; t = v["stamp_ns"] / 1e9; st = np.linalg.norm(np.diff(p, axis=0), axis=1); sp = st / np.maximum(np.diff(t), 1e-6)
        dd = np.linalg.norm(p[2:] - 2 * p[1:-1] + p[:-2], axis=1)
        out[k] = {"samples": len(p), "path_m": float(st.sum()), "net_m": float(np.linalg.norm(p[-1] - p[0])), "extent_m": np.ptp(p, 0).tolist(),
                  "speed_max": float(sp.max()), "steps_gt_4cm": int((st > 0.04).sum()), "second_diff_p99_mm": float(np.percentile(dd, 99) * 1e3)}
    out["vio_jumps_100hz"] = [{"t_s": float((a["stamp_ns"][i] - a["stamp_ns"][0]) / 1e9), "step_m": float(np.linalg.norm(a["T"][i + 1, :3, 3] - a["T"][i, :3, 3]))}
                              for i in p13fuse.detect_vio_jumps(a)]
    m = (b["stamp_ns"] > a["stamp_ns"][0]) & (b["stamp_ns"] < a["stamp_ns"][-1])
    Ti, *_ = se3.interpolate_poses(a["stamp_ns"].astype(float), a["T"], b["stamp_ns"][m].astype(float))
    d = np.linalg.norm(Ti[:, :3, 3] - b["T"][m][:, :3, 3], axis=1)
    out["vio_100hz_vs_image_mm"] = {"median": float(np.median(d) * 1e3), "p95": float(np.percentile(d, 95) * 1e3), "max": float(d.max() * 1e3)}
    tr = work / "traj" / "fused" / "traj_report.json"
    if tr.exists():
        r = json.loads(tr.read_text()); z = np.load(work / "traj" / "fused" / "nodes.npz")
        Tv, Tn = z["T_vio"], z["T_fused"]
        dp = np.linalg.norm(Tn[:, :3, 3] - Tv[:, :3, 3], axis=1)
        rc = [np.degrees(se3.rot_angle(c[:3, :3])) for c in z["C"]]
        out["fused"] = {"scale_vio_to_depth": r["translation"]["scale_vio_to_vis"], "nodes": r["nodes"],
                        "visual_edges": r["translation"]["edges_vis"], "loop_edges": r["translation"]["edges_loop"],
                        "vio_glitch_steps": r["rotation"]["odo_glitches"], "vio_steps_flagged": r["translation"].get("vio_steps_flagged_by_precheck"),
                        "max_position_correction_m": float(dp.max()), "end_position_correction_m": float(dp[-1]),
                        "max_rotation_correction_deg": float(max(rc)), "rotation_correction_deg_at_90pct_time": float(rc[int(0.9 * len(rc))]),
                        "loop_crossval": r.get("loop_crossval"),
                        "fused_extent_m": np.ptp(Tn[:, :3, 3], 0).tolist(), "fused_path_m": float(np.linalg.norm(np.diff(Tn[:, :3, 3], axis=0), axis=1).sum()),
                        "vio_path_nodes_m": float(np.linalg.norm(np.diff(Tv[:, :3, 3], axis=0), axis=1).sum()),
                        "start_end_gap_m": {"vio": float(np.linalg.norm(Tv[-1, :3, 3] - Tv[0, :3, 3])), "fused": float(np.linalg.norm(Tn[-1, :3, 3] - Tn[0, :3, 3]))}}
        # straight-walk extent along the dominant horizontal direction (scale_test)
        P = Tn[:, :3, 3]; Pv = Tv[:, :3, 3]
        u, s_, vt = np.linalg.svd(P[:, :2] - P[:, :2].mean(0)); ax = vt[0]
        out["fused"]["dominant_axis_extent_m"] = {"fused": float(np.ptp(P[:, :2] @ ax)), "vio": float(np.ptp(Pv[:, :2] @ ax))}
    return out


if __name__ == "__main__":
    res = [summarize(w) for w in sys.argv[1:]]
    print(json.dumps(res, indent=1, default=float))
