"""P1.4 C-3/4: TSDF + depth-filter parameter study on wall_test (and cross-validation runs on other sessions).

usage: PYTHONPATH=. .venv/bin/python scripts/p14_depth_study.py --stage s1 [--session wall_test] [--frames-step 1]
Each experiment = overrides on BASE (explicit, independent of the TSDFConfig defaults).  Results are appended to
<out>/runs.jsonl (one line per experiment, failures included with status=error); finished names are skipped.
"""
from __future__ import annotations

import argparse
import copy
import gc
import json
import time
import traceback
from dataclasses import asdict
from pathlib import Path

import open3d as o3d

from insight_mapping.extract import Extracted
from insight_mapping.p14 import depthq as dq, geomq, tsdf

W14 = Path("work/p14")

BASE = dict(voxel=0.01, trunc_mode="fixed", trunc_max=0.08, trunc_min=0.04, trunc_k=3.0, trunc_a=0.0, trunc_b=0.04,
            weight_mode="const", border_falloff_px=0, border_min_weight=0.2, angle_weight=False, max_weight=0.0,
            min_weight=3.0, color=False, mesh=False, split_half=True,
            filt=dict(depth_min=0.25, depth_max=3.0, border_px=0, spatial="none", flying="span", flying_rel=0.04,
                      temporal=0, grazing_deg=0.0))


def over(base, **kw):
    c = copy.deepcopy(base)
    for k, v in kw.items():
        if k.startswith("f_"):
            c["filt"][k[2:]] = v
        else:
            c[k] = v
    return c


def stages(best):
    S = {}
    # s1: voxel x fixed truncation (P1.3-like pre-filter, constant weights)
    S["s1"] = {"p13_like_v20_t08_w2": over(BASE, voxel=0.02, trunc_max=0.08, min_weight=2.0)}
    for v in (0.005, 0.01, 0.02):
        for t in (0.03, 0.06, 0.10, 0.15):
            S["s1"][f"v{int(v*1000)}_t{int(t*100):02d}"] = over(BASE, voxel=v, trunc_max=t)
    # s2: truncation adaptivity, weights, min_weight, depth cap on `best`
    S["s2"] = {
        "s2_ref": over(best),
        "adapt_k2": over(best, trunc_mode="adaptive", trunc_k=2.0, trunc_min=0.03, trunc_max=0.15),
        "adapt_k3": over(best, trunc_mode="adaptive", trunc_k=3.0, trunc_min=0.03, trunc_max=0.15),
        "adapt_k3_min05": over(best, trunc_mode="adaptive", trunc_k=3.0, trunc_min=0.05, trunc_max=0.15),
        "w_sigma": over(best, weight_mode="sigma"),
        "w_border40": over(best, border_falloff_px=40),
        "w_border80": over(best, border_falloff_px=80),
        "w_sigma_border40": over(best, weight_mode="sigma", border_falloff_px=40),
        "w_angle": over(best, angle_weight=True),
        "w_cap50": over(best, max_weight=50.0),
        "minw_1": over(best, min_weight=1.0), "minw_5": over(best, min_weight=5.0), "minw_10": over(best, min_weight=10.0),
        "dmax_1p2": over(best, f_depth_max=1.2), "dmax_2": over(best, f_depth_max=2.0),
    }
    # s3: depth pre-filters on `best`
    S["s3"] = {
        "s3_ref": over(best),
        "fly_none": over(best, f_flying="none"),
        "fly_mixed": over(best, f_flying="mixed"),
        "border8": over(best, f_border_px=8), "border24": over(best, f_border_px=24),
        "median3": over(best, f_spatial="median3"), "median5": over(best, f_spatial="median5"),
        "bilat_d7": over(best, f_spatial="bilateral", f_bil_d=7, f_bil_sigma_disp=0.5),
        "bilat_d15": over(best, f_spatial="bilateral", f_bil_d=15, f_bil_sigma_space=6.0, f_bil_sigma_disp=1.0),
        "jbf_ir": over(best, f_spatial="jbf_ir", f_bil_d=9),
        "grazing75": over(best, f_grazing_deg=75.0),
        "temporal1": over(best, f_temporal=1, f_temporal_k=3.0, f_temporal_min=1),
        "temporal2": over(best, f_temporal=2, f_temporal_k=3.0, f_temporal_min=2),
        "temporal2_avg": over(best, f_temporal=2, f_temporal_k=3.0, f_temporal_min=1, f_temporal_avg=True),
        "radial06": over(best, radial_sigma=0.6), "radial09": over(best, radial_sigma=0.9),
        "crop64": over(best, f_border_px=64), "crop96": over(best, f_border_px=96),
        "dmin_0p45": over(best, f_depth_min=0.45), "dmin_0p6": over(best, f_depth_min=0.6),
    }
    return S


def run_one(name, cfgd, session, out, frames_step=1, keep_map=True, max_frames=0):
    ex = Extracted(W14 / session)
    traj = W14 / session / "runs/p13_vio_jumpfix/trajectory.csv"
    cfg = tsdf.cfg_from_dict(cfgd)
    t0 = time.time()
    n = len(dq.DepthSeq(ex, traj))
    nn = min(n, max_frames) if max_frames else n
    frames = range(0, nn, frames_step) if (frames_step > 1 or nn < n) else None
    rep = tsdf.fuse_session(ex, traj, out / name, cfg, frames=frames, write=False, log=lambda *a: None)
    pcd = rep.pop("_pcd"); rep.pop("_mesh", None)
    if keep_map:
        (out / name).mkdir(parents=True, exist_ok=True)
        o3d.io.write_point_cloud(str(out / name / "map.ply"), pcd)
    m = geomq.evaluate_map(pcd, (ex, traj), depth_max=cfg.filt.depth_max)
    rep.pop("config", None)
    return {"name": name, "session": session, "status": "ok", "cfg": cfgd, "fuse": rep, "metrics": m,
            "headline": {**m["headline"], "split_med_mm": 1000 * rep.get("split_half", {}).get("median_m", float("nan")),
                         "split_p90_mm": 1000 * rep.get("split_half", {}).get("p90_m", float("nan")),
                         "pix_ret": rep["pixel_retention_after_filter"], "fuse_s": rep["timings_s"]["total_s"],
                         "gpu_mib": rep["gpu_mem_this_process_mib_peak"], "voxel_used": rep.get("voxel_used")},
            "frames": [0, nn, frames_step], "wall_s": time.time() - t0}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", required=True); ap.add_argument("--session", default="wall_test")
    ap.add_argument("--best", help="json file with the base config for s2/s3"); ap.add_argument("--only", nargs="*")
    ap.add_argument("--frames-step", type=int, default=1); ap.add_argument("--max-frames", type=int, default=0); ap.add_argument("--out")
    ap.add_argument("--cfg-json", help="for --stage custom: json {name: cfg}")
    a = ap.parse_args()
    out = Path(a.out or W14 / "wall_test/depth_study/runs" / (a.session if a.session != "wall_test" else ""))
    out.mkdir(parents=True, exist_ok=True)
    best = json.loads(Path(a.best).read_text()) if a.best else BASE
    exps = json.loads(Path(a.cfg_json).read_text()) if a.stage == "custom" else stages(best)[a.stage]
    log = out / "runs.jsonl"
    done = set()
    if log.exists():
        done = {json.loads(l)["name"] for l in log.read_text().splitlines() if l.strip()}
    for name, cfgd in exps.items():
        if (a.only and name not in a.only) or name in done:
            continue
        try:
            r = run_one(name, cfgd, a.session, out, a.frames_step, max_frames=a.max_frames)
        except Exception as e:
            r = {"name": name, "session": a.session, "status": "error", "cfg": cfgd, "error": repr(e), "trace": traceback.format_exc()[-2000:]}
        r["stage"] = a.stage
        with open(log, "a") as f:
            f.write(json.dumps(r, default=float) + "\n")
        h = r.get("headline", {})
        print(name, r["status"], {k: (round(v, 3) if isinstance(v, float) else v) for k, v in h.items()}, flush=True)
        gc.collect()
        o3d.core.cuda.release_cache()


if __name__ == "__main__":
    main()
