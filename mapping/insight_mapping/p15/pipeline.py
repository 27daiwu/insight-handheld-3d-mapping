"""P1.5 stage-wise reconstruction pipeline (the logic of p14.mapit.run split into stages with progress events).

    python -m insight_mapping.p15.pipeline <session_dir> --out <run_dir> --work <cache_dir> --params params.json [--gpu-lock stage|none]

Stages (events on stdout as `@@EVENT {json}`, everything else is plain log text):
    ingest -> trajectory -> fusion -> mesh_post (optional) -> assets -> evaluate (optional)
Results are identical to `p14.mapit` for the same parameters (same calls, same configs); only the orchestration differs:
  * ingest / trajectory caches are shared per dataset (<work>); trajectories are cached by (route, loops, digest, TrajConfig)
  * fusion progress is derived from the per-frame integrate calls; monolithic p14.tsdf or p15.blocktsdf (fusion_mode blocks|auto)
  * mesh post-processing (p15.meshq) and block fusion are imported lazily; when missing the stage degrades gracefully
  * the raw session is only read (p14.ingest is read-only, verified by the p14 raw_untouched snapshot)
"""
from __future__ import annotations

import argparse
import hashlib
import inspect
import json
import resource
import shutil
import sys
import time
import traceback
from dataclasses import asdict
from pathlib import Path

from . import params as P

EVENT = "@@EVENT "
STAGES = ["ingest", "trajectory", "fusion", "mesh_post", "assets", "evaluate"]
LOCK_PATH = "/tmp/p15_gpu.lock"


def emit(**kw):
    print(EVENT + json.dumps(kw, default=str), flush=True)


def stage_ev(name, state, progress=None, msg="", metrics=None):
    d = {"ev": "stage", "name": name, "state": state, "msg": msg}
    if progress is not None: d["progress"] = round(float(progress), 4)
    if metrics: d["metrics"] = metrics
    emit(**d)


class PipelineError(Exception):
    pass


def _json_default(o):
    return o.tolist() if hasattr(o, "tolist") else str(o)


def _digest(raw: Path) -> str:
    p = raw / "SHA256SUMS"
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else "no-sha256sums"


def auto_gpu_budget(reserve_mib=3500, cap_mib=10000, floor_mib=3000) -> int:
    """As p14.mapit.auto_gpu_budget but capped at 10000 MiB (process peak ~ +2 GB => stays below the 12 GB rule)."""
    from .monitor import gpu_free_mib
    free = gpu_free_mib()
    if free is None:
        return 6000
    return int(max(floor_mib, min(cap_mib, free - reserve_mib)))


class GpuLock:
    """fcntl.flock on /tmp/p15_gpu.lock (same lock `flock /tmp/p15_gpu.lock cmd` takes) — used for --gpu-lock stage."""
    def __init__(self, mode):
        self.mode = mode; self.fh = None

    def __enter__(self):
        if self.mode != "stage":
            return self
        import fcntl
        self.fh = open(LOCK_PATH, "a")
        try:
            fcntl.flock(self.fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            emit(ev="gpu_wait", state="waiting")
            print("waiting for GPU lock /tmp/p15_gpu.lock (another GPU job is running)", flush=True)
            fcntl.flock(self.fh, fcntl.LOCK_EX)
        emit(ev="gpu_wait", state="acquired")
        return self

    def __exit__(self, *a):
        if self.fh:
            self.fh.close()


class Ctx:
    pass


# ------------------------------------------------------------------------------------------------ stages
def st_ingest(c: Ctx):
    from ..p14 import ingest
    from ..extract import Extracted
    t0 = time.time(); stamp = c.work / "ingest.digest"; dig = _digest(c.raw)
    if (c.work / "ingest_report.json").exists() and stamp.exists() and stamp.read_text() == dig:
        ing = json.loads((c.work / "ingest_report.json").read_text())
        c.log("ingest: cache hit (SHA256SUMS digest unchanged); re-verifying SHA256")
        stage_ev("ingest", "progress", 0.3, "cache hit, verifying SHA256")
        ing["sha256"] = ingest.sha256_check(c.raw)
        c.cache_hit = True
    else:
        stage_ev("ingest", "progress", 0.05, "reading bag + extracting (first run for this dataset)")
        ing = ingest.ingest(c.raw, c.work, log=c.log); stamp.write_text(dig)
        c.cache_hit = False
    c.ing = ing
    if ing["verdict"]["level"] == "FAIL" or ing.get("sha256", {}).get("ok") is False:
        raise PipelineError(f"session rejected: {ing['verdict']}")
    c.rep["input"] = {"verdict": ing["verdict"], "sha256": ing.get("sha256"), "storage": ing["storage"], "sync": ing["sync"],
                      "calibration": {k: v for k, v in ing["calibration"].items() if k in ("stereo_baseline_m", "T_rgb_depth", "depth_info")},
                      "depth": ing["depth"], "topics": {k: {x: e.get(x) for x in ("count", "empty", "decode_fail", "size_mismatch", "stamp_rate_hz", "est_missing", "max_gap_ms")}
                                                        for k, e in ing["topics"].items()}, "raw_untouched": ing.get("raw_untouched")}
    c.ex = Extracted(c.work)
    c.st = c.ex.index("rgb")["stamp_ns"]; c.rgbf = c.ex.cams["rgb_info"].frame_id
    c.timings["ingest_s"] = time.time() - t0
    return {"cache_hit": c.cache_hit, "verdict": ing["verdict"]["level"], "sha256_ok": (ing.get("sha256") or {}).get("ok")}


def st_trajectory(c: Ctx):
    from ..p14 import evalq, traj
    from ..p13 import fuse as p13fuse
    from ..slam import pipeline as sp
    p = c.params; ex, st, rgbf = c.ex, c.st, c.rgbf
    t0 = time.time(); tcsv = c.out / "trajectory.csv"; c.tcsv = tcsv
    hit = False
    if p["route"] == "fused":
        cfg = traj.TrajConfig(loops=p["loops"])
        key = hashlib.sha1(json.dumps([_digest(c.raw), "fused", asdict(cfg)], sort_keys=True, default=str).encode()).hexdigest()[:12]
        tdir = c.work / f"traj_{key}"; info = tdir / "pipeline_traj.json"
        if info.exists() and (tdir / "trajectory.csv").exists():
            hit = True
            c.log(f"trajectory: cache hit ({tdir.name})")
            shutil.copyfile(tdir / "trajectory.csv", tcsv)
            c.rep["trajectory"] = json.loads(info.read_text())
        else:
            stage_ev("trajectory", "progress", 0.05, "visual odometry + loop closures")
            trep = traj.run(ex, tdir, cfg, log=c.log)
            stage_ev("trajectory", "progress", 0.85, "camera trajectory")
            T, valid = traj.camera_trajectory(ex, tdir, st, rgbf, cfg)
            c.rep["trajectory"] = {k: trep.get(k) for k in ("vio", "nodes", "rotation", "translation", "loop_fit", "loop_crossval", "elapsed_s")}
            c.rep["trajectory"]["config"] = asdict(cfg)
            sp.trajectory_to_csv(tcsv, st, T, valid)
            shutil.copyfile(tcsv, tdir / "trajectory.csv")
            info.write_text(json.dumps(c.rep["trajectory"], default=_json_default))
    else:
        T, valid, vinfo = traj.vio_at(ex, st, traj.TrajConfig()); T = T @ ex.tf.lookup(ex.cams["depth_info"].frame_id, rgbf)
        c.rep["trajectory"] = {"vio": vinfo}
        sp.trajectory_to_csv(tcsv, st, T, valid)
    p13fuse.write_tum(c.out / "trajectory.tum", tcsv)
    ts_, T_ = sp.read_trajectory_csv(tcsv)
    c.T_ = T_
    c.rep["trajectory"]["smoothness_rgb_rate"] = evalq.traj_smoothness(ts_, T_)
    c.rep["trajectory"]["frame"] = "T_world_rgbcam (optical), VIO world (gravity aligned, z up); TUM: t tx ty tz qx qy qz qw"
    c.timings["trajectory_s"] = time.time() - t0
    return {"cache_hit": hit, "frames": int(len(T_)), "route": p["route"]}


def _fusion_progress_hooks(tsdf, c):
    """Count WeightedTSDF.integrate calls (one per frame) to give real progress; restores on exit."""
    state = {"n": 0, "total": None, "t": 0.0}
    orig_plan, orig_int, orig_prune = tsdf.plan_allocation, tsdf.WeightedTSDF.integrate, tsdf.WeightedTSDF.prune

    def plan(ex, fr, sel, cfg, K, *a, **kw):
        state["total"] = len(sel)
        stage_ev("fusion", "progress", 0.02, f"allocation plan ({len(sel)} frames)")
        return orig_plan(ex, fr, sel, cfg, K, *a, **kw)

    def integ(self, *a, **kw):
        r = orig_int(self, *a, **kw)
        state["n"] += 1
        now = time.time()
        if state["total"] and now - state["t"] > 0.4:
            state["t"] = now
            stage_ev("fusion", "progress", 0.05 + 0.88 * state["n"] / state["total"], f"frame {state['n']}/{state['total']}")
        return r

    def prune(self, *a, **kw):
        stage_ev("fusion", "progress", 0.94, "extracting surface / mesh")
        return orig_prune(self, *a, **kw)
    tsdf.plan_allocation, tsdf.WeightedTSDF.integrate, tsdf.WeightedTSDF.prune = plan, integ, prune

    def restore():
        tsdf.plan_allocation, tsdf.WeightedTSDF.integrate, tsdf.WeightedTSDF.prune = orig_plan, orig_int, orig_prune
    return restore


def _call_flex(fn, *args, **kw):
    """Call fn with only the keyword arguments its signature accepts (B / C modules may differ slightly)."""
    try:
        sig = inspect.signature(fn)
        if not any(p.kind == p.VAR_KEYWORD for p in sig.parameters.values()):
            kw = {k: v for k, v in kw.items() if k in sig.parameters}
    except (TypeError, ValueError):
        pass
    return fn(*args, **kw)


def _auto_wants_blocks(c: Ctx, fcfg) -> bool:
    """fusion_mode=auto: True when the monolithic single grid is predicted NOT to fit the GPU budget.
    Cheap dry pass of p14 (plan_allocation: unique voxel blocks of every 2nd frame) + p15.budget memory model of the monolithic path;
    falls back to monolithic when either piece is unavailable."""
    try:
        from ..p13 import fuse as p13fuse
        from ..p14 import tsdf
        from . import budget
        import numpy as np
        fc = p13fuse.FuseConfig(depth_min=fcfg.filt.depth_min, depth_max=fcfg.filt.depth_max, stride=1, max_rgb_dt_ms=fcfg.max_rgb_dt_ms, rgb_scale=fcfg.rgb_scale)
        fr = p13fuse.Frames(c.ex, c.tcsv, fc)
        sel = list(range(0, len(fr.items), fcfg.frame_stride))
        plan = tsdf.plan_allocation(c.ex, fr, sel, fcfg, fr.cam_d.K_mat.astype(np.float64))
        nb = int(plan["blocks_at_requested_voxel"])
        mono = float(budget.DEFAULT_MODEL.predict_monolithic(nb, 0))
        use = mono > fcfg.gpu_budget_mib
        c.log(f"fusion: auto: ~{nb} voxel blocks, monolithic peak predicted {mono:.0f} MiB vs budget {fcfg.gpu_budget_mib:.0f} MiB -> "
              f"{'blocks' if use else 'monolithic'}")
        return use
    except Exception as e:
        c.log(f"fusion: auto decision unavailable ({type(e).__name__}: {e}) -> monolithic")
        return False


def st_fusion(c: Ctx):
    from ..p14 import tsdf
    p = c.params
    t0 = time.time()
    fcfg = tsdf.TSDFConfig(voxel=p["voxel"], gpu_budget_mib=(p["gpu_budget_mib"] or auto_gpu_budget()), trunc_mode=p["trunc_mode"],
                           trunc_min=p["trunc_min"], trunc_max=p["trunc_max"], trunc_k=p["trunc_k"], trunc_b=p["trunc_b"],
                           min_weight=p["min_weight"], frame_stride=p["frame_stride"], color=p["color"])
    fcfg.filt.depth_min = p["depth_min"]; fcfg.filt.depth_max = p["depth_max"]
    from .monitor import gpu_free_mib
    free = gpu_free_mib()
    if free is not None and free < fcfg.gpu_budget_mib + 2000:
        print(f"WARN GPU: free {free:.0f} MiB < budget {fcfg.gpu_budget_mib:.0f} MiB + ~2 GB working set; "
              f"p14 will coarsen the voxel automatically if the map does not fit (OOM risk if other users grow)", flush=True)
    c.log(f"fusion: voxel {p['voxel'] * 1000:.0f} mm, GPU budget {fcfg.gpu_budget_mib} MiB (voxel is enlarged automatically if the map does not fit)")
    mode = p["fusion_mode"]; used = "monolithic"; frep = None
    with GpuLock("stage" if c.gpu_lock == "stage" else "none"):
        stage_ev("fusion", "progress", 0.01, "GPU lock acquired" if c.gpu_lock == "stage" else "start")
        bt = None
        if mode in ("blocks", "auto"):
            try:
                from . import blocktsdf as bt
                if not hasattr(bt, "fuse_session_blocks"): bt = None
            except Exception as e:
                c.log(f"fusion: blocktsdf unavailable ({type(e).__name__}: {e})"); bt = None
            if bt is None:
                print(f"WARN fusion_mode={mode} requested but p15.blocktsdf is not available -> using monolithic TSDF", flush=True)
            elif mode == "auto" and not _auto_wants_blocks(c, fcfg):
                bt = None; c.log("fusion: auto -> monolithic (fits the budget)")
        if bt is not None:
            used = "blocks"
            bsz = p["block_size_m"] or None
            frep = _call_flex(bt.fuse_session_blocks, c.ex, c.tcsv, c.out, fcfg, block_size_m=bsz, budget_mib=fcfg.gpu_budget_mib, log=c.log,
                              progress=lambda f, msg="": stage_ev("fusion", "progress", 0.02 + 0.95 * float(f), msg))
        else:
            restore = _fusion_progress_hooks(tsdf, c)
            try:
                frep = tsdf.fuse_session(c.ex, c.tcsv, c.out, fcfg, log=c.log)
            finally:
                restore()
    c.rep["fusion"] = {k: v for k, v in frep.items() if not k.startswith("_")}
    c.rep["fusion_mode_used"] = used
    c.timings["fusion_s"] = time.time() - t0
    c.voxel_used = c.rep["fusion"].get("voxel_used", p["voxel"])
    return {"mode": used, "points": c.rep["fusion"].get("points"), "triangles": c.rep["fusion"].get("mesh_triangles"),
            "voxel_used": c.voxel_used, "frames": c.rep["fusion"].get("frames_integrated"), "gpu_peak_mib": c.rep["fusion"].get("gpu_mem_this_process_mib_peak")}


def st_mesh_post(c: Ctx):
    if not c.params["mesh_post"]:
        return "skipped:disabled"
    if not (c.out / "mesh.ply").exists():
        return "skipped:no mesh.ply"
    try:
        from . import meshq
        fn = meshq.postprocess
    except Exception as e:
        return f"skipped:meshq not available ({type(e).__name__})"
    t0 = time.time()
    pr = c.params
    mp = {"lod_targets": [pr["mesh_lod1_triangles"], pr["mesh_lod2_triangles"]],
          "cleanup": {"floaters": pr["mesh_clean_small"], "floater_area": pr["mesh_floater_area_m2"], "degenerate": pr["mesh_remove_degenerate"],
                      "dedup": pr["mesh_remove_degenerate"], "weld": pr["mesh_remove_degenerate"], "fill_holes": pr["mesh_fill_holes"],
                      "smooth_iters": pr["mesh_smooth_iterations"]}}
    summ = _call_flex(fn, c.out, mp, log=c.log, progress=lambda f, msg="": stage_ev("mesh_post", "progress", f, msg))
    c.rep["mesh_post"] = summ
    c.timings["mesh_post_s"] = time.time() - t0
    return {k: v for k, v in (summ or {}).items() if isinstance(v, (int, float, str, bool))} if isinstance(summ, dict) else {}


def st_assets(c: Ctx):
    from . import assets, exports, plyio
    t0 = time.time(); p = c.params
    res = assets.build_all(c.out, c.out / "viewer_cache", log=c.log, progress=lambda f, msg="": stage_ev("assets", "progress", 0.8 * f, msg))
    if p["export_glb"]:
        stage_ev("assets", "progress", 0.82, "GLB")
        mv = assets.mesh_variants(c.out); src = mv.get("clean") or mv.get("original")
        if src is not None:
            m = plyio.read_mesh(src)
            nrm = m["nrm"] if m["nrm"] is not None else assets.vertex_normals(m["xyz"], m["faces"])
            exports.write_glb(c.out / "map.glb", m["xyz"], m["rgb"], nrm, m["faces"], yup=True)
            c.rep["glb"] = {"ok": True, "bytes": (c.out / "map.glb").stat().st_size, "triangles": int(m["tri"]), "source": src.name,
                            "frame": "glTF y-up (VIO world z-up rotated: x,z,-y)", "decimated": False}
    if p["export_viewer_html"] or p["export_figures"]:
        import numpy as np, open3d as o3d
        from ..p14 import mapit, viewer
        if p["export_viewer_html"]:
            stage_ev("assets", "progress", 0.88, "viewer.html")
            pc = o3d.io.read_point_cloud(str(c.out / "map.ply"))
            c.rep["viewer"] = viewer.write_viewer(c.out / "viewer.html", np.asarray(pc.points), np.asarray(pc.colors), c.T_[:, :3, 3],
                                                  title=f"{c.raw.name} — P1.5 map", info=f"{len(pc.points):,} points, voxel {c.voxel_used * 1000:.0f} mm, route {p['route']}")
        if p["export_figures"]:
            stage_ev("assets", "progress", 0.94, "figures")
            c.rep["figures"] = mapit.render_figures(c.out / "map.ply", c.tcsv, c.out / "figures", c.raw.name)
    c.timings["assets_s"] = time.time() - t0
    return {"built": len(res)}


def st_evaluate(c: Ctx):
    if not c.params["evaluate"]:
        return "skipped:disabled"
    from ..p14 import geomq
    t0 = time.time()
    c.rep["map_quality"] = geomq.evaluate_map(c.out / "map.ply", session=(c.ex, c.tcsv))
    c.timings["evaluation_s"] = time.time() - t0
    return {"s": round(c.timings["evaluation_s"], 1)}


FUNCS = {"ingest": st_ingest, "trajectory": st_trajectory, "fusion": st_fusion, "mesh_post": st_mesh_post, "assets": st_assets, "evaluate": st_evaluate}


def write_report(c: Ctx, final=False):
    c.rep["timings_s"] = {**c.timings, **({"total_s": time.time() - c.t_all} if final else {})}
    c.rep["peak_rss_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    c.rep["outputs"] = {f: str(c.out / f) for f in ("map.pcd", "map.ply", "mesh.ply", "mesh_clean.ply", "mesh_lod1.ply", "mesh_lod2.ply", "map.glb", "trajectory.tum",
                                                    "mesh_quality.json", "viewer.html") if (c.out / f).exists()}
    c.rep["accuracy_note"] = ("No ground truth / measured reference exists in the session: all quality numbers are relative or self-consistency "
                              "figures; scale is metric only as far as VIO (IMU) and the depth calibration are.")
    (c.out / "mapping_report.json").write_text(json.dumps(c.rep, indent=1, default=_json_default))


def run(session_dir, out_dir, work_dir, params: dict | None = None, gpu_lock: str = "none", log=print) -> dict:
    p = P.validate(params or {})
    raw = Path(session_dir).resolve(); out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    work = Path(work_dir); work.mkdir(parents=True, exist_ok=True)
    c = Ctx(); c.raw, c.out, c.work, c.params, c.log, c.gpu_lock = raw, out, work, p, log, gpu_lock
    c.t_all = time.time(); c.timings = {}
    c.rep = {"tool": "insight_mapping.p15.pipeline", "session": str(raw), "session_id": raw.name, "route": p["route"], "voxel_m": p["voxel"], "params": p}
    emit(ev="started", pid=__import__("os").getpid())
    summary = {}
    for name in STAGES:
        t0 = time.time()
        stage_ev(name, "start", 0.0)
        try:
            r = FUNCS[name](c)
        except BaseException as e:
            tb = traceback.format_exc()
            print(tb, flush=True)
            stage_ev(name, "failed", None, f"{type(e).__name__}: {e}")
            c.timings[f"{name}_failed_s"] = time.time() - t0
            try: write_report(c)
            except Exception: pass
            if isinstance(e, KeyboardInterrupt): raise
            raise PipelineError(f"stage {name} failed: {type(e).__name__}: {e}") from e
        if isinstance(r, str) and r.startswith("skipped"):
            stage_ev(name, "skipped", 1.0, r.split(":", 1)[1] if ":" in r else "")
        else:
            stage_ev(name, "done", 1.0, "", {**(r if isinstance(r, dict) else {}), "elapsed_s": round(time.time() - t0, 2)})
            if name == "fusion": summary = r
            if name == "fusion": write_report(c)
    write_report(c, final=True)
    fu = c.rep.get("fusion", {})
    res = {"points": fu.get("points"), "triangles": fu.get("mesh_triangles"), "voxel_m": c.voxel_used, "fusion_mode": c.rep.get("fusion_mode_used"),
           "timings_s": c.rep["timings_s"], "peak_rss_mib": c.rep["peak_rss_mib"]}
    emit(ev="done", summary=res)
    log(f"pipeline: done in {c.rep['timings_s']['total_s']:.0f}s -> {out}")
    return c.rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session"); ap.add_argument("--out", required=True); ap.add_argument("--work", required=True)
    ap.add_argument("--params", help="JSON file with parameters (missing keys = defaults)")
    ap.add_argument("--gpu-lock", choices=["stage", "none"], default="none", help="take flock /tmp/p15_gpu.lock around the fusion stage (use 'none' when the whole command is wrapped by flock)")
    a = ap.parse_args(argv)
    prm = json.loads(Path(a.params).read_text()) if a.params else {}
    try:
        run(a.session, a.out, a.work, prm, a.gpu_lock)
    except (PipelineError, P.ParamError) as e:
        print(f"pipeline FAILED: {e}", flush=True); emit(ev="failed", error=str(e)); sys.exit(1)


if __name__ == "__main__":
    main()
