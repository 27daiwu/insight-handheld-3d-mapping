"""P1.5 stage-wise reconstruction pipeline (the logic of p14.mapit.run split into stages with progress events).

    python -m insight_mapping.p15.pipeline <session_dir> --out <run_dir> --work <cache_dir> --params params.json [--gpu-lock stage|none]

Stages (events on stdout as `@@EVENT {json}`, everything else is plain log text):
    ingest -> trajectory -> fusion -> mesh_post (optional) -> assets -> evaluate (optional)
Phases (`--phase`): `core` = ingest, trajectory, fusion, assets (ORIGINAL mesh/points LODs; the run is viewable afterwards),
`post` = mesh_post, assets (clean/LOD variants + exports), evaluate (needs a finished core in --out), `all` = the legacy single pass.
Honest fusion path: p14's automatic voxel coarsening is DISABLED; a requested voxel that does not fit the GPU budget fails the job
with an explicit error (code `voxel_budget`).  `mapping_report.json` gets `fusion_path` {requested, decision, actual}.
Results are identical to `p14.mapit` for the same parameters (same calls, same configs); only the orchestration differs:
  * ingest / trajectory caches are shared per dataset (<work>); trajectories are cached by (route, loops, digest, TrajConfig)
  * fusion progress is derived from the per-frame integrate calls; monolithic p14.tsdf or p15.blocktsdf (fusion_mode blocks|auto)
  * mesh post-processing (p15.meshq) and block fusion are imported lazily; when missing the stage degrades gracefully
  * the raw session is only read (p14.ingest is read-only, verified by the p14 raw_untouched snapshot)
"""
from __future__ import annotations

import argparse
import gc
import hashlib
import inspect
import json
import os
import re
import resource
import shutil
import sys
import time
import traceback
from dataclasses import asdict
from pathlib import Path

from . import gpupeak
from . import params as P

EVENT = "@@EVENT "
STAGES = ["ingest", "trajectory", "fusion", "mesh_post", "assets", "evaluate"]
CORE_STAGES = ["ingest", "trajectory", "fusion", "assets"]
POST_STAGES = ["mesh_post", "assets", "evaluate"]
PHASE_STAGES = {"all": STAGES, "core": CORE_STAGES, "post": POST_STAGES}
LOCK_PATH = "/tmp/p15_gpu.lock"


def emit(**kw):
    print(EVENT + json.dumps(kw, default=str), flush=True)


def stage_ev(name, state, progress=None, msg="", metrics=None):
    d = {"ev": "stage", "name": name, "state": state, "msg": msg}
    if progress is not None: d["progress"] = round(float(progress), 4)
    if metrics: d["metrics"] = metrics
    emit(**d)


class PipelineError(Exception):
    def __init__(self, msg, code=None, suggestion=None, stage=None):
        super().__init__(msg); self.code, self.suggestion, self.stage = code, suggestion, stage


class VoxelBudgetError(PipelineError):
    """The requested voxel cannot be honoured within the GPU budget (never silently coarsened)."""
    def __init__(self, msg, suggestion=None):
        super().__init__(msg, code="voxel_budget", suggestion=suggestion, stage="fusion")


SUGGESTIONS = {
    "voxel_budget": "体素不会被静默放大。可：① 提高 gpu_budget_mib（≤12000）或释放其他进程占用的显存；② 把融合模式改为 blocks/auto（分块）；③ 选更大的体素（如 15–20 mm，或快速模式）。",
    "gpu_oom": "显存不足（体素未被改变）：自动模式下已按体素不变的原则重试分块融合、并缩小分块预算（见 fusion_path.attempts）仍失败；非自动模式不重试。可：① 结束其他占用 GPU 的进程后重试；② 降低 gpu_budget_mib 让分块更小；③ 选更大的体素（如 15–20 mm / 快速模式）。体素不会被静默放大。",
    "session_rejected": "该数据集未通过入库检查（SHA256/质量判定）：在数据集详情查看 quality_report，重新采集或修复后重试。",
    "interrupted": "服务器重启或任务被中断：重新提交（缓存保留，重跑会很快）。",
    "other": "查看下方最后几行日志与完整 job.log；若是参数问题请回到默认模式预设重试。",
}


OOM_PAT = re.compile(r"out of memory|cudaErrorMemoryAllocation|CUDA_ERROR_OUT_OF_MEMORY|failed to allocate|cudaMalloc\w* failed|bad_alloc|"
                     r"Cannot allocate memory|insufficient (?:GPU|device) memory|MemoryError", re.I)
ERR_PAT = re.compile(r"cuda error|cudaerror|CUDA_ERROR", re.I)


def is_gpu_oom(e_or_text) -> bool:
    """True for a CUDA / Open3D allocation failure (message or any chained cause); generic CUDA errors (illegal access, ...) are NOT OOM."""
    if isinstance(e_or_text, BaseException):
        seen, e, txt = set(), e_or_text, []
        while e is not None and id(e) not in seen:
            seen.add(id(e)); txt.append(f"{type(e).__name__}: {e}")
            e = e.__cause__ or e.__context__
        e_or_text = "\n".join(txt)
    return bool(OOM_PAT.search(e_or_text or ""))


def classify_error(msg: str) -> str:
    if OOM_PAT.search(msg or "") or ERR_PAT.search(msg or ""):
        return "gpu_oom"
    if "session rejected" in (msg or ""):
        return "session_rejected"
    return "other"


class FaultInjector:
    """Test hook ``INSIGHT_FUSION_FAULT=<kind>:<attempts>[;after=N]`` — raises a GPU OOM during the given fusion attempt(s) (1-based, comma list or
    ``all``) after N real frame integrations (default 20): ``oom`` raises a fake ``CUDA error: out of memory``; ``oom_real`` provokes a genuine
    CUDA allocation failure (a 128 GiB cudaMalloc, which allocates nothing) so the detection of the real Open3D message is exercised.
    Never set in production; an empty/absent variable means no fault."""

    def __init__(self, spec: str | None = None):
        spec = os.environ.get("INSIGHT_FUSION_FAULT", "") if spec is None else spec
        self.kind, self.attempts, self.after = None, set(), 20
        spec = spec.strip()
        if not spec:
            return
        main, _, opt = spec.partition(";")
        kind, _, att = main.partition(":")
        self.kind = kind.strip() or None
        att = att.strip() or "1"
        self.attempts = {"all"} if att == "all" else {int(x) for x in att.split(",") if x.strip().isdigit()}
        m = re.search(r"after=(\d+)", opt)
        if m: self.after = int(m.group(1))

    def active(self, attempt: int) -> bool:
        return self.kind in ("oom", "oom_real") and ("all" in self.attempts or attempt in self.attempts)

    def arm(self, attempt: int, tsdf):
        """Context-manager style: returns a restore() callable (no-op when inactive)."""
        if not self.active(attempt):
            return lambda: None
        orig = tsdf.WeightedTSDF.integrate; n = [0]; kind, after = self.kind, self.after

        def integ(self_, *a, **kw):
            n[0] += 1
            if n[0] > after:
                if kind == "oom_real":
                    import open3d.core as o3c
                    o3c.Tensor.empty((1 << 37,), o3c.uint8, o3c.Device("CUDA:0"))      # genuine allocation failure, raises RuntimeError
                raise RuntimeError("CUDA error: out of memory (INJECTED FAULT: INSIGHT_FUSION_FAULT)")
            return orig(self_, *a, **kw)
        tsdf.WeightedTSDF.integrate = integ

        def restore():
            tsdf.WeightedTSDF.integrate = orig
        return restore


def _json_default(o):
    return o.tolist() if hasattr(o, "tolist") else str(o)


def _digest(raw: Path) -> str:
    p = raw / "SHA256SUMS"
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.exists() else "no-sha256sums"


def auto_gpu_budget(reserve_mib=2000, cap_mib=10000, floor_mib=3000) -> int:
    """Automatic ``gpu_budget_mib`` (P1.7: budget and prediction use the SAME unit = per-pid GPU peak incl. CUDA context + allocator pool, see
    p15.gpupeak): free GPU memory minus a reserve for other users' growth, capped at 10000 MiB (the shared-GPU rule is 12 GB)."""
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
        cached = getattr(c, "p14_plan", None)
        if cached is not None and not a and not kw and cached[1] == len(sel):       # same dry pass already done by the path decision
            stage_ev("fusion", "progress", 0.02, "allocation plan (reused)")
            return cached[0]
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
        smp = getattr(c, "smp", None)
        if smp is not None: smp.mark("integrate")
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


def _decision_counts(c: Ctx, fcfg, every=2) -> dict:
    """Light-weight dry pass for the fusion-path decision (P1.7): unique voxel blocks of the whole scene + the largest number of blocks one frame
    touches, from the range-gated raw depth of every ``every``-th frame (keys live in an Open3D HashSet: ~16 B/block, i.e. no big GPU allocation).
    p14's ``plan_allocation`` (a weight grid that grows by rehashing, ~4.4 GiB peak for room_loop) is NOT used for the decision any more: it
    measured as the true GPU peak of auto-mode block runs.  The union is scaled by 1.10 for the skipped frames (as p14's plan did; the monolithic model was fitted with that count)."""
    import numpy as np
    import open3d as o3d
    import open3d.core as o3c
    from ..p13 import fuse as p13fuse
    t0 = time.time()
    fc = p13fuse.FuseConfig(depth_min=fcfg.filt.depth_min, depth_max=fcfg.filt.depth_max, stride=1, max_rgb_dt_ms=fcfg.max_rgb_dt_ms, rgb_scale=fcfg.rgb_scale)
    fr = p13fuse.Frames(c.ex, c.tcsv, fc)
    sel = list(range(0, len(fr.items), fcfg.frame_stride))
    K = fr.cam_d.K_mat.astype(np.float64)
    dev = o3c.Device(fcfg.device)
    v = o3d.t.geometry.VoxelBlockGrid(attr_names=("weight",), attr_dtypes=(o3c.float32,), attr_channels=((1),), voxel_size=fcfg.voxel,
                                      block_resolution=fcfg.block_resolution, block_count=1000, device=dev)
    hs = o3c.HashSet(1 << 18, o3c.int32, (3,), dev)
    intr = o3c.Tensor(K, o3c.float64); mult = float(fcfg.trunc_max / fcfg.voxel); fb = 0; fsum = 0; fn = 0
    for n in sel[::every]:
        k = fr.items[n][0]
        z = c.ex.read(fr.di["file"][k]).copy()
        z[(z < fcfg.filt.depth_min * 1000) | (z > fcfg.filt.depth_max * 1000)] = 0
        if not z.any():
            continue
        T_dw = np.linalg.inv(fr.pose(fr.items[n][2]) @ fr.T_rd)
        cc = v.compute_unique_block_coordinates(o3d.t.geometry.Image(o3c.Tensor(z, device=dev)), intr, o3c.Tensor(T_dw, o3c.float64), 1000.0,
                                                float(z.max()) / 1000 + 0.01, mult)
        hs.insert(cc)
        fb = max(fb, len(cc)); fsum += len(cc); fn += 1
    n_blocks = int(hs.size())
    del hs, v
    _free_gpu()
    return {"blocks": int(n_blocks * (1.10 if every > 1 else 1.0)), "frame_blocks_max": int(fb), "frame_blocks_mean": float(fsum / max(fn, 1)),
            "frames": len(sel), "every": every,
            "seconds": round(time.time() - t0, 2)}


def _blocks_module():
    try:
        from . import blocktsdf as bt
        return bt if hasattr(bt, "fuse_frames_blocks") else None
    except Exception:
        return None


def _fuse_blocks_checked(c: Ctx, fcfg, bt, budget, bsz, decision, att=None):
    """p15.blocktsdf with the plan made (and checked) BEFORE any fusion work: the voxel is never changed; not fitting -> VoxelBudgetError.
    The per-frame cache (``c.bt_src``) is built once and reused by retry attempts; ``st_fusion`` deletes it at the end."""
    import json as _json
    from . import budget as B
    from .bt_frames import SessionFrames
    cdir = c.out / "bt_cache"
    t_cache = 0.0
    src = getattr(c, "bt_src", None)
    if src is None:
        t0 = time.time()
        src = SessionFrames(c.ex, c.tcsv, fcfg, cache_dir=cdir, sel=None, threads=8, log=c.log,
                            progress=lambda f, m="": stage_ev("fusion", "progress", 0.02, m or "frame cache"))
        t_cache = time.time() - t0
        src.stats["trajectory"] = str(c.tcsv)
        c.bt_src, c.bt_cache_s = src, t_cache
    t_cache = getattr(c, "bt_cache_s", t_cache)
    stage_ev("fusion", "progress", 0.04, "block planning (dry pass)")
    plan = B.plan(src, fcfg, budget, block_size_m=bsz, mesh=fcfg.mesh, progress=lambda f, m="": stage_ev("fusion", "progress", 0.04 + 0.02 * f, m))
    decision.update({"predicted_peak_mib": round(plan.predicted_peak_mib, 1), "monolithic_predicted_mib": round(plan.monolithic_mib, 1),
                     "units": len(plan.units), "total_blocks": int(plan.total_blocks)})
    if att is not None:
        att.update(predicted_peak_mib=round(plan.predicted_peak_mib, 1), units=len(plan.units), total_blocks=int(plan.total_blocks))
    if not plan.fits:
        raise VoxelBudgetError(
            f"requested voxel {fcfg.voxel * 1000:g} mm cannot be honoured: even block-wise fusion is predicted to peak at "
            f"{plan.predicted_peak_mib:.0f} MiB > GPU budget {budget:.0f} MiB ({'; '.join(plan.warnings) or 'no unit fits'})",
            suggestion=f"预测显存峰值 {plan.predicted_peak_mib:.0f} MiB 超过预算 {budget:.0f} MiB。" + SUGGESTIONS["voxel_budget"])
    frep = bt.fuse_frames_blocks(src, c.out, fcfg, block_size_m=bsz, budget_mib=budget, log=c.log, plan_obj=plan,
                                 progress=lambda f, msg="": stage_ev("fusion", "progress", 0.06 + 0.92 * float(f), msg),
                                 extra_report={"frame_cache": {**src.cache_info, "dir": str(cdir), "seconds_total": t_cache}})
    frep["timings_s"]["frame_cache_s"] = t_cache
    frep["timings_s"]["load_filter_s"] += t_cache; frep["timings_s"]["total_s"] += t_cache
    frep["_plan_pred_mib"] = plan.predicted_peak_mib
    (c.out / "fuse_report.json").write_text(_json.dumps({k: v for k, v in frep.items() if not k.startswith("_")}, indent=1, default=float))
    return frep


def _free_gpu():
    """After a failed attempt: drop Python references, give the Open3D caching allocator's pool back to the driver and CLEAR the sticky CUDA
    error.  (Measured on this host: after a genuine cudaMalloc OOM the NEXT Open3D kernel launch raises ``OPEN3D_GET_LAST_CUDA_ERROR(): out of
    memory`` / ``cudaErrorInvalidDevice`` once and works afterwards, so a retry would die immediately without this flush; and the pool is only
    returned by the SECOND gc + release_cache round — the first one frees the tensors, the second the blocks they left in the cache.)"""
    try:
        import open3d.core as o3c
    except Exception:
        gc.collect(); return
    dev = o3c.Device("CUDA:0")
    for _ in range(4):
        try:
            o3c.Tensor.ones((16,), o3c.float32, dev).sum()
            o3c.cuda.synchronize()
            break
        except BaseException:
            continue
    for _ in range(3):
        gc.collect()
        try:
            o3c.cuda.synchronize(); o3c.cuda.release_cache()
        except Exception:
            pass


RETRY_BUDGET_FACTOR = 0.6          # second retry: unit budget x 0.6 (of the smaller of the previous budget and its measured peak)
RETRY_BUDGET_FLOOR = 1800.0        # MiB; below this the planner cannot fit a unit anyway (CUDA context + one-frame integrate temporaries)
MAX_RETRIES = 2


def attempt_sequence(mode: str, first_path: str, budget: float) -> list:
    """Planned attempts [(path, budget_mib)] (budgets of the retries are refined at run time).  Only fusion_mode=auto retries (max 2)."""
    if mode != "auto":
        return [(first_path, budget)]
    if first_path == "monolithic":
        return [("monolithic", budget), ("blocks", budget), ("blocks", None)]
    return [("blocks", budget), ("blocks", None), ("blocks", None)]


def st_fusion(c: Ctx):
    from ..p14 import tsdf
    p = c.params
    t0 = time.time()
    budget = p["gpu_budget_mib"] or auto_gpu_budget()
    fcfg = tsdf.TSDFConfig(voxel=p["voxel"], gpu_budget_mib=budget, trunc_mode=p["trunc_mode"], auto_voxel=False,        # NEVER coarsen silently
                           trunc_min=p["trunc_min"], trunc_max=p["trunc_max"], trunc_k=p["trunc_k"], trunc_b=p["trunc_b"],
                           min_weight=p["min_weight"], frame_stride=p["frame_stride"], color=p["color"])
    fcfg.filt.depth_min = p["depth_min"]; fcfg.filt.depth_max = p["depth_max"]
    from .monitor import gpu_free_mib
    free = gpu_free_mib()
    if free is not None and free < budget + 500:
        print(f"WARN GPU: free {free:.0f} MiB < budget {budget:.0f} MiB (the budget is a per-process GPU peak incl. CUDA context; OOM risk if other users grow)", flush=True)
    mode = p["fusion_mode"]
    c.log(f"fusion: voxel {p['voxel'] * 1000:g} mm (honoured exactly, never coarsened), GPU budget {budget} MiB, fusion_mode {mode}")
    decision = {"path": None, "reason": "", "predicted_peak_mib": None, "budget_mib": budget, "monolithic_predicted_mib": None, "units": None}
    attempts: list = []
    fp = {"requested": {"mode": mode, "voxel_m": p["voxel"], "budget_mib": budget}, "decision": decision, "attempts": attempts, "actual": None,
          "gpu_peak_definition": gpupeak.DEFINITION}
    c.rep["fusion_path"] = fp
    used = "monolithic"; frep = None
    from . import budget as B
    stage_smp = gpupeak.TreeGpuSampler().start()
    fault = FaultInjector()
    try:
        with GpuLock("stage" if c.gpu_lock == "stage" else "none"):
            stage_ev("fusion", "progress", 0.01, "GPU lock acquired" if c.gpu_lock == "stage" else "start")
            bt = _blocks_module() if mode in ("blocks", "auto") else None
            mono = None
            if mode in ("monolithic", "auto"):
                cnt = _decision_counts(c, fcfg)
                mono = float(B.DEFAULT_MODEL.predict_monolithic(cnt["blocks"], cnt["frame_blocks_mean"]))
                decision.update({"monolithic_predicted_mib": round(mono, 1), "total_blocks": cnt["blocks"], "frame_blocks_max": cnt["frame_blocks_max"],
                                 "frame_blocks_mean": round(cnt["frame_blocks_mean"], 1), "decision_pass_s": cnt["seconds"]})
            first = "blocks"
            if mode == "blocks":
                if bt is None:
                    raise PipelineError("fusion_mode=blocks requested but p15.blocktsdf is not available", code="other", stage="fusion")
                decision.update({"path": "blocks", "reason": "fusion_mode=blocks requested"})
            elif mode == "monolithic":
                first = "monolithic"
                decision.update({"path": "monolithic", "predicted_peak_mib": round(mono, 1), "reason": "fusion_mode=monolithic requested"})
                if mono > budget:
                    raise VoxelBudgetError(f"requested voxel {p['voxel'] * 1000:g} mm: the monolithic TSDF is predicted to peak at {mono:.0f} MiB "
                                           f"> GPU budget {budget:.0f} MiB; refusing to coarsen the voxel",
                                           suggestion=f"单体 TSDF 预测峰值 {mono:.0f} MiB 超过预算 {budget:.0f} MiB。" + SUGGESTIONS["voxel_budget"])
            else:                                   # auto
                if mono <= budget:
                    first = "monolithic"
                    decision.update({"path": "monolithic", "predicted_peak_mib": round(mono, 1),
                                     "reason": f"monolithic peak predicted {mono:.0f} MiB <= budget {budget:.0f} MiB"})
                elif bt is None:
                    raise VoxelBudgetError(f"requested voxel {p['voxel'] * 1000:g} mm: monolithic peak predicted {mono:.0f} MiB > budget {budget:.0f} MiB "
                                           f"and block-wise fusion (p15.blocktsdf) is not available", suggestion=SUGGESTIONS["voxel_budget"])
                else:
                    decision.update({"path": "blocks", "reason": f"monolithic peak predicted {mono:.0f} MiB > budget {budget:.0f} MiB -> block-wise fusion"})
            c.log(f"fusion: path {decision['path']} ({decision['reason']})")
            stage_smp.mark("decision")
            seq = attempt_sequence(mode, first, float(budget))
            if bt is None:
                seq = [x for x in seq if x[0] == "monolithic"][:1] or seq[:1]
            nseq = len(seq)
            last_budget, last_peak = float(budget), None
            for i, (path, bud) in enumerate(seq, 1):
                if bud is None:                                  # retry budget: smaller than whatever just failed
                    ref = min(last_budget, last_peak) if last_peak else last_budget
                    bud = max(RETRY_BUDGET_FLOOR, RETRY_BUDGET_FACTOR * ref)
                att = {"attempt": i, "path": path, "budget_mib": round(float(bud), 1), "outcome": None, "reason": None, "gpu_peak_mib": None,
                       "predicted_peak_mib": None, "seconds": None}
                attempts.append(att)
                if i > 1:
                    decision["retried"] = True
                    c.log(f"fusion: attempt {i}/{nseq}: {path} with unit budget {bud:.0f} MiB (voxel unchanged)")
                    stage_ev("fusion", "progress", 0.03, f"retry {i - 1}: {path}, budget {bud:.0f} MiB")
                a_smp = gpupeak.TreeGpuSampler().start()
                t_att = time.time()
                restore_fault = fault.arm(i, tsdf)
                c.smp = a_smp
                try:
                    if path == "blocks":
                        dscratch = decision if i == 1 else {}            # the decision records the FIRST choice; retries are described by attempts[]
                        frep = _fuse_blocks_checked(c, fcfg, bt, bud, p["block_size_m"] or None, dscratch, att)
                    else:
                        att["predicted_peak_mib"] = round(mono, 1)
                        restore = _fusion_progress_hooks(tsdf, c)
                        try:
                            frep = tsdf.fuse_session(c.ex, c.tcsv, c.out, fcfg, log=c.log)
                        finally:
                            restore()
                    att["outcome"] = "ok"; used = path
                except BaseException as e:
                    if isinstance(e, (KeyboardInterrupt, SystemExit)):
                        raise
                    oom = is_gpu_oom(e)
                    att["outcome"] = "oom" if oom else ("not_fit" if isinstance(e, VoxelBudgetError) else "failed")
                    att["reason"] = f"{type(e).__name__}: {str(e)[:300]}"
                    c.log(f"fusion: attempt {i} ({path}, budget {bud:.0f} MiB) {att['outcome']}: {att['reason']}")
                    if oom: print("WARN GPU: CUDA out of memory in the fusion stage", flush=True)
                    if (not oom and not (isinstance(e, VoxelBudgetError) and i > 1)) or i == nseq:
                        if oom:
                            raise PipelineError(
                                f"GPU out of memory in the fusion stage after {i} attempt(s) ({', '.join(a['path'] + '@' + str(int(a['budget_mib'])) + ' MiB' for a in attempts)}); "
                                f"voxel {p['voxel'] * 1000:g} mm was NOT changed. Last error: {att['reason']}", code="gpu_oom", suggestion=SUGGESTIONS["gpu_oom"], stage="fusion") from e
                        raise
                    if not oom:                                  # retry budget cannot fit a unit: the memory shortage is the root cause
                        raise PipelineError(
                            f"GPU out of memory in attempt {i - 1} and the reduced retry budget {bud:.0f} MiB cannot hold a unit at voxel {p['voxel'] * 1000:g} mm "
                            f"({str(e)[:200]}); voxel NOT changed.", code="gpu_oom", suggestion=SUGGESTIONS["gpu_oom"], stage="fusion") from e
                    frep = None
                    shutil.rmtree(c.out / "bt_tmp", ignore_errors=True)
                finally:
                    restore_fault()
                    c.smp = None
                    pk = a_smp.stop()
                    att["gpu_peak_mib"] = round(pk, 1) if a_smp.samples else None
                    att["gpu_phase_peaks_mib"] = dict(a_smp.phases) or None
                    att["seconds"] = round(time.time() - t_att, 2)
                    stage_smp.mark(f"attempt{i}")
                    last_budget, last_peak = float(bud), pk or None
                if att["outcome"] != "ok":
                    # must run OUTSIDE the try/except/finally: while the handler's exception (its traceback keeps the failed TSDF alive) is still
                    # referenced, release_cache() frees nothing (measured: 922 MiB held inside the finally, 506 MiB right after the statement)
                    _free_gpu()
                    try:
                        from .bt_gpu import process_gpu_mib
                        att["gpu_held_after_release_mib"] = round(process_gpu_mib() or 0.0, 1)
                    except Exception:
                        pass
                if att["outcome"] == "ok":
                    break
    finally:
        stage_smp.stop()
        shutil.rmtree(c.out / "bt_cache", ignore_errors=True)
        c.bt_src = None
    c.rep["fusion"] = {k: v for k, v in frep.items() if not k.startswith("_")}
    c.rep["fusion_mode_used"] = used
    c.timings["fusion_s"] = time.time() - t0
    c.voxel_used = c.rep["fusion"].get("voxel_used", p["voxel"])
    if abs(c.voxel_used - p["voxel"]) > 1e-9:       # defence in depth: must never happen (auto_voxel is off)
        raise VoxelBudgetError(f"internal: fusion used voxel {c.voxel_used} != requested {p['voxel']}")
    fu = c.rep["fusion"]
    final = attempts[-1]
    ph = stage_smp.phases
    peak = max([v for v in (ph.get("decision"), final.get("gpu_peak_mib")) if v is not None] or [None]) if (ph or final.get("gpu_peak_mib") is not None) else None
    fp["actual"] = {"path": used, "voxel_m": c.voxel_used, "voxel_changed": False, "gpu_peak_mib": peak,
                    "gpu_peak_source": "pipeline " + gpupeak.DEFINITION + " (decision pass + final attempt; the job-level sampler may raise it)",
                    "gpu_peak_stage_mib": round(stage_smp.peak_mib, 1), "gpu_phase_peaks_mib": dict(ph),
                    "gpu_peak_self_mib": fu.get("gpu_mem_this_process_mib_peak"),
                    "gpu_peak_self_note": "secondary: the fusion code's own meter (p14: every 50 frames, misses the extraction peak; p15: starts after planning) - not comparable to budgets",
                    "retries": len(attempts) - 1,
                    "host_peak_rss_mib": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1), "frames": fu.get("frames_integrated"),
                    "points": fu.get("points"), "triangles": fu.get("mesh_triangles"), "seconds": round(time.time() - t0, 2)}
    return {"mode": used, "points": fu.get("points"), "triangles": fu.get("mesh_triangles"),
            "voxel_used": c.voxel_used, "frames": fu.get("frames_integrated"), "gpu_peak_mib": peak, "retries": len(attempts) - 1}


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
    if p["export_glb"] and c.phase != "core":
        stage_ev("assets", "progress", 0.82, "GLB")
        mv = assets.mesh_variants(c.out); src = mv.get("clean") or mv.get("original")
        if src is not None:
            m = plyio.read_mesh(src)
            nrm = m["nrm"] if m["nrm"] is not None else assets.vertex_normals(m["xyz"], m["faces"])
            exports.write_glb(c.out / "map.glb", m["xyz"], m["rgb"], nrm, m["faces"], yup=True)
            c.rep["glb"] = {"ok": True, "bytes": (c.out / "map.glb").stat().st_size, "triangles": int(m["tri"]), "source": src.name,
                            "frame": "glTF y-up (VIO world z-up rotated: x,z,-y)", "decimated": False}
    if (p["export_viewer_html"] or p["export_figures"]) and c.phase != "core":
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
    if c.ex is None:
        raise PipelineError("evaluate needs the ingest cache of the dataset (work dir) which is missing", stage="evaluate")
    c.rep["map_quality"] = geomq.evaluate_map(c.out / "map.ply", session=(c.ex, c.tcsv))
    c.timings["evaluation_s"] = time.time() - t0
    return {"s": round(c.timings["evaluation_s"], 1)}


FUNCS = {"ingest": st_ingest, "trajectory": st_trajectory, "fusion": st_fusion, "mesh_post": st_mesh_post, "assets": st_assets, "evaluate": st_evaluate}


def write_report(c: Ctx, final=False):
    if c.phase == "post":
        c.rep["timings_s"] = {**(c.rep.get("timings_s") or {}), **c.timings, **({"post_total_s": time.time() - c.t_all} if final else {})}
    else:
        c.rep["timings_s"] = {**c.timings, **({"total_s": time.time() - c.t_all} if final else {})}
    c.rep["phases_done"] = sorted(set(c.rep.get("phases_done", [])) | ({"core"} if c.phase in ("core", "all") else {"post"} if c.phase == "post" else set()) | ({"post"} if c.phase == "all" else set()))
    if c.phase != "post":
        c.rep["peak_rss_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    else:
        c.rep["post_peak_rss_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    c.rep["outputs"] = {f: str(c.out / f) for f in ("map.pcd", "map.ply", "mesh.ply", "mesh_clean.ply", "mesh_lod1.ply", "mesh_lod2.ply", "map.glb", "trajectory.tum",
                                                    "mesh_quality.json", "viewer.html") if (c.out / f).exists()}
    c.rep["accuracy_note"] = ("No ground truth / measured reference exists in the session: all quality numbers are relative or self-consistency "
                              "figures; scale is metric only as far as VIO (IMU) and the depth calibration are.")
    (c.out / "mapping_report.json").write_text(json.dumps(c.rep, indent=1, default=_json_default))


def _prepare_post(c: Ctx):
    """Post phase: continue from a finished core in c.out (report, trajectory, ingest cache)."""
    rp = c.out / "mapping_report.json"
    if not rp.exists() or not (c.out / "mesh.ply").exists() and not (c.out / "map.ply").exists():
        raise PipelineError("post-processing needs a finished core reconstruction (mapping_report.json + map.ply/mesh.ply) in the run dir", stage="mesh_post")
    c.rep = json.loads(rp.read_text())
    c.rep["params"] = {**(c.rep.get("params") or {}), **c.params}
    c.tcsv = c.out / "trajectory.csv"
    c.voxel_used = (c.rep.get("fusion") or {}).get("voxel_used", c.params["voxel"])
    c.ex = None; c.T_ = None
    try:
        from ..extract import Extracted
        if (c.work / "extracted").exists():
            c.ex = Extracted(c.work)
    except Exception as e:
        c.log(f"post: ingest cache not available ({type(e).__name__}: {e}); evaluate will be skipped")
    if c.params["export_viewer_html"]:
        from ..slam import pipeline as sp
        c.T_ = sp.read_trajectory_csv(c.tcsv)[1]


def run(session_dir, out_dir, work_dir, params: dict | None = None, gpu_lock: str = "none", log=print, phase: str = "all") -> dict:
    if phase not in PHASE_STAGES:
        raise PipelineError(f"phase must be one of {list(PHASE_STAGES)}")
    p = P.validate(params or {})
    raw = Path(session_dir).resolve(); out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    work = Path(work_dir); work.mkdir(parents=True, exist_ok=True)
    c = Ctx(); c.raw, c.out, c.work, c.params, c.log, c.gpu_lock, c.phase = raw, out, work, p, log, gpu_lock, phase
    c.t_all = time.time(); c.timings = {}; c.p14_plan = None
    c.rep = {"tool": "insight_mapping.p15.pipeline", "session": str(raw), "session_id": raw.name, "route": p["route"], "voxel_m": p["voxel"], "params": p}
    emit(ev="started", pid=__import__("os").getpid(), phase=phase)
    if phase == "post":
        _prepare_post(c)
    summary = {}
    for name in PHASE_STAGES[phase]:
        t0 = time.time()
        stage_ev(name, "start", 0.0)
        try:
            if phase == "post" and name == "evaluate" and c.ex is None and p["evaluate"]:
                r = "skipped:no ingest cache"
            else:
                r = FUNCS[name](c)
        except BaseException as e:
            tb = traceback.format_exc()
            print(tb, flush=True)
            msg = f"{type(e).__name__}: {e}"
            stage_ev(name, "failed", None, msg)
            c.timings[f"{name}_failed_s"] = time.time() - t0
            try: write_report(c)
            except Exception: pass
            if isinstance(e, KeyboardInterrupt): raise
            code = getattr(e, "code", None) or classify_error(msg)
            raise PipelineError(f"stage {name} failed: {msg}", code=code, suggestion=getattr(e, "suggestion", None) or SUGGESTIONS.get(code), stage=name) from e
        if isinstance(r, str) and r.startswith("skipped"):
            stage_ev(name, "skipped", 1.0, r.split(":", 1)[1] if ":" in r else "")
        else:
            stage_ev(name, "done", 1.0, "", {**(r if isinstance(r, dict) else {}), "elapsed_s": round(time.time() - t0, 2)})
            if name == "fusion": summary = r
            if name == "fusion": write_report(c)             # light report right after fusion (the run is already usable)
    write_report(c, final=True)
    fu = c.rep.get("fusion", {})
    res = {"phase": phase, "points": fu.get("points"), "triangles": fu.get("mesh_triangles"), "voxel_m": c.voxel_used, "fusion_mode": c.rep.get("fusion_mode_used"),
           "timings_s": c.rep["timings_s"], "peak_rss_mib": c.rep.get("peak_rss_mib"), "fusion_path": c.rep.get("fusion_path")}
    emit(ev="done", summary=res)
    log(f"pipeline[{phase}]: done in {time.time() - c.t_all:.0f}s -> {out}")
    return c.rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session"); ap.add_argument("--out", required=True); ap.add_argument("--work", required=True)
    ap.add_argument("--params", help="JSON file with parameters (missing keys = defaults)")
    ap.add_argument("--gpu-lock", choices=["stage", "none"], default="none", help="take flock /tmp/p15_gpu.lock around the fusion stage (use 'none' when the whole command is wrapped by flock)")
    ap.add_argument("--phase", choices=list(PHASE_STAGES), default="all", help="core = ingest/trajectory/fusion/assets (original LODs, viewable); post = mesh_post/assets/evaluate; all = legacy single pass")
    a = ap.parse_args(argv)
    prm = json.loads(Path(a.params).read_text()) if a.params else {}
    try:
        run(a.session, a.out, a.work, prm, a.gpu_lock, phase=a.phase)
    except (PipelineError, P.ParamError) as e:
        print(f"pipeline FAILED: {e}", flush=True)
        emit(ev="failed", error=str(e), code=getattr(e, "code", None), suggestion=getattr(e, "suggestion", None), stage=getattr(e, "stage", None)); sys.exit(1)


if __name__ == "__main__":
    main()
