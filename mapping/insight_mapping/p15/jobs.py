"""Job manager: one pipeline subprocess per job (own process group), single in-process GPU queue + `flock /tmp/p15_gpu.lock`,
state persisted in run.json, @@EVENT parsing -> stages / progress / ETA, log capture into the unified log bus."""
from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

from collections import deque

from . import gpupeak
from . import monitor as mon_mod
from .pipeline import CORE_STAGES, EVENT, POST_STAGES, STAGES, SUGGESTIONS, classify_error
from .runs import atomic_json

LOCK_PATH = "/tmp/p15_gpu.lock"
MAPPING_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_W = {"ingest": 0.08, "trajectory": 0.17, "fusion": 0.50, "mesh_post": 0.45, "assets": 0.10, "evaluate": 0.25}
POST_KEYS = ("mesh_post", "mesh_clean_small", "mesh_floater_area_m2", "mesh_remove_degenerate", "mesh_fill_holes", "mesh_smooth_iterations",
             "mesh_lod1_triangles", "mesh_lod2_triangles", "evaluate", "export_glb", "export_viewer_html", "export_figures")


def needs_post(params: dict) -> bool:
    """True when the parameters ask for anything the POST phase does (otherwise the finished core IS the final result)."""
    return bool(params.get("mesh_post") or params.get("evaluate") or params.get("export_glb") or params.get("export_viewer_html") or params.get("export_figures"))


class GpuSampler(threading.Thread):
    """0.5 s nvidia-smi sampling while a core job runs: per-pid memory summed over the job's process tree (falls back to the whole-GPU delta
    when per-pid numbers are unavailable, e.g. WSL / container namespaces) + tree RSS."""

    def __init__(self, pid):
        super().__init__(daemon=True, name="p15-gpusampler")
        self.pid = pid; self.stop_ev = threading.Event()
        g = mon_mod.gpu_query()
        self.base = g["mem_used_mib"] if g else None
        self.peak_pid = None; self.peak_total = None; self.peak_rss = 0.0; self.seen_pid = False; self.samples = 0

    def run(self):
        import psutil
        while not self.stop_ev.is_set():
            try:
                pids = mon_mod.tree_pids(self.pid)
                apps = mon_mod.gpu_apps() if pids else {}
                mine = [apps[q] for q in pids if q in apps]
                if mine:
                    self.seen_pid = True
                    self.peak_pid = max(self.peak_pid or 0.0, float(sum(mine)))
                g = mon_mod.gpu_query()
                if g and g["mem_used_mib"] is not None:
                    self.peak_total = max(self.peak_total or 0.0, g["mem_used_mib"])
                rss = 0
                for q in pids:
                    try: rss += psutil.Process(q).memory_info().rss
                    except Exception: pass
                self.peak_rss = max(self.peak_rss, rss / 2 ** 20)
                self.samples += 1
            except Exception:
                pass
            self.stop_ev.wait(0.5)

    def result(self) -> dict:
        d = {"host_peak_rss_mib": round(self.peak_rss, 1) or None, "samples": self.samples}
        if self.seen_pid and self.peak_pid:
            d.update(gpu_peak_mib=round(self.peak_pid, 1), gpu_peak_source="job-level " + gpupeak.DEFINITION + " (nvidia-smi, 0.5 s)", gpu_peak_kind="per_pid_tree")
        elif self.peak_total is not None and self.base is not None and self.peak_total - self.base > 50:
            d.update(gpu_peak_mib=round(max(self.peak_total - self.base, 0.0), 1),
                     gpu_peak_source="nvidia-smi whole-GPU delta (peak used - used at job start; per-pid memory not reported on this host; includes other users' changes)",
                     gpu_peak_kind="device_delta")
        return d
OOM_RE = re.compile(r"out of memory|cuda error|cudaerror|CUDA_ERROR|bad_alloc|std::bad_alloc|Cannot allocate memory|MemoryError", re.I)


def iso(t=None):
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(t or time.time()))


def versions() -> dict:
    v = {"python": sys.version.split()[0], "p15": "1.0"}
    try:
        import numpy, open3d, flask
        v.update(numpy=numpy.__version__, open3d=open3d.__version__)
        from importlib.metadata import version
        v["flask"] = version("flask")
    except Exception:
        pass
    try:
        v["git"] = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, timeout=5, cwd=MAPPING_ROOT).stdout.strip() or None
    except Exception:
        pass
    return v


def _env() -> dict:
    """Environment with ROS 2 sourced (rclpy is needed by the bag reader), as scripts/env.sh does."""
    env = dict(os.environ)
    sh = MAPPING_ROOT / "scripts" / "env.sh"
    if sh.exists():
        try:
            out = subprocess.run(["bash", "-c", f'source "{sh}" >/dev/null 2>&1; env -0'], capture_output=True, timeout=30).stdout
            for kv in out.split(b"\0"):
                if b"=" in kv:
                    k, v = kv.decode(errors="replace").split("=", 1)
                    if k not in ("_", "SHLVL", "PWD", "OLDPWD"): env[k] = v
        except Exception:
            pass
    env["PYTHONUNBUFFERED"] = "1"
    return env


class JobManager:
    def __init__(self, cfg, store, bus, monitor):
        self.cfg, self.store, self.bus, self.mon = cfg, store, bus, monitor
        self._cv = threading.Condition()
        self._queue: list[str] = []
        self._pqueue: list[str] = []          # post jobs: own worker, run concurrently with the (GPU) core job
        self.jobs: dict[str, dict] = {}
        self._procs: dict[str, subprocess.Popen] = {}
        self._cancel: set[str] = set()
        self._env = None
        self._running_pid = None
        monitor.job_pid_fn = lambda: self._running_pid
        self._stop = False
        self._worker = threading.Thread(target=self._loop, daemon=True, name="p15-jobs")
        self._worker.start()
        self._pworker = threading.Thread(target=self._loop, args=(True,), daemon=True, name="p15-post-jobs")
        self._pworker.start()
        import atexit
        atexit.register(self.shutdown)

    # ------------------------------------------------------------------ public API
    def _new_job(self, rid, dataset, params, tag, kind) -> dict:
        names = CORE_STAGES if kind == "recon" else POST_STAGES
        stages = [{"name": n, "state": "pending", "progress": 0.0, "elapsed_s": 0.0, "msg": ""} for n in names]
        return {"job_id": "job_" + uuid.uuid4().hex[:10], "run_id": rid, "dataset": dataset, "tag": tag, "kind": kind, "phase": "core" if kind == "recon" else "post",
                "viewable": False, "state": "queued", "stage": None, "stages": stages, "progress": 0.0, "eta_s": None, "created": iso(), "started": None,
                "finished": None, "error": None, "failure": None, "params": params, "waiting_gpu": False, "pid": None, "summary": None,
                "post_job": None, "parent_job": None, "_tail": deque(maxlen=40)}

    def submit(self, dataset: str, params: dict, tag: str | None = None) -> dict:
        rid = self.store.new_run_id(dataset, tag)
        rd = self.store.runs_dir / rid; rd.mkdir(parents=True)
        job = self._new_job(rid, dataset, params, tag, "recon")
        jid = job["job_id"]
        self.jobs[jid] = job
        atomic_json(rd / "pipeline_params.json", params)
        self._persist(job, force=True, extra={"versions": versions()})
        self.bus.info("server", f"job {jid} queued for dataset {dataset} (run {rid}, mode {params.get('mode')})", run=rid)
        with self._cv:
            self._queue.append(jid); self._cv.notify_all()
        self._emit(job, force=True)
        self.bus.publish_event("run", {"run_id": rid, "state": "queued", "viewable": False, "post_state": "none"})
        return {"job_id": jid, "run_id": rid}

    def submit_post(self, rid: str, options: dict | None = None, auto=False) -> dict:
        """Queue the POST phase (mesh_post, assets, evaluate, exports) of a run whose core is finished.  ValueError -> HTTP 409/400."""
        from . import params as P
        run = self.store.get(rid)
        if run is None or run.readonly:
            raise ValueError("unknown or read-only run")
        rj = self.store.read_run_json(run)
        if rj.get("state") not in ("core_done", "done"):
            raise PermissionError(f"core reconstruction of {rid} is not finished (state {rj.get('state')})")
        if self.run_active(rid):
            raise PermissionError(f"run {rid} already has an active job")
        bad = [k for k in (options or {}) if k not in POST_KEYS]
        if bad:
            raise ValueError(f"unsupported post option(s): {bad} (allowed: {list(POST_KEYS)})")
        base = dict(rj.get("params") or {})
        opts = dict(options or {})
        if not auto:                                           # manual button: do something useful even after a `fast` run
            opts.setdefault("mesh_post", True); opts.setdefault("evaluate", True)
        params = P.validate({**base, **opts})
        job = self._new_job(rid, rj.get("dataset_id"), params, rj.get("tag"), "post")
        job["parent_job"] = rj.get("job_id"); job["options"] = opts
        jid = job["job_id"]
        self.jobs[jid] = job
        atomic_json(run.dir / "post_params.json", params)
        parent = self.jobs.get(rj.get("job_id"))
        if parent: parent["post_job"] = jid
        self._persist(job, force=True)
        self.bus.info("server", f"post job {jid} queued for run {rid}" + (" (auto)" if auto else ""), run=rid)
        with self._cv:
            self._pqueue.append(jid); self._cv.notify_all()
        self._emit(job, force=True)
        self._run_event(rid)
        return {"job_id": jid, "run_id": rid}

    def _run_event(self, rid):
        run = self.store.get(rid)
        if run is None: return
        rj = self.store.read_run_json(run)
        post = rj.get("post") or {}
        self.bus.publish_event("run", {"run_id": rid, "state": rj.get("state"), "viewable": rj.get("state") in ("core_done", "done"),
                                       "post_state": post.get("state") or "none"})

    def _post_of(self, j) -> dict:
        if j["kind"] != "recon": return None
        pj = self.jobs.get(j.get("post_job") or "")
        if pj: return {"state": pj["state"], "job_id": pj["job_id"]}
        run = self.store.get(j["run_id"])
        post = (self.store.read_run_json(run).get("post") or {}) if run else {}
        return {"state": post.get("state") or "none", "job_id": post.get("job_id")}

    def _public(self, j, with_params=False) -> dict:
        d = {k: j.get(k) for k in ("job_id", "run_id", "dataset", "tag", "kind", "phase", "viewable", "state", "stage", "stages", "progress", "eta_s", "created",
                                    "started", "finished", "error", "failure", "waiting_gpu", "summary", "parent_job")}
        d["stages"] = [{k: v for k, v in s.items() if not k.startswith("_")} for s in (d.get("stages") or [])]   # no internal timers in the API
        d["mode"] = (j.get("params") or {}).get("mode")
        d["post"] = self._post_of(j)
        d["queue_pos"] = ((self._queue.index(j["job_id"]) + 1) if j["job_id"] in self._queue else
                          (self._pqueue.index(j["job_id"]) + 1) if j["job_id"] in self._pqueue else None)
        if with_params: d["params"] = j.get("params")
        return d

    def list(self) -> list[dict]:
        live = [self._public(j) for j in sorted(self.jobs.values(), key=lambda j: j["created"], reverse=True)]
        seen = {j["job_id"] for j in live}
        for rid in self.store.all_ids()[:200]:
            run = self.store.get(rid)
            if run is None or run.readonly: continue
            rj = self.store.read_run_json(run)
            for d in self._from_run_json(rj, jobs_of=True):
                if d["job_id"] and d["job_id"] not in seen:
                    live.append(d); seen.add(d["job_id"])
        return live

    def _from_run_json(self, rj, with_params=False, jobs_of=False):
        st = rj.get("state"); jst = "done" if st in ("core_done", "done") else st
        post = rj.get("post") or {}
        d = {"job_id": rj.get("job_id"), "run_id": rj.get("run_id"), "dataset": rj.get("dataset_id"), "tag": rj.get("tag"), "kind": "recon", "phase": "core",
             "viewable": st in ("core_done", "done"), "mode": (rj.get("params") or {}).get("mode"), "state": jst,
             "stage": rj.get("stage"), "stages": rj.get("stages", []), "progress": rj.get("progress", 1.0 if jst == "done" else 0.0), "eta_s": None,
             "created": rj.get("created"), "started": rj.get("started"), "finished": rj.get("finished"), "error": rj.get("error"), "failure": rj.get("failure"),
             "waiting_gpu": False, "summary": rj.get("summary"), "queue_pos": None, "parent_job": None,
             "post": {"state": post.get("state") or "none", "job_id": post.get("job_id")}}
        if with_params: d["params"] = rj.get("params")
        if not jobs_of:
            return d
        out = [d]
        if post.get("job_id"):
            out.append({**d, "job_id": post["job_id"], "kind": "post", "phase": "post", "state": post.get("state"), "stage": post.get("stage"),
                        "stages": post.get("stages", []), "progress": post.get("progress", 0.0), "created": post.get("created") or rj.get("finished"),
                        "started": post.get("started"), "finished": post.get("finished"), "error": post.get("error"), "failure": post.get("failure"),
                        "summary": post.get("summary"), "parent_job": rj.get("job_id"), "post": None})
        return out

    def get(self, jid: str, with_params=False) -> dict | None:
        j = self.jobs.get(jid)
        if j: return self._public(j, with_params)
        for rid in self.store.all_ids():
            run = self.store.get(rid)
            if run and not run.readonly:
                rj = self.store.read_run_json(run)
                for d in self._from_run_json(rj, with_params, jobs_of=True):
                    if d["job_id"] == jid: return d
        return None

    def run_active(self, rid: str) -> bool:
        return any(j["run_id"] == rid and j["state"] in ("queued", "running") for j in self.jobs.values())

    def cancel(self, jid: str) -> bool:
        j = self.jobs.get(jid)
        if not j or j["state"] not in ("queued", "running"):
            return False
        self._cancel.add(jid)
        if j["state"] == "queued" and (jid in self._queue or jid in self._pqueue) and j["pid"] is None:
            with self._cv:
                if jid in self._queue: self._queue.remove(jid)
                if jid in self._pqueue: self._pqueue.remove(jid)
            self._cancel.discard(jid)
            self._finish(j, "cancelled", "cancelled by user")
            return True
        self.bus.warn("server", f"cancel requested for job {jid}", run=j["run_id"])
        self._kill(jid)
        return True

    def shutdown(self):
        self._stop = True
        for jid, p in list(self._procs.items()):
            j = self.jobs.get(jid)
            self._kill(jid, grace=1.0)
            if j and j["state"] in ("queued", "running"):
                j["state"] = "failed"; j["error"] = "interrupted"; j["finished"] = iso()
                try: j["failure"] = self._failure(j, "interrupted")
                except Exception: pass
                try: self._persist(j, force=True)
                except Exception: pass

    # ------------------------------------------------------------------ internals
    def _kill(self, jid, grace=4.0):
        p = self._procs.get(jid)
        if not p or p.poll() is not None: return
        try:
            pg = os.getpgid(p.pid)
            os.killpg(pg, signal.SIGTERM)
        except Exception:
            return
        def esc():
            t0 = time.time()
            while time.time() - t0 < grace and p.poll() is None: time.sleep(0.1)
            if p.poll() is None:
                try: os.killpg(pg, signal.SIGKILL)
                except Exception: pass
        threading.Thread(target=esc, daemon=True).start()

    def _run_state(self, j) -> str:
        if j["kind"] == "recon" and j["state"] == "done":
            return "core_done" if needs_post(j["params"]) else "done"
        return j["state"]

    def _persist(self, j, force=False, extra=None):
        now = time.time()
        if not force and now - j.get("_persisted", 0) < 2.0:
            return
        j["_persisted"] = now
        try:
            if j["kind"] == "post":
                post = {"job_id": j["job_id"], "state": j["state"], "stage": j["stage"], "stages": j["stages"], "progress": round(j["progress"], 4),
                        "created": j["created"], "started": j["started"], "finished": j["finished"], "error": j["error"], "failure": j["failure"],
                        "options": j.get("options"), "summary": j.get("summary"), "pid": j.get("pid")}
                upd = {"post": post}
                if j["state"] == "done": upd["state"] = "done"
                self.store.update_run_json(j["run_id"], **upd)
                return
            d = {"run_id": j["run_id"], "dataset_id": j["dataset"], "params": j["params"], "state": self._run_state(j), "created": j["created"], "started": j["started"],
                 "finished": j["finished"], "job_id": j["job_id"], "tag": j["tag"], "stage": j["stage"], "stages": j["stages"], "progress": round(j["progress"], 4),
                 "error": j["error"], "failure": j["failure"], "pid": j.get("pid"), "summary": j.get("summary"), "resources": j.get("resources"),
                 "viewable": bool(j["viewable"]), "phase": "core", "post_needed": needs_post(j["params"])}
            if extra: d.update(extra)
            self.store.update_run_json(j["run_id"], **d)
        except KeyError:
            pass

    def _emit(self, j, force=False):
        now = time.time()
        if not force and now - j.get("_emitted", 0) < 0.25:
            return
        j["_emitted"] = now
        self.bus.publish_event("job", self._public(j))

    def _expected(self, dataset: str) -> dict:
        """Stage durations of the newest finished run of the dataset (for ETA); {} if none."""
        best, bt = None, ""
        for rid in self.store.all_ids()[:100]:
            run = self.store.get(rid)
            if not run or run.readonly: continue
            rj = self.store.read_run_json(run)
            if rj.get("dataset_id") == dataset and rj.get("state") in ("done", "core_done") and (rj.get("finished") or "") > bt:
                best, bt = rj, rj.get("finished") or ""
        if not best: return {}
        return {s["name"]: s.get("elapsed_s", 0.0) for s in best.get("stages", []) if s.get("state") == "done"}

    def _recompute(self, j):
        exp = j.get("_exp") or {}
        sts = [s for s in j["stages"] if s["state"] != "skipped"]
        hist = {s["name"]: max(exp.get(s["name"], 0.0), 0.0) for s in sts}
        use_hist = bool(exp) and sum(hist.values()) > 0
        w = {s["name"]: (max(hist[s["name"]], 0.5) if use_hist else DEFAULT_W[s["name"]]) for s in sts}
        tot = sum(w.values()) or 1.0
        prog = sum(w[s["name"]] * (1.0 if s["state"] == "done" else s["progress"] if s["state"] == "running" else 0.0) for s in sts) / tot
        j["progress"] = max(j["progress"], min(prog, 0.999)) if j["state"] == "running" else prog
        eta = None
        if use_hist and j["state"] == "running":
            eta = 0.0
            for s in sts:
                if s["state"] == "done": continue
                if s["state"] == "running":
                    p = s["progress"]
                    if p > 0.05 and s["elapsed_s"] > 2: eta += s["elapsed_s"] * (1 - p) / p
                    else: eta += max(hist[s["name"]] - s["elapsed_s"], 0.0)
                else:
                    eta += hist[s["name"]]
        elif j["state"] == "running":
            s = next((s for s in sts if s["state"] == "running"), None)
            if s and s["progress"] > 0.05 and s["elapsed_s"] > 2 and prog > 0.02:
                el = time.time() - (j.get("_t0") or time.time())
                eta = el * (1 - prog) / prog
        j["eta_s"] = None if eta is None else round(eta, 1)

    def _loop(self, post=False):
        q = self._pqueue if post else self._queue
        while not self._stop:
            with self._cv:
                while not q and not self._stop: self._cv.wait(1.0)
                if self._stop: return
                jid = q.pop(0)
            j = self.jobs.get(jid)
            if j is None or jid in self._cancel and j["state"] != "queued":
                continue
            try:
                self._run_job(j)
            except Exception as e:
                import traceback
                self.bus.error("server", f"job runner crashed: {e}\n{traceback.format_exc()[-1200:]}", run=j["run_id"])
                self._finish(j, "failed", f"runner error: {e}")

    def _failure(self, j, error) -> dict:
        tail = [l[:400] for l in list(j.get("_tail") or [])]
        fe = j.get("_fail_ev") or {}
        stage = fe.get("stage") or next((s["name"] for s in j["stages"] if s["state"] == "failed"), None) or j.get("stage")
        code = fe.get("code")
        txt = (error or "") + "\n" + "\n".join(tail[-15:])
        if not code:
            code = "interrupted" if error == "interrupted" else classify_error(txt)
        # last error lines: the end of the traceback / ERROR lines are the most useful; fall back to the last output lines
        err_lines = [l for l in tail if re.match(r"^\s*(Traceback|File |\w*(Error|Exception)\b|pipeline FAILED|WARN|ERROR)", l) or OOM_RE.search(l)]
        last = (tail[-12:] if len(err_lines) < 2 else (err_lines[-12:] if len(tail) > 12 else tail))
        return {"stage": stage, "message": error, "last_lines": last, "suggestion": fe.get("suggestion") or SUGGESTIONS.get(code, SUGGESTIONS["other"]), "code": code}

    def _finish(self, j, state, error=None):
        j["state"] = state; j["error"] = error; j["finished"] = iso(); j["pid"] = None; j["waiting_gpu"] = False
        for s in j["stages"]:
            if s["state"] == "running": s["state"] = "cancelled" if state == "cancelled" else "failed"
        if state == "done": j["progress"] = 1.0; j["eta_s"] = 0.0
        else: j["eta_s"] = None
        j["failure"] = self._failure(j, error) if state == "failed" else None
        if state == "done" and j["kind"] == "recon":
            j["viewable"] = True
            self._patch_report(j)
        if j["kind"] == "post" and state != "done":
            self._cleanup_post(j)
        self._persist(j, force=True)
        self._emit(j, force=True)
        lvl = "INFO" if state == "done" else "WARN" if state == "cancelled" else "ERROR"
        self.bus.log(lvl, "server", f"{j['kind']} job {j['job_id']} {state}" + (f": {error}" if error else "") +
                     (" — viewable (core finished)" if j["kind"] == "recon" and state == "done" else ""), run=j["run_id"])
        if j["failure"]:
            f = j["failure"]
            self.bus.log("ERROR", "server", f"failure in stage {f['stage']} [{f['code']}]: {f['suggestion']}", run=j["run_id"], stage=f["stage"])
        pj = None
        if j["kind"] == "recon" and state == "done" and j["params"].get("auto_post") and needs_post(j["params"]):
            try:
                pj = self.submit_post(j["run_id"], {}, auto=True)
            except Exception as e:
                self.bus.warn("server", f"automatic post-processing could not be queued: {e}", run=j["run_id"])
        if not self.run_active(j["run_id"]):
            self.bus.close_run(j["run_id"])
        self._run_event(j["run_id"])

    def _patch_report(self, j):
        """Core finished: put the job-tree measurements (nvidia-smi sampling) into mapping_report.json fusion_path.actual."""
        res = j.get("_gpu") or {}
        run = self.store.get(j["run_id"])
        if run is None: return
        p = run.dir / "mapping_report.json"
        try:
            rep = json.loads(p.read_text())
            act = ((rep.get("fusion_path") or {}).get("actual"))
            if act is not None:
                if res.get("gpu_peak_mib") is not None:
                    # ONE definition (p15.gpupeak): the pipeline's 50 ms per-pid sampler (fusion stage) and this job-level 0.5 s sampler measure the
                    # same quantity; report the larger.  `gpu_peak_self_mib` (the fusion code's own meter) stays a secondary field.
                    pl = act.get("gpu_peak_mib")
                    act["gpu_peak_pipeline_mib"] = pl
                    act["gpu_peak_job_mib"] = res["gpu_peak_mib"]
                    if act.get("retries"):             # after an OOM retry the job-level peak belongs to the FAILED attempt: keep the path's own peak
                        act["gpu_peak_stage_job_mib"] = res["gpu_peak_mib"]
                    elif pl is None or res.get("gpu_peak_kind") == "per_pid_tree" and res["gpu_peak_mib"] > pl:
                        act["gpu_peak_mib"] = res["gpu_peak_mib"]; act["gpu_peak_source"] = res["gpu_peak_source"]
                    elif res.get("gpu_peak_kind") == "device_delta" and pl is None:
                        act["gpu_peak_mib"] = res["gpu_peak_mib"]; act["gpu_peak_source"] = res["gpu_peak_source"]
                act.setdefault("gpu_peak_definition", gpupeak.DEFINITION)
                if res.get("host_peak_rss_mib"):
                    act["host_peak_rss_mib"] = max(act.get("host_peak_rss_mib") or 0, res["host_peak_rss_mib"])
                    act["host_peak_rss_source"] = "max(pipeline ru_maxrss, job-tree RSS sampling)"
                act["viewable_after_s"] = None if not j.get("started") else round(time.time() - time.mktime(time.strptime(j["started"], "%Y-%m-%dT%H:%M:%S")), 1)
                atomic_json(p, rep)
        except Exception as e:
            self.bus.warn("server", f"could not patch fusion_path into mapping_report.json: {e}", run=j["run_id"])

    def _cleanup_post(self, j):
        """Failed/cancelled post job: remove the product files THIS job created so the run keeps a consistent original-only state."""
        run = self.store.get(j["run_id"])
        before = set(j.get("_before") or [])
        if run is None or not before: return
        for pth in run.dir.iterdir():
            if pth.name not in before and pth.is_file() and re.match(r"^(mesh_clean.*\.ply|mesh_lod\d+\.ply|mesh_quality\.json|map\.glb|viewer\.html)$", pth.name):
                try: pth.unlink()
                except OSError: pass

    def _line(self, j, line: str):
        line = line.rstrip("\n")
        if not line.strip(): return
        run = j["run_id"]
        if line.startswith(EVENT):
            try: ev = json.loads(line[len(EVENT):])
            except Exception:
                self.bus.warn("pipeline", f"bad event line: {line[:200]}", run=run); return
            self._event(j, ev); return
        j["_tail"].append(line)
        lvl, src = "INFO", f"stage:{j['stage']}" if j["stage"] else "pipeline"
        if OOM_RE.search(line):
            lvl, src = "ERROR", "gpu"
        elif line.startswith("WARN") or "Warning" in line[:60]:
            lvl = "WARN"; src = "gpu" if line.startswith("WARN GPU") else src
        elif line.startswith("Traceback") or re.match(r"^\w*(Error|Exception)\b", line) or line.startswith("pipeline FAILED"):
            lvl = "ERROR"
        self.bus.log(lvl, src, line, run=run, stage=j["stage"])

    def _event(self, j, ev):
        run, k = j["run_id"], ev.get("ev")
        if k == "started":
            j["waiting_gpu"] = False
            if j["state"] == "queued":
                j["state"] = "running"; j["started"] = iso(); j["_t0"] = time.time()
                self.bus.info("server", f"{j['kind']} job {j['job_id']} started (pid {j.get('pid')})", run=run)
                if j["kind"] == "recon":
                    self.bus.publish_event("run", {"run_id": run, "state": "running", "viewable": False, "post_state": "none"})
                    if j.get("pid") and "_sampler" not in j:          # starts when the job really runs (after the GPU lock was granted)
                        j["_sampler"] = GpuSampler(j["pid"]); j["_sampler"].start()
            self._persist(j, force=True); self._emit(j, force=True)
        elif k == "gpu_wait":
            j["waiting_gpu"] = ev.get("state") == "waiting"
            if j["waiting_gpu"]: self.bus.warn("gpu", "waiting for the shared GPU lock (/tmp/p15_gpu.lock)", run=run)
            self._emit(j, force=True)
        elif k == "stage":
            s = next((x for x in j["stages"] if x["name"] == ev["name"]), None)
            if s is None: return
            st = ev.get("state"); now = time.time()
            if st == "start":
                s["state"] = "running"; s["_t0"] = now; s["progress"] = 0.0; j["stage"] = s["name"]
                self.bus.info(f"stage:{s['name']}", f"stage {s['name']} started", run=run, stage=s["name"])
            elif st == "progress":
                s["state"] = "running"; s["progress"] = float(ev.get("progress", s["progress"]))
                if ev.get("msg"): s["msg"] = ev["msg"]
            elif st in ("done", "skipped", "failed"):
                s["state"] = st; s["progress"] = 1.0 if st != "failed" else s["progress"]
                if ev.get("msg"): s["msg"] = ev["msg"]
                if ev.get("metrics"): s["metrics"] = ev["metrics"]
                lv = "ERROR" if st == "failed" else "INFO"
                self.bus.log(lv, f"stage:{s['name']}", f"stage {s['name']} {st}" + (f": {ev['msg']}" if ev.get("msg") else "") +
                             (f" {json.dumps(ev['metrics'], default=str)[:300]}" if ev.get("metrics") else ""), run=run, stage=s["name"])
            if s.get("_t0") and s["state"] == "running": s["elapsed_s"] = round(now - s["_t0"], 2)
            elif s.get("_t0") and st in ("done", "failed"): s["elapsed_s"] = round(now - s["_t0"], 2)
            if st == "start" or st in ("done", "skipped", "failed"):
                pass
            self._recompute(j); self._persist(j, force=st != "progress"); self._emit(j, force=st != "progress")
        elif k == "metric":
            j.setdefault("metrics", {})[ev.get("k")] = ev.get("v")
        elif k == "done":
            j["summary"] = ev.get("summary")
        elif k == "failed":
            j["error"] = ev.get("error"); j["_fail_ev"] = ev

    def _tick_elapsed(self, j):
        now = time.time()
        for s in j["stages"]:
            if s["state"] == "running" and s.get("_t0"): s["elapsed_s"] = round(now - s["_t0"], 2)

    def _run_job(self, j):
        cfg = self.cfg
        rid, did = j["run_id"], j["dataset"]
        post = j["kind"] == "post"
        run = self.store.get(rid)
        if run is None:
            return self._finish(j, "failed", "run dir vanished")
        sess = Path(cfg.sessions_root).expanduser() / did
        cache = self.store.cache_dir(did); cache.mkdir(parents=True, exist_ok=True)
        j["_exp"] = {} if post else self._expected(did)
        if post: j["_before"] = [x.name for x in run.dir.iterdir()]
        if self._env is None: self._env = _env()
        core = (list(cfg.pipeline_cmd) if cfg.pipeline_cmd else [sys.executable, "-u", "-m", "insight_mapping.p15.pipeline"])
        mode = getattr(cfg, "gpu_lock", "job")
        mode = "job" if mode is True else "none" if mode is False else mode
        pfile = "post_params.json" if post else "pipeline_params.json"
        args = core + [str(sess), "--out", str(run.dir), "--work", str(cache), "--params", str(run.dir / pfile),
                       "--gpu-lock", "stage" if (mode == "stage" and not post) else "none", "--phase", "post" if post else "core"]
        use_flock = mode == "job" and not post          # post-processing is CPU only (meshq / geomq): never waits for the GPU lock
        cmd = (["flock", LOCK_PATH] + args) if use_flock else args
        if not post:
            want = j["params"].get("gpu_budget_mib") or 0
            free = mon_mod.gpu_free_mib()
            if free is not None and want and free < want:
                self.bus.warn("gpu", f"requested GPU budget {want} MiB > free GPU memory {free:.0f} MiB: the job fails explicitly if the voxel does not fit (no silent coarsening)", run=rid)
            elif free is not None and free < 6500:
                self.bus.warn("gpu", f"only {free:.0f} MiB GPU memory free (shared GPU); the automatic budget is reduced", run=rid)
        self.bus.info("server", "command: " + " ".join(cmd), run=rid)
        if not post: self.mon.reset_peak()
        try:
            p = subprocess.Popen(cmd, cwd=str(MAPPING_ROOT), env=self._env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                 start_new_session=True, text=True, bufsize=1, errors="replace")
        except Exception as e:
            return self._finish(j, "failed", f"cannot start pipeline: {e}")
        self._procs[j["job_id"]] = p; j["pid"] = p.pid
        if not post: self._running_pid = p.pid
        if use_flock:                      # `flock` blocks until the shared GPU lock is free; first pipeline event clears this
            j["waiting_gpu"] = True
            self.bus.info("gpu", "waiting for the shared GPU lock (/tmp/p15_gpu.lock) if another GPU job holds it", run=rid)
        self._persist(j, force=True); self._emit(j, force=True)
        tick = threading.Event()

        def ticker():
            while not tick.wait(1.0):
                self._tick_elapsed(j); self._recompute(j); self._persist(j); self._emit(j)
        threading.Thread(target=ticker, daemon=True).start()
        try:
            for line in p.stdout:
                self._line(j, line)
        finally:
            rc = p.wait(); tick.set()
            self._procs.pop(j["job_id"], None)
            if not post: self._running_pid = None
            smp = j.pop("_sampler", None)
            if smp is not None:
                smp.stop_ev.set(); smp.join(2.0); j["_gpu"] = smp.result()
        if not post:
            pk = self.mon.peak
            j["resources"] = {"peak_rss_mib": pk["rss_mib"] or None, "peak_gpu_mib": pk["gpu_mib"] or None, **{k: v for k, v in (j.get("_gpu") or {}).items()}}
        if j["job_id"] in self._cancel:
            self._cancel.discard(j["job_id"])
            return self._finish(j, "cancelled", "cancelled by user")
        if j["state"] == "queued": j["started"] = j["started"] or iso()
        if rc == 0 and j.get("summary") is not None:
            self._finish(j, "done")
        elif rc == 0:
            self._finish(j, "failed", j.get("error") or "pipeline exited without a result")
        else:
            reason = j.get("error") or (f"killed by signal {-rc}" if rc < 0 else f"pipeline exit code {rc}")
            self._finish(j, "failed", reason)
