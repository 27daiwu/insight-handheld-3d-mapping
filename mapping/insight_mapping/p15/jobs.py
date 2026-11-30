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

from . import monitor as mon_mod
from .pipeline import EVENT, STAGES
from .runs import atomic_json

LOCK_PATH = "/tmp/p15_gpu.lock"
MAPPING_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_W = {"ingest": 0.08, "trajectory": 0.17, "fusion": 0.50, "mesh_post": 0.10, "assets": 0.10, "evaluate": 0.05}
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
        self.jobs: dict[str, dict] = {}
        self._procs: dict[str, subprocess.Popen] = {}
        self._cancel: set[str] = set()
        self._env = None
        self._running_pid = None
        monitor.job_pid_fn = lambda: self._running_pid
        self._stop = False
        self._worker = threading.Thread(target=self._loop, daemon=True, name="p15-jobs")
        self._worker.start()
        import atexit
        atexit.register(self.shutdown)

    # ------------------------------------------------------------------ public API
    def submit(self, dataset: str, params: dict, tag: str | None = None) -> dict:
        rid = self.store.new_run_id(dataset, tag)
        jid = "job_" + uuid.uuid4().hex[:10]
        rd = self.store.runs_dir / rid; rd.mkdir(parents=True)
        stages = [{"name": s, "state": "pending", "progress": 0.0, "elapsed_s": 0.0, "msg": ""} for s in STAGES]
        job = {"job_id": jid, "run_id": rid, "dataset": dataset, "tag": tag, "state": "queued", "stage": None, "stages": stages, "progress": 0.0, "eta_s": None,
               "created": iso(), "started": None, "finished": None, "error": None, "params": params, "waiting_gpu": False, "pid": None, "summary": None}
        self.jobs[jid] = job
        atomic_json(rd / "pipeline_params.json", params)
        self._persist(job, force=True, extra={"versions": versions()})
        self.bus.info("server", f"job {jid} queued for dataset {dataset} (run {rid})", run=rid)
        with self._cv:
            self._queue.append(jid); self._cv.notify()
        self._emit(job, force=True)
        self.bus.publish_event("run", {"run_id": rid, "state": "queued"})
        return {"job_id": jid, "run_id": rid}

    def _public(self, j, with_params=False) -> dict:
        d = {k: j.get(k) for k in ("job_id", "run_id", "dataset", "tag", "state", "stage", "stages", "progress", "eta_s", "created", "started", "finished", "error", "waiting_gpu", "summary")}
        d["queue_pos"] = (self._queue.index(j["job_id"]) + 1) if j["job_id"] in self._queue else None
        if with_params: d["params"] = j.get("params")
        return d

    def list(self) -> list[dict]:
        live = [self._public(j) for j in sorted(self.jobs.values(), key=lambda j: j["created"], reverse=True)]
        seen = {j["job_id"] for j in live}
        for rid in self.store.all_ids()[:200]:
            run = self.store.get(rid)
            if run is None or run.readonly: continue
            rj = self.store.read_run_json(run); jid = rj.get("job_id")
            if jid and jid not in seen:
                live.append(self._from_run_json(rj)); seen.add(jid)
        return live

    def _from_run_json(self, rj, with_params=False):
        d = {"job_id": rj.get("job_id"), "run_id": rj.get("run_id"), "dataset": rj.get("dataset_id"), "tag": rj.get("tag"), "state": rj.get("state"),
             "stage": rj.get("stage"), "stages": rj.get("stages", []), "progress": rj.get("progress", 1.0 if rj.get("state") == "done" else 0.0), "eta_s": None,
             "created": rj.get("created"), "started": rj.get("started"), "finished": rj.get("finished"), "error": rj.get("error"), "waiting_gpu": False,
             "summary": rj.get("summary"), "queue_pos": None}
        if with_params: d["params"] = rj.get("params")
        return d

    def get(self, jid: str, with_params=False) -> dict | None:
        j = self.jobs.get(jid)
        if j: return self._public(j, with_params)
        for rid in self.store.all_ids():
            run = self.store.get(rid)
            if run and not run.readonly:
                rj = self.store.read_run_json(run)
                if rj.get("job_id") == jid: return self._from_run_json(rj, with_params)
        return None

    def run_active(self, rid: str) -> bool:
        return any(j["run_id"] == rid and j["state"] in ("queued", "running") for j in self.jobs.values())

    def cancel(self, jid: str) -> bool:
        j = self.jobs.get(jid)
        if not j or j["state"] not in ("queued", "running"):
            return False
        self._cancel.add(jid)
        if j["state"] == "queued" and jid in self._queue and j["pid"] is None:
            with self._cv:
                if jid in self._queue: self._queue.remove(jid)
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

    def _persist(self, j, force=False, extra=None):
        now = time.time()
        if not force and now - j.get("_persisted", 0) < 2.0:
            return
        j["_persisted"] = now
        d = {"run_id": j["run_id"], "dataset_id": j["dataset"], "params": j["params"], "state": j["state"], "created": j["created"], "started": j["started"],
             "finished": j["finished"], "job_id": j["job_id"], "tag": j["tag"], "stage": j["stage"], "stages": j["stages"], "progress": round(j["progress"], 4),
             "error": j["error"], "pid": j.get("pid"), "summary": j.get("summary"), "resources": j.get("resources")}
        if extra: d.update(extra)
        try:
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
            if rj.get("dataset_id") == dataset and rj.get("state") == "done" and (rj.get("finished") or "") > bt:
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

    def _loop(self):
        while not self._stop:
            with self._cv:
                while not self._queue and not self._stop: self._cv.wait(1.0)
                if self._stop: return
                jid = self._queue.pop(0)
            j = self.jobs.get(jid)
            if j is None or jid in self._cancel and j["state"] != "queued":
                continue
            try:
                self._run_job(j)
            except Exception as e:
                import traceback
                self.bus.error("server", f"job runner crashed: {e}\n{traceback.format_exc()[-1200:]}", run=j["run_id"])
                self._finish(j, "failed", f"runner error: {e}")

    def _finish(self, j, state, error=None):
        j["state"] = state; j["error"] = error; j["finished"] = iso(); j["pid"] = None; j["waiting_gpu"] = False
        for s in j["stages"]:
            if s["state"] == "running": s["state"] = "cancelled" if state == "cancelled" else "failed"
        if state == "done": j["progress"] = 1.0; j["eta_s"] = 0.0
        else: j["eta_s"] = None
        self._persist(j, force=True)
        self._emit(j, force=True)
        lvl = "INFO" if state == "done" else "WARN" if state == "cancelled" else "ERROR"
        self.bus.log(lvl, "server", f"job {j['job_id']} {state}" + (f": {error}" if error else ""), run=j["run_id"])
        self.bus.close_run(j["run_id"])
        self.bus.publish_event("run", {"run_id": j["run_id"], "state": state})

    def _line(self, j, line: str):
        line = line.rstrip("\n")
        if not line.strip(): return
        run = j["run_id"]
        if line.startswith(EVENT):
            try: ev = json.loads(line[len(EVENT):])
            except Exception:
                self.bus.warn("pipeline", f"bad event line: {line[:200]}", run=run); return
            self._event(j, ev); return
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
                self.bus.info("server", f"job {j['job_id']} started (pid {j.get('pid')})", run=run)
                self.bus.publish_event("run", {"run_id": run, "state": "running"})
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
            j["error"] = ev.get("error")

    def _tick_elapsed(self, j):
        now = time.time()
        for s in j["stages"]:
            if s["state"] == "running" and s.get("_t0"): s["elapsed_s"] = round(now - s["_t0"], 2)

    def _run_job(self, j):
        cfg = self.cfg
        rid, did = j["run_id"], j["dataset"]
        run = self.store.get(rid)
        if run is None:
            return self._finish(j, "failed", "run dir vanished")
        sess = Path(cfg.sessions_root).expanduser() / did
        cache = self.store.cache_dir(did); cache.mkdir(parents=True, exist_ok=True)
        j["_exp"] = self._expected(did)
        if self._env is None: self._env = _env()
        core = (list(cfg.pipeline_cmd) if cfg.pipeline_cmd else [sys.executable, "-u", "-m", "insight_mapping.p15.pipeline"])
        mode = getattr(cfg, "gpu_lock", "job")
        mode = "job" if mode is True else "none" if mode is False else mode
        args = core + [str(sess), "--out", str(run.dir), "--work", str(cache), "--params", str(run.dir / "pipeline_params.json"),
                       "--gpu-lock", "stage" if mode == "stage" else "none"]
        cmd = (["flock", LOCK_PATH] + args) if mode == "job" else args
        want = j["params"].get("gpu_budget_mib") or 0
        free = mon_mod.gpu_free_mib()
        if free is not None and want and free < want:
            self.bus.warn("gpu", f"requested GPU budget {want} MiB > free GPU memory {free:.0f} MiB: p14 will coarsen the voxel automatically (OOM risk)", run=rid)
        elif free is not None and free < 6500:
            self.bus.warn("gpu", f"only {free:.0f} MiB GPU memory free (shared GPU); automatic budget will be reduced, voxel may be coarsened", run=rid)
        self.bus.info("server", "command: " + " ".join(cmd), run=rid)
        self.mon.reset_peak()
        try:
            p = subprocess.Popen(cmd, cwd=str(MAPPING_ROOT), env=self._env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                 start_new_session=True, text=True, bufsize=1, errors="replace")
        except Exception as e:
            return self._finish(j, "failed", f"cannot start pipeline: {e}")
        self._procs[j["job_id"]] = p; j["pid"] = p.pid; self._running_pid = p.pid
        if mode == "job":                  # `flock` blocks until the shared GPU lock is free; first pipeline event clears this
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
            self._procs.pop(j["job_id"], None); self._running_pid = None
        pk = self.mon.peak
        j["resources"] = {"peak_rss_mib": pk["rss_mib"] or None, "peak_gpu_mib": pk["gpu_mib"] or None}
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
