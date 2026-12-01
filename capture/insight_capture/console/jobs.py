"""Whitelisted CLI jobs. Every job runs `python -m insight_capture <whitelisted subcommand>` through a detached wrapper process
(`python -m insight_capture.console.jobs <job.json>`), so that

* a console restart cannot lose a job result (the wrapper writes rc/status into the job file itself), and
* the console never executes anything else: argv is built here from validated parameters, there is no shell and no pass-through.

Job records live in <root>/.console/jobs/<id>.json (console-private; never inside a session directory)."""
from __future__ import annotations

import fcntl
import json
import os
import re
import subprocess
import sys
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

from ..session import active_session, pid_alive, read_json, write_json
from .sessions import CONSOLE_DIR, SID_RE, find_processes, proc_cmdline

PKG_PARENT = Path(__file__).resolve().parents[2]          # capture/ (cwd for the CLI)
NAME_RE = re.compile(r"^[A-Za-z0-9_.\-]{1,40}$")
EXPECT_ROLES = ("imu", "rgb", "stereo_left", "stereo_right", "depth", "vio", "rgb_info", "stereo_left_info", "stereo_right_info", "tf_static")
DEFAULT_EXPECT = {"imu": 400, "rgb": 30, "stereo_left": 30, "stereo_right": 30, "depth": 15, "vio": 100,
                  "rgb_info": 30, "stereo_left_info": 30, "stereo_right_info": 30}
DEFAULTS = {"name": "ws", "duration_s": 305,
            "advanced": {"probe_seconds": 5, "include_extra": True, "expect": DEFAULT_EXPECT}}
TIMEOUTS = {"preflight": 90, "preflight_full": 150, "record": 180, "stop": 150, "deliver": 7200, "verify": 7200, "inspect": 3600,
            "repair": 600, "open": 25, "export": 14400}
RECORDING_FORBIDDEN = {"preflight", "deliver", "verify", "inspect", "repair"}       # heavy / ROS-probing work never competes with a recording
FINAL_STATUS = ("ok", "warn", "fail", "error", "timeout", "cancelled")


class JobError(Exception):
    def __init__(self, message: str, code: str, http: int = 400):
        super().__init__(message)
        self.code, self.http = code, http


def now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


# ------------------------------------------------------------------ argument validation / argv building
def validate_record(body: dict) -> dict:
    name = str(body.get("name") or DEFAULTS["name"])
    if not NAME_RE.match(name):
        raise JobError("录制名称只能包含字母、数字、_ . -，长度 1–40", "bad_name")
    try:
        dur = float(body.get("duration_s", DEFAULTS["duration_s"]))
    except (TypeError, ValueError):
        raise JobError("duration_s 必须是数字", "bad_duration")
    if not (dur == 0 or 5 <= dur <= 14400):
        raise JobError("录制时长必须是 0（手动停止）或 5–14400 秒", "bad_duration")
    adv = body.get("advanced") or {}
    try:
        probe = float(adv.get("probe_seconds", DEFAULTS["advanced"]["probe_seconds"]))
    except (TypeError, ValueError):
        raise JobError("probe_seconds 必须是数字", "bad_advanced")
    if not (0 <= probe <= 60):
        raise JobError("probe_seconds 必须在 0–60 之间", "bad_advanced")
    expect = {}
    for k, v in (adv.get("expect", DEFAULT_EXPECT) or {}).items():
        if k not in EXPECT_ROLES:
            raise JobError(f"未知 expect 角色: {k}", "bad_advanced")
        try:
            f = float(v)
        except (TypeError, ValueError):
            raise JobError(f"expect.{k} 必须是数字", "bad_advanced")
        if not (0 < f <= 2000):
            raise JobError(f"expect.{k} 超出范围", "bad_advanced")
        expect[k] = f
    return {"name": name, "duration_s": dur, "probe_seconds": probe, "include_extra": bool(adv.get("include_extra", True)), "expect": expect}


def cli_argv(root: Path, kind: str, **kw) -> list[str]:
    """argv after `python -m insight_capture` — the complete whitelist."""
    base = ["--root", str(root)]
    if kind == "preflight":
        return base + ["preflight", "--json", "--probe-seconds", "5", "--clock-seconds", "35" if kw.get("full") else "0"]
    if kind == "record":
        v = kw["params"]
        a = base + ["record", "--name", v["name"]] + (["--duration", f"{v['duration_s']:g}"] if v["duration_s"] > 0 else []) + ["--probe-seconds", f"{v['probe_seconds']:g}"]
        if v["include_extra"]:
            a.append("--include-extra")
        for k, hz in v["expect"].items():
            a += ["--expect", f"{k}={hz:g}"]
        return a
    if kind == "stop":
        return base + ["stop", kw["session_path"], "--timeout", "120"]
    if kind == "deliver":
        return base + ["deliver", kw["session_path"], "--json"]
    if kind == "verify":
        return base + ["deliver", kw["session_path"], "--verify", "--json"]
    if kind == "inspect":
        return base + ["inspect", kw["session_path"], "--json", "--diagnose-out", kw["diagnose_out"]]
    if kind == "repair":
        return base + ["inspect", kw["session_path"], "--repair", "--json", "--diagnose-out", kw["diagnose_out"]]
    if kind == "open":
        return base + ["open", kw["session_path"]]
    if kind == "export":
        return base + ["export", kw["session_path"], "--mode", kw["mode"], "--out-dir", kw["out_dir"], "--export-id", kw["export_id"], "--json"]
    raise JobError(f"unknown job kind {kind}", "bad_kind", 500)


def map_status(kind: str, rc: int | None, timed_out: bool) -> str:
    if timed_out:
        return "timeout"
    if rc is None:
        return "error"
    if kind in ("preflight", "inspect", "repair"):
        return {0: "ok", 1: "warn", 2: "fail"}.get(rc, "error")      # exit 1 = WARN, NOT a failure
    if kind == "verify":
        return "ok" if rc == 0 else "fail"
    if kind == "export":
        return "ok" if rc == 0 else ("cancelled" if rc in (130, -15) else "fail")
    if kind == "deliver":
        return "ok" if rc == 0 else ("warn" if rc == 1 else "fail")  # 1 = delivered but quality fail/warn handled by the report
    return "ok" if rc == 0 else "fail"


def _json_from(text: str):
    i, j = text.find("{"), text.rfind("}")
    if i < 0 or j < i:
        return None
    try:
        return json.loads(text[i:j + 1])
    except ValueError:
        return None


def digest_result(kind: str, out: str):
    j = _json_from(out)
    if j is None:
        return None
    if kind == "preflight":
        cnt = {"PASS": 0, "INFO": 0, "WARN": 0, "FAIL": 0}
        for c in j.get("checks", []):
            cnt[c["level"]] = cnt.get(c["level"], 0) + 1
        return {"exit_code": j.get("exit_code"), "checks": j.get("checks", []), "counts": cnt, "camera_api": (j.get("camera_api") or {}),
                "disk": (j.get("system") or {}).get("disk")}
    if kind in ("inspect", "repair"):
        return {"exit_code": j.get("exit_code"), "checks": j.get("checks", []), "duration_s": j.get("duration_s")}
    return j


# ------------------------------------------------------------------ wrapper (runs detached)
def wrapper_main(job_path: str) -> int:
    jp = Path(job_path)
    job = read_json(jp, {})
    out_path = jp.with_suffix(".out")
    t0 = time.monotonic()
    timed_out, rc = False, None
    env = dict(os.environ)
    env["PYTHONPATH"] = str(PKG_PARENT) + os.pathsep + env.get("PYTHONPATH", "")
    try:
        with open(out_path, "wb") as f:
            p = subprocess.Popen([sys.executable, "-m", "insight_capture", *job["argv"]], cwd=str(PKG_PARENT), env=env,
                                 stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
            job["child_pid"] = p.pid
            write_json(jp, job)
            try:
                rc = p.wait(timeout=job["timeout_s"])
            except subprocess.TimeoutExpired:
                timed_out = True
                p.terminate()
                try:
                    p.wait(20)
                except subprocess.TimeoutExpired:
                    p.kill(); p.wait()
                rc = p.returncode
    except Exception as e:                                # the wrapper must always leave a final record
        out_path.write_text(f"wrapper error: {e!r}\n")
    try:
        text = out_path.read_text(errors="replace")
    except OSError:
        text = ""
    job = read_json(jp, job)
    job.update(rc=rc, status=map_status(job["kind"], rc, timed_out), ended=now_iso(), duration_s=round(time.monotonic() - t0, 2),
               output_tail=text[-20000:], result=digest_result(job["kind"], text))
    write_json(jp, job)
    _post_process(job)
    return 0


def _post_process(job: dict) -> None:
    """Console-private caches written by the wrapper (never inside a session dir)."""
    try:
        cdir = Path(job["console_dir"])
        sid = job.get("session")
        if job["kind"] == "verify" and sid and job.get("result"):
            r = job["result"]
            sums = Path(job["session_path"]) / "SHA256SUMS"
            v = r.get("sha256") or {}
            write_json(cdir / "verify" / f"{sid}.json", {"ok": bool(v.get("ok")), "checked": v.get("checked"), "mismatch": v.get("mismatch", []),
                                                        "missing": v.get("missing", []), "unlisted": v.get("unlisted", []), "at": now_iso(), "at_ts": time.time(),
                                                        "sums_mtime": sums.stat().st_mtime if sums.exists() else None})
        if job["kind"] in ("inspect", "repair") and sid:
            write_json(cdir / "inspect" / f"{sid}.json", {"job_id": job["id"], "at": now_iso(), "result": {0: "PASS", 1: "WARN", 2: "FAIL"}.get(job.get("rc"), "ERROR"),
                                                         "checks": (job.get("result") or {}).get("checks", []), "diagnostics_path": job.get("diagnose_out"),
                                                         "repair": job["kind"] == "repair"})
        if job["kind"] == "preflight":
            write_json(cdir / "last_preflight.json", {"at": now_iso(), "job_id": job["id"], "result": {0: "PASS", 1: "WARN", 2: "FAIL"}.get(job.get("rc"), "ERROR"),
                                                      "exit_code": job.get("rc"), "checks": (job.get("result") or {}).get("checks", []),
                                                      "counts": (job.get("result") or {}).get("counts", {}),
                                                      "output_tail": "" if job.get("result") else job.get("output_tail", "")[-2000:]})
    except Exception:
        pass


# ------------------------------------------------------------------ store (console side)
class JobStore:
    def __init__(self, root: Path):
        self.root = Path(root)
        self.dir = self.root / CONSOLE_DIR / "jobs"
        self.cdir = self.root / CONSOLE_DIR
        self._procs: list = []

    def _ensure(self):
        self.dir.mkdir(parents=True, exist_ok=True)
        for sub in ("verify", "inspect"):
            (self.cdir / sub).mkdir(exist_ok=True)

    # -- reading ---------------------------------------------------------------------
    def _alive(self, job: dict) -> bool:
        for q in self._procs[:]:                          # reap finished wrappers (they are our children)
            if q.poll() is not None:
                self._procs.remove(q)
        try:
            pid = int((self.dir / f"{job['id']}.pid").read_text())
        except (OSError, ValueError):
            started = job.get("started")
            from .sessions import parse_utc
            return bool(started and time.time() - (parse_utc(started) or 0) < 10)     # pid file is written right after spawn
        if not pid_alive(pid):
            return False
        cl = proc_cmdline(pid)
        return (not cl) or job["id"] in cl

    def get(self, jid: str) -> dict | None:
        if not re.match(r"^j[0-9A-Za-z\-]+$", jid or ""):
            return None
        p = self.dir / f"{jid}.json"
        job = read_json(p, None)
        if job is None:
            return None
        if job.get("status") == "running" and not self._alive(job):
            time.sleep(0.2)
            job = read_json(p, job)                      # the wrapper may have just finished
            if job.get("status") == "running":
                job.update(status="error", ended=now_iso(), rc=None,
                           output_tail=((self._out(job) or "") + "\n[console] 任务进程消失，未留下结果")[-20000:])
                write_json(p, job)
        if job.get("status") == "running":
            job["output_tail"] = (self._out(job) or "")[-4000:]
        return job

    def _out(self, job):
        try:
            return (self.dir / f"{job['id']}.out").read_text(errors="replace")
        except OSError:
            return ""

    def list(self, limit: int = 30) -> list[dict]:
        if not self.dir.exists():
            return []
        ids = sorted((p.stem for p in self.dir.glob("j*.json")), reverse=True)[:limit]
        return [j for j in (self.get(i) for i in ids) if j]

    def running(self) -> list[dict]:
        return [j for j in self.list(60) if j.get("status") == "running"]

    def public(self, j: dict | None, full: bool = False) -> dict | None:
        if j is None:
            return None
        keep = ("id", "kind", "session", "status", "rc", "started", "ended", "cmd_label", "result", "duration_s", "timeout_s", "params")
        d = {k: j.get(k) for k in keep}
        d["output_tail"] = (j.get("output_tail") or "")[-(20000 if full else 1500):]
        return d

    # -- launching ---------------------------------------------------------------------
    def launch(self, kind: str, *, session: str | None = None, session_path: str | None = None, argv_kw: dict | None = None,
               timeout_s: float | None = None, exclusive: bool = True, params: dict | None = None, label: str | None = None) -> dict:
        self._ensure()
        lock_fd = os.open(self.cdir / "launch.lock", os.O_CREAT | os.O_RDWR, 0o644)
        try:
            fcntl.flock(lock_fd, fcntl.LOCK_EX)              # serialises concurrent launch decisions (several tabs / console instances)
            run = [j for j in self.running() if j["kind"] not in ("open", "export")]       # exports never block (and are never blocked by) a recording
            if exclusive and run and kind not in ("open", "export"):
                r = run[0]
                raise JobError(f"另一个任务正在运行: {r['kind']} ({r['id']})", "busy", 409)
            if kind in RECORDING_FORBIDDEN and active_session(self.root):
                raise JobError("录制进行中，不允许执行该操作（避免占用磁盘/CPU 影响录制）", "recording_in_progress", 409)
            if kind == "record" and active_session(self.root):
                raise JobError("已有录制在进行中", "already_recording", 409)
            if kind == "record" and (find_processes("_supervise", str(self.root))):
                raise JobError("检测到仍在运行的 supervisor 进程", "already_recording", 409)
            jid = "j" + datetime.now().strftime("%Y%m%dT%H%M%S") + "-" + uuid.uuid4().hex[:4]
            kw = dict(argv_kw or {})
            if session_path:
                kw["session_path"] = session_path
            if kind in ("inspect", "repair"):
                dd = self.cdir / "inspect" / (session or "x")
                dd.mkdir(parents=True, exist_ok=True)
                kw["diagnose_out"] = str(dd / "diagnostics.json")
            argv = cli_argv(self.root, kind, **kw)
            job = {"id": jid, "kind": kind, "session": session, "session_path": session_path, "status": "running", "rc": None, "started": now_iso(), "ended": None,
                   "argv": argv, "timeout_s": timeout_s or TIMEOUTS[kind], "cmd_label": label or ("insight-capture " + " ".join(a for a in argv[2:6])),
                   "console_dir": str(self.cdir), "params": params, "diagnose_out": kw.get("diagnose_out"), "output_tail": "", "result": None}
            jp = self.dir / f"{jid}.json"
            write_json(jp, job)
            w = subprocess.Popen([sys.executable, "-m", "insight_capture.console.jobs", str(jp)], cwd=str(PKG_PARENT), stdin=subprocess.DEVNULL,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
                                 env={**os.environ, "PYTHONPATH": str(PKG_PARENT) + os.pathsep + os.environ.get("PYTHONPATH", "")})
            self._procs.append(w)
            (self.dir / f"{jid}.pid").write_text(str(w.pid))
            return read_json(jp, job)
        finally:
            fcntl.flock(lock_fd, fcntl.LOCK_UN)
            os.close(lock_fd)


if __name__ == "__main__":
    sys.exit(wrapper_main(sys.argv[1]))
