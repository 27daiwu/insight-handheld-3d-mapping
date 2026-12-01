#!/usr/bin/env python3
"""Operations helper behind start.sh / stop.sh / status.sh / install.sh / scripts/logs.sh / scripts/mapping_clean.sh.

    mapping_ops.py {start|stop|status|check|logs|clean|reqs} ...

Only the Python standard library + psutil (already required by the console).  Never uses `pkill`/pattern kills: a process is touched
only if it is the PID recorded in the PID file (verified by its command line) or a descendant / process-group member of it.
See docs/P17_OPERATIONS.md.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from insight_mapping.p15 import config as C  # noqa: E402

try:
    import psutil
except ImportError:                                  # reported by `check`; commands that need it say so
    psutil = None

SERVER_MARK = "insight_mapping.p15.server"
GREEN, YELLOW, RED, DIM, RST = "\033[32m", "\033[33m", "\033[31m", "\033[2m", "\033[0m"
if not sys.stdout.isatty() or os.environ.get("NO_COLOR"):
    GREEN = YELLOW = RED = DIM = RST = ""


def die(msg, code=1):
    print(f"{RED}error:{RST} {msg}", file=sys.stderr)
    raise SystemExit(code)


def need_psutil():
    if psutil is None:
        die("python module 'psutil' is missing in this environment: run ./install.sh", 2)


def settings(a):
    ov = {k: getattr(a, k, None) for k in ("host", "port", "data_dir", "sessions_root", "gpu_lock")}
    try:
        return C.load(ov)
    except C.ConfigError as e:
        die(f"configuration: {e}", 2)


def add_cfg_args(p):
    p.add_argument("--host"); p.add_argument("--port", type=int)
    p.add_argument("--data-dir", dest="data_dir"); p.add_argument("--sessions-root", dest="sessions_root")
    p.add_argument("--gpu-lock", dest="gpu_lock", choices=C.GPU_LOCKS)


def get_version() -> str:
    f = ROOT / "VERSION"
    if f.is_file():
        return f.read_text().strip()
    try:
        from insight_mapping import __version__
        return __version__
    except Exception:
        return "unknown"


def fmt_dur(sec) -> str:
    sec = int(sec)
    d, r = divmod(sec, 86400); h, r = divmod(r, 3600); m, s = divmod(r, 60)
    return (f"{d}d " if d else "") + (f"{h}h " if h or d else "") + (f"{m}m " if m or h or d else "") + f"{s}s"


def fmt_size(n) -> str:
    n = float(n)
    for u in ("B", "KiB", "MiB", "GiB", "TiB"):
        if n < 1024 or u == "TiB":
            return f"{n:.0f} {u}" if u == "B" else f"{n:.1f} {u}"
        n /= 1024


def http_json(url, timeout=3.0, method="GET"):
    try:
        req = urllib.request.Request(url, method=method)
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode("utf-8", "replace") or "null")
    except urllib.error.HTTPError as e:
        return e.code, None
    except Exception as e:
        return None, str(e)


def du(path: Path, timeout=60) -> int:
    try:
        out = subprocess.run(["du", "-sk", "--", str(path)], capture_output=True, text=True, timeout=timeout).stdout
        return int(out.split()[0]) * 1024
    except Exception:
        return 0


# ----------------------------------------------------------------------------------------------- instance detection
def is_server(pid) -> bool:
    if not pid or psutil is None:
        return False
    try:
        p = psutil.Process(pid)
        return p.status() != psutil.STATUS_ZOMBIE and SERVER_MARK in " ".join(p.cmdline())
    except (psutil.Error, OSError):
        return False


def read_pid(s):
    try:
        return int(s.pid_file.read_text().split()[0])
    except Exception:
        return None


def listener(port):
    """(busy, pid or None)."""
    need_psutil()
    try:
        for c in psutil.net_connections("tcp"):
            if c.status == psutil.CONN_LISTEN and c.laddr and c.laddr.port == port:
                return True, c.pid
    except (psutil.Error, OSError):
        pass
    return False, None


def port_free(host, port) -> bool:
    fam = socket.AF_INET6 if ":" in host else socket.AF_INET
    sk = socket.socket(fam, socket.SOCK_STREAM)
    try:
        sk.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sk.bind((host, port))
        return True
    except OSError:
        return False
    finally:
        sk.close()


def instance(s):
    """-> {'pid','managed'} for a running console of this config, else None."""
    pid = read_pid(s)
    if pid and is_server(pid):
        return {"pid": pid, "managed": True}
    busy, lp = listener(s.port)
    if busy and lp and is_server(lp):
        return {"pid": lp, "managed": False}
    return None


def api_ready(s, timeout=2.0) -> bool:
    for path in ("/api/app", "/api/datasets"):
        code, _ = http_json(s.url.rstrip("/") + path, timeout)
        if code == 200:
            return True
    return False


# ----------------------------------------------------------------------------------------------- checks
class Checks:
    def __init__(self):
        self.fail = self.warn = 0

    def _p(self, tag, col, msg):
        print(f"  {col}[{tag}]{RST} {msg}")

    def ok(self, m): self._p(" OK ", GREEN, m)
    def info(self, m): self._p("INFO", DIM, m)
    def warning(self, m): self.warn += 1; self._p("WARN", YELLOW, m)
    def failure(self, m): self.fail += 1; self._p("FAIL", RED, m)


REQUIRED_MODS = [("numpy", "numpy"), ("scipy", "scipy"), ("cv2", "opencv (cv2)"), ("open3d", "open3d"), ("flask", "flask"),
                 ("psutil", "psutil"), ("yaml", "PyYAML"), ("mcap", "mcap"), ("mcap_ros2", "mcap-ros2-support")]
OPTIONAL_MODS = [("jsonschema", "jsonschema (session manifest schema validation)"), ("PIL", "Pillow"), ("matplotlib", "matplotlib (report figures)")]


def nvidia_info():
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=name,memory.used,memory.total,utilization.gpu,driver_version", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10)
        if out.returncode != 0 or not out.stdout.strip():
            return None
        n, u, t, ut, drv = [x.strip() for x in out.stdout.strip().splitlines()[0].split(",")]
        return {"name": n, "mem_used_mib": float(u), "mem_total_mib": float(t), "util_pct": float(ut), "driver": drv}
    except Exception:
        return None


def run_check(c: Checks, s=None, deep=False, port_check=False):
    py = sys.version_info
    (c.ok if py[:2] >= (3, 10) else c.failure)(f"python {py[0]}.{py[1]}.{py[2]} ({sys.executable})")
    in_venv = sys.prefix != getattr(sys, "base_prefix", sys.prefix)
    c.info(f"virtualenv: {sys.prefix}" if in_venv else "not running inside a virtualenv")
    missing = []
    for mod, label in REQUIRED_MODS:
        spec = None
        try:
            spec = importlib.util.find_spec(mod)
        except (ImportError, ValueError):
            pass
        if spec is None:
            missing.append(label); c.failure(f"python module missing: {label}  (run ./install.sh)")
        elif deep:
            ver = ""
            try:
                r = subprocess.run([sys.executable, "-c", f"import {mod} as m; print(getattr(m,'__version__',''))"], capture_output=True, text=True, timeout=120)
                if r.returncode != 0: raise RuntimeError(r.stderr.strip().splitlines()[-1] if r.stderr.strip() else "import failed")
                ver = r.stdout.strip().splitlines()[-1] if r.stdout.strip() else ""
            except Exception as e:
                c.failure(f"{label}: import failed: {e}"); continue
            c.ok(f"{label} {ver}")
            if mod == "numpy" and ver.startswith("2"):
                c.failure("numpy >= 2 found; the stack needs numpy<2 (open3d/scipy ABI)")
    if not deep and not missing:
        c.ok("python modules present: " + ", ".join(m for m, _ in REQUIRED_MODS))
    for mod, label in OPTIONAL_MODS:
        if importlib.util.find_spec(mod) is None:
            c.info(f"optional module not installed: {label}")
    # ROS 2 (needed to read bags)
    env_sh = ROOT / "scripts" / "env.sh"
    r = subprocess.run(["bash", "-c", f'source "{env_sh}" >/dev/null 2>&1; "{sys.executable}" -c "import rclpy, rosbag2_py, sensor_msgs; import os; print(os.environ.get(\'ROS_DISTRO\',\'?\'))"'],
                       capture_output=True, text=True, timeout=60)
    if r.returncode == 0:
        c.ok(f"ROS 2 {r.stdout.strip().splitlines()[-1]}: rclpy + rosbag2_py importable via scripts/env.sh")
    else:
        c.failure("ROS 2 Humble python (rclpy/rosbag2_py) not importable via scripts/env.sh: install ros-humble-desktop (apt) — raw bag reading would fail")
    ov = Path(os.environ.get("INSIGHT_ROS_EXTRA", "~/.local/opt/ros-extra")).expanduser() / "env.sh"
    c.info("RTAB-Map user-space overlay " + ("present" if ov.is_file() else "absent (optional, not needed by the console)"))
    # GPU
    g = nvidia_info()
    if g is None:
        c.warning("nvidia-smi unavailable or no GPU: reconstruction needs a CUDA GPU")
    else:
        c.ok(f"GPU {g['name']}: {g['mem_used_mib']:.0f}/{g['mem_total_mib']:.0f} MiB used, driver {g['driver']}")
        if g["mem_total_mib"] - g["mem_used_mib"] < 6500:
            c.warning(f"only {g['mem_total_mib'] - g['mem_used_mib']:.0f} MiB GPU memory free (shared GPU): the automatic budget will be small")
    if deep and "open3d" not in " ".join(missing):
        r = subprocess.run([sys.executable, "-c", "import open3d as o3d; print(o3d.core.cuda.is_available())"], capture_output=True, text=True, timeout=180)
        if r.returncode == 0 and r.stdout.strip().endswith("True"):
            c.ok("open3d CUDA available")
        else:
            c.warning("open3d CUDA is NOT available (tensor TSDF would fall back to CPU or fail)")
    if shutil.which("flock"):
        c.ok("flock present (shared GPU lock /tmp/p15_gpu.lock)")
    else:
        (c.failure if (s is None or s.gpu_lock != "none") else c.warning)("flock (util-linux) not found")
    chrome = next((b for b in ("google-chrome", "google-chrome-stable", "chromium", "chromium-browser") if shutil.which(b)), None)
    c.info(f"browser: {chrome}" if chrome else "no Chrome/Chromium found (any WebGL2 browser works)")
    if s is not None:
        dd = Path(s.data_dir)
        try:
            dd.mkdir(parents=True, exist_ok=True)
            t = dd / ".write_test"; t.write_text("x"); t.unlink()
            free = shutil.disk_usage(dd).free / 2**30
            (c.ok if free >= 20 else c.warning)(f"data dir {dd} writable, {free:.0f} GiB free" + ("" if free >= 20 else " (low: a room-scale run needs 1-2 GB, caches ~2 GB)"))
        except OSError as e:
            c.failure(f"data dir {dd} not writable: {e}")
        sr = Path(s.sessions_root)
        if sr.is_dir():
            n = sum(1 for p in sr.iterdir() if (p / "manifest.json").is_file())
            c.ok(f"sessions root {sr}: {n} session(s)")
        else:
            c.warning(f"sessions root {sr} does not exist (create it and copy/symlink capture sessions into it)")
        if port_check:
            if port_free(s.host, s.port):
                c.ok(f"port {s.port} is free")
            else:
                busy, pid = listener(s.port)
                who = ""
                if pid:
                    try: who = f" (held by pid {pid}: {' '.join(psutil.Process(pid).cmdline())[:100]})"
                    except Exception: who = f" (held by pid {pid})"
                c.failure(f"port {s.port} is busy{who}")


def cmd_check(a):
    s = None
    if not a.no_config:
        s = settings(a)
    c = Checks()
    print("Environment check:")
    run_check(c, s, deep=a.deep, port_check=a.port_check)
    print(f"  -> {c.fail} failure(s), {c.warn} warning(s)")
    return 2 if c.fail else 0


# ----------------------------------------------------------------------------------------------- start
def cmd_start(a):
    need_psutil()
    s = settings(a)
    inst = instance(s)
    if inst:
        print(f"{YELLOW}console already running{RST}: pid {inst['pid']}{'' if inst['managed'] else ' (not started by start.sh)'}  {s.url}")
        print("  stop it first: ./stop.sh" + ("" if inst["managed"] else " --force"))
        return 3
    pid = read_pid(s)
    if pid and not is_server(pid):
        s.pid_file.unlink(missing_ok=True)       # stale
    py = sys.executable
    c = Checks()
    print("Environment self-check:")
    run_check(c, s, deep=False, port_check=True)
    if c.fail:
        print(f"{RED}start aborted:{RST} {c.fail} failure(s) above"); return 2
    s.state_dir.mkdir(parents=True, exist_ok=True)
    if s.out_file.exists() and s.out_file.stat().st_size > 20 * 2**20:
        os.replace(s.out_file, s.out_file.with_name("server.out.1"))
    cmd = [py, "-u", "-m", SERVER_MARK] + C.server_args(s)
    env = dict(os.environ); env.update(C.server_env(s)); env["PYTHONUNBUFFERED"] = "1"
    meta = {"pid": None, "url": s.url, "host": s.host, "port": s.port, "data_dir": s.data_dir, "sessions_root": s.sessions_root,
            "version": get_version(), "started": time.time(), "cmd": cmd, "config_files": s.files}
    if a.foreground:
        meta["pid"] = os.getpid(); meta["foreground"] = True
        s.pid_file.write_text(f"{os.getpid()}\n"); s.meta_file.write_text(json.dumps(meta, indent=1))
        print(f"foreground console: {s.url}  (Ctrl-C to stop)  data dir {s.data_dir}", flush=True)
        os.chdir(ROOT); os.execve(py, cmd, env)
    with open(s.out_file, "ab") as out:
        out.write(f"\n==== start {time.strftime('%Y-%m-%d %H:%M:%S')} {' '.join(cmd)}\n".encode())
        out.flush()
        p = subprocess.Popen(cmd, cwd=str(ROOT), stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT, start_new_session=True, env=env, close_fds=True)
    meta["pid"] = p.pid
    s.pid_file.write_text(f"{p.pid}\n"); s.meta_file.write_text(json.dumps(meta, indent=1))
    t0 = time.time()
    while time.time() - t0 < s.start_timeout_s:
        if p.poll() is not None:
            s.pid_file.unlink(missing_ok=True)
            print(f"{RED}console exited during start (code {p.returncode}){RST}; last log lines of {s.out_file}:", file=sys.stderr)
            print(tail_text(s.out_file, 25), file=sys.stderr)
            return 5
        if api_ready(s):
            break
        time.sleep(0.4)
    else:
        print(f"{RED}console did not answer within {s.start_timeout_s}s{RST} (pid {p.pid} left running; see {s.out_file}); try ./status.sh or ./stop.sh", file=sys.stderr)
        return 6
    code, ds = http_json(s.url.rstrip("/") + "/api/datasets")
    n = len(ds) if isinstance(ds, list) else "?"
    print(f"{GREEN}console started{RST} (pid {p.pid}, {time.time() - t0:.1f}s)")
    print(f"  URL           {s.url}")
    print(f"  data dir      {s.data_dir}")
    print(f"  sessions root {s.sessions_root}  ({n} dataset(s))")
    print(f"  log           {s.out_file}   (app log {s.server_log}; ./scripts/logs.sh)")
    print("  next          ./status.sh   ./stop.sh")
    if a.open:
        if (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")) and shutil.which("xdg-open"):
            subprocess.Popen(["xdg-open", s.url], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        else:
            print("  (--open: no display / xdg-open available; open the URL manually)")
    return 0


def tail_text(path: Path, n=20) -> str:
    try:
        return "\n".join(Path(path).read_text(errors="replace").splitlines()[-n:])
    except OSError:
        return ""


# ----------------------------------------------------------------------------------------------- stop
def _alive(pid, ctime=None) -> bool:
    try:
        p = psutil.Process(pid)
        return p.status() != psutil.STATUS_ZOMBIE and (ctime is None or abs(p.create_time() - ctime) < 1.0)
    except (psutil.Error, OSError):
        return False


def cmd_stop(a):
    need_psutil()
    s = settings(a)
    inst = instance(s)
    if not inst:
        s.pid_file.unlink(missing_ok=True)
        busy, lp = listener(s.port)
        print("console is not running" + (f" (note: port {s.port} is held by another program, pid {lp}: not touched)" if busy else ""))
        return 0
    if not inst["managed"] and not a.force:
        print(f"a console (pid {inst['pid']}) listens on port {s.port} but was not started by start.sh (no PID file).")
        print("  stop it anyway with: ./stop.sh --force"); return 4
    pid = inst["pid"]
    root = psutil.Process(pid)
    kids = []
    try:
        kids = [(k.pid, k.create_time()) for k in root.children(recursive=True)]
    except psutil.Error:
        pass
    groups = set()
    own_pg = os.getpgid(0)
    for kp, _ in kids:
        try:
            pg = os.getpgid(kp)
            if pg > 1 and pg != own_pg and pg != os.getpgid(pid):
                groups.add(pg)
        except OSError:
            pass
    print(f"stopping console pid {pid} ({len(kids)} child process(es), {len(groups)} job process group(s))")
    os.kill(pid, signal.SIGTERM)                    # server: SIGTERM -> jobs' process groups terminated -> exit
    grace = 3.0 if a.force else float(s.stop_timeout_s)
    t0 = time.time()
    while _alive(pid) and time.time() - t0 < grace:
        time.sleep(0.2)
    forced = False
    if _alive(pid):
        print(f"  server did not exit within {grace:.0f}s: SIGKILL"); forced = True
        try: os.kill(pid, signal.SIGKILL)
        except OSError: pass
        time.sleep(0.5)
    # leftovers of OUR jobs (descendants recorded above + their process groups)
    for pg in groups:
        try: os.killpg(pg, signal.SIGTERM)
        except OSError: pass
    t1 = time.time()
    left = [(k, ct) for k, ct in kids if _alive(k, ct)]
    while left and time.time() - t1 < 4.0:
        time.sleep(0.2); left = [(k, ct) for k, ct in kids if _alive(k, ct)]
    if left:
        for pg in groups:
            try: os.killpg(pg, signal.SIGKILL)
            except OSError: pass
        for k, ct in left:
            try:
                if _alive(k, ct): os.kill(k, signal.SIGKILL)
            except OSError: pass
        time.sleep(0.5); left = [(k, ct) for k, ct in kids if _alive(k, ct)]
        print(f"  job processes needed SIGKILL: {len(kids) - len(left)}")
    s.pid_file.unlink(missing_ok=True)
    t2 = time.time()
    while not port_free(s.host, s.port) and time.time() - t2 < 6:
        time.sleep(0.3)
    freed = port_free(s.host, s.port)
    ok = not _alive(pid) and not left and freed
    print(f"{GREEN if ok else RED}{'stopped' if ok else 'stop incomplete'}{RST}: server {'gone' if not _alive(pid) else 'ALIVE'}, "
          f"job processes left {len(left)}, port {s.port} {'free' if freed else 'STILL BUSY'}{' (forced)' if forced else ''}")
    return 0 if ok else 1


# ----------------------------------------------------------------------------------------------- status
def run_states(data_dir: Path):
    out = {"runs": 0, "states": {}, "running": [], "failed": [], "items": []}
    rd = data_dir / "runs"
    if not rd.is_dir():
        return out
    for d in sorted(rd.iterdir()):
        rj = d / "run.json"
        if not rj.is_file(): continue
        try: j = json.loads(rj.read_text())
        except Exception: continue
        out["runs"] += 1
        st = j.get("state", "?"); out["states"][st] = out["states"].get(st, 0) + 1
        if st in ("running", "queued"): out["running"].append(d.name)
        if st == "failed": out["failed"].append({"run": d.name, "error": j.get("error")})
        out["items"].append({"run_id": d.name, "dataset_id": j.get("dataset_id"), "state": st, "created": j.get("created"), "finished": j.get("finished"), "tag": j.get("tag")})
    return out


def gpu_processes(pids):
    try:
        r = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10)
        res = []
        for ln in r.stdout.splitlines():
            if "," in ln:
                p, m = [x.strip() for x in ln.split(",")[:2]]
                if p.isdigit() and int(p) in pids:
                    res.append({"pid": int(p), "mib": float(m) if m.replace('.', '').isdigit() else None})
        return res
    except Exception:
        return []


def cmd_status(a):
    need_psutil()
    s = settings(a)
    inst = instance(s)
    st = {"service": {"state": "up" if inst else "down", "url": s.url, "host": s.host, "port": s.port}, "version": get_version()}
    base = s.url.rstrip("/")
    if inst:
        pid = inst["pid"]
        try:
            ct = psutil.Process(pid).create_time()
            st["service"].update({"pid": pid, "managed": inst["managed"], "uptime_s": round(time.time() - ct), "started": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(ct))})
        except psutil.Error:
            st["service"]["pid"] = pid
        code, app = http_json(base + "/api/app")
        if code == 200 and isinstance(app, dict):
            st["version"] = app.get("version", st["version"]); st["app"] = {k: app.get(k) for k in ("name", "version", "baseline", "api_version", "capabilities", "gpu_peak_definition")}
        st["service"]["api"] = api_ready(s)
    dd = Path(s.data_dir)
    du_ = shutil.disk_usage(dd if dd.exists() else dd.parent) if (dd.exists() or dd.parent.exists()) else None
    st["data_dir"] = {"path": str(dd), "disk_free_gib": round(du_.free / 2**30, 1) if du_ else None, "disk_total_gib": round(du_.total / 2**30, 1) if du_ else None}
    sr = Path(s.sessions_root)
    dsets = None
    if inst:
        code, ds = http_json(base + "/api/datasets")
        if code == 200 and isinstance(ds, list): dsets = ds
    if dsets is not None:
        st["sessions"] = {"root": str(sr), "exists": sr.is_dir(), "count": len(dsets), "datasets": [{"id": d["id"], "quality": d.get("quality"), "sha256_ok": d.get("sha256_ok"), "has_cache": d.get("has_cache"), "runs": len(d.get("runs") or [])} for d in dsets]}
    else:
        n = sum(1 for p in sr.iterdir() if (p / "manifest.json").is_file()) if sr.is_dir() else 0
        st["sessions"] = {"root": str(sr), "exists": sr.is_dir(), "count": n}
    g = nvidia_info()
    gpu = {"available": g is not None}
    if g:
        gpu.update(g)
        pids = set()
        if inst:
            pids.add(inst["pid"])
            try: pids |= {k.pid for k in psutil.Process(inst["pid"]).children(recursive=True)}
            except psutil.Error: pass
        mine = gpu_processes(pids)
        gpu["our_processes"] = mine; gpu["our_total_mib"] = sum(x["mib"] or 0 for x in mine)
    st["gpu"] = gpu
    rs = run_states(dd)
    jobs = {"source": "filesystem", "runs": rs["runs"], "by_state": rs["states"], "running": rs["running"], "failed_runs": len(rs["failed"])}
    if inst:
        code, jl = http_json(base + "/api/jobs")
        if code == 200 and isinstance(jl, list):
            by = {}
            for j in jl: by[j.get("state")] = by.get(j.get("state"), 0) + 1
            jobs = {"source": "api", "runs": rs["runs"], "total": len(jl), "by_state": by, "running": [j.get("run_id") for j in jl if j.get("state") == "running"],
                    "queued": [j.get("run_id") for j in jl if j.get("state") == "queued"], "failed_runs": by.get("failed", 0)}
    st["jobs"] = jobs
    recent = []
    if inst:
        code, rl = http_json(base + "/api/runs")
        if code == 200 and isinstance(rl, list):
            for r in sorted(rl, key=lambda r: r.get("created") or "", reverse=True)[:a.runs]:
                fp = r.get("fusion_path") or {}
                recent.append({"run_id": r.get("run_id"), "state": r.get("state"), "mode": r.get("mode"), "post_state": r.get("post_state"), "voxel_m": r.get("voxel_m"),
                               "fusion": fp.get("badge"), "path": fp.get("path"), "gpu_peak_mib": fp.get("gpu_peak_mib"), "points": r.get("points"), "triangles": r.get("triangles"), "error": r.get("error")})
    st["recent_runs"] = recent
    caches = {}
    cd = dd / "cache"
    if cd.is_dir() and not a.fast:
        for d in sorted(cd.iterdir()):
            if d.is_dir(): caches[d.name] = round(du(d) / 2**20)
    st["caches_mib"] = caches
    import re
    quiet = re.compile(r'"(GET|HEAD) \S+ HTTP/[\d.]+" (200|206|304|404) ')
    try:
        tl = [x for x in s.out_file.read_text(errors="replace").splitlines()[-400:] if not quiet.search(x)]
    except OSError:
        tl = []
    st["log_tail"] = tl[-a.lines:]
    st["files"] = {"pid_file": str(s.pid_file), "console_log": str(s.out_file), "app_log": str(s.server_log)}
    if a.json:
        print(json.dumps(st, ensure_ascii=False, indent=1)); return 0 if inst else 1
    sv = st["service"]
    col = GREEN if inst else RED
    print(f"Insight mapping console  v{st['version']}   [{col}{sv['state'].upper()}{RST}]")
    if inst:
        print(f"  pid {sv.get('pid')}{'' if sv.get('managed') else ' (unmanaged: no PID file)'}   uptime {fmt_dur(sv.get('uptime_s', 0))}   since {sv.get('started')}")
        print(f"  URL  {s.url}   (api {'ok' if sv.get('api') else 'NOT answering'})")
    else:
        print(f"  not running (configured URL {s.url}); start with ./start.sh")
    d = st["data_dir"]
    print(f"  data dir   {d['path']}   disk free {d['disk_free_gib']} / {d['disk_total_gib']} GiB")
    ss = st["sessions"]
    print(f"  sessions   {ss['root']}   {ss['count']} dataset(s){'' if ss['exists'] else '  [directory missing]'}")
    for x in ss.get("datasets", []):
        print(f"    - {x['id']}  quality={x['quality']}  sha256={'ok' if x['sha256_ok'] else ('FAILED' if x['sha256_ok'] is False else 'unchecked')}  cache={'yes' if x['has_cache'] else 'no'}  runs={x['runs']}")
    if gpu["available"]:
        print(f"  GPU        {gpu['name']}  {gpu['mem_used_mib']:.0f}/{gpu['mem_total_mib']:.0f} MiB  util {gpu['util_pct']:.0f}%   ours: {gpu['our_total_mib']:.0f} MiB"
              + (" (" + ", ".join(f"pid {x['pid']}={x['mib']:.0f}" for x in gpu["our_processes"]) + ")" if gpu["our_processes"] else ""))
    else:
        print("  GPU        nvidia-smi unavailable")
    j = st["jobs"]
    print(f"  jobs       {j['source']}: " + (", ".join(f"{k}={v}" for k, v in sorted(j["by_state"].items())) or "none") + f"   ({j['runs']} run dir(s) on disk)")
    for r in j.get("running", []): print(f"    running: {r}")
    for r in j.get("queued", []): print(f"    queued:  {r}")
    for r in st["recent_runs"]:
        print(f"    run {r['run_id'].split('__', 1)[-1]:<34} {str(r['state']):<9} {str(r['mode'] or ''):<8} " + (f"[{r['fusion']}]" if r.get("fusion") else "")
              + (f" gpu peak {r['gpu_peak_mib']:.0f} MiB" if r.get("gpu_peak_mib") else "") + (f"  {r['error']}" if r.get("error") else ""))
    if st.get("app"):
        ap_ = st["app"]; print(f"  api        {ap_.get('name')} v{ap_.get('version')} (api {ap_.get('api_version')}, baseline {ap_.get('baseline')}), {len(ap_.get('capabilities') or [])} capabilities")
    if caches:
        print("  caches     " + ", ".join(f"{k} {v} MiB" for k, v in caches.items()) + f"   (total {sum(caches.values())} MiB; ./scripts/mapping_clean.sh)")
    elif a.fast:
        print("  caches     (skipped: --fast)")
    else:
        print("  caches     none")
    print(f"  log        {s.out_file}")
    for ln in st["log_tail"]: print(f"    {DIM}| {ln[:200]}{RST}")
    return 0 if inst else 1


# ----------------------------------------------------------------------------------------------- logs
LV = {"DEBUG": 10, "INFO": 20, "WARN": 30, "WARNING": 30, "ERROR": 40}


def fmt_log(it) -> str:
    col = {"WARN": YELLOW, "ERROR": RED}.get(it.get("level"), "")
    stage = f"/{it['stage']}" if it.get("stage") else ""
    run = f" [{it['run']}]" if it.get("run") else ""
    return f"{it.get('t', '')} {col}{(it.get('level') or 'INFO'):<5}{RST} {it.get('src', '')}{stage}{run} {it.get('msg', '')}"


def resolve_run(s, token):
    rd = Path(s.data_dir) / "runs"
    names = sorted(p.name for p in rd.iterdir()) if rd.is_dir() else []
    if token in names: return token
    hit = [n for n in names if token in n]
    if len(hit) == 1: return hit[0]
    die(f"run '{token}' " + ("is ambiguous: " + ", ".join(hit[-5:]) if hit else "not found"), 2)


def disk_logs(s, run, minlv, q, n, follow):
    f = (Path(s.data_dir) / "runs" / run / "job.log") if run else s.server_log
    if not f.is_file(): die(f"no log file {f}", 1)

    def parse(line):
        try: return json.loads(line)
        except Exception: return {"msg": line, "level": "INFO", "src": ""}

    def keep(it):
        return LV.get((it.get("level") or "INFO").upper(), 20) >= minlv and (not q or q.lower() in (it.get("msg", "") + it.get("src", "")).lower())
    lines = f.read_text(errors="replace").splitlines()
    items = [it for it in (parse(x) for x in lines if x.strip()) if keep(it)]
    for it in items[-n:]: print(fmt_log(it))
    if follow:
        pos = f.stat().st_size
        try:
            while True:
                time.sleep(1.0)
                if f.stat().st_size > pos:
                    with open(f, "r", errors="replace") as fh:
                        fh.seek(pos); chunk = fh.read(); pos = fh.tell()
                    for x in chunk.splitlines():
                        it = parse(x)
                        if keep(it): print(fmt_log(it), flush=True)
        except KeyboardInterrupt:
            pass


def cmd_logs(a):
    s = settings(a)
    if a.raw:
        f = s.out_file
        if not f.is_file(): die(f"no console output file {f}")
        print(tail_text(f, a.n))
        if a.follow:
            os.execvp("tail", ["tail", "-n", "0", "-F", str(f)])
        return 0
    run = resolve_run(s, a.run) if a.run else None
    minlv = LV.get((a.level or "").upper(), 0)
    inst = instance(s) if psutil else None
    if inst and not a.disk:
        base = s.url.rstrip("/")
        from urllib.parse import urlencode
        since = 0
        first = True
        try:
            while True:
                qs = {"run": run or "*", "since": since, "limit": 100000}
                if a.level: qs["level"] = a.level.upper()
                if a.grep: qs["q"] = a.grep
                code, d = http_json(base + "/api/logs?" + urlencode(qs), 10)
                if code != 200 or not isinstance(d, dict):
                    die(f"/api/logs failed ({code})")
                items = d["items"]
                if first: items = items[-a.n:]; first = False
                for it in items: print(fmt_log(it), flush=True)
                since = d["next"]
                if not a.follow: break
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        return 0
    if not a.disk: print(f"{DIM}(server is down: reading the log files on disk){RST}", file=sys.stderr)
    disk_logs(s, run, minlv, a.grep, a.n, a.follow)
    return 0


# ----------------------------------------------------------------------------------------------- clean
def cmd_clean(a):
    s = settings(a)
    dd = Path(s.data_dir).resolve()
    sess = Path(s.sessions_root).resolve()
    if dd == sess or sess in dd.parents or dd in sess.parents:
        die("data dir and sessions root overlap: refusing to clean")
    runs_dir, cache_dir = dd / "runs", dd / "cache"
    up = bool(psutil and instance(s))
    rs = run_states(dd)
    active_ds = set()
    items = []   # dicts: kind,path,size,why,id
    now = time.time()

    def ts(x):
        try: return time.mktime(time.strptime(x[:19], "%Y-%m-%dT%H:%M:%S"))
        except Exception: return None
    byds = {}
    for r in rs["items"]:
        r["_ts"] = ts(r["created"] or "") or (runs_dir / r["run_id"]).stat().st_mtime
        byds.setdefault(r["dataset_id"], []).append(r)
        if r["state"] in ("running", "queued"): active_ds.add(r["dataset_id"])
    keep_n = a.keep_last
    if keep_n == -1: keep_n = s.keep_runs
    cand = {}
    for ds_id, lst in byds.items():
        lst.sort(key=lambda r: r["_ts"], reverse=True)
        for i, r in enumerate(lst):
            why = []
            if r["state"] in ("running", "queued"): continue
            if a.run and any(x in r["run_id"] for x in a.run): why.append("selected")
            if a.failed and r["state"] in ("failed", "cancelled"): why.append(f"state={r['state']}")
            if a.older_than is not None and (now - r["_ts"]) > a.older_than * 86400: why.append(f"older than {a.older_than} d")
            if keep_n is not None and i >= keep_n: why.append(f"beyond newest {keep_n} of its dataset")
            if why: cand[r["run_id"]] = (r, why)
    run_size = {}
    for r in rs["items"]:
        run_size[r["run_id"]] = du(runs_dir / r["run_id"])
    for rid, (r, why) in cand.items():
        items.append({"kind": "run", "id": rid, "path": runs_dir / rid, "size": run_size[rid], "why": "; ".join(why)})
    if cache_dir.is_dir():
        for d in sorted(cache_dir.iterdir()):
            if not d.is_dir(): continue
            if d.name in active_ds: continue
            why = []
            if a.caches: why.append("all caches selected")
            if a.cache and any(x in d.name for x in a.cache): why.append("selected by --cache")
            if a.orphan_caches and not (sess / d.name / "manifest.json").is_file(): why.append("session no longer in sessions root")
            if a.old_caches is not None:
                days = a.old_caches if a.old_caches >= 0 else s.cache_max_age_days
                last = max([d.stat().st_mtime] + [r["_ts"] for r in byds.get(d.name, [])])
                if now - last > days * 86400: why.append(f"unused for > {days} d")
            if why: items.append({"kind": "cache", "id": d.name, "path": d, "size": du(d), "why": "; ".join(why)})
    if a.old_logs:
        for f in sorted((dd / "run").glob("server.out.*")) if (dd / "run").is_dir() else []:
            items.append({"kind": "log", "id": f.name, "path": f, "size": f.stat().st_size, "why": "rotated console log"})
    # inventory
    print(f"data dir {dd}   server {'UP' if up else 'down'}   (raw sessions in {sess} are never touched)")
    tot_runs = sum(run_size.values()); tot_cache = sum(du(d) for d in cache_dir.iterdir() if d.is_dir()) if cache_dir.is_dir() else 0
    print(f"inventory: {len(rs['items'])} run(s) {fmt_size(tot_runs)}, caches {fmt_size(tot_cache)}; active datasets (protected): {sorted(active_ds) or 'none'}")
    if a.list or not items:
        print("\nruns (newest first per dataset):")
        for ds_id, lst in sorted(byds.items()):
            print(f"  {ds_id}  cache={'yes' if (cache_dir / ds_id).is_dir() else 'no'}")
            for r in lst:
                print(f"    {r['run_id'].split('__', 1)[-1]:<28} {r['state']:<10} {fmt_size(run_size[r['run_id']]):>9}  {r['created'] or ''}")
        if cache_dir.is_dir():
            print("caches:")
            for d in sorted(cache_dir.iterdir()):
                if d.is_dir(): print(f"  {d.name:<36} {fmt_size(du(d)):>9}")
        if not items:
            print("\nnothing selected. selectors: --failed --older-than DAYS --keep-last [N] --run ID --caches --orphan-caches --old-caches [DAYS] --old-logs   (add --apply to delete)")
            return 0
    print(f"\n{'DELETING' if a.apply else 'DRY RUN - would delete'} {len(items)} item(s), {fmt_size(sum(i['size'] for i in items))}:")
    for i in items:
        print(f"  {i['kind']:<5} {i['id']:<62} {fmt_size(i['size']):>9}  {i['why']}")
    if not a.apply:
        print("\nnothing deleted (dry run). re-run with --apply to delete.")
        return 0
    freed = 0
    for i in items:
        p = Path(i["path"]).resolve()
        if not (dd in p.parents):
            print(f"  {RED}skip{RST} {p}: outside data dir"); continue
        try:
            if i["kind"] == "run" and up:
                code, _ = http_json(s.url.rstrip("/") + "/api/runs/" + i["id"], 30, "DELETE")
                if code != 200: print(f"  {RED}server refused to delete {i['id']} (HTTP {code}){RST}"); continue
            elif p.is_dir(): shutil.rmtree(p)
            else: p.unlink()
            freed += i["size"]
        except Exception as e:
            print(f"  {RED}failed{RST} {i['id']}: {e}")
    print(f"freed {fmt_size(freed)}")
    return 0


# ----------------------------------------------------------------------------------------------- reqs
def cmd_reqs(a):
    """Write a filtered requirements file: lines tagged `# sys:<module>` are dropped when the module is already importable
    (apt-provided packages must not be shadowed by pip copies)."""
    out, skipped = [], []
    for ln in Path(a.file).read_text().splitlines():
        if "# sys:" in ln:
            mod = ln.split("# sys:", 1)[1].split()[0]
            if importlib.util.find_spec(mod) is not None:
                skipped.append(ln.split("#")[0].strip()); continue
        out.append(ln)
    Path(a.out).write_text("\n".join(out) + "\n")
    if skipped: print("already provided by the system, not installed by pip: " + ", ".join(skipped))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("start"); add_cfg_args(p)
    p.add_argument("--foreground", action="store_true"); p.add_argument("--open", action="store_true"); p.set_defaults(f=cmd_start)
    p = sub.add_parser("stop"); add_cfg_args(p); p.add_argument("--force", action="store_true"); p.set_defaults(f=cmd_stop)
    p = sub.add_parser("status"); add_cfg_args(p)
    p.add_argument("--json", action="store_true"); p.add_argument("--fast", action="store_true", help="skip cache size scan")
    p.add_argument("--lines", type=int, default=5); p.add_argument("--runs", type=int, default=5, help="recent runs to list"); p.set_defaults(f=cmd_status)
    p = sub.add_parser("check"); add_cfg_args(p)
    p.add_argument("--deep", action="store_true", help="really import every module, test open3d CUDA")
    p.add_argument("--port-check", action="store_true"); p.add_argument("--no-config", action="store_true"); p.set_defaults(f=cmd_check)
    p = sub.add_parser("logs"); add_cfg_args(p)
    p.add_argument("--run"); p.add_argument("--level", choices=["debug", "info", "warn", "error"]); p.add_argument("--grep")
    p.add_argument("-n", type=int, default=100); p.add_argument("-f", "--follow", action="store_true")
    p.add_argument("--raw", action="store_true", help="console stdout/stderr file instead of the structured log")
    p.add_argument("--disk", action="store_true", help="read files even if the server is up"); p.set_defaults(f=cmd_logs)
    p = sub.add_parser("clean"); add_cfg_args(p)
    p.add_argument("--list", action="store_true"); p.add_argument("--apply", action="store_true")
    p.add_argument("--failed", action="store_true"); p.add_argument("--older-than", type=float, metavar="DAYS")
    p.add_argument("--keep-last", type=int, nargs="?", const=-1, default=None, metavar="N")
    p.add_argument("--run", action="append", default=[], metavar="ID")
    p.add_argument("--caches", action="store_true"); p.add_argument("--cache", action="append", default=[], metavar="DATASET", help="cache of one dataset (substring, repeatable)")
    p.add_argument("--orphan-caches", action="store_true")
    p.add_argument("--old-caches", type=int, nargs="?", const=-1, default=None, metavar="DAYS")
    p.add_argument("--old-logs", action="store_true"); p.set_defaults(f=cmd_clean)
    p = sub.add_parser("reqs"); p.add_argument("file"); p.add_argument("out"); p.set_defaults(f=cmd_reqs)
    a = ap.parse_args(argv)
    return a.f(a) or 0


if __name__ == "__main__":
    raise SystemExit(main())
