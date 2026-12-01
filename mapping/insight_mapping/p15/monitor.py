"""Resource monitor: one persistent 1 Hz thread (psutil + nvidia-smi), history ring buffer, per-job process-tree RSS / GPU memory."""
from __future__ import annotations

import shutil
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

import psutil

NVSMI = shutil.which("nvidia-smi")


def _run(cmd, timeout=5):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout
    except Exception:
        return ""


def gpu_query() -> dict | None:
    """Static/dynamic GPU numbers via ONE nvidia-smi call; None when unavailable."""
    if not NVSMI:
        return None
    out = _run([NVSMI, "--query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu,power.draw",
                "--format=csv,noheader,nounits"])
    ln = out.strip().splitlines()[:1]
    if not ln:
        return None
    p = [x.strip() for x in ln[0].split(",")]
    if len(p) < 6:
        return None

    def f(x):
        try: return float(x)
        except Exception: return None
    return {"name": p[0], "util_pct": f(p[1]), "mem_used_mib": f(p[2]), "mem_total_mib": f(p[3]), "temp_c": f(p[4]), "power_w": f(p[5])}


def gpu_apps() -> dict[int, float]:
    if not NVSMI:
        return {}
    res = {}
    for ln in _run([NVSMI, "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"]).strip().splitlines():
        try:
            a, b = [x.strip() for x in ln.split(",")]
            res[int(a)] = float(b)
        except Exception:
            pass
    return res


def gpu_free_mib() -> float | None:
    g = gpu_query()
    return None if not g or g["mem_total_mib"] is None else g["mem_total_mib"] - g["mem_used_mib"]


def tree_pids(pid: int) -> list[int]:
    try:
        p = psutil.Process(pid)
        return [pid] + [c.pid for c in p.children(recursive=True)]
    except Exception:
        return []


class Monitor:
    def __init__(self, data_dir: Path, bus=None, history: int = 120, interval: float = 1.0, gpu_warn_mib: float = 20000):
        self.data_dir = Path(data_dir); self.bus = bus; self.interval = interval
        self.hist: deque = deque(maxlen=history)
        self.job_pid_fn = lambda: None         # -> pid of the running job's process group leader, or None
        self.gpu_warn_mib = gpu_warn_mib
        self._last = None; self._stop = threading.Event(); self._th = None; self._warned = 0.0
        self.peak = {"rss_mib": 0.0, "gpu_mib": 0.0}
        self._lock = threading.Lock()
        psutil.cpu_percent(None)

    def start(self):
        if self._th and self._th.is_alive():
            return
        self._th = threading.Thread(target=self._loop, name="p15-monitor", daemon=True); self._th.start()

    def stop(self):
        self._stop.set()

    def reset_peak(self):
        self.peak = {"rss_mib": 0.0, "gpu_mib": 0.0}

    def sample(self) -> dict:
        vm = psutil.virtual_memory()
        s = {"t": time.time(), "cpu_pct": psutil.cpu_percent(None), "cpu_cores": psutil.cpu_count(logical=True),
             "ram_used_mib": round((vm.total - vm.available) / 2 ** 20, 1), "ram_total_mib": round(vm.total / 2 ** 20, 1),
             "gpu": gpu_query(), "disk_free_gib": None, "job_rss_mib": None, "job_gpu_mib": None}
        try:
            s["disk_free_gib"] = round(shutil.disk_usage(self.data_dir).free / 2 ** 30, 2)
        except Exception:
            pass
        pid = self.job_pid_fn()
        if pid:
            pids = tree_pids(pid)
            if pids:
                rss = 0
                for q in pids:
                    try: rss += psutil.Process(q).memory_info().rss
                    except Exception: pass
                s["job_rss_mib"] = round(rss / 2 ** 20, 1)
                self.peak["rss_mib"] = max(self.peak["rss_mib"], s["job_rss_mib"])
                apps = gpu_apps()
                if apps:
                    s["job_gpu_mib"] = round(sum(apps.get(q, 0.0) for q in pids), 1)
                    self.peak["gpu_mib"] = max(self.peak["gpu_mib"], s["job_gpu_mib"])
        g = s["gpu"]
        if g and g["mem_used_mib"] and g["mem_used_mib"] > self.gpu_warn_mib and time.time() - self._warned > 60 and self.bus:
            self._warned = time.time()
            self.bus.warn("monitor", f"GPU memory in use {g['mem_used_mib']:.0f} MiB > {self.gpu_warn_mib:.0f} MiB soft limit (shared GPU)")
        return s

    def _loop(self):
        while not self._stop.is_set():
            t0 = time.time()
            try:
                s = self.sample()
                with self._lock:
                    self._last = s; self.hist.append(s)
                if self.bus:
                    self.bus.publish_event("resources", s)
            except Exception as e:          # monitor must never die
                if self.bus:
                    self.bus.log("DEBUG", "monitor", f"sample failed: {e}", persist=False)
            self._stop.wait(max(0.05, self.interval - (time.time() - t0)))

    def snapshot(self) -> dict:
        with self._lock:
            last = dict(self._last) if self._last else self.sample()
            hist = list(self.hist)
        last["history"] = hist[-120:]
        last["job_peak_rss_mib"] = self.peak["rss_mib"] or None
        last["job_peak_gpu_mib"] = self.peak["gpu_mib"] or None
        return last
