"""P1.7 — the ONE definition of "GPU peak" used by predictions, budgets, reports and the UI.

    GPU peak [MiB] = max over time of  sum_{pid in job process tree} nvidia-smi/NVML per-pid ``used_memory``

``used_memory`` of a process includes the CUDA context (kernels/modules), cuBLAS/cuDNN workspaces and the Open3D caching allocator pool
(held memory, not only live tensors).  The same definition is used by

* ``p15.budget`` (``MemModel`` predicts exactly this quantity, ``gpu_budget_mib`` is a limit on it, ``auto_budget_mib`` is expressed in it),
* ``fusion_path.actual.gpu_peak_mib`` / ``fusion_path.attempts[].gpu_peak_mib`` (pipeline-internal sampler, 50 ms NVML, whole fusion stage
  incl. the planning dry passes) and the job-level sampler of ``p15.jobs`` (0.5 s nvidia-smi, whole job; the larger of both is reported),
* the UI (run badge "blocks · 10 mm · 3.4 GB", quality / job panels).

Secondary, explicitly named fields: ``gpu_peak_self_mib`` (the fusion code's own in-process meter: p14 samples every 50 frames and
misses the extraction peak, p15 ``GpuMeter`` starts after the planning pass) — never used for budgets or predictions.
"""
from __future__ import annotations

import os
import threading
import time

DEFINITION = ("max over time of nvidia-smi/NVML per-pid used_memory summed over the job process tree "
              "(includes CUDA context + allocator pool)")
DEFINITION_ZH = "GPU 峰值 = 作业进程树各进程 nvidia-smi 按进程显存（含 CUDA context 与分配器缓存池）之和随时间的最大值"


def tree_pids(pid: int) -> list[int]:
    try:
        import psutil
        p = psutil.Process(pid)
        return [pid] + [c.pid for c in p.children(recursive=True)]
    except Exception:
        return [pid]


def _all_process_mib() -> dict | None:
    """{pid: MiB} of every compute process on the device (NVML, fast); None when NVML is unavailable."""
    try:
        import ctypes
        from . import bt_gpu
        nv = bt_gpu._nvml()
        if nv is None:
            return None
        n = ctypes.c_uint(128)
        arr = (nv._Proc * 128)()
        r = nv.lib.nvmlDeviceGetComputeRunningProcesses_v2(nv.h, ctypes.byref(n), arr)
        if r != 0:
            r = nv.lib.nvmlDeviceGetComputeRunningProcesses(nv.h, ctypes.byref(n), arr)
            if r != 0:
                return None
        return {int(arr[i].pid): arr[i].usedGpuMemory / 2 ** 20 for i in range(n.value)}
    except Exception:
        return None


def all_process_mib() -> dict:
    d = _all_process_mib()
    if d is not None:
        return d
    from .monitor import gpu_apps
    return gpu_apps()


class TreeGpuSampler(threading.Thread):
    """Samples the per-pid GPU memory summed over the process tree of ``pid`` (default: this process).

    ``mark(name)`` closes a phase: ``phases[name]`` = peak since the previous mark.  ``peak_mib`` is the overall peak (definition above)."""

    def __init__(self, pid: int | None = None, period_s: float = 0.05, keep_trace: bool = False):
        super().__init__(daemon=True, name="p15-gpupeak")
        self.pid = pid or os.getpid()
        self.period = period_s
        self.stop_ev = threading.Event()
        self.peak_mib = 0.0
        self.last_mib = 0.0
        self.base_mib = 0.0
        self.samples = 0
        self.phases: dict[str, float] = {}
        self._phase_peak = 0.0
        self.keep_trace = keep_trace
        self.trace: list[tuple[float, float]] = []
        self._t0 = time.time()
        self._tree_t = 0.0
        self._pids = [self.pid]

    def sample_once(self) -> float:
        now = time.time()
        if now - self._tree_t > 1.0:                      # process tree changes rarely
            self._pids = tree_pids(self.pid); self._tree_t = now
        apps = all_process_mib()
        v = float(sum(apps.get(q, 0.0) for q in self._pids))
        self.last_mib = v
        self.peak_mib = max(self.peak_mib, v)
        self._phase_peak = max(self._phase_peak, v)
        self.samples += 1
        if self.keep_trace:
            self.trace.append((round(now - self._t0, 3), round(v, 1)))
        return v

    def run(self):
        while not self.stop_ev.is_set():
            try:
                self.sample_once()
            except Exception:
                pass
            self.stop_ev.wait(self.period)

    def start(self):
        try:
            self.base_mib = self.sample_once()
        except Exception:
            pass
        super().start()
        return self

    def mark(self, name: str) -> float:
        try:
            self.sample_once()
        except Exception:
            pass
        self.phases[name] = round(max(self._phase_peak, self.phases.get(name, 0.0)), 1)
        self._phase_peak = self.last_mib
        return self.phases[name]

    def stop(self) -> float:
        self.stop_ev.set()
        if self.is_alive():
            self.join(timeout=2)
        try:
            self.sample_once()
        except Exception:
            pass
        return self.peak_mib

    def result(self) -> dict:
        return {"gpu_peak_mib": round(self.peak_mib, 1) if self.samples else None, "gpu_phase_peaks_mib": dict(self.phases),
                "gpu_base_mib": round(self.base_mib, 1), "gpu_samples": self.samples, "gpu_peak_source": "pipeline " + DEFINITION}
