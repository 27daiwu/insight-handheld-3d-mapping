"""P1.5 C — GPU memory metering (this process only) via NVML (ctypes), nvidia-smi fallback.

``GpuMeter`` samples the memory that the *current process* holds on the GPU (CUDA context + Open3D caching allocator
+ kernels) in a background thread, so the true peak of a code section is measured, not just the value at the end.
"""
from __future__ import annotations

import ctypes
import os
import subprocess
import threading
import time


class _Nvml:
    """Minimal NVML binding (only what is needed)."""

    class _Proc(ctypes.Structure):
        _fields_ = [("pid", ctypes.c_uint), ("usedGpuMemory", ctypes.c_ulonglong),
                ("gpuInstanceId", ctypes.c_uint), ("computeInstanceId", ctypes.c_uint)]

    class _Mem(ctypes.Structure):
        _fields_ = [("total", ctypes.c_ulonglong), ("free", ctypes.c_ulonglong), ("used", ctypes.c_ulonglong)]

    def __init__(self, index: int = 0):
        self.lib = ctypes.CDLL("libnvidia-ml.so.1")
        if self.lib.nvmlInit_v2() != 0:
            raise RuntimeError("nvmlInit failed")
        self.h = ctypes.c_void_p()
        if self.lib.nvmlDeviceGetHandleByIndex_v2(index, ctypes.byref(self.h)) != 0:
            raise RuntimeError("nvmlDeviceGetHandleByIndex failed")

    def process_mib(self, pid: int) -> float | None:
        n = ctypes.c_uint(64)
        arr = (self._Proc * 64)()
        r = self.lib.nvmlDeviceGetComputeRunningProcesses_v2(self.h, ctypes.byref(n), arr)
        if r != 0:
            r = self.lib.nvmlDeviceGetComputeRunningProcesses(self.h, ctypes.byref(n), arr)
            if r != 0:
                return None
        for i in range(n.value):
            if arr[i].pid == pid:
                return arr[i].usedGpuMemory / 2 ** 20
        return 0.0

    def device_mib(self):
        m = self._Mem()
        if self.lib.nvmlDeviceGetMemoryInfo(self.h, ctypes.byref(m)) != 0:
            return None
        return {"total": m.total / 2 ** 20, "free": m.free / 2 ** 20, "used": m.used / 2 ** 20}


_NV = None


def _nvml():
    global _NV
    if _NV is None:
        try:
            _NV = _Nvml()
        except Exception:
            _NV = False
    return _NV or None


def process_gpu_mib(pid: int | None = None) -> float | None:
    """GPU memory [MiB] held by `pid` (default: this process)."""
    pid = pid or os.getpid()
    nv = _nvml()
    if nv is not None:
        v = nv.process_mib(pid)
        if v is not None:
            return v
    try:
        out = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10).stdout
        for ln in out.strip().splitlines():
            p, m = [x.strip() for x in ln.split(",")]
            if int(p) == pid:
                return float(m)
        return 0.0
    except Exception:
        return None


def device_gpu_mib() -> dict | None:
    """{'total','free','used'} MiB of the whole device (shared with other processes)."""
    nv = _nvml()
    if nv is not None:
        d = nv.device_mib()
        if d:
            return d
    try:
        o = subprocess.run(["nvidia-smi", "--query-gpu=memory.total,memory.free,memory.used", "--format=csv,noheader,nounits"],
                           capture_output=True, text=True, timeout=10).stdout.split(",")
        t, f, u = [float(x) for x in o]
        return {"total": t, "free": f, "used": u}
    except Exception:
        return None


def free_gpu_mib() -> float | None:
    d = device_gpu_mib()
    return None if d is None else d["free"]


class GpuMeter:
    """Background sampler of this process' GPU memory.  Use as context manager or start()/stop().

        with GpuMeter() as m:
            ...
        m.peak_mib, m.last_mib, m.base_mib
    """

    def __init__(self, period_s: float = 0.02):
        self.period = period_s
        self._stop = threading.Event()
        self._th = None
        self.peak_mib = 0.0
        self.last_mib = 0.0
        self.base_mib = 0.0
        self.samples = 0
        self.trace: list[tuple[float, float]] = []
        self.keep_trace = False
        self._t0 = 0.0

    def _loop(self):
        while not self._stop.is_set():
            v = process_gpu_mib()
            if v is not None:
                self.last_mib = v
                if v > self.peak_mib:
                    self.peak_mib = v
                self.samples += 1
                if self.keep_trace:
                    self.trace.append((time.time() - self._t0, v))
            self._stop.wait(self.period)

    def start(self):
        self.base_mib = process_gpu_mib() or 0.0
        self.peak_mib = self.base_mib
        self._t0 = time.time()
        self._stop.clear()
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        return self

    def reset_peak(self):
        self.peak_mib = process_gpu_mib() or self.last_mib

    def stop(self):
        self._stop.set()
        if self._th is not None:
            self._th.join(timeout=2)
        v = process_gpu_mib()
        if v is not None:
            self.last_mib = v
            self.peak_mib = max(self.peak_mib, v)
        return self.peak_mib

    def __enter__(self):
        return self.start()

    def __exit__(self, *a):
        self.stop()
