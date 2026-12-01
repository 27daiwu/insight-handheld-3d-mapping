"""Camera health / configuration samples taken (READ-ONLY web API, GET whitelist only) at the start, every minute and at the end of a recording.

extras/camera_status.jsonl (one JSON object per sample) is written by the supervisor, so it exists even if the console is closed. Fields come straight
from the camera API; nothing is estimated except `camera_minus_host_s` (camera wall clock - host wall clock, 1 s resolution of the API field).
EXPOSURE: fw 2.1.5 exposes no exposure / gain endpoint in the read-only API we are allowed to use -> recorded as {"available": false}; it is NOT guessed.
CALIBRATION: intrinsics / extrinsics are in the bag (CameraInfo + /tf_static) and extracted to derived/calibration.json (session_meta.py)."""
from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path

from . import camera_api

FILE = "camera_status.jsonl"
INTERVAL_S = 60.0
EXPOSURE_NOTE = "not available: the read-only camera API of fw 2.1.5 has no exposure/gain endpoint (not guessed)"


def sample(base: str | None = None, timeout: float = 1.5) -> dict:
    t0, w0 = time.monotonic(), time.time()
    rec = {"t_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(w0)), "host_wall_ns": time.time_ns(), "ok": False,
           "exposure": {"available": False, "note": EXPOSURE_NOTE}}
    base = base or camera_api.DEFAULT_BASE
    try:
        raw = {}
        for p in ("/api/system-info", "/api/stereo-format", "/api/camera-format", "/api/deep-flow", "/api/time-sync-setting", "/api/system-time", "/api/mode",
                  "/api/sensor-pose-cov"):
            raw[p] = camera_api._get(base, p, timeout)
            if p == "/api/system-info" and not isinstance(raw[p], dict):
                raise ValueError("bad system-info")
    except Exception as e:
        rec["error"] = f"{type(e).__name__}: {e}"[:200]
        rec["elapsed_ms"] = round((time.monotonic() - t0) * 1e3)
        return rec
    d = lambda p: (raw.get(p) or {}).get("data") or {}
    si, wall1 = raw["/api/system-info"], time.time()
    cam_epoch = (raw.get("/api/system-time") or {}).get("timestamp")
    rec.update(ok=True, temperature_c=si.get("temperature"), uptime=si.get("uptimeStr"), uptime_hours=si.get("uptimeHours"),
               stereo_format=d("/api/stereo-format").get("format"), stereo_hdr=d("/api/stereo-format").get("hdr"), color_format=d("/api/camera-format").get("format"),
               depth_enabled=d("/api/deep-flow").get("enabled"), depth_engine=d("/api/deep-flow").get("perception_engine"),
               time_sync_enabled=d("/api/time-sync-setting").get("enabled"), time_synced=d("/api/time-sync-setting").get("synced"),
               calibration_mode=d("/api/mode").get("calibrationMode"), publish_pose_cov=d("/api/sensor-pose-cov").get("publish_pose_cov"),
               camera_wall_clock_epoch=cam_epoch,
               camera_minus_host_s=None if cam_epoch is None else round(cam_epoch - (w0 + wall1) / 2, 1))
    rec["elapsed_ms"] = round((time.monotonic() - t0) * 1e3)
    return rec


def append(sdir: Path, rec: dict) -> None:
    from . import extras
    extras.append_line(sdir, FILE, json.dumps(rec, ensure_ascii=False))


def disabled() -> bool:
    return os.environ.get("INSIGHT_CAMERA_API") == "off"


class Sampler:
    """Background sampler owned by the supervisor: start sample immediately, then every INTERVAL_S; stop() takes the final one. Never raises."""

    def __init__(self, sdir: Path, base: str | None = None, interval: float = INTERVAL_S):
        self.sdir, self.base, self.interval = Path(sdir), base or os.environ.get("INSIGHT_CAMERA_API") or None, interval
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True, name="camera-status")

    def start(self):
        if not disabled():
            self._th.start()
        return self

    def _one(self, tag: str):
        try:
            r = sample(self.base)
            r["tag"] = tag
            append(self.sdir, r)
        except Exception:
            pass

    def _run(self):
        self._one("start")
        while not self._stop.wait(self.interval):
            self._one("periodic")

    def stop(self):
        if disabled() or not self._th.is_alive():
            return
        self._stop.set()
        self._th.join(5)
        self._one("end")
