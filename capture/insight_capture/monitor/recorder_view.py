"""READ-ONLY view of the recorder (reads session.json / manifest.json / delivery.json; never writes in the session directory)."""
from __future__ import annotations

import time
from pathlib import Path

from .. import sysinfo
from ..session import BAG, MANIFEST, STATE, active_session, bag_size, pid_alive, read_json, resolve_session

NS = 1_000_000_000


class RecorderView:
    def __init__(self, root: Path, speed_window_s: float = 5.0):
        self.root = Path(root)
        self.speed_window_s = speed_window_s
        self._samples: list[tuple[float, int]] = []         # (monotonic, bytes) for write speed
        self._hb: tuple[str | None, float] | None = None     # (heartbeat string, monotonic when first seen)
        self._sid = None

    def status(self) -> dict:
        now = time.monotonic()
        d = active_session(self.root)
        active = d is not None
        if d is None:
            d = resolve_session(self.root, "latest")
        out: dict = {"root": str(self.root), "active": active, "session": None}
        try:
            out["disk"] = sysinfo.disk_info(self.root)
        except Exception as e:                                 # monitoring must never raise
            out["disk"] = {"error": str(e)}
        if d is None:
            return out
        st = read_json(d / STATE, {}) or {}
        man = read_json(d / MANIFEST, {}) or {}
        size = bag_size(d / BAG)
        if d.name != self._sid:
            self._sid, self._samples, self._hb = d.name, [], None
        self._samples.append((now, size))
        while len(self._samples) > 2 and now - self._samples[1][0] > self.speed_window_s:     # keep one sample older than the window
            self._samples.pop(0)
        speed = None
        if len(self._samples) >= 2 and self._samples[-1][0] > self._samples[0][0]:
            speed = (self._samples[-1][1] - self._samples[0][1]) / (self._samples[-1][0] - self._samples[0][0])
        hb = st.get("heartbeat_utc")
        if self._hb is None or self._hb[0] != hb:
            self._hb = (hb, now)
        delivery = read_json(d / "delivery.json", None)
        out["session"] = {
            "id": d.name, "path": str(d), "state": st.get("status") or man.get("status"), "stop_reason": st.get("stop_reason") or man.get("stop_reason"),
            "elapsed_s": st.get("elapsed_s"), "bag_bytes": size, "write_bytes_per_s": None if speed is None else int(speed),
            "heartbeat_age_s": None if not active else round(now - self._hb[1], 1), "supervisor_alive": pid_alive(st.get("supervisor_pid")),
            "free_gb_reported": st.get("free_gb"), "events": (st.get("events") or [])[-5:], "firmware": (man.get("camera") or {}).get("firmware"),
            "depth_enabled": (man.get("depth") or {}).get("enabled"), "delivery": delivery,
        }
        return out
