"""Per-topic live statistics on a bounded window, computed with the existing stats.analyze().

All intervals/rates use the MONOTONIC clock (immune to the WSL2 wall-clock steps seen on this host); the wall clock is only used to
show 'last received'. Header stamps are used for delivered rate / jitter / loss, exactly as in `inspect` (DATA_CONTRACT RULE 1)."""
from __future__ import annotations

import threading
import time
from collections import deque

from ..stats import analyze

NS = 1_000_000_000


class TopicLive:
    def __init__(self, name: str, role: str, msg_type: str, nominal_hz: float | None, window_s: float = 10.0, maxlen: int = 6000,
                 static: bool = False):
        """`count` / `last_mono_ns` only ever reflect VALID messages (see validate.py); empty / undecodable ones go to `invalid`.
        static=True: CameraInfo / TF static style topic - one valid message is enough, it is never judged stale and never proves liveness."""
        self.name, self.role, self.type, self.nominal_hz = name, role, msg_type, nominal_hz
        self.static = static
        self.invalid = 0
        self.invalid_reason: str | None = None
        self.last_invalid_mono_ns: int | None = None
        self.window_ns = int(window_s * NS)
        self._d: deque = deque(maxlen=maxlen)          # (recv_mono_ns, stamp_ns|None)   -> bounded memory
        self._lock = threading.Lock()
        self.count = 0
        self.bytes = 0
        self.last_wall_ns: int | None = None
        self.first_mono_ns: int | None = None
        self.last_mono_ns: int | None = None
        self.last_stamp_ns: int | None = None          # newest header stamp (camera clock) of a VALID message

    def push(self, recv_mono_ns: int, stamp_ns: int | None, nbytes: int, wall_ns: int | None = None) -> None:
        with self._lock:
            self._d.append((recv_mono_ns, stamp_ns))
            self.count += 1
            self.bytes += nbytes
            self.last_wall_ns = wall_ns if wall_ns is not None else time.time_ns()
            self.last_mono_ns = recv_mono_ns
            if stamp_ns is not None:
                self.last_stamp_ns = stamp_ns
            if self.first_mono_ns is None:
                self.first_mono_ns = recv_mono_ns

    def push_invalid(self, recv_mono_ns: int, reason: str) -> None:
        with self._lock:
            self.invalid += 1
            self.invalid_reason = reason
            self.last_invalid_mono_ns = recv_mono_ns

    def snapshot(self, now_mono_ns: int | None = None, now_wall_ns: int | None = None) -> dict:
        now_mono_ns = now_mono_ns if now_mono_ns is not None else time.monotonic_ns()
        now_wall_ns = now_wall_ns if now_wall_ns is not None else time.time_ns()
        with self._lock:
            items = [x for x in self._d if x[0] >= now_mono_ns - self.window_ns]
            count, nbytes, last_wall = self.count, self.bytes, self.last_wall_ns
            last_mono = self._d[-1][0] if self._d else None
            invalid, inv_reason = self.invalid, self.invalid_reason
        out = {"topic": self.name, "role": self.role, "type": self.type, "nominal_hz": self.nominal_hz, "count": count, "bytes": nbytes,
               "window_s": self.window_ns / NS, "window_n": len(items),
               "static": self.static, "invalid": invalid, "invalid_reason": inv_reason}
        out["last_wall_ns"] = last_wall
        out["last_stamp_ns"] = self.last_stamp_ns
        out["age_s"] = None if last_mono is None else round((now_mono_ns - last_mono) / NS, 3)
        if len(items) >= 3:
            recv = [x[0] for x in items]
            stamps = [x[1] for x in items]
            st = analyze(stamps, recv, 1.5, self.nominal_hz)
            out["recv_rate_hz"] = st.get("recv_rate_hz")
            out["delivered_hz"] = st.get("stamp_mean_rate_hz") or st.get("recv_rate_hz")    # DATA_CONTRACT 5.1: delivered (mean) rate
            out["stamp_jitter_ms"] = st.get("period_jitter_ms")
            out["stamp_max_gap_ms"] = st.get("max_gap_ms")
            out["stamp_gap_events"] = st.get("gap_events")
            out["stamp_non_monotonic"] = st.get("non_monotonic")
            d = sorted((b - a) / 1e6 for a, b in zip(recv, recv[1:]))
            out["recv_interval_ms"] = {"min": round(d[0], 2), "p50": round(d[len(d) // 2], 2), "p99": round(d[int(len(d) * 0.99)], 2), "max": round(d[-1], 2)}
        out["status"] = self._status(out)
        return out

    def _status(self, o: dict) -> str:
        if o["count"] == 0:
            return "invalid" if o.get("invalid") else "no_data"      # only empty / undecodable samples so far: still no data
        if self.static:
            return "ok"                       # CameraInfo / tf_static need not be published continuously
        nom = self.nominal_hz
        if nom is None:                       # latched / unknown nominal rate (e.g. /tf_static): staleness cannot be judged
            return "ok"
        if o["age_s"] is not None and o["age_s"] > max(3.0 / nom if nom else 1.0, 1.0):
            return "stale"
        hz = o.get("delivered_hz")
        if nom and hz is not None and hz < 0.9 * nom:
            return "slow"
        return "ok"


class LatestSlot:
    """Bounded 'queue' of size 1 for preview frames: a new frame replaces the old one (latest frame wins, nothing accumulates)."""

    def __init__(self, seq_start: int = 0, max_age_s: float | None = None):
        # seq_start: a slot re-created after a camera re-plug continues the sequence numbers, so a (role, seq) render cache keyed on the
        # old slot can never serve a stale JPEG for the new camera.
        self._lock = threading.Lock()
        self._item = None
        self.seq = seq_start
        self.max_age_s = max_age_s        # a frame older than this is not served any more (frozen picture of an unplugged camera)
        self._put_mono = 0
        self.dropped = 0          # frames overwritten before anybody rendered them

    def put(self, data: bytes, wall_ns: int, stamp_ns: int | None) -> None:
        with self._lock:
            if self._item is not None and not self._item[3]:
                self.dropped += 1
            self.seq += 1
            self._put_mono = time.monotonic_ns()
            self._item = (self.seq, data, wall_ns, False, stamp_ns)

    def get(self):
        """-> (seq, data, wall_ns, stamp_ns) or None; marks the frame as consumed."""
        with self._lock:
            if self._item is None:
                return None
            if self.max_age_s is not None and time.monotonic_ns() - self._put_mono > self.max_age_s * NS:
                return None
            seq, data, wall, _c, stamp = self._item
            self._item = (seq, data, wall, True, stamp)
            return seq, data, wall, stamp

    def fresh(self, max_age_s: float | None = None) -> bool:
        """True when a frame younger than max_age exists (does not consume it)."""
        with self._lock:
            if self._item is None:
                return False
            age = (time.monotonic_ns() - self._put_mono) / NS
            return age < (max_age_s if max_age_s is not None else (self.max_age_s if self.max_age_s is not None else 1e9))

    def clear(self):
        with self._lock:
            self._item = None
