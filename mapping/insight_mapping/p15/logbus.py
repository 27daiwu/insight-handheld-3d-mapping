"""Unified log bus: sequence numbers, levels, JSONL persistence (per run job.log + global server.log), SSE fan-out, query.

Item = {"seq", "t" (ISO local), "level" INFO|WARN|ERROR (DEBUG allowed), "src", "stage", "msg", "run"}.
`publish_event` fans out arbitrary SSE events (job / resources / run) to the same subscribers.
"""
from __future__ import annotations

import json
import queue
import threading
import time
from collections import deque
from pathlib import Path

LEVELS = {"DEBUG": 10, "INFO": 20, "WARN": 30, "ERROR": 40}


def now_iso() -> str:
    t = time.time()
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d}"


class LogBus:
    def __init__(self, server_log: Path | None = None, ring: int = 50000, run_dir_of=None):
        self._lock = threading.RLock()
        self._seq = 0
        self._ring = deque(maxlen=ring)
        self._subs: list[queue.Queue] = []
        self._hydrated: set[str] = set()
        self._files: dict[str, object] = {}
        self.run_dir_of = run_dir_of          # callable run_id -> Path | None (where job.log lives)
        self._server_fh = None
        if server_log is not None:
            Path(server_log).parent.mkdir(parents=True, exist_ok=True)
            self._server_fh = open(server_log, "a", buffering=1, encoding="utf-8")

    # ------------------------------------------------------------------ writing
    def log(self, level: str, src: str, msg: str, run: str | None = None, stage: str | None = None, t: str | None = None,
            persist: bool = True) -> dict:
        level = level.upper() if level.upper() in LEVELS else "INFO"
        with self._lock:
            self._seq += 1
            item = {"seq": self._seq, "t": t or now_iso(), "level": level, "src": src, "stage": stage, "msg": str(msg), "run": run}
            self._ring.append(item)
            rec = json.dumps({k: item[k] for k in ("t", "level", "src", "stage", "msg")}, ensure_ascii=False)
            if persist:
                if run:
                    fh = self._run_fh(run)
                    if fh:
                        fh.write(rec + "\n")
                if self._server_fh:
                    self._server_fh.write(json.dumps({**json.loads(rec), "run": run}, ensure_ascii=False) + "\n")
        self._fan("log", item)
        return item

    def info(self, src, msg, **kw): return self.log("INFO", src, msg, **kw)
    def warn(self, src, msg, **kw): return self.log("WARN", src, msg, **kw)
    def error(self, src, msg, **kw): return self.log("ERROR", src, msg, **kw)

    def _run_fh(self, run):
        fh = self._files.get(run)
        if fh is None:
            d = self.run_dir_of(run) if self.run_dir_of else None
            if d is None or not Path(d).is_dir():
                return None
            fh = open(Path(d) / "job.log", "a", buffering=1, encoding="utf-8")
            self._files[run] = fh
            self._hydrated.add(run)      # live entries of this run are already in the ring
        return fh

    def close_run(self, run: str):
        with self._lock:
            fh = self._files.pop(run, None)
            if fh:
                try: fh.close()
                except Exception: pass

    def _fan(self, event: str, data):
        with self._lock:
            subs = list(self._subs)
        for q in subs:
            try:
                q.put_nowait((event, data))
            except queue.Full:
                try:
                    q.get_nowait(); q.put_nowait((event, data))
                except Exception:
                    pass

    def publish_event(self, event: str, data):
        self._fan(event, data)

    def subscribe(self) -> queue.Queue:
        q = queue.Queue(maxsize=2000)
        with self._lock:
            self._subs.append(q)
        return q

    def unsubscribe(self, q):
        with self._lock:
            if q in self._subs:
                self._subs.remove(q)

    # ------------------------------------------------------------------ reading
    def _hydrate(self, run: str):
        """Load a finished run's job.log into the ring once (entries get fresh seq numbers, are not fanned out)."""
        if run in self._hydrated:
            return
        self._hydrated.add(run)
        d = self.run_dir_of(run) if self.run_dir_of else None
        f = Path(d) / "job.log" if d else None
        if not f or not f.exists():
            return
        items = []
        for ln in f.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                r = json.loads(ln)
            except Exception:
                continue
            items.append(r)
        for r in items:
            self._seq += 1
            self._ring.append({"seq": self._seq, "t": r.get("t"), "level": r.get("level", "INFO"), "src": r.get("src", ""),
                               "stage": r.get("stage"), "msg": r.get("msg", ""), "run": run})

    def query(self, run: str | None = "*", since: int = 0, level: str | None = None, q: str | None = None, limit: int = 5000) -> dict:
        with self._lock:
            if run and run != "*":
                self._hydrate(run)
            minlv = LEVELS.get((level or "").upper().split(",")[0], 0) if level else 0
            ql = q.lower() if q else None
            out = []
            for it in self._ring:
                if it["seq"] <= since:
                    continue
                if run and run != "*" and it["run"] != run:
                    continue
                if LEVELS.get(it["level"], 20) < minlv:
                    continue
                if ql and ql not in it["msg"].lower() and ql not in (it["src"] or "").lower():
                    continue
                out.append({k: it[k] for k in ("seq", "t", "level", "src", "stage", "msg", "run")})
            nxt = self._seq
            if len(out) > limit:
                out = out[-limit:]
            return {"next": nxt, "items": out}
