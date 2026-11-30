"""Raw capture sessions (read-only): listing + detail from manifest.json / quality_report.json / delivery.json / cached ingest report."""
from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path

from .runs import valid_id

_size_cache: dict[str, tuple[float, int]] = {}
_lock = threading.Lock()


def dir_size(p: Path, ttl=120.0) -> int:
    key = str(p)
    with _lock:
        c = _size_cache.get(key)
        if c and time.time() - c[0] < ttl:
            return c[1]
    tot = 0
    for root, _, files in os.walk(p):
        for f in files:
            try: tot += os.stat(os.path.join(root, f)).st_size
            except OSError: pass
    with _lock:
        _size_cache[key] = (time.time(), tot)
    return tot


def _load(p: Path):
    try:
        return json.loads(p.read_text())
    except Exception:
        return None


def _quality(sd: Path) -> str:
    q = _load(sd / "quality_report.json") or {}
    s = str(q.get("status") or (_load(sd / "delivery.json") or {}).get("quality") or "").lower()
    return {"pass": "ok", "ok": "ok", "complete": "ok", "warn": "warn", "warning": "warn", "fail": "fail", "failed": "fail", "error": "fail"}.get(s, "unknown")


class Datasets:
    def __init__(self, sessions_root: Path, store):
        self.root = Path(sessions_root).expanduser(); self.store = store

    def ids(self) -> list[str]:
        if not self.root.is_dir():
            return []
        return sorted(p.name for p in self.root.iterdir() if p.is_dir() and valid_id(p.name) and (p / "manifest.json").exists())

    def path(self, did: str) -> Path | None:
        if not valid_id(did):
            return None
        p = self.root / did
        return p if (p / "manifest.json").exists() else None

    def _ingest(self, did):
        return _load(self.store.cache_dir(did) / "ingest_report.json")

    def brief(self, did: str) -> dict:
        sd = self.root / did; m = _load(sd / "manifest.json") or {}
        ing = self._ingest(did)
        sha = None
        if ing and isinstance(ing.get("sha256"), dict):
            sha = ing["sha256"].get("ok")
        return {"id": did, "path": str(sd), "size_bytes": dir_size(sd), "storage": (m.get("bag") or {}).get("storage", "unknown"),
                "duration_s": (m.get("time") or {}).get("duration_s"), "quality": _quality(sd), "sha256_ok": sha,
                "has_cache": (self.store.cache_dir(did) / "ingest_report.json").exists(),
                "status": m.get("status"), "start_utc": (m.get("time") or {}).get("start_utc"), "runs": self.store.runs_of_dataset(did)}

    def list(self) -> list[dict]:
        return [self.brief(i) for i in self.ids()]

    def detail(self, did: str) -> dict | None:
        sd = self.path(did)
        if sd is None:
            return None
        m = _load(sd / "manifest.json") or {}
        q = _load(sd / "quality_report.json") or {}
        d = self.brief(did)
        topics = []
        qs = q.get("streams") or {}
        for t in m.get("topics", []):
            if isinstance(t, dict):
                s = qs.get(t.get("role"), {}) if isinstance(qs, dict) else {}
                topics.append({"role": t.get("role"), "name": t.get("name"), "type": t.get("type"), "count": s.get("count", t.get("count")),
                               "nominal_hz": s.get("nominal_hz"), "delivered_hz": s.get("delivered_hz")})
        d["manifest"] = {k: m.get(k) for k in ("session_id", "status", "stop_reason", "schema_version")}
        d["manifest"]["camera"] = {k: (m.get("camera") or {}).get(k) for k in ("model", "firmware", "profile")}
        d["manifest"]["time"] = {k: (m.get("time") or {}).get(k) for k in ("start_utc", "end_utc", "duration_s")}
        d["manifest"]["bag"] = {k: (m.get("bag") or {}).get(k) for k in ("storage", "size_bytes", "files")}
        d["topics"] = topics
        d["quality_report"] = {"status": q.get("status"), "findings": q.get("findings"), "readability": q.get("readability"),
                               "sync": q.get("sync"), "systemic_holes": q.get("systemic_holes")}
        ing = self._ingest(did)
        if ing:
            d["ingest"] = {"verdict": ing.get("verdict"), "sha256": ing.get("sha256"), "storage": ing.get("storage"),
                           "depth": ing.get("depth"), "extracted": ing.get("extracted")}
        return d
