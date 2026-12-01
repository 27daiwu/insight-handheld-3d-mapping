"""Event markers placed during a recording (P1.6 absolute-accuracy work): "now, the operator touched point A / the tape reads X / the rig stopped".

A marker is one JSON line in <session>/extras/markers.jsonl (append-only, fsync'ed). It binds the operator's moment to BOTH clocks without touching the bag:
  host_wall_ns   the host CLOCK_REALTIME - directly comparable with the bag's receive timestamps (messages.timestamp)
  host_mono_ns   CLOCK_MONOTONIC
  camera         newest valid header stamp per stream, UNTOUCHED device clock (ns) + how long ago that message arrived at the host
  vio            current VIO state string (vendor vocabulary, verbatim)
Written while the session is RECORDING; covered by extras/SHA256SUMS (not by the delivery list, so a marker pressed at the last second can never break the delivered SHA256SUMS)."""
from __future__ import annotations

import json
import time
from pathlib import Path

from . import extras

MARKERS = "markers.jsonl"                 # stored as <session>/extras/markers.jsonl
LABEL_MAX = 80


def read(sdir: Path) -> list[dict]:
    out = []
    try:
        for line in (extras.dir_of(sdir) / MARKERS).read_text(encoding="utf-8").splitlines():
            if line.strip():
                out.append(json.loads(line))
    except (OSError, ValueError):
        pass
    return out


def add(sdir: Path, label: str | None, camera: dict, vio_state: str | None, elapsed_s: float | None = None) -> dict:
    sdir = Path(sdir)
    seq = len(read(sdir)) + 1
    label = (str(label).strip()[:LABEL_MAX] if label else "") or f"M{seq}"
    rec = {"seq": seq, "label": label, "host_wall_ns": time.time_ns(), "host_mono_ns": time.monotonic_ns(), "elapsed_s": elapsed_s,
           "camera": camera, "vio_state": vio_state, "note": "camera.*.stamp_ns = untouched device header stamp; compare bag messages by receive time via host_wall_ns"}
    extras.append_line(sdir, MARKERS, json.dumps(rec, ensure_ascii=False))
    return rec
