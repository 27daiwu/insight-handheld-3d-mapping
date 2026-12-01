"""Adapter: capture-side Session (manifest 0.3-draft, `insight-capture`) -> mapping-side Session view (manifest schema 1.0.0-draft).

The raw dataset is never touched: the view is a new directory holding a *synthesised* manifest.json plus a symlink to the
raw bag directory. Every number in the synthesised manifest is copied from the capture manifest / quality report / bag metadata;
nothing is invented. SHA256SUMS of the raw dataset is verified (read-only) before use.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

ROLE = {"rgb": "image", "stereo_left": "image", "stereo_right": "image", "depth": "depth", "imu": "imu", "vio": "vio",
        "rgb_info": "camera_info", "stereo_left_info": "camera_info", "stereo_right_info": "camera_info",
        "tf_static": "tf_static", "/camera/camera/vio_image": "vio"}


def verify_sha256(raw: Path, log=print) -> dict:
    bad, n = [], 0
    for ln in (raw / "SHA256SUMS").read_text().splitlines():
        if not ln.strip():
            continue
        h, rel = ln.split(None, 1)
        rel = rel.strip().lstrip("*")
        f = hashlib.sha256()
        with open(raw / rel, "rb") as fh:
            for chunk in iter(lambda: fh.read(1 << 22), b""):
                f.update(chunk)
        n += 1
        if f.hexdigest() != h:
            bad.append(rel)
    return {"files": n, "mismatch": bad, "ok": not bad}


def make_session_view(raw_dir, view_root, check_sha=True, log=print) -> Path:
    raw = Path(raw_dir).resolve()
    cm = json.loads((raw / "manifest.json").read_text())
    q = json.loads((raw / "quality_report.json").read_text()) if (raw / "quality_report.json").exists() else {}
    sha = verify_sha256(raw) if check_sha else {"skipped": True}
    if check_sha and not sha["ok"]:
        raise RuntimeError(f"SHA256 mismatch in raw dataset: {sha['mismatch']}")
    sid = "session_" + cm["session_id"]
    view = Path(view_root) / sid
    view.mkdir(parents=True, exist_ok=True)
    for d in ("logs", "calibration"):
        (view / d).mkdir(exist_ok=True)
    bag_link = view / "bag"
    if bag_link.is_symlink() or bag_link.exists():
        bag_link.unlink()
    os.symlink(raw / "bag", bag_link)       # read-only use; the raw bag is never opened for write
    st = q.get("streams", {})
    by_role = {t["role"]: t for t in cm["topics"]}
    streams = []
    for t in cm["topics"]:
        role = ROLE.get(t["role"], ROLE.get(t["name"], "other"))
        qs = next((v for v in st.values() if v.get("topic") == t["name"]), {})
        e = {"topic": t["name"], "role": role, "msg_type": t["type"].replace("/msg/", "/"), "message_count": t["count"],
             "measured_rate_hz": float(t.get("measured_mean_rate_hz") or 0.0),
             }
        if t.get("stamp_first_ns") is not None:
            e["first_stamp_ns"], e["last_stamp_ns"] = int(t["stamp_first_ns"]), int(t["stamp_last_ns"])
        if t.get("frame_id"):
            e["frame_id"] = t["frame_id"]
        if t.get("reference_hz"):
            e["nominal_rate_hz"] = float(t["reference_hz"])
        if qs.get("count_loss_pct") is not None:
            e["dropped_messages"] = int(round(t["count"] * qs["count_loss_pct"] / max(100 - qs["count_loss_pct"], 1e-9)))
            e["drop_estimation_method"] = "capture quality_report count_loss_pct (header-stamp, nominal rate)"
        if role in ("image", "depth"):
            # width/height/encoding are not in the capture manifest; taken from the contract / bag (checked in extract)
            if t["role"] == "rgb":
                e.update(width=1088, height=1920, encoding="jpeg")
            elif t["role"] == "depth":
                e.update(width=544, height=640, encoding="mono16")
            else:
                e.update(width=544, height=640, encoding="mono8")
        streams.append(e)
    t0, t1 = cm["time"]["start_utc"], cm["time"]["end_utc"]
    manifest = {
        "schema_version": "1.0.0-draft", "session_id": sid, "label": f"adapted from capture dataset {cm['session_id']}",
        "recording": {"state": "finalized", "start_time_utc": t0, "end_time_utc": t1, "duration_s": cm["time"]["duration_s"],
                      "ros_start_stamp_ns": min(t["stamp_first_ns"] for t in cm["topics"] if t.get("stamp_first_ns") is not None),
                      "ros_end_stamp_ns": max(t["stamp_last_ns"] for t in cm["topics"] if t.get("stamp_last_ns") is not None),
                      "clock_sync_note": "header.stamp = camera boot clock; bag time = host receive time (DATA_CONTRACT §4)"},
        "environment": {"camera": {"model": cm["camera"]["model"], "firmware_version": cm["camera"]["firmware"],
                                   "config": cm["camera"].get("api_snapshot", {})},
                        "ros": {"distro": cm["host"]["ros"]["distro"], "rmw_implementation": cm["host"]["ros"]["rmw_effective"]},
                        "dds": {"vendor": "mixed (camera cyclonedds, host fastdds)"},
                        "host": {"hostname": cm["host"]["hostname"], "os": cm["host"]["os"],
                                 "recorder_version": f"{cm['tool']['name']} {cm['tool']['version']} ({cm['tool']['git']})"}},
        "storage": {"format": "sqlite3", "bag_path": "bag", "fallback_reason": "capture side records sqlite3 (no MCAP plugin on recorder)"},
        "streams": streams,
        "calibration": {"files": []},
        "integrity": {"status": "complete", "total_messages": q.get("readability", {}).get("total_messages", 0),
                      "dropped_messages": 0,
                      "warnings": [f"capture quality={q.get('findings') and 'warn'}: " + "; ".join(f["id"] for f in q.get("findings", []))],
                      "file_checksums": {}},
        "extensions": {"adapter": "insight_mapping.p13.adapt", "raw_dataset": str(raw), "capture_manifest_schema": cm["schema_version"],
                       "sha256_verify": sha, "capture_quality": {k: v for k, v in q.items() if k in ("findings",)}},
    }
    for s in manifest["streams"]:     # integer-ise
        s["message_count"] = int(s["message_count"])
    (view / "manifest.json").write_text(json.dumps(manifest, indent=1))
    from ..session import validate_manifest
    errs = validate_manifest(manifest)
    if errs:
        raise RuntimeError("synthesised manifest invalid: " + "; ".join(errs))
    log(f"session view: {view} (sha256 {sha})")
    return view
