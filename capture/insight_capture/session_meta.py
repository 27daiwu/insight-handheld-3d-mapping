"""Derived, read-only metadata extracted from a finished bag (never modifies it): written to <session>/extras/derived/.

calibration.json   every CameraInfo (K, D, R, P, size, frame_id, distortion model) + every /tf_static edge (translation, quaternion) exactly as recorded, plus
                   the depth-vs-IR frame statement taken from TF (the PUBLISHED claim; the measured verdict lives in DATA_CONTRACT DEV-DEPTH-FRAME).
vio_status.json    continuous VIO state timeline from the recorded vio_status topic: every state change with host receive time and the nearest IMU header stamp
                   (device clock), seconds spent per state, message count. The state vocabulary is the vendor's (verbatim, not interpreted)."""
from __future__ import annotations

import json
import sqlite3
from pathlib import Path

from . import bagdb, extras

CAL_TOPICS = ("camera_info",)


def _q(f: Path):
    con = sqlite3.connect(f"file:{f}?mode=ro", uri=True)
    con.row_factory = sqlite3.Row
    return con


def _first_per_topic(bag: Path, suffix: str):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo
    out = {}
    for f in bagdb.db_files(bag):
        if f.suffix != ".db3":
            continue
        con = _q(f)
        try:
            for r in con.execute("SELECT id,name,type FROM topics WHERE name LIKE ?", (f"%{suffix}",)):
                if r["name"] in out:
                    continue
                row = con.execute("SELECT data, timestamp FROM messages WHERE topic_id=? ORDER BY id LIMIT 1", (r["id"],)).fetchone()
                if row:
                    out[r["name"]] = (deserialize_message(row["data"], CameraInfo), row["timestamp"])
        finally:
            con.close()
    return out


def calibration(bag: Path) -> dict:
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    cams = {}
    for name, (m, t) in sorted(_first_per_topic(bag, "camera_info").items()):
        cams[name] = {"frame_id": m.header.frame_id, "width": m.width, "height": m.height, "distortion_model": m.distortion_model, "D": list(map(float, m.d)),
                      "K": list(map(float, m.k)), "R": list(map(float, m.r)), "P": list(map(float, m.p)), "binning": [m.binning_x, m.binning_y],
                      "first_recv_ns": t, "note": "rectified streams: D is zero; P[0,3]/P[0,0] of the right camera = -baseline (m) when units are metres"}
    edges = []
    for f in bagdb.db_files(bag):
        if f.suffix != ".db3":
            continue
        con = _q(f)
        try:
            for r in con.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/tf_static' ORDER BY m.id LIMIT 1"):
                for tr in deserialize_message(r["data"], TFMessage).transforms:
                    v, q = tr.transform.translation, tr.transform.rotation
                    edges.append({"parent": tr.header.frame_id, "child": tr.child_frame_id, "translation_m": [v.x, v.y, v.z], "quaternion_xyzw": [q.x, q.y, q.z, q.w]})
        finally:
            con.close()
        if edges:
            break
    dep = next((e for e in edges if e["child"].endswith("depth")), None)
    return {"schema": 1, "cameras": cams, "tf_static": edges,
            "depth_frame": {"published_tf": dep, "statement": None if dep is None else (
                f"/tf_static publishes {dep['parent']} -> {dep['child']} with " + ("an IDENTITY transform: the depth image is declared to be in the left-IR camera frame"
                                                                                 if all(abs(x) < 1e-9 for x in dep["translation_m"]) and all(abs(x) < 1e-9 for x in dep["quaternion_xyzw"][:3]) else "a non-identity transform")),
                            "verification": "see DATA_CONTRACT.md DEV-DEPTH-FRAME (measured with tools/depth_ir_relation.py)"}}


def vio_timeline(bag: Path) -> dict:
    rows = []
    for f in bagdb.db_files(bag):
        if f.suffix != ".db3":
            continue
        con = _q(f)
        try:
            for r in con.execute("SELECT m.timestamp ts, m.data d FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name LIKE '%/vio_status' ORDER BY m.id"):
                d = bytes(r["d"])
                if len(d) < 9:
                    continue
                n = int.from_bytes(d[4:8], "little" if d[1] & 1 else "big")
                rows.append((r["ts"], d[8:8 + n - 1].decode("utf-8", "replace").strip()))
            imu = [(x["ts"], x["d"]) for x in []]
        finally:
            con.close()
    rows.sort()
    changes, per_state, last = [], {}, None
    for i, (ts, st) in enumerate(rows):
        if st != last:
            changes.append({"recv_ns": ts, "state": st, "prev": last})
            last = st
        per_state[st] = per_state.get(st, 0.0) + ((rows[i + 1][0] - ts) / 1e9 if i + 1 < len(rows) else 0.0)
    _attach_stamps(bag, changes)
    return {"schema": 1, "topic_suffix": "/vio_status", "messages": len(rows), "first_recv_ns": rows[0][0] if rows else None, "last_recv_ns": rows[-1][0] if rows else None,
            "states_seconds": {k: round(v, 2) for k, v in per_state.items()}, "changes": changes,
            "note": "state strings are the vendor's, uninterpreted; vio_status has no header stamp - camera_stamp_ns_nearest_imu is the device-clock header stamp of the IMU message received closest in time"}


def _attach_stamps(bag: Path, changes: list[dict]) -> None:
    if not changes:
        return
    from .stats import parse_header_stamp
    for f in bagdb.db_files(bag):
        if f.suffix != ".db3":
            continue
        con = _q(f)
        try:
            tid = con.execute("SELECT id FROM topics WHERE name LIKE '%/imu' LIMIT 1").fetchone()
            if not tid:
                continue
            for c in changes:
                if "camera_stamp_ns_nearest_imu" in c:
                    continue
                r = con.execute("SELECT timestamp ts, data d FROM messages WHERE topic_id=? ORDER BY ABS(timestamp-?) LIMIT 1", (tid[0], c["recv_ns"])).fetchone()
                if r:
                    c["camera_stamp_ns_nearest_imu"] = parse_header_stamp(bytes(r["d"][:16]))
                    c["imu_recv_delta_ms"] = round((r["ts"] - c["recv_ns"]) / 1e6, 2)
        finally:
            con.close()


def write_derived(sdir: Path) -> dict:
    """Best effort, never raises: returns {file: ok}."""
    sdir, res = Path(sdir), {}
    bag = sdir / "bag"
    for name, fn in (("calibration.json", calibration), ("vio_status.json", vio_timeline)):
        try:
            extras.write_file(sdir, f"derived/{name}", json.dumps(fn(bag), ensure_ascii=False, indent=1).encode())
            res[name] = True
        except Exception as e:                      # a broken bag must not break the recorder's end-of-session path
            res[name] = False
            res[name + ".error"] = repr(e)[:200]
    return res
