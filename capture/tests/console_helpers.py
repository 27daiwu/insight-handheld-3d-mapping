"""Fabricated session directories for console tests (no ROS)."""
import hashlib
import json
import os
import sqlite3
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path


def iso(offset_s=0.0):
    return datetime.fromtimestamp(time.time() + offset_s, timezone.utc).isoformat(timespec="milliseconds")


def dead_pid() -> int:
    p = subprocess.Popen([sys.executable, "-c", "pass"])
    p.wait()
    return p.pid


TOPICS = [{"role": "rgb", "name": "/c/rgb", "type": "sensor_msgs/msg/CompressedImage", "required": True, "count": 10},
          {"role": "imu", "name": "/c/imu", "type": "sensor_msgs/msg/Imu", "required": True, "count": 10}]


def make_db3(bag: Path, with_metadata: bool):
    bag.mkdir(parents=True, exist_ok=True)
    con = sqlite3.connect(bag / "bag_0.db3")
    con.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT,serialization_format TEXT,offered_qos_profiles TEXT)")
    con.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB)")
    con.execute("INSERT INTO topics VALUES(1,'/c/imu','sensor_msgs/msg/Imu','cdr','')")
    con.executemany("INSERT INTO messages(topic_id,timestamp,data) VALUES(1,?,?)", [(i, b"\0" * 40) for i in range(10)])
    con.commit(); con.close()
    if with_metadata:
        (bag / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")


def make_session(root: Path, sid="20261127_100000_t", status="complete", stop_reason="duration_reached", sup_pid=None, metadata=True,
                 delivery=None, sums=True, quality="pass", ended_ago=3600, topics=None, start=None) -> Path:
    d = Path(root) / sid
    d.mkdir(parents=True)
    make_db3(d / "bag", metadata)
    st = {"status": status, "supervisor_pid": sup_pid if sup_pid is not None else dead_pid(), "child_pid": None, "started_utc": start or iso(-ended_ago - 100),
          "heartbeat_utc": iso(-ended_ago), "elapsed_s": 100.0, "events": []}
    if status not in ("recording", "starting", "finalizing"):
        st.update(stop_reason=stop_reason, ended_utc=iso(-ended_ago), child_rc=0 if status == "complete" else -6)
    (d / "session.json").write_text(json.dumps(st))
    (d / "plan.json").write_text(json.dumps({"session_id": sid, "topics": topics or TOPICS, "duration_s": 305}))
    (d / "manifest.json").write_text(json.dumps({"status": status, "stop_reason": stop_reason, "topics": topics or TOPICS, "camera": {"firmware": "2.1.5"},
                                                 "time": {"start_utc": st["started_utc"], "duration_s": 100.0}, "bag": {}, "depth": {"enabled": False}}))
    (d / "recorder.log").write_text("line1\nline2\n")
    if sums:
        (d / "SHA256SUMS").write_text("".join(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(d).as_posix()}\n"
                                              for p in sorted((d / "bag").iterdir())))
    if quality:
        (d / "quality_report.json").write_text(json.dumps({"status": quality, "findings": [{"level": "FAIL", "id": "missing_rgb", "msg": "x"}] if quality == "fail" else [],
                                                           "readability": {"db_files": ["bag_0.db3"], "metadata_present": metadata, "sqlite_errors": [], "total_messages": 10}}))
    if delivery:
        (d / "delivery.json").write_text(json.dumps({"status": delivery, "started": iso(-ended_ago), "ended": iso(-ended_ago + 5), "verify_ok": delivery == "complete",
                                                     "sha256sums_files": 2, **({"error": "boom"} if delivery == "failed" else {})}))
    return d
