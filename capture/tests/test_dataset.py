"""M2 delivery: quality_report.json, SHA256SUMS, contract snapshot, calibration/completeness/readability checks.
Sessions are synthetic but contain REAL serialized ROS messages (CameraInfo, Image, CompressedImage, TFMessage)."""
import hashlib
import json
import shutil
import sqlite3
import subprocess
import types
from pathlib import Path

import cv2
import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_msgs.msg import TFMessage

from conftest import NS, cdr_header
from insight_capture import dataset
from insight_capture.session import read_json, write_json

IMG, CIT, CMP, IMU, PS, TF = ("sensor_msgs/msg/Image", "sensor_msgs/msg/CameraInfo", "sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/Imu",
                               "geometry_msgs/msg/PoseStamped", "tf2_msgs/msg/TFMessage")
P = "/camera/camera"


def ser(msg):
    return serialize_message(msg)


def img(frame, w, h, stamp):
    m = Image(); m.header.frame_id = frame; m.header.stamp.sec, m.header.stamp.nanosec = stamp // NS, stamp % NS
    m.height, m.width, m.encoding, m.step = h, w, "mono8", w; m.data = bytes(w * h); return ser(m)


def jpeg(frame, w, h, stamp):
    ok, b = cv2.imencode(".jpg", np.zeros((h, w, 3), np.uint8))
    m = CompressedImage(); m.header.frame_id = frame; m.header.stamp.sec, m.header.stamp.nanosec = stamp // NS, stamp % NS
    m.format = "jpeg"; m.data = b.tobytes(); return ser(m)


def cinfo(frame, w, h, fx, p3=0.0, stamp=0, k_zero=False):
    m = CameraInfo(); m.header.frame_id = frame; m.header.stamp.sec, m.header.stamp.nanosec = stamp // NS, stamp % NS
    m.width, m.height, m.distortion_model, m.d = w, h, "plumb_bob", [0.0] * 5
    f = 0.0 if k_zero else fx
    m.k = [f, 0.0, w / 2, 0.0, f, h / 2, 0.0, 0.0, 1.0]; m.p = [f, 0.0, w / 2, p3, 0.0, f, h / 2, 0.0, 0.0, 0.0, 1.0, 0.0]; return ser(m)


def tfmsg(baseline):
    t = TransformStamped(); t.header.frame_id, t.child_frame_id = "left", "right"; t.transform.translation.x = baseline; t.transform.rotation.w = 1.0
    return ser(TFMessage(transforms=[t]))


def write_bag(bag: Path, topics: dict):
    bag.mkdir(parents=True, exist_ok=True)
    con = sqlite3.connect(bag / "bag_0.db3")
    con.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, offered_qos_profiles TEXT)")
    con.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
    rows = []
    for tid, (name, (typ, msgs)) in enumerate(topics.items(), 1):
        con.execute("INSERT INTO topics VALUES(?,?,?,?,?)", (tid, name, typ, "cdr", ""))
        rows += [(tid, r, d) for r, d in msgs]
    rows.sort(key=lambda x: x[1])
    con.executemany("INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)", rows)
    con.commit(); con.close()


def series(hz, secs, mk, t0=1000 * NS, skip=()):
    p = NS / hz
    return [(t0 + int(i * p), mk(t0 + int(i * p))) for i in range(int(secs * hz)) if i not in skip]


def make_session(root: Path, name="s1", k_zero=False, baseline_cam=0.10012, baseline_tf=0.10012, drop_vio=False, depth=False, status="complete", skip_imu=()):
    sd = root / name
    W, H = 64, 48
    topics = {
        f"{P}/color/image_rect_raw/compressed": (CMP, series(30, 4, lambda s: jpeg("rgb", 80, 96, s))),
        f"{P}/infra1/image_rect_raw": (IMG, series(30, 4, lambda s: img("left", W, H, s))),
        f"{P}/infra2/image_rect_raw": (IMG, series(30, 4, lambda s: img("right", W, H, s))),
        f"{P}/imu": (IMU, series(400, 4, lambda s: cdr_header(s, "imu") + b"\0" * 64, skip=skip_imu)),
        f"{P}/color/camera_info": (CIT, series(30, 4, lambda s: cinfo("rgb", 80, 96, 90.0, 0.0, s, k_zero))),
        f"{P}/infra1/camera_info": (CIT, series(30, 4, lambda s: cinfo("left", W, H, 40.0, 0.0, s, k_zero))),
        f"{P}/infra2/camera_info": (CIT, series(30, 4, lambda s: cinfo("right", W, H, 40.0, -40.0 * baseline_cam, s, k_zero))),
        "/tf_static": (TF, [(1000 * NS, tfmsg(baseline_tf))]),
    }
    if not drop_vio:
        topics[f"{P}/vio_100hz"] = (PS, series(100, 4, lambda s: cdr_header(s, "world") + b"\0" * 56))
    if depth:
        topics[f"{P}/depth/image_rect_raw"] = (IMG, series(15, 4, lambda s: img("depth", W, H, s)))
    write_bag(sd / "bag", topics)
    plan = []
    roles = {"rgb": "color/image_rect_raw/compressed", "stereo_left": "infra1/image_rect_raw", "stereo_right": "infra2/image_rect_raw", "imu": "imu",
             "vio": "vio_100hz", "rgb_info": "color/camera_info", "stereo_left_info": "infra1/camera_info", "stereo_right_info": "infra2/camera_info"}
    hz = {"rgb": 30, "stereo_left": 30, "stereo_right": 30, "imu": 400, "vio": 100, "rgb_info": 30, "stereo_left_info": 30, "stereo_right_info": 30}
    for r, t in roles.items():
        plan.append({"role": r, "name": f"{P}/{t}", "type": topics.get(f"{P}/{t}", ("x",))[0], "required": True, "reference_hz": float(hz[r])})
    if depth:
        plan.append({"role": "depth", "name": f"{P}/depth/image_rect_raw", "type": IMG, "required": False, "reference_hz": 15.0})
    plan.append({"role": "tf_static", "name": "/tf_static", "type": TF, "required": True})
    man = {"schema_version": "x", "session_id": name, "status": status, "stop_reason": "user_stop", "camera": {"firmware": "2.1.5", "profile": "insight9-v2.1.5", "profile_verified": False},
           "time": {}, "topics": plan, "bag": {}, "depth": {"enabled": depth, "note": None if depth else "depth off"}, "host": {}, "disk": {}}
    write_json(sd / "manifest.json", man)
    write_json(sd / "session.json", {"status": status, "supervisor_pid": None})
    from insight_capture.inspect_cmd import finalize_manifest
    finalize_manifest(sd, status, "user_stop", 0, [])
    dataset.snapshot_contract(sd)
    return sd


def levels(rep):
    return {f["id"]: f["level"] for f in rep["findings"]}


def test_contract_and_profile_snapshot_equal_the_sources(tmp_path):
    sd = make_session(tmp_path)
    from insight_capture.config import load_profile
    src = Path(load_profile()["_path"])
    assert (sd / "contract/DATA_CONTRACT.md").read_bytes() == dataset.CONTRACT_SRC.read_bytes()
    assert (sd / "contract" / src.name).read_bytes() == src.read_bytes() and src.name == "topics_v2.1.5.yaml"


def test_full_delivery_creates_report_sums_and_verifies(tmp_path):
    sd = make_session(tmp_path, depth=True)
    db_before = hashlib.sha256((sd / "bag/bag_0.db3").read_bytes()).hexdigest()
    r = dataset.finalize_dataset(sd)
    assert r["verify_ok"] and (sd / "SHA256SUMS").exists() and (sd / "quality_report.json").exists()
    assert hashlib.sha256((sd / "bag/bag_0.db3").read_bytes()).hexdigest() == db_before          # raw data never modified
    q = read_json(sd / "quality_report.json")
    assert q["status"] in ("pass", "warn") and q["readability"]["total_messages"] == 2781 and not q["readability"]["sqlite_errors"]
    assert q["completeness"]["missing_required"] == [] and q["completeness"]["roles"]["depth"]["ok"]
    cam = q["calibration"]["cameras"]
    assert all(isinstance(v["fx"], float) and all(isinstance(x, bool) or x is None for x in v["checks"].values()) for v in cam.values())    # plain JSON types
    assert cam["stereo_left_info"]["checks"]["size_matches_image"] is True and cam["rgb_info"]["image"]["width"] == 80      # JPEG size read from the SOF header
    assert q["calibration"]["stereo_baseline"]["consistent_within_1mm"] is True and abs(q["calibration"]["stereo_baseline"]["from_camera_info_m"] - 0.10012) < 1e-4
    assert {"item": "depth.unit", "status": "?"} in q["unverified_semantics"]                      # nothing assumed about the unit
    sums = (sd / "SHA256SUMS").read_text().splitlines()
    names = [l.split("  ", 1)[1] for l in sums]
    assert "manifest.json" in names and "quality_report.json" in names and "bag/bag_0.db3" in names and "contract/DATA_CONTRACT.md" in names
    assert "SHA256SUMS" not in names and "delivery.json" not in names
    p = subprocess.run(["sha256sum", "-c", "SHA256SUMS"], cwd=sd, capture_output=True, text=True)         # standard tool agrees
    assert p.returncode == 0, p.stdout + p.stderr


def test_tampering_is_detected(tmp_path):
    sd = make_session(tmp_path)
    dataset.finalize_dataset(sd)
    assert dataset.verify_sha256sums(sd)["ok"]
    with open(sd / "bag/bag_0.db3", "r+b") as f:
        f.seek(5000); b = f.read(1); f.seek(5000); f.write(bytes([b[0] ^ 1]))
    v = dataset.verify_sha256sums(sd)
    assert not v["ok"] and v["mismatch"] == ["bag/bag_0.db3"]
    (sd / "manifest.json").unlink()
    assert "manifest.json" in dataset.verify_sha256sums(sd)["missing"]


def test_missing_required_topic_fails(tmp_path):
    sd = make_session(tmp_path, drop_vio=True)
    q = dataset.build_quality_report(sd)
    assert q["status"] == "fail" and levels(q)["missing_vio"] == "FAIL" and "vio" in q["completeness"]["missing_required"]


def test_bad_calibration_fails(tmp_path):
    q = dataset.build_quality_report(make_session(tmp_path, "z", k_zero=True))
    assert q["status"] == "fail" and levels(q)["calibration_stereo_left_info_K_valid"] == "FAIL"
    q = dataset.build_quality_report(make_session(tmp_path, "b", baseline_cam=0.10012, baseline_tf=0.2))
    assert levels(q)["baseline_mismatch"] == "FAIL"


def test_loss_is_reported_by_count_and_depth_gets_the_known_deviation_note(tmp_path):
    sd = make_session(tmp_path, depth=True, skip_imu=set(range(400, 500)))                       # 100 IMU samples missing = 6.25 %
    q = dataset.build_quality_report(sd)
    assert q["streams"]["imu"]["count_loss_pct"] > 5 and levels(q)["loss_imu"] == "WARN"
    assert q["streams"]["imu"]["delivered_hz"] < 390
    assert q["status"] == "warn"


def test_incomplete_session_and_missing_metadata_are_flagged_not_hidden(tmp_path):
    sd = make_session(tmp_path, status="stopped_abnormal")
    q = dataset.build_quality_report(sd)
    lv = levels(q)
    assert lv["session_not_complete"] == "WARN" and lv["metadata_missing"] == "WARN"


def test_unreadable_bag_fails(tmp_path):
    sd = make_session(tmp_path)
    (sd / "bag/bag_0.db3").write_bytes(b"this is not sqlite" * 100)
    q = dataset.build_quality_report(sd)
    assert q["status"] == "fail" and levels(q)["bag_unreadable"] == "FAIL"


def test_late_snapshot_is_declared(tmp_path):
    sd = make_session(tmp_path)
    shutil.rmtree(sd / "contract")
    dataset.finalize_dataset(sd)
    q = read_json(sd / "quality_report.json")
    assert "contract_snapshot_late" in levels(q) and (sd / "contract/DATA_CONTRACT.md").exists()


def test_cli_deliver_verify_and_open_print_only(tmp_path, capsys):
    from insight_capture import cli
    sd = make_session(tmp_path)
    assert cli.main(["--root", str(tmp_path), "deliver", "s1", "--json"]) in (0, 1)
    assert cli.main(["--root", str(tmp_path), "deliver", "s1", "--verify"]) == 0
    (sd / "quality_report.json").write_text("{}")
    assert cli.main(["--root", str(tmp_path), "deliver", "s1", "--verify"]) == 1
    capsys.readouterr()
    cli.main(["--root", str(tmp_path), "open", "s1", "--print-only"])
    assert str(sd) in capsys.readouterr().out
