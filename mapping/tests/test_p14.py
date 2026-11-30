"""P1.4 unit tests: MCAP/SQLite raw reading with empty / undecodable payloads, robust trajectory fusion (VIO glitch,
loop closure), viewer output.  Needs the ROS 2 Humble python env for CDR (de)serialisation."""
import json
import sqlite3

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.serialization import serialize_message  # noqa: E402

from insight_mapping import se3  # noqa: E402
from insight_mapping.p14 import bagraw, ingest, traj, viewer  # noqa: E402


def _msgs():
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from tf2_msgs.msg import TFMessage
    import cv2
    out = []
    K = [300.0, 0.0, 64.0, 0.0, 300.0, 48.0, 0.0, 0.0, 1.0]
    tf = TFMessage()
    for p, c, t in (("cam_left", "cam_depth", 0.0), ("cam_left", "cam_rgb", 0.05), ("cam_imu", "cam_left", 0.0)):
        e = TransformStamped(); e.header.frame_id = p; e.child_frame_id = c; e.transform.translation.x = t; e.transform.rotation.w = 1.0
        tf.transforms.append(e)
    out.append(("/tf_static", "tf2_msgs/msg/TFMessage", 1, serialize_message(tf)))
    for k in range(10):
        st = Time(sec=1, nanosec=k * 66_000_000); ns = 1_000_000_000 + k * 66_000_000
        d = Image(); d.header.stamp = st; d.header.frame_id = "cam_depth"; d.height, d.width, d.encoding, d.step = 96, 128, "mono16", 256
        d.data = (np.full((96, 128), 1500, np.uint16)).tobytes()
        if k == 3:
            d.data = d.data[:100]             # truncated -> size mismatch
        out.append(("/camera/camera/depth/image_rect_raw", "sensor_msgs/msg/Image", ns, serialize_message(d)))
        l = Image(); l.header = d.header; l.header.frame_id = "cam_left"; l.height, l.width, l.encoding, l.step = 96, 128, "mono8", 128
        l.data = np.random.default_rng(k).integers(0, 255, (96, 128), dtype=np.uint8).tobytes()
        out.append(("/camera/camera/infra1/image_rect_raw", "sensor_msgs/msg/Image", ns, serialize_message(l)))
        c = CompressedImage(); c.header.stamp = st; c.header.frame_id = "cam_rgb"; c.format = "jpeg"
        c.data = cv2.imencode(".jpg", np.zeros((96, 128, 3), np.uint8))[1].tobytes() if k != 5 else b"not a jpeg"
        out.append(("/camera/camera/color/image_rect_raw/compressed", "sensor_msgs/msg/CompressedImage", ns + 1000, serialize_message(c)))
        for topic, fid in (("/camera/camera/color/camera_info", "cam_rgb"), ("/camera/camera/infra1/camera_info", "cam_left")):
            ci = CameraInfo(); ci.header.stamp = st; ci.header.frame_id = fid; ci.width, ci.height = 128, 96; ci.k = K
            ci.p = [300.0, 0.0, 64.0, 0.0, 0.0, 300.0, 48.0, 0.0, 0.0, 0.0, 1.0, 0.0]; ci.distortion_model = "plumb_bob"
            out.append((topic, "sensor_msgs/msg/CameraInfo", ns, serialize_message(ci)))
        for j in range(7):
            v = PoseStamped(); v.header.stamp = Time(sec=1, nanosec=k * 66_000_000 + j * 10_000_000); v.header.frame_id = "world"
            v.pose.position.x = 0.01 * (k * 6.6 + j); v.pose.orientation.w = 1.0
            out.append(("/camera/camera/vio_100hz", "geometry_msgs/msg/PoseStamped", ns + j, serialize_message(v)))
    out.append(("/camera/camera/vio_100hz", "geometry_msgs/msg/PoseStamped", 9_999_999_999, b""))     # empty payload
    return out


def _write_sqlite(bag_dir, msgs):
    bag_dir.mkdir(parents=True)
    con = sqlite3.connect(bag_dir / "bag_0.db3")
    con.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT NOT NULL,type TEXT NOT NULL,serialization_format TEXT NOT NULL,offered_qos_profiles TEXT NOT NULL)")
    con.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER NOT NULL,timestamp INTEGER NOT NULL, data BLOB NOT NULL)")
    ids = {}
    for t, ty, ns, data in msgs:
        if t not in ids:
            ids[t] = len(ids) + 1; con.execute("insert into topics values (?,?,?,?,?)", (ids[t], t, ty, "cdr", ""))
        con.execute("insert into messages(topic_id,timestamp,data) values (?,?,?)", (ids[t], ns, data))
    con.commit(); con.close()


@pytest.mark.ros
@pytest.mark.parametrize("container", ["sqlite3", "mcap"])
def test_ingest_counts_empty_and_decode_failures(tmp_path, container):
    raw = tmp_path / "sess"; msgs = _msgs()
    _write_sqlite(raw / "bag", msgs)
    if container == "mcap":
        _write_sqlite(tmp_path / "src", msgs)
        bagraw.write_mcap_copy(tmp_path / "src", raw / "bag" / "x.mcap")
        (raw / "bag" / "bag_0.db3").unlink()
    snap = ingest.snapshot(raw)
    rep = ingest.ingest(raw, tmp_path / "work", check_sha=False, log=lambda *a: None)
    assert rep["storage"]["identifier"] == container
    t = rep["topics"]
    assert t["vio_100hz"]["empty"] == 1
    assert t["depth"]["size_mismatch"] == 1 and rep["extracted"]["depth"] == 9
    assert t["rgb"]["decode_fail"] == 1 and rep["extracted"]["rgb"] == 9
    assert rep["verdict"]["level"] == "WARN"
    assert rep["sync"]["depth->left_ms"]["exact"] == 1.0
    assert ingest.snapshot(raw) == snap and rep["raw_untouched"]


def _synthetic_problem(n=60, glitch_at=40, loop=True):
    """Straight walk with a VIO glitch (12 deg yaw + 20 cm step) at `glitch_at`; visual edges are exact."""
    from scipy.spatial.transform import Rotation as R
    Tgt = np.stack([se3.make_T([0.03 * i, 0.002 * i, 0], R.from_euler("z", 0.5 * i, degrees=True).as_quat()) for i in range(n)])
    Tv = Tgt.copy()
    G = se3.make_T([0.2, 0, 0], R.from_euler("z", 12, degrees=True).as_quat())
    Tv[glitch_at:] = G @ Tgt[glitch_at:]
    local = []
    for g in (1, 2, 3):
        for i in range(n - g):
            Tab = se3.relative(Tgt[i], Tgt[i + g])
            Xa = np.random.default_rng(i).uniform([-1, -1, 1], [1, 1, 3], (80, 3))
            Xb = (Xa - Tab[:3, 3]) @ Tab[:3, :3]
            K = np.array([[300, 0, 64], [0, 300, 48], [0, 0, 1.0]])
            xb = np.c_[Xb[:, 0] / Xb[:, 2] * 300 + 64, Xb[:, 1] / Xb[:, 2] * 300 + 48]
            local.append((i, i + g, Tab, 80, Xa.astype(np.float32), xb.astype(np.float32), 0.0))
    loops = [(2, n - 3, se3.relative(Tgt[2], Tgt[n - 3]), 100, 120)] if loop else []
    return Tgt, Tv, local, loops, K


def test_traj_solver_removes_vio_glitch():
    from scipy.spatial.transform import Rotation as R
    Tgt, Tv, local, loops, K = _synthetic_problem()
    cfg = traj.TrajConfig(estimate_scale=False)
    valid = np.ones(len(Tv), bool)
    delta, rinfo, bad_odo = traj.solve_rotations(Tv, valid, local, loops, cfg)
    assert 39 in bad_odo.tolist() or 40 in bad_odo.tolist() or any(g[0] in (39, 40) for g in rinfo["odo_glitches"])
    Rn = np.stack([R.from_rotvec(delta[i]).as_matrix() @ Tv[i, :3, :3] for i in range(len(Tv))])
    P, tinfo, bad_vio = traj.solve_translations(Tv, Rn, valid, local, loops, cfg, local_K=(K,))
    step = np.linalg.norm(np.diff(P, axis=0), axis=1)
    assert step.max() < 0.05                       # the 20 cm VIO step is gone
    rel_err = [np.degrees(se3.rot_angle(Rn[i].T @ Rn[i + 1] @ (Tgt[i, :3, :3].T @ Tgt[i + 1, :3, :3]).T)) for i in range(len(P) - 1)]
    assert max(rel_err) < 0.5


def test_translation_given_rotation_exact():
    rng = np.random.default_rng(1)
    K = np.array([[300, 0, 64], [0, 300, 48], [0, 0, 1.0]])
    R_ba = se3.make_T([0, 0, 0], [0, 0.05, 0, 1] / np.linalg.norm([0, 0.05, 0, 1]))[:3, :3]
    t_ba = np.array([0.1, -0.02, 0.05])
    Xa = rng.uniform([-1, -1, 1], [1, 1, 3], (50, 3)); Xb = Xa @ R_ba.T + t_ba
    xb = np.c_[Xb[:, 0] / Xb[:, 2] * 300 + 64, Xb[:, 1] / Xb[:, 2] * 300 + 48]
    t, r = traj.translation_given_rotation(Xa, xb, K, R_ba, np.zeros(3))
    assert np.allclose(t, t_ba, atol=1e-6) and r < 1e-3


def test_viewer_html(tmp_path):
    P = np.random.default_rng(0).uniform(-1, 1, (5000, 3)); C = np.random.default_rng(1).uniform(0, 1, (5000, 3))
    info = viewer.write_viewer(tmp_path / "v.html", P, C, P[:50], title="t")
    s = (tmp_path / "v.html").read_text()
    assert info["points"] == 5000 and "<canvas" in s and "http" not in s.split("<script>")[1]    # no external resources
