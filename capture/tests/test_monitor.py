"""Monitor: live statistics, bounded latest-frame slot, preview rendering, recorder view, HTTP server + its security limits.
No ROS graph is needed (the node is used without start())."""
import http.client
import json
import threading
import time
from pathlib import Path

import numpy as np
import pytest
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage, Image

from insight_capture.monitor import preview
from insight_capture.monitor.live_stats import LatestSlot, TopicLive
from insight_capture.monitor.recorder_view import RecorderView
from insight_capture.monitor.ros_node import MonitorNode
from insight_capture.monitor import server as srv
from insight_capture.session import write_json

NS = 10**9


# ---------------------------------------------------------------- live statistics (existing stats.analyze underneath)
def feed(t, hz, secs, t0=1_000 * NS, skip=(), jitter_ns=0, stamp_base=5 * NS):
    p = NS / hz
    n = int(secs * hz)
    for i in range(n):
        if i in skip:
            continue
        j = jitter_ns * ((-1) ** i)
        t.push(t0 + int(i * p) + j, stamp_base + int(i * p), 100, wall_ns=time.time_ns())
    return t0 + int(n * p)


def test_rates_counts_intervals_jitter():
    t = TopicLive("/imu", "imu", "sensor_msgs/msg/Imu", 400.0, window_s=10)
    end = feed(t, 400, 5, jitter_ns=50_000)
    s = t.snapshot(end, time.time_ns())
    assert s["count"] == 2000 and abs(s["delivered_hz"] - 400.0) < 0.5 and abs(s["recv_rate_hz"] - 400.0) < 1
    assert 2.3 < s["recv_interval_ms"]["p50"] < 2.7 and s["recv_interval_ms"]["max"] < 3.0
    assert s["status"] == "ok" and s["stamp_jitter_ms"] < 0.1       # header stamps are exact even if arrival jitters
    assert s["stamp_gap_events"] == 0


def test_slow_stale_and_no_data_states():
    t = TopicLive("/d", "depth", "sensor_msgs/msg/Image", 15.0)
    assert t.snapshot()["status"] == "no_data"
    end = feed(t, 10, 6)                                           # delivers 10 Hz against nominal 15
    assert t.snapshot(end, time.time_ns())["status"] == "slow"
    assert t.snapshot(end + 5 * NS, time.time_ns())["status"] == "stale"
    latched = TopicLive("/tf_static", "tf_static", "tf2_msgs/msg/TFMessage", None)
    latched.push(1, None, 10)
    assert latched.snapshot(60 * NS)["status"] == "ok"             # unknown nominal -> never judged stale


def test_dropped_frames_show_as_gaps_and_loss_in_window():
    t = TopicLive("/c", "rgb", "sensor_msgs/msg/CompressedImage", 30.0)
    end = feed(t, 30, 8, skip=set(range(100, 130)))                # 1 s hole
    s = t.snapshot(end, time.time_ns())
    assert s["stamp_gap_events"] == 1 and s["stamp_max_gap_ms"] > 900 and s["delivered_hz"] < 29


def test_memory_is_bounded():
    t = TopicLive("/imu", "imu", "x", 400.0, window_s=10, maxlen=500)
    feed(t, 400, 30)
    assert len(t._d) == 500 and t.count == 12000                    # cumulative count is exact, the window is bounded


def test_rates_use_monotonic_time_not_wall_clock():
    """a wall-clock step (WSL2 timesyncd) must not change the displayed rate: pushes carry monotonic ns only."""
    t = TopicLive("/imu", "imu", "x", 400.0)
    end = feed(t, 400, 3)
    a = t.snapshot(end, 0)["recv_rate_hz"]
    b = t.snapshot(end, 10**18)["recv_rate_hz"]
    assert a == b


def test_latest_slot_keeps_only_the_newest_frame():
    s = LatestSlot()
    for i in range(50):
        s.put(bytes([i]), i, None)
    seq, data, wall, _ = s.get()
    assert seq == 50 and data == bytes([49]) and s.dropped == 49
    s.clear()
    assert s.get() is None


# ---------------------------------------------------------------- preview rendering
def mk_image(enc, w, h, arr):
    m = Image(); m.height, m.width, m.encoding = h, w, enc
    m.step = arr.dtype.itemsize * w; m.data = arr.tobytes()
    return serialize_message(m)


def decode(jpg):
    import cv2
    return cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_UNCHANGED)


def test_mono8_roundtrip_shape():
    a = (np.arange(64 * 48) % 251).astype(np.uint8).reshape(48, 64)
    jpg, info = preview.render_image(mk_image("mono8", 64, 48, a), "sensor_msgs/msg/Image", max_w=None)
    d = decode(jpg)
    assert d.shape == (48, 64) and info["kind"] == "mono8" and abs(float(d.mean()) - float(a.mean())) < 6


def test_rgb_jpeg_is_passed_through_untouched():
    import cv2
    ok, jpg = cv2.imencode(".jpg", np.full((40, 30, 3), 90, np.uint8))
    m = CompressedImage(); m.format = "jpeg"; m.data = jpg.tobytes()
    out, info = preview.render_image(serialize_message(m), "sensor_msgs/msg/CompressedImage")
    assert out == jpg.tobytes() and info["kind"] == "jpeg-passthrough" and (info["width"], info["height"]) == (30, 40)


def test_depth_gray_and_colormap_make_no_unit_or_invalid_pixel_assumption():
    yy, xx = np.mgrid[0:60, 0:80]
    base = (500 + 5 * yy + 3 * xx).astype("<u2")
    ga, ia = preview.render_image(mk_image("mono16", 80, 60, base), "sensor_msgs/msg/Image", "gray", None)
    gb, ib = preview.render_image(mk_image("mono16", 80, 60, (base * 2).astype("<u2")), "sensor_msgs/msg/Image", "gray", None)
    A, B = decode(ga).astype(int), decode(gb).astype(int)
    assert np.abs(A - B).max() <= 4                                   # a pure rescale of the raw counts looks identical: no metric scale is applied
    assert "unit unverified" in ia["range_note"] and ib["range_raw_counts"][0] > ia["range_raw_counts"][0]
    c, _ = preview.render_image(mk_image("mono16", 80, 60, base), "sensor_msgs/msg/Image", "turbo", None)
    assert decode(c).shape == (60, 80, 3)
    z = base.copy(); z[0, 0] = 0; z[0, 1] = 65535                      # 0 / 65535 meaning is unconfirmed: they are ordinary values
    jz, iz = preview.render_image(mk_image("mono16", 80, 60, z), "sensor_msgs/msg/Image", "gray", None)
    assert iz["range_raw_counts"][1] < 65535


def test_unknown_encoding_or_type_is_an_error_not_a_guess():
    with pytest.raises(preview.PreviewError):
        preview.render_image(mk_image("bayer_rggb8", 8, 8, np.zeros((8, 8), np.uint8)), "sensor_msgs/msg/Image")
    with pytest.raises(preview.PreviewError):
        preview.render_image(b"", "sensor_msgs/msg/Imu")


# ---------------------------------------------------------------- recorder view (read-only)
def test_recorder_view_reads_state_speed_disk_without_writing(tmp_path):
    sd = tmp_path / "20260101_000000_x"
    (sd / "bag").mkdir(parents=True)
    write_json(sd / "session.json", {"status": "recording", "supervisor_pid": __import__("os").getpid(), "heartbeat_utc": "t1", "elapsed_s": 12.0, "free_gb": 500.0})
    write_json(sd / "manifest.json", {"status": "recording", "camera": {"firmware": "2.1.5"}, "depth": {"enabled": True}})
    (tmp_path / "ACTIVE").write_text(str(sd))
    v = RecorderView(tmp_path, speed_window_s=5)
    (sd / "bag" / "bag_0.db3").write_bytes(b"0" * 1000)
    before = sorted(p.name for p in sd.rglob("*"))
    s1 = v.status()
    time.sleep(0.5)
    (sd / "bag" / "bag_0.db3").write_bytes(b"0" * (1000 + 5_000_000))
    s2 = v.status()
    assert s2["active"] and s2["session"]["id"] == sd.name and s2["session"]["elapsed_s"] == 12.0 and s2["session"]["firmware"] == "2.1.5"
    assert s2["session"]["write_bytes_per_s"] > 1_000_000 and s2["session"]["bag_bytes"] == 5_001_000
    assert s2["disk"]["free_gb"] > 0
    assert sorted(p.name for p in sd.rglob("*")) == before            # nothing created in the session directory


def test_recorder_view_never_raises_on_garbage(tmp_path):
    (tmp_path / "ACTIVE").write_text("/nonexistent")
    assert RecorderView(tmp_path).status()["session"] is None


# ---------------------------------------------------------------- HTTP server + security
@pytest.fixture()
def web(tmp_path):
    node = MonitorNode()
    from insight_capture.monitor.live_stats import LatestSlot, TopicLive
    node.live["/l"] = TopicLive("/l", "stereo_left", "sensor_msgs/msg/Image", 30.0)
    end = feed(node.live["/l"], 30, 5)
    node.slots["stereo_left"] = LatestSlot()
    node.roles["stereo_left"] = {"topic": "/l", "type": "sensor_msgs/msg/Image"}
    node.slots["stereo_left"].put(mk_image("mono8", 32, 24, np.zeros((24, 32), np.uint8)), time.time_ns(), None)
    sd = tmp_path / "sess"; (sd / "bag").mkdir(parents=True)
    write_json(sd / "session.json", {"status": "complete"})
    write_json(sd / "manifest.json", {"status": "complete"})
    s = srv.make_server(node, tmp_path, "127.0.0.1", 0)
    th = threading.Thread(target=s.serve_forever, daemon=True); th.start()
    yield node, s, tmp_path
    s.shutdown(); s.server_close()


def req(s, method, path, body=None, headers=None, host=None):
    c = http.client.HTTPConnection("127.0.0.1", s.server_port, timeout=5)
    h = dict(headers or {})
    if host:
        h["Host"] = host
    c.request(method, path, body=None if body is None else json.dumps(body), headers=h)
    r = c.getresponse()
    return r.status, r.getheaders(), r.read()


def test_page_stats_and_frame(web):
    node, s, _ = web
    st, _, body = req(s, "GET", "/")
    assert st == 200 and b"Insight 9 capture monitor" in body and srv.Handler.token.encode() in body
    st, _, body = req(s, "GET", "/api/stats")
    j = json.loads(body)
    assert st == 200 and j["topics"][0]["role"] == "stereo_left" and "recorder" in j and j["recorder"]["session"]["id"] == "sess"
    st, h, body = req(s, "GET", "/api/frame/stereo_left")
    assert st == 200 and dict(h)["Content-Type"] == "image/jpeg" and body[:2] == b"\xff\xd8"
    assert req(s, "GET", "/api/frame/../../etc/passwd")[0] == 404 and req(s, "GET", "/api/frame/nonsense")[0] == 404


def test_pause_preview_is_independent_and_reversible(web):
    node, s, _ = web
    tok = {"X-Monitor-Token": srv.Handler.token, "Content-Type": "application/json"}
    st, _, b = req(s, "POST", "/api/preview", {"enabled": False}, tok)
    assert st == 200 and json.loads(b)["enabled"] is False and node.preview_enabled is False
    st, h, _ = req(s, "GET", "/api/frame/stereo_left")
    assert dict(h)["X-Preview"] == "paused"
    assert json.loads(req(s, "GET", "/api/stats")[2])["topics"][0]["count"] == 150            # statistics keep running while preview is paused
    req(s, "POST", "/api/preview", {"enabled": True, "depth_mode": "turbo", "hz": 99}, tok)
    assert node.preview_enabled and node.depth_mode == "turbo" and node.preview_hz == 30.0     # clamped


def test_post_needs_token_and_same_origin_and_host_is_checked(web):
    node, s, _ = web
    assert req(s, "POST", "/api/preview", {"enabled": False})[0] == 403                           # no token
    assert req(s, "POST", "/api/preview", {"enabled": False}, {"X-Monitor-Token": "nope"})[0] == 403
    assert req(s, "POST", "/api/preview", {"enabled": False}, {"X-Monitor-Token": srv.Handler.token, "Origin": "http://evil.example"})[0] == 403
    assert node.preview_enabled is True
    assert req(s, "GET", "/api/stats", host="evil.example")[0] == 403                             # DNS-rebinding style Host
    assert req(s, "POST", "/api/open_dataset", {}, {"X-Monitor-Token": srv.Handler.token}, host="evil.example")[0] == 403


def test_open_dataset_only_opens_the_current_session_dir(web, monkeypatch):
    node, s, root = web
    calls = []
    monkeypatch.setattr(srv.subprocess, "Popen", lambda cmd, **k: calls.append(cmd))
    monkeypatch.setattr(srv, "open_folder_command", lambda p: ["fake-opener", p])
    st, _, b = req(s, "POST", "/api/open_dataset", {"path": "/etc"}, {"X-Monitor-Token": srv.Handler.token})
    assert st == 200 and calls == [["fake-opener", str(root / "sess")]]                           # a client-supplied path is ignored


def test_corrupt_frame_yields_placeholder_and_server_survives(web):
    node, s, _ = web
    node.slots["stereo_left"].put(b"not a cdr message", time.time_ns(), None)
    st, h, body = req(s, "GET", "/api/frame/stereo_left")
    assert st in (200, 500) and (st == 500 or dict(h).get("X-Preview") == "error")
    assert req(s, "GET", "/api/health")[0] == 200


def test_refuses_non_loopback_bind_without_flag():
    import types
    from insight_capture.monitor import main as mm
    a = types.SimpleNamespace(host="0.0.0.0", allow_remote=False, port=0, root=None, profile=None, prefix=None, preview_hz=10, no_preview=False, nice=10)
    assert mm.run(a) == 2


def test_open_folder_command_shapes(monkeypatch):
    from insight_capture import sysinfo
    monkeypatch.setattr(sysinfo.shutil, "which", lambda n: None)
    assert sysinfo.open_folder_command("/x") is None
    monkeypatch.setattr(sysinfo.shutil, "which", lambda n: "/usr/bin/xdg-open" if n == "xdg-open" else None)
    assert sysinfo.open_folder_command("/x") == ["xdg-open", "/x"]


def test_recorder_package_does_not_import_the_monitor():
    """isolation by construction: the recording chain must not depend on the monitor package."""
    src = "".join((Path(__file__).resolve().parents[1] / "insight_capture" / f).read_text() for f in ("recorder.py", "session.py", "bagdb.py"))
    assert "monitor" not in src.replace("monitoring", "")


def test_write_speed_survives_sparse_polling(tmp_path):
    sd = tmp_path / "s"; (sd / "bag").mkdir(parents=True)
    write_json(sd / "session.json", {"status": "recording", "supervisor_pid": __import__("os").getpid()})
    (tmp_path / "ACTIVE").write_text(str(sd))
    v = RecorderView(tmp_path, speed_window_s=0.2)
    (sd / "bag" / "a.db3").write_bytes(b"0" * 100)
    v.status(); time.sleep(0.6)
    (sd / "bag" / "a.db3").write_bytes(b"0" * 3_000_100)
    assert v.status()["session"]["write_bytes_per_s"] > 1_000_000        # two samples farther apart than the window still give a speed


def test_light_mode_never_subscribes_to_image_streams():
    full, light = MonitorNode(), MonitorNode(light=True)
    for role in ("stereo_left", "stereo_right", "rgb", "depth"):
        assert full.wants(role) and not light.wants(role)
    for role in ("imu", "vio", "rgb_info", "stereo_left_info", "stereo_right_info", "tf_static"):
        assert light.wants(role)
    assert not full.wants("depth", depth_publishing=False)             # depth that nobody publishes is not subscribed


def test_monitor_leaves_dds_cleanly_on_sigterm_and_sighup():
    import inspect
    from insight_capture.monitor import main as mm
    src = inspect.getsource(mm.run)
    assert "SIGTERM" in src and "SIGHUP" in src and "SIGINT" in src and "node.shutdown()" in src
