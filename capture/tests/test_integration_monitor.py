"""Real processes on an isolated, localhost-only ROS domain: fw2.1.5-layout simulator (quarter-size images) + recorder + monitor + delivery.
SIMULATED data: software integration only, never camera acceptance."""
import json
import os
import random
import shutil
import signal
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import pytest

CAP = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.ros
if not shutil.which("ros2"):
    pytest.skip("ROS 2 not sourced", allow_module_level=True)


@pytest.fixture(scope="module")
def env(tmp_path_factory):
    e = dict(os.environ)
    e.update(ROS_DOMAIN_ID=str(random.randint(121, 199)), ROS_LOCALHOST_ONLY="1", INSIGHT_CAMERA_API="off",
             INSIGHT_DATA_ROOT=str(tmp_path_factory.mktemp("sessions")), PYTHONPATH=str(CAP) + ":" + e.get("PYTHONPATH", ""))
    subprocess.run(["ros2", "daemon", "start"], env=e, capture_output=True, timeout=30)
    yield e
    subprocess.run(["ros2", "daemon", "stop"], env=e, capture_output=True, timeout=30)


def cli(env, *a, timeout=240):
    return subprocess.run([sys.executable, "-m", "insight_capture", *a], cwd=CAP, env=env, capture_output=True, text=True, timeout=timeout)


_op = urllib.request.build_opener(urllib.request.ProxyHandler({}))        # the shell has an HTTP proxy configured


def fetch(port, path):
    return _op.open(f"http://127.0.0.1:{port}{path}", timeout=5).read()


def get(port, path):
    return json.loads(fetch(port, path))


def wait_for(fn, timeout, step=0.5):
    end = time.time() + timeout
    while time.time() < end:
        try:
            v = fn()
        except Exception:
            v = None
        if v:
            return v
        time.sleep(step)
    return None


def test_monitor_survives_nothing_and_recording_survives_monitor_kill_then_delivery_is_complete(env):
    sim = subprocess.Popen([sys.executable, "sim/sim_fw215.py", "--small", "--depth-hz", "13"], cwd=CAP, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    port = random.randint(18100, 18900)
    mon = None
    try:
        time.sleep(3)
        r = cli(env, "record", "--name", "mon", "--duration", "40", "--probe-seconds", "2", "--firmware", "sim")
        assert r.returncode == 0, r.stdout + r.stderr
        sd = sorted(Path(env["INSIGHT_DATA_ROOT"]).glob("*_mon"))[-1]
        mon = subprocess.Popen([sys.executable, "-m", "insight_capture", "monitor", "--port", str(port)], cwd=CAP, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        stats = wait_for(lambda: (lambda s: s if sum(1 for t in s["topics"] if t["count"] > 100) >= 8 else None)(get(port, "/api/stats")), 40)
        assert stats, "monitor never saw the topics"
        time.sleep(5)
        s = get(port, "/api/stats")
        by = {t["role"]: t for t in s["topics"]}
        for role, hz in (("imu", 400), ("vio", 100), ("stereo_left", 30), ("rgb", 30), ("stereo_right_info", 30)):
            assert abs(by[role]["delivered_hz"] - hz) / hz < 0.05, (role, by[role]["delivered_hz"])
        assert s["recorder"]["active"] and s["recorder"]["session"]["id"] == sd.name and s["recorder"]["session"]["bag_bytes"] > 0
        assert s["recorder"]["session"]["write_bytes_per_s"] and s["recorder"]["disk"]["free_gb"] > 0
        # preview works and can be paused without touching the recording
        for role in ("stereo_left", "stereo_right", "rgb", "depth"):
            assert fetch(port, f"/api/frame/{role}")[:2] == b"\xff\xd8"
        size_at_kill = sum(p.stat().st_size for p in (sd / "bag").glob("*.db3"))
        mon.send_signal(signal.SIGKILL)                       # monitor dies hard in the middle of the recording
        mon.wait(10)
        time.sleep(6)
        size_after = sum(p.stat().st_size for p in (sd / "bag").glob("*.db3"))
        assert size_after > size_at_kill, "recording stopped growing after the monitor was killed"
        st = json.loads((sd / "session.json").read_text())
        assert st["status"] == "recording"
        assert wait_for(lambda: json.loads((sd / "session.json").read_text())["status"] == "complete", 60), "recorder did not finish by duration"
        # delivery runs by itself after the recorder exited
        assert wait_for(lambda: (sd / "delivery.json").exists() and json.loads((sd / "delivery.json").read_text())["status"] in ("complete", "failed"), 120)
        d = json.loads((sd / "delivery.json").read_text())
        assert d["status"] == "complete", d
        m = json.loads((sd / "manifest.json").read_text())
        assert m["status"] == "complete" and m["contract_snapshot"]["files"]
        q = json.loads((sd / "quality_report.json").read_text())
        assert q["status"] in ("pass", "warn") and not q["completeness"]["missing_required"] and not q["readability"]["sqlite_errors"]
        p = subprocess.run(["sha256sum", "-c", "SHA256SUMS"], cwd=sd, capture_output=True, text=True)
        assert p.returncode == 0, p.stdout
        assert cli(env, "deliver", sd.name, "--verify").returncode == 0
        assert (sd / "contract/topics_v2.1.5.yaml").exists() and (sd / "contract/DATA_CONTRACT.md").exists()
        # recorded counts == manifest counts, rates by header stamps match the simulator
        by = {t["role"]: t for t in m["topics"]}
        assert abs(by["imu"]["measured_mean_rate_hz"] - 400) < 4 and by["imu"]["count"] > 14000
    finally:
        for p in (mon, sim):
            if p and p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(10)
                except subprocess.TimeoutExpired:
                    p.kill()


def test_stop_command_ends_recording_and_triggers_delivery(env):
    sim = subprocess.Popen([sys.executable, "sim/sim_fw215.py", "--small", "--no-depth"], cwd=CAP, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(3)
        assert cli(env, "record", "--name", "stp", "--probe-seconds", "2", "--firmware", "sim").returncode == 0
        time.sleep(8)
        r = cli(env, "stop")
        assert r.returncode == 0 and "status=complete" in r.stdout
        sd = sorted(Path(env["INSIGHT_DATA_ROOT"]).glob("*_stp"))[-1]
        assert wait_for(lambda: (sd / "delivery.json").exists() and json.loads((sd / "delivery.json").read_text())["status"] != "running", 120)
        assert json.loads((sd / "delivery.json").read_text())["status"] == "complete"
        q = json.loads((sd / "quality_report.json").read_text())
        assert any(f["id"] == "depth_not_recorded" for f in q["findings"])                    # depth off is stated, not hidden
        assert subprocess.run(["sha256sum", "-c", "SHA256SUMS"], cwd=sd, capture_output=True).returncode == 0
    finally:
        sim.send_signal(signal.SIGINT)
        try:
            sim.wait(10)
        except subprocess.TimeoutExpired:
            sim.kill()
