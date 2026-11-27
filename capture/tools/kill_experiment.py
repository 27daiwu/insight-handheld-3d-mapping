#!/usr/bin/env python3
"""Kill experiment: what does abruptly removing a ROS reader do to a recording? (SIMULATOR; isolated localhost-only domain.)

  victim  : monitor | bare   (bare = minimal rclpy raw subscriber on imu/stereo/rgb/depth, NO monitor code)
  signal  : KILL | TERM
  --udp   : FASTDDS_BUILTIN_TRANSPORTS=UDPv4 for every process (no shared memory), as on a remote camera link
Timeline inside the recording: victim starts at ~+12 s, is signalled at ~+35 s; the recording lasts --duration (default 80 s).
Result: header-stamp gap count / count loss per window (before victim | victim running | 0-25 s after the signal | later) per topic.
"""
import argparse
import json
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

CAP = Path(__file__).resolve().parents[1]
BARE = r'''
import sys, time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message
rclpy.init(); n = rclpy.create_node("bare_reader")
P = "/camera/camera"
for t, ty, rel in ((f"{P}/imu", "sensor_msgs/msg/Imu", 0), (f"{P}/infra1/image_rect_raw", "sensor_msgs/msg/Image", 0), (f"{P}/color/image_rect_raw/compressed", "sensor_msgs/msg/CompressedImage", 0), (f"{P}/depth/image_rect_raw", "sensor_msgs/msg/Image", 0)):
    n.create_subscription(get_message(ty), t, lambda m: None, QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=3, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True)
rclpy.spin(n)
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--victim", choices=["monitor", "bare", "none"], required=True)
    ap.add_argument("--signal", choices=["KILL", "TERM"], default="KILL")
    ap.add_argument("--udp", action="store_true")
    ap.add_argument("--duration", type=int, default=80)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    env = dict(os.environ)
    dom = str(random.randint(121, 199))
    env.update(ROS_DOMAIN_ID=dom, ROS_LOCALHOST_ONLY="1", INSIGHT_CAMERA_API="off", INSIGHT_NO_AUTO_DELIVER="1",
               INSIGHT_DATA_ROOT=str(Path.home() / "insight_data" / "killexp"), PYTHONPATH=str(CAP) + ":" + env.get("PYTHONPATH", ""))
    if a.udp:
        env["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
    subprocess.run(["ros2", "daemon", "start"], env=env, capture_output=True)
    sim = subprocess.Popen([sys.executable, "sim/sim_fw215.py", "--depth-hz", "15"], cwd=CAP, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    victim, t_kill = None, None
    try:
        time.sleep(6)
        label = f"k{a.victim}{a.signal}{'udp' if a.udp else ''}"
        r = subprocess.run([sys.executable, "-m", "insight_capture", "record", "--name", label, "--duration", str(a.duration), "--probe-seconds", "2", "--firmware", "sim",
                            *sum((["--expect", e] for e in ("imu=400", "rgb=30", "stereo_left=30", "stereo_right=30", "vio=100", "depth=15", "rgb_info=30", "stereo_left_info=30", "stereo_right_info=30")), [])],
                           cwd=CAP, env=env, capture_output=True, text=True)
        assert r.returncode == 0, r.stdout[-500:] + r.stderr[-300:]
        sd = sorted(Path(env["INSIGHT_DATA_ROOT"]).glob(f"*_{label}"))[-1]
        t_rec = time.time()
        time.sleep(12)
        t_start = time.time()
        if a.victim == "monitor":
            victim = subprocess.Popen([sys.executable, "-m", "insight_capture", "monitor", "--port", str(random.randint(19100, 19900))], cwd=CAP, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        elif a.victim == "bare":
            victim = subprocess.Popen([sys.executable, "-c", BARE], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(23)
        t_kill = time.time()
        if victim:
            victim.send_signal(signal.SIGKILL if a.signal == "KILL" else signal.SIGTERM)
        while json.loads((sd / "session.json").read_text()).get("status") not in ("complete", "stopped_abnormal"):
            time.sleep(1)
    finally:
        sim.send_signal(signal.SIGINT)
        try:
            sim.wait(15)
        except subprocess.TimeoutExpired:
            sim.kill()
        if victim and victim.poll() is None:
            victim.kill()
        subprocess.run(["ros2", "daemon", "stop"], env=env, capture_output=True)
    sys.path.insert(0, str(CAP))
    from insight_capture import bagdb, diagnostics as D
    ser = bagdb.read_series(sd / "bag")
    ref = {"/camera/camera/imu": 400.0, "/camera/camera/vio_100hz": 100.0, "/camera/camera/infra1/image_rect_raw": 30.0, "/camera/camera/color/image_rect_raw/compressed": 30.0,
           "/camera/camera/depth/image_rect_raw": 15.0}
    ks, ve = int(t_kill * 1e9), int(t_start * 1e9)
    wins = {"before_victim": (0, ve), "victim_running": (ve, ks), "after_signal_0_25s": (ks, ks + 25 * 10**9), "after_signal_25s_plus": (ks + 25 * 10**9, 10**30)}
    out = {"victim": a.victim, "signal": a.signal, "udp_only": a.udp, "source": "simulator", "windows": {}}
    for w, (lo, hi) in wins.items():
        out["windows"][w] = {}
        for t, hz in ref.items():
            s = ser[t]
            idx = [i for i, r in enumerate(s["recv"]) if lo <= r < hi]
            st = [s["stamps"][i] for i in idx]
            if len(st) < 5:
                continue
            span = (st[-1] - st[0]) / 1e9
            exp = span * hz + 1
            g = D.gaps(st, 1e9 / hz, 1.5)
            out["windows"][w][t.split("camera/camera/")[-1]] = {"span_s": round(span, 1), "count": len(st), "loss_pct": round(100 * max(0, 1 - len(st) / exp), 3), "gap_events": len(g), "max_gap_ms": max([x["dur_ms"] for x in g], default=0)}
    Path(a.out).write_text(json.dumps(out, indent=1))
    for w, d in out["windows"].items():
        print(w, {k.split("/")[0]: (v["loss_pct"], v["gap_events"], round(v["max_gap_ms"])) for k, v in d.items()})
    import shutil
    shutil.rmtree(sd / "bag", ignore_errors=True)


if __name__ == "__main__":
    main()
