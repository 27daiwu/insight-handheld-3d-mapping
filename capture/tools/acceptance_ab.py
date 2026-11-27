#!/usr/bin/env python3
"""Acceptance / overhead harness for the monitor (M1) and delivery (M2). Works with the simulator (--sim) AND with the real camera (omit --sim).

Scenarios (one recording each, `--duration` seconds):
  base     : recorder only (no monitor, no client)                          -> reference quality + recorder CPU
  monitor  : recorder + monitor + a headless 'browser' polling all 4 previews at --client-hz and /api/stats at 1 Hz
  long     : like 'monitor' but with events: browser closed for a while, monitor killed with SIGKILL and restarted (recorder must not care)

Measured per run: header-stamp count loss / delivered rate per stream (from the delivered quality_report.json), bag size & write speed,
CPU seconds of the recorder process tree and of the monitor, monitor RSS, request statistics of the client, delivery result (SHA256SUMS verify).
Everything is written to --out as JSON. SIMULATED runs say so in the file ("source": "simulator") and are never camera acceptance.

  python3 tools/acceptance_ab.py --sim --duration 120 --out /tmp/acc base monitor base monitor
  python3 tools/acceptance_ab.py --duration 305 --out /tmp/acc_real long        # real camera on ROS_DOMAIN_ID=9
"""
import argparse
import json
import os
import random
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path

CAP = Path(__file__).resolve().parents[1]
ROLES = ("stereo_left", "stereo_right", "rgb", "depth")
EXPECT = ["imu=400", "rgb=30", "stereo_left=30", "stereo_right=30", "vio=100", "depth=15", "rgb_info=30", "stereo_left_info=30", "stereo_right_info=30"]
CLK = os.sysconf("SC_CLK_TCK")


def cpu_s(pid):
    try:
        f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
        return (int(f[11]) + int(f[12])) / CLK
    except OSError:
        return 0.0


def rss_mb(pid):
    try:
        for l in open(f"/proc/{pid}/status"):
            if l.startswith("VmRSS"):
                return int(l.split()[1]) / 1024
    except OSError:
        pass
    return 0.0


def descendants(root):
    ppid = {}
    for d in os.listdir("/proc"):
        if d.isdigit():
            try:
                ppid[int(d)] = int(open(f"/proc/{d}/stat").read().rsplit(")", 1)[1].split()[1])
            except (OSError, IndexError, ValueError):
                pass
    out, todo = {root}, [root]
    while todo:
        p = todo.pop()
        for c, pp in ppid.items():
            if pp == p and c not in out:
                out.add(c); todo.append(c)
    return out


class Client(threading.Thread):
    """Stands in for a browser tab: polls the four preview frames and the stats."""

    def __init__(self, port, hz):
        super().__init__(daemon=True)
        self.port, self.hz, self.stop_flag, self.paused = port, hz, False, False
        self.n = self.bytes = self.err = 0
        self.lat = []
        self.op = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def _get(self, path):
        t = time.perf_counter()
        try:
            b = self.op.open(f"http://127.0.0.1:{self.port}{path}", timeout=5).read()
            self.n += 1; self.bytes += len(b); self.lat.append((time.perf_counter() - t) * 1e3)
        except Exception:
            self.err += 1

    def run(self):
        nxt = 0.0
        while not self.stop_flag:
            if self.paused:
                time.sleep(0.2); continue
            now = time.time()
            if now >= nxt:
                for r in ROLES:
                    self._get(f"/api/frame/{r}")
                nxt = now + 1.0 / self.hz
            self._get("/api/stats")
            time.sleep(max(0.0, min(1.0, nxt - time.time())))

    def summary(self):
        l = sorted(self.lat)
        return {"requests": self.n, "errors": self.err, "MB": round(self.bytes / 1e6, 1), "lat_ms_p50": round(l[len(l) // 2], 1) if l else None, "lat_ms_p99": round(l[int(len(l) * .99)], 1) if l else None}


def cli(env, *a, timeout=300):
    return subprocess.run([sys.executable, "-m", "insight_capture", *a], cwd=CAP, env=env, capture_output=True, text=True, timeout=timeout)


def start_monitor(env, port):
    return subprocess.Popen([sys.executable, "-m", "insight_capture", "monitor", "--port", str(port)], cwd=CAP, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def run_one(label, scenario, args, env):
    root = Path(env["INSIGHT_DATA_ROOT"])
    port = random.randint(18100, 18900)
    res = {"label": label, "scenario": scenario, "source": "simulator" if args.sim else "real camera", "duration_s": args.duration, "events": []}
    mon = client = None
    ev = lambda m: res["events"].append({"t": round(time.time() - t0, 1), "event": m})
    r = cli(env, "record", "--name", label, "--duration", str(args.duration), "--probe-seconds", "2", *sum((["--expect", e] for e in EXPECT), []),
            *(["--firmware", "sim"] if args.sim else []))
    t0 = time.time()
    if r.returncode != 0:
        res["error"] = r.stdout[-600:] + r.stderr[-300:]
        return res
    sd = sorted(root.glob(f"*_{label}"))[-1]
    res["session"] = str(sd)
    st = json.loads((sd / "session.json").read_text())
    sup = st["supervisor_pid"]
    cpu0 = {p: cpu_s(p) for p in descendants(sup)}
    last = dict(cpu0)                    # last CPU reading per process of the recorder tree (read while they are alive)
    mon_cpu0 = 0.0
    if scenario in ("monitor", "long"):
        mon = start_monitor(env, port); ev("monitor started")
        time.sleep(4)
        client = Client(port, args.client_hz); client.start(); ev("browser client started")
        mon_cpu0 = cpu_s(mon.pid)
    mon_cpu_acc, rss_max, killed_at = 0.0, 0.0, None
    while True:
        t = time.time() - t0
        s = json.loads((sd / "session.json").read_text())
        if s.get("status") in ("complete", "stopped_abnormal", "finalize_failed"):
            break
        if scenario == "long":
            if client and 90 <= t < 150 and not client.paused:
                client.paused = True; ev("browser closed (client idle)")
            if client and t >= 150 and client.paused:
                client.paused = False; ev("browser reopened")
            if mon and t >= args.duration * 0.66 and killed_at is None:
                mon_cpu_acc += cpu_s(mon.pid) - mon_cpu0
                mon.send_signal(signal.SIGKILL); mon.wait(10); killed_at = t; ev("monitor SIGKILLed")
            if killed_at and mon.poll() is not None and t >= killed_at + 20 and mon.returncode == -9:
                mon = start_monitor(env, port); mon_cpu0 = 0.0; ev("monitor restarted")
                client.port = port
        for p in descendants(sup):
            c = cpu_s(p)
            if c > 0:
                cpu0.setdefault(p, 0.0); last[p] = c
        if mon and mon.poll() is None:
            rss_max = max(rss_max, rss_mb(mon.pid))
        time.sleep(1.0)
    wall = time.time() - t0
    if client:
        client.stop_flag = True; res["client"] = client.summary()
    res["recorder_cpu_pct"] = round(100 * sum(last.get(p, cpu0[p]) - cpu0[p] for p in cpu0) / wall, 1)
    if mon and mon.poll() is None:
        mon_cpu_acc += cpu_s(mon.pid) - mon_cpu0
        mon.send_signal(signal.SIGTERM); mon.wait(15)
    if scenario in ("monitor", "long"):
        res["monitor_cpu_pct"] = round(100 * mon_cpu_acc / wall, 1); res["monitor_rss_mb_max"] = round(rss_max, 1)
    # delivery (runs by itself)
    end = time.time() + 600
    while time.time() < end:
        d = json.loads((sd / "delivery.json").read_text()) if (sd / "delivery.json").exists() else {}
        if d.get("status") in ("complete", "failed"):
            break
        time.sleep(2)
    res["delivery"] = d
    man = json.loads((sd / "manifest.json").read_text())
    res["manifest_status"], res["stop_reason"] = man["status"], man["stop_reason"]
    res["bag_gb"] = round(man["bag"]["size_bytes"] / 1e9, 3)
    res["write_MBps"] = round(man["bag"]["size_bytes"] / 1e6 / max(man["time"]["duration_s"], 1), 1)
    q = json.loads((sd / "quality_report.json").read_text())
    res["quality_status"] = q["status"]
    res["findings"] = [f"{f['level']} {f['id']}" for f in q["findings"]]
    res["streams"] = {k: {x: v.get(x) for x in ("count", "delivered_hz", "count_loss_pct", "gap_events", "stamp_jitter_ms")} | {"max_interval_ms": (v.get("interval_ms") or {}).get("max")} for k, v in q["streams"].items()}
    res["systemic_holes"] = q["systemic_holes"]
    v = subprocess.run(["sha256sum", "-c", "SHA256SUMS"], cwd=sd, capture_output=True, text=True)
    res["sha256sum_c_rc"] = v.returncode
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenarios", nargs="+", choices=["base", "monitor", "long"])
    ap.add_argument("--sim", action="store_true", help="start the fw2.1.5-layout simulator (full size) on an isolated localhost-only domain")
    ap.add_argument("--duration", type=int, default=120)
    ap.add_argument("--client-hz", type=float, default=5.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--root", default=str(Path.home() / "insight_data" / "acceptance"))
    ap.add_argument("--delete-bags", action="store_true", help="remove bag/ after each run (keep json) to save disk")
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ); env["INSIGHT_DATA_ROOT"] = a.root; env["PYTHONPATH"] = str(CAP) + ":" + env.get("PYTHONPATH", "")
    sim = None
    if a.sim:
        env.update(ROS_DOMAIN_ID=str(random.randint(121, 199)), ROS_LOCALHOST_ONLY="1", INSIGHT_CAMERA_API="off")
        subprocess.run(["ros2", "daemon", "start"], env=env, capture_output=True)
        sim = subprocess.Popen([sys.executable, "sim/sim_fw215.py", "--depth-hz", "15"], cwd=CAP, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(6)
    results = []
    try:
        for i, sc in enumerate(a.scenarios):
            label = f"acc{i}{sc}"
            print(f"--- {label} ({a.duration}s) ...", flush=True)
            r = run_one(label, sc, a, env)
            results.append(r)
            (out / f"{label}.json").write_text(json.dumps(r, indent=1))
            print(json.dumps({k: r.get(k) for k in ("label", "recorder_cpu_pct", "monitor_cpu_pct", "monitor_rss_mb_max", "write_MBps", "quality_status", "sha256sum_c_rc")}), flush=True)
            if a.delete_bags and r.get("session"):
                import shutil
                shutil.rmtree(Path(r["session"]) / "bag", ignore_errors=True)
    finally:
        if sim:
            sim.send_signal(signal.SIGINT)
            try:
                sim.wait(15)
            except subprocess.TimeoutExpired:
                sim.kill()
            subprocess.run(["ros2", "daemon", "stop"], env=env, capture_output=True)
    (out / "summary.json").write_text(json.dumps(results, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
