"""End-to-end: fw2.1.5 simulator + the real (non-mock) Web console on an isolated ROS domain, driven over HTTP only.
Covers the whole operator workflow: state, preflight, record, browser refresh / console restart during a recording, delivery, auto quality
inspection (must never modify the delivered session), manual retry, stop, recorder crash, supervisor loss, camera disconnect.
SIMULATED data: software integration only, never camera acceptance. The tests run in file order and share one lab (they build on each other)."""
import hashlib
import http.client
import json
import os
import random
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

CAP = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.ros
if not shutil.which("ros2"):
    pytest.skip("ROS 2 not sourced", allow_module_level=True)

SID = {}            # name -> session id, filled by the tests in order


# ------------------------------------------------------------------------------------------------ helpers
def wait_for(fn, timeout, step=0.25):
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


def pid_alive(pid):
    try:
        os.kill(pid, 0)
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except (OSError, IndexError):
        return False


def free_port():
    for _ in range(100):
        p = random.randint(18900, 19900)
        s = socket.socket()
        try:
            s.bind(("127.0.0.1", p))
            return p
        except OSError:
            pass
        finally:
            s.close()
    raise RuntimeError("no free port")


def snap_stat(d: Path) -> dict:
    return {p.relative_to(d).as_posix(): (p.stat().st_size, p.stat().st_mtime_ns) for p in sorted(d.rglob("*")) if p.is_file()}


def snap_hash(d: Path) -> str:
    h = hashlib.sha256()
    for p in sorted(d.rglob("*")):
        h.update(p.relative_to(d).as_posix().encode())
        if p.is_file():
            with open(p, "rb") as f:
                for chunk in iter(lambda: f.read(1 << 20), b""):
                    h.update(chunk)
    return h.hexdigest()


def jread(p: Path):
    try:
        return json.loads(Path(p).read_text())
    except (OSError, ValueError):
        return None


def bag_bytes(sd: Path) -> int:
    return sum(p.stat().st_size for p in (sd / "bag").glob("*.db3")) if (sd / "bag").is_dir() else 0


class Http:
    """One 'browser': its own connection handling, token fetched from the console like the page does."""

    def __init__(self, port):
        self.port, self.token = port, None

    def req(self, method, path, body=None, timeout=20):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=timeout)
        h = {}
        if method == "POST":
            if self.token is None:
                self.token = self.get("/api/console/token")[1]["token"]
            h["X-Monitor-Token"] = self.token
        c.request(method, path, body=(json.dumps(body if body is not None else {}).encode() if method == "POST" else None), headers=h)
        r = c.getresponse()
        data = r.read()
        hdr = dict(r.getheaders())
        c.close()
        if "json" in (hdr.get("Content-Type") or ""):
            return r.status, json.loads(data), hdr
        return r.status, data, hdr

    def get(self, path, **kw):
        s, b, _ = self.req("GET", path, **kw)
        return s, b

    def post(self, path, body=None):
        s, b, _ = self.req("POST", path, body)
        return s, b

    def state(self):
        s, b = self.get("/api/console/state")
        assert s == 200, b
        return b


class Lab:
    def __init__(self, tmp):
        self.tmp = tmp
        self.root = tmp / "sessions"
        self.root.mkdir()
        self.env = dict(os.environ)
        self.env.update(ROS_DOMAIN_ID=str(random.randint(121, 199)), ROS_LOCALHOST_ONLY="1", INSIGHT_CAMERA_API="off", INSIGHT_DATA_ROOT=str(self.root),
                        PYTHONPATH=str(CAP) + ":" + os.environ.get("PYTHONPATH", ""))
        self.env.pop("INSIGHT_CONSOLE_TOKEN", None)
        self.sim = self.console = None
        self.port = free_port()
        self.http = Http(self.port)
        self.history, self.hist_lock = [], threading.Lock()
        self.poll_stop = threading.Event()
        self.poller = None
        self.logs = []

    # -- processes
    def start_sim(self):
        self.sim = subprocess.Popen([sys.executable, "sim/sim_fw215.py", "--small", "--depth-hz", "13"], cwd=CAP, env=self.env, stdout=subprocess.DEVNULL,
                                    stderr=subprocess.DEVNULL, start_new_session=True)

    def stop_sim(self):
        if self.sim and self.sim.poll() is None:
            for sig, wait in ((signal.SIGINT, 15), (signal.SIGTERM, 10)):
                try:
                    os.killpg(self.sim.pid, sig)
                except OSError:
                    break
                try:
                    self.sim.wait(wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
            else:
                os.killpg(self.sim.pid, signal.SIGKILL)

    def start_console(self):
        lf = open(self.tmp / f"console{len(self.logs)}.log", "wb")
        self.logs.append(lf.name)
        self.console = subprocess.Popen([sys.executable, "-m", "insight_capture", "console", "--port", str(self.port)], cwd=CAP, env=self.env,
                                        stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
        ok = wait_for(lambda: self.console.poll() is None and self.http.get("/api/health")[1].get("product") == "insight-console", 60, 0.3)
        assert ok, "console did not come up:\n" + Path(lf.name).read_text()
        return self.console

    def stop_console(self, sig=signal.SIGTERM):
        if self.console and self.console.poll() is None:
            self.console.send_signal(sig)
            try:
                self.console.wait(20)
            except subprocess.TimeoutExpired:
                self.console.kill()
                raise AssertionError("console did not exit on SIGTERM")

    # -- state history (what a browser polling at 4 Hz would have seen)
    def start_poller(self):
        def run():
            while not self.poll_stop.wait(0.2):
                try:
                    s = Http(self.port).get("/api/console/state", timeout=3)[1]
                except Exception:
                    continue
                sess = s.get("session") or {}
                with self.hist_lock:
                    self.history.append((time.time(), s["state"], sess.get("id"), sess.get("state")))
        self.poller = threading.Thread(target=run, daemon=True)
        self.poller.start()

    def seen(self, sid=None, since=0.0):
        with self.hist_lock:
            rows = [r for r in self.history if r[0] >= since and (sid is None or r[2] == sid or r[1] == "PREFLIGHT")]
        out = []
        for r in rows:
            if not out or out[-1] != r[1]:
                out.append(r[1])
        return out

    # -- convenience
    def state(self):
        return self.http.state()

    def sdir(self, sid):
        return self.root / sid

    def wait_state(self, want, timeout, sid=None):
        def f():
            s = self.state()
            return s if s["state"] in (want if isinstance(want, tuple) else (want,)) and (sid is None or (s["session"] or {}).get("id") == sid) else None
        return wait_for(f, timeout, 0.3)

    def jobs(self):
        return self.http.get("/api/console/jobs")[1]["jobs"]

    def wait_job(self, jid, timeout=120):
        def f():
            j = self.http.get(f"/api/console/jobs/{jid}")[1]
            return j if j["status"] != "running" else None
        j = wait_for(f, timeout, 0.4)
        assert j, f"job {jid} did not finish"
        return j

    def wait_idle(self, timeout=90):
        """no running job and the auto-quality markers consumed (the watcher launches the inspect within ~1 s of a terminal state)."""
        def f():
            s = self.state()
            auto = list((self.root / ".console" / "auto").glob("*"))
            return s["job"] is None and not auto and s["state"] not in ("RECORDING", "FINALIZING", "PREFLIGHT")
        assert wait_for(f, timeout, 0.4), f"console not idle: {json.dumps(self.state()['job'])} auto={list((self.root / '.console' / 'auto').glob('*'))}"

    def start_record(self, name, dur):
        s, j = self.http.post("/api/console/record", {"name": name, "duration_s": dur})
        assert s == 200 and j["ok"] and j["job"]["kind"] == "record", (s, j)
        rec = self.wait_state("RECORDING", 90)
        assert rec, "never reached RECORDING: " + json.dumps(self.state()["state_detail"]) + " " + json.dumps(self.jobs()[0])
        sid = rec["session"]["id"]
        assert sid.endswith("_" + name)
        return sid, j["job"]

    def session_json(self, sid):
        return jread(self.sdir(sid) / "session.json") or {}

    def log_msgs(self):
        return self.http.get("/api/console/log?after=0&limit=1000")[1]["events"]

    def cleanup(self):
        self.poll_stop.set()
        for sig, w in ((signal.SIGINT, 15), (signal.SIGTERM, 10)):               # supervisors / recorders / delivery of THIS root only
            pids = self._mine()
            if not pids:
                break
            for p in pids:
                try:
                    os.kill(p, sig)
                except OSError:
                    pass
            wait_for(lambda: not any(pid_alive(p) for p in self._mine()), w, 0.3)
        self.stop_console()
        self.stop_sim()
        subprocess.run(["ros2", "daemon", "stop"], env=self.env, capture_output=True, timeout=30)

    def _mine(self):
        out = []
        for d in Path("/proc").iterdir():
            if d.name.isdigit():
                try:
                    cl = (d / "cmdline").read_bytes().replace(b"\0", b" ").decode()
                except OSError:
                    continue
                if str(self.root) in cl and ("_supervise" in cl or "ros2 bag record" in cl or "bag record" in cl or "_deliver" in cl):
                    out.append(int(d.name))
        return out


@pytest.fixture(scope="module")
def lab(tmp_path_factory):
    L = Lab(tmp_path_factory.mktemp("e2e"))
    subprocess.run(["ros2", "daemon", "start"], env=L.env, capture_output=True, timeout=30)
    try:
        L.start_sim()
        L.start_console()
        L.start_poller()
        yield L
    finally:
        L.cleanup()


def check_sha(sd: Path):
    p = subprocess.run(["sha256sum", "-c", "SHA256SUMS"], cwd=sd, capture_output=True, text=True)
    assert p.returncode == 0, p.stdout + p.stderr


def assert_state_matches_files(lab, sid):
    """The console verdict must be exactly what delivery.json / quality_report.json / manifest say (never COMPLETE blindly)."""
    sd = lab.sdir(sid)
    d, q, man = jread(sd / "delivery.json"), jread(sd / "quality_report.json"), jread(sd / "manifest.json")
    s = lab.state()["session"]
    assert s["id"] == sid and man["status"] == "complete"
    assert d and d["status"] in ("complete", "failed"), d
    if d["status"] == "complete" and q["status"] in ("pass", "warn"):
        assert s["state"] == "COMPLETE" and s["delivery"] == "complete" and s["quality"] == q["status"] and s["failure_reasons"] == [] and s["sha"] == "ok", s
        assert lab.state()["state"] == "COMPLETE"
    else:
        assert s["state"] == "FAILED" and s["failure_reasons"], s
        assert lab.state()["state"] == "FAILED"
        if q["status"] == "fail":
            assert s["quality"] == "fail" and any("质量检查 FAIL" in r for r in s["failure_reasons"])
        if d["status"] == "failed":
            assert s["delivery"] == "failed"
    return d, q


# ================================================================================================ (a) device state + frames
def test_a_device_state_and_frames(lab):
    def ready():
        s = lab.state()
        c = s["device"]["camera"]
        return s if c["status"] == "connected" and c["discovery"]["core_ok"] == 8 and s["device"]["topics"] and all(t["count"] > 20 for t in s["device"]["topics"] if t["nominal_hz"]) else None
    s = wait_for(ready, 60, 0.5)
    assert s, "camera never connected: " + json.dumps(lab.state()["device"]["camera"])
    cam = s["device"]["camera"]
    assert cam["connected"] is True and cam["discovery"]["found"] and cam["discovery"]["core_total"] == 8 and cam["discovery"]["core_state"] == "ok"
    assert cam["prefix"] == "/camera/camera" and cam["topics_total"] >= 9 and cam["topics_ok"] == cam["topics_total"]
    assert s["state"] == "IDLE" and s["session"] is None and s["device"]["ros"]["domain_id"] == lab.env["ROS_DOMAIN_ID"] and s["device"]["ros"]["localhost_only"] == "1"
    by = {t["role"]: t for t in s["device"]["topics"]}
    depth = wait_for(lambda: (lambda t: t if t["status"] == "slow" else None)({t["role"]: t for t in lab.state()["device"]["topics"]}["depth"]), 30)
    assert depth, by["depth"]
    assert depth["level"] == "warn" and "DEV-DEPTH-RATE" in depth["note"] and "不是相机故障" in depth["note"] and 12.0 <= depth["delivered_hz"] <= 14.6
    assert cam["status"] == "connected"                                           # depth 13.1 Hz is NOT a camera failure
    for role, hz in (("imu", 400), ("rgb", 30), ("stereo_left", 30), ("vio", 100)):
        assert abs(by[role]["delivered_hz"] - hz) / hz < 0.1 and by[role]["level"] == "ok", (role, by[role])
    for role in ("rgb", "stereo_left", "stereo_right", "depth"):
        def frame():
            st, b, h = lab.http.req("GET", f"/api/frame/{role}")
            return (b, h) if st == 200 and b[:2] == b"\xff\xd8" and "X-Preview" not in h else None
        assert wait_for(frame, 20), f"no real {role} frame (placeholder only)"
    assert lab.http.get("/api/health")[1]["product"] == "insight-console"


# ================================================================================================ (b) preflight
def test_b_preflight_warn_is_not_failure(lab):
    s, j = lab.http.post("/api/console/preflight", {})
    assert s == 200 and j["ok"] and j["job"]["kind"] == "preflight"
    assert wait_for(lambda: lab.state()["state"] == "PREFLIGHT", 5, 0.1) or lab.jobs()[0]["status"] != "running"
    fin = lab.wait_job(j["job"]["id"], 120)
    assert fin["status"] in ("ok", "warn") and fin["rc"] in (0, 1), fin["output_tail"]
    assert fin["result"]["counts"]["FAIL"] == 0 and fin["result"]["checks"]
    st = lab.state()
    lp = st["last_preflight"]
    assert lp and lp["result"] in ("PASS", "WARN") and lp["exit_code"] in (0, 1) and lp["job_id"] == fin["id"] and lp["counts"]["FAIL"] == 0
    assert st["state"] == "IDLE", "a WARN preflight must not leave the console in a failed state"
    assert wait_for(lambda: any(e["src"] == "job" and "预检" in e["msg"] for e in lab.log_msgs()), 10), [e["msg"] for e in lab.log_msgs()]


# ================================================================================================ (c) record
def test_c_record_start_and_busy(lab):
    t0 = time.time()
    lab.T_REC = t0
    s, j = lab.http.post("/api/console/record", {"name": "e2e1", "duration_s": 45})
    assert s == 200 and j["ok"] and j["job"]["kind"] == "record"
    assert wait_for(lambda: lab.state()["state"] == "PREFLIGHT", 8, 0.1), "PREFLIGHT never observed"
    s2, e2 = lab.http.post("/api/console/record", {"name": "e2e1b", "duration_s": 30})
    assert s2 == 409 and e2["code"] in ("busy", "already_recording"), e2
    assert lab.http.post("/api/console/preflight", {})[0] == 409
    rec = lab.wait_state("RECORDING", 90)
    assert rec, lab.state()["state_detail"]
    sid = rec["session"]["id"]
    SID["rec1"] = sid
    assert "PREFLIGHT" in lab.seen(since=t0) and lab.seen(since=t0).index("PREFLIGHT") < lab.seen(since=t0).index("RECORDING")
    s3, e3 = lab.http.post("/api/console/record", {"name": "e2e1c", "duration_s": 30})
    assert s3 == 409 and e3["code"] in ("busy", "already_recording"), e3
    assert lab.http.post("/api/console/preflight", {})[1]["code"] in ("recording_in_progress", "busy")
    assert lab.http.post("/api/console/inspect", {"session": sid})[0] == 409
    r1 = wait_for(lambda: (lambda r: r if r and r["bag_bytes"] > 0 and r["write_bytes_per_s"] else None)(lab.state()["recording"]), 20)
    assert r1, lab.state()["recording"]
    time.sleep(3)
    r2 = lab.state()["recording"]
    assert r2["status"] == "recording" and r2["heartbeat_ok"] is True and r2["supervisor_alive"] and r2["recorder_alive"] and r2["session_id"] == sid
    assert r2["bag_bytes"] > r1["bag_bytes"] and r2["write_bytes_per_s"] > 100_000 and r2["elapsed_s"] > r1["elapsed_s"] and r2["duration_target_s"] == 45
    assert r2["free_gb"] > 0
    st = lab.session_json(sid)
    assert st["status"] == "recording" and st["supervisor_pid"] and st["child_pid"]
    assert lab.state()["session"]["state"] == "RECORDING" and lab.state()["state"] == "RECORDING"
    cmd = [e for e in lab.log_msgs() if e["src"] in ("job", "recorder", "session")]
    assert any("录制开始" in e["msg"] or "Recorder 已启动" in e["msg"] for e in cmd)


# ================================================================================================ (d) browser refresh + console restart during recording
def test_d_refresh_and_console_restart_keep_recording(lab):
    sid = SID["rec1"]
    sd = lab.sdir(sid)
    before = lab.state()
    st0 = lab.session_json(sid)
    # 'refresh the browser' = a brand new client (no cookies / JS state) sees the same thing
    fresh = Http(lab.port).state()
    assert fresh["state"] == "RECORDING" and fresh["session"]["id"] == sid and fresh["recording"]["session_id"] == sid
    assert Http(lab.port).get("/api/console/sessions")[1]["sessions"][0]["id"] == sid
    tok = lab.http.token
    # growth sampler runs across the restart
    samples, stop = [], threading.Event()

    def sample():
        while not stop.wait(0.25):
            try:
                samples.append((time.time(), bag_bytes(sd)))
            except OSError:
                pass
    th = threading.Thread(target=sample, daemon=True)
    th.start()
    try:
        time.sleep(1.0)
        t_kill = time.time()
        lab.stop_console(signal.SIGTERM)
        assert lab.console.returncode == 0
        assert lab.session_json(sid)["supervisor_pid"] == st0["supervisor_pid"] and pid_alive(st0["supervisor_pid"]) and pid_alive(st0["child_pid"])
        lab.start_console()
        t_up = time.time()
        s = lab.wait_state("RECORDING", 30, sid)
        assert s, lab.state()
        assert s["session"]["state"] == "RECORDING" and s["recording"]["supervisor_alive"] and s["recording"]["heartbeat_ok"]
        b1 = s["recording"]["bag_bytes"]
        time.sleep(3)
        s2 = lab.state()
        assert s2["state"] == "RECORDING" and s2["recording"]["bag_bytes"] > b1 and s2["recording"]["write_bytes_per_s"]
        # token survives the restart: the open page can keep POSTing
        assert lab.http.token == tok and Http(lab.port).get("/api/console/token")[1]["token"] == tok
        assert lab.http.post("/api/console/ack", {})[0] == 200
    finally:
        stop.set()
        th.join(5)
    st1 = lab.session_json(sid)
    assert st1["supervisor_pid"] == st0["supervisor_pid"] and st1["child_pid"] == st0["child_pid"] and st1["status"] == "recording"
    assert [e["t"] for e in st1["events"] if "started" in e["msg"]] == [e["t"] for e in st0["events"] if "started" in e["msg"]]       # recorder was not restarted
    # no gap in bag growth across the console outage
    grow = [t for (t, b), (_, b0) in zip(samples[1:], samples) if b > b0]
    gaps = [b - a for a, b in zip(grow, grow[1:])]
    assert grow and max(gaps) < 5.0, f"bag growth gap {max(gaps):.1f}s (console down {t_up - t_kill:.1f}s)"
    assert samples[-1][1] > samples[0][1]
    msgs = [e["msg"] for e in lab.log_msgs()]
    assert any("控制台退出" in m for m in msgs) and any(f"当前会话 {sid}: RECORDING" in m and "接管" in m for m in msgs), msgs[-15:]


# ================================================================================================ (e) finish by duration -> delivery -> auto inspect
def test_e_finish_delivery_and_auto_quality_inspect_is_read_only(lab):
    sid = SID["rec1"]
    sd = lab.sdir(sid)
    t_end0 = time.time()
    # the recording ends by itself (45 s); catch delivery.json the moment it is complete and freeze the session dir
    ok = wait_for(lambda: (jread(sd / "delivery.json") or {}).get("status") in ("complete", "failed"), 120, 0.03)
    assert ok, "delivery never finished: " + json.dumps(lab.state()["session"])
    t_snap = time.time()
    stat0 = snap_stat(sd)
    hash0 = snap_hash(sd)
    assert "FINALIZING" in lab.seen(sid), lab.seen(sid)
    d, q = assert_state_matches_files(lab, sid)
    assert d["status"] == "complete" and d["verify_ok"] is True, d             # sha ok
    check_sha(sd)
    assert jread(sd / "session.json")["status"] == "complete" and jread(sd / "session.json")["stop_reason"] == "duration_reached"
    detail = lab.http.get(f"/api/console/session/{sid}")[1]
    sha = next(c for c in detail["panel"]["checks"] if c["id"] == "sha256")
    assert sha["level"] == "PASS" and detail["summary"]["sha"] == "ok"
    seq = lab.seen(sid)
    assert seq.index("RECORDING") < seq.index("FINALIZING") < len(seq) - 1 and seq[-1] in ("COMPLETE", "FAILED"), seq
    # auto quality inspection: a job for THIS session appears and finishes; its output is outside the session dir
    def insp():
        for j in lab.jobs():
            if j["kind"] == "inspect" and j["session"] == sid and j["status"] != "running":
                return j
    j = wait_for(insp, 90, 0.5)
    assert j, f"no auto inspect job: {[ (x['kind'], x['status']) for x in lab.jobs()]}"
    assert j["status"] in ("ok", "warn", "fail") and j["rc"] in (0, 1, 2), j["output_tail"]
    assert j["started"] and j["result"]["checks"]
    out = lab.root / ".console" / "inspect" / f"{sid}.json"
    assert wait_for(out.exists, 10) and jread(out)["job_id"] == j["id"] and jread(out)["result"] in ("PASS", "WARN", "FAIL")
    assert (lab.root / ".console" / "inspect" / sid / "diagnostics.json").exists() or (lab.root / ".console" / "inspect" / sid).is_dir()
    assert not list((lab.root / ".console" / "auto").glob("*"))
    assert any(e["src"] == "quality" and "自动质量检测已启动" in e["msg"] for e in lab.log_msgs())
    assert snap_stat(sd) == stat0, "auto inspect touched the delivered session dir (size/mtime)"
    assert snap_hash(sd) == hash0, "auto inspect changed session content"
    check_sha(sd)
    # exactly one auto inspect
    assert len([x for x in lab.jobs() if x["kind"] == "inspect" and x["session"] == sid]) == 1
    # manual verify
    s, v = lab.http.post("/api/console/verify", {"session": sid})
    assert s == 200
    fin = lab.wait_job(v["job"]["id"], 120)
    assert fin["status"] == "ok" and fin["rc"] == 0 and fin["result"]["sha256"]["ok"] and not fin["result"]["sha256"]["mismatch"]
    assert lab.state()["session"]["sha"] == "ok"
    assert snap_stat(sd) == stat0 and snap_hash(sd) == hash0
    assert (lab.root / ".console" / "verify" / f"{sid}.json").exists()


# ================================================================================================ (f) manual delivery retry
def test_f_manual_deliver_retry(lab):
    sid = SID["rec1"]
    sd = lab.sdir(sid)
    lab.wait_idle()
    q0 = jread(sd / "quality_report.json")["status"]
    s, j = lab.http.post("/api/console/deliver", {"session": sid})
    assert s == 200 and j["job"]["kind"] == "deliver"
    fin = lab.wait_job(j["job"]["id"], 180)
    d = jread(sd / "delivery.json")
    assert d["status"] == "complete" and d["verify_ok"] is True and d.get("manual") is True, (d, fin["output_tail"])
    assert fin["status"] == ("ok" if q0 != "fail" else "warn") and fin["rc"] == (0 if q0 != "fail" else 1)
    check_sha(sd)
    assert_state_matches_files(lab, sid)
    # a failed-delivery session is retryable from the UI: simulate by marking delivery failed (console-visible), then retry
    # (not done on the real dir: asserted in test_console_api with fabricated sessions)
    lab.wait_idle()


# ================================================================================================ (g) stop mid-way
def test_g_stop_midway_user_stop_then_delivery(lab):
    sid, _ = lab.start_record("e2e2", 60)
    SID["rec2"] = sid
    sd = lab.sdir(sid)
    assert wait_for(lambda: bag_bytes(sd) > 3_000_000, 20)
    time.sleep(4)
    s, j = lab.http.post("/api/console/stop", {})
    assert s == 200 and j["job"]["kind"] == "stop"
    fin = lab.wait_job(j["job"]["id"], 150)
    assert fin["status"] == "ok" and fin["rc"] == 0, fin["output_tail"]
    st = lab.session_json(sid)
    assert st["status"] == "complete" and st["stop_reason"] == "user_stop" and st["elapsed_s"] < 55
    assert wait_for(lambda: (jread(sd / "delivery.json") or {}).get("status") in ("complete", "failed"), 120, 0.2), "delivery did not follow the stop"
    d, q = assert_state_matches_files(lab, sid)
    assert d["status"] == "complete"
    check_sha(sd)
    assert lab.state()["session"]["stop_reason"] == "user_stop"
    assert lab.http.post("/api/console/stop", {})[1]["code"] == "not_recording"
    lab.wait_idle()


# ================================================================================================ (h) recorder crash
def test_h_recorder_crash_is_failed_not_delivered_and_repairable(lab):
    sid, _ = lab.start_record("e2e3", 120)
    SID["crash"] = sid
    sd = lab.sdir(sid)
    st = lab.session_json(sid)
    assert wait_for(lambda: bag_bytes(sd) > 2_000_000 and lab.session_json(sid).get("phase") == "running", 30)
    child = lab.session_json(sid)["child_pid"]
    assert child and pid_alive(child) and "ros2" in Path(f"/proc/{child}/cmdline").read_text().replace("\0", " ")
    t_kill = time.time()
    os.kill(child, signal.SIGKILL)
    s = lab.wait_state("FAILED", 30, sid)
    assert s, lab.state()
    t_seen = time.time() - t_kill
    assert t_seen < 15, t_seen
    ss = s["session"]
    assert ss["record_status"] == "stopped_abnormal" and ss["stop_reason"] == "recorder_exited_rc-9" and ss["state"] == "FAILED"
    txt = " ".join(ss["failure_reasons"])
    assert "rc -9" in txt and "SIGKILL" in txt, ss["failure_reasons"]
    assert s["state_detail"] and "rc -9" in s["state_detail"] and s["recording"] is None
    stj = lab.session_json(sid)
    assert stj["status"] == "stopped_abnormal" and stj["stop_reason"] == "recorder_exited_rc-9" and stj["child_rc"] == -9
    assert list((sd / "bag").glob("*.db3")), "db3 must be preserved"
    assert ss["actions"]["repair"] is True and ss["actions"]["deliver"] is False and ss["delivery"] in ("none",)
    # never delivered automatically, never promoted to complete
    time.sleep(6)
    assert not (sd / "delivery.json").exists() and not (sd / "SHA256SUMS").exists() and not (sd / "quality_report.json").exists()
    assert lab.state()["state"] == "FAILED" and lab.state()["session"]["state"] == "FAILED"
    assert jread(sd / "manifest.json")["status"] == "stopped_abnormal"
    det = lab.http.get(f"/api/console/session/{sid}")[1]
    assert det["recovery"]["repair_available"] is True and det["recovery"]["repair_confirm_phrase"] == f"REPAIR {sid}" and det["recovery"]["preserved_db3"]
    assert any(e["level"] == "ERROR" and "rc -9" in e["msg"] for e in lab.log_msgs() if e["src"] == "session"), [e["msg"] for e in lab.log_msgs()][-10:]
    # repair needs the exact phrase and was not executed
    s409 = lab.http.post("/api/console/repair", {"session": sid})
    assert s409[0] == 409 and s409[1]["code"] == "needs_confirm"
    assert lab.http.post("/api/console/deliver", {"session": sid})[1]["code"] == "needs_confirm"
    lab.wait_idle()                                    # the auto inspect of the failed session (read-only) finishes
    assert not (sd / "delivery.json").exists()


# ================================================================================================ (i) supervisor lost
def test_i_supervisor_lost(lab):
    sid, _ = lab.start_record("e2e4", 120)
    SID["lost"] = sid
    sd = lab.sdir(sid)
    assert wait_for(lambda: bag_bytes(sd) > 2_000_000 and lab.session_json(sid).get("phase") == "running", 30)
    st = lab.session_json(sid)
    sup, child = st["supervisor_pid"], st["child_pid"]
    try:
        t_kill = time.time()
        os.kill(sup, signal.SIGKILL)
        s = lab.wait_state("FAILED", 20, sid)
        assert s, lab.state()
        assert time.time() - t_kill < 15
        ss = s["session"]
        assert ss["record_status"] == "interrupted" and "Supervisor 失联" in " ".join(ss["failure_reasons"]), ss
        assert "Supervisor 失联" in s["state_detail"] and s["recording"] is None
        assert ss["state"] == "FAILED" and ss["actions"]["repair"] is True
        assert wait_for(lambda: any(e["level"] == "ERROR" and "Supervisor 失联" in e["msg"] for e in lab.log_msgs()), 10)
        assert list((sd / "bag").glob("*.db3"))
        assert not (sd / "delivery.json").exists()
    finally:
        # the recorder is told (PDEATHSIG) to stop cleanly; make sure it really is gone
        if not wait_for(lambda: not pid_alive(child), 15):
            os.kill(child, signal.SIGINT)
            assert wait_for(lambda: not pid_alive(child), 30), "orphan recorder would not stop"
    time.sleep(2)
    assert lab.state()["state"] == "FAILED" and lab.state()["session"]["id"] == sid
    assert not (sd / "delivery.json").exists()
    assert lab.session_json(sid)["status"] == "recording"                    # nobody finalized it: the console reports that honestly
    lab.wait_idle()


# ================================================================================================ (k) manual repair of the crashed session (explicit write action)
def test_k_manual_repair_of_crashed_session(lab):
    sid = SID["crash"]
    sd = lab.sdir(sid)
    assert not (sd / "bag" / "metadata.yaml").exists()
    dbs = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (sd / "bag").glob("*.db3")}
    s, j = lab.http.post("/api/console/repair", {"session": sid, "confirm": f"REPAIR {sid}"})
    assert s == 200 and j["job"]["kind"] == "repair"
    fin = lab.wait_job(j["job"]["id"], 240)
    assert fin["status"] in ("ok", "warn", "fail"), fin["output_tail"]
    assert {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (sd / "bag").glob("*.db3")} == dbs, "repair must never modify DB3"
    assert (sd / "bag" / "metadata.yaml").exists()
    assert not (sd / "delivery.json").exists()
    assert lab.state()["session"] is not None


# ================================================================================================ (j) camera disconnect
def test_j_camera_disconnect_backend_stays_up(lab):
    lab.wait_idle()
    assert lab.state()["device"]["camera"]["status"] == "connected"
    lab.stop_sim()
    assert lab.sim.poll() is not None

    def gone():
        s = lab.state()
        c = s["device"]["camera"]
        return s if c["status"] in ("disconnected", "degraded") else None
    s = wait_for(gone, 60, 0.5)
    assert s, json.dumps(lab.state()["device"]["camera"])
    cam = s["device"]["camera"]
    assert cam["connected"] == (cam["status"] == "degraded")

    def stale():
        t = lab.state()["device"]["topics"]
        return all(x["level"] == "fail" or x["status"] in ("stale", "no_data") for x in t if x["role"] != "tf_static")
    assert wait_for(stale, 60, 0.5), [(x["role"], x["status"]) for x in lab.state()["device"]["topics"]]
    st = lab.state()
    assert st["device"]["camera"]["status"] in ("disconnected", "degraded")
    assert st["device"]["camera"]["discovery"]["core_ok"] < st["device"]["camera"]["discovery"]["core_total"] or not st["device"]["camera"]["discovery"]["found"]
    # backend OK != camera OK: the console keeps answering everything
    assert lab.http.get("/api/health")[1]["ok"] is True and lab.http.get("/api/console/sessions")[0] == 200
    assert lab.http.get("/")[0] == 200 and lab.state()["state"] in ("IDLE", "FAILED", "COMPLETE")
    assert lab.http.post("/api/console/ack", {})[0] == 200
    def cam_log():
        ls = [e for e in lab.log_msgs() if e["src"] == "device" and "相机状态:" in e["msg"]]
        return ls if ls and re.search(r"相机状态: (disconnected|degraded)", ls[-1]["msg"]) else None
    cam_lines = wait_for(cam_log, 15, 0.5)                               # the watcher logs on its 1 Hz tick
    assert cam_lines, [e["msg"] for e in lab.log_msgs() if e["src"] == "device"][-6:]
    assert cam_lines[-1]["level"] in ("ERROR", "WARN")
    # starting a recording without a camera is refused with a visible reason, not a crash
    s2, j2 = lab.http.post("/api/console/record", {"name": "nocam", "duration_s": 10})
    assert s2 == 200
    fin = lab.wait_job(j2["job"]["id"], 120)
    assert fin["status"] in ("fail",) and fin["rc"] != 0
    assert wait_for(lambda: lab.state()["state"] == "FAILED" and "录制未能启动" in lab.state()["state_detail"], 10)
    assert lab.http.post("/api/console/ack", {})[0] == 200
    assert wait_for(lambda: "录制未能启动" not in lab.state()["state_detail"], 10)
    assert not list(lab.root.glob("*_nocam"))
