"""Web console backend, no ROS: HTTP layer (in-process server + MockNode and one real `console --mock` subprocess), state machine on
fabricated session directories, jobs / events / watcher units. Nothing here touches ~/insight_data (tmp roots only)."""
import hashlib
import http.client
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from console_helpers import iso, make_session
from insight_capture.console import events as ev_mod
from insight_capture.console import jobs as jobs_mod
from insight_capture.console.events import EventLog, Watcher
from insight_capture.console.jobs import DEFAULT_EXPECT, JobError, JobStore, cli_argv, map_status
from insight_capture.console.mock_node import MockNode
from insight_capture.console.server import make_console_server
from insight_capture.console.service import ConsoleService
from insight_capture.console.sessions import Roots

CAP = Path(__file__).resolve().parents[1]
TOKEN = "tok0123456789abcdef"
SIGABRT_KW = dict(status="stopped_abnormal", stop_reason="recorder_exited_rc-6", metadata=False, sums=False, quality=None,
                  topics=[{"role": "rgb", "name": "/c/rgb", "type": "t", "required": True, "count": 0},
                          {"role": "imu", "name": "/c/imu", "type": "t", "required": True, "count": 10}])


# ------------------------------------------------------------------------------------------------ helpers
def tree_hash(d: Path) -> str:
    h = hashlib.sha256()
    for p in sorted(d.rglob("*")):
        h.update(p.relative_to(d).as_posix().encode())
        if p.is_file():
            h.update(p.read_bytes())
    return h.hexdigest()


def wait_for(fn, timeout=10.0, step=0.05):
    end = time.time() + timeout
    while time.time() < end:
        v = fn()
        if v:
            return v
        time.sleep(step)
    return None


def call(port, method, path, body=None, headers=None, token=TOKEN, raw=None):
    """-> (status, parsed json | text | bytes). http.client ignores the proxy env of this shell."""
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=20)
    h = dict(headers or {})
    if token and method == "POST":
        h.setdefault("X-Monitor-Token", token)
    data = raw if raw is not None else (json.dumps(body).encode() if body is not None else (b"{}" if method == "POST" else None))
    conn.request(method, path, body=data, headers=h)
    r = conn.getresponse()
    b = r.read()
    conn.close()
    ct = r.getheader("Content-Type") or ""
    if "json" in ct:
        return r.status, json.loads(b)
    if ct.startswith("text/"):
        return r.status, b.decode()
    return r.status, b


class Console:
    """The real HTTP server + ConsoleService in this process on an ephemeral port (watcher thread NOT started)."""

    def __init__(self, root: Path, history=()):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.node = MockNode()
        self.svc = ConsoleService(self.node, Roots(self.root, [Path(h) for h in history]))
        self.srv = make_console_server(self.node, self.svc, "127.0.0.1", 0)
        self.port = self.srv.server_port
        self.thread = threading.Thread(target=self.srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        self.thread.start()

    def stop(self):
        self.srv.shutdown()
        self.srv.server_close()
        self.thread.join(5)

    def get(self, path, **kw):
        return call(self.port, "GET", path, **kw)

    def post(self, path, body=None, **kw):
        return call(self.port, "POST", path, body, **kw)

    def state(self):
        s, j = self.get("/api/console/state")
        assert s == 200, j
        return j


@pytest.fixture(autouse=True)
def _env(monkeypatch):
    monkeypatch.setenv("INSIGHT_CAMERA_API", "off")
    monkeypatch.setenv("INSIGHT_CONSOLE_TOKEN", TOKEN)


@pytest.fixture
def con(tmp_path):
    c = Console(tmp_path / "root")
    yield c
    c.stop()


@pytest.fixture
def sleepers():
    procs = []

    def spawn(*tag):
        p = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(300)", *map(str, tag)], stdin=subprocess.DEVNULL,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        procs.append(p)
        return p
    yield spawn
    for p in procs:
        if p.poll() is None:
            p.kill()
        p.wait(5)


@pytest.fixture
def fake_wrapper(monkeypatch, sleepers):
    """JobStore.launch spawns `python -m insight_capture.console.jobs <job.json>`: replace it by a sleeper whose cmdline carries the job path
    (the job therefore stays `running` and nothing real is executed)."""
    real = subprocess.Popen
    spawned = []

    def popen(cmd, *a, **kw):
        if isinstance(cmd, list) and len(cmd) >= 4 and cmd[2] == "insight_capture.console.jobs":
            p = sleepers(cmd[3])
            spawned.append(p)
            return p
        return real(cmd, *a, **kw)
    monkeypatch.setattr(jobs_mod.subprocess, "Popen", popen)
    return spawned


def job_file(root: Path, jid: str) -> dict:
    return json.loads((root / ".console" / "jobs" / f"{jid}.json").read_text())


# ================================================================================================ HTTP basics
def test_health_and_product(con):
    s, j = con.get("/api/health")
    assert s == 200 and j["ok"] is True and j["product"] == "insight-console" and j["mock"] is True and j["root"] == str(con.root)


def test_index_has_token_meta_and_title(con):
    s, html = con.get("/")
    assert s == 200 and "视觉建图控制台" in html
    assert re.search(r'<meta name="monitor-token" content="%s">' % TOKEN, html) and "__TOKEN__" not in html


@pytest.mark.parametrize("path,ctype", [("/app.js", "javascript"), ("/app.css", "text/css")])
def test_static_files(con, path, ctype):
    conn = http.client.HTTPConnection("127.0.0.1", con.port, timeout=10)
    conn.request("GET", path)
    r = conn.getresponse()
    body = r.read()
    assert r.status == 200 and ctype in r.getheader("Content-Type") and len(body) > 20


def test_unknown_get_is_404_json(con):
    s, j = con.get("/api/console/nope")
    assert s == 404


def test_mock_frames_are_jpeg_and_device_block(con):
    for role in ("rgb", "stereo_left", "stereo_right", "depth"):
        s, b = con.get(f"/api/frame/{role}")
        assert s == 200 and b[:2] == b"\xff\xd8", role
    d = con.state()["device"]
    assert d["camera"]["status"] == "connected" and d["camera"]["discovery"]["core_ok"] == d["camera"]["discovery"]["core_total"] > 0
    assert d["camera"]["discovery"]["core_state"] == "ok" and d["camera"]["discovery"]["found"] is True
    depth = next(t for t in d["topics"] if t["role"] == "depth")
    assert depth["level"] == "warn" and "13.1" in depth["note"]


def test_host_header_check(con):
    for path in ("/api/health", "/", "/api/console/state"):
        s, j = con.get(path, headers={"Host": "evil.example.com"})
        assert s == 403, path
    s, j = con.post("/api/console/ack", headers={"Host": "evil.example.com:80"})
    assert s == 403
    assert con.get("/api/health", headers={"Host": "localhost:1"})[0] == 200


def test_post_requires_token_and_loopback_origin(con):
    s, j = con.post("/api/console/ack", token=None)
    assert s == 403 and j["code"] == "forbidden"
    s, j = con.post("/api/console/ack", token="wrong")
    assert s == 403 and j["code"] == "forbidden"
    s, j = con.post("/api/console/ack", headers={"Origin": "http://evil.example.com"})
    assert s == 403 and j["code"] == "forbidden"
    s, j = con.post("/api/console/ack", headers={"Origin": "null"})
    assert s == 403
    assert con.post("/api/console/ack", headers={"Origin": f"http://127.0.0.1:{con.port}"})[0] == 200
    assert con.post("/api/console/ack", headers={"Origin": f"http://localhost:{con.port}"})[0] == 200


def test_body_limit_and_bad_json(con):
    s, j = con.post("/api/console/ack", raw=b"{" + b" " * 70000 + b"}")
    assert s == 413 and j["code"] == "bad_request"
    s, j = con.post("/api/console/ack", raw=b"{not json")
    assert s == 400 and j["code"] == "bad_request"
    s, j = con.post("/api/console/ack", raw=b"[1,2]")
    assert s == 400
    assert con.post("/api/console/ack", raw=b"")[0] == 200            # empty body == {}


def test_unknown_post_route_404(con):
    assert con.post("/api/console/definitely_not")[0] == 404


def test_bad_query_numbers_are_400_not_500(con):
    make_session(con.root, delivery="complete")
    sid = "20261127_100000_t"
    assert con.get(f"/api/console/session/{sid}/log?name=recorder&tail=abc")[0] == 400
    assert con.get("/api/console/log?after=abc")[0] == 400
    assert con.get("/api/console/log?limit=abc")[0] == 400


# ================================================================================================ state machine on fabricated sessions
def test_state_idle_on_empty_root(con):
    st = con.state()
    assert st["state"] == "IDLE" and st["session"] is None and st["recording"] is None and st["job"] is None
    assert st["settings"] == {"auto_quality": True} and st["root"] == str(con.root)
    assert st["defaults"]["advanced"]["expect"] == DEFAULT_EXPECT
    assert con.get("/api/console/sessions")[1] == {"sessions": []}


def test_state_complete_delivered(con):
    make_session(con.root, delivery="complete")
    st = con.state()
    assert st["state"] == "COMPLETE" and st["session"]["delivery"] == "complete" and st["session"]["sha"] == "ok" and st["session"]["failure_reasons"] == []


def test_state_failed_sigabrt_with_chinese_reason_and_repair(con):
    d = make_session(con.root, **SIGABRT_KW)
    st = con.state()
    assert st["state"] == "FAILED" and st["session"]["state"] == "FAILED"
    txt = " ".join(st["session"]["failure_reasons"])
    assert "SIGABRT" in txt and "metadata.yaml" in txt and "rc -6" in txt and "Recorder" in txt
    assert "SIGABRT" in st["state_detail"]
    assert st["session"]["actions"]["repair"] is True and st["session"]["actions"]["deliver"] is False
    det = con.get(f"/api/console/session/{d.name}")[1]
    ids = [c["id"] for c in det["panel"]["checks"]]
    assert ids == ["sha256", "bag_readable", "topic_completeness", "rates_loss", "time_sync", "stereo_baseline", "calibration"]
    assert all(c["level"] in ("PASS", "WARN", "FAIL", "NA") and "summary" in c and isinstance(c["details"], list) for c in det["panel"]["checks"])
    rec = det["recovery"]
    assert rec["repair_available"] is True and rec["repair_confirm_phrase"] == f"REPAIR {d.name}" and rec["preserved_db3"] == ["bag_0.db3"]
    assert any(f["id"] == "console_reason" for f in det["panel"]["findings"])
    assert "recorder" in det["logs"] and {"summary", "panel", "events", "files", "logs", "inspect", "recovery"} <= set(det)


def test_state_failed_dead_supervisor_interrupted(con):
    make_session(con.root, status="recording", metadata=False, sums=False, quality=None, ended_ago=30)
    st = con.state()
    assert st["state"] == "FAILED" and st["session"]["record_status"] == "interrupted"
    assert "Supervisor 失联" in st["session"]["failure_reasons"][0] and st["recording"] is None


def test_state_recording_with_live_supervisor(con, sleepers):
    d = con.root / "20261127_100000_t"
    p = sleepers("_supervise", d)
    make_session(con.root, status="recording", sup_pid=p.pid, metadata=False, sums=False, quality=None, ended_ago=5)
    st = con.state()
    assert st["state"] == "RECORDING" and st["recording"]["supervisor_alive"] is True and st["recording"]["session_id"] == d.name
    for k in ("heartbeat_ok", "bag_bytes", "write_bytes_per_s", "elapsed_s", "duration_target_s"):
        assert k in st["recording"]
    assert con.get("/api/console/sessions")[1]["sessions"][0]["actions"]["verify"] is False


def test_state_finalizing_fresh_complete_without_delivery_json(con):
    make_session(con.root, sums=False, quality=None, ended_ago=10)
    st = con.state()
    assert st["state"] == "FINALIZING" and st["session"]["delivery"] == "pending"
    assert st["recording"]["status"] == "finalizing" and st["recording"]["supervisor_alive"] is False


def test_state_failed_delivery_failed_retry_available(con):
    d = make_session(con.root, delivery="failed", quality=None)
    st = con.state()
    assert st["state"] == "FAILED" and st["session"]["delivery"] == "failed" and st["session"]["actions"]["deliver"] is True
    assert any("交付失败" in r for r in st["session"]["failure_reasons"])
    panel = con.get(f"/api/console/session/{d.name}")[1]["panel"]
    assert panel["delivery"]["level"] == "FAIL" and "重试" in panel["delivery"]["text"]


def test_state_failed_old_complete_without_delivery_json(con):
    make_session(con.root, sums=False, quality=None, ended_ago=3600)
    st = con.state()
    assert st["state"] == "FAILED" and st["session"]["delivery"] == "missing" and st["session"]["actions"]["deliver"] is True


def test_state_quality_fail_never_complete(con):
    make_session(con.root, delivery="complete", quality="fail")
    st = con.state()
    assert st["state"] == "FAILED" and st["session"]["quality"] == "fail" and any("质量检查 FAIL" in r for r in st["session"]["failure_reasons"])


def test_state_sha_mismatch_from_verify_cache(con):
    d = make_session(con.root, delivery="complete")
    vd = con.root / ".console" / "verify"
    vd.mkdir(parents=True, exist_ok=True)
    (vd / f"{d.name}.json").write_text(json.dumps({"ok": False, "mismatch": ["bag/bag_0.db3"], "missing": [], "at": iso(), "at_ts": time.time() + 60,
                                                   "sums_mtime": (d / "SHA256SUMS").stat().st_mtime}))
    st = con.state()
    assert st["state"] == "FAILED" and st["session"]["sha"] == "failed" and any("SHA256" in r for r in st["session"]["failure_reasons"])
    sha = next(c for c in con.get(f"/api/console/session/{d.name}")[1]["panel"]["checks"] if c["id"] == "sha256")
    assert sha["level"] == "FAIL"


def test_focus_prefers_alive_session_over_newer_failed(con, sleepers):
    old = con.root / "20261127_090000_old"
    p = sleepers("_supervise", old)
    make_session(con.root, "20261127_090000_old", status="recording", sup_pid=p.pid, metadata=False, sums=False, quality=None, ended_ago=5, start=iso(-200))
    make_session(con.root, "20261127_100000_new", status="stopped_abnormal", stop_reason="recorder_exited_rc-6", sums=False, quality=None, start=iso(-10))
    st = con.state()
    assert st["state"] == "RECORDING" and st["session"]["id"] == "20261127_090000_old"
    assert [s["id"] for s in con.get("/api/console/sessions")[1]["sessions"]] == ["20261127_100000_new", "20261127_090000_old"]


# ================================================================================================ traversal / log whitelist
@pytest.mark.parametrize("sid", ["..", "%2e%2e", "..%2f..%2fetc", "%2e%2e%2f%2e%2e%2fetc%2fpasswd", "a%2f..%2fb", "%00", "nonexistent", ".hidden", "x" * 300])
def test_session_path_traversal_is_404(con, sid):
    make_session(con.root, delivery="complete")
    assert con.get(f"/api/console/session/{sid}")[0] == 404
    assert con.get(f"/api/console/session/{sid}/log")[0] == 404
    assert con.get(f"/api/console/session/{sid}/file/manifest.json")[0] == 404


@pytest.mark.parametrize("path", ["/api/console/session/../../etc/passwd", "/api/console/session/../state", "/api/console/session/x/../../../etc/passwd/log",
                                  "/api/console/session/%2e%2e/%2e%2e/log"])
def test_raw_dotdot_paths_never_leak(con, path):
    s, b = con.get(path)
    assert s in (400, 404) and (b"root:" not in b if isinstance(b, bytes) else "root:" not in str(b))


def test_symlinked_session_dir_is_not_served(con, tmp_path):
    outside = tmp_path / "outside"
    make_session(outside, "20261127_100000_t", delivery="complete")
    (con.root / "evil").symlink_to(outside / "20261127_100000_t", target_is_directory=True)
    assert con.get("/api/console/session/evil")[0] == 404
    assert con.get("/api/console/session/evil/log?name=recorder")[0] == 404
    # listing and detail must agree: whatever the list offers must be openable (a listed-but-404 row is a dead link in the UI)
    assert "evil" not in [x["id"] for x in con.get("/api/console/sessions")[1]["sessions"]]
    assert con.state()["session"] is None or con.state()["session"]["id"] != "evil"


def test_log_endpoint_whitelist(con):
    d = make_session(con.root, delivery="complete")
    sid = d.name
    (d / "supervisor.out").write_text("sup line\n")
    s, txt = con.get(f"/api/console/session/{sid}/log?name=recorder&tail=1")
    assert s == 200 and txt == "line2\n"
    assert con.get(f"/api/console/session/{sid}/log")[1].startswith("line1")             # default = recorder
    assert con.get(f"/api/console/session/{sid}/log?name=supervisor")[1] == "sup line\n"
    assert con.get(f"/api/console/session/{sid}/log?name=deliver")[0] == 404               # whitelisted but absent
    for bad in ("session.json", "manifest.json", "../recorder.log", "..%2f..%2fetc%2fpasswd", "bag/bag_0.db3", "SHA256SUMS", "recorder.log"):
        assert con.get(f"/api/console/session/{sid}/log?name={bad}")[0] == 404, bad
    for f in ("session.json", "manifest.json", "delivery.json", "quality_report.json"):
        assert con.get(f"/api/console/session/{sid}/file/{f}")[0] == 200
    assert con.get(f"/api/console/session/{sid}/file/SHA256SUMS")[0] == 404
    assert con.get(f"/api/console/session/{sid}/file/plan.json")[0] == 404


# ================================================================================================ POST validation / confirm / read-only
@pytest.mark.parametrize("body,code", [({"name": "has space"}, "bad_name"), ({"name": "a/b"}, "bad_name"), ({"name": "x" * 41}, "bad_name"),
                                       ({"name": "ok", "duration_s": 4}, "bad_duration"), ({"name": "ok", "duration_s": 20000}, "bad_duration"),
                                       ({"name": "ok", "duration_s": "abc"}, "bad_duration"), ({"name": "ok", "duration_s": "nan"}, "bad_duration"),
                                       ({"name": "ok", "advanced": {"expect": {"gps": 10}}}, "bad_advanced"),
                                       ({"name": "ok", "advanced": {"expect": {"imu": 0}}}, "bad_advanced"),
                                       ({"name": "ok", "advanced": {"expect": {"imu": 99999}}}, "bad_advanced"),
                                       ({"name": "ok", "advanced": {"probe_seconds": 120}}, "bad_advanced")])
def test_record_validation_errors(con, body, code):
    s, j = con.post("/api/console/record", body)
    assert s == 400 and j["code"] == code and j["error"], j
    assert con.get("/api/console/jobs")[1] == {"jobs": []}              # nothing was launched


def test_action_on_unknown_or_traversal_session_is_404(con):
    for sid in ("nope", "../x", "", "..%2f"):
        for ep in ("deliver", "verify", "inspect", "repair", "open"):
            assert con.post(f"/api/console/{ep}", {"session": sid})[0] == 404, (ep, sid)


def test_repair_needs_exact_confirm_and_is_not_executed(con, fake_wrapper):
    d = make_session(con.root, **SIGABRT_KW)
    before = tree_hash(d)
    for body in ({"session": d.name}, {"session": d.name, "confirm": "REPAIR"}, {"session": d.name, "confirm": f"repair {d.name}"},
                 {"session": d.name, "confirm": f"REPAIR {d.name} "}, {"session": d.name, "confirm": True}, {"session": d.name, "confirm": "REPAIR other"}):
        s, j = con.post("/api/console/repair", body)
        assert s == 409 and j["code"] == "needs_confirm" and d.name in j["error"], (body, j)
    time.sleep(0.3)
    assert con.get("/api/console/jobs")[1] == {"jobs": []} and fake_wrapper == []
    assert tree_hash(d) == before and not (d / "bag" / "metadata.yaml").exists()


def test_repair_with_exact_phrase_is_launched_as_whitelisted_job(con, fake_wrapper):
    d = make_session(con.root, **SIGABRT_KW)
    s, j = con.post("/api/console/repair", {"session": d.name, "confirm": f"REPAIR {d.name}"})
    assert s == 200 and j["ok"] and j["job"]["kind"] == "repair" and j["job"]["status"] == "running"
    argv = job_file(con.root, j["job"]["id"])["argv"]
    assert argv[:2] == ["--root", str(con.root)] and argv[2] == "inspect" and "--repair" in argv


def test_deliver_partial_session_needs_confirm_partial(con, fake_wrapper):
    d = make_session(con.root, **SIGABRT_KW)
    s, j = con.post("/api/console/deliver", {"session": d.name})
    assert s == 409 and j["code"] == "needs_confirm" and fake_wrapper == []


def test_read_only_history_root_rejects_writes(tmp_path, fake_wrapper):
    hist = tmp_path / "hist"
    d = make_session(hist, "20261126_100000_old", **SIGABRT_KW)
    ok = make_session(hist, "20261126_110000_ok", delivery="complete")
    c = Console(tmp_path / "root", [hist])
    try:
        before = (tree_hash(d), tree_hash(ok))
        assert c.state()["state"] == "IDLE" and c.state()["history_roots"] == [str(hist)]          # history never drives the live state
        rows = {s["id"]: s for s in c.get("/api/console/sessions")[1]["sessions"]}
        assert rows[d.name]["read_only"] and not rows[d.name]["actions"]["repair"] and not rows[ok.name]["actions"]["deliver"]
        for sid in (d.name, ok.name):
            s, j = c.post("/api/console/deliver", {"session": sid})
            assert s == 409 and j["code"] == "read_only", j
        s, j = c.post("/api/console/repair", {"session": d.name, "confirm": f"REPAIR {d.name}"})
        assert s == 409 and j["code"] == "read_only"
        assert c.get(f"/api/console/session/{d.name}")[1]["recovery"]["repair_available"] is False
        assert (tree_hash(d), tree_hash(ok)) == before and fake_wrapper == []
    finally:
        c.stop()


# ================================================================================================ settings / token / log endpoints
def test_settings_toggle_persists_across_restart(tmp_path):
    root = tmp_path / "root"
    c = Console(root)
    try:
        assert c.state()["settings"]["auto_quality"] is True
        s, j = c.post("/api/console/settings", {"auto_quality": False})
        assert s == 200 and j == {"auto_quality": False}
        assert json.loads((root / ".console" / "settings.json").read_text()) == {"auto_quality": False}
        assert c.post("/api/console/settings", {"auto_quality": "yes"})[0] == 400
        assert c.post("/api/console/settings", {})[1] == {"auto_quality": False}
        assert c.state()["settings"]["auto_quality"] is False
    finally:
        c.stop()
    c2 = Console(root)
    try:
        assert c2.state()["settings"]["auto_quality"] is False
        assert c2.post("/api/console/settings", {"auto_quality": True})[1] == {"auto_quality": True}
    finally:
        c2.stop()
    c3 = Console(root)
    try:
        assert c3.state()["settings"]["auto_quality"] is True
    finally:
        c3.stop()


def test_token_persists_across_restart_and_env_overrides(tmp_path, monkeypatch):
    monkeypatch.delenv("INSIGHT_CONSOLE_TOKEN")
    root = tmp_path / "root"
    c = Console(root)
    try:
        tok = c.get("/api/console/token", token=None)[1]["token"]
        assert re.fullmatch(r"[0-9a-f]{16,64}", tok) and (root / ".console" / "token").read_text().strip() == tok
        assert oct((root / ".console" / "token").stat().st_mode & 0o777) == "0o600"
        assert tok in c.get("/")[1]
        assert c.post("/api/console/ack", token=tok)[0] == 200 and c.post("/api/console/ack", token="x" * 24)[0] == 403
    finally:
        c.stop()
    c2 = Console(root)
    try:
        assert c2.get("/api/console/token")[1]["token"] == tok and c2.post("/api/console/ack", token=tok)[0] == 200
    finally:
        c2.stop()
    monkeypatch.setenv("INSIGHT_CONSOLE_TOKEN", "fixed-env-token")
    c3 = Console(root)
    try:
        assert c3.get("/api/console/token")[1]["token"] == "fixed-env-token" and (root / ".console" / "token").read_text().strip() == tok
    finally:
        c3.stop()


def test_log_endpoints(con):
    for i in range(5):
        con.svc.events.add("WARN" if i % 2 else "INFO", "test", f"消息 {i}", "sid1")
    s, j = con.get("/api/console/log?after=0&limit=100")
    assert s == 200 and [e["msg"] for e in j["events"]] == [f"消息 {i}" for i in range(5)] and j["last_seq"] == 5
    assert all({"seq", "t", "level", "src", "msg"} <= set(e) and e["session"] == "sid1" for e in j["events"])
    assert [e["seq"] for e in con.get("/api/console/log?after=3")[1]["events"]] == [4, 5]
    assert [e["seq"] for e in con.get("/api/console/log?after=0&limit=2")[1]["events"]] == [4, 5]        # newest N
    assert con.get("/api/console/log?after=5")[1] == {"events": [], "last_seq": 5}
    s, txt = con.get("/api/console/log/full")
    assert s == 200 and txt.count("\n") == 5 and "[WARN ] test: 消息 1  <sid1>" in txt
    assert con.post("/api/console/ack")[1] == {"ok": True}


# ================================================================================================ jobs: argv whitelist / status mapping
def test_cli_argv_whitelist(tmp_path):
    root, sp = tmp_path / "r", str(tmp_path / "r" / "20261127_100000_t")
    ok_cmds = {"preflight", "record", "stop", "deliver", "inspect", "open"}
    params = {"name": "n", "duration_s": 305.0, "probe_seconds": 5.0, "include_extra": True, "expect": dict(DEFAULT_EXPECT)}
    kw = dict(params=params, session_path=sp, diagnose_out=str(root / ".console" / "inspect" / "s" / "diagnostics.json"), full=False)
    for kind in ("preflight", "record", "stop", "deliver", "verify", "inspect", "repair", "open"):
        a = cli_argv(root, kind, **kw)
        assert a[:2] == ["--root", str(root)] and a[2] in ok_cmds and all(isinstance(x, str) for x in a), (kind, a)
    for bad in ("shell", "rm", "replay", "monitor", "_deliver", "_supervise", "console", ""):
        with pytest.raises(JobError) as e:
            cli_argv(root, bad, **kw)
        assert e.value.code == "bad_kind"
    assert cli_argv(root, "verify", **kw)[2:] == ["deliver", sp, "--verify", "--json"]
    assert "--clock-seconds" in cli_argv(root, "preflight", full=True) and cli_argv(root, "preflight", full=True)[-1] == "35"
    assert cli_argv(root, "preflight")[-1] == "0"
    assert "--repair" in cli_argv(root, "repair", **kw) and "--repair" not in cli_argv(root, "inspect", **kw)


def test_record_argv_defaults_and_validation_roundtrip(con, fake_wrapper):
    s, j = con.post("/api/console/record", {"name": "unit.test-1", "duration_s": 42})
    assert s == 200, j
    jid = j["job"]["id"]
    a = job_file(con.root, jid)["argv"]
    assert a[:5] == ["--root", str(con.root), "record", "--name", "unit.test-1"] and a[a.index("--duration") + 1] == "42"
    assert a[a.index("--probe-seconds") + 1] == "5" and "--include-extra" in a
    exp = {x.split("=")[0]: float(x.split("=")[1]) for i, x in enumerate(a) if i and a[i - 1] == "--expect"}
    assert exp == {k: float(v) for k, v in DEFAULT_EXPECT.items()}
    assert j["job"]["status"] == "running" and not any(x in " ".join(a) for x in (";", "&", "|", "$", "`"))


def test_record_defaults_without_duration(tmp_path, fake_wrapper):
    c = Console(tmp_path / "r2")
    try:
        j = c.post("/api/console/record", {"advanced": {"include_extra": False, "probe_seconds": 0, "expect": {"imu": 200}}})[1]["job"]
        a = job_file(c.root, j["id"])["argv"]
        assert a[a.index("--name") + 1] == "ws" and a[a.index("--duration") + 1] == "305" and "--include-extra" not in a
        assert a[a.index("--probe-seconds") + 1] == "0" and a.count("--expect") == 1 and a[a.index("--expect") + 1] == "imu=200"
    finally:
        c.stop()


def test_inspect_diagnose_out_is_outside_session_dir(con, fake_wrapper):
    d = make_session(con.root, delivery="complete")
    before = tree_hash(d)
    for ep in ("inspect",):
        s, j = con.post(f"/api/console/{ep}", {"session": d.name})
        assert s == 200, j
        jf = job_file(con.root, j["job"]["id"])
        out = Path(jf["diagnose_out"]).resolve()
        assert jf["argv"][jf["argv"].index("--diagnose-out") + 1] == str(out)
        assert str(d.resolve()) not in str(out) and out.is_relative_to((con.root / ".console" / "inspect").resolve())
        assert out.parent.is_dir()
        for p in fake_wrapper:
            p.kill()
        wait_for(lambda: not con.svc.jobs.running(), 5)
    assert tree_hash(d) == before


@pytest.mark.parametrize("kind,rc,timed,exp", [("preflight", 0, False, "ok"), ("preflight", 1, False, "warn"), ("preflight", 2, False, "fail"),
                                                ("preflight", 3, False, "error"), ("preflight", None, False, "error"), ("preflight", 0, True, "timeout"),
                                                ("preflight", None, True, "timeout"), ("inspect", 1, False, "warn"), ("inspect", 2, False, "fail"),
                                                ("repair", 1, False, "warn"), ("verify", 0, False, "ok"), ("verify", 1, False, "fail"),
                                                ("deliver", 0, False, "ok"), ("deliver", 1, False, "warn"), ("deliver", 2, False, "fail"),
                                                ("record", 0, False, "ok"), ("record", 2, False, "fail"), ("stop", 1, False, "fail"), ("record", 0, True, "timeout")])
def test_map_status(kind, rc, timed, exp):
    assert map_status(kind, rc, timed) == exp


def test_digest_result_preflight_counts():
    out = "noise\n" + json.dumps({"exit_code": 1, "checks": [{"level": "PASS"}, {"level": "WARN"}, {"level": "WARN"}], "system": {"disk": {"free_gb": 1}}}) + "\ntrailer"
    r = jobs_mod.digest_result("preflight", out)
    assert r["counts"]["WARN"] == 2 and r["counts"]["PASS"] == 1 and r["exit_code"] == 1
    assert jobs_mod.digest_result("preflight", "no json here") is None


# ================================================================================================ JobStore: exclusivity + lifecycle
def test_launch_exclusivity_busy_and_recovery(con, fake_wrapper):
    d = make_session(con.root, delivery="complete")
    s, j = con.post("/api/console/verify", {"session": d.name})
    assert s == 200 and j["job"]["status"] == "running"
    st = con.state()
    assert st["job"]["id"] == j["job"]["id"]
    for ep, body in (("verify", {"session": d.name}), ("inspect", {"session": d.name}), ("preflight", {}), ("record", {"name": "x", "duration_s": 10}),
                     ("deliver", {"session": d.name})):
        s, e = con.post(f"/api/console/{ep}", body)
        assert s == 409 and e["code"] == "busy", (ep, e)
    assert len(fake_wrapper) == 1                                       # nothing else was spawned
    fake_wrapper[0].kill()                                              # wrapper disappears -> job becomes error, slot is free again
    assert wait_for(lambda: con.get(f"/api/console/jobs/{j['job']['id']}")[1]["status"] == "error", 10)
    assert con.state()["job"] is None
    assert con.post("/api/console/verify", {"session": d.name})[0] == 200


def test_state_preflight_while_record_or_preflight_job_runs(con, fake_wrapper):
    s, j = con.post("/api/console/preflight", {})
    assert s == 200 and con.state()["state"] == "PREFLIGHT" and "预检" in con.state()["state_detail"]
    fake_wrapper[0].kill()
    wait_for(lambda: con.state()["state"] != "PREFLIGHT", 10)
    s, j = con.post("/api/console/record", {"name": "x", "duration_s": 30})
    assert s == 200 and con.state()["state"] == "PREFLIGHT"
    assert con.post("/api/console/record", {"name": "y", "duration_s": 30})[1]["code"] == "busy"


def test_record_refused_while_active_recording_marker(con, sleepers):
    d = con.root / "20261127_100000_t"
    p = sleepers("_supervise", d)
    make_session(con.root, status="recording", sup_pid=p.pid, metadata=False, sums=False, quality=None, ended_ago=5)
    (con.root / "ACTIVE").write_text(str(d))
    for ep, body, code in (("record", {"name": "x", "duration_s": 30}, "already_recording"), ("preflight", {}, "recording_in_progress"),
                           ("verify", {"session": d.name}, None), ("inspect", {"session": d.name}, "recording_in_progress")):
        s, j = con.post(f"/api/console/{ep}", body)
        assert s == 409 and (code is None or j["code"] == code), (ep, j)


def test_stop_without_recording_is_409(con):
    s, j = con.post("/api/console/stop")
    assert s == 409 and j["code"] == "not_recording"


def test_vanished_wrapper_marks_job_error_and_persists(tmp_path, sleepers):
    root = tmp_path / "root"
    store = JobStore(root)
    store._ensure()
    jid = "j20261127T100000-dead"
    base = {"id": jid, "kind": "verify", "session": "s", "status": "running", "rc": None, "started": iso(-60), "ended": None, "argv": [], "cmd_label": "x",
            "output_tail": "", "result": None}
    (store.dir / f"{jid}.json").write_text(json.dumps(base))
    p = subprocess.Popen([sys.executable, "-c", "pass"])
    p.wait()
    (store.dir / f"{jid}.pid").write_text(str(p.pid))
    j = store.get(jid)
    assert j["status"] == "error" and j["rc"] is None and "消失" in j["output_tail"] and j["ended"]
    assert JobStore(root).get(jid)["status"] == "error"
    # a live process with the job id in its cmdline keeps it running, with output tail streamed
    jid2 = "j20261127T100001-live"
    (store.dir / f"{jid2}.json").write_text(json.dumps({**base, "id": jid2}))
    s = sleepers(jid2)
    (store.dir / f"{jid2}.pid").write_text(str(s.pid))
    (store.dir / f"{jid2}.out").write_text("partial output\n")
    j2 = store.get(jid2)
    assert j2["status"] == "running" and "partial output" in j2["output_tail"]
    # a reused pid (unrelated process, cmdline without the job id) is not mistaken for the wrapper
    other = sleepers("unrelated")
    (store.dir / f"{jid2}.pid").write_text(str(other.pid))
    assert store.get(jid2)["status"] == "error"
    assert store.get("../x") is None and store.get("jnope") is None and store.get("") is None
    assert [x["id"] for x in store.list()] == [jid2, jid]


def test_real_verify_job_lifecycle_and_restart(con):
    d = make_session(con.root, delivery="complete")
    before = tree_hash(d)
    s, j = con.post("/api/console/verify", {"session": d.name})
    assert s == 200 and j["job"]["status"] == "running" and j["job"]["kind"] == "verify"
    jid = j["job"]["id"]
    fin = wait_for(lambda: (lambda x: x if x["status"] != "running" else None)(con.get(f"/api/console/jobs/{jid}")[1]), 40, 0.2)
    assert fin and fin["status"] == "ok" and fin["rc"] == 0, fin
    assert fin["result"]["sha256"]["ok"] is True and fin["result"]["sha256"]["checked"] == 2 and fin["duration_s"] > 0 and fin["ended"]
    vc = json.loads((con.root / ".console" / "verify" / f"{d.name}.json").read_text())
    assert vc["ok"] is True and vc["checked"] == 2
    assert con.state()["session"]["sha"] == "ok"
    assert tree_hash(d) == before                                       # verify never writes into the session
    assert (con.root / ".console" / "jobs" / f"{jid}.out").exists()
    # console restart keeps the finished result
    con.stop()
    c2 = Console(con.root)
    try:
        jobs = c2.get("/api/console/jobs")[1]["jobs"]
        assert [x["id"] for x in jobs] == [jid] and jobs[0]["status"] == "ok" and jobs[0]["result"]["sha256"]["ok"]
        assert c2.get(f"/api/console/jobs/{jid}")[1]["rc"] == 0
        assert c2.get("/api/console/jobs/jnonexistent")[0] == 404 and c2.get("/api/console/jobs/..%2fx")[0] == 404
    finally:
        c2.stop()


def test_real_verify_job_detects_corruption(con):
    d = make_session(con.root, delivery="complete")
    with open(d / "bag" / "bag_0.db3", "ab") as f:
        f.write(b"tamper")
    jid = con.post("/api/console/verify", {"session": d.name})[1]["job"]["id"]
    fin = wait_for(lambda: (lambda x: x if x["status"] != "running" else None)(con.get(f"/api/console/jobs/{jid}")[1]), 40, 0.2)
    assert fin["status"] == "fail" and fin["rc"] == 1 and fin["result"]["sha256"]["mismatch"] == ["bag/bag_0.db3"]
    st = con.state()
    assert st["state"] == "FAILED" and st["session"]["sha"] == "failed" and any("SHA256" in r for r in st["session"]["failure_reasons"])


# ================================================================================================ events: EventLog
def test_eventlog_append_read_since_and_restart(tmp_path):
    log = EventLog(tmp_path)
    assert log.read() == [] and log.seq == 0
    e1 = log.add("info", "a", "一", None)
    e2 = log.add("WARN", "b", "two", "S1")
    e3 = log.add("fatal", "c", "x" * 5000)
    assert (e1["seq"], e2["seq"], e3["seq"]) == (1, 2, 3) and e1["level"] == "INFO" and e3["level"] == "INFO" and len(e3["msg"]) == 2000
    assert "session" not in e1 and e2["session"] == "S1"
    assert [e["seq"] for e in log.read(since=1)] == [2, 3] and log.read(since=3) == []
    assert [e["seq"] for e in log.read(limit=2)] == [2, 3] and [e["seq"] for e in log.read(limit=2, tail=False)] == [1, 2]
    raw = (tmp_path / ".console" / "events.jsonl").read_text(encoding="utf-8")
    assert "一" in raw and len(raw.splitlines()) == 3                                         # ensure_ascii=False, one JSON per line
    with open(log.path, "a") as f:
        f.write("garbage line not json\n")
    assert [e["seq"] for e in log.read()] == [1, 2, 3]
    log2 = EventLog(tmp_path)                                                                  # restart: sequence continues
    assert log2.seq == 3 and log2.add("INFO", "a", "after restart")["seq"] == 4


def test_eventlog_thread_safe_unique_seq(tmp_path):
    log = EventLog(tmp_path)
    ts = [threading.Thread(target=lambda: [log.add("INFO", "t", "m") for _ in range(30)]) for _ in range(6)]
    [t.start() for t in ts]
    [t.join() for t in ts]
    seqs = [e["seq"] for e in log.read(limit=1000)]
    assert seqs == list(range(1, 181))


def test_eventlog_rotation(tmp_path, monkeypatch):
    monkeypatch.setattr(ev_mod, "MAX_BYTES", 2000)
    log = EventLog(tmp_path)
    for i in range(60):
        log.add("INFO", "rot", f"line {i} " + "y" * 60)
    assert (tmp_path / ".console" / "events.1.jsonl").exists()
    cur = [json.loads(l) for l in log.path.read_text(encoding="utf-8").splitlines()]
    old = [json.loads(l) for l in (tmp_path / ".console" / "events.1.jsonl").read_text(encoding="utf-8").splitlines()]
    assert cur and old and cur[0]["seq"] == old[-1]["seq"] + 1 and cur[-1]["seq"] == 60 and log.seq == 60
    assert log.path.stat().st_size < 2000 + 400
    assert EventLog(tmp_path).seq == 60


# ================================================================================================ events: Watcher (tick called directly, no thread)
class Rig:
    def __init__(self, tmp_path, scenario="ok"):
        self.root = tmp_path / "root"
        self.node = MockNode(scenario)
        self.svc = ConsoleService(self.node, Roots(self.root))
        self.w = Watcher(self.svc)

    def lines(self, src=None, level=None):
        return [e for e in self.svc.events.read(0, 10000) if (src is None or e["src"] == src) and (level is None or e["level"] == level)]

    def msgs(self, **kw):
        return [e["msg"] for e in self.lines(**kw)]

    def has(self, frag, **kw):
        return any(frag in m for m in self.msgs(**kw))


@pytest.fixture
def rig(tmp_path):
    return Rig(tmp_path)


def test_watcher_camera_transitions(tmp_path):
    r = Rig(tmp_path)
    r.w.tick(True)
    assert r.has("相机状态: connected", src="device")
    assert [l["level"] for l in r.lines("device") if "相机状态" in l["msg"]] == ["INFO"]
    n = len(r.lines())
    r.w.tick(False)
    assert len(r.lines()) == n                                         # no change -> no log noise
    r.node.scenario = "disconnected"
    r.w.tick(False)
    err = [l for l in r.lines("device") if "相机状态: disconnected" in l["msg"]]
    assert len(err) == 1 and err[0]["level"] == "ERROR"
    r.w.tick(False)
    assert len([l for l in r.lines("device") if "disconnected" in l["msg"]]) == 1
    r.node.scenario = "ok"
    r.w.tick(False)
    assert [l["level"] for l in r.lines("device") if "相机状态: connected" in l["msg"]][-1] == "INFO"


def test_watcher_first_tick_disconnected_is_logged(tmp_path):
    r = Rig(tmp_path, "disconnected")
    r.w.tick(True)
    assert r.has("相机状态: disconnected", src="device") and r.lines("device")[0]["level"] == "ERROR"


def _recording_session(rig, sleepers, **kw):
    sid = "20261127_100000_t"
    d = rig.root / sid
    p = sleepers("_supervise", d)
    make_session(rig.root, sid, status="recording", sup_pid=p.pid, metadata=True, sums=True, quality="pass", ended_ago=5, **kw)
    return d, p


def _end(d, p, delivery=True, status="complete", reason="duration_reached"):
    p.kill()
    p.wait(5)
    st = json.loads((d / "session.json").read_text())
    st.update(status=status, stop_reason=reason, ended_utc=iso(-1), child_rc=0 if status == "complete" else -6)
    (d / "session.json").write_text(json.dumps(st))
    if delivery:
        (d / "delivery.json").write_text(json.dumps({"status": "complete", "started": iso(-1), "ended": iso(), "verify_ok": True, "sha256sums_files": 2}))


def test_watcher_auto_quality_runs_after_recording_ends(tmp_path, sleepers, fake_wrapper):
    r = Rig(tmp_path)
    d, p = _recording_session(r, sleepers)
    r.w.tick(True)
    assert r.has("当前会话 20261127_100000_t: RECORDING", src="session") and "接管" in r.msgs(src="session")[-1]
    assert (r.w.auto_dir / d.name).exists()                              # marker: this console saw it recording
    r.w.tick(False)
    assert fake_wrapper == [] and (r.w.auto_dir / d.name).exists()
    p.kill(); p.wait(5)
    st = json.loads((d / "session.json").read_text())
    st.update(status="complete", stop_reason="duration_reached", ended_utc=iso(-1), child_rc=0)
    (d / "session.json").write_text(json.dumps(st))
    r.w.tick(False)                                                      # FINALIZING (no delivery.json yet): not terminal -> no inspect, marker stays
    assert r.has("录制结束，正在收尾") and fake_wrapper == [] and (r.w.auto_dir / d.name).exists()
    (d / "delivery.json").write_text(json.dumps({"status": "complete", "started": iso(-1), "ended": iso(), "verify_ok": True, "sha256sums_files": 2}))
    r.w.tick(False)
    assert r.has("会话完成并已交付", src="session") and r.has("自动质量检测已启动", src="quality")
    jobs = r.svc.jobs.list()
    assert len(jobs) == 1 and jobs[0]["kind"] == "inspect" and jobs[0]["session"] == d.name and len(fake_wrapper) == 1
    jf = job_file(r.root, jobs[0]["id"])
    assert str(d) not in jf["diagnose_out"] and "/.console/inspect/" in jf["diagnose_out"] and jf["argv"][2] == "inspect"
    assert not (r.w.auto_dir / d.name).exists()                          # marker consumed: exactly once
    r.w.tick(False)
    r.w.tick(False)
    assert len(r.svc.jobs.list()) == 1 and len(fake_wrapper) == 1 and sum("自动质量检测已启动" in m for m in r.msgs()) == 1
    assert r.has("开始: ", src="job")


def test_watcher_auto_quality_disabled_skips_with_log(tmp_path, sleepers, fake_wrapper):
    r = Rig(tmp_path)
    assert r.svc.set_settings({"auto_quality": False}) == {"auto_quality": False}
    d, p = _recording_session(r, sleepers)
    r.w.tick(True)
    _end(d, p)
    r.w.tick(False)
    assert r.has("自动质量检测已关闭", src="quality") and r.svc.jobs.list() == [] and fake_wrapper == []
    assert not (r.w.auto_dir / d.name).exists()
    r.w.tick(False)
    assert sum("自动质量检测已关闭" in m for m in r.msgs()) == 1


def test_watcher_no_auto_inspect_for_session_never_seen_recording(tmp_path, fake_wrapper):
    r = Rig(tmp_path)
    make_session(r.root, delivery="complete")
    r.w.tick(True)
    r.w.tick(False)
    assert list(r.w.auto_dir.iterdir()) == [] and r.svc.jobs.list() == [] and fake_wrapper == []
    assert r.has("当前会话 20261127_100000_t: COMPLETE")


def test_watcher_marker_survives_console_restart(tmp_path, sleepers, fake_wrapper):
    r = Rig(tmp_path)
    d, p = _recording_session(r, sleepers)
    r.w.tick(True)
    assert (r.w.auto_dir / d.name).exists()
    _end(d, p)                                                           # the recording ends while the console is down
    r2 = Rig(tmp_path)                                                   # restarted console, same root
    r2.w.tick(True)
    assert r2.has("自动质量检测已启动", src="quality") and len(r2.svc.jobs.list()) == 1


def test_watcher_failed_session_reasons_are_logged_and_inspected(tmp_path, sleepers, fake_wrapper):
    r = Rig(tmp_path)
    d, p = _recording_session(r, sleepers)
    r.w.tick(True)
    # recorder crashes: supervisor records stopped_abnormal / rc -6, no delivery
    _end(d, p, delivery=False, status="stopped_abnormal", reason="recorder_exited_rc-6")
    (d / "bag" / "metadata.yaml").unlink()
    (d / "SHA256SUMS").unlink()
    (d / "quality_report.json").unlink()
    r.w.tick(False)
    errs = r.msgs(src="session", level="ERROR")
    assert any("失败:" in m and "SIGABRT" in m for m in errs) and any("metadata.yaml" in m for m in errs) and any("会话 FAILED" in m for m in errs)
    assert r.has("自动质量检测已启动") and [j["kind"] for j in r.svc.jobs.list()] == ["inspect"]
    assert not any("交付进行中" in m or "交付完成" in m for m in r.msgs())


def test_watcher_dead_supervisor_logs_failed_reason_once(tmp_path, sleepers, fake_wrapper):
    r = Rig(tmp_path)
    d, p = _recording_session(r, sleepers)
    r.w.tick(True)
    p.kill(); p.wait(5)                                                  # supervisor SIGKILLed: session.json still says "recording"
    r.w.tick(False)
    assert any("Supervisor 失联" in m for m in r.msgs(src="session", level="ERROR"))
    r.w.tick(False)
    r.w.tick(False)
    assert sum("Supervisor 失联" in m for m in r.msgs()) == 1


def test_watcher_logs_job_transitions(tmp_path, fake_wrapper):
    r = Rig(tmp_path)
    d = make_session(r.root, delivery="complete")
    r.w.tick(True)
    jid = r.svc.verify({"session": d.name})["id"]
    r.w.tick(False)
    assert any("开始:" in m and d.name in m for m in r.msgs(src="job"))
    # finish it the way the wrapper does
    jp = r.root / ".console" / "jobs" / f"{jid}.json"
    j = json.loads(jp.read_text())
    j.update(status="fail", rc=1, ended=iso(), result={"sha256": {"ok": False, "mismatch": ["bag/bag_0.db3"], "missing": [], "checked": 1}}, output_tail="x")
    jp.write_text(json.dumps(j))
    r.w.tick(False)
    assert any("SHA256 校验 失败" in m and "bag/bag_0.db3" in m for m in r.msgs(src="job", level="ERROR"))


def test_watcher_thread_start_stop_logs(tmp_path):
    node = MockNode()
    svc = ConsoleService(node, Roots(tmp_path / "root"))
    svc.start_watcher()
    try:
        assert wait_for(lambda: any("相机状态" in e["msg"] for e in svc.events.read(0, 100)), 5)
    finally:
        svc.stop_watcher()
        svc.watcher.join(5)
    msgs = [e["msg"] for e in svc.events.read(0, 100)]
    assert "控制台启动" in msgs[0] and "控制台退出" in msgs[-1]


# ================================================================================================ real subprocess: `insight_capture console --mock`
def _start_console_cli(root, extra=(), env_extra=None):
    env = {**os.environ, "INSIGHT_DATA_ROOT": str(root), "INSIGHT_CAMERA_API": "off", "PYTHONPATH": str(CAP) + ":" + os.environ.get("PYTHONPATH", ""),
           **(env_extra or {})}
    env.pop("INSIGHT_CONSOLE_TOKEN", None) if not (env_extra or {}).get("INSIGHT_CONSOLE_TOKEN") else None
    p = subprocess.Popen([sys.executable, "-m", "insight_capture", "console", "--mock", "--port", "0", *extra], cwd=CAP, env=env, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True)
    line = p.stdout.readline()
    m = re.search(r"listening on http://127\.0\.0\.1:(\d+)/", line)
    assert m, line
    return p, int(m.group(1))


def _stop_cli(p):
    if p.poll() is None:
        p.send_signal(signal.SIGTERM)
        try:
            assert p.wait(15) == 0
        except subprocess.TimeoutExpired:
            p.kill()
            raise


def test_cli_console_mock_subprocess(tmp_path):
    root, hist, hist2 = tmp_path / "root", tmp_path / "hist", tmp_path / "hist2"
    make_session(hist, "20261126_100000_old", **SIGABRT_KW)
    make_session(hist2, "20261125_100000_old2", delivery="complete")
    root.mkdir()
    p, port = _start_console_cli(root, ["--history-root", str(hist)], {"INSIGHT_HISTORY_ROOTS": str(hist2)})
    try:
        s, h = call(port, "GET", "/api/health")
        assert s == 200 and h["product"] == "insight-console" and h["root"] == str(root) and h["mock"] is True and h["pid"] == p.pid
        tok = call(port, "GET", "/api/console/token")[1]["token"]
        assert (root / ".console" / "token").read_text().strip() == tok and f'content="{tok}"' in call(port, "GET", "/")[1]
        assert call(port, "POST", "/api/console/ack", token=None)[0] == 403 and call(port, "POST", "/api/console/ack", token=tok)[0] == 200
        rows = {x["id"]: x for x in call(port, "GET", "/api/console/sessions")[1]["sessions"]}
        assert set(rows) == {"20261126_100000_old", "20261125_100000_old2"} and all(x["read_only"] for x in rows.values())
        s, j = call(port, "POST", "/api/console/repair", {"session": "20261126_100000_old", "confirm": "REPAIR 20261126_100000_old"}, token=tok)
        assert s == 409 and j["code"] == "read_only"
        assert call(port, "GET", "/api/console/state")[1]["state"] == "IDLE"
        # --mock-scenario / settings through the real process
        assert call(port, "POST", "/api/console/settings", {"auto_quality": False}, token=tok)[1] == {"auto_quality": False}
    finally:
        _stop_cli(p)
    assert (root / ".console" / "settings.json").exists()
    assert any("控制台退出" in e["msg"] for e in EventLog(root).read(0, 100))
    p2, port2 = _start_console_cli(root)                                  # restart: same token, same settings
    try:
        assert call(port2, "GET", "/api/console/token")[1]["token"] == tok
        assert call(port2, "GET", "/api/console/state")[1]["settings"]["auto_quality"] is False
        assert call(port2, "POST", "/api/console/ack", token=tok)[0] == 200
    finally:
        _stop_cli(p2)


def test_cli_console_refuses_non_loopback_without_flag(tmp_path):
    env = {**os.environ, "INSIGHT_DATA_ROOT": str(tmp_path), "PYTHONPATH": str(CAP) + ":" + os.environ.get("PYTHONPATH", "")}
    r = subprocess.run([sys.executable, "-m", "insight_capture", "console", "--mock", "--host", "0.0.0.0", "--port", "0"], cwd=CAP, env=env,
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 2 and "refusing" in r.stderr
