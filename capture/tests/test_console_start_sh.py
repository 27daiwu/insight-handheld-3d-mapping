"""start.sh (one-click launcher) in mock mode: --check / --daemon / double start / --status / port clash / --stop isolation / foreground SIGINT.
Isolated: random ROS domain, ROS_LOCALHOST_ONLY=1, tmp data roots, random ports. Never touches ~/insight_data."""
import json
import os
import random
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import pytest

CAP = Path(__file__).resolve().parents[1]
START = CAP / "start.sh"
pytestmark = pytest.mark.ros
if not shutil.which("ros2") and not Path("/opt/ros/humble/setup.bash").exists():
    pytest.skip("ROS 2 not available", allow_module_level=True)

_op = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def free_port() -> int:
    for _ in range(50):
        p = random.randint(18200, 19800)
        s = socket.socket()
        try:
            s.bind(("127.0.0.1", p))
            return p
        except OSError:
            continue
        finally:
            s.close()
    raise RuntimeError("no free port")


def health(port):
    try:
        return json.load(_op.open(f"http://127.0.0.1:{port}/api/health", timeout=2))
    except Exception:
        return None


def wait_for(fn, timeout=30.0, step=0.2):
    end = time.time() + timeout
    while time.time() < end:
        v = fn()
        if v:
            return v
        time.sleep(step)
    return None


def console_pids(port):
    out = []
    for p in Path("/proc").iterdir():
        if p.name.isdigit():
            try:
                cl = (p / "cmdline").read_bytes().replace(b"\0", b" ").decode()
            except OSError:
                continue
            if "insight_capture console" in cl and f"--port {port}" in cl:
                out.append(int(p.name))
    return out


def alive(pid):
    try:
        os.kill(pid, 0)
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except (OSError, IndexError):
        return False


@pytest.fixture(scope="module")
def ros_env():
    e = dict(os.environ)
    e.update(INSIGHT_MOCK="1", INSIGHT_NO_BROWSER="1", INSIGHT_ROS_DOMAIN_ID=str(random.randint(121, 199)), INSIGHT_ROS_LOCALHOST_ONLY="1",
             INSIGHT_CAMERA_API="off")
    e.pop("INSIGHT_CONSOLE_TOKEN", None)
    yield e
    d = dict(e, ROS_DOMAIN_ID=e["INSIGHT_ROS_DOMAIN_ID"], ROS_LOCALHOST_ONLY="1")
    subprocess.run(["ros2", "daemon", "stop"], env=d, capture_output=True, timeout=30)


class Rig:
    def __init__(self, ros_env, tmp_path):
        self.port = free_port()
        self.root, self.hist = tmp_path / "data", tmp_path / "hist"
        self.root.mkdir(); self.hist.mkdir()
        self.env = dict(ros_env, INSIGHT_PORT=str(self.port), INSIGHT_DATA_ROOT=str(self.root), INSIGHT_HISTORY_ROOTS=str(self.hist))
        self.pidf = self.root / ".console" / "console.pid"

    def run(self, *args, timeout=90, env=None):
        """Output goes through temp FILES (not pipes): a daemonised console that inherited a pipe would otherwise block communicate();
        that defect has its own strict test (test_daemon_does_not_hold_caller_pipes)."""
        import tempfile
        with tempfile.TemporaryFile() as so, tempfile.TemporaryFile() as se:
            p = subprocess.run([str(START), *args], cwd=CAP, env=env or self.env, stdout=so, stderr=se, timeout=timeout, stdin=subprocess.DEVNULL)
            so.seek(0); se.seek(0)
            return subprocess.CompletedProcess(p.args, p.returncode, so.read().decode(), se.read().decode())

    def pid(self):
        try:
            return int(self.pidf.read_text().strip())
        except (OSError, ValueError):
            return None


@pytest.fixture
def rig(ros_env, tmp_path):
    r = Rig(ros_env, tmp_path)
    yield r
    try:
        r.run("--stop", timeout=30)
    finally:
        for p in console_pids(r.port):                     # belt and braces: never leave a console behind
            try:
                os.kill(p, signal.SIGTERM)
            except OSError:
                pass


def test_executable_and_help():
    assert os.access(START, os.X_OK)
    r = subprocess.run([str(START), "--help"], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0 and "--daemon" in r.stdout and "--stop" in r.stdout
    r = subprocess.run([str(START), "--bogus"], capture_output=True, text=True, timeout=20)
    assert r.returncode == 2 and "未知参数" in r.stderr


def test_check_ok_and_creates_nothing_running(rig):
    r = rig.run("--check")
    assert r.returncode == 0 and "环境检查通过" in r.stdout and f"域 {rig.env['INSIGHT_ROS_DOMAIN_ID']}" in r.stdout and f"端口 {rig.port} 空闲" in r.stdout
    assert health(rig.port) is None and not rig.pidf.exists()


def test_daemon_start_health_status_double_start_stop(rig):
    r = rig.run("--status")
    assert r.returncode == 1 and "未运行" in r.stdout
    r = rig.run("--daemon")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "控制台已启动" in r.stdout
    h = health(rig.port)
    assert h and h["ok"] and h["product"] == "insight-console" and h["mock"] is True and h["root"] == str(rig.root)
    pid = rig.pid()
    assert pid and alive(pid) and h["pid"] == pid
    # the console runs with the requested isolated ROS environment and history root
    envb = Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
    assert f"ROS_DOMAIN_ID={rig.env['INSIGHT_ROS_DOMAIN_ID']}".encode() in envb and b"ROS_LOCALHOST_ONLY=1" in envb
    sess = json.load(_op.open(f"http://127.0.0.1:{rig.port}/api/console/state", timeout=5))
    assert sess["history_roots"] == [str(rig.hist)] and sess["state"] == "IDLE"
    assert (rig.root / ".console" / "console.log").exists()
    st = rig.run("--status")
    assert st.returncode == 0 and f"pid {pid}" in st.stdout
    # second --daemon: detects the running console, exit 0, no second process
    r2 = rig.run("--daemon")
    assert r2.returncode == 0 and "已在运行" in r2.stdout, r2.stdout + r2.stderr
    assert rig.pid() == pid and console_pids(rig.port) == [pid]
    r3 = rig.run()                      # foreground start on a running console must not start another one either
    assert r3.returncode == 0 and "已在运行" in r3.stdout and console_pids(rig.port) == [pid]
    # stop
    r4 = rig.run("--stop")
    assert r4.returncode == 0 and "已停止" in r4.stdout
    assert wait_for(lambda: not alive(pid), 10) and health(rig.port) is None and not rig.pidf.exists()
    assert rig.run("--stop").stdout.strip().endswith("控制台未运行")
    assert rig.run("--status").returncode == 1


def test_occupied_port_exit_4_with_chinese_message(rig):
    class H(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200); self.send_header("Content-Length", "2"); self.end_headers(); self.wfile.write(b"hi")

        def log_message(self, *a):
            pass
    srv = HTTPServer(("127.0.0.1", rig.port), H)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        for args in (("--check",), ("--daemon",), ()):
            r = rig.run(*args)
            assert r.returncode == 4, (args, r.stdout, r.stderr)
            assert "被其他程序占用" in r.stderr and f"端口 {rig.port}" in r.stderr and "INSIGHT_PORT" in r.stderr
        assert console_pids(rig.port) == [] and not rig.pidf.exists()
    finally:
        srv.shutdown()
        srv.server_close()
    assert rig.run("--check").returncode == 0                       # port free again


def test_stop_only_stops_the_console_not_other_processes(rig):
    """A decoy 'supervisor' (own session, cmdline mentions insight_capture/_supervise) and a plain sleeper must survive --stop."""
    decoys = [subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)", "-m", "insight_capture", "_supervise", str(rig.root / "x")],
                               start_new_session=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
              subprocess.Popen(["sleep", "120"], start_new_session=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)]
    try:
        assert rig.run("--daemon").returncode == 0
        pid = rig.pid()
        # a recording-like marker must not matter either
        (rig.root / "ACTIVE").write_text(str(rig.root / "x"))
        assert rig.run("--stop").returncode == 0
        assert wait_for(lambda: not alive(pid), 10)
        time.sleep(0.5)
        assert all(d.poll() is None for d in decoys), "--stop killed an unrelated process"
        assert (rig.root / "ACTIVE").exists()
    finally:
        for d in decoys:
            d.kill()
            d.wait(5)


def test_stale_pid_file_is_ignored_and_pid_reuse_is_safe(rig):
    """A pid file that points at an unrelated live process must never make --stop kill it."""
    other = subprocess.Popen(["sleep", "60"], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        rig.pidf.parent.mkdir(parents=True, exist_ok=True)
        rig.pidf.write_text(str(other.pid))
        r = rig.run("--stop")
        assert r.returncode == 0 and "未运行" in r.stdout and other.poll() is None
        assert rig.run("--status").returncode == 1
        r = rig.run("--daemon")                                       # stale pid file does not block a start
        assert r.returncode == 0 and health(rig.port)["product"] == "insight-console" and other.poll() is None
    finally:
        other.kill()
        other.wait(5)


def test_foreground_sigint_stops_console_cleanly(rig):
    p = subprocess.Popen([str(START)], cwd=CAP, env=rig.env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        h = wait_for(lambda: health(rig.port), 60)
        assert h and h["product"] == "insight-console" and h["pid"] != p.pid
        cpid = h["pid"]
        assert rig.pid() == cpid and alive(cpid)
        assert rig.run("--status").returncode == 0
        p.send_signal(signal.SIGINT)
        assert p.wait(30) == 0
        assert wait_for(lambda: not alive(cpid), 10), "console still alive after Ctrl-C"
        assert health(rig.port) is None and not rig.pidf.exists() and console_pids(rig.port) == []
        log = (rig.root / ".console" / "console.log").read_text()
        assert "listening on" in log
    finally:
        if p.poll() is None:
            p.kill()
            p.wait(5)


def test_foreground_sigterm_also_clean(rig):
    p = subprocess.Popen([str(START)], cwd=CAP, env=rig.env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        h = wait_for(lambda: health(rig.port), 60)
        assert h
        p.send_signal(signal.SIGTERM)
        assert p.wait(30) == 0 and wait_for(lambda: not alive(h["pid"]), 10) and not rig.pidf.exists()
    finally:
        if p.poll() is None:
            p.kill()
            p.wait(5)


def test_daemon_watchdog_restarts_killed_console_and_stop_ends_the_loop(rig):
    assert rig.run("--daemon").returncode == 0
    pid1 = rig.pid()
    assert pid1 and health(rig.port)["pid"] == pid1
    os.kill(pid1, signal.SIGKILL)                                          # hard crash of the console process
    h = wait_for(lambda: (lambda x: x if x and x["pid"] != pid1 else None)(health(rig.port)), 20, 0.3)
    assert h, "console was not restarted by the watchdog"
    assert h["product"] == "insight-console" and rig.pid() == h["pid"] and alive(h["pid"]) and not alive(pid1)
    log = (rig.root / ".console" / "console.log").read_text()
    assert "异常退出" in log and "录制进程不受影响" in log, log[-600:]
    assert rig.run("--status").returncode == 0
    # --stop ends the loop too: the console must NOT come back
    assert rig.run("--stop").returncode == 0
    assert wait_for(lambda: not alive(h["pid"]), 10)
    time.sleep(4)
    assert health(rig.port) is None and console_pids(rig.port) == [] and not rig.pidf.exists()
    assert not Path(str(rig.pidf) + ".loop").exists()


def test_foreground_watchdog_restarts_killed_console_then_sigint_exits(rig):
    p = subprocess.Popen([str(START)], cwd=CAP, env=rig.env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        h = wait_for(lambda: health(rig.port), 60)
        assert h
        os.kill(h["pid"], signal.SIGKILL)
        h2 = wait_for(lambda: (lambda x: x if x and x["pid"] != h["pid"] else None)(health(rig.port)), 20, 0.3)
        assert h2, "foreground console not restarted"
        p.send_signal(signal.SIGINT)
        assert p.wait(30) == 0
        assert wait_for(lambda: not alive(h2["pid"]), 10)
        time.sleep(3)
        assert health(rig.port) is None and console_pids(rig.port) == [] and not rig.pidf.exists()
    finally:
        if p.poll() is None:
            p.kill()
            p.wait(5)


def test_clean_console_exit_is_not_restarted(rig):
    """SIGTERM sent straight to the console (exit 0) ends the watchdog loop: no restart, pid files cleaned."""
    assert rig.run("--daemon").returncode == 0
    pid = rig.pid()
    os.kill(pid, signal.SIGTERM)
    assert wait_for(lambda: not alive(pid), 15)
    time.sleep(4)
    assert health(rig.port) is None and console_pids(rig.port) == []
    assert wait_for(lambda: not rig.pidf.exists(), 5)


def test_daemon_does_not_hold_caller_pipes(rig):
    """`out=$(./start.sh --daemon)` / subprocess(capture_output) must return when the script exits, not when the console dies."""
    t0 = time.time()
    try:
        r = subprocess.run([str(START), "--daemon"], cwd=CAP, env=rig.env, capture_output=True, text=True, timeout=45, stdin=subprocess.DEVNULL)
    except subprocess.TimeoutExpired:
        pytest.fail("start.sh --daemon keeps the caller's stdout/stderr pipe open (daemon subshell inherited fd 1/2)")
    assert r.returncode == 0 and "控制台已启动" in r.stdout and time.time() - t0 < 40
