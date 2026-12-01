"""record / stop: one independent session per recording, supervised rosbag2 recorder."""
from __future__ import annotations

import ctypes
import json
import os
import resource
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

from . import SCHEMA_VERSION, __version__, sysinfo, bagdb
from .config import data_root, load_profile
from .discovery import Discovery
from .preflight import run_preflight, parse_expect
from .session import (BAG, LOG, MANIFEST, PLAN, STATE, active_marker, active_session, bag_size,
                      new_session, pid_alive, read_json, resolve_session, utc_now, write_json)

MAX_BAG_SIZE = 2 * 1024**3
CACHE = 256 * 1024**2
STORAGES = ("sqlite3", "mcap")


def storage_choice(env=None) -> tuple[str, str | None, list[str]]:
    """-> (storage_id, storage_config_file|None, ament_overlay_prefixes) from the environment (decided at `record`, stored in plan.json).
    INSIGHT_STORAGE=sqlite3|mcap (default sqlite3 = historic behaviour)
    INSIGHT_STORAGE_CONFIG=<yaml>   passed as --storage-config-file (mcap: e.g. chunkSize / compression; default none = no compression)
    INSIGHT_ROS_OVERLAY=<prefix>[:<prefix>...]  user-level ament prefixes (e.g. ~/.insight_ros_overlay/opt/ros/humble providing
        rosbag2_storage_mcap without sudo) prepended to AMENT_PREFIX_PATH / LD_LIBRARY_PATH for the recorder child only."""
    env = os.environ if env is None else env
    st = (env.get("INSIGHT_STORAGE") or "sqlite3").strip().lower()
    if st not in STORAGES:
        raise SystemExit(f"INSIGHT_STORAGE must be one of {STORAGES}, got {st!r}")
    cfg = (env.get("INSIGHT_STORAGE_CONFIG") or "").strip() or None
    ov = [str(Path(x).expanduser()) for x in (env.get("INSIGHT_ROS_OVERLAY") or "").split(":") if x.strip()]
    return st, cfg, ov


def child_env(overlay: list[str]) -> dict:
    env = dict(os.environ)
    if overlay:
        env["AMENT_PREFIX_PATH"] = ":".join(overlay + [env.get("AMENT_PREFIX_PATH", "")]).rstrip(":")
        env["LD_LIBRARY_PATH"] = ":".join([str(Path(o) / "lib") for o in overlay] + [env.get("LD_LIBRARY_PATH", "")]).rstrip(":")
    return env
EARLY_S = 10.0          # a recorder that dies within this many seconds is an "early failure" (start-up problem)
READY_S = 3.0           # `record` only reports success once the recorder survived this long and printed "Recording..."
TAIL_LINES = 30         # recorder.log lines kept in session.json / manifest.json after an abnormal exit


def _mcap_compression(cfg_path: str | None) -> str:
    """Compression named in the --storage-config-file (rosbag2 mcap plugin default: none)."""
    if not cfg_path:
        return "none"
    try:
        import yaml
        c = (yaml.safe_load(open(cfg_path)) or {}).get("compression") or "None"
        return str(c).lower()
    except Exception:
        return "unknown"


def topic_list(disc: Discovery, image_mode: str, include_extra: bool, qos: dict | None = None) -> list[dict]:
    """Flatten the chosen topics into [{role,name,type,required}] (depth only if publishing)."""
    prof_roles = {}
    out, seen = [], set()
    for role, ms in disc.chosen(image_mode).items():
        for m in ms:
            if role == "depth" or role == "depth_info":
                if not disc.depth_publishing:
                    continue
            if m.topic in seen:
                continue
            seen.add(m.topic)
            out.append({"role": role, "name": m.topic, "type": m.type, "pub_count": m.pub_count, "offered_qos": (qos or {}).get(m.topic, "")})
    if include_extra:
        for m in disc.extras:
            if m.topic not in seen:
                seen.add(m.topic)
                out.append({"role": "extra", "name": m.topic, "type": m.type, "pub_count": m.pub_count, "offered_qos": (qos or {}).get(m.topic, "")})
    return out


def _snap(hz):
    """Round a measured rate to an integer when within 2% (typical configured rates)."""
    if not hz:
        return None
    r = round(hz)
    return float(r) if r and abs(hz - r) / r < 0.02 else round(hz, 2)


def start(args) -> int:
    root = data_root(args.root)
    prof = load_profile(args.profile)
    a = active_session(root)
    if a:
        print(f"ERROR: a recording is already active: {a}. Run `stop` first.", file=sys.stderr)
        return 2
    expect = parse_expect(getattr(args, "expect", None))
    min_free = args.min_free_gb if args.min_free_gb is not None else prof["thresholds"]["min_free_gb"]

    if args.skip_preflight:
        print("preflight skipped (--skip-preflight); topic discovery only")
    rep, disc, ctx = run_preflight(args.profile, args.prefix, 0.0 if args.skip_preflight else args.probe_seconds,
                                   args.firmware, args.root, min_free, expect, image_mode=args.image_mode,
                                   camera_api=getattr(args, "camera_api", None))
    print(rep.render())
    if disc is None or not disc.found or disc.missing_required:
        if not args.allow_missing or disc is None or not disc.found:
            print("\nREFUSING to record: camera/required topics missing "
                  "(use --allow-missing to record what exists).", file=sys.stderr)
            return 2
    if any(c["level"] == "FAIL" for c in rep.checks) and not args.force:
        if not (args.allow_missing and all(
                c["id"].startswith(("missing_", "rate_", "topic_")) for c in rep.checks if c["level"] == "FAIL")):
            print("\nREFUSING to record: preflight FAIL (use --force to override).", file=sys.stderr)
            return 2

    topics = topic_list(disc, args.image_mode, args.include_extra,
                        {i.name: i.qos for i in (ctx.get("topic_infos") or []) if getattr(i, "qos", "")})
    sid, sdir = new_session(root, args.name)
    probe = ctx.get("probe", {})
    for t in topics:
        t["reference_hz"] = expect.get(t["role"]) or _snap((probe.get(t["name"]) or {}).get("stamp_rate_hz"))
        if t["role"] in ("tf", "tf_static"):
            t["reference_hz"] = expect.get(t["role"])   # TF has no header stamp / irregular rate
        t["required"] = bool(prof["roles"].get(t["role"], {}).get("required")
                             or prof.get("global_topics", {}).get(t["role"], {}).get("required"))
        t["frame_id"] = ((probe.get(t["name"]) or {}).get("first") or {}).get("frame_id")
    depth_enabled = disc.depth_publishing
    storage, storage_cfg, overlay = storage_choice()
    plan = {
        "session_id": sid, "topics": topics, "min_free_gb": min_free, "duration_s": args.duration,
        "max_bag_size": MAX_BAG_SIZE, "cache": CACHE, "ros2": "ros2",
        "storage": storage, "storage_config": storage_cfg, "ros_overlay": overlay,
    }
    write_json(sdir / PLAN, plan)
    manifest = {
        "contract": "DATA_CONTRACT (provisional, see capture/DATA_CONTRACT.md)",
        "schema_version": SCHEMA_VERSION,
        "session_id": sid,
        "status": "recording",
        "stop_reason": None,
        "tool": {"name": "insight-capture", "version": __version__, "git": sysinfo.git_commit()},
        "host": rep.data["system"]["os"] | {"ros": rep.data["system"]["ros"]},
        "camera": {"model": "Insight 9", "firmware": ctx.get("firmware"),
                   "firmware_baseline": prof.get("firmware_baseline"), "profile": prof["profile"],
                   "profile_verified": prof.get("verified"), "prefix": disc.prefix,
                   "api_snapshot": (ctx.get("camera_api") or {}).get("summary")},
        "time": {"start_utc": utc_now(), "start_wall_ns": time.time_ns(), "end_utc": None, "duration_s": None,
                 "note": "bag timestamps (t_recv) are host receive times; header.stamp are untouched "
                         "camera stamps. Both are preserved."},
        "depth": {"enabled": depth_enabled,
                  "note": None if depth_enabled else "Depth not enabled on the camera (default). "
                                                      "Not recorded; camera config was not modified."},
        "topics": topics,
        "bag": {"dir": BAG, "storage": storage, "max_bag_size": MAX_BAG_SIZE,
                "storage_config": storage_cfg, "compression": _mcap_compression(storage_cfg) if storage == "mcap" else None,
                "files_glob": "*.mcap" if storage == "mcap" else "*.db3"},
        "disk": {"path": ctx["disk"]["path"], "free_gb_start": ctx["disk"]["free_gb"], "min_free_gb": min_free},
        "preflight": {"exit_code": rep.exit_code,
                      "warnings": [c["title"] for c in rep.checks if c["level"] in ("WARN", "FAIL")]},
        "events": [],
    }
    try:
        from .dataset import snapshot_contract
        manifest["contract_snapshot"] = snapshot_contract(sdir, args.profile)
    except Exception as e:                       # never block a recording because of the snapshot
        manifest["contract_snapshot"] = {"error": repr(e)}
    write_json(sdir / MANIFEST, manifest)
    write_json(sdir / "preflight.json", rep.to_dict())
    write_json(sdir / STATE, {"status": "starting", "supervisor_pid": None})
    active_marker(root).write_text(str(sdir))

    if not depth_enabled:
        print("\nNOTE: Depth is NOT enabled on the camera; it will not be recorded.")
    if args.foreground:
        rc = supervise(sdir)
        return rc
    log = open(sdir / "supervisor.out", "ab")
    p = subprocess.Popen([sys.executable, "-m", "insight_capture", "_supervise", str(sdir)],
                         stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True,
                         cwd=str(Path(__file__).resolve().parent.parent))
    for _ in range(200):  # wait until the supervisor reports a *running* recorder (or a failure), max 20 s
        st = read_json(sdir / STATE, {})
        if (st.get("status") == "recording" and st.get("phase") == "running") or st.get("status") in _ENDED \
                or p.poll() is not None:
            break
        time.sleep(0.1)
    st = read_json(sdir / STATE, {})
    if not ((st.get("status") == "recording" and st.get("phase") == "running") or st.get("status") == "complete"):
        fail = st.get("failure") or {}
        print(f"ERROR: recorder failed to start ({st.get('stop_reason') or st.get('status')}): see {sdir / LOG}",
              file=sys.stderr)
        if fail.get("summary"):
            print(f"  {fail['summary']}", file=sys.stderr)
        for ln in (st.get("recorder_stderr_tail") or [])[-6:]:
            print(f"  | {ln}", file=sys.stderr)
        print(f"  session kept for diagnosis (bag/*.db3|*.mcap is NOT deleted): {sdir}", file=sys.stderr)
        return 2
    print(f"\nrecording started: {sdir}\n  supervisor pid {p.pid}; stop with: insight-capture stop")
    return 0


# --------------------------------------------------------------------------- supervisor
_ENDED = ("complete", "stopped_abnormal", "finalize_failed")


def _child_preexec():
    """Runs in the forked recorder before exec: (1) allow core dumps (only useful when kernel.core_pattern works;
    on this WSL2 it is `|/wsl-capture-crash`, which is missing), (2) ask the kernel to SIGINT the recorder if the
    supervisor itself is SIGKILLed, so the bag is still closed cleanly instead of being orphaned."""
    try:
        soft, hard = resource.getrlimit(resource.RLIMIT_CORE)
        resource.setrlimit(resource.RLIMIT_CORE, (hard, hard))
    except (ValueError, OSError):
        pass
    try:
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, int(signal.SIGINT))   # PR_SET_PDEATHSIG
    except Exception:
        pass


def _log_tail(path: Path, n: int = TAIL_LINES) -> list[str]:
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - 16384))
            return f.read().decode("utf-8", "replace").splitlines()[-n:]
    except OSError:
        return []


def classify_exit(rc: int | None, tail: list[str]) -> tuple[str, str]:
    """-> (stop_reason, human summary). Only used for a recorder that exited on its own."""
    text = "\n".join(tail)
    sig = None
    if rc is not None and rc < 0:
        try:
            sig = signal.Signals(-rc).name
        except ValueError:
            sig = f"signal {-rc}"
    if rc == -int(signal.SIGABRT) and "SqliteException" in text:
        m = re.search(r"SQLite error \((\d+)\)[^\n]*", text)
        return ("recorder_crash_sqlite",
                "rosbag2 recorder aborted (SIGABRT) with an uncaught SqliteException"
                + (f" [{m.group(0)}]" if m else "")
                + ": a message with an empty/NULL payload reached the sqlite3 writer (rosbag2 0.15.x bug, "
                  "trigger on the DDS side unproven). The leading messages are kept in bag/*.db3; there is no metadata.yaml.")
    if sig == "SIGABRT":
        return "recorder_abort", "rosbag2 recorder aborted (SIGABRT): uncaught C++ exception/assert, see recorder_stderr_tail"
    if sig == "SIGSEGV":
        return "recorder_segv", "rosbag2 recorder crashed (SIGSEGV)"
    if sig:
        return f"recorder_exited_rc{rc}", f"rosbag2 recorder was killed by {sig}"
    return f"recorder_exited_rc{rc}", f"rosbag2 recorder exited with code {rc}"


class _Flag:
    stop = False
    reason = None


def _event(sdir: Path, state: dict, level: str, msg: str):
    ev = {"t": utc_now(), "level": level, "msg": msg}
    state.setdefault("events", []).append(ev)
    with open(sdir / LOG, "a") as f:
        f.write(f"{ev['t']} [{level}] {msg}\n")


def supervise(sdir: Path) -> int:
    sdir = Path(sdir)
    plan = read_json(sdir / PLAN)
    state = {"status": "recording", "supervisor_pid": os.getpid(), "child_pid": None,
             "started_utc": utc_now(), "events": []}
    bag = sdir / BAG
    cmd = [plan["ros2"], "bag", "record", "-o", str(bag), "-s", plan.get("storage") or "sqlite3",
           "-b", str(plan["max_bag_size"]), "--max-cache-size", str(plan["cache"]),
           "--include-unpublished-topics"] + [t["name"] for t in plan["topics"]]
    ov = write_qos_overrides(sdir, plan["topics"])
    if ov:
        cmd += ["--qos-profile-overrides-path", str(ov)]
    if plan.get("storage_config"):
        cmd += ["--storage-config-file", str(plan["storage_config"])]
    flag = _Flag()

    def on_sig(signum, _f):
        flag.stop = True
        flag.reason = flag.reason or ("user_stop" if signum in (signal.SIGINT, signal.SIGTERM) else "signal")
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    logf = open(sdir / LOG, "a")
    child = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             preexec_fn=_child_preexec, env=child_env(plan.get("ros_overlay") or []))
    state["child_pid"] = child.pid
    state["phase"] = "starting"          # -> "running" once the recorder printed "Recording..." and survived READY_S
    _event(sdir, state, "info", "started: " + " ".join(cmd))
    sampler = None
    try:                    # camera health samples (read-only web API) into extras/camera_status.jsonl: start / every 60 s / end; never affects the recording
        from .camera_status import Sampler
        sampler = Sampler(sdir).start()
    except Exception as e:
        _event(sdir, state, "warn", f"camera status sampler not started: {e!r}")
    write_json(sdir / STATE, state)

    t0 = time.monotonic()
    min_free = plan["min_free_gb"] * 1e9
    last_size, last_growth = 0, time.monotonic()
    warned_disk = stalled = False
    reason, rc = None, None
    summary = None
    while True:
        rc = child.poll()
        if rc is not None:
            if flag.stop:
                reason = reason or "completed"
            else:
                reason, summary = classify_exit(rc, _log_tail(sdir / LOG))
            break
        if flag.stop:
            reason = flag.reason
            break
        el = time.monotonic() - t0
        if plan.get("duration_s") and el >= plan["duration_s"]:
            reason = "duration_reached"
            break
        free = sysinfo.disk_info(sdir)["free_bytes"]
        if free < min_free:
            _event(sdir, state, "error", f"free disk {free / 1e9:.1f} GB below minimum; stopping")
            reason = "low_disk"
            break
        if free < 2 * min_free and not warned_disk:
            warned_disk = True
            _event(sdir, state, "warn", f"free disk {free / 1e9:.1f} GB approaching minimum")
        size = bag_size(bag)
        if state.get("phase") == "starting" and el >= READY_S and any("Recording..." in l for l in _log_tail(sdir / LOG)):
            state["phase"] = "running"
            _event(sdir, state, "info", f"recorder running (pid {child.pid})")
        if size > last_size:
            last_size, last_growth = size, time.monotonic()
            if stalled:
                stalled = False
                _event(sdir, state, "info", "bag growth resumed")
        elif el > 10 and time.monotonic() - last_growth > 15 and not stalled:
            stalled = True
            _event(sdir, state, "warn", "bag size has not grown for 15s (publishers stalled?)")
        state.update(heartbeat_utc=utc_now(), bag_bytes=size, free_gb=round(free / 1e9, 2),
                     elapsed_s=round(el, 1))
        write_json(sdir / STATE, state)
        time.sleep(0.25 if el < EARLY_S else 1.0)   # detect start-up failures quickly

    if child.poll() is None:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=60)
        except subprocess.TimeoutExpired:
            _event(sdir, state, "error", "recorder ignored SIGINT for 60s; killing")
            child.kill(); child.wait()
            reason = (reason or "") + "+killed"
    rc = child.returncode
    if sampler is not None:
        try:
            sampler.stop()
        except Exception:
            pass
    if rc not in (0, None) and reason in ("user_stop", "duration_reached", "completed"):
        # the recorder crashed while flushing/closing after a *requested* stop: do NOT report a clean "complete"
        reason, summary = classify_exit(rc, _log_tail(sdir / LOG))
        summary = "while stopping: " + summary
    if rc is not None and rc != 0 and not str(reason).startswith(("low_disk", "signal", "user_stop", "duration_reached")):
        el_end = time.monotonic() - t0
        tail = _log_tail(sdir / LOG)
        state["failure"] = {"kind": reason, "rc": rc, "summary": summary or classify_exit(rc, tail)[1],
                            "elapsed_s": round(el_end, 2), "early": el_end < EARLY_S,
                            "core_pattern": _read1("/proc/sys/kernel/core_pattern"),
                            "rosbag2": _read1_cmd(["dpkg-query", "-W", "-f=${Version}", "ros-humble-rosbag2-cpp"]),
                            "rmw": os.environ.get("RMW_IMPLEMENTATION") or "default",
                            "ros_domain_id": os.environ.get("ROS_DOMAIN_ID")}
        state["recorder_stderr_tail"] = tail
        _event(sdir, state, "error", ("EARLY FAILURE after %.1fs: " if el_end < EARLY_S else "recorder failed after %.1fs: ") % el_end
               + state["failure"]["summary"])
    state["status"] = "finalizing"
    write_json(sdir / STATE, state)
    _finalize(sdir, state, reason, rc)
    try:
        am = active_marker(sdir.parent)
        if am.exists() and am.read_text().strip() == str(sdir):
            am.unlink()
    except OSError:
        pass
    if reason in ("user_stop", "duration_reached", "completed"):
        try:    # calibration + VIO timeline extracted from the bag in a detached low-priority process (can take a while on a multi-GB bag; independent of delivery)
            subprocess.Popen([sys.executable, "-m", "insight_capture", "_derive", str(sdir)], stdin=subprocess.DEVNULL, stdout=open(sdir / "extras_derive.out", "ab"),
                             stderr=subprocess.STDOUT, start_new_session=True, cwd=str(Path(__file__).resolve().parent.parent), preexec_fn=lambda: os.nice(10))
        except Exception as e:
            _event(sdir, state, "warn", f"could not start derive process: {e!r}")
    if reason in ("user_stop", "duration_reached", "completed") and not os.environ.get("INSIGHT_NO_AUTO_DELIVER"):
        try:    # manifest + quality_report + SHA256SUMS in a detached process that waits for this supervisor to exit
            subprocess.Popen([sys.executable, "-m", "insight_capture", "_deliver", str(sdir)], stdin=subprocess.DEVNULL,
                             stdout=open(sdir / "deliver.out", "ab"), stderr=subprocess.STDOUT, start_new_session=True,
                             cwd=str(Path(__file__).resolve().parent.parent))
        except OSError as e:
            _event(sdir, state, "warn", f"could not start delivery process: {e!r}")
    return 0 if reason in ("user_stop", "duration_reached", "completed") else 1


def write_qos_overrides(sdir: Path, topics: list[dict]) -> Path | None:
    """Pin the subscription QoS to what the publisher offered when `record` ran its preflight.

    Why: `ros2 bag record` adapts its QoS from the publishers it knows *at the moment it subscribes*. In a fresh process that
    graph can still be empty (endpoint discovery lags topic discovery), the recorder then subscribes RELIABLE/VOLATILE and
    later logs "offering incompatible QoS. No messages will be sent": a BEST_EFFORT stream (IMU) or a latched TRANSIENT_LOCAL one
    (/tf_static) is recorded with 0 messages. Observed in simulator runs (imu 0 msgs; tf_static 0 msgs). Only the two policies
    that can make a subscription incompatible are overridden; depth/history stay rosbag2's defaults."""
    lines = []
    for t in topics:
        q = (t.get("offered_qos") or "").split(",")
        if len(q) != 1 or "/" not in q[0]:
            continue                                  # unknown or mixed publishers: leave to rosbag2's own adaptation
        rel, dur = q[0].split("/", 1)
        o = {}
        if rel == "best_effort":
            o["reliability"] = "best_effort"
        if dur == "transient_local":
            o["durability"] = "transient_local"
        if o:
            lines.append(f"{t['name']}:")
            o.update(history="keep_last", depth=10 if "reliability" in o else 1)      # rosbag2 rejects an override without history+depth
            lines += [f"  {k}: {v}" for k, v in o.items()]
    if not lines:
        return None
    p = sdir / "qos_overrides.yaml"
    p.write_text("\n".join(lines) + "\n")
    return p


def _read1(path: str) -> str | None:
    try:
        return Path(path).read_text().strip()
    except OSError:
        return None


def _read1_cmd(cmd: list[str]) -> str | None:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=5).stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def _finalize(sdir: Path, state: dict, reason: str, rc: int | None):
    from .inspect_cmd import finalize_manifest
    ok = reason in ("user_stop", "duration_reached", "completed")
    status = "complete" if ok else "stopped_abnormal"
    try:
        finalize_manifest(sdir, status, reason, rc, state.get("events", []))
    except Exception as e:  # keep the state file honest even if manifest finalize fails
        _event(sdir, state, "error", f"manifest finalize failed: {e!r}")
        status = "finalize_failed"
    if state.get("failure"):       # keep the evidence in the manifest too (the console/inspect read both files)
        try:
            from .session import MANIFEST as _M
            m = read_json(sdir / _M, {})
            m["recorder_failure"] = state["failure"] | {"stderr_tail": state.get("recorder_stderr_tail", [])}
            write_json(sdir / _M, m)
        except Exception as e:
            _event(sdir, state, "warn", f"could not add recorder_failure to manifest: {e!r}")
    state.update(status=status, stop_reason=reason, ended_utc=utc_now(), child_rc=rc)
    write_json(sdir / STATE, state)


# --------------------------------------------------------------------------- stop
def stop(args) -> int:
    root = data_root(args.root)
    sdir = resolve_session(root, args.session)
    if sdir is None:
        print("no session found", file=sys.stderr)
        return 2
    st = read_json(sdir / STATE, {})
    pid = st.get("supervisor_pid")
    if st.get("status") in ("complete", "stopped_abnormal", "finalize_failed"):
        print(f"session {sdir.name} already ended: {st['status']} ({st.get('stop_reason')})")
        return 0
    if not pid_alive(pid):
        print(f"session {sdir.name}: supervisor (pid {pid}) is not running but session was never finalized "
              f"(crash/kill). Run: insight-capture inspect {sdir} --repair", file=sys.stderr)
        return 3
    os.kill(pid, signal.SIGTERM)
    deadline = time.time() + args.timeout
    while time.time() < deadline and pid_alive(pid):
        time.sleep(0.2)
    if pid_alive(pid):
        print(f"supervisor still running after {args.timeout}s", file=sys.stderr)
        return 1
    st = read_json(sdir / STATE, {})
    print(f"stopped: {sdir}\n  status={st.get('status')} reason={st.get('stop_reason')}")
    if st.get("status") == "complete":
        print("  quality_report.json / SHA256SUMS are being generated by a background process (see delivery.json; check with: insight-capture deliver --verify)")
    return 0 if st.get("status") == "complete" else 1
