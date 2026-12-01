"""insight-capture command line."""
from __future__ import annotations

import argparse
import json
import sys

from . import __version__


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="insight-capture", description="Insight 9 capture tooling (ROS 2 Humble, rosbag2)")
    p.add_argument("--version", action="version", version=__version__)
    p.add_argument("--root", help="sessions root dir (default $INSIGHT_DATA_ROOT or ~/insight_data/sessions)")
    p.add_argument("--profile", help="topic profile yaml (default capture/config/topics_v2.1.4.yaml)")
    sub = p.add_subparsers(dest="cmd", required=True)

    def common(sp):
        sp.add_argument("--prefix", help="camera topic prefix, e.g. /insight9 (default: auto-discover)")
        sp.add_argument("--firmware", help="firmware version string (no ROS interface known to read it)")
        sp.add_argument("--expect", action="append", metavar="ROLE=HZ",
                        help="configured rate to compare against, e.g. imu=200 (repeatable)")
        sp.add_argument("--min-free-gb", type=float)
        sp.add_argument("--camera-api", help="camera web API base (read-only GETs), default http://169.254.10.1; 'off' disables")
        sp.add_argument("--image-mode", choices=["raw", "compressed", "both"], default="raw")

    s = sub.add_parser("preflight", help="pre-capture checks (read-only)")
    common(s)
    s.add_argument("--probe-seconds", type=float, default=5.0, help="passive measurement window")
    s.add_argument("--clock-seconds", type=float, default=35.0,
                   help="host wall-clock step check window (>= 33 s catches a 32 s timesyncd cycle; 0 = skip)")
    s.add_argument("--json", action="store_true")

    s = sub.add_parser("record", help="start a new recording session")
    common(s)
    s.add_argument("--name", help="session name suffix")
    s.add_argument("--duration", type=float, help="auto-stop after N seconds")
    s.add_argument("--foreground", action="store_true", help="stay attached until stop/duration")
    s.add_argument("--probe-seconds", type=float, default=3.0)
    s.add_argument("--skip-preflight", action="store_true", help="skip the rate probe (discovery still runs)")
    s.add_argument("--include-extra", action="store_true", help="also record other topics under the camera prefix")
    s.add_argument("--allow-missing", action="store_true", help="record even if required topics are missing")
    s.add_argument("--force", action="store_true", help="record despite preflight FAIL")

    s = sub.add_parser("stop", help="stop the active recording gracefully")
    s.add_argument("session", nargs="?")
    s.add_argument("--timeout", type=float, default=90)

    s = sub.add_parser("inspect", help="check a session/bag (also after crashes)")
    s.add_argument("session", nargs="?", help="session id/path, 'latest' (default: active or latest)")
    s.add_argument("--json", action="store_true")
    s.add_argument("--repair", action="store_true", help="reindex bag metadata and finalize manifest after a crash")
    s.add_argument("--no-tf", action="store_true")
    s.add_argument("--no-diagnose", action="store_true", help="skip continuity/sync diagnostics")
    s.add_argument("--diagnose-out", help="write diagnostics JSON here (default: <session>/diagnostics.json)")

    s = sub.add_parser("replay", help="replay a session with ros2 bag play")
    s.add_argument("session", nargs="?")
    s.add_argument("-r", "--rate", type=float, default=1.0)
    s.add_argument("--loop", action="store_true")
    s.add_argument("--clock", action="store_true", help="publish /clock from bag time")
    s.add_argument("--start-offset", type=float)
    s.add_argument("--topics", nargs="+")
    s.add_argument("--roles", nargs="+", help="replay only these roles (rgb imu vio ...)")
    s.add_argument("--remap-prefix", help="republish camera topics under another prefix")
    s.add_argument("--dry-run", action="store_true")

    s = sub.add_parser("monitor", help="live dashboard (separate read-only process): http://127.0.0.1:8080")
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--port", type=int, default=8080)
    s.add_argument("--prefix", help="camera topic prefix (default: auto-discover from the profile)")
    s.add_argument("--preview-hz", type=float, default=10.0, help="max preview frames/s kept per image stream (statistics always see every message)")
    s.add_argument("--no-preview", action="store_true", help="start with image preview paused")
    s.add_argument("--nice", type=int, default=10)
    s.add_argument("--light", action="store_true", help="statistics only for the small topics (imu, vio, camera_info, tf): never subscribe to image/depth streams (no previews)")
    s.add_argument("--allow-remote", action="store_true", help="allow binding a non-loopback address (exposes live data)")

    s = sub.add_parser("console", help="宸镜 Insight Capture Console: Web UI (monitor + control) on http://127.0.0.1:8080; recorder stays a separate process")
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--port", type=int, default=8080)
    s.add_argument("--prefix", help="camera topic prefix (default: auto-discover)")
    s.add_argument("--preview-hz", type=float, default=10.0)
    s.add_argument("--no-preview", action="store_true")
    s.add_argument("--nice", type=int, default=10)
    s.add_argument("--allow-remote", action="store_true", help="allow a non-loopback bind (exposes recording control!)")
    s.add_argument("--history-root", action="append", help="extra READ-ONLY sessions root shown in the history (repeatable)")
    s.add_argument("--mock", action="store_true", help="no ROS: synthetic frames/statistics (UI development and tests)")
    s.add_argument("--mock-scenario", default="ok", choices=["ok", "disconnected", "waiting"])

    s = sub.add_parser("deliver", help="(re)generate quality_report.json + SHA256SUMS for a finished session, or --verify it")
    s.add_argument("session", nargs="?")
    s.add_argument("--verify", action="store_true", help="only verify SHA256SUMS and the delivery files")
    s.add_argument("--json", action="store_true")

    s = sub.add_parser("export", help="export a delivered session as a ZIP64 package: --mode full (bag + reports) or report (quality report only)")
    s.add_argument("session")
    s.add_argument("--mode", choices=["full", "report"], default="full")
    s.add_argument("--out-dir", help="default: <root>/.console/exports")
    s.add_argument("--export-id", default=None)
    s.add_argument("--json", action="store_true")

    s = sub.add_parser("extras", help="supplementary session data (markers, VIO log, reference, calibration): --verify its checksums or --derive calibration / VIO timeline from the bag")
    s.add_argument("session")
    s.add_argument("--verify", action="store_true")
    s.add_argument("--derive", action="store_true")
    s.add_argument("--json", action="store_true")

    s = sub.add_parser("reference", help="reference measurements (extras/reference): --template, --set FILE, --show, --verify")
    s.add_argument("session")
    s.add_argument("--template", action="store_true")
    s.add_argument("--set", metavar="FILE")
    s.add_argument("--show", action="store_true")
    s.add_argument("--verify", action="store_true")

    s = sub.add_parser("_derive")
    s.add_argument("session_dir")

    s = sub.add_parser("open", help="open the dataset folder in the file manager")
    s.add_argument("session", nargs="?")
    s.add_argument("--print-only", action="store_true")

    s = sub.add_parser("_deliver")
    s.add_argument("session_dir")

    s = sub.add_parser("_supervise")
    s.add_argument("session_dir")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "preflight":
        from .preflight import run_preflight, parse_expect
        rep, disc, ctx = run_preflight(args.profile, args.prefix, args.probe_seconds, args.firmware, args.root,
                                       args.min_free_gb, parse_expect(args.expect), image_mode=args.image_mode,
                                       clock_s=args.clock_seconds, camera_api=args.camera_api)
        print(json.dumps(rep.to_dict(), indent=2, default=str) if args.json else rep.render())
        return rep.exit_code
    if args.cmd == "record":
        from .recorder import start
        return start(args)
    if args.cmd == "stop":
        from .recorder import stop
        return stop(args)
    if args.cmd == "inspect":
        from .inspect_cmd import inspect
        return inspect(args)
    if args.cmd == "replay":
        from .replay import replay
        return replay(args)
    if args.cmd == "monitor":
        from .monitor.main import run
        return run(args)
    if args.cmd == "console":
        from .console.main import run
        return run(args)
    if args.cmd == "deliver":
        from .dataset import deliver_cli
        return deliver_cli(args)
    if args.cmd == "export":
        import time as _t
        from pathlib import Path as _P
        from .config import data_root
        from .export_pkg import run_cli
        from .session import resolve_session
        root = data_root(args.root)
        sdir = resolve_session(root, args.session)
        if sdir is None:
            print("no session found", file=sys.stderr)
            return 2
        eid = args.export_id or "e" + _t.strftime("%Y%m%dT%H%M%S")
        return run_cli(sdir, args.mode, _P(args.out_dir) if args.out_dir else root / ".console" / "exports", eid, args.json)
    if args.cmd == "_derive":
        from .session_meta import write_derived
        return 0 if all(v is True for k, v in write_derived(args.session_dir).items() if not k.endswith(".error")) else 1
    if args.cmd in ("extras", "reference"):
        from pathlib import Path as _P
        from .config import data_root
        from .session import resolve_session
        sdir = resolve_session(data_root(args.root), args.session)
        if sdir is None:
            print("no session found", file=sys.stderr)
            return 2
        if args.cmd == "extras":
            from . import extras
            if args.derive:
                from .session_meta import write_derived
                print(json.dumps(write_derived(sdir), indent=1))
            v = extras.verify(sdir)
            print(json.dumps(v, indent=1) if args.json or args.derive else f"{sdir.name}: extras {'OK' if v.get('ok') else 'NOT OK'} ({v.get('checked', 0)} files; mismatch={v.get('mismatch')} missing={v.get('missing')} unlisted={v.get('unlisted')})"
                  if v.get("present") else f"{sdir.name}: no extras/")
            return 0 if (v.get("ok") or not v.get("present")) else 1
        from . import markers, reference
        if args.template:
            print(reference.template(sdir.name, [m["seq"] for m in markers.read(sdir)]), end="")
            return 0
        if args.set:
            try:
                r = reference.save(sdir, _P(args.set).read_text(encoding="utf-8"))
            except ValueError as e:
                print(f"INVALID: {e}", file=sys.stderr)
                return 2
            print(f"saved reference.yaml sha256={r['sha256']}" + "".join(f"\n  warning: {w}" for w in r["warnings"]))
            return 0
        r = reference.read(sdir)
        if args.show and r.get("present"):
            print(r["text"], end="")
        print(f"reference: {'present' if r.get('present') else 'absent'}" + (f" sha256 {'OK' if r['ok'] else 'MISMATCH'} {r['sha256']}" if r.get("present") else ""), file=sys.stderr)
        return 0 if (not r.get("present") or r["ok"]) else 1
    if args.cmd == "open":
        from .dataset import open_cli
        return open_cli(args)
    if args.cmd == "_deliver":
        from .dataset import deliver_background
        return deliver_background(args.session_dir)
    if args.cmd == "_supervise":
        from .recorder import supervise
        return supervise(args.session_dir)
    return 2


if __name__ == "__main__":
    sys.exit(main())
