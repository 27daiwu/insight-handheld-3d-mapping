"""`insight-capture console`: Web server + read-only camera monitor in ONE process; recorder/jobs are separate detached processes."""
from __future__ import annotations

import os
import signal
import sys
import threading
import time
from pathlib import Path

from ..config import data_root
from ..monitor.main import LOOPBACK
from .server import make_console_server
from .service import ConsoleService
from .sessions import Roots


def run(args) -> int:
    if args.host not in LOOPBACK and not args.allow_remote:
        print(f"refusing to bind {args.host}: the console can start/stop recordings. Use --allow-remote to override.", file=sys.stderr)
        return 2
    try:
        os.nice(int(args.nice))
    except (OSError, ValueError):
        pass
    root = data_root(args.root)
    root.mkdir(parents=True, exist_ok=True)
    hist = [Path(p).expanduser() for p in (args.history_root or []) if p]
    if os.environ.get("INSIGHT_HISTORY_ROOTS"):
        hist += [Path(p).expanduser() for p in os.environ["INSIGHT_HISTORY_ROOTS"].split(":") if p]
    hist = [h for h in hist if h.is_dir()]
    if args.mock:
        from .mock_node import MockNode
        node = MockNode(args.mock_scenario)
    else:
        from ..monitor.ros_node import MonitorNode
        node = MonitorNode(args.profile, args.prefix, "raw", args.preview_hz, light=False)
        node.preview_enabled = not args.no_preview
        try:
            node.start()
        except Exception as e:                       # ROS unavailable: keep serving recorder/session state
            node._err(f"ROS unavailable: {e!r}")
    svc = ConsoleService(node, Roots(root, hist), args.profile)
    srv = make_console_server(node, svc, args.host, args.port)
    svc.start_watcher()
    flag = {"stop": False}

    def bye(*_):                       # handler touches NO lock (a second signal arriving inside Event.set()/Thread.start() deadlocked the main thread)
        flag["stop"] = True
    for s_ in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(s_, bye)

    def stopper():
        while not flag["stop"]:
            time.sleep(0.05)
        srv.shutdown()
    threading.Thread(target=stopper, daemon=True, name="stopper").start()
    print(f"console pid {os.getpid()} listening on http://{args.host}:{srv.server_port}/  sessions root {root}"
          f"{' (MOCK, no ROS)' if args.mock else ''}", flush=True)
    try:
        srv.serve_forever(poll_interval=0.25)
    finally:                                         # only the monitor + web die; recorders / delivery are separate sessions
        svc.stop_watcher()
        node.shutdown()
        srv.server_close()
    return 0
