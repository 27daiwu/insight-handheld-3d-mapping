"""`insight-capture monitor`: independent process. Failure to talk to ROS never stops the web server; nothing here touches the recorder."""
from __future__ import annotations

import os
import signal
import sys
import threading

from ..config import data_root
from .ros_node import MonitorNode
from .server import make_server

LOOPBACK = ("127.0.0.1", "localhost", "::1")


def run(args) -> int:
    if args.host not in LOOPBACK and not args.allow_remote:
        print(f"refusing to bind {args.host}: the dashboard shows live data and can open folders. Use --allow-remote to override.", file=sys.stderr)
        return 2
    try:
        os.nice(int(args.nice))                       # lower priority than the recorder; harmless if not permitted
    except (OSError, ValueError):
        pass
    node = MonitorNode(args.profile, args.prefix, "raw", args.preview_hz, light=args.light)
    node.preview_enabled = not args.no_preview
    try:
        node.start()
    except Exception as e:                            # e.g. rclpy unavailable: still serve recorder/disk status
        node._err(f"ROS unavailable: {e!r}")
    srv = make_server(node, data_root(args.root), args.host, args.port)
    stop = threading.Event()

    def bye(*_):
        stop.set()
        threading.Thread(target=srv.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, bye)
    signal.signal(signal.SIGHUP, bye)          # closing the terminal must also leave DDS cleanly (a hard kill perturbs publishers for ~25 s)
    signal.signal(signal.SIGINT, bye)
    print(f"monitor pid {os.getpid()} listening on http://{args.host}:{srv.server_port}/  (read-only ROS subscriptions; sessions root {data_root(args.root)})", flush=True)
    try:
        srv.serve_forever(poll_interval=0.25)
    finally:
        node.shutdown()
        srv.server_close()
    return 0
