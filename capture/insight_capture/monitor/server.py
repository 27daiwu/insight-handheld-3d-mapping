"""Local HTTP server (stdlib only). Binds 127.0.0.1 by default; mutating endpoints are limited to preview controls and 'open dataset folder'."""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from . import preview
from . import dashboard_html
from .recorder_view import RecorderView
from ..sysinfo import open_folder_command

# bounded render cache: one rendered JPEG per (role, seq, mode); the renderer runs at most once per frame, not per browser
_cache: dict = {}
_cache_lock = threading.Lock()


class Handler(BaseHTTPRequestHandler):
    node = None            # MonitorNode
    view: RecorderView = None
    root: Path = None
    token = None
    server_version = "InsightMonitor/0.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body: bytes, ctype="application/json", extra=None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass                                              # browser closed: nobody else is affected

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, default=str).encode())

    def _host_ok(self) -> bool:
        host = (self.headers.get("Host") or "").rsplit(":", 1)[0].strip("[]")
        return host in ("127.0.0.1", "localhost", "::1")

    def do_GET(self):
        if not self._host_ok():
            return self._json({"error": "bad host"}, 403)
        u = urlparse(self.path)
        try:
            if u.path == "/":
                self._send(200, dashboard_html.render(self.token).encode(), "text/html; charset=utf-8")
            elif u.path == "/api/stats":
                self._json({**self.node.snapshot(), "recorder": self.view.status()})
            elif u.path.startswith("/api/frame/"):
                self._frame(u.path.rsplit("/", 1)[1], parse_qs(u.query))
            elif u.path == "/api/health":
                self._json({"ok": True, "pid": os.getpid(), "readonly_ros": True})
            else:
                self._json({"error": "not found"}, 404)
        except Exception as e:
            self._json({"error": repr(e)}, 500)              # an error here is a monitor error only

    def do_POST(self):
        if not self._host_ok():
            return self._json({"error": "bad host"}, 403)
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._json({"error": "bad json"}, 400)
        if self.headers.get("X-Monitor-Token") != self.token or (self.headers.get("Origin") and urlparse(self.headers["Origin"]).hostname not in ("127.0.0.1", "localhost")):
            return self._json({"error": "forbidden"}, 403)      # blocks drive-by POSTs from other web pages
        if u.path == "/api/preview":
            if "enabled" in body:
                self.node.preview_enabled = bool(body["enabled"])
                if not self.node.preview_enabled:
                    for s in self.node.slots.values():
                        s.clear()
            if body.get("depth_mode") in ("gray", "turbo"):
                self.node.depth_mode = body["depth_mode"]
            if "hz" in body:
                self.node.preview_hz = max(0.5, min(30.0, float(body["hz"])))
            return self._json({"enabled": self.node.preview_enabled, "depth_mode": self.node.depth_mode, "hz": self.node.preview_hz})
        if u.path == "/api/open_dataset":
            rv = self.view.status().get("session")
            if not rv:
                return self._json({"error": "no session"}, 404)
            path = rv["path"]
            cmd = open_folder_command(path)
            if cmd is None:
                return self._json({"error": "no opener available", "path": path}, 501)
            subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return self._json({"opened": path, "cmd": cmd[0]})
        self._json({"error": "not found"}, 404)

    def _frame(self, role, q):
        if role not in ("stereo_left", "stereo_right", "rgb", "depth"):
            return self._json({"error": "bad role"}, 404)
        if not self.node.preview_enabled:
            return self._send(200, preview.placeholder("preview paused"), "image/jpeg", {"X-Preview": "paused"})
        slot = self.node.slots.get(role)
        item = slot.get() if slot else None
        if item is None:
            return self._send(200, preview.placeholder("no frame yet"), "image/jpeg", {"X-Preview": "none"})
        seq, data, wall, stamp = item
        mode = self.node.depth_mode if role == "depth" else "-"
        key = (role, seq, mode)
        with _cache_lock:
            hit = _cache.get(role)
            if hit and hit[0] == key:
                jpg, info = hit[1], hit[2]
            else:
                hit = None
        if not hit:
            typ = self.node.roles[role]["type"]
            try:
                jpg, info = preview.render_image(data, typ, mode if role == "depth" else "gray")
            except preview.PreviewError as e:
                return self._send(200, preview.placeholder(str(e)), "image/jpeg", {"X-Preview": "error"})
            with _cache_lock:
                _cache[role] = (key, jpg, info)
        age = (time.time_ns() - wall) / 1e9
        self._send(200, jpg, "image/jpeg", {"X-Frame-Seq": str(seq), "X-Frame-Age-S": f"{age:.3f}", "X-Preview-Info": json.dumps(info)})


def make_server(node, root: Path, host="127.0.0.1", port=8080):
    Handler.node, Handler.root = node, Path(root)
    Handler.view = RecorderView(root)
    Handler.token = os.urandom(8).hex()
    return ThreadingHTTPServer((host, port), Handler)
