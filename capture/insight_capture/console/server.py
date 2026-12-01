"""HTTP layer of the console: extends the read-only monitor server (frames, preview) with the /api/console/* routes and the static UI."""
from __future__ import annotations

import json
import os
import re
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

from ..monitor import preview
from ..monitor.server import Handler as MonitorHandler
from . import CONSOLE_VERSION
from .jobs import JobError

STATIC = Path(__file__).resolve().parent / "static"
STATIC_FILES = {"/app.js": "application/javascript; charset=utf-8", "/app.css": "text/css; charset=utf-8", "/insight-ui.css": "text/css; charset=utf-8", "/insight-ui.demo.html": "text/html; charset=utf-8", "/favicon.svg": "image/svg+xml"}
LOOPBACK = ("127.0.0.1", "localhost", "::1")


class ConsoleHandler(MonitorHandler):
    server_version = "InsightConsole/1.0"
    service = None            # ConsoleService

    def _err(self, e: JobError):
        self._json({"error": str(e), "code": e.code}, e.http)

    def _stream_file(self, f: Path):
        """Download a finished export: streamed in 1 MiB chunks (a multi-GB package never sits in memory)."""
        try:
            size = f.stat().st_size
            self.send_response(200)
            self.send_header("Content-Type", "application/zip" if f.suffix == ".zip" else "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(size))
            self.send_header("Content-Disposition", f'attachment; filename="{f.name}"')
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            with open(f, "rb") as h:
                while True:
                    b = h.read(1 << 20)
                    if not b:
                        break
                    self.wfile.write(b)
        except (BrokenPipeError, ConnectionResetError):
            pass

    # ---------------------------------------------------------------------- GET
    def do_GET(self):
        if not self._host_ok():
            return self._json({"error": "bad host", "code": "bad_host"}, 403)
        u = urlparse(self.path)
        p = u.path
        try:
            if p == "/":
                html = (STATIC / "index.html").read_text(encoding="utf-8").replace("__TOKEN__", self.token)
                return self._send(200, html.encode(), "text/html; charset=utf-8")
            if p in STATIC_FILES and (STATIC / p[1:]).exists():
                return self._send(200, (STATIC / p[1:]).read_bytes(), STATIC_FILES[p])
            if p == "/api/health":
                return self._json({"ok": True, "product": "insight-console", "version": CONSOLE_VERSION, "pid": os.getpid(), "readonly_ros": True,
                                   "root": str(self.service.root), "mock": bool(getattr(self.node, "mock", False))})
            if p == "/api/console/state":
                return self._json(self.service.state())
            if p == "/api/console/exports":
                q = parse_qs(u.query)
                return self._json({"exports": self.service.exports((q.get("session") or [None])[0])})
            if p == "/api/console/export/download":
                f = self.service.export_file((parse_qs(u.query).get("name") or [""])[0])
                if f is None:
                    return self._json({"error": "not found", "code": "not_found"}, 404)
                return self._stream_file(f)
            m = re.fullmatch(r"/api/console/session/([^/]+)/reference", p)
            if m:
                return self._json(self.service.reference_get(unquote(m.group(1))))
            if p == "/api/console/sessions":
                return self._json({"sessions": self.service.sessions()})
            if p == "/api/console/token":
                return self._json({"token": self.token})                     # same-origin only: a cross-origin page cannot read this response
            if p == "/api/console/log":
                q = parse_qs(u.query)
                since, lim = int((q.get("after") or ["0"])[0]), max(1, min(int((q.get("limit") or ["100"])[0]), 1000))
                evs = self.service.events.read(since, lim)
                return self._json({"events": evs, "last_seq": self.service.events.seq})
            if p == "/api/console/log/full":
                lines = [f"{e['t'][:23].replace('T', ' ')}Z [{e['level']:5}] {e['src']}: {e['msg']}" + (f"  <{e['session']}>" if e.get("session") else "")
                         for e in self.service.events.read(0, 20000)]
                return self._send(200, ("\n".join(lines) + "\n").encode(), "text/plain; charset=utf-8")
            if p == "/api/console/jobs":
                return self._json({"jobs": [self.service.jobs.public(j) for j in self.service.jobs.list(30)]})
            m = re.fullmatch(r"/api/console/jobs/([^/]+)", p)
            if m:
                j = self.service.jobs.get(m.group(1))
                return self._json(self.service.jobs.public(j, full=True)) if j else self._json({"error": "no such job", "code": "not_found"}, 404)
            m = re.fullmatch(r"/api/console/session/([^/]+)", p)
            if m:
                return self._json(self.service.session_detail(unquote(m.group(1))))
            m = re.fullmatch(r"/api/console/session/([^/]+)/log", p)
            if m:
                q = parse_qs(u.query)
                txt = self.service.log_text(unquote(m.group(1)), (q.get("name") or ["recorder"])[0], int((q.get("tail") or ["300"])[0]))
                return self._send(200, txt.encode(), "text/plain; charset=utf-8")
            m = re.fullmatch(r"/api/console/session/([^/]+)/file/(quality_report\.json|delivery\.json|manifest\.json|session\.json)", p)
            if m:
                found = self.service.roots.find(unquote(m.group(1)))
                f = found[0] / m.group(2) if found else None
                if not f or not f.is_file():
                    return self._json({"error": "not found", "code": "not_found"}, 404)
                return self._send(200, f.read_bytes(), "application/json; charset=utf-8")
        except JobError as e:
            return self._err(e)
        except ValueError as e:                      # int()/float() of a query parameter
            return self._json({"error": f"bad request: {e}", "code": "bad_request"}, 400)
        except Exception as e:                       # console bug: report, never crash the server thread
            return self._json({"error": repr(e), "code": "internal"}, 500)
        return super().do_GET()

    # ---------------------------------------------------------------------- POST
    def do_POST(self):
        if not self._host_ok():
            return self._json({"error": "bad host", "code": "bad_host"}, 403)
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        if n > 65536:
            return self._json({"error": "body too large", "code": "bad_request"}, 413)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
            if not isinstance(body, dict):
                raise ValueError
        except ValueError:
            return self._json({"error": "bad json", "code": "bad_request"}, 400)
        origin = self.headers.get("Origin")
        if self.headers.get("X-Monitor-Token") != self.token or (origin and urlparse(origin).hostname not in LOOPBACK):
            return self._json({"error": "forbidden", "code": "forbidden"}, 403)
        svc, node = self.service, self.node
        try:
            if u.path == "/api/preview":
                if "enabled" in body:
                    node.preview_enabled = bool(body["enabled"])
                    if not node.preview_enabled:
                        for s in node.slots.values():
                            s.clear()
                if body.get("depth_mode") in ("gray", "turbo"):
                    node.depth_mode = body["depth_mode"]
                if "hz" in body:
                    node.preview_hz = max(0.5, min(30.0, float(body["hz"])))
                return self._json({"enabled": node.preview_enabled, "depth_mode": node.depth_mode, "hz": node.preview_hz})
            routes = {"/api/console/preflight": svc.preflight, "/api/console/record": svc.record, "/api/console/stop": svc.stop,
                      "/api/console/deliver": svc.deliver, "/api/console/verify": svc.verify, "/api/console/inspect": svc.inspect,
                      "/api/console/repair": svc.repair, "/api/console/ack": svc.ack, "/api/console/settings": svc.set_settings,
                      "/api/console/export": svc.export_start, "/api/console/marker": svc.marker, "/api/console/reference": svc.reference_save, "/api/console/export/cancel": svc.export_cancel}
            if u.path in routes:
                r = routes[u.path](body)
                return self._json({"ok": True, "job": r} if u.path not in ("/api/console/ack", "/api/console/settings", "/api/console/export/cancel", "/api/console/marker", "/api/console/reference") else r)
            if u.path == "/api/console/open":
                r = svc.open_dir(body)
                return self._json(r, 200 if r.get("ok") else 200)
        except JobError as e:
            return self._err(e)
        except (TypeError, ValueError) as e:
            return self._json({"error": f"bad request: {e}", "code": "bad_request"}, 400)
        except Exception as e:
            return self._json({"error": repr(e), "code": "internal"}, 500)
        return self._json({"error": "not found", "code": "not_found"}, 404)

    # frames: mock node renders its own JPEGs
    def _frame(self, role, q):
        if getattr(self.node, "mock", False):
            if role not in ("stereo_left", "stereo_right", "rgb", "depth"):
                return self._json({"error": "bad role"}, 404)
            if not self.node.preview_enabled:
                return self._send(200, preview.placeholder("preview paused"), "image/jpeg", {"X-Preview": "paused"})
            if getattr(self.node, "scenario", "ok") in ("disconnected", "waiting"):
                return self._send(200, preview.placeholder("no frame yet"), "image/jpeg", {"X-Preview": "none"})
            jpg, info = self.node.render(role)
            return self._send(200, jpg, "image/jpeg", {"X-Frame-Seq": str(int(time.time() * 10)), "X-Frame-Age-S": "0.05", "X-Preview-Info": json.dumps(info)})
        return super()._frame(role, q)


def _persistent_token(root: Path) -> str:
    """Stable across console restarts: an already-open browser page keeps working after a restart (a random per-process token made every POST fail with 403)."""
    f = Path(root) / ".console" / "token"
    try:
        t = f.read_text().strip()
        if re.fullmatch(r"[0-9a-f]{16,64}", t):
            return t
    except OSError:
        pass
    t = os.urandom(12).hex()
    try:
        f.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(f, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, "w") as h:
            h.write(t)
    except OSError:
        pass
    return t


def make_console_server(node, service, host="127.0.0.1", port=8080):
    ConsoleHandler.node, ConsoleHandler.service, ConsoleHandler.root = node, service, service.root
    ConsoleHandler.view = service.view
    ConsoleHandler.token = os.environ.get("INSIGHT_CONSOLE_TOKEN") or _persistent_token(service.root)
    return ThreadingHTTPServer((host, port), ConsoleHandler)
