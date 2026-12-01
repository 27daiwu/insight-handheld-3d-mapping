"""Mock monitor node (no ROS): synthetic frames and statistics with the monitor's public interface. For UI work and unit tests only."""
from __future__ import annotations

import math
import time

import cv2
import numpy as np

ROLES = [("stereo_left", "/camera/camera/infra1/image_rect_raw", 30), ("stereo_right", "/camera/camera/infra2/image_rect_raw", 30),
         ("rgb", "/camera/camera/color/image_rect_raw/compressed", 30), ("depth", "/camera/camera/depth/image_rect_raw", 15),
         ("imu", "/camera/camera/imu", 400), ("vio", "/camera/camera/vio_100hz", 100), ("rgb_info", "/camera/camera/color/camera_info", 30),
         ("stereo_left_info", "/camera/camera/infra1/camera_info", 30), ("stereo_right_info", "/camera/camera/infra2/camera_info", 30),
         ("tf_static", "/tf_static", None)]


class MockNode:
    mock = True

    def __init__(self, scenario: str = "ok"):
        self.scenario = scenario          # ok | disconnected | waiting | depth_slow(default behaviour: depth 13.1 Hz is always shown like the real camera)
        self.preview_enabled, self.depth_mode, self.preview_hz = True, "gray", 10.0
        self.slots, self.t0 = {}, time.time()
        self.roles = {r: {"topic": t, "type": "mock"} for r, t, _ in ROLES}

    def snapshot(self) -> dict:
        el = time.time() - self.t0
        if self.scenario == "disconnected":
            return {"t_wall_ns": time.time_ns(), "discovery": {"found": False}, "topics": [], "errors": [],
                    "preview": {"enabled": self.preview_enabled, "hz": self.preview_hz, "depth_mode": self.depth_mode, "dropped": {}}}
        topics = []
        for role, topic, nom in ROLES:
            if self.scenario == "waiting":                      # publishers discovered, no valid message yet (UI work: long topic paths in the preview cards)
                topics.append({"topic": topic, "role": role, "type": "mock", "nominal_hz": nom, "count": 0, "bytes": 0, "window_s": 10, "window_n": 0, "last_wall_ns": None,
                               "age_s": None, "status": "no_data", "static": role in ("tf_static", "rgb_info", "stereo_left_info", "stereo_right_info"), "invalid": 0})
                continue
            hz = None if nom is None else (13.1 if role == "depth" else float(nom))
            status = "ok" if nom is None or hz >= 0.9 * nom else "slow"
            topics.append({"topic": topic, "role": role, "type": "mock", "nominal_hz": nom, "count": int(el * (hz or 1)) + 1, "bytes": 0, "window_s": 10, "window_n": 100,
                           "last_wall_ns": time.time_ns(), "age_s": 0.02, "recv_rate_hz": None if hz is None else hz * 1.09, "delivered_hz": hz, "stamp_jitter_ms": 0.8,
                           "status": status})
        return {"t_wall_ns": time.time_ns(), "discovery": {"found": True, "prefix": "/camera/camera", "missing_required": [], "notes": [], "depth_publishing": True},
                "vio": {"state": "TRACKING_STATIC", "count": int(el), "since_s": round(el, 1), "last_msg_age_s": 0.4, "changes": []}, "topics": topics, "errors": [], "preview": {"enabled": self.preview_enabled, "hz": self.preview_hz, "depth_mode": self.depth_mode, "dropped": {}}}

    def render(self, role: str):
        if self.scenario == "waiting":
            from ..monitor.preview import PreviewError
            raise PreviewError("no frame yet")
        w, h = (320, 360) if role in ("stereo_left", "stereo_right", "depth") else (360, 640)
        t = time.time() - self.t0
        yy, xx = np.mgrid[0:h, 0:w]
        base = ((xx + yy * 0.5 + t * 40) % 256).astype(np.uint8)
        if role == "depth":
            img = cv2.applyColorMap(base, cv2.COLORMAP_TURBO if self.depth_mode == "turbo" else cv2.COLORMAP_BONE)
        elif role == "rgb":
            img = cv2.merge([base, np.roll(base, 60, 1), np.roll(base, 120, 0)])
        else:
            img = cv2.cvtColor(base, cv2.COLOR_GRAY2BGR)
        cx = int(w / 2 + math.sin(t) * w / 3)
        cv2.circle(img, (cx, h // 2), 24, (255, 255, 255), -1)
        cv2.putText(img, f"MOCK {role}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        return buf.tobytes(), {"kind": "mock", "width": w, "height": h}

    def last_stamps(self):
        t = int((time.time() - self.t0) * 1e9) + 5_000_000_000
        return {r: {"topic": tp, "stamp_ns": t, "age_ms": 4.0} for r, tp, nom in ROLES if nom}

    def start(self): pass
    def shutdown(self): pass
    def _err(self, m): pass
