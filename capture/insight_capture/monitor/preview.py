"""Preview rendering (display only - never written to a dataset, never replaces the raw bag).

* mono8 -> JPEG; RGB JPEG -> passed through untouched (no decode); mono16 depth -> normalised 8-bit gray or colormap.
* Depth: the unit is UNVERIFIED (DATA_CONTRACT: [?]) and 0 / 65535 semantics are unknown, so the preview makes no metric claim:
  the scale is the frame's own p1..p99 of raw counts over ALL pixels (no pixel is assumed invalid). The range is returned for display."""
from __future__ import annotations

import time

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image

from ..stats import jpeg_size

JPEG_Q = 70
MONO8 = {"mono8", "8UC1"}
MONO16 = {"mono16", "16UC1"}


class PreviewError(Exception):
    pass


def _img(data: bytes) -> Image:
    return deserialize_message(data, Image)


def _encode(a: np.ndarray, max_w: int | None) -> bytes:
    if max_w and a.shape[1] > max_w:
        a = cv2.resize(a, (max_w, max(1, round(a.shape[0] * max_w / a.shape[1]))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", a, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
    if not ok:
        raise PreviewError("jpeg encode failed")
    return buf.tobytes()


def render_image(data: bytes, msg_type: str, mode: str = "gray", max_w: int | None = 480) -> tuple[bytes, dict]:
    """-> (jpeg bytes, info). mode only matters for 16-bit images: 'gray' | 'turbo'."""
    t0 = time.perf_counter()
    if msg_type == "sensor_msgs/msg/CompressedImage":
        m = deserialize_message(data, CompressedImage)
        b = bytes(m.data)
        if not str(m.format).lower().startswith("jpeg") or b[:2] != b"\xff\xd8":
            raise PreviewError(f"unsupported compressed format {m.format!r}")
        wh = jpeg_size(b)
        return b, {"kind": "jpeg-passthrough", "width": wh[0] if wh else None, "height": wh[1] if wh else None, "bytes": len(b),
                   "render_ms": round((time.perf_counter() - t0) * 1e3, 2)}
    if msg_type != "sensor_msgs/msg/Image":
        raise PreviewError(f"no preview for {msg_type}")
    m = _img(data)
    h, w, enc = m.height, m.width, m.encoding
    if enc in MONO8:
        a = np.frombuffer(m.data, np.uint8).reshape(h, m.step)[:, :w]
        info = {"kind": "mono8"}
    elif enc in MONO16:
        dt = ">u2" if m.is_bigendian else "<u2"
        raw = np.frombuffer(m.data, dt).reshape(h, m.step // 2)[:, :w].astype(np.uint16, copy=False)
        sample = raw[::4, ::4]
        p1, p99 = np.percentile(sample, (1, 99))
        span = max(float(p99 - p1), 1.0)
        u8 = np.clip((raw.astype(np.float32) - p1) * (255.0 / span), 0, 255).astype(np.uint8)
        a = cv2.applyColorMap(u8, cv2.COLORMAP_TURBO) if mode == "turbo" else u8
        info = {"kind": "mono16", "mode": mode, "range_raw_counts": [int(p1), int(p99)], "range_note": "relative p1-p99 of this frame; unit unverified"}
    elif enc in ("rgb8", "bgr8"):
        a = np.frombuffer(m.data, np.uint8).reshape(h, m.step)[:, : w * 3].reshape(h, w, 3)
        a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if enc == "rgb8" else a
        info = {"kind": enc}
    else:
        raise PreviewError(f"unsupported encoding {enc!r}")      # never guess
    jpg = _encode(a, max_w)
    info.update({"width": w, "height": h, "bytes": len(jpg), "render_ms": round((time.perf_counter() - t0) * 1e3, 2)})
    return jpg, info


def placeholder(text: str, w: int = 320, h: int = 240) -> bytes:
    a = np.full((h, w, 3), 40, np.uint8)
    cv2.putText(a, text[:40], (10, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)
    return _encode(a, None)
