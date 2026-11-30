"""Cheap structural validation of raw CDR messages (no ROS import, no copies, a few struct reads per message).

A message only counts as *data* for the camera state when it passes here: a sample that is empty, truncated or does not decode
(wrong header, zero-size image, JPEG without SOI, empty TFMessage ...) must never make a topic look alive.
Returns (ok, reason); `reason` is a short machine-readable tag for logs / snapshots."""
from __future__ import annotations

import struct

IMAGE = "sensor_msgs/msg/Image"
COMPRESSED = "sensor_msgs/msg/CompressedImage"
BPP = {"mono8": 1, "8UC1": 1, "mono16": 2, "16UC1": 2, "rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "32FC1": 4}
MIN_LEN = {"sensor_msgs/msg/Imu": 300, "geometry_msgs/msg/PoseStamped": 4 + 12 + 56, "sensor_msgs/msg/CameraInfo": 200,
           "geometry_msgs/msg/PoseWithCovarianceStamped": 4 + 12 + 56 + 288}


class _Cdr:
    """Minimal little/big-endian CDR cursor; alignment is relative to the first byte after the 4-byte encapsulation header."""

    def __init__(self, b: bytes):
        self.b, self.p = b, 4
        self.e = "<" if b[1] & 1 else ">"

    def align(self, n: int):
        self.p += (-(self.p - 4)) % n

    def u32(self) -> int:
        self.align(4)
        if self.p + 4 > len(self.b):
            raise ValueError("truncated")
        v = struct.unpack_from(self.e + "I", self.b, self.p)[0]
        self.p += 4
        return v

    def u8(self) -> int:
        if self.p + 1 > len(self.b):
            raise ValueError("truncated")
        v = self.b[self.p]
        self.p += 1
        return v

    def skip(self, n: int):
        if n < 0 or self.p + n > len(self.b):
            raise ValueError("truncated")
        self.p += n

    def string(self) -> bytes:
        n = self.u32()
        if n < 1 or self.p + n > len(self.b):
            raise ValueError("bad string")
        s = self.b[self.p:self.p + n - 1]
        self.p += n
        return s

    def header(self):
        self.skip(8)                  # stamp sec/nanosec (4-aligned already)
        self.string()                 # frame_id


def validate(msg_type: str, data: bytes | None) -> tuple[bool, str]:
    if data is None or len(data) == 0:
        return False, "empty"
    if len(data) < 8:
        return False, "too_short"
    if data[0] != 0 or data[1] not in (0, 1):
        return False, "bad_cdr_header"
    try:
        if msg_type == IMAGE:
            return _image(data)
        if msg_type == COMPRESSED:
            return _compressed(data)
        if msg_type == "tf2_msgs/msg/TFMessage":
            c = _Cdr(data)
            return (True, "ok") if c.u32() >= 1 else (False, "empty_tf")      # an empty TFMessage carries no transform
        if len(data) < MIN_LEN.get(msg_type, 8):
            return False, "truncated"
    except (ValueError, struct.error):
        return False, "decode_error"
    return True, "ok"


def _image(data: bytes) -> tuple[bool, str]:
    c = _Cdr(data)
    c.header()
    h, w = c.u32(), c.u32()
    enc = c.string().decode("ascii", "replace")
    c.u8()                                     # is_bigendian
    step = c.u32()
    n = c.u32()
    if h == 0 or w == 0:
        return False, "zero_size"
    if n == 0 or c.p + n > len(data):
        return False, "no_pixels" if n == 0 else "truncated"
    bpp = BPP.get(enc)
    if bpp is not None and step < w * bpp:
        return False, "bad_step"
    if n < step * h:
        return False, "short_data"
    return True, "ok"


def _compressed(data: bytes) -> tuple[bool, str]:
    c = _Cdr(data)
    c.header()
    fmt = c.string().decode("ascii", "replace").lower()
    n = c.u32()
    if n < 4 or c.p + n > len(data):
        return False, "no_pixels" if n < 4 else "truncated"
    magic = data[c.p:c.p + 4]
    if "jpeg" in fmt or "jpg" in fmt:
        if magic[:2] != b"\xff\xd8":
            return False, "bad_jpeg"
    elif "png" in fmt and magic != b"\x89PNG":
        return False, "bad_png"
    return True, "ok"
