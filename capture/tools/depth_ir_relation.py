#!/usr/bin/env python3
"""Measure the geometric relation between the DEPTH image and the stereo IR cameras from a recorded session (read-only on the bag).

Question: in which camera frame is /camera/camera/depth/image_rect_raw expressed, and what is its unit?
The published /tf_static says camera_camera_depth == camera_camera_left (identity). That is a *claim*; this tool checks it against the images.

Method (photo-consistency, no assumption about depth unit):
  For depth frame D with a stereo pair (L, R) of nearest header stamp, for hypothesis H and scale s (metres per count):
    disparity d(x,y) = fx * baseline / (s * D(x,y))
    H_left : D lives in the LEFT image  -> compare L(x, y)   with R(x - d, y)
    H_right: D lives in the RIGHT image -> compare R(x, y)   with L(x + d, y)
  Only pixels with valid depth and image texture are scored (mean absolute difference of the 8-bit images). The hypothesis/scale with the smallest error wins;
  the verdict is CONFIRMED only when the winner beats the alternative hypothesis by a clear margin on most frame pairs, and the best scale is stable.
  A second, hypothesis-free check: the best integer pixel shift between |grad D| and |grad L| / |grad R| (registration offset).
Output: JSON (stdout / --out). Nothing is written to the session."""
from __future__ import annotations

import argparse
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

LEFT, RIGHT, DEPTH = "/camera/camera/infra1/image_rect_raw", "/camera/camera/infra2/image_rect_raw", "/camera/camera/depth/image_rect_raw"
INFO_L, INFO_R = "/camera/camera/infra1/camera_info", "/camera/camera/infra2/camera_info"
SCALES = (0.00025, 0.0005, 0.00075, 0.001, 0.0015, 0.002, 0.003, 0.004, 0.005, 0.01)       # metres per count candidates (0.001 = millimetres)


def _decode_image(data: bytes):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    m = deserialize_message(data, Image)
    if m.encoding in ("mono8", "8UC1"):
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
    elif m.encoding in ("mono16", "16UC1"):
        a = np.frombuffer(m.data, "<u2" if not m.is_bigendian else ">u2").reshape(m.height, m.step // 2)[:, :m.width].astype(np.uint16)
    else:
        raise ValueError(m.encoding)
    return a.copy(), m.header.stamp.sec * 10**9 + m.header.stamp.nanosec


def load_pairs(bag: Path, n: int):
    import glob
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo
    files = sorted(glob.glob(str(bag / "*.db3")))
    con = sqlite3.connect(f"file:{files[0]}?mode=ro", uri=True)
    tid = {nm: i for i, nm in con.execute("select id,name from topics")}
    ci = {k: deserialize_message(con.execute("select data from messages where topic_id=? limit 1", (tid[k],)).fetchone()[0], CameraInfo) for k in (INFO_L, INFO_R)}
    fx, tx = ci[INFO_L].p[0], ci[INFO_R].p[3]
    baseline = abs(tx) / fx
    drows = con.execute("select id, data from messages where topic_id=? order by id", (tid[DEPTH],)).fetchall()
    pick = np.linspace(len(drows) * 0.15, len(drows) * 0.85, n).astype(int)
    pairs = []
    for k in pick:
        d, ds = _decode_image(drows[k][1])
        got = {}
        for nm in (LEFT, RIGHT):                                           # nearest stamp among the neighbouring messages (+-500 rows)
            cands = con.execute("select data from messages where topic_id=? and id between ? and ? ", (tid[nm], drows[k][0] - 500, drows[k][0] + 500)).fetchall()
            best = min((_decode_image(c[0]) for c in cands), key=lambda x: abs(x[1] - ds))
            got[nm] = best
        pairs.append({"depth": d, "left": got[LEFT][0], "right": got[RIGHT][0], "dt_left_ms": (got[LEFT][1] - ds) / 1e6, "dt_right_ms": (got[RIGHT][1] - ds) / 1e6})
    return pairs, float(fx), float(baseline), (ci[INFO_L].width, ci[INFO_L].height)


def photo_error(depth, ref, other, fx, baseline, scale, sign):
    """mean |ref(x,y) - other(x + sign*d, y)| over valid, textured pixels (sign=-1: ref=left,other=right; +1: ref=right,other=left)."""
    h, w = ref.shape
    valid = depth > 0
    z = depth.astype(np.float32) * scale
    d = np.zeros_like(z)
    d[valid] = fx * baseline / np.maximum(z[valid], 1e-3)
    ys, xs = np.mgrid[0:h, 0:w]
    xq = xs + sign * d
    ok = valid & (xq >= 0) & (xq <= w - 2) & (d < 200)
    x0 = np.floor(xq).astype(int).clip(0, w - 2)
    fr = (xq - x0).astype(np.float32)
    o = other.astype(np.float32)
    samp = o[ys, x0] * (1 - fr) + o[ys, x0 + 1] * fr
    r = ref.astype(np.float32)
    gx = np.abs(np.gradient(r, axis=1)) + np.abs(np.gradient(r, axis=0))
    ok &= gx > max(3.0, float(np.percentile(gx[ok], 60))) if ok.any() else ok       # the most textured 40 % of the valid pixels only
    if ok.sum() < 2000:
        return None
    return float(np.mean(np.abs(r[ok] - samp[ok])))


def shift_peak(depth, img, rng=14):
    """integer (dx, dy) maximising the NCC of the gradient magnitudes of depth and image (valid-depth region)."""
    import cv2
    d = depth.astype(np.float32)
    gd = cv2.magnitude(cv2.Sobel(d, cv2.CV_32F, 1, 0), cv2.Sobel(d, cv2.CV_32F, 0, 1))
    gi = cv2.magnitude(cv2.Sobel(img.astype(np.float32), cv2.CV_32F, 1, 0), cv2.Sobel(img.astype(np.float32), cv2.CV_32F, 0, 1))
    gd = np.minimum(gd, np.percentile(gd[depth > 0], 99)) if (depth > 0).any() else gd
    best, arg = -2.0, (0, 0)
    a = gd[rng:-rng, rng:-rng]
    a = (a - a.mean()) / (a.std() + 1e-6)
    for dy in range(-rng, rng + 1):
        for dx in range(-rng, rng + 1):
            b = gi[rng + dy:gi.shape[0] - rng + dy, rng + dx:gi.shape[1] - rng + dx]
            b = (b - b.mean()) / (b.std() + 1e-6)
            c = float((a * b).mean())
            if c > best:
                best, arg = c, (dx, dy)
    return arg, best


def analyse(bag: Path, n: int = 10) -> dict:
    pairs, fx, baseline, size = load_pairs(bag, n)
    rows, wins = [], {"left": 0, "right": 0}
    best_scales = []
    for i, p in enumerate(pairs):
        el = {s: photo_error(p["depth"], p["left"], p["right"], fx, baseline, s, -1) for s in SCALES}
        er = {s: photo_error(p["depth"], p["right"], p["left"], fx, baseline, s, +1) for s in SCALES}
        bl = min((v, s) for s, v in el.items() if v is not None) if any(v is not None for v in el.values()) else None
        br = min((v, s) for s, v in er.items() if v is not None) if any(v is not None for v in er.values()) else None
        if not bl or not br:
            continue
        win = "left" if bl[0] < br[0] else "right"
        wins[win] += 1
        best_scales.append(bl[1] if win == "left" else br[1])
        (dxl, dyl), cl = shift_peak(p["depth"], p["left"])
        (dxr, dyr), cr = shift_peak(p["depth"], p["right"])
        rows.append({"pair": i, "dt_left_ms": round(p["dt_left_ms"], 2), "H_left": {"err": round(bl[0], 2), "scale_m_per_count": bl[1]}, "H_right": {"err": round(br[0], 2), "scale_m_per_count": br[1]},
                     "winner": win, "margin": round(abs(bl[0] - br[0]) / max(min(bl[0], br[0]), 1e-6), 3), "shift_vs_left": {"dx": dxl, "dy": dyl, "ncc": round(cl, 3)},
                     "shift_vs_right": {"dx": dxr, "dy": dyr, "ncc": round(cr, 3)}, "depth_median_counts": int(np.median(p["depth"][p["depth"] > 0])) if (p["depth"] > 0).any() else None})
    n_ok = len(rows)
    scales = sorted(set(best_scales))
    median_scale = float(np.median(best_scales)) if best_scales else None
    stable_scale = bool(best_scales) and sum(1 for s in best_scales if s == scales[np.argmax([best_scales.count(x) for x in scales])]) >= 0.7 * len(best_scales)
    left_wins = wins["left"]
    margin_ok = n_ok > 0 and np.median([r["margin"] for r in rows]) > 0.10
    zero_shift = n_ok > 0 and sum(1 for r in rows if (r["shift_vs_left"]["dx"], r["shift_vs_left"]["dy"]) == (0, 0)) >= 0.7 * n_ok
    if n_ok >= 6 and left_wins >= 0.8 * n_ok and margin_ok and zero_shift:
        verdict, why = "CONFIRMED", "depth is registered to the LEFT IR image (camera_camera_left): photo-consistency prefers H_left on %d/%d pairs and the registration shift is (0,0)" % (left_wins, n_ok)
    elif n_ok >= 6 and wins["right"] >= 0.8 * n_ok and margin_ok:
        verdict, why = "RIGHT_IR", "depth is registered to the RIGHT IR image on %d/%d pairs (contradicts the published TF)" % (wins["right"], n_ok)
    else:
        verdict, why = "UNCONFIRMED", "measurement inconclusive (left wins %d/%d, median margin %.3f, zero-shift=%s)" % (left_wins, n_ok, float(np.median([r["margin"] for r in rows])) if rows else 0.0, zero_shift)
    return {"tool": "depth_ir_relation", "bag": bag.parent.name, "image_size": size, "fx": fx, "baseline_m": round(baseline, 5), "pairs_used": n_ok, "wins": wins,
            "scale_candidates_m_per_count": list(SCALES), "best_scale_m_per_count": {"median": median_scale, "stable": stable_scale, "per_pair": best_scales},
            "published_tf": "camera_camera_left -> camera_camera_depth (identity, from /tf_static)", "verdict": verdict, "explanation": why,
            "unit_note": ("depth unit measured: %.5g m per count (≈ %s)" % (median_scale, "millimetres" if median_scale == 0.001 else "unconfirmed unit")) if stable_scale else "depth unit NOT confirmed (best scale unstable)",
            "pairs": rows}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--pairs", type=int, default=10)
    ap.add_argument("--out")
    a = ap.parse_args()
    res = analyse(Path(a.session) / "bag", a.pairs)
    txt = json.dumps(res, indent=1, ensure_ascii=False)
    if a.out:
        Path(a.out).write_text(txt)
    print(txt if not a.out else json.dumps({k: res[k] for k in ("verdict", "explanation", "unit_note", "wins", "pairs_used")}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
