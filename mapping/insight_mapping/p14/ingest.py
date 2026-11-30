"""P1.4 A — one-pass ingest of a capture Session: integrity checks + robust extraction.

Reads the raw bag strictly read-only (SQLite3 immutable URI / MCAP file read), counts per topic
empty payloads and decode failures instead of aborting, and writes the `extracted/` layout used by
`insight_mapping.extract.Extracted` (RGB kept as the original JPEG bytes, depth uint16 mm PNG, IR PNG).

usage: python -m insight_mapping.p14.ingest <raw_session_dir> <work_dir> [--no-right] [--no-sha]
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import time
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import yaml

from .. import bagio, se3
from ..calib import CameraModel, TFTree
from . import bagraw

TOPICS = {  # Insight 9 fw 2.1.5 names (capture DATA_CONTRACT v0.3 §5.2); overridable with --topics yaml
    "rgb": "/camera/camera/color/image_rect_raw/compressed",
    "left": "/camera/camera/infra1/image_rect_raw",
    "right": "/camera/camera/infra2/image_rect_raw",
    "depth": "/camera/camera/depth/image_rect_raw",
    "imu": "/camera/camera/imu",
    "vio_100hz": "/camera/camera/vio_100hz",
    "vio_image": "/camera/camera/vio_image",
    "vio_image_cov": "/camera/camera/vio_image_cov",
    "vio_status": "/camera/camera/vio_status",
    "rgb_info": "/camera/camera/color/camera_info",
    "left_info": "/camera/camera/infra1/camera_info",
    "right_info": "/camera/camera/infra2/camera_info",
    "tf_static": "/tf_static",
    "tf": "/tf",
}
IMAGES = ("rgb", "depth", "left", "right")


def sha256_check(raw: Path) -> dict:
    p = raw / "SHA256SUMS"
    if not p.exists():
        return {"ok": None, "note": "no SHA256SUMS"}
    bad, files, t0 = [], 0, time.time()
    for ln in p.read_text().splitlines():
        if not ln.strip():
            continue
        h, rel = ln.split(None, 1); rel = rel.strip().lstrip("*")
        f = hashlib.sha256()
        try:
            with open(raw / rel, "rb") as fh:
                for ch in iter(lambda: fh.read(1 << 24), b""):
                    f.update(ch)
        except FileNotFoundError:
            bad.append(rel + " (missing)"); continue
        files += 1
        if f.hexdigest() != h:
            bad.append(rel)
    listed = {ln.split(None, 1)[1].strip().lstrip("*") for ln in p.read_text().splitlines() if ln.strip()}
    unlisted = sorted(str(x.relative_to(raw)) for x in raw.rglob("*") if x.is_file() and str(x.relative_to(raw)) not in listed
                      and x.name != "SHA256SUMS")
    return {"ok": not bad, "files": files, "mismatch": bad, "unlisted_files": unlisted, "seconds": round(time.time() - t0, 1)}


def snapshot(raw: Path) -> dict:
    return {str(x.relative_to(raw)): [x.stat().st_size, x.stat().st_mtime_ns] for x in sorted(raw.rglob("*")) if x.is_file()}


def _stamp(msg):
    return bagio.stamp_to_ns(msg.header.stamp)


def ingest(raw_dir, work_dir, write_right=True, check_sha=True, topics=None, log=print) -> dict:
    raw = Path(raw_dir).resolve(); work = Path(work_dir); out = work / "extracted"
    out.mkdir(parents=True, exist_ok=True)
    tp = dict(TOPICS, **(topics or {}))
    rep = {"raw_dir": str(raw), "session_id": raw.name}
    snap0 = snapshot(raw)
    if check_sha:
        rep["sha256"] = sha256_check(raw); log(f"sha256: {rep['sha256']}")
    storage, files, meta = bagraw.bag_files(raw / "bag")
    rep["storage"] = {"identifier": storage, "files": [f.name for f in files], "bytes": sum(f.stat().st_size for f in files),
                      "metadata_yaml": bool(meta)}
    table = bagraw.topic_table(raw / "bag")
    meta_cnt = {t["topic_metadata"]["name"]: int(t["message_count"]) for t in meta.get("topics_with_message_count", [])}
    rep["topics_in_bag"] = {k: dict(v, metadata_count=meta_cnt.get(k)) for k, v in table.items()}
    want = {v: k for k, v in tp.items() if v in table}
    rep["role_topics"] = {k: v for k, v in tp.items() if v in table}
    rep["roles_missing"] = sorted(k for k, v in tp.items() if v not in table)
    for k in IMAGES:
        (out / k).mkdir(exist_ok=True)

    st = defaultdict(lambda: {"count": 0, "empty": 0, "decode_fail": 0, "size_mismatch": 0, "errors": [],
                              "stamps": [], "bag": [], "frame_ids": set(), "encodings": set()})
    idx = defaultdict(list); vio = defaultdict(list); imu = []; infos = defaultdict(list); status = []
    tree = TFTree(); depth_stats = {"valid_frac": [], "sentinel_frac": [], "median_m": [], "p05_m": [], "p95_m": []}
    pool = ThreadPoolExecutor(12); futs = []

    def err(k, s, e):
        if len(st[k]["errors"]) < 5:
            st[k]["errors"].append(f"{s}: {e}")

    def save_png(path, arr):
        cv2.imwrite(str(path), arr)

    def save_jpeg(path, data, k, stamp):
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return ("fail", k, stamp)
        path.write_bytes(data)
        return ("ok", k, stamp, img.shape)

    t0 = time.time(); n = 0
    for r in bagraw.iter_raw(raw / "bag", list(want)):
        k = want[r.topic]; s = st[k]; s["count"] += 1; n += 1
        if n % 20000 == 0:
            log(f"  {n} msgs {time.time() - t0:.0f}s")
        if len(r.data) == 0:
            s["empty"] += 1; continue
        try:
            msg = bagraw.deserialize(r)
        except Exception as e:  # noqa
            s["decode_fail"] += 1; err(k, r.bag_ns, f"CDR: {e}"); continue
        hdr = getattr(msg, "header", None)
        stamp = _stamp(msg) if hdr is not None else None
        if hdr is not None:
            s["stamps"].append(stamp); s["bag"].append(r.bag_ns); s["frame_ids"].add(msg.header.frame_id)
        if k in IMAGES:
            if len(msg.data) == 0:
                s["empty"] += 1; continue
            if k == "rgb":
                s["encodings"].add(msg.format)
                fn = f"rgb/{stamp}.jpg"
                futs.append(pool.submit(save_jpeg, out / fn, bytes(msg.data), k, stamp))
                idx[k].append((stamp, r.bag_ns, fn, s["count"] - 1)); continue
            s["encodings"].add(msg.encoding)
            if msg.step * msg.height != len(msg.data):
                s["size_mismatch"] += 1; err(k, stamp, f"step*h {msg.step * msg.height} != {len(msg.data)}"); continue
            try:
                arr = bagio.image_to_numpy(msg)
            except Exception as e:  # noqa
                s["decode_fail"] += 1; err(k, stamp, e); continue
            if k == "depth":
                sent = float((arr == 65535).mean()) if arr.dtype == np.uint16 else 0.0
                arr = bagio.depth_to_mm_u16(arr, msg.encoding)
                v = arr[arr > 0].astype(np.float32) / 1000
                depth_stats["valid_frac"].append(float((arr > 0).mean())); depth_stats["sentinel_frac"].append(sent)
                if len(v):
                    q = np.percentile(v[::7], [5, 50, 95])
                    depth_stats["p05_m"].append(float(q[0])); depth_stats["median_m"].append(float(q[1])); depth_stats["p95_m"].append(float(q[2]))
            elif k == "right" and not write_right:
                continue
            fn = f"{k}/{stamp}.png"
            futs.append(pool.submit(save_png, out / fn, arr))
            idx[k].append((stamp, r.bag_ns, fn, s["count"] - 1))
        elif k.endswith("_info"):
            infos[k].append(CameraModel.from_msg(msg))
        elif k in ("vio_100hz", "vio_image", "vio_image_cov"):
            row = bagio.pose_to_row(msg, "")
            if not np.all(np.isfinite(row[3])) or not np.all(np.isfinite(row[4])):
                s["decode_fail"] += 1; err(k, stamp, "non-finite pose"); continue
            vio[k].append((r.bag_ns, *row))
        elif k == "imu":
            imu.append((r.bag_ns, *bagio.imu_to_row(msg)))
        elif k in ("tf_static", "tf"):
            for t in msg.transforms:
                q = t.transform.rotation; qa = np.array([q.x, q.y, q.z, q.w]); qa /= np.linalg.norm(qa)
                T = se3.make_T([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z], qa)
                (tree.add_static if k == "tf_static" else (lambda p, c, T, _s=_stamp(t): tree.add_dynamic(p, c, _s, T)))(
                    t.header.frame_id.lstrip("/"), t.child_frame_id.lstrip("/"), T)
        elif k == "vio_status":
            status.append((r.bag_ns, msg.data))
    for f in futs:
        res = f.result()
        if res is not None and res[0] == "fail":
            st[res[1]]["decode_fail"] += 1; err(res[1], res[2], "JPEG decode failed")
            idx["rgb"] = [x for x in idx["rgb"] if x[0] != res[2]]
        elif res is not None and res[0] == "ok":
            st["rgb"].setdefault("shape", list(res[3]))
    pool.shutdown()
    rep["read_seconds"] = round(time.time() - t0, 1)
    tree.finalize()

    # ---- camera infos: constancy over the session
    cams, calib = {}, {}
    for k, lst in infos.items():
        K = np.array([c.K for c in lst]); P = np.array([c.P for c in lst]); D = np.array([c.D for c in lst]) if lst[0].D else np.zeros((len(lst), 0))
        calib[k] = {"count": len(lst), "frame_id": lst[0].frame_id, "size": [lst[0].width, lst[0].height], "model": lst[0].distortion_model,
                    "K": lst[0].K, "P": lst[0].P, "D": lst[0].D, "constant": bool(np.ptp(K, 0).max() < 1e-9 and np.ptp(P, 0).max() < 1e-9
                                                                                     and (D.size == 0 or np.ptp(D, 0).max() < 1e-12))}
        cams[k] = lst[0]
    if "depth_info" not in cams and "left_info" in cams and idx.get("depth"):
        import copy
        dc = copy.deepcopy(cams["left_info"]); dc.frame_id = sorted(st["depth"]["frame_ids"])[0]
        cams["depth_info"] = dc
        calib["depth_info"] = {"inferred_from": "left_info", "note": "no depth CameraInfo topic (fw 2.1.5); depth stamps == left IR stamps checked below"}
    from ..calib import stereo_baseline
    if "left_info" in cams and "right_info" in cams:
        b_p = stereo_baseline(cams["left_info"], cams["right_info"])
        try:
            b_tf = float(np.linalg.norm(tree.lookup(cams["left_info"].frame_id, cams["right_info"].frame_id)[:3, 3]))
        except KeyError:
            b_tf = None
        calib["stereo_baseline_m"] = {"from_P": b_p, "from_tf": b_tf}
    try:
        T_rd = tree.lookup(cams["rgb_info"].frame_id, cams["depth_info"].frame_id)
        calib["T_rgb_depth"] = {"t_m": T_rd[:3, 3].tolist(), "rot_deg": float(np.degrees(se3.rot_angle(T_rd[:3, :3])))}
    except Exception as e:  # noqa
        calib["T_rgb_depth"] = {"error": str(e)}
    calib["tf_static_edges"] = [[p, c, T[:3, 3].round(5).tolist()] for (p, c), T in tree.static.items()]

    # ---- per-topic timing
    topics_rep = {}
    for k, s in st.items():
        e = {kk: s[kk] for kk in ("count", "empty", "decode_fail", "size_mismatch", "errors")}
        e["topic"] = tp[k]; e["frame_ids"] = sorted(s["frame_ids"]); e["encodings"] = sorted(s["encodings"])
        if "shape" in s:
            e["rgb_shape"] = s["shape"]
        if len(s["stamps"]) > 2:
            a = np.array(s["stamps"], np.int64); b = np.array(s["bag"], np.int64)
            d = np.diff(a); med = np.median(d[d > 0]) if (d > 0).any() else 0
            e.update(stamp_rate_hz=round(1e9 / med, 3) if med else None, nonmonotonic=int((d < 0).sum()), duplicates=int((d == 0).sum()),
                     gaps_gt_1p5_period=int((d > 1.5 * med).sum()) if med else 0, max_gap_ms=float(d.max() / 1e6),
                     est_missing=int(np.round(d[d > 1.5 * med] / med - 1).sum()) if med else 0,
                     duration_s=float((a.max() - a.min()) / 1e9),
                     recv_minus_stamp_s={"median": float(np.median(b - a) / 1e9), "spread_ms": float(np.ptp(b - a) / 1e6)})
        topics_rep[k] = e
    rep["topics"] = topics_rep

    # ---- sync
    def nearest(a, b):
        a = np.sort(np.asarray(a, np.int64)); b = np.sort(np.asarray(b, np.int64))
        i = np.clip(np.searchsorted(b, a), 1, len(b) - 1)
        return np.minimum(np.abs(a - b[i - 1]), np.abs(b[i] - a)) / 1e6
    sync = {}
    S = {k: [x[0] for x in idx[k]] for k in idx}
    for a, b in (("depth", "left"), ("left", "right"), ("depth", "rgb"), ("rgb", "left")):
        if S.get(a) and S.get(b):
            d = nearest(S[a], S[b])
            sync[f"{a}->{b}_ms"] = {"exact": float((d == 0).mean()), "median": float(np.median(d)), "p95": float(np.percentile(d, 95)), "max": float(d.max())}
    for v in ("vio_100hz", "vio_image"):
        if vio.get(v) and S.get("depth"):
            vs = [x[1] for x in vio[v]]
            d = nearest(S["depth"], vs)
            sync[f"depth->{v}_ms"] = {"exact": float((d == 0).mean()), "median": float(np.median(d)), "p95": float(np.percentile(d, 95))}
            cover = (min(S["depth"]) >= min(vs)) and (max(S["depth"]) <= max(vs))
            sync[f"{v}_covers_depth"] = bool(cover)
    if imu:
        ia = np.array([x[1] for x in imu]); sync["imu_rate_hz"] = float(1e9 / np.median(np.diff(np.sort(ia))))
    rep["sync"] = sync
    rep["calibration"] = calib
    rep["depth"] = {k: (float(np.median(v)) if v else None) for k, v in depth_stats.items()}
    rep["depth"]["min_valid_frac"] = float(min(depth_stats["valid_frac"])) if depth_stats["valid_frac"] else None
    rep["depth"]["frames"] = len(depth_stats["valid_frac"])
    rep["vio_status"] = {"messages": len(status), "distinct": sorted({s for _, s in status})[:20]}
    if vio.get("vio_100hz"):
        rep["vio_frame"] = {"parent": vio["vio_100hz"][0][2]}

    # ---- write extracted/ (Extracted layout)
    # P1.3 convention (config/topic_map_insight9_fw215.yaml): VIO pose = T_world_<camera_camera_imu>; the lever arm is re-examined in p14.traj
    child = "camera_camera_imu" if "camera_camera_imu" in tree.frames() else "camera_camera_imu_optical"
    for k, rows in idx.items():
        rows.sort()
        with open(out / f"{k}_index.csv", "w", newline="") as f:
            w = csv.writer(f); w.writerow(["stamp_ns", "bag_ns", "file", "seq"]); w.writerows(rows)
    for k, rows in vio.items():
        rows.sort(key=lambda x: x[1])
        with open(out / f"{k}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["stamp_ns", "bag_ns", "tx", "ty", "tz", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz", "parent", "child"])
            for bag_ns, stp, par, _c, t, q, vl, va, _ in rows:
                w.writerow([stp, bag_ns, *t, *q, *vl, *va, par, child])
    if imu:
        imu.sort(key=lambda x: x[1])
        with open(out / "imu.csv", "w", newline="") as f:
            w = csv.writer(f); w.writerow(["stamp_ns", "bag_ns", "gx", "gy", "gz", "ax", "ay", "az", "frame_id"])
            for bag_ns, stp, fid, g, a, _ in imu:
                w.writerow([stp, bag_ns, *g, *a, fid])
    if status:
        (out / "vio_status.json").write_text(json.dumps([[b, s] for b, s in status]))
    (out / "camera_info.json").write_text(json.dumps({k: v.to_dict() for k, v in cams.items()}, indent=1))
    (out / "tf.json").write_text(json.dumps(tree.to_dict()))
    img_meta = {}
    for k in IMAGES:
        if idx.get(k):
            fid = sorted(st[k]["frame_ids"])[0]
            if k == "rgb":
                h, w_ = st["rgb"].get("shape", [cams["rgb_info"].height, cams["rgb_info"].width])[:2]
            else:
                h, w_ = cams[f"{k}_info" if k != "depth" else "depth_info"].height, cams[f"{k}_info" if k != "depth" else "depth_info"].width
            img_meta[k] = {"width": int(w_), "height": int(h), "frame_id": fid, "encoding": sorted(st[k]["encodings"])[0]}
    summary = {"messages_read": {k: s["count"] for k, s in st.items()}, "images_extracted": {k: len(v) for k, v in idx.items()},
               "image_meta": img_meta, "streams": rep["role_topics"], "vio_child_frame": child,
               "notes": ["depth_info inferred from left_info"] if calib.get("depth_info", {}).get("inferred_from") else []}
    (out / "extract_summary.json").write_text(json.dumps(summary, indent=1))
    rep["extracted"] = summary["images_extracted"]
    snap1 = snapshot(raw)
    rep["raw_untouched"] = snap0 == snap1
    rep["verdict"] = verdict(rep)
    (work / "ingest_report.json").write_text(json.dumps(rep, indent=1, default=lambda o: sorted(o) if isinstance(o, set) else str(o)))
    log(f"ingest {raw.name}: {rep['extracted']} in {rep['read_seconds']}s verdict={rep['verdict']['level']}")
    return rep


def verdict(rep) -> dict:
    fails, warns = [], []
    if rep.get("sha256", {}).get("ok") is False:
        fails.append("sha256 mismatch")
    for k in ("rgb", "depth", "vio_100hz", "rgb_info", "tf_static"):
        if k in rep["roles_missing"]:
            fails.append(f"missing {k}")
    for k, e in rep["topics"].items():
        if e["empty"] or e["decode_fail"] or e["size_mismatch"]:
            warns.append(f"{k}: empty {e['empty']} decode_fail {e['decode_fail']} size_mismatch {e['size_mismatch']}")
        if e.get("nonmonotonic"):
            warns.append(f"{k}: {e['nonmonotonic']} non-monotonic stamps")
        mc = rep["topics_in_bag"].get(e["topic"], {}).get("metadata_count")
        if mc is not None and mc != e["count"]:
            warns.append(f"{k}: metadata.yaml count {mc} != read {e['count']}")
    if not rep.get("raw_untouched", True):
        fails.append("raw dataset changed during ingest")
    return {"level": "FAIL" if fails else ("WARN" if warns else "PASS"), "fail": fails, "warn": warns}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("raw"); ap.add_argument("work"); ap.add_argument("--no-right", action="store_true"); ap.add_argument("--no-sha", action="store_true")
    ap.add_argument("--topics", help="yaml {role: topic} overrides")
    a = ap.parse_args()
    tp = yaml.safe_load(Path(a.topics).read_text()) if a.topics else None
    ingest(a.raw, a.work, write_right=not a.no_right, check_sha=not a.no_sha, topics=tp)


if __name__ == "__main__":
    main()
