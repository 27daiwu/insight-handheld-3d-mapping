"""Standard dataset delivery (M2): contract snapshot, quality_report.json, SHA256SUMS, verification, open-folder.

Rules:
* The raw rosbag2 recording (bag/*.db3 + metadata.yaml) and every device message are never modified; this module only READS them.
* Nothing here interprets unverified semantics (depth unit, VIO pose definition ...): they are listed in `unverified_semantics` taken from
  the profile's spec statuses instead.
* Runs as a separate, detached process after the recorder has exited, so a slow/failed delivery cannot affect a recording."""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import struct
import sys
import time
from pathlib import Path

from . import SCHEMA_VERSION, __version__, bagdb, diagnostics, sysinfo
from .config import data_root, load_profile
from .session import BAG, MANIFEST, STATE, pid_alive, read_json, resolve_session, utc_now, write_json
from .stats import has_header, jpeg_size

CONTRACT_DIR = "contract"
CONTRACT_SRC = Path(__file__).resolve().parent.parent / "DATA_CONTRACT.md"
SUMS = "SHA256SUMS"
QUALITY = "quality_report.json"
DELIVERY = "delivery.json"
EXCLUDE_FROM_SUMS = {SUMS, DELIVERY, "ACTIVE"}
QUALITY_SCHEMA = "1"


# ------------------------------------------------------------------ hashing
def sha256_file(p: Path, chunk: int = 8 << 20) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        while True:
            b = f.read(chunk)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def _sum_files(sdir: Path) -> list[Path]:
    out = []
    for p in sorted(sdir.rglob("*")):
        if p.is_file() and not p.is_symlink() and p.name not in EXCLUDE_FROM_SUMS and not p.name.endswith(".tmp") and p.relative_to(sdir).parts[0] != "ACTIVE":
            out.append(p)
    return out


def write_sha256sums(sdir: Path) -> int:
    """`sha256sum -c`-compatible file (hash, two spaces, relative path)."""
    lines = [f"{sha256_file(p)}  {p.relative_to(sdir).as_posix()}" for p in _sum_files(sdir)]
    tmp = sdir / (SUMS + ".tmp")
    tmp.write_text("\n".join(lines) + "\n", encoding="utf-8")
    os.replace(tmp, sdir / SUMS)
    return len(lines)


def verify_sha256sums(sdir: Path) -> dict:
    f = sdir / SUMS
    if not f.exists():
        return {"ok": False, "error": f"{SUMS} missing", "checked": 0, "mismatch": [], "missing": [], "unlisted": []}
    listed, mismatch, missing = {}, [], []
    for line in f.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        digest, rel = line.split("  ", 1)
        listed[rel] = digest
        p = sdir / rel
        if not p.is_file():
            missing.append(rel)
        elif sha256_file(p) != digest:
            mismatch.append(rel)
    unlisted = [p.relative_to(sdir).as_posix() for p in _sum_files(sdir) if p.relative_to(sdir).as_posix() not in listed]
    return {"ok": not mismatch and not missing, "checked": len(listed), "mismatch": mismatch, "missing": missing, "unlisted": unlisted}


# ------------------------------------------------------------------ contract snapshot (taken at record start)
def snapshot_contract(sdir: Path, profile_path: str | None = None) -> dict:
    """Copy DATA_CONTRACT.md and the topic profile that THIS session uses into <session>/contract/ (+ hashes)."""
    prof_src = Path(profile_path) if profile_path else Path(load_profile()["_path"])
    d = sdir / CONTRACT_DIR
    d.mkdir(exist_ok=True)
    info = {}
    for src, name in ((CONTRACT_SRC, "DATA_CONTRACT.md"), (prof_src, prof_src.name)):
        dst = d / name
        shutil.copyfile(src, dst)
        info[name] = {"sha256": sha256_file(dst), "bytes": dst.stat().st_size, "source": str(src)}
    return {"dir": CONTRACT_DIR, "files": info}


# ------------------------------------------------------------------ calibration / readability helpers
def _first_message(bag: Path, topic: str) -> bytes | None:
    for f in bagdb.db_files(bag):
        con = bagdb._connect(f)
        try:
            r = con.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name=? ORDER BY m.id LIMIT 1", (topic,)).fetchone()
        finally:
            con.close()
        if r:
            return bytes(r[0])
    return None


def calibration_check(bag: Path, topics: list[dict]) -> dict:
    """Presence/consistency of calibration. Generic geometry only; makes no claim about units/semantics that are [?] in the contract."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
    from tf2_msgs.msg import TFMessage
    by_role = {t["role"]: t for t in topics}
    out, findings = {"cameras": {}}, []
    frames = {}
    for role, t in by_role.items():
        if not role.endswith("_info") or not t.get("count"):
            continue
        raw = _first_message(bag, t["name"])
        if raw is None:
            continue
        ci = deserialize_message(raw, CameraInfo)
        c = {"topic": t["name"], "width": ci.width, "height": ci.height, "frame_id": ci.header.frame_id, "distortion_model": ci.distortion_model,
             "fx": float(ci.k[0]), "fy": float(ci.k[4]), "cx": float(ci.k[2]), "cy": float(ci.k[5]), "D": [float(x) for x in ci.d],
             "P03": float(ci.p[3]), "checks": {}}
        ck = c["checks"]
        ck["K_valid"] = bool(ci.k[0] > 0 and ci.k[4] > 0 and ci.k[8] == 1.0)
        ck["principal_point_inside"] = bool(0 < ci.k[2] < ci.width and 0 < ci.k[5] < ci.height)
        ck["size_nonzero"] = bool(ci.width > 0 and ci.height > 0)
        ck["distortion_model_set"] = bool(ci.distortion_model)
        img = by_role.get(role[:-5])
        if img and img.get("count"):
            rawi = _first_message(bag, img["name"])
            if rawi is not None:
                if img["type"] == "sensor_msgs/msg/Image":
                    m = deserialize_message(rawi, Image); iw, ih, fid = m.width, m.height, m.header.frame_id
                elif img["type"] == "sensor_msgs/msg/CompressedImage":
                    m = deserialize_message(rawi, CompressedImage); sz = jpeg_size(bytes(m.data)); iw, ih = sz if sz else (None, None); fid = m.header.frame_id
                else:
                    iw = ih = fid = None
                c["image"] = {"topic": img["name"], "width": iw, "height": ih, "frame_id": fid}
                ck["size_matches_image"] = None if iw is None else (iw, ih) == (ci.width, ci.height)
                ck["frame_id_matches_image"] = None if fid is None else fid == ci.header.frame_id
        out["cameras"][role] = c
        frames[role] = ci.header.frame_id
        for k, v in ck.items():
            if v is False:  # values are plain bool or None (None = could not check)
                findings.append(("FAIL", f"calibration_{role}_{k}", f"{role}: calibration check '{k}' failed"))
    # stereo baseline: P[0,3] = -fx*baseline for the right camera (ROS convention) vs the static TF between the two frames
    left, right = out["cameras"].get("stereo_left_info"), out["cameras"].get("stereo_right_info")
    tfs = by_role.get("tf_static")
    out["tf_static"] = None
    if tfs and tfs.get("count"):
        raw = _first_message(bag, tfs["name"])
        edges = []
        if raw is not None:
            for tr in deserialize_message(raw, TFMessage).transforms:
                tl = tr.transform.translation
                edges.append({"parent": tr.header.frame_id, "child": tr.child_frame_id, "t": [float(tl.x), float(tl.y), float(tl.z)]})
        out["tf_static"] = {"edges": edges, "n": len(edges)}
        if left and right and right["fx"]:
            b_cam = -right["P03"] / right["fx"]
            e = next((e for e in edges if {e["parent"], e["child"]} == {left["frame_id"], right["frame_id"]}), None)
            b_tf = None if e is None else sum(x * x for x in e["t"]) ** 0.5
            out["stereo_baseline"] = {"from_camera_info_m": round(b_cam, 5), "from_tf_static_m": None if b_tf is None else round(b_tf, 5),
                                      "consistent_within_1mm": None if b_tf is None else abs(abs(b_cam) - b_tf) < 1e-3}
            if b_tf is None:
                findings.append(("WARN", "baseline_no_tf", "no static TF edge between the stereo frames: baseline cannot be cross-checked"))
            elif not out["stereo_baseline"]["consistent_within_1mm"]:
                findings.append(("FAIL", "baseline_mismatch", f"stereo baseline from CameraInfo {b_cam:.4f} m != static TF {b_tf:.4f} m"))
    if not out["cameras"]:
        findings.append(("FAIL", "calibration_missing", "no CameraInfo recorded"))
    out["findings"] = findings
    return out


def unverified_semantics(profile: dict) -> list[dict]:
    """Everything the contract still marks [?]: consumers must not assume these."""
    spec = profile.get("spec") or {}
    out = []
    for r, e in (spec.get("roles") or {}).items():
        for f, st in (e.get("status") or {}).items():
            if st == "?":
                out.append({"item": f"{r}.{f}", "status": "?"})
    for k, d in (spec.get("deviations") or {}).items():
        if d.get("status") == "?":
            out.append({"item": k, "status": "?", "title": d.get("title")})
    return out


# ------------------------------------------------------------------ quality report
def build_quality_report(sdir: Path, profile_path: str | None = None) -> dict:
    sdir = Path(sdir)
    bag = sdir / BAG
    man = read_json(sdir / MANIFEST, {}) or {}
    prof = load_profile(profile_path)
    th = prof["thresholds"]
    findings: list[tuple[str, str, str]] = []
    add = lambda lvl, i, m: findings.append((lvl, i, m))
    rep: dict = {"schema": QUALITY_SCHEMA, "generated_utc": utc_now(), "tool": {"name": "insight-capture", "version": __version__}, "session_id": sdir.name,
                 "manifest_status": man.get("status"), "stop_reason": man.get("stop_reason"),
                 "device": {"firmware": (man.get("camera") or {}).get("firmware"), "profile": (man.get("camera") or {}).get("profile"),
                            "profile_verified": (man.get("camera") or {}).get("profile_verified")}}
    st = read_json(sdir / STATE, {}) or {}
    if man.get("status") != "complete":
        add("WARN", "session_not_complete", f"session status is {man.get('status')!r} (reason {man.get('stop_reason')!r})")

    # -- readability --------------------------------------------------------------
    files = bagdb.db_files(bag)
    read = {"db_files": [f.name for f in files], "metadata_present": (bag / "metadata.yaml").exists()}
    scan = bagdb.scan(bag, th["gap_factor"]) if files else {"topics": {}, "files": [], "errors": ["no db3 files"]}
    read["sqlite_errors"] = scan["errors"]
    read["total_messages"] = sum(s["count"] for s in scan["topics"].values())
    if scan["errors"]:
        add("FAIL", "bag_unreadable", "; ".join(scan["errors"]))
    if not read["metadata_present"]:
        add("WARN", "metadata_missing", "bag/metadata.yaml missing (unclean stop); `inspect --repair` regenerates it")
    else:
        rc, txt = sysinfo.run(["ros2", "bag", "info", str(bag)], 120)
        read["ros2_bag_info_rc"] = rc
        if rc != 0:
            add("FAIL" if rc != 127 else "WARN", "ros2_bag_info", f"ros2 bag info failed (rc {rc}): {txt[-200:]}")
    rep["readability"] = read

    # -- completeness --------------------------------------------------------------
    topics = man.get("topics", [])
    comp = {"roles": {}, "missing_required": [], "unplanned": [], "depth": man.get("depth")}
    for t in topics:
        s = scan["topics"].get(t["name"])
        cnt = s["count"] if s else 0
        ok = cnt > 0
        comp["roles"][t["role"] if t["role"] != "extra" else t["name"]] = {"topic": t["name"], "type": t["type"], "required": bool(t.get("required")),
                                                                              "count_bag": cnt, "count_manifest": t.get("count"), "ok": ok}
        if t.get("required") and not ok:
            comp["missing_required"].append(t["role"])
            add("FAIL", f"missing_{t['role']}", f"required topic {t['name']} has no messages in the bag")
        if man.get("status") == "complete" and t.get("count") is not None and t["count"] != cnt:
            add("FAIL", f"count_mismatch_{t['role']}", f"manifest count {t['count']} != bag count {cnt} for {t['name']}")
    planned = {t["name"] for t in topics}
    comp["unplanned"] = [n for n in scan["topics"] if n not in planned]
    for r, role in prof["roles"].items():
        if role.get("required") and not any(t["role"] == r for t in topics):
            comp["missing_required"].append(r)
            add("FAIL", f"role_not_planned_{r}", f"required role '{r}' was not part of the recording plan")
    if not (man.get("depth") or {}).get("enabled"):
        add("WARN", "depth_not_recorded", (man.get("depth") or {}).get("note") or "depth not recorded")
    rep["completeness"] = comp

    # -- stream quality (header-stamp space; DATA_CONTRACT 5.1 definitions) --------
    series = bagdb.read_series(bag) if files else {}
    series.pop("/tf_static", None)
    nominal = {t["name"]: t.get("reference_hz") for t in topics if t.get("reference_hz") and t.get("role") not in ("tf",)}
    roles = {t["role"]: t["name"] for t in topics}
    pairs = [(roles[a], roles[b]) for a, b in (("stereo_left", "stereo_right"), ("rgb", "stereo_left")) if a in roles and b in roles]
    dg = diagnostics.diagnose(series, nominal, pairs, th["gap_factor"]) if series else {"topics": {}, "systemic": {}, "pair_skew": {}}
    streams = {}
    known = {d["title"].split(":")[0]: k for k, d in (prof.get("spec") or {}).get("deviations", {}).items()}
    for t in topics:
        d, s = dg["topics"].get(t["name"]), scan["topics"].get(t["name"])
        if not d or not s:
            continue
        role = t["role"]
        row = {"topic": t["name"], "count": s["count"], "bytes": s["bytes"], "nominal_hz": t.get("reference_hz"),
               "delivered_hz": s.get("stamp_mean_rate_hz"), "count_loss_pct": None if d.get("loss_vs_reference") is None else round(d["loss_vs_reference"] * 100, 3),
               "gap_events": d.get("gap_events"), "interval_ms": d.get("interval_ms"), "stamp_jitter_ms": d.get("jitter_ms"),
               "non_monotonic": d.get("non_monotonic"), "duplicates": d.get("duplicates"), "recv_only_gap_events": d.get("recv_only_gap_events")}
        streams[role if role != "extra" else t["name"]] = row
        lr = d.get("loss_vs_reference")
        tol = th.get("max_loss_ratio", 0.001)
        if lr is not None and lr > tol:
            dev = " (known camera-side shortfall, DATA_CONTRACT DEV-DEPTH-RATE)" if role == "depth" else ""
            add("WARN", f"loss_{role}", f"{t['name']}: count loss {lr * 100:.3f}% vs nominal {t.get('reference_hz')} Hz{dev}")
        elif lr is not None and d.get("loss_vs_median", 0) > tol:
            add("WARN", f"jitter_{role}", f"{t['name']}: irregular stamp intervals ({d['gap_events']} gaps) but count loss only {lr * 100:.3f}%")
        if d.get("non_monotonic"):
            add("WARN", f"nonmono_{role}", f"{t['name']}: {d['non_monotonic']} non-monotonic header stamps")
    rep["streams"] = streams
    sy = dg.get("systemic", {})
    rep["systemic_holes"] = {k: sy.get(k) for k in ("systemic_events", "recv_only_events", "data_loss_events", "period_s")}
    if sy.get("data_loss_events"):
        add("FAIL", "systemic_loss", f"{sy['data_loss_events']} multi-topic holes with missing data (header stamps also have gaps)")
    elif sy.get("recv_only_events"):
        add("WARN", "host_clock_holes", f"{sy['recv_only_events']} receive-time holes with contiguous header stamps: host clock artefact, data present")
    rep["sync"] = dg.get("pair_skew", {})
    for k, v in rep["sync"].items():
        if v.get("matched") and v.get("match_ratio", 1) < 0.99:
            add("WARN", "sync_pair", f"{k}: only {v['match_ratio'] * 100:.1f}% of frames matched within 20 ms")

    # -- calibration -----------------------------------------------------------------
    try:
        cal = calibration_check(bag, topics) if files else {"cameras": {}, "findings": [("FAIL", "calibration_missing", "no bag")]}
    except Exception as e:
        cal = {"cameras": {}, "findings": [("WARN", "calibration_check_error", repr(e))]}
    for lvl, i, m in cal.pop("findings"):
        add(lvl, i, m)
    rep["calibration"] = cal

    rep["unverified_semantics"] = unverified_semantics(prof)
    rep["notes"] = ["Header stamps are the camera's boot-relative clock; host receive time is not used for loss (DATA_CONTRACT RULE 1).",
                    "Depth unit and VIO pose definition are NOT interpreted by this report (see unverified_semantics)."]
    rep["findings"] = [{"level": l, "id": i, "msg": m} for l, i, m in findings]
    rep["status"] = "fail" if any(l == "FAIL" for l, _, _ in findings) else ("warn" if findings else "pass")
    return rep


# ------------------------------------------------------------------ orchestration
def finalize_dataset(sdir: Path, profile_path: str | None = None) -> dict:
    sdir = Path(sdir)
    if not (sdir / CONTRACT_DIR / "DATA_CONTRACT.md").exists():
        snapshot_contract(sdir, profile_path)             # sessions recorded before this feature: snapshot is taken now (documented in the report)
        late = True
    else:
        late = False
    q = build_quality_report(sdir, profile_path)
    if late:
        q["findings"].append({"level": "WARN", "id": "contract_snapshot_late", "msg": "contract snapshot was taken at delivery time, not at record start"})
        q["status"] = "fail" if q["status"] == "fail" else "warn"
    write_json(sdir / QUALITY, q)
    n = write_sha256sums(sdir)
    v = verify_sha256sums(sdir)
    return {"quality": q["status"], "sha256sums_files": n, "verify_ok": v["ok"], "findings": len(q["findings"])}


def deliver_background(sdir: str) -> int:
    sdir = Path(sdir)
    deadline = time.time() + 120
    while time.time() < deadline:                         # wait until the supervisor has exited: all files are final
        if not pid_alive((read_json(sdir / STATE, {}) or {}).get("supervisor_pid")):
            break
        time.sleep(0.5)
    d = {"status": "running", "started": utc_now()}
    write_json(sdir / DELIVERY, d)
    try:
        r = finalize_dataset(sdir)
        d.update(status="complete" if r["verify_ok"] else "failed", ended=utc_now(), **r)
    except Exception as e:
        d.update(status="failed", ended=utc_now(), error=repr(e))
    write_json(sdir / DELIVERY, d)
    return 0 if d["status"] == "complete" else 1


def deliver_cli(args) -> int:
    root = data_root(args.root)
    sdir = resolve_session(root, args.session)
    if sdir is None:
        print("no session found", file=sys.stderr)
        return 2
    if args.verify:
        v = verify_sha256sums(sdir)
        q = read_json(sdir / QUALITY, None)
        res = {"session": sdir.name, "sha256": v, "quality_report": None if q is None else q.get("status")}
        print(json.dumps(res, indent=2) if args.json else
              f"{sdir.name}: SHA256SUMS {'OK' if v['ok'] else 'FAILED'} ({v['checked']} files; mismatch={v['mismatch']} missing={v['missing']}; unlisted={v['unlisted']}); quality_report={res['quality_report']}")
        return 0 if v["ok"] and q is not None else 1
    r = finalize_dataset(sdir)
    write_json(sdir / DELIVERY, {"status": "complete" if r["verify_ok"] else "failed", "ended": utc_now(), "manual": True, **r})
    print(json.dumps(r, indent=2) if args.json else f"{sdir.name}: quality={r['quality']} sums={r['sha256sums_files']} files verify={'OK' if r['verify_ok'] else 'FAILED'}")
    return 0 if r["verify_ok"] and r["quality"] != "fail" else 1


def open_cli(args) -> int:
    import subprocess
    root = data_root(args.root)
    sdir = resolve_session(root, args.session) or (root if args.session is None and root.exists() else None)
    if sdir is None:
        print("no session found", file=sys.stderr)
        return 2
    cmd = sysinfo.open_folder_command(str(sdir))
    print(sdir)
    if args.print_only:
        print(" ".join(cmd) if cmd else "(no opener available)")
        return 0 if cmd else 1
    if cmd is None:
        print("no file-manager opener available (needs explorer.exe+wslpath on WSL or xdg-open)", file=sys.stderr)
        return 1
    subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return 0
