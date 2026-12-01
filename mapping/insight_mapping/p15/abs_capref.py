"""P1.7.1 — adapter: capture-side reference ``<session>/extras/reference/reference.yaml`` (schema_version 1, written by the capture console,
see capture/insight_capture/reference.py) -> mapping-side ``abs_ref.ReferenceSet``.

The capture file is the canonical RECORDING-side format; the mapping format (abs_ref items) stays the EVALUATION-side format.  Nothing here
changes grade rules: items are built as ``RefItem`` and judged by ``abs_ref.validate_item`` (estimate wording, missing u, coarse u, no instrument ...).

Kind mapping (capture ``kind`` -> RefItem ``type``)
    distance, length               -> distance_points
    height, plane_distance         -> distance_points   (same representation as the retro sheet: a floor-ceiling height / plane-plane distance is a
                                                         length between two map points; ``params.candidate_type`` keeps the capture kind.  The mapping
                                                         type ``plane_distance`` = laser sensor-to-plane for DEPTH accuracy is NOT produced from capture data)
    angle, coordinate, custom      -> NOT convertible (kept in ``meta['capture']['skipped']`` with the reason, never silently dropped)
    unit deg/rad with a length kind, list values for a length kind, unknown unit -> skipped with reason

Units: mm|cm|m -> metres; ``uncertainty`` (1-sigma, same unit) -> ``u`` in metres.  Missing uncertainty is NOT defaulted: validate_item rejects the item.
Grade is not part of the capture format.  It is derived from evidence only: instrument text = per-item ``method`` (+ top-level ``instrument.name``;
accuracy goes to the notes); empty text -> D; text recognised as traceable (``abs_ref.TRACEABLE_WORDS``) -> claim A; any other stated instrument -> claim B.
validate_item then applies the existing rules (estimate words -> D, u too coarse for A/B -> downgrade/reject, no u -> reject).

Map linkage (scale evaluation needs two MAP points).  Optional extension key on a capture measurement (capture's ``validate()`` ignores unknown keys):
    map: {measurement_id: "<console measurement id>"}      -> params.measurement_id (resolved by abs_run/abs_scale from measurements.json)
    map: {a: [x,y,z], b: [x,y,z]}                            -> params.a_map/b_map (VIO world, metres)
    map: {camera_displacement: true} + markers: [s1, s2]    -> trajectory_length item: camera displacement between the two marker events.  ONLY on explicit
                                                              declaration (the tape must have measured the camera path between the two events); it is
                                                              VIO/trajectory scale, never a surface distance, and can never carry an EVALUATED map claim.
    nothing of the above                                     -> item kept, flagged ``unlinked`` (params.usable_for_scale=False): marker times alone do not
                                                              say where the touched points are in the map.
Integrity: reference.yaml is checked against reference.yaml.sha256 (sha256 of the file bytes, ``<hex>  reference.yaml``) and ``session_id`` against the session
directory name; on mismatch / missing checksum every item is listed but unusable (grade D semantics).  Nothing is ever written into the session directory.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import re
import time
from pathlib import Path
from typing import Optional

import numpy as np

from .abs_ref import RefItem, ReferenceSet, validate_item, TRACEABLE_WORDS, _num

FORMAT = "capture-v1"
REF_REL = ("extras", "reference", "reference.yaml")
SUM_NAME = "reference.yaml.sha256"
LENGTH_KINDS = ("distance", "length", "height", "plane_distance")
NON_LENGTH_KINDS = ("coordinate", "angle", "custom")
UNIT_M = {"mm": 1e-3, "cm": 1e-2, "m": 1.0}
ANGLE_UNITS = ("deg", "rad")
STAMP_ROLE_PREFERENCE = ("vio", "rgb", "stereo_left", "depth", "stereo_right")
TRAJ_TOL_NS = 500_000_000                    # marker stamp may exceed the trajectory span by this much before it counts as outside
UNLINKED_REASON = "no map link: pick the same two points in the console and link by measurement id, or add map:"
SMALL_U_MM = 0.5                             # a 1-sigma below this on a hand-held instrument is probably a unit mix-up (warning only)
TEMPLATE_PLACEHOLDER = ("example_A_B", 1000.0, "from point A to point B")        # capture/insight_capture/reference.py template()


# ------------------------------------------------------------------------------------------------------------------ detection / paths
def is_capture_format(d) -> bool:
    return isinstance(d, dict) and d.get("schema_version") == 1 and isinstance(d.get("measurements"), list) and "items" not in d and "references" not in d


def reference_path(session_dir) -> Path:
    return Path(session_dir).joinpath(*REF_REL)


def _sha_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def _split_target(path_or_session) -> tuple[Path, Optional[Path]]:
    """-> (reference file, session dir or None).  A directory is taken as a session dir; a file at <session>/extras/reference/reference.yaml implies its session."""
    p = Path(path_or_session)
    if p.is_dir():
        return reference_path(p), p
    if p.name == "reference.yaml" and p.parent.name == "reference" and p.parent.parent.name == "extras":
        return p, p.parents[2]
    return p, None


def _read_sha_file(f: Path) -> Optional[str]:
    try:
        return (f.parent / (f.name + ".sha256")).read_text().split()[0].strip().lower()
    except (OSError, IndexError):
        return None


# ------------------------------------------------------------------------------------------------------------------ markers / trajectory
def read_markers(session_dir) -> dict:
    """{seq: marker record} from <session>/extras/markers.jsonl (read-only; broken lines are ignored)."""
    out = {}
    try:
        for line in (Path(session_dir) / "extras" / "markers.jsonl").read_text(encoding="utf-8").splitlines():
            if line.strip():
                try:
                    r = json.loads(line)
                    out[int(r["seq"])] = r
                except (ValueError, KeyError, TypeError):
                    continue
    except OSError:
        pass
    return out


def _marker_stamp(mk: dict, role: str) -> Optional[int]:
    c = (mk.get("camera") or {}).get(role) or {}
    s = c.get("stamp_ns")
    if not isinstance(s, (int, float)) or isinstance(s, bool) or s <= 0:
        return None
    age = c.get("age_ms")
    # the header stamp belongs to the newest message, which reached the host `age_ms` before the button press -> event time on the device clock
    return int(s) + (int(round(float(age) * 1e6)) if isinstance(age, (int, float)) and not isinstance(age, bool) and age >= 0 else 0)


def _traj_span(run_dir) -> Optional[tuple[int, int]]:
    f = Path(run_dir) / "trajectory.csv"
    if not f.is_file():
        return None
    try:
        s = np.loadtxt(f, delimiter=",", skiprows=1, usecols=0, ndmin=1)
        return (int(s.min()), int(s.max())) if len(s) else None
    except Exception:
        return None


def _resolve_marker_pair(seqs, markers: dict, run_dir) -> tuple[Optional[tuple[int, int, str]], Optional[str]]:
    if len(seqs) != 2:
        return None, f"markers must name exactly 2 marker seq numbers (got {len(seqs)})"
    if seqs[0] == seqs[1]:
        return None, "the two marker seq numbers are identical"
    miss = [s for s in seqs if s not in markers]
    if miss:
        return None, f"marker seq {miss} not found in extras/markers.jsonl" if markers else "extras/markers.jsonl missing/empty (no marker events to resolve)"
    roles = []
    for r in STAMP_ROLE_PREFERENCE + tuple(sorted({k for s in seqs for k in (markers[s].get("camera") or {})})):
        if r not in roles and all(_marker_stamp(markers[s], r) is not None for s in seqs):
            roles.append(r)
    if not roles:
        return None, "markers carry no common camera header stamp (camera.<role>.stamp_ns)"
    role = roles[0]
    t0, t1 = _marker_stamp(markers[seqs[0]], role), _marker_stamp(markers[seqs[1]], role)
    if t0 == t1:
        return None, "both marker events have the same camera stamp (zero displacement time)"
    span = _traj_span(run_dir) if run_dir is not None else None
    if span is not None and not all(span[0] - TRAJ_TOL_NS <= t <= span[1] + TRAJ_TOL_NS for t in (t0, t1)):
        return None, f"marker camera stamps [{t0}, {t1}] ({role}) lie outside the run trajectory [{span[0]}, {span[1]}]"
    return (t0, t1, role), None


# ------------------------------------------------------------------------------------------------------------------ conversion
def _clean_pt(x):
    if isinstance(x, (list, tuple)) and len(x) == 3 and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in x):
        return [float(v) for v in x]
    return None


def _link(m: dict, markers: dict, run_dir) -> tuple[dict, Optional[str], str]:
    """-> (params to merge, unlinked reason or None, item type).  Priority: map.measurement_id > map.a/b > camera_displacement + markers."""
    mp = m.get("map")
    mp = mp if isinstance(mp, dict) else {}
    if m.get("map") is not None and not isinstance(m.get("map"), dict):
        return {}, "`map:` must be a mapping (measurement_id | a,b | camera_displacement)", "distance_points"
    mid = mp.get("measurement_id")
    if mid is not None and str(mid).strip():
        return {"measurement_id": str(mid).strip(), "endpoint_source": "console_measurement", "link": "capture_map_measurement_id"}, None, "distance_points"
    if "a" in mp or "b" in mp:
        a, b = _clean_pt(mp.get("a")), _clean_pt(mp.get("b"))
        if a is None or b is None:
            return {}, "map.a / map.b must both be [x, y, z] (finite numbers, VIO world, metres)", "distance_points"
        if np.linalg.norm(np.subtract(a, b)) < 1e-6:
            return {}, "map.a and map.b coincide", "distance_points"
        return {"a_map": a, "b_map": b, "endpoint_source": "capture_map_extension", "link": "capture_map_coordinates"}, None, "distance_points"
    seqs = m.get("markers")
    if mp.get("camera_displacement") is True and isinstance(seqs, list):
        res, why = _resolve_marker_pair([int(s) for s in seqs if isinstance(s, int)], markers, run_dir)
        if res is None:
            return {}, f"camera_displacement via markers: {why}", "trajectory_length"
        t0, t1, role = res
        return ({"t0_ns": t0, "t1_ns": t1, "endpoint_source": "trajectory", "link": "capture_markers_camera_displacement", "marker_role": role,
                 "marker_seqs": [int(s) for s in seqs]}, None, "trajectory_length")
    if mp.get("camera_displacement") is True:
        return {}, "map.camera_displacement: true needs `markers: [s1, s2]`", "trajectory_length"
    if isinstance(seqs, list) and len(seqs) >= 2:
        return {}, UNLINKED_REASON + " (markers alone give the camera pose at the button press, not the touched points; for a camera-path tape length declare map: {camera_displacement: true})", "distance_points"
    return {}, UNLINKED_REASON, "distance_points"


def _instrument_text(m: dict, top: dict) -> str:
    method = str(m.get("method") or "").strip()
    name = str((top or {}).get("name") or "").strip()
    if method and name and name.lower() not in method.lower():
        return f"{method} ({name})"
    return method or name


def _claimed_grade(instr: str) -> str:
    if not instr.strip():
        return "D"
    return "A" if TRACEABLE_WORDS.search(instr) else "B"


def convert(d: dict, *, session_dir=None, run_dir=None, source: str = "<dict>", integrity: Optional[dict] = None, source_sha256: Optional[str] = None) -> ReferenceSet:
    """capture dict -> ReferenceSet (meta['capture'] carries integrity, skipped and unlinked lists).  ``integrity`` = {"ok": bool|None, "problems": [...]}"""
    integrity = integrity or {"ok": None, "verified": False, "problems": []}
    sid = str(d.get("session_id") or "")
    fp = []
    block = list(integrity.get("problems") or [])
    if session_dir is not None and sid != Path(session_dir).name:
        block.append(f"session_id '{sid}' != session directory name '{Path(session_dir).name}' -> reference belongs to another session")
    if not sid:
        fp.append("missing session_id")
    top = d.get("instrument") if isinstance(d.get("instrument"), dict) else {}
    markers = read_markers(session_dir) if session_dir is not None else {}
    items, skipped, unlinked, seen = [], [], [], set()
    for i, m in enumerate(d.get("measurements") or [], 1):
        if not isinstance(m, dict):
            skipped.append({"id": f"measurements[{i}]", "kind": None, "reason": "entry is not a mapping"})
            continue
        mid = str(m.get("id") or f"measurement{i}")
        if mid in seen:
            fp.append(f"duplicate item id '{mid}'")
        seen.add(mid)
        kind, unit, val = m.get("kind"), str(m.get("unit") or "").strip().lower(), m.get("value")
        if kind in NON_LENGTH_KINDS:
            skipped.append({"id": mid, "kind": kind, "unit": unit or None, "reason": f"kind '{kind}' is not a length: not used for length/scale evaluation"})
            continue
        if kind not in LENGTH_KINDS:
            skipped.append({"id": mid, "kind": kind, "unit": unit or None, "reason": f"unknown kind '{kind}'"})
            continue
        if unit in ANGLE_UNITS:
            skipped.append({"id": mid, "kind": kind, "unit": unit, "reason": f"unit '{unit}' is an angle, not a length"})
            continue
        if unit not in UNIT_M:
            skipped.append({"id": mid, "kind": kind, "unit": unit or None, "reason": f"unknown/missing unit '{m.get('unit')}' (mm|cm|m)"})
            continue
        if isinstance(val, list):
            skipped.append({"id": mid, "kind": kind, "unit": unit, "reason": "value is a list (coordinate-like), not a single length"})
            continue
        fac = UNIT_M[unit]
        v = _num(val)
        u_raw = m.get("uncertainty")
        u = _num(u_raw) if isinstance(u_raw, (int, float)) and not isinstance(u_raw, bool) else None
        instr = _instrument_text(m, top)
        acc = str(top.get("accuracy") or "").strip()
        desc, extra = str(m.get("description") or "").strip(), str(m.get("notes") or "").strip()
        notes = " ; ".join(x for x in (desc, extra) if x)
        warn = []
        params, why, itype = _link(m, markers, run_dir)
        params = {**params, "capture_id": mid, "capture_kind": kind, "capture_unit": unit, "capture_value": val, "capture_uncertainty": u_raw,
                  "capture_points": m.get("points"), "capture_markers": m.get("markers")}
        if kind in ("height", "plane_distance"):
            params["candidate_type"] = kind
        if acc:
            params["instrument_accuracy_text"] = acc
        if why:
            params["usable_for_scale"] = False
            params["capture_unlinked"] = True
            params["unlinked_reason"] = why
        if itype == "trajectory_length":
            notes = (notes + " ; " if notes else "") + ("TRAJECTORY item: camera displacement between marker events %s (VIO/trajectory scale, NOT a map surface distance; "
                                                       "valid only if the reference is the camera path length between the two events)" % (m.get("markers"),))
        if u is not None and u * fac * 1e3 < SMALL_U_MM:
            warn.append(f"uncertainty {u_raw} {unit} < {SMALL_U_MM} mm: implausibly small for a hand-held instrument (unit mix-up?) - check")
        if (mid, v, desc) == TEMPLATE_PLACEHOLDER:
            warn_t = "unedited console template example (example_A_B, 1000 mm) -> not a measurement"
        else:
            warn_t = None
        it = RefItem(id=mid, type=itype, value=None if v is None else v * fac, u=None if u is None else u * fac,
                     grade=_claimed_grade(instr) if not (block or warn_t) else "D", instrument=instr, by="", when="",
                     notes=(notes + f" [capture-v1 {mid}]").strip(), params=params)
        validate_item(it)
        if why:
            it.problems.append("scale evaluation impossible: " + why)
            unlinked.append({"id": mid, "type": itype, "reason": why})
        for w in warn:
            it.problems.append("warning: " + w)
        if warn_t:
            it.problems.insert(0, warn_t)
        if block:
            it.problems.insert(0, "reference file not trusted: " + "; ".join(block) + " -> grade D")
        items.append(it)
    ids = [x.id for x in items]
    unusable = [{"id": x.id, "reasons": x.problems} for x in items if not x.usable]
    meta = {k: v for k, v in d.items() if k != "measurements"}
    meta.update(_source=source, _format=FORMAT, source="extras/reference/reference.yaml", source_sha256=source_sha256,
                capture={"session_id": sid, "session_dir": None if session_dir is None else str(session_dir), "integrity": {**integrity, "problems": block},
                         "n_measurements": len(d.get("measurements") or []), "n_items": len(items), "skipped": skipped, "unlinked": unlinked, "unusable": unusable,
                         "capture_ids": ids, "unlinked_note": UNLINKED_REASON})
    if not (d.get("measurements") or []):
        fp.append("no measurements")
    return ReferenceSet(sid, items, meta, fp)


def load_capture_reference(path_or_session_dir, *, verify_checksum: bool = True, session_dir=None, run_dir=None) -> ReferenceSet:
    """Capture reference -> ReferenceSet.  ``path_or_session_dir``: session directory, the reference.yaml file (session inferred from the canonical layout) or a
    dict (no integrity check possible).  ``run_dir`` (optional): lets marker-pair items be range-checked against ``trajectory.csv``.
    A session without extras/reference/reference.yaml -> empty set (no error).  Read-only."""
    import yaml
    if isinstance(path_or_session_dir, dict):
        return convert(path_or_session_dir, session_dir=session_dir, run_dir=run_dir, integrity={"ok": None, "verified": False, "problems": [], "note": "in-memory dict: no checksum available"})
    f, sdir = _split_target(path_or_session_dir)
    sdir = Path(session_dir) if session_dir is not None else sdir
    if not f.is_file():
        rs = ReferenceSet(sdir.name if sdir else "", [], {"_source": str(f), "_format": FORMAT, "capture": {"present": False, "skipped": [], "unlinked": [], "unusable": [],
                                                                                                          "integrity": {"ok": None, "verified": False, "problems": []}}}, [])
        return rs
    data = f.read_bytes()
    sha = _sha_bytes(data)
    problems, verified = [], False
    if verify_checksum:
        exp = _read_sha_file(f)
        canonical = f.parent.name == "reference" and f.parent.parent.name == "extras"
        if exp is None and sdir is not None and not canonical:
            c = reference_path(sdir)                                    # a copy of the session's own (checksummed) file is as good as the original
            try:
                if c.is_file() and c.read_bytes() == data and _read_sha_file(c) == sha:
                    exp, verified = sha, True
            except OSError:
                pass
        if exp is None:
            problems.append("missing reference.yaml.sha256 -> integrity cannot be verified")
        elif exp != sha:
            problems.append("reference.yaml does not match its SHA256 (file was modified after saving)")
        else:
            verified = True
    try:
        d = yaml.safe_load(data.decode("utf-8", "replace"))
    except yaml.YAMLError as e:
        return ReferenceSet(sdir.name if sdir else "", [], {"_source": str(f), "_format": FORMAT,
                            "capture": {"skipped": [], "unlinked": [], "unusable": [], "integrity": {"ok": False, "verified": verified, "problems": problems}}},
                            [f"YAML parse error: {str(e).splitlines()[0]}"])
    if not is_capture_format(d):
        return ReferenceSet(sdir.name if sdir else "", [], {"_source": str(f), "_format": FORMAT,
                            "capture": {"skipped": [], "unlinked": [], "unusable": [], "integrity": {"ok": False, "verified": verified, "problems": problems}}},
                            ["not a capture-format reference (need schema_version: 1 and measurements: [...])"])
    integ = {"ok": (not problems) if verify_checksum else None, "verified": verified, "sha256": sha, "problems": problems}
    if not verify_checksum:
        integ["note"] = "checksum verification disabled (--no-checksum): integrity NOT verified"
    return convert(d, session_dir=sdir, run_dir=run_dir, source=str(f), integrity=integ, source_sha256=sha)


def distrust(rs: ReferenceSet, reason: str) -> ReferenceSet:
    """Mark every item of a capture ReferenceSet unusable (grade D semantics) - used on session mismatch / failed integrity discovered after loading."""
    for it in rs.items:
        it.grade = "D"
        validate_item(it)
        it.problems.insert(0, "reference file not trusted: " + reason + " -> grade D")
    cap = rs.meta.get("capture")
    if cap is not None:
        cap.setdefault("integrity", {}).setdefault("problems", []).append(reason)
        cap["integrity"]["ok"] = False
        cap["unusable"] = [{"id": x.id, "reasons": x.problems} for x in rs.items if not x.usable]
    rs.file_problems.append(reason)
    return rs


# ------------------------------------------------------------------------------------------------------------------ session discovery (evaluate_run)
_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.\-]*$")


def default_sessions_root() -> Path:
    """Explicit settings: MAPPING_SESSIONS_ROOT env / user console config / default ~/motion_datasets/mapping/sessions (via p15.config)."""
    try:
        from . import config
        return Path(config.load().sessions_root).expanduser()
    except Exception:
        e = os.environ.get("MAPPING_SESSIONS_ROOT")
        return Path(e).expanduser() if e else Path("~/motion_datasets/mapping/sessions").expanduser()


def find_session_dir(run_dir, sessions_root=None, run_json: Optional[dict] = None, report: Optional[dict] = None) -> tuple[Optional[Path], dict]:
    """Session directory of a run (run.json ``dataset_id``/``session_id``, mapping_report.json ``session_id``/``dataset_id``, run name prefix)."""
    run = Path(run_dir)
    root = Path(sessions_root).expanduser() if sessions_root is not None else default_sessions_root()
    if run_json is None:
        try:
            run_json = json.loads((run / "run.json").read_text())
        except Exception:
            run_json = {}
    if report is None:
        try:
            report = json.loads((run / "mapping_report.json").read_text())
        except Exception:
            report = {}
    cand = []
    for src in (run_json or {}, report or {}):
        for k in ("dataset_id", "session_id"):
            if src.get(k):
                cand.append(str(src[k]))
    cand.append(run.name.split("__")[0])
    tried = []
    for c in dict.fromkeys(cand):
        if not _ID_RE.match(c) or ".." in c:
            continue
        p = root / c
        tried.append(str(p))
        if p.is_dir():
            return p, {"sessions_root": str(root), "tried": tried}
    return None, {"sessions_root": str(root), "tried": tried}


# ------------------------------------------------------------------------------------------------------------------ import to mapping format
def import_capture_reference(session_dir, run_dir=None, out=None, *, verify_checksum: bool = True, force: bool = False) -> dict:
    """Write a mapping-format reference.yaml from the session's capture reference (provenance preserved).  Target: ``out`` | <run_dir>/reference.yaml | None (nothing written).
    The session directory is only read."""
    import yaml
    sdir = Path(session_dir)
    rs = load_capture_reference(sdir, verify_checksum=verify_checksum, run_dir=run_dir)
    cap = rs.meta.get("capture") or {}
    rep = {"session_dir": str(sdir), "source": "extras/reference/reference.yaml", "source_file": rs.meta.get("_source"), "source_sha256": rs.meta.get("source_sha256"),
           "present": cap.get("present", True), "integrity": cap.get("integrity"), "skipped": cap.get("skipped", []), "unlinked": cap.get("unlinked", []),
           "n_items": len(rs.items), "n_usable": len(rs.usable), "file_problems": rs.file_problems}
    if not rs.items and not cap.get("skipped"):
        rep["written"] = None
        rep["verdict"] = "no capture reference found in the session (extras/reference/reference.yaml)" if cap.get("present") is False else "capture reference has no convertible items"
        return rep
    target = Path(out) if out else (Path(run_dir) / "reference.yaml" if run_dir else None)
    doc = {"dataset_id": rs.dataset_id, "created": time.strftime("%Y-%m-%dT%H:%M:%S"), "operator": "",
           "source": "extras/reference/reference.yaml", "source_format": FORMAT, "source_sha256": rs.meta.get("source_sha256"),
           "source_integrity": {"checksum_verified": bool((cap.get("integrity") or {}).get("verified")), "checksum_check": "skipped (--no-checksum)" if not verify_checksum else "performed",
                                "problems": (cap.get("integrity") or {}).get("problems", [])},
           "capture_instrument": rs.meta.get("instrument"), "capture_ids": cap.get("capture_ids", []),
           "capture_import": {"skipped": cap.get("skipped", []), "unlinked": cap.get("unlinked", []), "note": "items flagged capture_unlinked have no map link (see params.unlinked_reason)"},
           "note": "Imported from the capture console's reference (extras/reference/reference.yaml); grades are DERIVED by abs_ref rules from instrument text + stated u.",
           "items": [{k: v for k, v in dict(id=i.id, type=i.type, value=i.value, u=i.u, grade=i.grade, instrument=i.instrument, by=i.by, when=i.when,
                                            notes=i.notes, params=i.params).items() if v not in (None, "")} for i in rs.items]}
    if target is not None:
        if target.exists() and not force:
            raise FileExistsError(f"{target} exists (use --force to overwrite)")
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(yaml.safe_dump(doc, allow_unicode=True, sort_keys=False))
        from .abs_ref import load_reference, check_report
        chk = check_report(load_reference(target))
        rep["written"] = str(target)
        rep["check"] = chk
        rep["verdict"] = chk["verdict"]
        rep["n_usable"] = chk["n_usable"]
    else:
        rep["written"] = None
        rep["document"] = doc
        rep["verdict"] = "not written (no --run / --out)"
    return rep
