"""P1.6 C — ``evaluate_run``: absolute-scale statement for a console run (measurements.json + reference.yaml), used by the console
(``GET /api/runs/<run>/accuracy``) and by ``absacc evaluate-run``.

Rules are NOT changed: the numbers come from ``abs_scale.evaluate_scale`` (grades A-D, Huber/Birge/Student-t, INDICATIVE/EVALUATED rules).  What this
module adds is the plumbing of the console and the weighting of how a point was picked:

  pick_source = original_mesh | original_points   exact original geometry: full weight, normal pick model (voxel/sqrt12 + local surface noise + click)
  pick_source = lod_unrefined                      the point sits on a decimated display LOD: flagged, ``pick_error_bound_m`` is added in quadrature per
                                                   endpoint (down-weighting through the larger uncertainty) or the item is excluded (``unrefined='exclude'`` or
                                                   bound > ``unrefined_max_bound_m``)
  pick_source missing (legacy measurement)         treated as lod_unrefined with the assumed bound ``unknown_bound_m`` and flagged ``pick_source_unknown``
  Added strictness: an EVALUATED map-scale statement needs >= 3 informative items that are NOT lod-based; otherwise it is reported INDICATIVE.

Reference discovery (P1.7.1), first hit wins:  explicit ``references`` argument  >  <run_dir>/reference.yaml (mapping format, or the capture console's format:
``schema_version: 1`` + ``measurements``)  >  the capture reference of the run's session, <sessions_root>/<session>/extras/reference/reference.yaml (session from
run.json / mapping_report.json ``dataset_id``/``session_id``; root = ``sessions_root`` kwarg > $MAPPING_SESSIONS_ROOT / console config > ~/motion_datasets/mapping/sessions).
The result says which one was used (``reference_source_file``, ``reference_format`` = mapping | capture-v1, ``reference_capture`` with the skipped / unlinked / unusable lists).
No usable grade-A/B reference -> level NOT_EVALUATED, statement "NOT EVALUATED – no independent reference", no accuracy number.
Depth accuracy is not evaluated here (needs ``absacc depth`` with the raw session cache).
"""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path
from typing import Optional

import numpy as np

from .abs_ref import ReferenceSet, RefItem, load_reference, items_from_measurements, check_report, LENGTH_TYPES
from .abs_scale import evaluate_scale, pick_sigma_point, LocalSurface, DEFAULT_PICK_SIGMA_M

NOT_EVALUATED_STATEMENT = "NOT EVALUATED – no independent reference (need grade A/B item with stated 1σ uncertainty)"
EXACT_SOURCES = ("original_mesh", "original_points")
DEFAULT_UNKNOWN_BOUND_M = 0.03          # assumed LOD display error for legacy measurements without pick_source
DEFAULT_MAX_BOUND_M = 0.05              # LOD picks with a larger error bound are excluded
MIN_FULL_ITEMS_EVALUATED = 3


def _load_json(p: Path, default=None):
    try:
        return json.loads(p.read_text())
    except Exception:
        return default


def _refs_from(references, run: Path, dataset_id: str, sessions_root=None, verify_checksum: bool = True, run_json=None):
    """-> (ReferenceSet, source file or None, format 'mapping'|'capture-v1'|None, discovery info)"""
    src, info = None, {"order": "references arg > <run>/reference.yaml > session extras/reference", "used": None}
    if references is None:
        f = run / "reference.yaml"
        if f.exists():
            rs, src = load_reference(f, run_dir=run, verify_checksum=verify_checksum), str(f)
            info["used"] = "run_dir/reference.yaml"
        else:
            rs = ReferenceSet(dataset_id, [], {})
            try:
                from . import abs_capref
                sdir, sinfo = abs_capref.find_session_dir(run, sessions_root, run_json=run_json)
                info.update(sessions_root=sinfo["sessions_root"], session_dir=None if sdir is None else str(sdir))
                if sdir is not None and abs_capref.reference_path(sdir).is_file():
                    rs = abs_capref.load_capture_reference(sdir, verify_checksum=verify_checksum, run_dir=run)
                    src, info["used"] = str(abs_capref.reference_path(sdir)), "session extras/reference"
            except Exception as e:                                       # discovery must never break an evaluation: report it
                info["discovery_error"] = f"{type(e).__name__}: {e}"
    elif isinstance(references, ReferenceSet):
        rs = references
        info["used"] = "references argument (ReferenceSet)"
    elif isinstance(references, (str, Path)):
        rs, src = load_reference(references, run_dir=run, verify_checksum=verify_checksum), str(references)
        info["used"] = "references argument (file)"
    elif isinstance(references, dict):
        rs = load_reference(references, run_dir=run, verify_checksum=verify_checksum)
        info["used"] = "references argument (dict)"
    elif isinstance(references, (list, tuple)):
        rs = load_reference({"dataset_id": dataset_id, "items": list(references)})
        info["used"] = "references argument (items)"
    else:
        raise TypeError("references must be None | path | dict | list of items | ReferenceSet")
    fmt = (rs.meta.get("_format") or "mapping") if (rs.items or src) else None
    return rs, src, fmt, info


def _resolve_trajectory_endpoints(p: dict, traj):
    """trajectory_length item with t0_ns/t1_ns but no map coordinates -> (a, b, None) from the run trajectory, or (None, None, reason).  Never clamps."""
    t0, t1 = p.get("t0_ns"), p.get("t1_ns")
    if t0 is None or t1 is None:
        return None, None, "trajectory_length item without t0_ns/t1_ns or map coordinates"
    if traj is None:
        return None, None, "trajectory_length item needs the run's trajectory.csv (not found / unreadable)"
    ts, T = traj
    if len(ts) < 2:
        return None, None, "trajectory too short"
    tol = 500_000_000
    for t in (t0, t1):
        if not (ts[0] - tol <= t <= ts[-1] + tol):
            return None, None, f"stamp {int(t)} outside the run trajectory [{int(ts[0])}, {int(ts[-1])}] (different clock or recording?)"
        k = int(np.argmin(np.abs(ts - t)))
        if abs(int(ts[k]) - int(t)) > tol:
            return None, None, f"no trajectory sample within 0.5 s of stamp {int(t)}"
    pos = T[:, :3, 3]
    return [float(np.interp(t0, ts, pos[:, k])) for k in range(3)], [float(np.interp(t1, ts, pos[:, k])) for k in range(3)], None


def _map_points(run: Path, max_points=1_500_000):
    for n in ("map.ply", "map.pcd"):
        if (run / n).exists():
            try:
                from ..p14 import geomq
                return geomq.load_points(run / n, max_points)
            except Exception:
                return None
    return None


def _evaluate_run(run_dir, references=None, *, unrefined: str = "downweight", unknown_bound_m: float = DEFAULT_UNKNOWN_BOUND_M,
                 unrefined_max_bound_m: float = DEFAULT_MAX_BOUND_M, target_pct: float = 0.5, voxel: Optional[float] = None,
                 use_map: bool = True, measurements=None, sessions_root=None, verify_checksum: bool = True) -> dict:
    """Evaluate absolute SCALE of a run.  ``references``: None (discovery: run_dir/reference.yaml, then the session's capture reference) | path | dict | list of items | ReferenceSet."""
    run = Path(run_dir)
    run_json = _load_json(run / "run.json", {}) or {}
    dataset_id = run_json.get("dataset_id") or run.name
    meas = measurements if measurements is not None else (_load_json(run / "measurements.json", []) or [])
    meas_by_id = {str(m.get("id")): m for m in meas}
    meas_by_label = {}
    for m in meas:
        meas_by_label.setdefault(str(m.get("label", "")).strip().lower(), []).append(m)
    rs, ref_file, ref_fmt, ref_disc = _refs_from(references, run, dataset_id, sessions_root, verify_checksum, run_json)
    if rs.meta.get("_format") == "capture-v1" and run_json.get("dataset_id") and rs.dataset_id and rs.dataset_id != run_json["dataset_id"]:
        from . import abs_capref
        abs_capref.distrust(rs, f"reference session_id '{rs.dataset_id}' != run dataset_id '{run_json['dataset_id']}' (reference belongs to another session)")
    # references typed directly in the console (reference_m + reference_source) are merged (same rules, same validation)
    emb = items_from_measurements(meas, dataset_id)
    have = {i.id for i in rs.items}
    rs.items = list(rs.items) + [i for i in emb.items if i.id not in have]

    out = {"kind": "run_accuracy", "run": run.name, "dataset_id": dataset_id, "reference_file": ref_file, "reference_source_file": ref_file,
           "reference_format": ref_fmt, "reference_discovery": ref_disc, "reference_capture": None, "target_pct": target_pct,
           "n_measurements": len(meas), "n_reference_items": len(rs.items), "reference": check_report(rs) if rs.items else None,
           "depth": {"evaluated": False, "note": "depth accuracy is not part of evaluate_run (needs a laser/board reference and the raw session cache: `absacc depth`)"},
           "policy": {"unrefined": unrefined, "unknown_bound_m": unknown_bound_m, "unrefined_max_bound_m": unrefined_max_bound_m,
                      "exact_sources": list(EXACT_SOURCES)},
           "self_consistency_note": "Self-consistency metrics (loop error, plane thickness, ...) are grade C and never absolute accuracy; see mapping_report.json."}
    length_items = [i for i in rs.items if i.type in LENGTH_TYPES]
    usable_len = [i for i in length_items if i.usable]
    if not usable_len:
        out["reference_capture"] = _capture_block(rs, set(), [])
        out.update(level="NOT_EVALUATED", grade="none", evaluated=False, statement=NOT_EVALUATED_STATEMENT, items=[], excluded=[],
                   n_used=0, n_flagged_lod=0,
                   missing=_missing(rs, length_items, meas),
                   grade_statement="NOT EVALUATED")
        return out

    # voxel -------------------------------------------------------------------------------------------------------------
    if voxel is None:
        voxel = (run_json.get("params") or {}).get("voxel")
        if voxel is None:
            rep = _load_json(run / "mapping_report.json", {}) or {}
            voxel = rep.get("voxel_m")
        voxel = float(voxel or 0.01)
    # per-item endpoints, sigma, weights -----------------------------------------------------------------------------------
    need_map = use_map and any(not (i.params.get("sigma_d_m") is not None and i.params.get("endpoint_source") != "console_measurement") for i in usable_len)
    surf = None
    if need_map:
        P = _map_points(run)
        if P is not None and len(P):
            surf = LocalSurface(P, voxel)
    traj = None
    if any(i.type == "trajectory_length" for i in usable_len) and (run / "trajectory.csv").exists():
        try:
            from ..slam import pipeline as sp
            traj = sp.read_trajectory_csv(run / "trajectory.csv")
        except Exception:
            traj = None
    prepared, excluded, meta = [], [], {}
    for it in usable_len:
        p = dict(it.params)
        m = meas_by_id.get(str(p.get("measurement_id"))) if p.get("measurement_id") is not None else None
        if m is None and p.get("measurement_id") is None and it.type in ("distance_points", "known_object", "scale_bar") and p.get("link_mode") != "none":
            lab = str(p.get("console_label") or it.id).strip().lower()           # simple plan: console measurement labelled "S3" <-> item id "S3"
            if len(meas_by_label.get(lab, [])) == 1 and p.get("a") is None and p.get("a_map") is None:
                m = meas_by_label[lab][0]
                p["measurement_id"] = str(m.get("id"))
                p["link"] = "label"
        a = b = None
        pick = None
        bound = 0.0
        flags = []
        if m is not None and p.get("link_mode", "live") != "none":
            a, b = m.get("a"), m.get("b")
            pick = m.get("pick_source")
            src_kind = "console_measurement"
        else:
            a = p.get("a_map") or p.get("a")
            b = p.get("b_map") or p.get("b")
            src_kind = p.get("endpoint_source", "item")
            if it.type == "trajectory_length":
                src_kind = "trajectory"
                if a is None or b is None:                       # P1.7.1: capture marker pair -> camera positions at the two marker stamps
                    a, b, why_t = _resolve_trajectory_endpoints(p, traj)
                    if why_t:
                        excluded.append({"id": it.id, "reason": why_t, "flags": ["trajectory_unresolved"]})
                        continue
        if m is not None and src_kind == "console_measurement":
            if pick in EXACT_SOURCES:
                flags.append("exact_original_geometry")
            elif pick == "lod_unrefined":
                bound = float(m.get("pick_error_bound_m") or unknown_bound_m)
                flags.append("lod_unrefined")
            else:
                bound = float(unknown_bound_m)
                flags.append("pick_source_unknown")
        if m is None and it.type == "distance_points" and p.get("measurement_id") is not None:
            flags.append("measurement_not_found_in_measurements.json")
        if a is None or b is None:
            why = (str(p.get("unlinked_reason")) if p.get("capture_unlinked") else
                   (f"console measurement id '{p.get('measurement_id')}' not found in measurements.json" if p.get("measurement_id") is not None and m is None else
                    "no map endpoints (no linked console measurement and no coordinates)"))
            excluded.append({"id": it.id, "reason": why, "flags": flags, "usable_for_scale": False})
            continue
        if flags and flags[0] in ("lod_unrefined", "pick_source_unknown"):
            if unrefined == "exclude" or bound > unrefined_max_bound_m:
                excluded.append({"id": it.id, "reason": f"{flags[0]}: excluded ({'policy' if unrefined == 'exclude' else 'error bound %.1f mm > %.0f mm' % (bound * 1e3, unrefined_max_bound_m * 1e3)})",
                                 "pick_error_bound_m": bound, "flags": flags})
                continue
        a_, b_ = np.asarray(a, float), np.asarray(b, float)
        if p.get("sigma_d_m") is not None and src_kind != "console_measurement":
            sig = float(p["sigma_d_m"])
            sig_src = "item (plane fit / edge estimate)"
        elif it.type == "trajectory_length":
            sig, sig_src = None, "trajectory"
        else:
            sa, sb = pick_sigma_point(surf, a_, voxel), pick_sigma_point(surf, b_, voxel)
            sig = math.hypot(sa["sigma_pt_m"], sb["sigma_pt_m"])
            sig_src = sa["source"]
        if sig is not None and bound > 0:
            sig = math.sqrt(sig ** 2 + 2 * bound ** 2)             # bound charged per endpoint (conservative: bound used as 1 sigma)
        q = copy.deepcopy(it)
        q.params = {**{k: v for k, v in p.items() if k not in ("measurement_id", "a", "b")}, "a_map": list(map(float, a_)), "b_map": list(map(float, b_))}
        if sig is not None:
            q.params["sigma_d_m"] = sig
        prepared.append(q)
        meta[it.id] = {"geometry_pick_source": pick if src_kind == "console_measurement" else None, "endpoint_source": src_kind, "flags": flags,
                       "pick_error_bound_m": bound or None, "sigma_pick_source": sig_src, "measurement_id": p.get("measurement_id")}
    rs2 = ReferenceSet(rs.dataset_id, prepared, rs.meta)
    res = evaluate_scale(rs2, None, None, voxel, target_rel=target_pct / 100, trajectory=traj)
    rows = res.get("items", [])
    inf = [r for r in rows if r["informative"]]
    wsum = sum(1 / r["u_ratio_rel"] ** 2 for r in inf) or 1.0
    for r in rows:
        mt = meta.get(r["id"], {})
        r.update(mt)
        r["lod_based"] = bool(set(mt.get("flags", [])) & {"lod_unrefined", "pick_source_unknown"})
        r["weight_share"] = (1 / r["u_ratio_rel"] ** 2) / wsum if r["informative"] else 0.0
        r["weight_class"] = ("downweighted (LOD pick, error bound added)" if r["lod_based"] else "full")
    n_lod = sum(1 for r in rows if r["lod_based"])
    n_full = sum(1 for r in inf if not r["lod_based"])
    level, statement = res["level"], res["statement"]
    note = None
    if level == "EVALUATED" and n_full < MIN_FULL_ITEMS_EVALUATED:
        level = "INDICATIVE"
        note = (f"only {n_full} informative item(s) rest on exact/original geometry or plane fits (need >= {MIN_FULL_ITEMS_EVALUATED}); LOD-based picks are down-weighted "
                "and cannot carry an EVALUATED map-wide claim -> reported as INDICATIVE")
        a_ = res.get("aggregate", {})
        statement = ("INDICATIVE ONLY (" + note + "): item-level comparison, no map-wide scale claim. Items: "
                     + "; ".join(f"{x['id']}: map {x['map_m']:.3f} m vs ref {x['ref_m']:.3f}±{x['u_ref_m'] * 1e3:.1f} mm -> {x['residual_pct']:+.2f} % (±{x['u_ratio_rel'] * 100:.2f} %)"
                                 for x in inf) + ".")
    if n_lod and level != "NOT_EVALUATED":
        statement += f" {n_lod} item(s) rely on LOD-based picks (flagged; error bound added to their uncertainty)."
    out.update(res)
    out["reference_capture"] = _capture_block(rs, {q.id for q in prepared}, excluded)
    out.update(level=level, statement=statement, evaluated=level in ("INDICATIVE", "EVALUATED"), n_used=len(inf), n_flagged_lod=n_lod, n_full_weight=n_full,
               excluded=excluded + [{"id": s.get("id"), "reason": s.get("reason")} for s in res.get("skipped", [])], downgrade_note=note,
               grade_statement=_grade_statement(level, res, n_full))
    if level == "NOT_EVALUATED":
        out["statement"] = NOT_EVALUATED_STATEMENT
        out["missing"] = _missing(rs, length_items, meas)
    return out


def _capture_block(rs: ReferenceSet, used_ids: set, excluded: list) -> Optional[dict]:
    """Report block for capture-console references: integrity, skipped (not a length / unit), unlinked (no map link -> not counted), unusable."""
    cap = rs.meta.get("capture")
    if not cap:
        return None
    unl = [u for u in cap.get("unlinked", []) if u["id"] not in used_ids]
    return {"integrity": cap.get("integrity"), "source_sha256": rs.meta.get("source_sha256"), "session_id": cap.get("session_id"),
            "n_measurements": cap.get("n_measurements"), "skipped": cap.get("skipped", []), "unlinked": unl,
            "unusable": [u for u in cap.get("unusable", []) if u["id"] not in {x["id"] for x in unl}],
            "not_counted_in_scale": [e["id"] for e in excluded if e.get("usable_for_scale") is False] if excluded else []}


def _jsonable(o):
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return _jsonable(o.tolist())
    if isinstance(o, np.bool_):
        return bool(o)
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, (np.floating, float)):
        v = float(o)
        return v if math.isfinite(v) else None
    if hasattr(o, "to_dict"):
        return _jsonable(o.to_dict())
    return o


def evaluate_run(run_dir, references=None, **kw) -> dict:
    """See module docstring.  The result is plain JSON-serialisable (``json.dumps`` / Flask ``jsonify`` safe)."""
    return _jsonable(_evaluate_run(run_dir, references, **kw))


def _grade_statement(level, res, n_full) -> str:
    if level == "NOT_EVALUATED":
        return "NOT EVALUATED"
    g = res.get("grade", "")
    if level == "EVALUATED":
        a = res["aggregate"]
        return (f"EVALUATED (grade {g}): scale error {a['scale_error_pct']:+.2f} % (95 % CI {a['ci_pct'][0]:+.2f} .. {a['ci_pct'][1]:+.2f} %), "
                f"n={res['n_informative']}, {res['anisotropy']['n_directions_30deg']} direction groups")
    return f"INDICATIVE (grade {g}): item-level comparison only, no map-wide claim (n={res['n_informative']}, exact/plane items {n_full})"


def _missing(rs: ReferenceSet, length_items, meas) -> list:
    m = []
    if not rs.items:
        m.append("no reference file (reference.yaml) and no console measurement with reference_m + reference_source")
    elif not length_items:
        m.append("reference items contain no length type (distance_points / scale_bar / known_object)")
    else:
        m.append(f"{len(length_items)} length reference item(s) present but none usable (see 'reference.rejected': missing 1σ, estimate wording, grade D, scene changed, ...)")
    cap = rs.meta.get("capture") or {}
    if cap.get("unlinked"):
        m.append(f"{len(cap['unlinked'])} capture reference item(s) have no map link (not counted): " + cap.get("unlinked_note", ""))
    if cap.get("skipped"):
        m.append(f"{len(cap['skipped'])} capture measurement(s) skipped (not length evaluable): " + ", ".join(str(x['id']) for x in cap["skipped"]))
    m.append("a real instrument reading (laser / tape) with stated 1σ for >= 3 baselines in >= 2 directions is needed for EVALUATED; wait for the next real-device round or the physical retro-measurement")
    return m
