"""P1.5 D — absolute scale / depth accuracy evaluation CLI.

    python -m insight_mapping.p15.absacc template [--out FILE]
    python -m insight_mapping.p15.absacc check-reference REF.yaml [--json]
    python -m insight_mapping.p15.absacc scale --reference REF.yaml [--measurements measurements.json] [--map map.ply] [--target-pct 0.5] [--out DIR]
    python -m insight_mapping.p15.absacc depth --reference REF.yaml --work WORK_DIR [--item ID] [--source ir|rgb] [--out DIR]
    python -m insight_mapping.p15.absacc selfcheck --result-dir DIR [--work WORK_DIR] [--user-remark TEXT ...] [--out DIR]
    python -m insight_mapping.p15.absacc report --dataset ID [--reference REF] [--measurements M] [--result-dir DIR] [--work W] [--out DIR]
    python -m insight_mapping.p15.absacc budget [--target-pct 0.5]          (how many items are needed; used by the capture requirements)
    python -m insight_mapping.p15.absacc retro-sheet <run_dir> [--out sheet_dir]            (P1.6: BLANK printable measurement sheet for an existing map)
    python -m insight_mapping.p15.absacc retro-import <filled.csv|yaml> <run_dir> [--sheet DIR] [--out reference.yaml]   (P1.6: filled sheet -> reference.yaml)
    python -m insight_mapping.p15.absacc marker-sheet [--paper A4|A3] [--ids 0,1,2,3] --out DIR                  (P1.6: printable ArUco marker pages for the simple plan)
    python -m insight_mapping.p15.absacc import-capture-reference <session_dir> [--run <run_dir>] [--out FILE] [--no-checksum] [--force]   (P1.7.1: capture console's extras/reference -> mapping reference.yaml)
    python -m insight_mapping.p15.absacc evaluate-run <run_dir> [--reference REF] [--exclude-unrefined] [--sessions-root DIR] [--no-checksum] [--json] [--out FILE]
                                                                                              (P1.6: measurements.json + reference.yaml; P1.7.1: falls back to the session's extras/reference)
    check-reference / evaluate-run --reference accept the mapping format AND the capture console's format (schema_version: 1 + measurements).

CORE RULE: self-consistency metrics are never reported as absolute accuracy; absolute statements need a grade A/B reference with 1σ.
Without such a reference every absolute command prints NOT EVALUATED and exits 0 (a missing reference is a result, not an error).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from .abs_ref import (ReferenceSet, RefItem, load_reference, items_from_measurements, check_report, template_text, validate_item, parse_reference_source,
                      GRADES, ABSOLUTE_GRADES)                               # noqa: F401  (public API)
from .abs_scale import evaluate_scale, required_items, LocalSurface, pick_sigma_point  # noqa: F401
from .abs_board import BoardModel, opencv_aruco_info                          # noqa: F401
from . import abs_depth, abs_selfcheck, abs_report, abs_fid, abs_board as ab
from .abs_run import evaluate_run, NOT_EVALUATED_STATEMENT          # noqa: F401  (P1.6 public API)

NOT_EVALUATED_TXT = "NOT EVALUATED – no independent reference (need grade A/B item with stated 1σ uncertainty)"


def _dump(o):
    return json.dumps(o, indent=1, default=lambda x: x.tolist() if hasattr(x, "tolist") else (x.to_dict() if hasattr(x, "to_dict") else str(x)))


def _load_map_points(path, max_points=3_000_000):
    from ..p14 import geomq
    return geomq.load_points(path, max_points)


def _read_traj(path):
    from ..slam import pipeline as sp
    return sp.read_trajectory_csv(path)


# ------------------------------------------------------------------------------------------------------------ drivers
def run_depth_items(refs: ReferenceSet, work_dir, source: str = "ir", item_id=None, stride: int = 1, max_frames=None, out_dir=None, log=print) -> dict:
    """Board items -> aggregated depth accuracy; plane items -> laser comparison.  Returns {"board": agg|None, "plane": [..]}."""
    from ..extract import Extracted
    ex = Extracted(work_dir)
    res = {"board": None, "plane": [], "runs": []}
    boards = [i for i in refs.by_type("fiducial_board") if item_id in (None, i.id)]
    for it in boards[:1]:
        bm = BoardModel.from_item(it)
        src = abs_depth.ExtractedSource(ex, source, stride)
        run = abs_depth.run_board_depth(src, bm, stride=stride, max_frames=max_frames, log=log)
        agg = abs_depth.aggregate_board(run, grade=it.eff_grade)
        agg["item"] = it.id
        agg["detection"] = {k: run.get(k) for k in ("n_det_frames", "n_detected", "n_ambiguous", "n_bad_reproj", "mode")}
        res["board"] = agg
        if out_dir:
            res["depth_plot"] = abs_depth.plot_board_depth(agg, Path(out_dir) / "depth_vs_board.png")
    from ..calib import rectified_model
    K = rectified_model(ex.cams["depth_info"]).K_mat.astype(np.float64)
    di = ex.index("depth")
    for it in refs.by_type("plane_distance"):
        if item_id not in (None, it.id):
            continue
        p = it.params
        t0, t1 = p.get("t0_ns"), p.get("t1_ns")
        if t0 is None or t1 is None:
            continue
        idx = [k for k, s in enumerate(di["stamp_ns"]) if t0 <= s <= t1]
        idx = idx[::max(1, len(idx) // 60)]
        r = abs_depth.plane_distance_eval((ex.read(di["file"][k]).astype(np.float32) / 1000 for k in idx), K, it.value, it.u, float(p.get("sensor_offset_m", 0) or 0),
                                          float(p.get("sensor_offset_u_m", 0) or 0), tuple(p.get("roi") or (0.35, 0.35, 0.65, 0.65)), aim_deg_u=float(p.get("aim_deg_u", 2.0)))
        r["item"] = it.id
        res["plane"].append(r)
    return res


def run_fiducial_map(refs: ReferenceSet, work_dir, traj_csv, map_points, source="rgb", max_frames=120):
    """For each fiducial_board item: detect in RGB, pose from trajectory, map plane from the map -> scale_bar items."""
    from ..extract import Extracted
    from .. import se3
    ex = Extracted(work_dir)
    ts, T = _read_traj(traj_csv)
    out_items, details = [], []
    for it in refs.by_type("fiducial_board"):
        bm = BoardModel.from_item(it)
        if bm.kind != "marker":
            continue
        src = abs_depth.ExtractedSource(ex, "rgb")
        dets = []
        for j in range(0, len(src.det_stamps), 3):
            s = int(src.det_stamps[j])
            if s < ts[0] or s > ts[-1]:
                continue
            c = ab.detect_board(src.det_image(j), bm)
            if c is None:
                continue
            Ti, *_ = se3.interpolate_poses(ts.astype(float), T, np.array([float(s)]))
            dets.append({"corners": c, "T_world_cam": Ti[0]})
            if len(dets) >= max_frames:
                break
        r = abs_fid.fiducial_map_scale(dets, src.K_det, map_points, bm, it.id, it.eff_grade, it.instrument)
        details.append({k: v for k, v in r.items() if k != "items"} | {"item": it.id})
        out_items += r.get("items", [])
    return out_items, details


def expected_halfwidth(lengths_m, u_ref_m=0.002, pick_pt_m=0.012, confidence=0.95, target_pct=0.5) -> dict:
    """PLANNING number (P1.6 simple plan): expected 95 % CI half-width of the scale estimate if baselines of these lengths are measured with
    reference uncertainty ``u_ref_m`` and per-endpoint pick sigma ``pick_pt_m`` (same propagation as ``abs_scale.evaluate_scale``/``required_items``).
    Not a map property: it contains no map data.  PASS against ±target_pct needs |true error| + half-width <= target."""
    from scipy import stats
    L = np.asarray(lengths_m, float)
    ui = np.sqrt(u_ref_m ** 2 + 2 * pick_pt_m ** 2) / L
    u = 1 / np.sqrt(np.sum(1 / ui ** 2))
    n = len(L)
    t = float(stats.t.ppf(0.5 + confidence / 2, n - 1)) if n > 1 else 1.96
    hw = t * u * 100
    return {"n": n, "halfwidth_pct": hw, "u_pct": u * 100, "can_certify_within_pct": target_pct, "max_true_error_certifiable_pct": max(0.0, target_pct - hw),
            "level_if_>=2_directions": "EVALUATED" if n >= 3 else "INDICATIVE"}


# ------------------------------------------------------------------------------------------------------------ CLI
def _print_capture(c):
    """P1.7.1: what the capture-console reference could NOT contribute (skipped / unlinked / integrity)."""
    if not c:
        return
    integ = c.get("integrity") or {}
    if integ.get("problems"):
        print("  INTEGRITY PROBLEM (all items unusable): " + "; ".join(integ["problems"]))
    for x in c.get("skipped", []):
        print(f"  skipped   {x['id']} ({x.get('kind')}): {x['reason']}")
    for x in c.get("unlinked", []):
        print(f"  unlinked  {x['id']}: {x['reason']}")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="absacc", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("template"); p.add_argument("--out")
    p = sub.add_parser("check-reference"); p.add_argument("reference"); p.add_argument("--json", action="store_true")
    p = sub.add_parser("scale")
    p.add_argument("--reference"); p.add_argument("--measurements"); p.add_argument("--map"); p.add_argument("--voxel", type=float, default=0.01)
    p.add_argument("--target-pct", type=float, default=0.5); p.add_argument("--trajectory"); p.add_argument("--out"); p.add_argument("--dataset", default="")
    p.add_argument("--work", help="p14 cache dir (for fiducial map scale)")
    p = sub.add_parser("depth")
    p.add_argument("--reference", required=True); p.add_argument("--work", required=True); p.add_argument("--item"); p.add_argument("--source", default="ir", choices=["ir", "rgb"])
    p.add_argument("--stride", type=int, default=1); p.add_argument("--max-frames", type=int); p.add_argument("--out")
    p = sub.add_parser("selfcheck")
    p.add_argument("--result-dir", required=True); p.add_argument("--work"); p.add_argument("--user-remark", action="append", default=[]); p.add_argument("--out")
    p.add_argument("--no-sgbm", action="store_true"); p.add_argument("--compute-quality", action="store_true")
    p = sub.add_parser("report")
    p.add_argument("--dataset", required=True); p.add_argument("--reference"); p.add_argument("--measurements"); p.add_argument("--result-dir"); p.add_argument("--work")
    p.add_argument("--map"); p.add_argument("--trajectory"); p.add_argument("--voxel", type=float, default=0.01); p.add_argument("--target-pct", type=float, default=0.5)
    p.add_argument("--user-remark", action="append", default=[]); p.add_argument("--out", required=True); p.add_argument("--source", default="ir", choices=["ir", "rgb"])
    p.add_argument("--no-sgbm", action="store_true"); p.add_argument("--format", default="md,json,html")
    p = sub.add_parser("budget"); p.add_argument("--set", help="comma separated baseline lengths in m: expected CI half-width for exactly this set"); p.add_argument("--target-pct", type=float, default=0.5); p.add_argument("--u-ref-mm", type=float, default=2.0); p.add_argument("--pick-mm", type=float, default=12.0)
    p = sub.add_parser("retro-sheet"); p.add_argument("run_dir"); p.add_argument("--out")
    p = sub.add_parser("retro-import"); p.add_argument("filled"); p.add_argument("run_dir"); p.add_argument("--sheet"); p.add_argument("--out")
    p.add_argument("--link-tol", type=float, default=0.15)
    p = sub.add_parser("marker-sheet"); p.add_argument("--paper", default="A4", choices=["A4", "A3"]); p.add_argument("--ids", default="0,1,2,3"); p.add_argument("--out", required=True)
    p = sub.add_parser("import-capture-reference"); p.add_argument("session_dir"); p.add_argument("--run"); p.add_argument("--out")
    p.add_argument("--no-checksum", action="store_true"); p.add_argument("--force", action="store_true")
    p = sub.add_parser("evaluate-run"); p.add_argument("run_dir"); p.add_argument("--reference"); p.add_argument("--exclude-unrefined", action="store_true")
    p.add_argument("--sessions-root"); p.add_argument("--no-checksum", action="store_true")
    p.add_argument("--target-pct", type=float, default=0.5); p.add_argument("--json", action="store_true"); p.add_argument("--out")
    a = ap.parse_args(argv)

    if a.cmd == "retro-sheet":
        from . import abs_sheet
        m = abs_sheet.retro_sheet(a.run_dir, a.out)
        print(f"sheet written: {m['out_dir']}  candidates: {m['counts']}  ({m['seconds']} s)")
        print(abs_sheet.REF_STATUS)
        return 0
    if a.cmd == "retro-import":
        from . import abs_sheet
        r = abs_sheet.import_filled(a.filled, a.run_dir, a.sheet, a.out, a.link_tol)
        print(_dump(r))
        print(r["verdict"])
        return 0 if r["n_usable"] else 1
    if a.cmd == "marker-sheet":
        from . import abs_sheet
        r = abs_sheet.make_marker_sheets(a.out, a.paper, [int(x) for x in a.ids.split(",") if x != ""])
        print(_dump(r))
        return 0
    if a.cmd == "evaluate-run":
        r = evaluate_run(a.run_dir, a.reference, unrefined="exclude" if a.exclude_unrefined else "downweight", target_pct=a.target_pct,
                         sessions_root=a.sessions_root, verify_checksum=not a.no_checksum)
        if a.out:
            Path(a.out).write_text(_dump(r))
        if a.json:
            print(_dump(r))
        else:
            print(r["grade_statement"] + "\n" + r["statement"])
            print(f"reference: {r.get('reference_source_file') or '(none)'}  [{r.get('reference_format') or '-'}]")
            _print_capture(r.get("reference_capture"))
        return 0
    if a.cmd == "import-capture-reference":
        from . import abs_capref
        try:
            r = abs_capref.import_capture_reference(a.session_dir, a.run, a.out, verify_checksum=not a.no_checksum, force=a.force)
        except FileExistsError as e:
            print(f"ERROR: {e}")
            return 2
        print(_dump({k: v for k, v in r.items() if k != "document"}))
        print(r["verdict"])
        return 0 if r.get("written") and r.get("n_usable") else 1
    if a.cmd == "template":
        t = template_text()
        if a.out:
            Path(a.out).write_text(t); print("written", a.out)
        else:
            print(t)
        return 0
    if a.cmd == "check-reference":
        rs = load_reference(a.reference)
        r = check_report(rs)
        if a.json:
            print(_dump(r))
        else:
            print(r["verdict"])
            _print_capture(r.get("capture"))
            print(_dump(r))
        return 0 if r["ok_for_absolute"] else 1
    if a.cmd == "budget" and a.set:
        r = expected_halfwidth([float(x) for x in a.set.split(",")], a.u_ref_mm / 1e3, a.pick_mm / 1e3, target_pct=a.target_pct)
        print(_dump(r))
        return 0
    if a.cmd == "budget":
        rows = required_items(a.target_pct / 100, 0.95, u_ref_m=a.u_ref_mm / 1e3, sigma_pt_m=a.pick_mm / 1e3)
        print(_dump(rows))
        return 0

    outd = Path(getattr(a, "out", None) or ".") if getattr(a, "out", None) else None
    if outd:
        outd.mkdir(parents=True, exist_ok=True)

    if a.cmd == "scale":
        rs = load_reference(a.reference) if a.reference else ReferenceSet(a.dataset, [], {})
        meas = json.loads(Path(a.measurements).read_text()) if a.measurements else None
        if meas is not None:
            mrs = items_from_measurements(meas, a.dataset)
            rs.items += [i for i in mrs.items if i.id not in {x.id for x in rs.items}]
        P = _load_map_points(a.map) if a.map else None
        traj = _read_traj(a.trajectory) if a.trajectory else None
        extra = []
        if a.work and a.trajectory and P is not None:
            extra, det = run_fiducial_map(rs, a.work, a.trajectory, P)
            rs.items += extra
        r = evaluate_scale(rs, meas, P, a.voxel, target_rel=a.target_pct / 100, trajectory=traj)
        r["references"] = check_report(rs)
        print(r["statement"])
        if outd:
            (outd / "scale.json").write_text(_dump(r))
        return 0
    if a.cmd == "depth":
        rs = load_reference(a.reference)
        res = run_depth_items(rs, a.work, a.source, a.item, a.stride, a.max_frames, a.out)
        if res["board"]:
            print(res["board"]["statement"])
        for p_ in res["plane"]:
            print(p_.get("statement") or f"plane {p_['item']}: bias {p_['bias_mm']:+.1f} ± {p_['u_total_mm']:.1f} mm")
        if not res["board"] and not res["plane"]:
            print(NOT_EVALUATED_TXT)
        if outd:
            (outd / "depth.json").write_text(_dump(res))
        return 0
    if a.cmd == "selfcheck":
        s = abs_selfcheck.selfcheck(a.result_dir, a.work, a.user_remark, with_sgbm=not a.no_sgbm, compute_map_quality=a.compute_quality)
        print(abs_selfcheck.SECTION_TITLE)
        for m in s["metrics"]:
            print(f"  [grade {m['grade']}: consistency only] {m['name']} = {m['value']:.4g} {m['unit']}")
        for d in s["d_items"]:
            print(f"  [grade D: REJECTED] {d['remark']}")
        if outd:
            (outd / "selfcheck.json").write_text(_dump(s))
        return 0
    if a.cmd == "report":
        rs = load_reference(a.reference) if a.reference else ReferenceSet(a.dataset, [], {})
        meas = json.loads(Path(a.measurements).read_text()) if a.measurements else None
        if meas:
            mrs = items_from_measurements(meas, a.dataset)
            rs.items += [i for i in mrs.items if i.id not in {x.id for x in rs.items}]
        outd.mkdir(parents=True, exist_ok=True)
        P = _load_map_points(a.map) if a.map else None
        traj = _read_traj(a.trajectory) if a.trajectory else None
        fid = None
        if a.work and a.trajectory and P is not None and rs.by_type("fiducial_board"):
            ex_items, det = run_fiducial_map(rs, a.work, a.trajectory, P)
            rs.items += ex_items
            fid = det[0] if det and det[0].get("ok") else None
        scale = evaluate_scale(rs, meas, P, a.voxel, target_rel=a.target_pct / 100, trajectory=traj) if rs.items else None
        depth, plane, figs = None, None, {}
        if a.work and (rs.by_type("fiducial_board") or rs.by_type("plane_distance")):
            d = run_depth_items(rs, a.work, a.source, None, 1, None, outd)
            depth, plane = d["board"], d["plane"]
            if d.get("depth_plot"):
                figs["depth_plot"] = Path(d["depth_plot"]).name
        theory = abs_depth.theory_depth_error(np.linspace(0.3, 4.0, 38))
        figs["theory_plot"] = Path(abs_depth.plot_theory(outd / "theory_depth_error.png")).name
        sc = abs_selfcheck.selfcheck(a.result_dir, a.work, a.user_remark, with_sgbm=not a.no_sgbm) if a.result_dir else None
        rep = abs_report.build_report(a.dataset, sc, check_report(rs) if (rs.items or a.reference) else None, scale, depth, plane, fid, theory, figs)
        paths = abs_report.write_report(rep, outd, "absacc_report", tuple(a.format.split(",")))
        print(_dump(paths))
        print(rep["json"]["verdict"]["scale"]); print(rep["json"]["verdict"]["depth"])
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
