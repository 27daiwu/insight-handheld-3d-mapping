"""P1.5 D — self-consistency metrics gathered in ONE clearly separated section ("自洽指标（非绝对精度）").

Every number carries an evidence grade:
    C  cross-sensor / cross-method / internal consistency  -> "consistency only"
    D  user remark / recollection                           -> listed for transparency, REJECTED as reference, no error is computed
NOTHING here may be reported as absolute accuracy.  ``invariance`` documents, per metric, what a uniform map scale error does to it
(the reason none of them can see a scale error).
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Optional

import numpy as np

SECTION_TITLE = "自洽指标（非绝对精度） / Self-consistency metrics (NOT absolute accuracy)"
BANNER = ("These numbers compare the system with itself or with another estimate derived from the same sensors. A map that is uniformly "
          "too small/large by any factor can have identical values of every metric below (see ablation). They are grade C (consistency only).")

# what a uniform scale s applied to the whole map (points+trajectory) does to each metric
INVARIANCE = {
    "loop_closure_error": "a uniform scale s multiplies it by s: a map that is 3 % too small shows a 3 % SMALLER error (looks slightly better); cannot reveal the error",
    "plane_thickness_mad": "multiplied by s at most; the ablation shows a pure shift of the map relative to the patch grid changes it by more than a 3 % scale change",
    "plane_thickness_p90": "as plane_thickness_mad",
    "bimodal_fraction": "unchanged by a uniform scale",
    "plane0_mad": "multiplied by s; RANSAC plane choice makes it unstable anyway",
    "curvature_p99": "fixed 3 cm radius: practically unchanged by a 3 % scale change",
    "vio_vs_visual_scale_ratio": "ratio of two estimates that share the same camera calibration/IMU: a common error in baseline, focal length or IMU scale cancels",
    "native_vs_sgbm": "SGBM uses the same calibration (f, B) as the native depth: a common calibration error cancels",
    "retention": "unchanged by a uniform scale",
    "trajectory_start_end_gap": "multiplied by s; says nothing about scale",
}


def _g(d, *ks, default=None):
    for k in ks:
        if not isinstance(d, dict) or k not in d or d[k] is None:
            return default
        d = d[k]
    return d


def metrics_from_report(rep: dict) -> list:
    """Extract the self-consistency numbers from a p14 ``mapping_report.json`` (or the p15 pipeline's equivalent)."""
    out = []

    def add(name, value, unit, source, note="", grade="C"):
        if value is not None:
            out.append({"name": name, "value": value, "unit": unit, "grade": grade, "source": source, "meaning": note,
                        "invariance": INVARIANCE.get(name.split(":")[0], "")})
    tr = rep.get("trajectory") or {}
    sc = _g(tr, "translation", "scale_vio_to_vis")
    if not (_g(tr, "translation", "edges_vis", default=0) or 0):
        sc = None                                         # no visual edges (e.g. white wall): the stored 1.0 is a default, not an estimate
    add("vio_vs_visual_scale_ratio", sc, "ratio", "mapping_report.trajectory.translation.scale_vio_to_vis",
        "global LSQ scale of visual (IR+depth PnP) translation over VIO translation: both from the same camera/IMU; NOT absolute scale")
    cv = tr.get("loop_crossval") or {}
    add("loop_closure_error:median", _g(cv, "trans_median_m"), "m", "trajectory.loop_crossval", "3-fold cross-validated loop relative-pose error vs trajectory prediction")
    add("loop_closure_error:p90", _g(cv, "trans_p90_m"), "m", "trajectory.loop_crossval")
    add("loop_closure_error:rot_median", _g(cv, "rot_median_deg"), "deg", "trajectory.loop_crossval")
    sm = tr.get("smoothness_rgb_rate") or {}
    add("trajectory_start_end_gap", _g(sm, "start_end_m"), "m", "trajectory.smoothness_rgb_rate", "only a drift indicator if the path was meant to close")
    h = _g(rep, "map_quality", "headline", default={}) or {}
    for k, nm, unit in (("thick_mad_mm", "plane_thickness_mad", "mm"), ("thick_p90_mm", "plane_thickness_p90", "mm"), ("bimodal_frac", "bimodal_fraction", ""),
                        ("plane0_mad_mm", "plane0_mad", "mm"), ("retention", "retention", ""), ("curv_p99", "curvature_p99", "")):
        add(nm, h.get(k), unit, f"map_quality.headline.{k}", "surface self-consistency of the fused map")
    return out


def sgbm_vs_native(ex, n: int = 12, fB: Optional[float] = None, z_range=(0.5, 4.0)) -> dict:
    """Native depth vs SGBM re-computed from the same IR pair with the same calibration (grade C).  Reports the implied disparity offset
    d_native - d_sgbm per range bin (px).  Requires an ``Extracted`` work dir."""
    import cv2
    from ..calib import stereo_baseline
    from ..slam import vo
    di, li, ri = ex.index("depth"), ex.index("left"), ex.index("right")
    cam, rc = ex.cams["left_info"], ex.cams["right_info"]
    B = stereo_baseline(cam, rc)
    fB = fB or cam.fx * B
    edges = np.array([0.5, 1.0, 1.5, 2.0, 3.0, 4.0])
    acc = [[] for _ in range(len(edges) - 1)]
    sel = np.linspace(0, len(di["stamp_ns"]) - 1, n).astype(int)
    used = 0
    for k in sel:
        t = di["stamp_ns"][k]
        jl, jr = int(np.argmin(np.abs(li["stamp_ns"] - t))), int(np.argmin(np.abs(ri["stamp_ns"] - t)))
        if li["stamp_ns"][jl] != t:
            continue
        L, R = ex.read(li["file"][jl], 0), ex.read(ri["file"][jr], 0)
        zs = vo.depth_from_stereo(L, R, cam.fx, B, z_range[1] + 1)
        zd = ex.read(di["file"][k]).astype(np.float32) / 1000.0
        m = (zs > z_range[0]) & (zd > z_range[0]) & (zd < z_range[1])
        if m.sum() < 2000:
            continue
        used += 1
        dn, ds = fB / zd[m], fB / zs[m]
        off = dn - ds
        zz = zd[m]
        ix = np.searchsorted(edges, zz, side="right") - 1
        for b in range(len(edges) - 1):
            mm = ix == b
            if mm.sum() > 200:
                acc[b].append((float(np.median(off[mm])), float(np.median(zz[mm] / zs[m][mm] - 1))))
    rows = []
    for b in range(len(edges) - 1):
        if acc[b]:
            a = np.array(acc[b])
            off = float(np.median(a[:, 0]))
            rows.append({"range_m": [float(edges[b]), float(edges[b + 1])], "frames": len(a), "disparity_offset_native_minus_sgbm_px": off,
                         "depth_ratio_native_over_sgbm_minus1_pct": float(np.median(a[:, 1]) * 100),
                         "informative": bool(abs(off) < 2.0)})
    return {"grade": "C", "label": "native depth vs SGBM(same IR pair, same calibration): CONSISTENCY ONLY", "frames_used": used, "by_range": rows}


def vio_displacement(rep_or_traj_csv) -> dict:
    """Net displacement / path length of the trajectory (for context against user remarks only)."""
    p = Path(rep_or_traj_csv)
    a = np.loadtxt(p, delimiter=",", skiprows=1, ndmin=2)
    P = a[:, 1:4]
    u, s, vt = np.linalg.svd(P[:, :2] - P[:, :2].mean(0))
    ext = float(np.ptp(P[:, :2] @ vt[0]))
    return {"path_m": float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()), "net_m": float(np.linalg.norm(P[-1] - P[0])), "dominant_axis_extent_m": ext}


def selfcheck(result_dir, work_dir=None, user_remarks: Optional[list] = None, with_sgbm: bool = True, compute_map_quality: bool = False,
              max_points: int = 2_000_000) -> dict:
    """result_dir: p14 final dir or p15 run dir (mapping_report.json, map.ply, trajectory.csv).  work_dir: p14 cache (``extracted``) for SGBM."""
    rd = Path(result_dir)
    rep = {}
    for nm in ("mapping_report.json",):
        if (rd / nm).exists():
            rep = json.loads((rd / nm).read_text())
    out = {"section_title": SECTION_TITLE, "banner": BANNER, "result_dir": str(rd), "metrics": [], "d_items": [], "notes": []}
    out["metrics"] = metrics_from_report(rep)
    if not out["metrics"] or compute_map_quality:
        ply = rd / "map.ply"
        if ply.exists():
            from ..p14 import geomq
            q = geomq.evaluate_map(geomq.load_points(ply, max_points))
            out["metrics"] += metrics_from_report({"map_quality": q})
            out["notes"].append(f"map quality computed from {ply.name} (max {max_points} pts)")
    if work_dir and with_sgbm:
        try:
            from ..extract import Extracted
            ex = Extracted(work_dir)
            s = sgbm_vs_native(ex)
            out["sgbm_vs_native"] = s
        except Exception as e:                               # noqa: BLE001
            out["notes"].append(f"sgbm_vs_native not computed: {e}")
    tcsv = rd / "trajectory.csv"
    disp = vio_displacement(tcsv) if tcsv.exists() else None
    out["trajectory_displacement"] = disp
    for r in (user_remarks or []):
        out["d_items"].append({"grade": "D", "remark": r, "status": "REJECTED as reference (estimate/recollection, no instrument, no uncertainty)",
                               "context_only": ("trajectory net displacement %.2f m / dominant-axis extent %.2f m (from the system itself)" % (disp["net_m"], disp["dominant_axis_extent_m"])) if disp else None,
                               "error_computed": None})
    out["invariance_table"] = INVARIANCE
    return out


def ablation_uniform_scale(points: np.ndarray, s: float = 0.97, max_points: int = 400_000) -> dict:
    """The key demonstration: multiply a map by ``s`` (and 1/s, and a pure SHIFT as nuisance baseline) and re-run the self-consistency metrics.
    A uniform scale error is invisible to them: their change is within the variation caused by merely shifting the map relative to the patch
    grid.  Only a reference-based check (``abs_scale.evaluate_scale``) sees it."""
    from ..p14 import geomq
    rng = np.random.default_rng(0)
    P = np.asarray(points, np.float64)
    if len(P) > max_points:
        P = P[rng.choice(len(P), max_points, replace=False)]
    H = {"original": geomq.evaluate_map(P)["headline"], f"scaled_{s}": geomq.evaluate_map(P * s)["headline"],
         f"scaled_{1 / s:.4f}": geomq.evaluate_map(P / s)["headline"], "shifted_nuisance": geomq.evaluate_map(P + np.array([0.071, 0.043, 0.029]))["headline"]}
    a = H["original"]
    rel = {}
    for nm, h in H.items():
        rel[nm] = {k: ((h[k] / a[k] - 1) * 100 if isinstance(a.get(k), (int, float)) and a.get(k) not in (0, None) and isinstance(h.get(k), (int, float)) else None) for k in a}
    return {"scale": s, "headlines": H, "relative_change_pct_vs_original": rel,
            "headline_original": H["original"], "headline_scaled": H[f"scaled_{s}"]}
