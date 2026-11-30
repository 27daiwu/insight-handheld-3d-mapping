"""P1.5 D — absolute SCALE evaluation of a map from independent length references (grade A/B only).

Model: for reference item i the map length d_i (two picked map points) and the independently measured length L_i (1-sigma u_i):
    r_i = d_i / L_i                 map-over-truth ratio (>1: map too large).  Correction factor to apply to the map: s = 1/r.
    u(r_i)/r_i^2 ~ (u_i / L_i)^2 + (sigma_d / d_i)^2           reference uncertainty (+) picking uncertainty
    sigma_d = sqrt(sigma_a^2 + sigma_b^2),   sigma_pt^2 = (voxel/sqrt12)^2 + sigma_surf^2 + sigma_click^2
sigma_surf is the robust local plane-fit noise of the map around the picked point, sigma_click the operator's picking error.
Aggregate: Huber-IRLS inverse-variance mean of r_i, Birge-ratio inflation if the items disagree (chi2/dof > 1), Student-t
confidence interval with n-1 dof, plus fully-correlated systematic part (items' ``u_sys_rel``).

Statement levels (see docs/P15_ABSOLUTE_ACCURACY.md):
    NOT_EVALUATED  no usable grade-A/B length item
    INDICATIVE     1-2 informative items, or all along (nearly) one direction: item-level numbers only, no map-wide claim
    EVALUATED      >=3 informative items spanning >=2 directions (>=30 deg apart): scale CI with a pass/fail against target
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Optional

import numpy as np
from scipy import stats

from .abs_ref import RefItem, ReferenceSet, LENGTH_TYPES

DEFAULT_PICK_SIGMA_M = 0.012      # per endpoint, used when no map points are given (voxel 10 mm, surface noise ~6 mm, click ~5 mm)
UNINFORMATIVE_REL = 0.05          # items whose relative uncertainty exceeds this do not count toward n
MIN_ITEMS_EVALUATED = 3
MIN_DIR_ANGLE_DEG = 30.0


# ------------------------------------------------------------------------------------------------------ picking noise
class LocalSurface:
    """Local surface-noise estimator on a map point cloud (robust plane fit in a ball)."""

    def __init__(self, points: np.ndarray, voxel: float = 0.01, radius: float = 0.05):
        from scipy.spatial import cKDTree
        self.P = np.asarray(points, np.float64)
        self.tree = cKDTree(self.P)
        self.voxel, self.radius = voxel, radius

    def sigma_surf(self, p) -> Optional[float]:
        idx = self.tree.query_ball_point(np.asarray(p, float), self.radius)
        if len(idx) < 12:
            return None
        Q = self.P[idx]
        c = np.median(Q, 0)
        _, _, Vt = np.linalg.svd(Q - c, full_matrices=False)
        r = (Q - c) @ Vt[2]
        return float(1.4826 * np.median(np.abs(r - np.median(r))))

    def nearest_dist(self, p) -> float:
        return float(self.tree.query(np.asarray(p, float))[0])


def pick_sigma_point(surface: Optional[LocalSurface], p=None, voxel: float = 0.01, click_m: Optional[float] = None) -> dict:
    """1-sigma of a single picked map point (m).  Isotropic (conservative: the projection on the measuring direction is <= this)."""
    click = max(voxel, 0.005) if click_m is None else click_m
    s_vox = voxel / math.sqrt(12.0)
    s_surf, src = 0.0, "assumed"
    if surface is not None and p is not None:
        s = surface.sigma_surf(p)
        if s is not None:
            s_surf, src = s, "local_plane_fit"
    if src == "assumed":
        tot = DEFAULT_PICK_SIGMA_M
        return {"sigma_pt_m": tot, "source": "default (no map points)", "voxel_m": voxel, "sigma_surf_m": None, "sigma_click_m": click}
    return {"sigma_pt_m": float(math.sqrt(s_vox ** 2 + s_surf ** 2 + click ** 2)), "source": src, "voxel_m": voxel,
            "sigma_surf_m": s_surf, "sigma_click_m": click}


# ------------------------------------------------------------------------------------------------------ helpers
def _endpoints(it: RefItem, meas_by_id: dict, traj=None):
    """-> (a, b, source) map-space endpoints (np arrays) or (None, None, why)."""
    p = it.params
    a, b = p.get("a_map") or p.get("a"), p.get("b_map") or p.get("b")
    src = "item"
    mid = p.get("measurement_id")
    if (a is None or b is None) and mid is not None and str(mid) in meas_by_id:
        m = meas_by_id[str(mid)]
        a, b, src = m.get("a"), m.get("b"), f"measurements.json:{mid}"
    if it.type == "trajectory_length" and (a is None or b is None):
        t0, t1 = p.get("t0_ns"), p.get("t1_ns")
        if traj is not None and t0 is not None and t1 is not None:
            ts, T = traj
            pos = T[:, :3, 3]
            a = [float(np.interp(t0, ts, pos[:, k])) for k in range(3)]
            b = [float(np.interp(t1, ts, pos[:, k])) for k in range(3)]
            src = "trajectory (along-track displacement, NOT a map measurement)"
    if a is None or b is None:
        return None, None, "no map endpoints (a/b or measurement_id)"
    a, b = np.asarray(a, float), np.asarray(b, float)
    if a.shape != (3,) or b.shape != (3,) or not np.all(np.isfinite([*a, *b])):
        return None, None, "invalid endpoints"
    return a, b, src


def _wmean(r, u, c=1.5, iters=20):
    """Huber-IRLS inverse-variance mean.  Returns (mean, u_stat, weights_eff)."""
    r, u = np.asarray(r, float), np.asarray(u, float)
    w0 = 1.0 / u ** 2
    m = float(np.sum(w0 * r) / np.sum(w0))
    h = np.ones_like(r)
    for _ in range(iters if len(r) > 2 else 0):
        z = np.abs(r - m) / u
        h = np.where(z <= c, 1.0, c / np.maximum(z, 1e-12))
        m2 = float(np.sum(h * w0 * r) / np.sum(h * w0))
        if abs(m2 - m) < 1e-12:
            m = m2
            break
        m = m2
    return m, float(1.0 / math.sqrt(np.sum(w0))), h


def _dir_groups(dirs: np.ndarray):
    """Greedy clusters of directions (sign-insensitive) with angle >= MIN_DIR_ANGLE_DEG apart."""
    reps, lab = [], []
    cmin = math.cos(math.radians(MIN_DIR_ANGLE_DEG))
    for d in dirs:
        for k, r in enumerate(reps):
            if abs(float(d @ r)) > cmin:
                lab.append(k)
                break
        else:
            reps.append(d)
            lab.append(len(reps) - 1)
    return reps, lab


def required_items(target_rel: float = 0.005, confidence: float = 0.95, lengths=(1, 2, 3, 5, 10), u_ref_m: float = 0.002,
                   sigma_pt_m: float = 0.012, n_max: int = 200) -> list:
    """How many equal-length items are needed so that the CI half-width <= target_rel/2 (so that a true error up to target/2 can
    be *certified* within +-target).  Uses the same propagation as ``evaluate_scale``; returns one row per length."""
    rows = []
    for L in lengths:
        ui = math.sqrt((u_ref_m / L) ** 2 + 2 * sigma_pt_m ** 2 / L ** 2)
        need = None
        for n in range(1, n_max + 1):
            t = stats.t.ppf(0.5 + confidence / 2, max(n - 1, 1)) if n > 1 else 1.96
            if t * ui / math.sqrt(n) <= target_rel / 2 and n >= MIN_ITEMS_EVALUATED:
                need = n
                break
        rows.append({"length_m": L, "u_item_rel": ui, "u_item_pct": ui * 100, "n_needed_for_halfwidth_target/2": need,
                     "single_item_halfwidth_pct": 1.96 * ui * 100})
    return rows


# ------------------------------------------------------------------------------------------------------ main
def evaluate_scale(refs, measurements=None, map_points=None, voxel: float = 0.01, click_m: Optional[float] = None,
                   confidence: float = 0.95, target_rel: float = 0.005, trajectory=None, pick_sigma_pt: Optional[float] = None) -> dict:
    """refs: ReferenceSet | list[RefItem].  measurements: console measurements.json list (to resolve measurement_id).
    map_points: (N,3) map cloud for local picking-noise estimation.  trajectory: (stamps_ns, T[N,4,4]) for trajectory_length items.
    Returns a JSON-serialisable dict (see ``statement``/``level``)."""
    items = refs.items if isinstance(refs, ReferenceSet) else list(refs)
    meas_by_id = {str(m.get("id")): m for m in (measurements or [])}
    surf = LocalSurface(np.asarray(map_points), voxel) if map_points is not None and len(map_points) else None
    rows, skipped = [], []
    for it in items:
        if it.type not in LENGTH_TYPES:
            continue
        if not it.usable:
            skipped.append({"id": it.id, "reason": "not usable as reference: " + "; ".join(it.problems)[:300], "claimed": it.grade, "effective": it.eff_grade})
            continue
        a, b, src = _endpoints(it, meas_by_id, trajectory)
        if a is None:
            skipped.append({"id": it.id, "reason": src})
            continue
        d = float(np.linalg.norm(b - a))
        if d < 1e-6 or not it.value:
            skipped.append({"id": it.id, "reason": "zero length"})
            continue
        if pick_sigma_pt is not None:
            sa = sb = {"sigma_pt_m": pick_sigma_pt, "source": "user"}
        else:
            sa, sb = (pick_sigma_point(surf, a, voxel, click_m), pick_sigma_point(surf, b, voxel, click_m))
        is_traj = it.type == "trajectory_length"
        sig_d = 0.0 if is_traj else math.sqrt(sa["sigma_pt_m"] ** 2 + sb["sigma_pt_m"] ** 2)
        if is_traj:
            sig_d = 0.003 + 0.01 * d                  # trajectory: nominal; never a map-quality claim
        if it.params.get("sigma_d_m") is not None:    # items that carry their own measured map-side uncertainty (fiducial_map_scale)
            sig_d = float(it.params["sigma_d_m"])
        L, uL = float(it.value), float(it.u)
        r = d / L
        u_rel = math.sqrt((uL / L) ** 2 + (sig_d / d) ** 2)
        direction = (b - a) / d
        rows.append({"id": it.id, "type": it.type, "grade": it.eff_grade, "source": src, "map_m": d, "ref_m": L, "u_ref_m": uL,
                     "sigma_pick_m": sig_d, "pick_source": sa["source"], "ratio_map_over_ref": r, "u_ratio_rel": u_rel,
                     "residual_mm": (d - L) * 1e3, "residual_pct": (r - 1) * 100, "u_residual_mm": u_rel * L * 1e3,
                     "z": (d - L) / (L * u_rel), "informative": u_rel <= UNINFORMATIVE_REL, "direction": direction.tolist(),
                     "u_sys_rel": float(it.params.get("u_sys_rel", 0.0) or 0.0), "is_trajectory": is_traj,
                     "dominant_axis": "xyz"[int(np.argmax(np.abs(direction)))], "vertical": bool(abs(direction[2]) > 0.8)})
    out = {"kind": "absolute_scale", "n_items_total": len(rows), "items": rows, "skipped": skipped, "confidence": confidence,
           "target_rel": target_rel, "voxel_m": voxel,
           "pick_sigma_note": "per-endpoint sigma from voxel/sqrt12 (+) local plane-fit noise (+) click error; default %.1f mm without map points" % (DEFAULT_PICK_SIGMA_M * 1e3)}
    inf = [r for r in rows if r["informative"]]
    out["n_informative"] = len(inf)
    if not inf:
        out.update(level="NOT_EVALUATED", grade="none",
                   statement="NOT EVALUATED - no independent length reference of grade A/B with stated uncertainty (informative items: 0)."
                             + ("" if not skipped else f" {len(skipped)} reference item(s) were rejected/unusable (see 'skipped')."))
        return out
    r_ = np.array([x["ratio_map_over_ref"] for x in inf])
    u_ = np.array([x["u_ratio_rel"] * x["ratio_map_over_ref"] for x in inf])
    m, u_stat, hub = _wmean(r_, u_)
    n = len(inf)
    chi2 = float(np.sum(((r_ - m) / u_) ** 2))
    dof = n - 1
    birge = max(1.0, math.sqrt(chi2 / dof)) if dof >= 1 else 1.0
    p_chi = float(stats.chi2.sf(chi2, dof)) if dof >= 1 else None
    w0 = 1 / u_ ** 2
    u_sys = float(np.sum(w0 * np.array([x["u_sys_rel"] for x in inf])) / np.sum(w0)) * m
    u_tot = math.sqrt((u_stat * birge) ** 2 + u_sys ** 2)
    tcrit = float(stats.t.ppf(0.5 + confidence / 2, dof)) if dof >= 1 else float(stats.norm.ppf(0.5 + confidence / 2))
    lo, hi = m - tcrit * u_tot, m + tcrit * u_tot
    dirs = np.array([x["direction"] for x in inf])
    reps, lab = _dir_groups(dirs)
    lengths = [x["ref_m"] for x in inf]
    grades = sorted({x["grade"] for x in inf})
    traj_only = all(x["is_trajectory"] for x in inf)
    n_dirs = len(reps)
    if n >= MIN_ITEMS_EVALUATED and n_dirs >= 2 and not traj_only:
        level = "EVALUATED"
    else:
        level = "INDICATIVE"
    agg = {"ratio_map_over_ref": m, "scale_error_pct": (m - 1) * 100, "correction_factor_s": 1 / m, "u_ratio": u_tot, "u_pct": u_tot * 100,
           "ci": [lo, hi], "ci_pct": [(lo - 1) * 100, (hi - 1) * 100], "t_crit": tcrit, "dof": dof, "chi2": chi2, "p_chi2": p_chi,
           "birge_ratio": birge, "u_sys_ratio": u_sys, "u_stat_ratio": u_stat, "huber_weights": hub.tolist()}
    out["aggregate"] = agg
    # anisotropy ------------------------------------------------------------------------------------------------
    groups = {}
    for x in inf:
        k = "vertical(z)" if x["vertical"] else "horizontal:" + x["dominant_axis"]
        groups.setdefault(k, []).append(x)
    gres = {}
    for k, g in groups.items():
        rr = np.array([x["ratio_map_over_ref"] for x in g]); uu = np.array([x["u_ratio_rel"] * x["ratio_map_over_ref"] for x in g])
        mm, us, _ = _wmean(rr, uu)
        gres[k] = {"n": len(g), "ratio": mm, "u": us, "scale_error_pct": (mm - 1) * 100}
    an = {"groups": gres, "n_directions_30deg": n_dirs}
    ks = [k for k in gres]
    if len(ks) >= 2:
        k0, k1 = sorted(ks, key=lambda k: -gres[k]["n"])[:2]
        zz = (gres[k0]["ratio"] - gres[k1]["ratio"]) / math.hypot(gres[k0]["u"], gres[k1]["u"])
        an.update(assessable=True, compared=[k0, k1], z=zz, suspected=bool(abs(zz) > 2.5),
                  note="difference between the two largest direction groups, z=%.2f (|z|>2.5 -> anisotropy/axis-dependent error suspected)" % zz)
    else:
        an.update(assessable=False, note="all informative items lie along one axis group (%s): anisotropy NOT assessable" % (ks[0] if ks else "-"))
    out["anisotropy"] = an
    # length dependence -----------------------------------------------------------------------------------------
    ld = {"assessable": False, "note": "needs >=3 informative items with length ratio >= 1.5"}
    if n >= 3 and max(lengths) / min(lengths) >= 1.5:
        Lr = np.array([x["ref_m"] for x in inf]); dd = np.array([x["map_m"] for x in inf])
        sg = np.array([math.hypot(x["u_ref_m"], x["sigma_pick_m"]) for x in inf])
        A = np.stack([np.ones(n), Lr], 1) / sg[:, None]; yv = dd / sg
        coef, *_ = np.linalg.lstsq(A, yv, rcond=None)
        cov = np.linalg.inv(A.T @ A)
        res = yv - A @ coef
        infl = max(1.0, math.sqrt(float(res @ res) / max(n - 2, 1))) if n > 2 else 1.0
        ld = {"assessable": True, "offset_mm": float(coef[0] * 1e3), "u_offset_mm": float(math.sqrt(cov[0, 0]) * infl * 1e3),
              "slope_ratio": float(coef[1]), "u_slope": float(math.sqrt(cov[1, 1]) * infl),
              "note": "d = offset + slope*L: a constant offset (picking/endpoint bias) vs a proportional scale error"}
    out["length_dependence"] = ld
    # levels / wording ---------------------------------------------------------------------------------------------
    best = "A" if "A" in grades else "B"
    out["grade"] = best if level == "EVALUATED" else f"{best} (indicative)"
    out["level"] = level
    lens = f"{min(lengths):.2f}-{max(lengths):.2f} m"
    if level == "EVALUATED":
        within = (-target_rel <= (lo - 1)) and ((hi - 1) <= target_rel)
        outside = (lo - 1 > target_rel) or (hi - 1 < -target_rel)
        verdict = "PASS" if within else ("FAIL" if outside else "INCONCLUSIVE")
        out["verdict_vs_target"] = {"target_pct": target_rel * 100, "result": verdict}
        out["statement"] = (f"Map scale error (map/reference - 1) = {agg['scale_error_pct']:+.2f} % (95 % CI {agg['ci_pct'][0]:+.2f} .. {agg['ci_pct'][1]:+.2f} %), "
                            f"n={n} independent grade-{'/'.join(grades)} length items, lengths {lens}, {n_dirs} direction groups; "
                            f"uncertainty includes reference uncertainty and picking noise; target +-{target_rel * 100:.2f} %: {verdict}."
                            + (f" Items disagree (chi2/dof={chi2 / max(dof, 1):.1f}, p={p_chi:.3g}): uncertainty inflated x{birge:.2f}." if birge > 1.05 else "")
                            + (" ANISOTROPY suspected (see anisotropy)." if an.get("suspected") else ""))
    else:
        why = []
        if n < MIN_ITEMS_EVALUATED:
            why.append(f"n={n} < {MIN_ITEMS_EVALUATED} informative items")
        if n_dirs < 2:
            why.append("all items along one direction")
        if traj_only:
            why.append("only trajectory (not map) items")
        out["statement"] = ("INDICATIVE ONLY (" + "; ".join(why) + f"): item-level comparison, no map-wide scale claim. Items: "
                            + "; ".join(f"{x['id']}: map {x['map_m']:.3f} m vs ref {x['ref_m']:.3f}+-{x['u_ref_m'] * 1e3:.1f} mm -> {x['residual_pct']:+.2f} % (+-{x['u_ratio_rel'] * 100:.2f} %)" for x in inf))
    uninf = [x for x in rows if not x["informative"]]
    if uninf:
        out["statement"] += f" {len(uninf)} item(s) excluded as uninformative (relative uncertainty > {UNINFORMATIVE_REL * 100:.0f} %): {[x['id'] for x in uninf]}."
    out["budget_hint"] = required_items(target_rel, confidence, u_ref_m=float(np.median([x['u_ref_m'] for x in inf])),
                                        sigma_pt_m=float(np.median([x['sigma_pick_m'] for x in inf if not x['is_trajectory']] or [DEFAULT_PICK_SIGMA_M * math.sqrt(2)])) / math.sqrt(2))
    return out
