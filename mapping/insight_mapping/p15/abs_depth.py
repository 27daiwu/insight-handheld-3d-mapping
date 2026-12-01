"""P1.5 D — depth accuracy of the NATIVE depth stream against independent references.

Modes
  board   known-size fiducial board (ArUco/AprilTag/checkerboard) seen by the left IR camera (= the depth frame, no extrinsic) or by the
          RGB camera (extrinsic RGB<-depth from TF + time-offset compensation by board-pose interpolation).  PnP with the calibrated
          intrinsics gives the true plane depth per pixel, independent of depth and VIO.  Evidence grade = grade of the board item.
  plane   sensor-to-plane distance by laser (reference item type plane_distance).
  theory  stereo-geometry expectation (grade C, never a measurement).

All comparisons are expressed as residual = z_native - z_reference (m), positive = depth too far.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from . import abs_board as ab

RANGE_EDGES = (0.3, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0)
RADIAL_EDGES = (0, 80, 160, 240, 320, 420)           # px from principal point
INCID_EDGES = (0, 15, 30, 45, 60, 75)                # deg between board normal and the pixel ray
GROSS_CUT_M = 0.25
FB_DEFAULT = 307.385 * 0.1001                        # f*B [m*px] of the Insight 9 (informational default for the theory curve)


# ----------------------------------------------------------------------------------------------------------- sources
class BoardSource:
    """Abstract frame provider: depth frames + detection frames (IR-left or RGB)."""
    mode = "ir"
    K_det = None
    K_dep = None
    T_dep_from_det = None                         # None for ir mode; 4x4 detection-frame -> depth-frame for rgb mode
    dep_stamps = np.zeros(0, np.int64)
    det_stamps = np.zeros(0, np.int64)

    def depth(self, i) -> np.ndarray:             # float32 metres, 0 invalid, shape (H,W)
        raise NotImplementedError

    def det_image(self, j) -> np.ndarray:         # uint8 gray/BGR
        raise NotImplementedError


class ExtractedSource(BoardSource):
    """Real data: ``Extracted`` work dir (p14 cache)."""

    def __init__(self, ex, mode: str = "ir", stride: int = 1):
        from ..calib import rectified_model
        self.ex, self.mode = ex, mode
        self.di = ex.index("depth")
        self.dep_stamps = np.asarray(self.di["stamp_ns"], np.int64)
        self.K_dep = rectified_model(ex.cams["depth_info"]).K_mat.astype(np.float64)
        if mode == "ir":
            self.li = ex.index("left")
            self.det_stamps = np.asarray(self.li["stamp_ns"], np.int64)
            self.K_det = rectified_model(ex.cams["left_info"]).K_mat.astype(np.float64)
        else:
            self.li = ex.index("rgb")
            self.det_stamps = np.asarray(self.li["stamp_ns"], np.int64)
            cam = ex.cams["rgb_info"]
            self.K_det = np.array(cam.K, np.float64).reshape(3, 3)
            T_rd = ex.tf.lookup(cam.frame_id, ex.cams["depth_info"].frame_id)     # rgb <- depth
            self.T_dep_from_det = np.linalg.inv(T_rd)
        self.stride = stride

    def depth(self, i):
        return self.ex.read(self.di["file"][i]).astype(np.float32) / 1000.0

    def det_image(self, j):
        im = self.ex.read(self.li["file"][j])
        return im


# ----------------------------------------------------------------------------------------------------------- per frame
def _station_key(z, inc):
    return (round(math.log(max(z, 0.05)) / math.log(1.04)), round(inc / 3.0))


def frame_vs_board(depth: np.ndarray, K_dep: np.ndarray, board: ab.BoardModel, R_dep: np.ndarray, t_dep: np.ndarray, mask_margin_frac: float = 0.06,
                   n_sample: int = 400, seed: int = 0, min_valid_px: int = 200) -> Optional[dict]:
    """Compare one depth image with a board plane given in the DEPTH frame (R_dep,t_dep: depth<-board)."""
    h, w = depth.shape
    pose = ab.Pose(R_dep, t_dep, 0.0)
    m0 = ab.outline_mask(board, pose, K_dep, (h, w), 0)
    area = int(m0.sum())
    if area < 4 * min_valid_px:
        return None
    mask = ab.outline_mask(board, pose, K_dep, (h, w), max(3.0, mask_margin_frac * math.sqrt(area)))
    zt = ab.plane_depth_map(K_dep, (h, w), pose)
    valid = mask & (depth > 0) & np.isfinite(zt)
    if valid.sum() < min_valid_px:
        return None
    res = (depth[valid].astype(np.float64) - zt[valid])
    gross = np.abs(res) > GROSS_CUT_M
    keep = ~gross
    if keep.sum() < min_valid_px:
        return None
    vv, uu = np.nonzero(valid)
    uu, vv, zref, res = uu[keep], vv[keep], zt[valid][keep], res[keep]
    ray = np.stack([(uu - K_dep[0, 2]) / K_dep[0, 0], (vv - K_dep[1, 2]) / K_dep[1, 1], np.ones(len(uu))], 1)
    nrm = pose.normal
    cosang = np.abs(ray @ nrm) / np.linalg.norm(ray, axis=1)
    inc = np.degrees(np.arccos(np.clip(cosang, 0, 1)))
    rad = np.hypot(uu - K_dep[0, 2], vv - K_dep[1, 2])
    rng = np.random.default_rng(seed)
    sel = rng.choice(len(res), min(n_sample, len(res)), replace=False)
    # plane-orientation check: robust plane fit of the depth points vs the board plane
    P = np.stack([(uu - K_dep[0, 2]) * (zref + res) / K_dep[0, 0], (vv - K_dep[1, 2]) * (zref + res) / K_dep[1, 1], zref + res], 1)
    from ..p14.depthq import robust_plane
    sub = P[rng.choice(len(P), min(len(P), 15000), replace=False)]
    n_fit, d_fit, _ = robust_plane(sub, ransac_thresh=0.03, iters=100)
    ncos = float(np.clip(abs(n_fit @ nrm), -1, 1))
    zc = float(np.mean(zref))
    ctr = pose.t
    cinc = math.degrees(math.acos(float(np.clip(abs(nrm @ ctr) / np.linalg.norm(ctr), 0, 1))))
    mad = float(1.4826 * np.median(np.abs(res - np.median(res))))
    return {"z_ref_m": zc, "incidence_deg": cinc, "n_px": int(len(res)), "valid_frac": float(valid.sum() / max(mask.sum(), 1)), "gross_frac": float(gross.mean()),
            "bias_m": float(res.mean()), "median_m": float(np.median(res)), "rms_m": float(np.sqrt(np.mean(res ** 2))), "mad_m": mad,
            "std_m": float(res.std()), "normal_err_deg": math.degrees(math.acos(ncos)),
            "samples": {"z": zref[sel], "res": res[sel], "rad": rad[sel], "inc": inc[sel]}}


def _interp_pose(stamps, Rs, ts, tq):
    """Linear/slerp interpolation of the board pose (detection frame) at time tq (ns).  None if not bracketed."""
    j = int(np.searchsorted(stamps, tq))
    if j < len(stamps) and stamps[j] == tq:
        return Rs[j], ts[j], 0
    if j == 0 or j >= len(stamps):
        return None
    a, b = stamps[j - 1], stamps[j]
    f = (tq - a) / float(b - a)
    sl = Slerp([0, 1], Rotation.from_matrix(np.stack([Rs[j - 1], Rs[j]])))
    return sl(f).as_matrix(), ts[j - 1] * (1 - f) + ts[j] * f, int(b - a)


def run_board_depth(src: BoardSource, board: ab.BoardModel, stride: int = 1, max_frames: Optional[int] = None, sigma_corner_px: Optional[float] = None,
                    f_rel_u: float = 0.002, pp_u_px: float = 0.5, max_bracket_ms: float = 80.0, max_speed_mps: float = 0.5, mc_every: int = 10,
                    max_reproj_px: float = 1.0, max_incidence_deg: float = 78.0, log=lambda *a: None) -> dict:
    """Detect the board in all detection frames, solve poses, then compare every depth frame (with time-offset compensation for rgb mode)."""
    sc = sigma_corner_px if sigma_corner_px is not None else (0.15 if board.kind == "checker" else 0.25)
    # pass 1: poses in the detection frame
    st, Rs, ts, rep = [], [], [], []
    n_det = n_amb = n_rej = 0
    for j in range(0, len(src.det_stamps), stride if src.mode == "ir" else 1):
        img = src.det_image(j)
        c = ab.detect_board(img, board)
        if c is None:
            continue
        p = ab.solve_pose(board, c, src.K_det)
        if p is None:
            continue
        n_det += 1
        if p.ambiguous:
            n_amb += 1
            continue
        if p.reproj_rms_px > max_reproj_px:
            n_rej += 1
            continue
        st.append(int(src.det_stamps[j])); Rs.append(p.R); ts.append(p.t); rep.append((j, c))
    out = {"n_det_frames": len(src.det_stamps), "n_detected": n_det, "n_ambiguous": n_amb, "n_bad_reproj": n_rej, "frames": [], "mode": src.mode,
           "board": {"kind": board.kind, "size_m": board.size_m, "size_u_m": board.size_u_m, "dictionary": board.dictionary, "pattern": list(board.pattern)}}
    if len(st) < 1:
        out["note"] = "board not detected in any frame -> no depth comparison possible"
        return out
    st = np.array(st, np.int64)
    corner_by_stamp = {s: c for s, (_, c) in zip(st, rep)}
    fr, k = [], 0
    for i in range(0, len(src.dep_stamps), stride):
        if max_frames and len(fr) >= max_frames:
            break
        tq = int(src.dep_stamps[i])
        ip = _interp_pose(st, Rs, ts, tq)
        if ip is None:
            continue
        R, t, gap = ip
        if gap and gap / 1e6 > max_bracket_ms:
            continue
        # board speed (m/s) from neighbouring detections -> motion blur / interpolation gate
        j = int(np.searchsorted(st, tq))
        j0, j1 = max(j - 1, 0), min(j, len(st) - 1)
        if j1 > j0:
            spd = float(np.linalg.norm(ts[j1] - ts[j0]) / ((st[j1] - st[j0]) / 1e9))
            if spd > max_speed_mps:
                continue
        else:
            spd = 0.0
        if src.T_dep_from_det is not None:
            Rd, td = src.T_dep_from_det[:3, :3] @ R, src.T_dep_from_det[:3, :3] @ t + src.T_dep_from_det[:3, 3]
        else:
            Rd, td = R, t
        r = frame_vs_board(src.depth(i), src.K_dep, board, Rd, td, seed=i)
        if r is None:
            continue
        if r["incidence_deg"] > max_incidence_deg:
            continue
        r.update(stamp_ns=tq, dep_index=int(i), speed_mps=spd, pose_gap_ms=gap / 1e6)
        # uncertainty budget (MC) on a subset of frames; reused (scaled with range) for the others
        if k % mc_every == 0:
            jj = int(np.argmin(np.abs(st - tq)))
            cc = corner_by_stamp[int(st[jj])]
            h, w = src.depth(i).shape
            pose = ab.Pose(Rd, td, 0.0)
            m = ab.outline_mask(board, pose, src.K_dep, (h, w), 4)
            vv, uu = np.nonzero(m)
            sel = np.random.default_rng(i).choice(len(uu), min(len(uu), 150), replace=False)
            mc = ab.mc_budget(board, cc, src.K_det, src.K_dep, np.stack([uu[sel], vv[sel]], 1).astype(np.float64), sc, f_rel_u, pp_u_px,
                              T_dep_from_det=src.T_dep_from_det, n=80, seed=i)
            if mc.get("ok"):
                r["mc"] = {kk: v["u_z_m"] for kk, v in mc["components"].items()}
                r["mc"]["total"] = mc["total"]["u_z_m"]
                r["mc_normal_deg"] = mc["total"]["u_normal_deg"]
                r["mc_assumptions"] = mc["assumptions"]
        fr.append(r)
        k += 1
    out["frames"] = fr
    out["n_compared"] = len(fr)
    return out


# ----------------------------------------------------------------------------------------------------------- aggregation
def _bin_idx(x, edges):
    i = np.searchsorted(edges, x, side="right") - 1
    return np.where((x >= edges[0]) & (x < edges[-1]), i, -1)


def aggregate_board(run: dict, fB: float = FB_DEFAULT, grade: str = "A", range_edges=RANGE_EDGES) -> dict:
    """Per-range-bin bias/RMS with uncertainty budget; per radial / incidence statistics; implied disparity offset."""
    fr = run.get("frames", [])
    res = {"grade": grade if fr else "none", "n_frames": len(fr)}
    if not fr:
        res["statement"] = "NOT EVALUATED - " + run.get("note", "no valid board frames")
        return res
    z = np.array([f["z_ref_m"] for f in fr])
    # u_ref per frame: systematic parts (size, intrinsics, corner_bias, extrinsic, flatness) and random part (corner) -- mc measured on subset;
    # propagate to all frames by interpolating *relative* uncertainty versus range
    mcf = [(f["z_ref_m"], f["mc"]) for f in fr if "mc" in f]
    def comp_rel(name):
        if not mcf:
            return lambda zz: np.full(np.shape(zz), np.nan)
        zz = np.array([a for a, _ in mcf]); vv = np.array([m.get(name, 0.0) / a for a, m in mcf])
        o = np.argsort(zz)
        return lambda q: np.interp(q, zz[o], vv[o])
    names = sorted({k for _, m in mcf for k in m if k != "total"})
    rel = {n: comp_rel(n) for n in names}
    bins = []
    edges = np.array(range_edges)
    bi = _bin_idx(z, edges)
    # station = same (range, incidence) cluster
    stations = [_station_key(f["z_ref_m"], f["incidence_deg"]) for f in fr]
    for b in range(len(edges) - 1):
        idx = np.nonzero(bi == b)[0]
        if len(idx) == 0:
            continue
        F = [fr[i] for i in idx]
        sk = {}
        for i in idx:
            sk.setdefault(stations[i], []).append(i)
        st_means = np.array([np.mean([fr[i]["bias_m"] for i in v]) for v in sk.values()])
        bias = float(np.mean(st_means))
        zc = float(np.mean([f["z_ref_m"] for f in F]))
        if len(sk) >= 2:
            u_stat = float(np.std(st_means, ddof=1) / math.sqrt(len(sk)))
            stat_src = f"between-station scatter ({len(sk)} stations)"
        else:
            u_stat = float(np.std([f["bias_m"] for f in F], ddof=1) / math.sqrt(len(F))) if len(F) > 1 else float("nan")
            stat_src = "within-station frames only (1 station: spatial/systematic repeatability NOT sampled)"
        comp = {}
        for n in names:
            u = float(np.nanmean(rel[n](np.array([f["z_ref_m"] for f in F]))) * zc)
            comp[n] = u / math.sqrt(len(sk)) if n == "corner" else u
        u_ref = float(math.sqrt(sum(v ** 2 for v in comp.values()))) if comp else float("nan")
        u_tot = float(math.sqrt(u_stat ** 2 + u_ref ** 2)) if np.isfinite(u_stat) and np.isfinite(u_ref) else float("nan")
        bins.append({"range_m": [float(edges[b]), float(edges[b + 1])], "z_mean_m": zc, "n_frames": len(F), "n_stations": len(sk),
                     "bias_mm": bias * 1e3, "bias_pct": bias / zc * 100, "u_stat_mm": u_stat * 1e3, "u_ref_mm": u_ref * 1e3, "u_total_mm": u_tot * 1e3,
                     "ci95_mm": [(bias - 1.96 * u_tot) * 1e3, (bias + 1.96 * u_tot) * 1e3] if np.isfinite(u_tot) else None,
                     "rms_mm": float(np.sqrt(np.mean([f["rms_m"] ** 2 for f in F])) * 1e3), "mad_mm": float(np.mean([f["mad_m"] for f in F]) * 1e3),
                     "std_within_frame_mm": float(np.mean([f["std_m"] for f in F]) * 1e3),
                     "valid_frac": float(np.mean([f["valid_frac"] for f in F])), "u_components_mm": {k: v * 1e3 for k, v in comp.items()},
                     "stat_source": stat_src,
                     "implied_disparity_offset_px": (bias * fB / zc ** 2) if fB else None,
                     "implied_disparity_offset_u_px": (u_tot * fB / zc ** 2) if fB and np.isfinite(u_tot) else None,
                     "significant": bool(np.isfinite(u_tot) and abs(bias) > 1.96 * u_tot)})
    res["by_range"] = bins
    # pixel-level breakdowns (statistical only, reference systematics common)
    Z = np.concatenate([f["samples"]["z"] for f in fr]); E = np.concatenate([f["samples"]["res"] for f in fr])
    Rd = np.concatenate([f["samples"]["rad"] for f in fr]); In = np.concatenate([f["samples"]["inc"] for f in fr])
    def table(x, ed, unit):
        out = []
        ix = _bin_idx(x, np.array(ed, float))
        for b in range(len(ed) - 1):
            m = ix == b
            if m.sum() < 50:
                continue
            e = E[m]
            out.append({unit: [float(ed[b]), float(ed[b + 1])], "n_samples": int(m.sum()), "bias_mm": float(e.mean() * 1e3), "bias_pct": float(np.mean(e / Z[m]) * 100),
                        "rms_mm": float(np.sqrt(np.mean(e ** 2)) * 1e3), "mad_mm": float(1.4826 * np.median(np.abs(e - np.median(e))) * 1e3)})
        return out
    res["by_radius_px"] = table(Rd, RADIAL_EDGES, "radius_px")
    res["by_incidence_deg"] = table(In, INCID_EDGES, "incidence_deg")
    # same range window for the radial table is not enforced -> flag
    res["radial_note"] = "radius/incidence tables pool all ranges (residuals mixed); read together with by_range"
    res["normal_err_deg_median"] = float(np.median([f["normal_err_deg"] for f in fr]))
    res["stations_total"] = len(set(stations))
    ok = [b for b in bins if b["n_stations"] >= 1]
    res["statement"] = (f"Native depth vs {run.get('mode')}-detected fiducial board (grade {grade}): {len(fr)} frames, {res['stations_total']} station(s). "
                        + "; ".join(f"{b['range_m'][0]:.2f}-{b['range_m'][1]:.2f} m: bias {b['bias_mm']:+.1f} +- {b['u_total_mm']:.1f} mm ({b['bias_pct']:+.2f} %)" for b in ok)
                        + (". With fewer than 3 stations per bin the stated uncertainty does NOT include spatial/scene systematics." if any(b['n_stations'] < 3 for b in ok) else "."))
    return res


# ----------------------------------------------------------------------------------------------------------- plane / laser mode
def plane_distance_eval(depths, K_dep: np.ndarray, L_m: float, u_L_m: float, offset_m: float = 0.0, u_offset_m: float = 0.0, roi=(0.35, 0.35, 0.65, 0.65),
                        beam_px: Optional[tuple] = None, aim_deg_u: float = 2.0, fB: float = FB_DEFAULT) -> dict:
    """Depth frames (list of float32 m images) of a static station vs a laser distance (reference point -> wall along the beam).
    z_ref = L + offset (the IR optical centre sits ``offset`` behind the laser zero plane); the fitted depth plane is evaluated at the
    laser-spot pixel (default principal point) to be independent of wall tilt.  Returns bias with budget."""
    from ..p14.depthq import robust_plane
    zs, tilt, rms = [], [], []
    for d in depths:
        h, w = d.shape
        x0, y0, x1, y1 = (int(roi[0] * w), int(roi[1] * h), int(roi[2] * w), int(roi[3] * h))
        sub = d[y0:y1, x0:x1]
        v, u = np.nonzero(sub > 0)
        if len(v) < 500:
            continue
        v, u, z = v + y0, u + x0, sub[sub > 0].astype(np.float64)
        P = np.stack([(u - K_dep[0, 2]) * z / K_dep[0, 0], (v - K_dep[1, 2]) * z / K_dep[1, 1], z], 1)
        if len(P) > 20000:
            P = P[np.random.default_rng(0).choice(len(P), 20000, replace=False)]
        n, dd, inl = robust_plane(P, 0.04, 100)
        bu, bv = beam_px if beam_px else (K_dep[0, 2], K_dep[1, 2])
        ray = np.array([(bu - K_dep[0, 2]) / K_dep[0, 0], (bv - K_dep[1, 2]) / K_dep[1, 1], 1.0])
        zb = -dd / float(n @ ray)
        zs.append(zb)
        tilt.append(math.degrees(math.acos(min(1.0, abs(n[2])))))
        r = P @ n + dd
        rms.append(float(np.sqrt(np.mean(r[inl] ** 2))))
    if not zs:
        return {"ok": False, "statement": "NOT EVALUATED - no valid depth frames in ROI"}
    zs = np.array(zs)
    zref = L_m + offset_m
    th = math.radians(float(np.median(tilt)))
    u_aim = zref * math.tan(th) * math.radians(aim_deg_u) if th > 0 else 0.0   # beam hits another wall point if misaligned
    u_stat = float(zs.std(ddof=1) / math.sqrt(len(zs))) if len(zs) > 1 else float("nan")
    u_ref = math.sqrt(u_L_m ** 2 + u_offset_m ** 2 + u_aim ** 2)
    bias = float(zs.mean() - zref)
    u_tot = math.sqrt(u_ref ** 2 + (0 if not np.isfinite(u_stat) else u_stat) ** 2)
    return {"ok": True, "n_frames": int(len(zs)), "z_ref_m": zref, "z_depth_m": float(zs.mean()), "bias_mm": bias * 1e3, "bias_pct": bias / zref * 100,
            "u_stat_mm": u_stat * 1e3, "u_ref_mm": u_ref * 1e3, "u_total_mm": u_tot * 1e3, "u_components_mm": {"laser": u_L_m * 1e3, "sensor_offset": u_offset_m * 1e3, "aim": u_aim * 1e3},
            "wall_tilt_deg": float(np.median(tilt)), "plane_fit_rms_mm": float(np.median(rms) * 1e3), "frame_std_mm": float(zs.std() * 1e3) if len(zs) > 1 else None,
            "implied_disparity_offset_px": bias * fB / zref ** 2, "significant": bool(abs(bias) > 1.96 * u_tot),
            "note": "single station: spatial/systematic repeatability across scene NOT sampled (stat term = temporal only)"}


# ----------------------------------------------------------------------------------------------------------- theory (grade C)
def theory_depth_error(z, f_px: float = 307.385, B_m: float = 0.1001, sigma_d_px=(0.05, 0.1, 0.25), delta_d_px=(0.1, 0.25, 0.4), f_rel=0.002, B_rel=0.002) -> dict:
    """Stereo-geometry expectation z = fB/d.  Random: sigma_z = z^2 sigma_d/(fB).  Bias from disparity offset delta (native d smaller by
    delta -> z larger): dz = z^2 delta/(fB) (first order; exact z*(1/(1-delta z/fB)-1)).  Scale: dz/z = f_rel (+) B_rel.  GRADE C: model, not measurement."""
    z = np.asarray(z, float)
    fB = f_px * B_m
    out = {"fB_m_px": fB, "z_m": z.tolist(), "grade": "C (theory)",
           "sigma_z_mm": {f"sigma_d={s}px": (z ** 2 * s / fB * 1e3).tolist() for s in sigma_d_px},
           "bias_from_disparity_offset_mm": {f"delta={d}px": (z * (1 / (1 - d * z / fB) - 1) * 1e3).tolist() for d in delta_d_px},
           "bias_pct_from_disparity_offset": {f"delta={d}px": ((1 / (1 - d * z / fB) - 1) * 100).tolist() for d in delta_d_px},
           "scale_error_from_calibration_mm": (z * math.hypot(f_rel, B_rel) * 1e3).tolist(),
           "note": "Expectation from geometry only. Does not use any measurement of this device; cannot be reported as accuracy."}
    return out


def plot_theory(path, z=None, **kw):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    z = np.linspace(0.3, 4.0, 60) if z is None else z
    t = theory_depth_error(z, **kw)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for k, v in t["sigma_z_mm"].items():
        ax[0].plot(z, v, label=k)
    ax[0].set_title("random depth error  sigma_z = z^2 sigma_d / (f B)   [grade C: theory]")
    ax[0].set_xlabel("range z (m)"); ax[0].set_ylabel("mm"); ax[0].legend(); ax[0].grid(alpha=.3)
    for k, v in t["bias_from_disparity_offset_mm"].items():
        ax[1].plot(z, v, label=k)
    ax[1].plot(z, t["scale_error_from_calibration_mm"], "k--", label="f,B calib 0.2 %% each")
    ax[1].set_title("bias from a disparity offset (native d too small)   [grade C: theory]")
    ax[1].set_xlabel("range z (m)"); ax[1].set_ylabel("mm"); ax[1].legend(); ax[1].grid(alpha=.3)
    fig.suptitle("THEORETICAL EXPECTATION ONLY - NOT A MEASUREMENT OF THIS DEVICE", color="firebrick")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return str(path)


def plot_board_depth(agg: dict, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    bins = agg.get("by_range") or []
    if not bins:
        return None
    fig, ax = plt.subplots(1, 3, figsize=(14, 4))
    zc = [b["z_mean_m"] for b in bins]
    ax[0].errorbar(zc, [b["bias_mm"] for b in bins], yerr=[1.96 * b["u_total_mm"] for b in bins], fmt="o-", capsize=3)
    ax[0].axhline(0, color="k", lw=.5); ax[0].set_xlabel("range (m)"); ax[0].set_ylabel("bias z_native - z_board (mm), 95 % band"); ax[0].set_title(f"bias vs range (grade {agg['grade']})")
    ax[1].plot(zc, [b["rms_mm"] for b in bins], "o-", label="RMS"); ax[1].plot(zc, [b["mad_mm"] for b in bins], "s-", label="MAD (robust sigma)")
    ax[1].set_xlabel("range (m)"); ax[1].set_ylabel("mm"); ax[1].legend(); ax[1].set_title("scatter inside board")
    r = agg.get("by_incidence_deg") or []
    if r:
        ax[2].plot([np.mean(x["incidence_deg"]) for x in r], [x["bias_mm"] for x in r], "o-"); ax[2].set_xlabel("incidence (deg)"); ax[2].set_ylabel("bias (mm), pooled over ranges")
        ax[2].set_title("bias vs incidence")
    for a in ax:
        a.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)
    return str(path)
