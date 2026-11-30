"""P1.3 real-data checks: depth unit vs stereo, RGB<->Depth registration, VIO body<->camera frame (hand-eye) and scale.

Everything is *relative consistency between independent sensors*; no absolute-scale reference exists in this dataset.
Outputs `frames_report.json` (+ figures when `fig_dir` is given).
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .. import se3
from ..calib import rectified_model
from ..extract import Extracted
from ..slam import vio, vo


def _nearest(arr, t):
    return int(np.argmin(np.abs(arr - t)))


# ------------------------------------------------------------------------------------------ A: depth unit vs stereo
def depth_vs_stereo(ex: Extracted, n=12) -> dict:
    di, li, ri = ex.index("depth"), ex.index("left"), ex.index("right")
    cam, rc = ex.cams["left_info"], ex.cams["right_info"]
    from ..calib import stereo_baseline
    B = stereo_baseline(cam, rc)
    ratios, rows = [], []
    sel = np.linspace(0, len(di["stamp_ns"]) - 1, n).astype(int)
    for k in sel:
        t = di["stamp_ns"][k]
        jl, jr = _nearest(li["stamp_ns"], t), _nearest(ri["stamp_ns"], t)
        if li["stamp_ns"][jl] != t:
            continue
        L, R = ex.read(li["file"][jl], 0), ex.read(ri["file"][jr], 0)
        zs = vo.depth_from_stereo(L, R, cam.fx, B, 8.0)
        zd = ex.read(di["file"][k]).astype(np.float32) / 1000.0
        m = (zs > 0.4) & (zd > 0.2) & (zd < 8.0)
        if m.sum() < 2000:
            continue
        r = zd[m] / zs[m]
        # robust ratio: median of per-pixel ratio, also in disparity space (unit-free of range)
        rows.append({"stamp_ns": int(t), "pixels": int(m.sum()), "median_ratio_depth_over_sgbm": float(np.median(r)),
                     "p25": float(np.percentile(r, 25)), "p75": float(np.percentile(r, 75)),
                     "median_abs_rel_diff": float(np.median(np.abs(r - 1)))})
        ratios.append(np.median(r))
    ok = len(ratios) > 0
    out = {"baseline_m": B, "fx_px": cam.fx, "frames": rows,
           "median_ratio": float(np.median(ratios)) if ok else None,
           "interpretation": ("depth/SGBM ratio ~1 => depth stream is in millimetres consistent with the CameraInfo baseline "
                              "(stereo geometry is metric via calibration; this does not verify the calibration itself)")}
    if ok:
        out["verdict"] = "unit_mm_consistent" if 0.9 < out["median_ratio"] < 1.1 else "UNIT_OR_SCALE_MISMATCH"
    return out


# --------------------------------------------------------------------------------------- B: RGB <-> depth registration
def _grad(g):
    g = cv2.GaussianBlur(g.astype(np.float32), (0, 0), 1.5)
    gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)
    return np.sqrt(gx * gx + gy * gy)


def _ncc(a, b, m):
    a, b = a[m], b[m]
    a = a - a.mean(); b = b - b.mean()
    d = np.sqrt((a * a).sum() * (b * b).sum())
    return float((a * b).sum() / d) if d > 0 else 0.0


def rgb_depth_registration(ex: Extracted, n=14, fig_dir=None) -> dict:
    ri, di = ex.index("rgb"), ex.index("depth")
    rcam, dcam = rectified_model(ex.cams["rgb_info"]), rectified_model(ex.cams["depth_info"])
    T_rd = ex.tf.lookup(ex.cams["rgb_info"].frame_id, ex.cams["depth_info"].frame_id)   # depth pts -> rgb frame
    H, W = dcam.height, dcam.width
    v, u = np.mgrid[0:H, 0:W].astype(np.float32)
    shifts = [(0, 0)] + [(dx, dy) for dx in (-6, -3, 3, 6) for dy in (0,)] + [(0, dy) for dy in (-6, -3, 3, 6)]
    variants = {"nominal_TF": T_rd}
    T0 = T_rd.copy(); T0[:3, 3] = 0; variants["no_translation"] = T0
    Ti = np.eye(4); variants["identity"] = Ti
    for name, dx in (("tx+10mm", 0.01), ("tx-10mm", -0.01)):
        Tv = T_rd.copy(); Tv[0, 3] += dx; variants[name] = Tv
    scores = {k: [] for k in variants}
    shift_scores = {s: [] for s in shifts}
    coverage = []
    sel = np.linspace(2, len(di["stamp_ns"]) - 3, n).astype(int)
    first_fig = None
    for k in sel:
        t = di["stamp_ns"][k]
        j = _nearest(ri["stamp_ns"], t)
        dt_ms = abs(int(ri["stamp_ns"][j]) - int(t)) / 1e6
        if dt_ms > 9:
            continue
        rgb = cv2.cvtColor(ex.read(ri["file"][j]), cv2.COLOR_BGR2GRAY)
        z = ex.read(di["file"][k]).astype(np.float32) / 1000.0
        z[(z < 0.3) | (z > 6.0)] = 0
        X = np.stack([(u - dcam.cx) * z / dcam.fx, (v - dcam.cy) * z / dcam.fy, z], -1)
        gl = _grad(ex.read(ex.index("left")["file"][_nearest(ex.index("left")["stamp_ns"], t)], 0))
        for name, T in variants.items():
            Xc = X @ T[:3, :3].T + T[:3, 3]
            with np.errstate(divide="ignore", invalid="ignore"):
                ur = (Xc[..., 0] * rcam.fx / Xc[..., 2] + rcam.cx).astype(np.float32)
                vr = (Xc[..., 1] * rcam.fy / Xc[..., 2] + rcam.cy).astype(np.float32)
            valid = (z > 0) & (Xc[..., 2] > 0.05) & (ur >= 0) & (ur < rcam.width - 1) & (vr >= 0) & (vr < rcam.height - 1)
            warped = cv2.remap(_grad(rgb), ur, vr, cv2.INTER_LINEAR)
            sc = _ncc(warped, gl, valid)
            scores[name].append(sc)
            if name == "nominal_TF":
                coverage.append(float(valid.mean()))
                if first_fig is None and fig_dir is not None:
                    first_fig = (rgb, ur, vr, valid, ex.read(ex.index("left")["file"][_nearest(ex.index("left")["stamp_ns"], t)], 0))
                for s in shifts:
                    ur2, vr2 = ur + s[0], vr + s[1]
                    w2 = cv2.remap(_grad(rgb), ur2, vr2, cv2.INTER_LINEAR)
                    shift_scores[s].append(_ncc(w2, gl, valid))
    res = {"frames": len(scores["nominal_TF"]), "T_rgb_depth": T_rd.tolist(),
           "rgb_model": {"w": rcam.width, "h": rcam.height, "fx": rcam.fx, "fy": rcam.fy, "cx": rcam.cx, "cy": rcam.cy},
           "depth_model": {"w": dcam.width, "h": dcam.height, "fx": dcam.fx, "fy": dcam.fy, "cx": dcam.cx, "cy": dcam.cy},
           "depth_pixels_landing_inside_rgb_fraction": float(np.mean(coverage)) if coverage else None,
           "edge_ncc_mean": {k: float(np.mean(v)) for k, v in scores.items() if v},
           "edge_ncc_vs_rgb_pixel_shift": {f"{s[0]},{s[1]}": float(np.mean(v)) for s, v in shift_scores.items() if v}}
    if shift_scores[(0, 0)]:
        best = max(shift_scores, key=lambda s: np.mean(shift_scores[s]))
        res["best_pixel_shift_px"] = list(best)
        res["verdict"] = ("registered_by_TF" if best == (0, 0) and res["edge_ncc_mean"]["nominal_TF"] >= max(
            res["edge_ncc_mean"]["identity"], res["edge_ncc_mean"]["no_translation"]) - 1e-3 else "CHECK_REGISTRATION")
    if first_fig is not None:
        rgb, ur, vr, valid, left = first_fig
        warped = cv2.remap(rgb, ur, vr, cv2.INTER_LINEAR)
        w3 = cv2.cvtColor(np.where(valid, warped, 0).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        l3 = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
        blend = np.zeros_like(l3); blend[..., 1] = left; blend[..., 2] = np.where(valid, warped, 0)
        Path(fig_dir).mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(Path(fig_dir) / "registration_check.png"), np.hstack([l3, w3, blend]))
    return res


# ---------------------------------------------------------------------------------------- C: hand-eye / scale (VIO)
def _kabsch_rot(A, B, w=None):
    """R minimising sum w |A_i - R B_i|^2 (rows)."""
    w = np.ones(len(A)) if w is None else w
    H = (B * w[:, None]).T @ A
    U, S, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T


def vo_pairs(ex: Extracted, gap=3, max_pairs=120, log=print):
    """Visual relative motion of the left/depth camera between depth frames `gap` apart."""
    di, li = ex.index("depth"), ex.index("left")
    cam = rectified_model(ex.cams["depth_info"])
    n = len(di["stamp_ns"])
    frames = {}

    def fr(k):
        if k not in frames:
            t = di["stamp_ns"][k]
            g = ex.read(li["file"][_nearest(li["stamp_ns"], t)], 0)
            z = ex.read(di["file"][k]).astype(np.float32) / 1000.0
            frames[k] = vo.make_frame(g, z, cam)
        return frames[k]

    rows = []
    for k in np.linspace(0, n - gap - 1, min(max_pairs, n - gap)).astype(int):
        T, ninl, nm = vo.relative_pose(fr(k), fr(k + gap), cam, min_inliers=40)
        if T is None:
            continue
        rows.append((int(di["stamp_ns"][k]), int(di["stamp_ns"][k + gap]), T, ninl))
    log(f"VO pairs: {len(rows)} of {min(max_pairs, n - gap)}")
    return rows


def hand_eye(ex: Extracted, pairs, imu_check=True) -> dict:
    stamps = np.array([[a, b] for a, b, _, _ in pairs]).ravel()
    T_ob, valid, src, dt, parent, child = vio.body_poses(ex, stamps, tol_ms=5.0)
    T_ob = T_ob.reshape(-1, 2, 4, 4); valid = valid.reshape(-1, 2).all(1)
    C = [p[2] for p in pairs]
    Bm, Cm, keep = [], [], []
    for i, (Tb, ok) in enumerate(zip(T_ob, valid)):
        if not ok:
            continue
        Bm.append(se3.relative(Tb[0], Tb[1])); Cm.append(C[i]); keep.append(i)
    Bm, Cm = np.array(Bm), np.array(Cm)
    rb = np.array([Rotation.from_matrix(b[:3, :3]).as_rotvec() for b in Bm])
    rc = np.array([Rotation.from_matrix(c[:3, :3]).as_rotvec() for c in Cm])
    ang_c = np.linalg.norm(rc, axis=1)
    w = np.clip(ang_c, 0, np.radians(8))                    # weight by rotation magnitude
    m = ang_c > np.radians(0.7)
    res = {"pairs_total": len(pairs), "pairs_with_vio": int(len(Bm)), "pairs_rot_gt_0.7deg": int(m.sum()),
           "vio_parent_frame": parent, "vio_child_frame_assumed": child}
    if m.sum() < 8:
        res["status"] = "insufficient_rotation"
        return res
    R = _kabsch_rot(rb[m], rc[m], w[m])
    err = np.degrees(np.linalg.norm(rb[m] - rc[m] @ R.T, axis=1))
    # robust refit
    good = err < max(2.5 * np.median(err), 1.5)
    R = _kabsch_rot(rb[m][good], rc[m][good], w[m][good])
    err = np.degrees(np.linalg.norm(rb[m] - rc[m] @ R.T, axis=1))
    errI = np.degrees(np.linalg.norm(rb[m] - rc[m], axis=1))
    # alternatives for the rotation of the identity assumption: report residual of "no rotation" (TF identity)
    res.update({"R_body_cam": R.tolist(), "R_body_cam_euler_deg_xyz": Rotation.from_matrix(R).as_euler("xyz", degrees=True).tolist(),
                "rot_fit_residual_deg": {"median": float(np.median(err)), "p90": float(np.percentile(err, 90))},
                "rot_residual_if_identity_deg": {"median": float(np.median(errI)), "p90": float(np.percentile(errI, 90))},
                "inlier_pairs": int(good.sum()),
                "R_is_close_to_axis_permutation": bool(np.abs(np.abs(R) - np.round(np.abs(R))).max() < 0.1)})
    # scale + lever arm: t_B = s R t_C + (I - R_B) t_x
    A, b = [], []
    idx = np.nonzero(m)[0][good]
    for i in np.nonzero(good)[0]:
        ii = np.nonzero(m)[0][i]
        Rb = Bm[ii][:3, :3]
        A.append(np.hstack([(R @ Cm[ii][:3, 3])[:, None], np.eye(3) - Rb])); b.append(Bm[ii][:3, 3])
    # use ALL pairs with VIO for the scale, since lever arm affects only rotating pairs
    A2, b2 = [], []
    for ii in range(len(Bm)):
        Rb = Bm[ii][:3, :3]
        A2.append(np.hstack([(R @ Cm[ii][:3, 3])[:, None], np.eye(3) - Rb])); b2.append(Bm[ii][:3, 3])
    A2, b2 = np.vstack(A2), np.concatenate(b2)
    # robust (Huber-like IRLS) joint solve
    wts = np.ones(len(b2))
    for _ in range(15):
        sol, *_ = np.linalg.lstsq(A2 * wts[:, None], b2 * wts, rcond=None)
        r = np.abs(A2 @ sol - b2)
        s_ = max(1.4826 * np.median(r), 1e-4)
        wts = 1 / np.sqrt(np.maximum(1, r / (2 * s_)))
    # scale-only fit with the TF lever arm fixed
    T_tf = ex.tf.lookup(child, ex.cams["depth_info"].frame_id) if ex.tf.can_lookup(child, ex.cams["depth_info"].frame_id) else None
    res["scale_vio_over_visual"] = float(sol[0])
    res["lever_arm_t_body_cam_fit_m"] = sol[1:].tolist()
    res["lever_arm_tf_m"] = None if T_tf is None else T_tf[:3, 3].tolist()
    # direct scale from path lengths (lever-arm free): ratio of step norms
    nb = np.linalg.norm(np.array([b[:3, 3] for b in Bm]), axis=1); nc = np.linalg.norm(np.array([c[:3, 3] for c in Cm]), axis=1)
    mm = nc > 0.02
    res["step_norm_ratio_vio_over_visual"] = {"median": float(np.median(nb[mm] / nc[mm])), "p25": float(np.percentile(nb[mm] / nc[mm], 25)),
                                              "p75": float(np.percentile(nb[mm] / nc[mm], 75)), "pairs": int(mm.sum())}
    res["status"] = "ok"
    # --- gyro cross-check: gyro (frame in IMU msg) vs VIO body angular rate
    if imu_check and ex.imu() is not None:
        res["imu_check"] = gyro_vs_vio(ex, R)
    return res


def gyro_vs_vio(ex: Extracted, R_body_cam, win_ms=100):
    imu = ex.imu(); v = ex.vio("vio_100hz")
    ts = imu["stamp_ns"]; wb, wg = [], []
    s = v["stamp_ns"]
    for a in range(0, len(s) - 10, 5):
        b = a + 10
        dt = (s[b] - s[a]) / 1e9
        if dt <= 0 or dt > 0.2:
            continue
        rv = Rotation.from_matrix(se3.relative(v["T"][a], v["T"][b])[:3, :3]).as_rotvec() / dt
        m = (ts >= s[a]) & (ts <= s[b])
        if m.sum() < 5:
            continue
        wb.append(rv); wg.append(imu["gyro"][m].mean(0))
    wb, wg = np.array(wb), np.array(wg)
    mag = np.linalg.norm(wg, axis=1)
    m = mag > np.radians(8)
    out = {"samples": int(len(wb)), "samples_rotating": int(m.sum())}
    if m.sum() < 8:
        return out
    Rg = _kabsch_rot(wb[m], wg[m], mag[m])
    err = np.degrees(np.linalg.norm(wb[m] - wg[m] @ Rg.T, axis=1))
    rel = np.linalg.norm(wb[m] - wg[m] @ Rg.T, axis=1) / np.linalg.norm(wb[m], axis=1)
    sc = float(np.median(np.linalg.norm(wb[m], axis=1) / mag[m]))
    out.update({"R_body_imu_from_gyro": Rg.tolist(), "gyro_fit_residual_dps_median": float(np.median(err)) / 1.0,
                "gyro_fit_rel_residual_median": float(np.median(rel)),
                "rate_ratio_vio_over_gyro": sc,
                "angle_between_R_body_cam_and_R_body_imu_deg": float(np.degrees(se3.rot_angle(R_body_cam.T @ Rg)))})
    return out


def run(ex: Extracted, out_json, fig_dir=None, log=print) -> dict:
    rep = {}
    rep["depth_vs_stereo"] = depth_vs_stereo(ex)
    log(f"depth vs stereo: {rep['depth_vs_stereo'].get('median_ratio')} {rep['depth_vs_stereo'].get('verdict')}")
    rep["rgb_depth_registration"] = rgb_depth_registration(ex, fig_dir=fig_dir)
    log(f"registration: {rep['rgb_depth_registration'].get('verdict')} {rep['rgb_depth_registration'].get('edge_ncc_mean')}")
    pairs = vo_pairs(ex, log=log)
    rep["hand_eye"] = hand_eye(ex, pairs)
    Path(out_json).write_text(json.dumps(rep, indent=1, default=float))
    return rep
