"""Evidence about the metric scale of the Insight VIO, from sensors independent of each other.  NO absolute reference exists.
 (1) depth vs stereo(SGBM)   (done in frames_check)    -> depth stream is mm and follows the CameraInfo baseline
 (2) visual/VIO translation slope (PnP with the depth stream, VIO as regressor, unbiased w.r.t. visual noise)
 (3) IMU accelerometer: gravity direction/magnitude in the VIO world, and velocity-integral scale per window
 (4) VIO time offset (rotation residual vs shift), VIO jumps."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter
from scipy.spatial.transform import Rotation, Slerp

from .. import se3
from ..extract import Extracted
from . import frames_check as fc, fuse


def visual_vio_slope(ex, gaps=(3, 8, 15), seed=0):
    v = ex.vio("vio_100hz"); rng = np.random.default_rng(seed); out = {}
    for gap in gaps:
        pairs = fc.vo_pairs(ex, gap=gap, max_pairs=300, log=lambda *a: None)
        st = np.array([[a, b] for a, b, _, _ in pairs]).ravel()
        T, *_ = se3.interpolate_poses(v["stamp_ns"].astype(float), v["T"], st.astype(float)); T = T.reshape(-1, 2, 4, 4)
        B = np.array([se3.relative(t[0], t[1]) for t in T]); C = np.array([p[2] for p in pairs])
        tb, tc = B[:, :3, 3], C[:, :3, 3]; nb = np.linalg.norm(tb, axis=1)
        for thr in (0.0, 0.05):
            m = nb > thr
            if m.sum() < 10:
                continue
            idx = np.nonzero(m)[0]
            f = lambda k: (tc[k] * tb[k]).sum() / (tb[k] ** 2).sum()
            bs = [f(rng.choice(idx, len(idx))) for _ in range(400)]
            out[f"gap{gap}_minVIOstep{thr}"] = {"pairs": int(m.sum()), "visual_over_vio": float(f(idx)), "ci95": np.percentile(bs, [2.5, 97.5]).tolist()}
        if gap == 3:   # time-offset scan of the rotation residual
            rc = np.array([Rotation.from_matrix(c[:3, :3]).as_rotvec() for c in C]); mm = np.linalg.norm(rc, axis=1) > np.radians(1)
            scan = {}
            for off in (-60, -40, -20, -10, 0, 10, 20, 40, 60):
                Tq, *_ = se3.interpolate_poses(v["stamp_ns"].astype(float), v["T"], (st + int(off * 1e6)).astype(float)); Tq = Tq.reshape(-1, 2, 4, 4)
                rb = np.array([Rotation.from_matrix(se3.relative(t[0], t[1])[:3, :3]).as_rotvec() for t in Tq])
                scan[str(off)] = float(np.median(np.degrees(np.linalg.norm(rb[mm] - rc[mm], axis=1))))
            out["time_offset_scan_median_rot_residual_deg"] = scan
    return out


def imu_checks(ex):
    v = ex.vio("vio_100hz"); imu = ex.imu()
    t = v["stamp_ns"] / 1e9; P = v["T"][:, :3, 3]; R = v["T"][:, :3, :3]
    tu = np.arange(t[0] + 0.05, t[-1] - 0.05, 0.0025); tv = np.arange(t[0], t[-1], 0.01)
    V = np.stack([savgol_filter(np.interp(tv, t, P[:, k]), 9, 2, deriv=1, delta=0.01) for k in range(3)], 1)
    Vu = np.stack([np.interp(tu, tv, V[:, k]) for k in range(3)], 1)
    Ru = Slerp(t, Rotation.from_matrix(R))(tu).as_matrix()
    ti = imu["stamp_ns"] / 1e9
    f = np.stack([np.interp(tu, ti, imu["acc"][:, k]) for k in range(3)], 1)
    Wf = np.einsum("nij,nj->ni", Ru, f)                       # specific force in the VIO world
    # gravity: mean specific force over low-motion samples
    still = np.linalg.norm(Vu, axis=1) < 0.05
    g_w = Wf[still].mean(0) if still.sum() > 100 else Wf.mean(0)
    aw = Wf - g_w                                              # world acceleration (metric from IMU, bias/gravity residual removed)
    Iv = np.cumsum(aw, 0) * 0.0025
    out = {"gravity_in_vio_world_m_s2": g_w.tolist(), "gravity_norm": float(np.linalg.norm(g_w)),
           "world_z_up_angle_deg": float(np.degrees(np.arccos(np.clip(g_w[2] / np.linalg.norm(g_w), -1, 1)))), "still_samples": int(still.sum())}
    res = {}
    for W in (2.0, 3.0, 4.0):
        n = int(W / 0.0025); ss = []
        for a in range(0, len(tu) - n, int(1.0 / 0.0025)):
            sl = slice(a, a + n); tt = tu[sl] - tu[a]
            if np.linalg.norm(Vu[sl], axis=1).mean() < 0.12:      # skip near-static windows: no signal
                continue
            y = (Iv[sl] - Iv[a]).ravel(); M = np.zeros((3 * n, 7)); M[:, 0] = Vu[sl].ravel()
            for k in range(3):
                M[k::3, 1 + k] = -1; M[k::3, 4 + k] = -tt
            sol, *_ = np.linalg.lstsq(M, y, rcond=None); ss.append(float(sol[0]))
        res[f"W{W:.0f}s"] = {"windows": len(ss), "imu_over_vio_median": float(np.median(ss)) if ss else None, "values": ss}
    out["imu_velocity_integral_vs_vio"] = res
    return out


def vio_jumps(ex):
    v = ex.vio("vio_100hz"); j = fuse.detect_vio_jumps(v)
    p = v["T"][:, :3, 3]
    return [{"index": int(i), "t_s": float((v["stamp_ns"][i] - v["stamp_ns"][0]) / 1e9), "step_m": float(np.linalg.norm(p[i + 1] - p[i])),
             "dt_ms": float((v["stamp_ns"][i + 1] - v["stamp_ns"][i]) / 1e6)} for i in j]


def run(ex: Extracted, out_json):
    rep = {"visual_vs_vio": visual_vio_slope(ex), "imu": imu_checks(ex), "vio_jumps": vio_jumps(ex)}
    Path(out_json).write_text(json.dumps(rep, indent=1, default=float))
    return rep
