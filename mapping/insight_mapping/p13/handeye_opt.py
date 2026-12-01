"""Self-calibration of the VIO->camera link on THIS dataset by maximising multi-view depth consistency.

Parameters: small rotation (rotvec, rad) and translation (m) correction Δ of the camera in the VIO body frame
(T_world_cam = T_world_body(t + dt) @ T_body_cam @ Δ) and a VIO time offset dt.  Fitted on one half of the motion pairs and
validated on the other half; reported with the uncertainty it deserves (single 21 s clip, one scene)."""
from __future__ import annotations

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from .. import se3
from ..extract import Extracted
from ..slam import vio
from . import fuse, metrics


def build_traj(ex, v100c_view, cam_frame, stamps, x):
    rv, t, dt_ms = x[:3], x[3:6], x[6]
    q = stamps + int(round(dt_ms * 1e6))
    T_ob, valid, src, dt, parent, child = vio.body_poses(v100c_view, q)
    T_bc = ex.tf.lookup(child, cam_frame)
    D = np.eye(4); D[:3, :3] = Rotation.from_rotvec(rv).as_matrix(); D[:3, 3] = t
    return T_ob @ T_bc @ D, valid


def calibrate(ex: Extracted, ref_csv, log=print, max_pairs=500):
    st = ex.index("rgb")["stamp_ns"]; fr = ex.cams["rgb_info"].frame_id
    v100 = ex.vio("vio_100hz")
    v100c, jinfo = fuse.remove_vio_jumps(v100, fuse.detect_vio_jumps(v100))
    view = fuse._ExView(ex, {"vio_100hz": v100c, "vio_image": None})
    pairs = metrics.select_pairs(ex, ref_csv)
    rng = np.random.default_rng(1)
    order = rng.permutation(len(pairs))
    A = [pairs[i] for i in order[: len(pairs) // 2]][:max_pairs]
    B = [pairs[i] for i in order[len(pairs) // 2:]][:max_pairs]
    scale = np.array([0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 5.0])   # rad, m, ms per unit

    def cost(z, prs):
        x = z * scale
        T, valid = build_traj(ex, view, fr, st, x)
        if not valid.all():
            T = np.where(valid[:, None, None], T, np.eye(4))
        r = metrics.depth_consistency(ex, (st[valid], T[valid]), pairs=prs, n_px=2500)
        return r["trunc_cost"]

    x0 = np.zeros(7)
    cA0, cB0 = cost(x0, A), cost(x0, B)
    log(f"handeye start: A {cA0:.5f} B {cB0:.5f}")
    out = {"start": {"A": cA0, "B": cB0}}
    # stage 1: time offset only
    best_dt, bc = 0.0, cA0
    for d in (-30, -20, -10, -5, 5, 10, 20, 30):
        z = np.zeros(7); z[6] = d / scale[6]
        c = cost(z, A)
        if c < bc:
            best_dt, bc = d, c
    out["time_offset_scan_best_ms"] = best_dt
    z0 = np.zeros(7); z0[6] = best_dt / scale[6]
    res = minimize(lambda z: cost(z, A), z0, method="Powell", options={"maxiter": 6, "xtol": 0.05, "ftol": 1e-5})
    x = res.x * scale
    cA, cB = cost(res.x, A), cost(res.x, B)
    out.update({"fitted_on_A": {"rotvec_deg": np.degrees(x[:3]).tolist(), "trans_m": x[3:6].tolist(), "time_offset_ms": float(x[6]),
                                "cost_A": cA, "cost_B_heldout": cB},
                "improvement_A": cA0 - cA, "improvement_B_heldout": cB0 - cB, "evals": int(res.nfev)})
    # translation-only / rotation-only / time-only validations on B
    for name, mask in (("rot_only", [1, 1, 1, 0, 0, 0, 0]), ("trans_only", [0, 0, 0, 1, 1, 1, 0]), ("time_only", [0, 0, 0, 0, 0, 0, 1])):
        z = res.x * np.array(mask, float)
        out[f"B_cost_{name}"] = cost(z, B)
    log(f"handeye: {out['fitted_on_A']} dA={out['improvement_A']:.5f} dB={out['improvement_B_heldout']:.5f}")
    out["x"] = x.tolist()
    return out
