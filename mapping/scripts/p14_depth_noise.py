"""P1.4 C-1: Insight 9 depth noise analysis (wall_test + high-frequency noise on scale_test/room_loop).

usage: PYTHONPATH=. .venv/bin/python scripts/p14_depth_noise.py [--out work/p14/wall_test/depth_study]
Writes noise_analysis.json + noise_*.png into the output dir.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from insight_mapping.extract import Extracted
from insight_mapping.p14 import depthq as dq

W14 = Path("work/p14")


def zbin_stats(z, r, edges):
    out = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (z >= lo) & (z < hi)
        if m.sum() < 500:
            continue
        rr = r[m]
        out.append({"z_lo": lo, "z_hi": hi, "z_mid": float(np.median(z[m])), "n": int(m.sum()), "std_m": float(rr.std()),
                    "mad_sigma_m": dq.mad_sigma(rr), "p90_abs_m": float(np.percentile(np.abs(rr - np.median(rr)), 90))})
    return out


def wall_analysis(work, traj, out, stride_px=2):
    ex = Extracted(work); seq = dq.DepthSeq(ex, traj)
    K = seq.K; H, W = seq.cam.height, seq.cam.width
    res = {"frames": len(seq), "fB_m_px": seq.fB}
    # disparity quantisation: distinct disparities of one frame
    z0 = seq.depth(len(seq) // 2)
    d = np.unique(np.round(seq.fB / z0[z0 > 0], 4))
    dd = np.diff(np.unique(np.round(seq.fB / np.unique(z0[z0 > 0]), 5)))
    res["disparity_step_px_median"] = float(np.median(dd)) if len(dd) else None
    res["valid_fraction_raw"] = []
    Zp, Rp, Rhf, Zhf, RAD, Rlf, U, V = [], [], [], [], [], [], [], []
    per_frame = []
    planes_w = []
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    rad = np.sqrt(((uu - K[0, 2]) / (W / 2)) ** 2 + ((vv - K[1, 2]) / (H / 2)) ** 2)   # 0 centre .. ~1.4 corner
    border = np.minimum.reduce([uu, vv, W - 1 - uu, H - 1 - vv])
    for i in range(len(seq)):
        z = seq.depth(i)
        res["valid_fraction_raw"].append(float((z > 0).mean()))
        z[(z < 0.2) | (z > 3.0)] = 0
        P, v, u = dq.backproject(z, K, stride_px)
        n, dd_, inl = dq.robust_plane(P, ransac_thresh=0.04, seed=i)
        r = P @ n + dd_
        if n[2] > 0:
            n, dd_, r = -n, -dd_, -r
        rhf, mhf = dq.highpass_residual(z, 3.0)
        mm = mhf[v, u] & inl
        per_frame.append({"i": i, "inlier_frac": float(inl.mean()), "z_med": float(np.median(P[inl, 2])),
                          "plane_mad_m": dq.mad_sigma(r[inl]), "plane_std_m": float(r[inl].std()),
                          "hf_mad_m": dq.mad_sigma(rhf[v[mm], u[mm]]),
                          "incidence_deg": float(np.degrees(np.arccos(abs(n[2]))))})
        Zp.append(P[inl, 2]); Rp.append(r[inl]); Rhf.append(rhf[v[mm], u[mm]]); Zhf.append(z[v[mm], u[mm]])
        RAD.append(rad[v[inl], u[inl]]); U.append(border[v[inl], u[inl]])
        # low-frequency part of the plane residual (bias blobs): blur the residual image
        rimg = np.zeros((H, W), np.float32); rimg[v[inl], u[inl]] = r[inl]
        msk = np.zeros((H, W), np.float32); msk[v[inl], u[inl]] = 1
        lf = cv2.GaussianBlur(rimg, (0, 0), 12) / np.maximum(cv2.GaussianBlur(msk, (0, 0), 12), 1e-6)
        Rlf.append(lf[v[inl], u[inl]])
        # world plane
        T = seq.T_wd[i]
        nw = T[:3, :3] @ n; c = T[:3, :3] @ (-dd_ * n) + T[:3, 3]
        planes_w.append((nw, -nw @ c, float(np.median(P[inl, 2]))))
    Zp, Rp, Rhf, Zhf, RAD, U, Rlf = map(np.concatenate, (Zp, Rp, Rhf, Zhf, RAD, U, Rlf))
    edges = np.round(np.arange(0.4, 1.31, 0.1), 2)
    res["plane_residual_by_z"] = zbin_stats(Zp, Rp, edges)
    res["highfreq_residual_by_z"] = zbin_stats(Zhf, Rhf, edges)
    res["lowfreq_residual_by_z"] = zbin_stats(Zp, Rlf, edges)
    res["plane_residual_total"] = {"std_m": float(Rp.std()), "mad_sigma_m": dq.mad_sigma(Rp), "p90_abs_m": float(np.percentile(np.abs(Rp), 90))}
    res["highfreq_total"] = {"std_m": float(Rhf.std()), "mad_sigma_m": dq.mad_sigma(Rhf)}
    res["lowfreq_total"] = {"std_m": float(Rlf.std()), "mad_sigma_m": dq.mad_sigma(Rlf)}
    # radial / border dependence (normalise out z: residual / z^2)
    rb = []
    for lo, hi in [(0, .3), (.3, .6), (.6, .9), (.9, 1.2), (1.2, 1.5)]:
        m = (RAD >= lo) & (RAD < hi)
        if m.sum() > 500:
            rb.append({"radius_lo": lo, "radius_hi": hi, "n": int(m.sum()), "z_med": float(np.median(Zp[m])),
                       "mad_sigma_m": dq.mad_sigma(Rp[m]), "std_m": float(Rp[m].std()),
                       "mad_sigma_over_z2": dq.mad_sigma(Rp[m] / Zp[m] ** 2)})
    res["plane_residual_by_radius"] = rb
    bb = []
    for lo, hi in [(0, 8), (8, 16), (16, 32), (32, 64), (64, 1000)]:
        m = (U >= lo) & (U < hi)
        if m.sum() > 300:
            bb.append({"border_px_lo": lo, "border_px_hi": hi, "n": int(m.sum()), "mad_sigma_m": dq.mad_sigma(Rp[m]),
                       "std_m": float(Rp[m].std()), "mean_m": float(Rp[m].mean())})
    res["plane_residual_by_border_distance"] = bb
    hz = res["highfreq_residual_by_z"]; pz = res["plane_residual_by_z"]
    res["sigma_fit_highfreq"] = dq.fit_sigma_model([b["z_mid"] for b in hz], [b["mad_sigma_m"] for b in hz], [b["n"] for b in hz])
    res["sigma_fit_plane_total"] = dq.fit_sigma_model([b["z_mid"] for b in pz], [b["mad_sigma_m"] for b in pz], [b["n"] for b in pz])
    res["per_frame"] = per_frame
    # world-plane consistency: offset of each frame's fitted plane from the global median wall plane
    N = np.array([p[0] for p in planes_w]); D = np.array([p[1] for p in planes_w])
    ref = np.median(N, 0); ref /= np.linalg.norm(ref)
    keep = (N @ ref) > np.cos(np.radians(15))
    off = D[keep] * (N[keep] @ ref) if False else D[keep]
    res["world_plane"] = {"frames_on_main_wall": int(keep.sum()), "normal": ref.tolist(),
                          "offset_std_m": float(np.std(off)), "offset_mad_sigma_m": dq.mad_sigma(off),
                          "offset_range_m": float(np.ptp(off)),
                          "normal_spread_deg_p90": float(np.percentile(np.degrees(np.arccos(np.clip(N[keep] @ ref, -1, 1))), 90))}
    # temporal: consecutive depth frames warped with VIO pose (pose error + per-frame bias + noise)
    tmp = {}
    for gap in (1, 2, 4):
        Zs, Ds = [], []
        for i in range(0, len(seq) - gap, 2):
            za, zb = seq.depth(i), seq.depth(i + gap)
            T_ba = np.linalg.inv(seq.T_wd[i + gap]) @ seq.T_wd[i]
            w = dq.warp_depth(za, T_ba, K)
            m = (w > 0) & (zb > 0)
            m[::2] = False
            Zs.append(zb[m]); Ds.append(zb[m] - w[m])
        Zs, Ds = np.concatenate(Zs), np.concatenate(Ds)
        tmp[f"gap{gap}"] = {"n": int(len(Ds)), "median_m": float(np.median(Ds)), "mad_sigma_m": dq.mad_sigma(Ds), "std_m": float(Ds.std()),
                            "p90_abs_m": float(np.percentile(np.abs(Ds), 90)), "by_z": zbin_stats(Zs, Ds, edges)}
    res["temporal_pairs"] = tmp
    # same-pose temporal noise proxy: residual high-pass difference between consecutive frames after warping removes
    # the low-frequency part; report the high-pass of the pair difference
    # plots
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.5))
    for key, lab in (("plane_residual_by_z", "plane residual (total)"), ("highfreq_residual_by_z", "high-freq pixel noise"),
                     ("lowfreq_residual_by_z", "low-freq (bias blobs)")):
        b = res[key]; ax[0].plot([x["z_mid"] for x in b], [1000 * x["mad_sigma_m"] for x in b], "o-", label=lab)
    for g, v_ in tmp.items():
        b = v_["by_z"]; ax[0].plot([x["z_mid"] for x in b], [1000 * x["mad_sigma_m"] for x in b], "s--", label=f"temporal {g} (VIO-warped)")
    zz = np.linspace(0.4, 1.3, 50)
    a, bq = res["sigma_fit_highfreq"]["a+b*z^2"]["coef"]
    ax[0].plot(zz, 1000 * (a + bq * zz ** 2), "k:", label=f"hf fit {1000*a:.2f}+{1000*bq:.2f}z² mm")
    a, bq = res["sigma_fit_plane_total"]["a+b*z^2"]["coef"]
    ax[0].plot(zz, 1000 * (a + bq * zz ** 2), "k-.", label=f"total fit {1000*a:.2f}+{1000*bq:.2f}z² mm")
    ax[0].set_xlabel("z [m]"); ax[0].set_ylabel("MAD sigma [mm]"); ax[0].legend(fontsize=7); ax[0].grid(alpha=.3)
    ax[0].set_title("wall_test depth noise vs distance")
    ax[1].bar([f"{x['radius_lo']}-{x['radius_hi']}" for x in rb], [1000 * x["mad_sigma_m"] for x in rb])
    ax[1].set_xlabel("normalised image radius"); ax[1].set_ylabel("plane residual MAD sigma [mm]"); ax[1].set_title("centre vs edge")
    pf = per_frame
    ax[2].plot([p["i"] for p in pf], [1000 * p["plane_mad_m"] for p in pf], label="plane MAD")
    ax[2].plot([p["i"] for p in pf], [1000 * p["hf_mad_m"] for p in pf], label="high-freq MAD")
    ax2 = ax[2].twinx(); ax2.plot([p["i"] for p in pf], [p["z_med"] for p in pf], "g", alpha=.4); ax2.set_ylabel("z median [m]", color="g")
    ax[2].set_xlabel("depth frame"); ax[2].set_ylabel("mm"); ax[2].legend(fontsize=8); ax[2].set_title("per frame")
    fig.tight_layout(); fig.savefig(out / "noise_wall_test.png", dpi=110); plt.close(fig)
    # example residual image
    i = len(seq) // 2; z = seq.depth(i); P, v, u = dq.backproject(z, K, 1)
    n, dd_, inl = dq.robust_plane(P, 0.04)
    rimg = np.zeros((H, W), np.float32); rimg[v, u] = P @ n + dd_
    if n[2] > 0:
        rimg = -rimg
    rhf, _ = dq.highpass_residual(z, 3.0)
    def cm(x, s):
        return cv2.applyColorMap(np.clip(x / s * 127 + 128, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)
    im = np.hstack([cm(rimg, 0.03), cm(rhf, 0.006)])
    cv2.putText(im, "plane residual +-3cm", (10, 25), 0, .7, (255, 255, 255), 2); cv2.putText(im, "high-pass residual +-6mm", (W + 10, 25), 0, .7, (255, 255, 255), 2)
    cv2.imwrite(str(out / "noise_residual_example.png"), im)
    return res


def hf_other(work, traj, n_frames=80):
    ex = Extracted(work); seq = dq.DepthSeq(ex, traj)
    idx = np.linspace(0, len(seq) - 1, min(n_frames, len(seq))).astype(int)
    Z, R = [], []
    for i in idx:
        z = seq.depth(i); z[(z < 0.2) | (z > 6)] = 0
        r, m = dq.highpass_residual(z, 3.0)
        m[::2] = False; m[:, ::2] = False
        Z.append(z[m]); R.append(r[m])
    Z, R = np.concatenate(Z), np.concatenate(R)
    edges = np.round(np.r_[np.arange(0.3, 2.0, 0.2), 2.5, 3.0, 4.0, 5.0], 2)
    b = zbin_stats(Z, R, edges)
    return {"frames": len(idx), "valid_fraction": None, "highfreq_by_z": b,
            "sigma_fit": dq.fit_sigma_model([x["z_mid"] for x in b], [x["mad_sigma_m"] for x in b], [x["n"] for x in b])}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=str(W14 / "wall_test/depth_study"))
    a = ap.parse_args(); out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    res = {"wall_test": wall_analysis(W14 / "wall_test", W14 / "wall_test/runs/p13_vio_jumpfix/trajectory.csv", out)}
    for s in ("scale_test", "room_loop"):
        res[s] = hf_other(W14 / s, W14 / s / "runs/p13_vio_jumpfix/trajectory.csv")
    # combined hf fit over all sessions (wider z range)
    allb = res["wall_test"]["highfreq_residual_by_z"] + res["scale_test"]["highfreq_by_z"] + res["room_loop"]["highfreq_by_z"]
    res["sigma_fit_highfreq_all_sessions"] = dq.fit_sigma_model([x["z_mid"] for x in allb], [x["mad_sigma_m"] for x in allb])
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for s, key in (("wall_test", "highfreq_residual_by_z"), ("scale_test", "highfreq_by_z"), ("room_loop", "highfreq_by_z")):
        b = res[s][key]; ax.plot([x["z_mid"] for x in b], [1000 * x["mad_sigma_m"] for x in b], "o-", label=s)
    a_, b_ = res["sigma_fit_highfreq_all_sessions"]["a+b*z^2"]["coef"]; zz = np.linspace(0.3, 5, 80)
    ax.plot(zz, 1000 * (a_ + b_ * zz ** 2), "k:", label=f"fit {1000*a_:.2f}+{1000*b_:.2f}z² mm")
    ax.set_xlabel("z [m]"); ax.set_ylabel("high-freq MAD sigma [mm]"); ax.legend(); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(out / "noise_highfreq_all.png", dpi=110); plt.close(fig)
    res["elapsed_s"] = time.time() - t0
    (out / "noise_analysis.json").write_text(json.dumps(res, indent=1, default=float))
    w = res["wall_test"]
    print(json.dumps({k: w[k] for k in ("plane_residual_total", "highfreq_total", "lowfreq_total", "world_plane", "sigma_fit_highfreq",
                                         "sigma_fit_plane_total", "plane_residual_by_radius", "plane_residual_by_border_distance", "disparity_step_px_median")}, indent=1))
    print(json.dumps({g: {k: v for k, v in x.items() if k != "by_z"} for g, x in w["temporal_pairs"].items()}, indent=1))
    print("all-session hf fit", res["sigma_fit_highfreq_all_sessions"])
    for s in ("scale_test", "room_loop"):
        print(s, [(round(x["z_mid"], 2), round(1000 * x["mad_sigma_m"], 2)) for x in res[s]["highfreq_by_z"]])
    print("wall hf", [(round(x["z_mid"], 2), round(1000 * x["mad_sigma_m"], 2)) for x in w["highfreq_residual_by_z"]])
    print("wall plane", [(round(x["z_mid"], 2), round(1000 * x["mad_sigma_m"], 2)) for x in w["plane_residual_by_z"]])
    print("elapsed", res["elapsed_s"])
