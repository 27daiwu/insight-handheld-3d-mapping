"""P1.6 B2 — edge / boundary completeness of a reconstructed mesh against REPROJECTED RAW DEPTH EDGES (CPU).

For a set of depth keyframes of the extracted cache (``<work>/extracted``) the mesh is ray-cast into the depth camera at the depth
stamp pose (the same pose chain that fused it: trajectory @ T_rgb_depth) and compared with the raw 16-bit depth image:

* jump edge     pixel p (near side) whose 4-neighbour q is valid and farther by > ``jump_abs + jump_rel*z`` (the far-side pixel is the matching q)
* void edge     valid pixel next to an invalid (0) pixel  (silhouette to void; no information about what is behind)
* coverage(d)   fraction of raw-valid pixels at distance d px from a jump edge on the NEAR / FAR surface that the mesh reproduces
                (mesh hit and |z_mesh - z_raw| < ``tol_abs + tol_rel*z`` = 3 cm + 5 % z, the single-frame depth error band of P1.4 §3.1).  Far from edges (d >= 12) gives the baseline.
* erosion       distance (px -> mm via z/f) at which coverage(d) reaches 50 % of its baseline (near side = silhouette retreat)
* bias(d)       median (z_mesh - z_raw) vs d, near/far (TSDF smoothing across the jump: near side retreats / far side bulges forward)
* edge recall/precision  raw jump-edge pixels with a mesh jump edge within r px, and vice versa (r = 1, 2, 3 px)
* thin objects  connected components of the raw depth cut at jump edges, with maximum inscribed width <= ``thin_px`` : mesh coverage vs the rest
* uncovered     raw-valid pixels the mesh does not reproduce, split by distance to the nearest jump/void edge (<= 6 px: edge erosion / occlusion
                related, > 6 px: interior gap = low weight / pruned / cleaned region)

NOTE the P1.4 fusion deletes depth pixels whose 3x3 neighbourhood spans > 4 % z ("flying" filter, ``p13.fuse.clean_depth`` /
``TSDFConfig.filt.flying``): part of the near-side erosion is deliberate.  Pixel footprint of the depth camera: z/fx = z/307 (3.3 mm at 1 m).

CLI: python -m insight_mapping.p16.edgeq <mesh.ply> --cache <work dir> --traj <trajectory.csv> --out <dir> [--frames 24]
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2
import numpy as np
from scipy import ndimage

from . import common as Cm

DEFAULTS = {"jump_abs": 0.02, "jump_rel": 0.03, "tol_abs": 0.03, "tol_rel": 0.05, "depth_min": 0.25, "depth_max": 3.0, "thin_px": 12, "dmax": 12}


def raw_edges(z, p=DEFAULTS):
    """-> dict(valid, jump_near, jump_far, void) bool masks for a raw depth image (metres, 0 invalid)."""
    valid = (z >= p["depth_min"]) & (z <= p["depth_max"])
    zz = np.where(valid, z, np.inf).astype(np.float32)
    near = np.zeros(z.shape, bool); far = np.zeros(z.shape, bool); void = np.zeros(z.shape, bool)
    thr = p["jump_abs"] + p["jump_rel"] * z
    for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
        q = np.roll(zz, (dy, dx), axis=(0, 1))           # q[y,x] = zz[y-dy, x-dx]
        qv = np.roll(valid, (dy, dx), axis=(0, 1))
        jn = valid & qv & ((q - z) > thr)                   # neighbour q is farther -> p is a near-side edge pixel
        near |= jn
        far |= np.roll(jn, (-dy, -dx), axis=(0, 1))           # the matching far pixel (p + (-dy,-dx))
        void |= valid & ~qv
    far &= valid
    for m in (near, far, void):
        m[0, :] = m[-1, :] = False; m[:, 0] = m[:, -1] = False
    return {"valid": valid, "jump_near": near, "jump_far": far & ~near, "void": void & ~near}


def mesh_edges(zm, hit, p=DEFAULTS):
    """Same jump-edge definition on the ray-cast mesh depth (inf = miss)."""
    z = np.where(hit, zm, 0).astype(np.float32)
    e = raw_edges(z, {**p, "depth_min": 0.05, "depth_max": 50})
    return e["jump_near"] | e["jump_far"], e["jump_near"]


def _side_distance(edge_mask, z, valid, tol_abs=0.03, tol_rel=0.03, dmax=24):
    """Distance (px) of every valid pixel to the nearest ``edge_mask`` pixel of the SAME surface (|z - z_edge| small); inf otherwise."""
    if not edge_mask.any():
        return np.full(z.shape, np.inf, np.float32)
    d, (iy, ix) = ndimage.distance_transform_edt(~edge_mask, return_indices=True)
    ze = z[iy, ix]
    same = np.abs(z - ze) < tol_abs + tol_rel * ze
    out = np.where(valid & same & (d <= dmax), d, np.inf).astype(np.float32)
    return out


def frame_metrics(z, rend, p=DEFAULTS, K_f=307.38):
    """z: raw depth (m); rend: dict(z, hit) of the mesh ray-cast in the same camera. -> per-frame accumulators (dict of numpy arrays)."""
    ed = raw_edges(z, p)
    valid = ed["valid"]
    zm, hit = rend["z"], rend["hit"]
    ok = hit & valid & (np.abs(zm - z) < p["tol_abs"] + p["tol_rel"] * z)
    dz = np.where(hit, zm - z, np.nan)
    dN = _side_distance(ed["jump_near"], z, valid)
    dF = _side_distance(ed["jump_far"], z, valid)
    dmax = p["dmax"]
    bins = np.arange(0, dmax + 1)               # 0 = the edge pixel itself, bins of 1 px
    res = {}
    for name, dd in (("near", dN), ("far", dF)):
        b = np.where(np.isfinite(dd) & (dd < dmax), np.round(dd).astype(np.int64), -1)
        cnt = np.bincount(b[b >= 0], minlength=dmax)[:dmax]
        cov = np.bincount(b[(b >= 0) & ok], minlength=dmax)[:dmax]
        # mm per pixel = z / f ; accumulate the sum of z to convert later
        zs = np.bincount(b[b >= 0], weights=z[b >= 0], minlength=dmax)[:dmax]
        res[name] = {"cnt": cnt, "cov": cov, "zsum": zs}
        hh = np.isfinite(dz) & (b >= 0)
        res[name]["dz_samples"] = [dz[hh & (b == k)] for k in range(dmax)]
    # baseline coverage: valid pixels farther than dmax px from any jump/void edge
    anyd = np.minimum(np.nan_to_num(dN, posinf=1e9), np.nan_to_num(dF, posinf=1e9))
    e_all = ed["jump_near"] | ed["jump_far"] | ed["void"]
    dt_all = ndimage.distance_transform_edt(~e_all) if e_all.any() else np.full(z.shape, 1e3)
    base = valid & (dt_all > dmax)
    res["baseline"] = {"cnt": int(base.sum()), "cov": int((base & ok).sum())}
    # uncovered pixels split by distance to the nearest edge
    unc = valid & ~ok
    res["uncovered"] = {"total_valid": int(valid.sum()), "uncovered": int(unc.sum()), "edge_related": int((unc & (dt_all <= 6)).sum()), "interior": int((unc & (dt_all > 6)).sum()),
                        "uncovered_no_mesh": int((unc & ~hit).sum()), "uncovered_wrong_depth": int((unc & hit).sum())}
    # hallucinated: mesh hit where raw invalid (inside the depth FOV)
    res["mesh_where_raw_invalid"] = {"hit_invalid": int((hit & ~valid).sum()), "invalid": int((~valid).sum())}
    # edge recall / precision
    me, me_near = mesh_edges(zm, hit, p)
    re_ = ed["jump_near"] | ed["jump_far"]
    out = {}
    if re_.any() and me.any():
        d_to_me = ndimage.distance_transform_edt(~me); d_to_re = ndimage.distance_transform_edt(~re_)
        for r in (1, 2, 3):
            out[f"recall_{r}px"] = (int((d_to_me[re_] <= r).sum()), int(re_.sum()))
            out[f"precision_{r}px"] = (int((d_to_re[me] <= r).sum()), int(me.sum()))
        out["edge_offset_px"] = d_to_me[re_ & (d_to_me <= 6)]
    else:
        out = {"recall_1px": (0, int(re_.sum())), "precision_1px": (0, int(me.sum()))}
    res["edges"] = out
    # thin components: cut the raw depth at jump edges (both sides) and measure the inscribed width
    surf = valid & ~(ed["jump_near"] | ed["jump_far"])
    nlab, lab = cv2.connectedComponents(surf.astype(np.uint8), connectivity=4)
    thin_cnt = thin_cov = thick_cnt = thick_cov = 0
    n_thin_comp = 0
    if nlab > 1:
        dt = cv2.distanceTransform(surf.astype(np.uint8), cv2.DIST_L2, 3)
        area = np.bincount(lab.ravel(), minlength=nlab)
        wmax = ndimage.maximum(dt, lab, index=np.arange(nlab))
        thin_comp = (2 * np.asarray(wmax) <= p["thin_px"]) & (area >= 30); thin_comp[0] = False
        thick_comp = (2 * np.asarray(wmax) > p["thin_px"]) & (area >= 30); thick_comp[0] = False
        m_thin = thin_comp[lab]; m_thick = thick_comp[lab]
        thin_cnt = int(m_thin.sum()); thin_cov = int((m_thin & ok).sum()); thick_cnt = int(m_thick.sum()); thick_cov = int((m_thick & ok).sum())
        n_thin_comp = int(thin_comp.sum())
    res["thin"] = {"thin_px": thin_cnt, "thin_cov": thin_cov, "thick_px": thick_cnt, "thick_cov": thick_cov, "thin_components": n_thin_comp}
    return res


def analyze(mesh_ply, cache_dir, traj_csv, out_dir=None, n_frames=24, params=None, log=print, seed=0) -> dict:
    t0 = time.time()
    p = {**DEFAULTS, **(params or {})}
    V, F, _ = Cm.load_mesh(mesh_ply, colors=False)
    sc = Cm.Scene(V, F)
    sess = Cm.Session(cache_dir, traj_csv)
    K = sess.cam_d.K_mat; W, H = sess.cam_d.width, sess.cam_d.height
    f = float(K[0, 0])
    nd = len(sess.depth_idx)
    pick = np.unique(np.linspace(2, nd - 3, min(n_frames, nd - 4)).astype(int))
    dmax = p["dmax"]
    acc = {s: {"cnt": np.zeros(dmax), "cov": np.zeros(dmax), "zsum": np.zeros(dmax), "dz": [[] for _ in range(dmax)]} for s in ("near", "far")}
    base = np.zeros(2); unc = {}; edges = {}; thin = {}; offs = []; hall = np.zeros(2)
    used = 0
    for k, n in enumerate(pick):
        z = sess.depth_image(n)
        r = sc.cast(K, sess.T_wc_depth[n], W, H)
        m = frame_metrics(z, r, p, f)
        used += 1
        for s in ("near", "far"):
            acc[s]["cnt"] += m[s]["cnt"]; acc[s]["cov"] += m[s]["cov"]; acc[s]["zsum"] += m[s]["zsum"]
            for d in range(dmax):
                if len(m[s]["dz_samples"][d]):
                    acc[s]["dz"][d].append(m[s]["dz_samples"][d][::7])
        base += (m["baseline"]["cov"], m["baseline"]["cnt"])
        for kk, v in m["uncovered"].items():
            unc[kk] = unc.get(kk, 0) + v
        for kk, v in m["edges"].items():
            if kk == "edge_offset_px":
                offs.append(v[::5])
            else:
                a, b = edges.get(kk, (0, 0)); edges[kk] = (a + v[0], b + v[1])
        for kk, v in m["thin"].items():
            thin[kk] = thin.get(kk, 0) + v
        hall += (m["mesh_where_raw_invalid"]["hit_invalid"], m["mesh_where_raw_invalid"]["invalid"])
        if (k + 1) % 8 == 0:
            log(f"edgeq: {k + 1}/{len(pick)} frames")
    base_cov = base[0] / max(base[1], 1)
    rep = {"mesh": str(mesh_ply), "frames": int(used), "params": p, "depth_f_px": f, "baseline_coverage": float(base_cov), "baseline_pixels": int(base[1])}
    prof = {}
    for s in ("near", "far"):
        cnt = acc[s]["cnt"]; cov = acc[s]["cov"]
        zmean = acc[s]["zsum"] / np.maximum(cnt, 1)
        rows = []
        for d in range(dmax):
            dz = np.concatenate(acc[s]["dz"][d]) if acc[s]["dz"][d] else np.array([])
            rows.append({"d_px": d, "mm_per_px_mean": float(zmean[d] / f * 1e3), "n": int(cnt[d]), "coverage": float(cov[d] / max(cnt[d], 1)),
                         "coverage_rel_baseline": float(cov[d] / max(cnt[d], 1) / max(base_cov, 1e-9)),
                         "dz_median_mm": float(np.median(dz) * 1e3) if len(dz) > 20 else None, "dz_p10_mm": float(np.percentile(dz, 10) * 1e3) if len(dz) > 20 else None,
                         "dz_p90_mm": float(np.percentile(dz, 90) * 1e3) if len(dz) > 20 else None})
        prof[s] = rows
        rel = np.array([r_["coverage_rel_baseline"] for r_ in rows])
        mmpp = np.array([r_["mm_per_px_mean"] for r_ in rows])
        # erosion: first distance (linear interp) at which coverage_rel >= 0.5 ; also 0.8
        def cross(th):
            idx = np.nonzero(rel >= th)[0]
            if not len(idx):
                return None
            i = int(idx[0])
            if i == 0:
                return 0.0
            x = i - 1 + (th - rel[i - 1]) / max(rel[i] - rel[i - 1], 1e-9)
            return float(x)
        rep[f"erosion_{s}"] = {"px_50": cross(0.5), "px_80": cross(0.8), "mm_50": None if cross(0.5) is None else float(cross(0.5) * np.median(mmpp)),
                               "mm_80": None if cross(0.8) is None else float(cross(0.8) * np.median(mmpp))}
    rep["profile"] = prof
    rep["uncovered"] = {**unc, "uncovered_fraction": unc["uncovered"] / max(unc["total_valid"], 1),
                        "edge_related_fraction_of_uncovered": unc["edge_related"] / max(unc["uncovered"], 1),
                        "interior_fraction_of_uncovered": unc["interior"] / max(unc["uncovered"], 1)}
    rep["mesh_where_raw_invalid_fraction"] = float(hall[0] / max(hall[1], 1))
    rep["edges"] = {k: {"hit": int(v[0]), "total": int(v[1]), "fraction": float(v[0] / max(v[1], 1))} for k, v in edges.items()}
    if offs:
        o = np.concatenate(offs)
        rep["edge_offset_px_to_nearest_mesh_edge"] = {"median": float(np.median(o)), "p90": float(np.percentile(o, 90)), "n": int(len(o)),
                                                      "note": "for raw jump-edge pixels that have a mesh jump edge within 6 px"}
    rep["thin"] = {**thin, "thin_coverage": thin.get("thin_cov", 0) / max(thin.get("thin_px", 0), 1), "thick_coverage": thin.get("thick_cov", 0) / max(thin.get("thick_px", 0), 1),
                   "thin_px_limit": p["thin_px"], "note": "components of the raw depth cut at jump edges; thin = inscribed width <= thin_px (12 px ~ 4 cm at 1 m, ~12 cm at 3 m)"}
    rep["seconds"] = time.time() - t0
    if out_dir:
        Path(out_dir).mkdir(parents=True, exist_ok=True)
        Cm.dump_json(Path(out_dir) / "edgeq_analysis.json", rep)
    return rep


def edge_figure(mesh_ply, cache_dir, traj_csv, frame_frac, out_png, params=None):
    """Side-by-side: raw depth (jump edges red/ far-side blue) | mesh depth with its edges | difference overlay."""
    p = {**DEFAULTS, **(params or {})}
    V, F, _ = Cm.load_mesh(mesh_ply, colors=False)
    sc = Cm.Scene(V, F)
    sess = Cm.Session(cache_dir, traj_csv)
    n = int(frame_frac * (len(sess.depth_idx) - 1))
    z = sess.depth_image(n)
    K = sess.cam_d.K_mat; W, H = sess.cam_d.width, sess.cam_d.height
    r = sc.cast(K, sess.T_wc_depth[n], W, H)
    ed = raw_edges(z, p)
    me, men = mesh_edges(r["z"], r["hit"], p)
    def cmap(zz, ok):
        g = np.clip((zz - 0.3) / 2.7, 0, 1)
        im = cv2.applyColorMap((255 * (1 - g)).astype(np.uint8), cv2.COLORMAP_TURBO)
        im[~ok] = 30
        return im
    a = cmap(z, ed["valid"]); b = cmap(np.where(r["hit"], r["z"], 0), r["hit"])
    a[ed["jump_near"]] = (0, 0, 255); a[ed["jump_far"]] = (255, 120, 0)
    b[me] = (0, 0, 255)
    ok = r["hit"] & ed["valid"] & (np.abs(r["z"] - z) < p["tol_abs"] + p["tol_rel"] * z)
    c = np.zeros((H, W, 3), np.uint8)
    c[ed["valid"] & ok] = (70, 70, 70); c[ed["valid"] & ~ok] = (0, 200, 255); c[~ed["valid"] & r["hit"]] = (0, 120, 0)
    c[ed["jump_near"] | ed["jump_far"]] = (0, 0, 255); c[me & ~(ed["jump_near"] | ed["jump_far"])] = (255, 0, 255)
    im = np.concatenate([a, b, c], 1)
    im = cv2.resize(im, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_NEAREST)
    Cm.label(im, f"{Path(mesh_ply).parent.name} depth frame {n}: raw (red=jump near, blue=far)")
    Cm.label(im, "mesh render depth (red = mesh jump edges)", (int(W * 1.5) + 8, 22))
    Cm.label(im, "yellow: raw valid but not covered | grey covered | red raw edge | magenta mesh-only edge", (int(W * 3) + 8, 22), 0.45)
    Cm.fig_save(out_png, im)
    return str(out_png)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m insight_mapping.p16.edgeq")
    ap.add_argument("mesh"); ap.add_argument("--cache", required=True); ap.add_argument("--traj", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--frames", type=int, default=24); ap.add_argument("--figure", type=float, default=None, help="also write a figure for the depth frame at this fraction (0..1)")
    ns = ap.parse_args(argv)
    r = analyze(ns.mesh, ns.cache, ns.traj, ns.out, ns.frames)
    print(f"coverage baseline {r['baseline_coverage']:.3f}; erosion near {r['erosion_near']}; far {r['erosion_far']}")
    print("edges", {k: round(v['fraction'], 3) for k, v in r["edges"].items()}, "thin", round(r["thin"]["thin_coverage"], 3), "thick", round(r["thin"]["thick_coverage"], 3))
    if ns.figure is not None:
        print(edge_figure(ns.mesh, ns.cache, ns.traj, ns.figure, Path(ns.out) / "edgeq_figure.jpg"))


if __name__ == "__main__":
    main()
