"""P1.4 D — map-level comparison of trajectory routes with the SAME fusion, plus before/after figures.

usage: python -m insight_mapping.p14.compare_maps <work_dir> <out_dir> [route ...]
  routes come from <work_dir>/routes/<name>/trajectory.csv (p14.routes) ; the frozen P1.3 result
  (<work_dir>/runs/p13_vio_jumpfix, old trajectory + old fusion) is always evaluated as "P1.3 baseline".
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d

from ..extract import Extracted
from ..p13 import viz
from ..slam import pipeline as sp
from .mapit import auto_gpu_budget


def _load(p, n=1_200_000):
    pc = o3d.io.read_point_cloud(str(p)); P = np.asarray(pc.points); C = (np.asarray(pc.colors)[:, ::-1] * 255).astype(np.uint8)
    if len(P) > n:
        i = np.random.default_rng(0).choice(len(P), n, replace=False); P, C = P[i], C[i]
    return P, C


def panel(map_ply, traj_csv, extent, title, zcut=None, size=900):
    P, C = _load(map_ply)
    k = np.all((P[:, :2] >= extent[0]) & (P[:, :2] <= extent[1]), 1)
    if zcut is not None:
        k &= P[:, 2] < zcut
    img, pr = viz.render_ortho(P[k], C[k], axes=(0, 1), size=(size * 2 // 3, size * 2 // 3), extent=extent, zaxis=2)
    img = cv2.resize(img, (size, size), interpolation=cv2.INTER_NEAREST); pr = (pr[0], pr[1] * 1.5, (size, size))
    if traj_csv is not None:
        ts, T = sp.read_trajectory_csv(traj_csv); viz.draw_traj(img, T[:, :3, 3], pr, axes=(0, 1), thick=1)
    viz.label(img, title, scale=0.7)
    return img


def slice_panel(map_ply, extent, z0, z1, title, size=900):
    """Horizontal slab (wall cross-sections): double / repeated walls show up as parallel lines."""
    P, C = _load(map_ply, 3_000_000)
    k = (P[:, 2] > z0) & (P[:, 2] < z1) & np.all((P[:, :2] >= extent[0]) & (P[:, :2] <= extent[1]), 1)
    img, _ = viz.render_ortho(P[k], np.full((k.sum(), 3), 235, np.uint8), axes=(0, 1), size=(size // 2, size // 2), extent=extent, zaxis=2)
    img = cv2.resize(img, (size, size), interpolation=cv2.INTER_NEAREST)
    viz.label(img, title, scale=0.7)
    return img


def run(work, out, routes, log=print):
    from . import tsdf, geomq
    work = Path(work); out = Path(out); out.mkdir(parents=True, exist_ok=True)
    ex = Extracted(work)
    res = {}
    base = work / "runs" / "p13_vio_jumpfix"
    items = [("P1.3 baseline (VIO jumpfix + P1.3 fusion 2 cm)", base / "map.ply", base / "trajectory.csv")]
    for r in routes:
        csv = work / "routes" / r / "trajectory.csv"
        if not csv.exists():
            log(f"skip {r}: no trajectory"); continue
        d = out / r
        if not (d / "map.ply").exists():
            t0 = time.time(); rep = tsdf.fuse_session(ex, csv, d, tsdf.TSDFConfig(gpu_budget_mib=auto_gpu_budget()), log=log)
            (d / "fuse_report.json").write_text(json.dumps({k: v for k, v in rep.items() if not k.startswith("_")}, indent=1, default=float))
        items.append((f"{r} + P1.4 TSDF", d / "map.ply", csv))
    for name, ply, csv in items:
        t0 = time.time()
        m = geomq.evaluate_map(ply, session=(ex, csv))
        res[name] = {"headline": m["headline"], "eval_s": time.time() - t0, "map": str(ply)}
        log(f"{name:50s} {json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in m['headline'].items()})}")
    (out / "map_compare.json").write_text(json.dumps(res, indent=1, default=float))
    # figures with a common extent
    P, _ = _load(items[-1][1], 400_000)
    lo, hi = np.percentile(P[:, :2], 0.5, axis=0), np.percentile(P[:, :2], 99.5, axis=0)
    zc = np.percentile(P[:, 2], 85); zs = np.percentile(P[:, 2], [35, 45])
    ext = (lo, hi)
    tops = [panel(p, c, ext, n[:48], zcut=zc) for n, p, c in items]
    slabs = [slice_panel(p, ext, zs[0], zs[1], f"{n[:30]}: slab z {zs[0]:.2f}-{zs[1]:.2f} m") for n, p, c in items]
    cv2.imwrite(str(out / "compare_top.png"), np.hstack(tops))
    cv2.imwrite(str(out / "compare_slab.png"), np.hstack(slabs))
    return res


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2], sys.argv[3:])
