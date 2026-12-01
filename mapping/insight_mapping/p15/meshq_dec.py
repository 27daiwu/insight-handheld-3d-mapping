"""P1.5 B — decimation / LOD generation for vertex-coloured triangle meshes.

Methods (``method``):
 * ``quadric``  open3d ``simplify_quadric_decimation`` in a single pass (best quality per triangle, single-threaded, slow and
                memory hungry for >5 M triangles).
 * ``cluster``  open3d vertex clustering (``voxel`` chosen from the triangle target; fast, uniform, no feature preservation).
 * ``tiled``    OUR chunked variant: faces are split into square XY tiles (``tile`` m); every tile is decimated independently
                (in parallel processes) by quadric decimation with a very large ``boundary_weight`` so that tile borders and the
                real mesh boundaries stay at full resolution (-> no cracks), then tiles are welded back by exact vertex
                coordinates.  With ``adaptive=True`` the per-tile triangle budget is biased towards tiles with more curved
                surface (feature-preserving budget), otherwise proportional to the tile's triangle count.
 * ``auto``     quadric (default) up to ``auto_tiled_above`` triangles (30 M: measured 96 s / 7.5 GB peak RSS for 11.8 M -> 2 M),
                tiled above.  NOTE tiled is ~3x faster but open3d's quadric only *penalises* boundary collapses, so tile seams
                can crack (open edges along the seams); use it for previews / huge inputs only.

Colour: after decimation every ORIGINAL vertex colour is averaged into its nearest decimated vertex (area-averaging, avoids
aliasing); decimated vertices that receive nothing take the barycentric colour of their closest point on the original
surface.  Normals are recomputed on the decimated mesh.
"""
from __future__ import annotations

import os
import time

import numpy as np
import open3d as o3d

from . import meshq_topo as T

_G = {}   # fork-shared state for worker processes


def _quadric(V, F, C, target, boundary_weight=1.0):
    m = T.to_o3d(V, F, C)
    d = m.simplify_quadric_decimation(int(max(target, 4)), boundary_weight=float(boundary_weight))
    return np.asarray(d.vertices).copy(), np.asarray(d.triangles).astype(np.int64), None


def _tile_job(args):
    k, target, bw = args
    V, F = _G["V"], _G["F"]
    sel = _G["tile_faces"][k]
    v, f, _, _ = T.compact(V, F, None, sel)
    if len(f) <= target:
        return k, v, f
    v2, f2, _ = _quadric(v, f, None, target, bw)
    return k, v2, f2


def tile_faces_by_xy(V, F, tile):
    cen = V[F[:, 0]] + V[F[:, 1]] + V[F[:, 2]]
    cen = cen / 3.0
    ij = np.floor(cen[:, :2] / tile).astype(np.int64)
    ij -= ij.min(0)
    key = ij[:, 0] * 100003 + ij[:, 1]
    order = np.argsort(key, kind="stable")
    ks = key[order]
    st = np.r_[0, np.nonzero(np.diff(ks))[0] + 1]
    en = np.r_[st[1:], len(ks)]
    return [order[a:b] for a, b in zip(st, en)]


def decimate_tiled(V, F, target, tile=2.0, workers=6, boundary_weight=1e5, adaptive=False, min_tile_faces=2000, log=print):
    """-> V2, F2, info (tiles, seconds, ...)."""
    import multiprocessing as mp
    t0 = time.time()
    tf = tile_faces_by_xy(V, F, tile)
    n = np.array([len(x) for x in tf], float)
    if adaptive:
        fn, ar = T.face_normals_area(V, F)
        # tile feature measure: fraction of faces whose normal differs > 25 deg from the tile mean normal
        feat = np.zeros(len(tf))
        for k, x in enumerate(tf):
            nm = fn[x].mean(0); nm /= max(np.linalg.norm(nm), 1e-9)
            feat[k] = np.mean(fn[x] @ nm < np.cos(np.radians(25)))
        w = n * (0.4 + 2.0 * feat / max(feat.max(), 1e-9))
    else:
        w = n
    budget = np.maximum(w / w.sum() * target, 0)
    # tiles smaller than min_tile_faces stay untouched (they are cheap); redistribute their share
    keep_full = n < min_tile_faces
    rest = target - n[keep_full].sum()
    budget = np.where(keep_full, n, np.maximum(w * (rest / max(w[~keep_full].sum(), 1e-9)), 100))
    _G.update(V=V, F=F, tile_faces=tf)
    jobs = [(k, int(budget[k]), boundary_weight) for k in range(len(tf))]
    jobs.sort(key=lambda j: -len(tf[j[0]]))
    ctx = mp.get_context("fork")
    out = {}
    with ctx.Pool(workers) as pool:
        for k, v, f in pool.imap_unordered(_tile_job, jobs, chunksize=1):
            out[k] = (v, f)
    _G.clear()
    Vs, Fs, off = [], [], 0
    for k in range(len(tf)):
        v, f = out[k]
        Vs.append(v); Fs.append(f + off); off += len(v)
    Vc = np.concatenate(Vs); Fc = np.concatenate(Fs)
    # weld identical coordinates (tile borders were preserved exactly)
    key = np.round(Vc / 1e-7).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inv = np.asarray(inv).ravel()
    V2 = Vc[first]; F2 = inv[Fc]
    ok = (F2[:, 0] != F2[:, 1]) & (F2[:, 1] != F2[:, 2]) & (F2[:, 2] != F2[:, 0])
    F2 = F2[ok]
    V2, F2, _, _ = T.compact(V2, F2, None)
    return V2, F2, {"tiles": len(tf), "tile_m": tile, "workers": workers, "adaptive": adaptive, "seconds": time.time() - t0,
                    "tiles_untouched": int(keep_full.sum())}


def transfer_colour(V0, F0, C0, V1, F1, workers=8):
    """Area-averaged colour transfer (see module doc).  -> C1 (N1,3) float32."""
    from scipy.spatial import cKDTree
    tree = cKDTree(V1)
    _, nn = tree.query(V0, k=1, workers=workers)
    n1 = len(V1)
    cnt = np.bincount(nn, minlength=n1)
    C1 = np.zeros((n1, 3), np.float32)
    for d in range(3):
        C1[:, d] = np.bincount(nn, weights=C0[:, d], minlength=n1) / np.maximum(cnt, 1)
    miss = cnt == 0
    if miss.any():
        import open3d.core as o3c
        sc = o3d.t.geometry.RaycastingScene()
        sc.add_triangles(o3c.Tensor(V0.astype(np.float32)), o3c.Tensor(F0.astype(np.uint32)))
        ans = sc.compute_closest_points(o3c.Tensor(V1[miss].astype(np.float32)))
        pid = ans["primitive_ids"].numpy().astype(np.int64); uv = ans["primitive_uvs"].numpy()
        tri = F0[pid]
        b1, b2 = uv[:, 0:1], uv[:, 1:2]
        C1[miss] = (1 - b1 - b2) * C0[tri[:, 0]] + b1 * C0[tri[:, 1]] + b2 * C0[tri[:, 2]]
    return C1


def decimate_arrays(V, F, C, target, method="auto", params=None, log=print):
    """-> V1, F1, C1, info.  ``target`` = number of triangles to aim for."""
    p = {"tile": 2.0, "workers": 6, "adaptive": False, "boundary_weight": 1e5, "auto_tiled_above": 30_000_000, "cluster_iter": 6}
    p.update(params or {})
    t0 = time.time(); rss0 = _rss()
    if method == "auto":
        method = "tiled" if len(F) > p["auto_tiled_above"] else "quadric"
    info = {"method": method, "target": int(target), "input_triangles": int(len(F))}
    if method == "quadric":
        V1, F1, _ = _quadric(V, F, None, target, p["boundary_weight"] if p.get("quadric_boundary") else 1.0)
    elif method == "tiled":
        V1, F1, ti = decimate_tiled(V, F, target, p["tile"], p["workers"], p["boundary_weight"], p["adaptive"], log=log)
        info.update(ti)
    elif method == "cluster":
        m = T.to_o3d(V, F)
        area = float(T.face_normals_area(V, F)[1].sum())
        # triangles ~ 2*area/(voxel^2 * k): bisect on voxel size
        lo, hi = 1e-3, 2.0; best = None
        for _ in range(p["cluster_iter"]):
            mid = np.sqrt(lo * hi)
            d = m.simplify_vertex_clustering(mid, o3d.geometry.SimplificationContraction.Average)
            nt = len(d.triangles)
            best = d
            if nt > target:
                lo = mid
            else:
                hi = mid
        V1, F1 = np.asarray(best.vertices).copy(), np.asarray(best.triangles).astype(np.int64)
        info["cluster_voxel_m"] = float(mid)
    else:
        raise ValueError(method)
    info["decimate_s"] = time.time() - t0
    t1 = time.time()
    C1 = transfer_colour(V, F, C, V1, F1) if C is not None else None
    info["colour_transfer_s"] = time.time() - t1
    info["triangles"] = int(len(F1)); info["vertices"] = int(len(V1)); info["ratio"] = len(F1) / max(len(F), 1)
    info["seconds"] = time.time() - t0
    info["rss_delta_mib"] = _rss() - rss0
    return V1, F1, C1, info


def _rss():
    import psutil
    return psutil.Process().memory_info().rss / 2 ** 20


# ------------------------------------------------------------------------------------------------ evaluation
def evaluate_decimation(V0, F0, C0, V1, F1, C1, n_samples=400_000, crops=6, seed=0, curvature=True):
    """Geometry / normal / colour / quality / feature metrics of a decimated mesh against the original."""
    import open3d.core as o3c
    from .meshq_clean import _sample_surface
    rng = np.random.default_rng(seed)
    voxel = float(np.median(np.linalg.norm(V0[F0[:2000000, 0]] - V0[F0[:2000000, 1]], axis=1)))

    def scene(V, F):
        sc = o3d.t.geometry.RaycastingScene()
        sc.add_triangles(o3c.Tensor(np.ascontiguousarray(V, np.float32)), o3c.Tensor(np.ascontiguousarray(F, np.uint32)))
        return sc

    s0, s1 = scene(V0, F0), scene(V1, F1)
    fn0, _ = T.face_normals_area(V0, F0); fn1, ar1 = T.face_normals_area(V1, F1)

    def closest(sc, Q):
        res = {"d": [], "pid": [], "uv": []}
        for s in range(0, len(Q), 200_000):
            a = sc.compute_closest_points(o3c.Tensor(Q[s:s + 200_000]))
            P = a["points"].numpy()
            res["d"].append(np.linalg.norm(P - Q[s:s + 200_000], axis=1)); res["pid"].append(a["primitive_ids"].numpy().astype(np.int64)); res["uv"].append(a["primitive_uvs"].numpy())
        return {k: np.concatenate(v) for k, v in res.items()}

    # decimated -> original
    Q1 = _sample_surface(V1, F1, n_samples, None, seed)
    c1 = closest(s0, Q1)
    # original -> decimated
    Q0 = _sample_surface(V0, F0, n_samples, None, seed + 1)
    c0 = closest(s1, Q0)
    out = {"voxel_m": voxel, "target_ratio": len(F1) / len(F0)}
    st = lambda d: {"mean_mm": float(d.mean() * 1000), "p50_mm": float(np.median(d) * 1000), "p99_mm": float(np.percentile(d, 99) * 1000), "max_mm": float(d.max() * 1000)}
    out["dec_to_orig"] = st(c1["d"]); out["orig_to_dec"] = st(c0["d"])
    out["chamfer_sym_mm"] = float((c1["d"].mean() + c0["d"].mean()) * 500)
    out["hausdorff_p99_mm"] = float(max(np.percentile(c1["d"], 99), np.percentile(c0["d"], 99)) * 1000)
    out["hausdorff_max_mm"] = float(max(c1["d"].max(), c0["d"].max()) * 1000)
    out["hausdorff_p99_over_voxel"] = out["hausdorff_p99_mm"] / 1000 / voxel
    # normal deviation: decimated surface sample's face normal vs the original face normal at the closest point
    pick = rng.choice(len(F1), n_samples, p=ar1 / ar1.sum())
    r1 = np.sqrt(rng.random(n_samples)); r2 = rng.random(n_samples)
    Qn = ((1 - r1)[:, None] * V1[F1[pick, 0]] + (r1 * (1 - r2))[:, None] * V1[F1[pick, 1]] + (r1 * r2)[:, None] * V1[F1[pick, 2]]).astype(np.float32)
    cn = closest(s0, Qn)
    ang = np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", fn1[pick], fn0[cn["pid"]]), -1, 1)))
    out["normal_dev_deg"] = {"p50": float(np.median(ang)), "p90": float(np.percentile(ang, 90)), "p99": float(np.percentile(ang, 99)), "mean": float(ang.mean())}
    # colour error at those samples
    if C0 is not None and C1 is not None:
        tri1 = F1[pick]; col1 = (1 - r1)[:, None] * C1[tri1[:, 0]] + (r1 * (1 - r2))[:, None] * C1[tri1[:, 1]] + (r1 * r2)[:, None] * C1[tri1[:, 2]]
        tri0 = F0[cn["pid"]]; b1, b2 = cn["uv"][:, 0:1], cn["uv"][:, 1:2]
        col0 = (1 - b1 - b2) * C0[tri0[:, 0]] + b1 * C0[tri0[:, 1]] + b2 * C0[tri0[:, 2]]
        dc = np.abs(col1 - col0).mean(1) * 255
        out["colour_err_grey"] = {"mean": float(dc.mean()), "p50": float(np.median(dc)), "p90": float(np.percentile(dc, 90)), "p99": float(np.percentile(dc, 99))}
    q = T.triangle_quality(V1, F1)
    out["triangle_quality"] = {"radius_ratio_p1": float(np.percentile(q["radius_ratio"], 1)), "radius_ratio_p10": float(np.percentile(q["radius_ratio"], 10)),
                               "radius_ratio_p50": float(np.percentile(q["radius_ratio"], 50)), "sliver_frac_q_lt_0.05": float((q["radius_ratio"] < 0.05).mean()),
                               "edge_len_mm_p50": float(np.median(q["longest"]) * 1000)}
    # boundary preservation
    e0 = T.edge_info(F0, len(V0)); e1 = T.edge_info(F1, len(V1))
    b0 = e0.boundary_edges; b1_ = e1.boundary_edges
    L0 = float(np.linalg.norm(V0[e0.lo[b0]] - V0[e0.hi[b0]], axis=1).sum()); L1 = float(np.linalg.norm(V1[e1.lo[b1_]] - V1[e1.hi[b1_]], axis=1).sum())
    out["boundary_length_m"] = {"orig": L0, "dec": L1, "ratio": L1 / max(L0, 1e-9)}
    out["boundary_edges"] = {"orig": int(len(b0)), "dec": int(len(b1_))}
    out["nonmanifold_edges_dec"] = int(len(e1.nonmanifold_edges))
    # curvature on dense surface crops (same boxes in both meshes)
    if curvature:
        from ..p14 import geomq
        cen0 = V0[F0[:, 0]]; cen1 = V1[F1[:, 0]]
        res = []
        for b in range(crops):
            c = cen0[rng.integers(len(cen0))]
            m0 = np.all(np.abs(cen0 - c) < 0.5, axis=1); m1 = np.all(np.abs(cen1 - c) < 0.5, axis=1)
            if m0.sum() < 3000 or m1.sum() < 100:
                continue
            P0 = _sample_surface(V0, F0[m0], 80_000, None, b).astype(np.float64); P1 = _sample_surface(V1, F1[m1], 80_000, None, b).astype(np.float64)
            k0 = geomq.curvature_stats(P0, 0.03, 80, 3000, b); k1 = geomq.curvature_stats(P1, 0.03, 80, 3000, b)
            if k0["p99"] and k1["p99"]:
                res.append((k0["p50"], k0["p99"], k1["p50"], k1["p99"]))
        if res:
            r = np.array(res)
            out["curvature_crops"] = {"n": len(res), "p99_orig": float(r[:, 1].mean()), "p99_dec": float(r[:, 3].mean()), "p99_retention": float((r[:, 3] / r[:, 1]).mean()),
                                      "p50_orig": float(r[:, 0].mean()), "p50_dec": float(r[:, 2].mean())}
    return out


def lod_targets(n_tri, targets=(2_000_000, 500_000), max_ratio=0.5):
    """Effective triangle targets per LOD level: min(configured, max_ratio x previous level) so small meshes still get coarser LODs."""
    out = []; prev = n_tri
    for t in targets:
        t_eff = int(min(t, max_ratio * prev))
        out.append(t_eff); prev = t_eff
    return out
