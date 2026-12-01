"""P1.5 C — validation helpers: monolithic reference on any frame source, cloud/mesh comparison metrics, voxel equality."""
from __future__ import annotations

import time
from dataclasses import asdict

import numpy as np
import open3d as o3d
import open3d.core as o3c
from scipy.spatial import cKDTree

from ..p14 import tsdf as P14
from ..recon import fusion as F


def mono_reference(src, cfg, block_count=None, return_vol=False):
    """The p14.tsdf.fuse_session computation (integrate -> prune -> points -> mesh -> clean -> colour fill) on a frame source,
    in one grid.  Returns dict(P, N, C, V, T, VC, vol?)."""
    t0 = time.time()
    if block_count is None:
        from . import budget as B
        dp = B.dry_pass(src, cfg)
        block_count = int(dp.n_blocks * 1.1) + 2000
    c2 = P14.cfg_from_dict({**asdict(cfg), "block_count": block_count})
    vol = P14.WeightedTSDF(c2, src.K, src.shape)
    for i in range(src.n):
        z, col, cm = src.get(i)
        vol.integrate(z, src.pose(i), P14.weight_map(z, c2, src.K), P14.trunc_map(z, c2),
                      None if col is None else col.astype(np.float32), cm)
    pr = vol.prune()
    pcd = vol.point_cloud()
    pcd.normalize_normals() if pcd.has_normals() else None
    if pcd.has_colors():
        pcd.colors = o3d.utility.Vector3dVector(np.clip(np.asarray(pcd.colors), 0, 1))
    uncol = P14.fill_missing_colour(pcd) if cfg.color else None
    out = {"P": np.asarray(pcd.points).copy(), "N": np.asarray(pcd.normals).copy(), "C": np.asarray(pcd.colors).copy(), "uncol": uncol,
           "pruned": pr, "active_blocks": vol.active_blocks()}
    if cfg.mesh:
        mesh = F.clean_mesh(vol.mesh(), cfg.mesh_min_triangles)
        mesh.compute_vertex_normals()
        if cfg.color and mesh.has_vertex_colors():
            mesh.vertex_colors = o3d.utility.Vector3dVector(np.clip(np.asarray(mesh.vertex_colors), 0, 1))
            P14.fill_missing_colour(mesh)
        out.update(V=np.asarray(mesh.vertices).copy(), T=np.asarray(mesh.triangles).copy(), VN=np.asarray(mesh.vertex_normals).copy(),
                   VC=np.asarray(mesh.vertex_colors).copy())
    out["seconds"] = time.time() - t0
    if return_vol:
        out["vol"] = vol
    else:
        del vol
        o3c.cuda.release_cache()
    return out


def read_points(path):
    pc = o3d.io.read_point_cloud(str(path))
    return np.asarray(pc.points), np.asarray(pc.normals), np.asarray(pc.colors)


def read_mesh(path):
    m = o3d.io.read_triangle_mesh(str(path))
    return np.asarray(m.vertices), np.asarray(m.triangles), np.asarray(m.vertex_colors), np.asarray(m.vertex_normals)


def chamfer(A, B, max_pts=2_000_000, seed=0):
    """Symmetric chamfer statistics between point sets (nearest neighbour distances both ways)."""
    rng = np.random.default_rng(seed)
    a = A if len(A) <= max_pts else A[rng.choice(len(A), max_pts, replace=False)]
    b = B if len(B) <= max_pts else B[rng.choice(len(B), max_pts, replace=False)]
    d_ab = cKDTree(B).query(a, k=1, workers=-1)[0]
    d_ba = cKDTree(A).query(b, k=1, workers=-1)[0]
    d = np.concatenate([d_ab, d_ba])
    return {"mean_m": float(d.mean()), "median_m": float(np.median(d)), "p99_m": float(np.percentile(d, 99)), "max_m": float(d.max()),
            "frac_exact": float((d < 1e-9).mean()), "a_to_b_mean": float(d_ab.mean()), "b_to_a_mean": float(d_ba.mean()),
            "frac_gt_1mm": float((d > 1e-3).mean()), "frac_gt_1cm": float((d > 1e-2).mean())}


def mesh_edge_stats(V, T):
    """Boundary edges (used by exactly 1 triangle), non-manifold edges (>2), after exact vertex merge."""
    if len(T) == 0:
        return {"boundary_edges": 0, "nonmanifold_edges": 0, "edges": 0}
    e = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]])
    e = np.sort(e, 1)
    key = e[:, 0].astype(np.int64) * (int(V.shape[0]) + 1) + e[:, 1]
    _, cnt = np.unique(key, return_counts=True)
    return {"boundary_edges": int((cnt == 1).sum()), "nonmanifold_edges": int((cnt > 2).sum()), "edges": int(len(cnt))}


def mesh_signature(V, T):
    """Order independent mesh description: sorted triangle centroids (rounded to 1 nm)."""
    c = V[T].mean(1)
    k = np.round(c * 1e9).astype(np.int64)
    o = np.lexsort((k[:, 2], k[:, 1], k[:, 0]))
    return c[o]


def grid_voxels(vol, keys_box=None):
    """dict block-key -> (tsdf, weight, colour, cw) arrays (512 voxels per block) of the active blocks, optionally limited to a box
    of block coordinates [lo, hi)."""
    hm = vol.vbg.hashmap()
    buf = hm.active_buf_indices().to(o3c.int64)
    keys = hm.key_tensor()[buf].cpu().numpy()
    R = vol.cfg.block_resolution ** 3
    arrs = {a: vol.vbg.attribute(a).reshape((-1, R * c))[buf].cpu().numpy() for a, c in vol.ATTRS}
    if keys_box is not None:
        lo, hi = keys_box
        m = np.all((keys >= np.asarray(lo)) & (keys < np.asarray(hi)), 1)
        keys = keys[m]; arrs = {a: v[m] for a, v in arrs.items()}
    return keys, arrs


def compare_voxels(k1, a1, k2, a2):
    """Per-voxel equality between two grids: returns dict with number of blocks, max abs diffs (matched blocks), bit-equality."""
    from .budget import pack
    p1, p2 = pack(k1), pack(k2)
    o1, o2 = np.argsort(p1), np.argsort(p2)
    s1, s2 = p1[o1], p2[o2]
    common = np.intersect1d(s1, s2)
    i1 = o1[np.searchsorted(s1, common)]; i2 = o2[np.searchsorted(s2, common)]
    res = {"blocks_a": int(len(k1)), "blocks_b": int(len(k2)), "common": int(len(common)), "only_a": int(len(k1) - len(common)),
           "only_b": int(len(k2) - len(common))}
    for name in a1:
        x, y = a1[name][i1], a2[name][i2]
        res[f"{name}_max_abs_diff"] = float(np.abs(x - y).max()) if len(common) else 0.0
        res[f"{name}_bit_equal"] = bool(np.array_equal(x, y))
    return res
