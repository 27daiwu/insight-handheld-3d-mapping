"""P1.5 C — mesh part of the block-wise fusion: per-unit mesh cleaning / ownership and seam-free stitching.

Per unit (``unit_mesh``): marching-cubes mesh of core+margin -> p14 cleaning (degenerate, duplicated vertices) -> colour fill of
vertices without direct colour (neighbours within 5 cm, margin guarantees they are in the region) -> keep only the triangles
whose centroid lies in the unit CORE (half-open block box; every marching-cubes triangle lives inside one lattice cell and cells
never straddle a block boundary, so each triangle is owned by exactly one unit) -> local connected components.

Stitching (``stitch_meshes``, streaming, never holds more than one unit in RAM besides the small seam tables):
  1. seam vertices = vertices lying on a core-box face.  Their coordinates are bit-identical in the neighbouring unit (same voxel
     lattice, same voxel data), so they are matched by exact coordinates (64-bit hash + verification);
  2. connected components are merged across units through shared seam EDGES; components with fewer than ``min_triangles``
     triangles are dropped (p14 ``clean_mesh`` semantics, but global);
  3. vertex normals = area-weighted sum of the adjacent triangles of ALL units (seam vertices accumulate across units, equal to
     ``compute_vertex_normals`` of the monolithic mesh);
  4. vertices are written once (seam vertices by the first unit), faces with global indices -> PLY identical in structure to p14.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from . import bt_io

SEAM_EPS_BLOCKS = 1e-3          # a vertex within this many blocks (80 um at 8 cm blocks) of a core face is a seam candidate


def _hash_rows(V: np.ndarray) -> np.ndarray:
    """Exact 64-bit hash of float64 coordinate triples."""
    b = np.ascontiguousarray(V, dtype=np.float64).view(np.uint64).reshape(-1, 3)
    h = b[:, 0] * np.uint64(0x9E3779B97F4A7C15)
    h = (h ^ (h >> np.uint64(29))) + b[:, 1] * np.uint64(0xC2B2AE3D27D4EB4F)
    h = (h ^ (h >> np.uint64(31))) + b[:, 2] * np.uint64(0x165667B19E3779F9)
    return (h ^ (h >> np.uint64(32))).view(np.int64)


def seam_mask(V: np.ndarray, lo, hi, bs: float) -> np.ndarray:
    b = V / bs
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    return np.any((np.abs(b - lo) < SEAM_EPS_BLOCKS) | (np.abs(b - hi) < SEAM_EPS_BLOCKS), axis=1)


def owner_mask_points(P: np.ndarray, lo, hi, bs: float) -> np.ndarray:
    b = np.floor(P / bs)
    return np.all((b >= np.asarray(lo)) & (b < np.asarray(hi)), axis=1)


def unit_mesh(mesh: o3d.geometry.TriangleMesh, lo, hi, bs: float, fill_fn=None):
    """Region mesh (legacy, vertex colours 0..1) -> dict(V, C, T, comp, seam) of the triangles owned by the core [lo, hi)."""
    mesh.remove_degenerate_triangles(); mesh.remove_duplicated_vertices(); mesh.remove_unreferenced_vertices()
    if len(mesh.triangles) == 0:
        return None
    nofill = None
    if mesh.has_vertex_colors():
        mesh.vertex_colors = o3d.utility.Vector3dVector(np.clip(np.asarray(mesh.vertex_colors), 0, 1))
        if fill_fn is not None:
            nofill = fill_fn(mesh)               # fraction without direct colour (p14 fill_missing_colour on the region)
    V = np.asarray(mesh.vertices); T = np.asarray(mesh.triangles)
    C = np.asarray(mesh.vertex_colors) if mesh.has_vertex_colors() else np.full((len(V), 3), 0.5)
    cen = V[T].mean(1)
    own = owner_mask_points(cen, lo, hi, bs)
    if not own.any():
        return None
    T = T[own]
    used, inv = np.unique(T, return_inverse=True)
    T = inv.reshape(-1, 3).astype(np.int32)
    V = V[used]; C = C[used].astype(np.float32)
    sub = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(T))
    cl, n, _ = sub.cluster_connected_triangles()
    comp = np.asarray(cl).astype(np.int32)
    return {"V": V, "C": C, "T": T, "comp": comp, "seam": seam_mask(V, lo, hi, bs), "nofill": -1.0 if nofill is None else float(nofill),
            "n_region_vertices": int(len(mesh.vertices))}


def save_unit_mesh(path, d):
    np.savez(path, V=d["V"], C=d["C"], T=d["T"], comp=d["comp"], seam=d["seam"])


def _load(path):
    z = np.load(path)
    return z["V"], z["C"], z["T"], z["comp"], z["seam"]


def _tri_normals(V, T):
    return np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])


def _seam_groups(xall: np.ndarray, tol: float, unit_of: np.ndarray):
    """Group seam vertices of different units that are the same geometric vertex.  Only MUTUALLY NEAREST pairs (per other unit)
    within ``tol`` are merged, so distinct nearby vertices are never chained together.  Returns (group id per vertex, first index
    per group)."""
    from scipy.spatial import cKDTree
    n = len(xall)
    if n == 0:
        return np.zeros(0, np.int64), np.zeros(0, np.int64)
    tree = cKDTree(xall)
    pairs = tree.query_pairs(tol, output_type="ndarray")
    pairs = pairs[unit_of[pairs[:, 0]] != unit_of[pairs[:, 1]]]       # vertices of ONE unit are distinct by construction
    if len(pairs):
        d = np.linalg.norm(xall[pairs[:, 0]] - xall[pairs[:, 1]], axis=1)
        ij = np.concatenate([pairs, pairs[:, ::-1]]); dd = np.concatenate([d, d])
        # best partner of vertex i inside unit unit_of[j]
        key = ij[:, 0] * (unit_of.max() + 1) + unit_of[ij[:, 1]]
        o = np.lexsort((dd, key))
        ij, dd, key = ij[o], dd[o], key[o]
        first_ = np.concatenate([[True], key[1:] != key[:-1]])
        best = {}
        bi, bj = ij[first_, 0], ij[first_, 1]
        bk = bi * (unit_of.max() + 1) + unit_of[bj]
        # mutual: j's best partner in unit_of[i] is i
        lookup_keys = bk; lookup_vals = bj
        so = np.argsort(lookup_keys); lk, lv = lookup_keys[so], lookup_vals[so]
        rev = bj * (unit_of.max() + 1) + unit_of[bi]
        pos = np.searchsorted(lk, rev)
        pos = np.minimum(pos, len(lk) - 1)
        mutual = (lk[pos] == rev) & (lv[pos] == bi)
        pairs = np.stack([bi[mutual], bj[mutual]], 1)
    else:
        pairs = np.zeros((0, 2), np.int64)
    g = coo_matrix((np.ones(len(pairs), np.int8), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
    ng, lab = connected_components(g, directed=False)
    first = np.full(ng, n, np.int64)
    np.minimum.at(first, lab, np.arange(n))
    return lab.astype(np.int64), first


def stitch_meshes(files: list, out_path, min_triangles: int, tmp_dir, voxel: float = 0.01, log=print) -> dict:
    """files: per-unit npz paths (processing order).  Writes ``out_path`` (binary PLY).  Returns statistics."""
    nu = len(files)
    # ---- pass 1: seam vertex groups, node (unit, component) graph through shared seam edges
    seam_xyz, seam_cnt = [], []
    node_off, node_cnt = [], []
    off = 0
    maxabs = 0.0
    for u, f in enumerate(files):
        V, C, T, comp, seam = _load(f)
        ncomp = int(comp.max()) + 1 if len(comp) else 0
        node_off.append(off); node_cnt.append(np.bincount(comp, minlength=ncomp)); off += ncomp
        seam_xyz.append(V[seam]); seam_cnt.append(int(seam.sum()))
        if seam.any():
            maxabs = max(maxabs, float(np.abs(V[seam]).max()))
    n_nodes = off
    node_sizes = np.concatenate(node_cnt) if node_cnt else np.zeros(0, int)
    xall = np.concatenate(seam_xyz) if seam_xyz else np.zeros((0, 3))
    tol = max(1e-3 * voxel, 4.0 * float(np.spacing(np.float32(max(maxabs, 1.0)))))
    unit_of = np.repeat(np.arange(nu), seam_cnt)
    grp, first = _seam_groups(xall, tol, unit_of)
    tab_xyz = xall[first] if len(first) else np.zeros((0, 3))        # canonical position of every seam vertex (first unit)
    nsv = len(first)
    soff = np.concatenate([[0], np.cumsum(seam_cnt)])
    eu, ec, ea, eb = [], [], [], []
    for u, f in enumerate(files):
        if not seam_cnt[u]:
            continue
        V, C, T, comp, seam = _load(f)
        loc = np.full(len(V), -1, np.int64); loc[np.nonzero(seam)[0]] = grp[soff[u]:soff[u + 1]]
        sg = loc[T]                                                     # (m,3) seam group id or -1
        for a, b in ((0, 1), (1, 2), (2, 0)):
            m = (sg[:, a] >= 0) & (sg[:, b] >= 0)
            if m.any():
                eu.append(np.full(int(m.sum()), u, np.int64)); ec.append(comp[m].astype(np.int64)); ea.append(sg[m, a]); eb.append(sg[m, b])
    if eu:
        eu, ec, ea, eb = map(np.concatenate, (eu, ec, ea, eb))
        node = np.asarray(node_off, np.int64)[eu] + ec
        lo_, hi_ = np.minimum(ea, eb), np.maximum(ea, eb)
        eid = lo_ * max(nsv, 1) + hi_
        o = np.argsort(eid, kind="stable")
        eid, node = eid[o], node[o]
        same = eid[1:] == eid[:-1]
        i0, i1 = node[:-1][same], node[1:][same]
    else:
        i0 = i1 = np.zeros(0, np.int64)
    g = coo_matrix((np.ones(len(i0), np.int8), (i0, i1)), shape=(n_nodes, n_nodes))
    ncc, lab = connected_components(g, directed=False)
    comp_tris = np.bincount(lab, weights=node_sizes, minlength=ncc)
    keep_node = comp_tris[lab] >= min_triangles
    stats = {"units": nu, "seam_vertices": int(nsv), "seam_tolerance_m": tol, "components_global": int(ncc),
             "components_dropped": int((comp_tris < min_triangles).sum()),
             "triangles_dropped": int(node_sizes[~keep_node].sum()) if n_nodes else 0}
    # ---- pass 2a: kept triangles, vertex numbering (a seam vertex is written by the first unit that has it), seam normals
    seam_n = np.zeros((nsv, 3)); seam_gid = np.full(nsv, -1, np.int64)
    counter = 0; nfaces = 0
    maps = []
    for u, f in enumerate(files):
        V, C, T, comp, seam = _load(f)
        kt = keep_node[node_off[u] + comp]
        Tk = T[kt]
        if len(Tk) == 0:
            maps.append(None); continue
        loc = np.full(len(V), -1, np.int64)
        if seam_cnt[u]:
            loc[np.nonzero(seam)[0]] = grp[soff[u]:soff[u + 1]]
        used = np.unique(Tk)
        sg = loc[used]
        issm = sg >= 0
        tn = _tri_normals(V, Tk)
        if issm.any():
            for k in range(3):
                s_ = loc[Tk[:, k]]; ok = s_ >= 0
                np.add.at(seam_n, s_[ok], tn[ok])
        write = np.ones(len(used), bool)
        gidx = np.empty(len(used), np.int64)
        have = np.zeros(len(used), bool)
        if issm.any():
            have[issm] = seam_gid[sg[issm]] >= 0
            write[have] = False
        gidx[write] = counter + np.arange(int(write.sum()))
        if have.any():
            gidx[have] = seam_gid[sg[have]]
        newsm = issm & write
        if newsm.any():
            seam_gid[sg[newsm]] = gidx[newsm]
        counter += int(write.sum()); nfaces += len(Tk)
        maps.append((used, write, gidx, kt, loc))
    stats["vertices"] = int(counter); stats["triangles"] = int(nfaces)
    w = bt_io.PlyMeshWriter(out_path, counter, nfaces)
    # ---- pass 2b: vertices (canonical seam position, colour, normal)
    for u, f in enumerate(files):
        if maps[u] is None:
            continue
        used, write, gidx, kt, loc = maps[u]
        V, C, T, comp, seam = _load(f)
        Tk = T[kt]
        tn = _tri_normals(V, Tk)
        acc = np.zeros((len(V), 3))
        for k in range(3):
            np.add.at(acc, Tk[:, k], tn)
        sg = loc[used]
        issm = sg >= 0
        if issm.any():
            acc[used[issm]] = seam_n[sg[issm]]
        vi = used[write]
        N = acc[vi]
        nr = np.linalg.norm(N, axis=1, keepdims=True)
        N = np.where(nr > 0, N / np.maximum(nr, 1e-300), np.array([0.0, 0.0, 1.0]))
        Vw = V[vi].copy()
        sw = loc[vi]
        sm = sw >= 0
        if sm.any():
            Vw[sm] = tab_xyz[sw[sm]]
        w.write_vertices(Vw, N, C[vi])
    # ---- pass 2c: faces
    for u, f in enumerate(files):
        if maps[u] is None:
            continue
        used, write, gidx, kt, loc = maps[u]
        V, C, T, comp, seam = _load(f)
        l2g = np.full(len(V), -1, np.int64); l2g[used] = gidx
        w.write_faces(l2g[T[kt]])
    w.close()
    return stats
