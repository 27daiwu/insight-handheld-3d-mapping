"""P1.5 B — mesh topology primitives (pure numpy/scipy, CPU, vectorised; sized for 12 M triangles).

A mesh is held as plain arrays: ``V`` (N,3) float64, ``F`` (M,3) int32/int64, optional ``C`` (N,3) float32 in 0..1.
Half-edge ``h = 3*f + k`` runs ``F[f,k] -> F[f,(k+1)%3]``.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import open3d as o3d
from scipy import sparse
from scipy.sparse.csgraph import connected_components


# ------------------------------------------------------------------------------------------------ io
def load_mesh(path, colors: bool = True):
    """-> (V float64 (N,3), F int64 (M,3), C float32 (N,3) | None).  Normals are not loaded (recomputed when needed)."""
    m = o3d.io.read_triangle_mesh(str(path))
    V = np.asarray(m.vertices).astype(np.float64, copy=True)
    F = np.asarray(m.triangles).astype(np.int64, copy=True)
    C = np.asarray(m.vertex_colors).astype(np.float32, copy=True) if (colors and m.has_vertex_colors()) else None
    del m
    return V, F, C


def to_o3d(V, F, C=None, normals=False):
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.ascontiguousarray(V, np.float64)),
                                  o3d.utility.Vector3iVector(np.ascontiguousarray(F, np.int32)))
    if C is not None:
        m.vertex_colors = o3d.utility.Vector3dVector(np.clip(np.asarray(C, np.float64), 0, 1))
    if normals:
        m.compute_vertex_normals()
    return m


def save_mesh(path, V, F, C=None, normals=True):
    m = to_o3d(V, F, C, normals)
    ok = o3d.io.write_triangle_mesh(str(path), m, write_ascii=False, compressed=False)
    if not ok:
        raise IOError(f"cannot write {path}")


# ------------------------------------------------------------------------------------------------ geometry
def face_normals_area(V, F):
    """-> (unit normals (M,3), area (M,)); degenerate faces get a zero normal."""
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    n = np.cross(b - a, c - a)
    L = np.linalg.norm(n, axis=1)
    area = 0.5 * L
    nn = np.divide(n, L[:, None], out=np.zeros_like(n), where=L[:, None] > 1e-30)
    return nn, area


def triangle_quality(V, F):
    """-> dict(area, radius_ratio, longest, shortest).  radius_ratio q = 4*sqrt(3)*A / sum(l_i^2) in (0,1], 1 = equilateral.
    Slivers (q -> 0) have a tiny angle or a near-zero edge; the aspect ratio is longest^2/(2*sqrt(3)*A) >= 1."""
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    e0, e1, e2 = b - a, c - b, a - c
    l0, l1, l2 = (np.einsum("ij,ij->i", e, e) for e in (e0, e1, e2))
    area = 0.5 * np.linalg.norm(np.cross(e0, -e2), axis=1)
    q = 4 * np.sqrt(3.0) * area / np.maximum(l0 + l1 + l2, 1e-30)
    lmax = np.sqrt(np.maximum(np.maximum(l0, l1), l2)); lmin = np.sqrt(np.minimum(np.minimum(l0, l1), l2))
    return {"area": area, "radius_ratio": q, "longest": lmax, "shortest": lmin}


def vertex_normals(V, F, fn_area=None):
    """Area-weighted vertex normals (unit)."""
    if fn_area is None:
        fn_area = face_normals_area(V, F)
    fn, ar = fn_area
    w = fn * ar[:, None]
    N = np.zeros_like(V)
    for d in range(3):
        for k in range(3):
            N[:, d] += np.bincount(F[:, k], weights=w[:, d], minlength=len(V))
    L = np.linalg.norm(N, axis=1)
    return np.divide(N, L[:, None], out=np.zeros_like(N), where=L[:, None] > 1e-30)


# ------------------------------------------------------------------------------------------------ edges
@dataclass
class EdgeInfo:
    n_vertices: int
    n_faces: int
    key_u: np.ndarray         # unique undirected edge keys (lo*n+hi), sorted
    count: np.ndarray         # faces per unique edge
    lo: np.ndarray            # endpoints of unique edges
    hi: np.ndarray
    he_a: np.ndarray          # half-edge tails (3M) in half-edge order
    he_b: np.ndarray
    he_edge: np.ndarray       # unique-edge index of each half-edge

    @property
    def boundary_edges(self):        # indices into unique edges
        return np.nonzero(self.count == 1)[0]

    @property
    def nonmanifold_edges(self):
        return np.nonzero(self.count > 2)[0]


def edge_info(F, n_vertices: int) -> EdgeInfo:
    F = np.asarray(F, np.int64)
    a = F.ravel(); b = F[:, [1, 2, 0]].ravel()
    lo = np.minimum(a, b); hi = np.maximum(a, b)
    key = lo * n_vertices + hi
    ku, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    return EdgeInfo(n_vertices, len(F), ku, cnt, ku // n_vertices, ku % n_vertices, a, b, inv)


def orientation_flips(ei: EdgeInfo) -> int:
    """# of manifold edges (2 faces) whose two half-edges run in the SAME direction (inconsistent winding)."""
    two = np.nonzero(ei.count == 2)[0]
    if not len(two):
        return 0
    h = np.argsort(ei.he_edge, kind="stable")           # half-edges sorted by edge: pairs are adjacent for count==2 edges
    e_sorted = ei.he_edge[h]
    first = np.searchsorted(e_sorted, two)
    h0, h1 = h[first], h[first + 1]
    return int(np.sum(ei.he_a[h0] == ei.he_a[h1]))


def vertex_adjacency(ei: EdgeInfo):
    """Symmetric CSR adjacency (unweighted) over unique edges."""
    n = ei.n_vertices
    r = np.r_[ei.lo, ei.hi]; c = np.r_[ei.hi, ei.lo]
    return sparse.csr_matrix((np.ones(len(r), np.float32), (r, c)), shape=(n, n))


def face_components(F, n_vertices: int):
    """Connected components of the vertex graph; -> (n_comp, vertex_label (N,), face_label (M,))."""
    n = n_vertices
    A = sparse.coo_matrix((np.ones(len(F) * 2, np.int8), (np.r_[F[:, 0], F[:, 1]], np.r_[F[:, 1], F[:, 2]])), shape=(n, n))
    nc, lab = connected_components(A, directed=False)
    return nc, lab, lab[F[:, 0]]


# ------------------------------------------------------------------------------------------------ boundary loops
@dataclass
class Loop:
    verts: np.ndarray        # ordered vertex ids (simple loops) or the vertex set (non-simple)
    simple: bool
    perimeter: float
    area: float              # |Newell vector area| (m^2): planar-polygon estimate, meaningless for huge non-planar borders
    normal: np.ndarray       # Newell normal (unit)
    centroid: np.ndarray
    extent: float            # bbox diagonal
    planarity: float         # rms distance of loop vertices to their best plane / perimeter (0 = planar)


def boundary_loops(V, F, ei: EdgeInfo | None = None, max_loops: int | None = None):
    """Connected boundary components as ``Loop`` objects (simple ones ordered along the boundary, consistently with the
    winding of the adjacent faces).  Component = connected set of boundary edges; a component is 'simple' if each of its
    vertices has exactly one outgoing and one incoming boundary half-edge (a clean polygon)."""
    ei = ei or edge_info(F, len(V))
    be = ei.boundary_edges
    if not len(be):
        return [], ei
    # one half-edge per boundary edge
    h = np.argsort(ei.he_edge, kind="stable")
    es = ei.he_edge[h]
    first = np.searchsorted(es, be)
    hb = h[first]
    a, b = ei.he_a[hb], ei.he_b[hb]
    n = len(V)
    A = sparse.coo_matrix((np.ones(len(a), np.int8), (a, b)), shape=(n, n))
    nc, lab = connected_components(A, directed=False)
    vl = lab[a]
    outdeg = np.bincount(a, minlength=n); indeg = np.bincount(b, minlength=n)
    bad_v = (outdeg > 1) | (indeg > 1)
    comp_bad = np.zeros(nc, bool); comp_bad[vl[bad_v[a] | bad_v[b]]] = True
    order = np.argsort(vl, kind="stable")
    vls = vl[order]; ids = np.unique(vls); st = np.searchsorted(vls, ids); en = np.r_[st[1:], len(vls)]
    nxt = np.full(n, -1, np.int64); nxt[a] = b
    out = []
    for cid, s, e in zip(ids, st, en):
        sel = order[s:e]
        aa, bb = a[sel], b[sel]
        per = float(np.linalg.norm(V[aa] - V[bb], axis=1).sum())
        if not comp_bad[cid]:
            seq = [int(aa[0])]; cur = int(nxt[aa[0]]); cnt = 0
            while cur != seq[0] and cnt <= len(aa):
                seq.append(cur); cur = int(nxt[cur]); cnt += 1
            verts = np.asarray(seq, np.int64)
            simple = len(verts) == len(aa)
        else:
            verts = np.unique(np.r_[aa, bb]); simple = False
        P = V[verts]
        if simple:
            Q = np.roll(P, -1, axis=0)
            nv = 0.5 * np.cross(P, Q).sum(0)
        else:
            nv = np.zeros(3)
        area = float(np.linalg.norm(nv))
        nrm = nv / area if area > 0 else np.array([0, 0, 1.0])
        cen = P.mean(0)
        if len(P) >= 3:
            sv = np.linalg.svd(P - cen, compute_uv=False)
            plan = float(sv[-1] / np.sqrt(len(P)) / max(per, 1e-9))
        else:
            plan = 0.0
        out.append(Loop(verts, simple, per, area, nrm, cen, float(np.linalg.norm(P.max(0) - P.min(0))), plan))
        if max_loops and len(out) >= max_loops:
            break
    return out, ei


# ------------------------------------------------------------------------------------------------ editing
def compact(V, F, C=None, keep_faces=None):
    """Drop unreferenced vertices (and, with keep_faces, faces).  -> V, F, C, old_vertex_ids"""
    if keep_faces is not None:
        F = F[keep_faces]
    used = np.zeros(len(V), bool); used[F.ravel()] = True
    new = np.cumsum(used) - 1
    Fn = new[F]
    return V[used], Fn, (C[used] if C is not None else None), np.nonzero(used)[0]


def weld_short_edges(V, F, tol: float):
    """Merge vertices joined by an edge shorter than ``tol`` (connected groups -> centroid), then drop collapsed faces.
    Removes sliver/degenerate triangles without opening holes.  -> V2, F2, vertex_map (old->new), n_merged_vertices"""
    ei = edge_info(F, len(V))
    L = np.linalg.norm(V[ei.lo] - V[ei.hi], axis=1)
    s = L < tol
    if not s.any():
        return V, F, np.arange(len(V)), 0
    n = len(V)
    G = sparse.coo_matrix((np.ones(s.sum(), np.int8), (ei.lo[s], ei.hi[s])), shape=(n, n))
    nc, lab = connected_components(G, directed=False)
    cnt = np.bincount(lab, minlength=nc)
    V2 = np.stack([np.bincount(lab, weights=V[:, d], minlength=nc) for d in range(3)], 1) / cnt[:, None]
    F2 = lab[F]
    ok = (F2[:, 0] != F2[:, 1]) & (F2[:, 1] != F2[:, 2]) & (F2[:, 2] != F2[:, 0])
    return V2, F2[ok], lab, int(n - nc)
