"""P1.5 B — mesh diagnostics: holes, floaters/spikes, breakage, coverage (geometry only; texture checks live in
``meshq_photo``).  Every function takes the plain arrays of ``meshq_topo`` and returns JSON-serialisable dicts.

Terminology / thresholds (all overridable through ``params``; defaults in ``DEFAULTS``):

* hole = connected boundary-edge component ("loop").  ``small``  perimeter <= ``hole_small_perimeter`` (10 cm) -> fillable;
  ``medium`` <= ``hole_medium_perimeter`` (50 cm); ``large`` = everything else -> border of a genuinely unobserved region
  (floor / ceiling / occlusion shadow / scan boundary), never filled.
* floater component = connected component of the surface graph with area < ``floater_area`` (0.02 m^2) AND bbox extent <
  ``floater_extent`` (0.25 m).
* spike vertex = non-boundary vertex whose distance to the mean of its 1-ring along its normal exceeds
  ``spike_voxel_factor`` x the local median edge length AND is one-sided (>= ``spike_one_sided`` of its neighbours on the same side of its normal plane: a peak or a pit).
* degenerate triangle: area < ``degenerate_area`` or radius ratio < ``sliver_q``.
"""
from __future__ import annotations

import numpy as np

from . import meshq_topo as T

DEFAULTS = {
    "hole_small_perimeter": 0.10, "hole_medium_perimeter": 0.50, "hole_planarity_max": 0.12,
    "floater_area": 0.02, "floater_extent": 0.25,
    "spike_voxel_factor": 1.5, "spike_one_sided": 0.9,
    "degenerate_area": 1e-9, "sliver_q": 0.01, "weld_fraction": 0.05,
    "selfint_boxes": 8, "selfint_box_m": 0.6,
}


def _p(params):
    d = dict(DEFAULTS); d.update(params or {}); return d


def _q(x, qs=(1, 5, 25, 50, 75, 95, 99, 99.9)):
    x = np.asarray(x, float)
    return {f"p{q:g}": float(np.percentile(x, q)) for q in qs} if len(x) else {}


# ------------------------------------------------------------------------------------------------ holes
def classify_loops(loops, V, params=None):
    """Annotate loops with a class ('small'|'medium'|'large') and, for large ones, a heuristic kind."""
    p = _p(params)
    zlo, zhi = np.percentile(V[:, 2], [1, 99])
    out = []
    for i, l in enumerate(loops):
        cls = "small" if l.perimeter <= p["hole_small_perimeter"] else ("medium" if l.perimeter <= p["hole_medium_perimeter"] else "large")
        kind = ""
        if cls == "large":
            if abs(l.normal[2]) > 0.8 and l.simple and l.centroid[2] < zlo + 0.4:
                kind = "floor-gap"
            elif abs(l.normal[2]) > 0.8 and l.simple and l.centroid[2] > zhi - 0.4:
                kind = "ceiling-gap"
            elif l.perimeter > 5.0:
                kind = "scan-border"
            else:
                kind = "occlusion-or-wall-gap"
        fillable = cls == "small" and l.simple and l.planarity <= p["hole_planarity_max"] and len(l.verts) >= 3
        out.append({"id": i, "class": cls, "kind": kind, "fillable": bool(fillable), "simple": l.simple,
                    "n_vertices": int(len(l.verts)), "perimeter_m": l.perimeter, "area_est_m2": l.area if l.simple else None,
                    "extent_m": l.extent, "planarity": l.planarity, "centroid": l.centroid.tolist()})
    return out


def holes_report(V, F, ei=None, loops=None, params=None):
    p = _p(params)
    if loops is None:
        loops, ei = T.boundary_loops(V, F, ei)
    info = classify_loops(loops, V, p)
    per = np.array([i["perimeter_m"] for i in info]) if info else np.zeros(0)
    bins = [0, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 1e9]
    hist = np.histogram(per, bins)[0].tolist() if len(per) else [0] * (len(bins) - 1)
    by = {}
    for c in ("small", "medium", "large"):
        s = [i for i in info if i["class"] == c]
        by[c] = {"count": len(s), "total_perimeter_m": float(sum(i["perimeter_m"] for i in s)),
                 "area_est_m2_sum": float(sum(i["area_est_m2"] or 0 for i in s)),
                 "fillable": int(sum(i["fillable"] for i in s))}
    kinds = {}
    for i in info:
        if i["kind"]:
            kinds[i["kind"]] = kinds.get(i["kind"], 0) + 1
    big = sorted(info, key=lambda i: -i["perimeter_m"])[:20]
    return {"loops": len(info), "boundary_edges": int(len(ei.boundary_edges)) if ei is not None else None,
            "boundary_edge_fraction": float(len(ei.boundary_edges) / max(len(ei.key_u), 1)) if ei is not None else None,
            "simple_fraction": float(np.mean([i["simple"] for i in info])) if info else 1.0,
            "perimeter_hist_bins_m": bins, "perimeter_hist": hist, "by_class": by, "large_kinds": kinds,
            "largest": big, "_info": info}


def coverage_map(V, traj_xyz=None, cell=0.05, reach=3.0):
    """Top-down coverage: fraction of footprint cells (trajectory dilated by ``reach`` m, intersected with the mesh bbox,
    or the mesh bbox itself without a trajectory) that contain mesh.  -> dict + 'grid' (uint8 occupancy, origin, cell)."""
    import cv2
    lo = V[:, :2].min(0) - cell; hi = V[:, :2].max(0) + cell
    W, H = np.ceil((hi - lo) / cell).astype(int)
    if W * H > 60_000_000:
        cell *= 2; W, H = np.ceil((hi - lo) / cell).astype(int)
    ij = np.floor((V[:, :2] - lo) / cell).astype(np.int64)
    occ = np.zeros((H, W), np.uint8); occ[ij[:, 1], ij[:, 0]] = 1
    fp = np.zeros((H, W), np.uint8)
    if traj_xyz is not None and len(traj_xyz):
        pts = np.floor((traj_xyz[:, :2] - lo) / cell).astype(np.int32)
        cv2.polylines(fp, [pts.reshape(-1, 1, 2)], False, 1, 1)
        r = int(reach / cell)
        fp = cv2.dilate(fp, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))
        occ_d = cv2.dilate(occ, np.ones((3, 3), np.uint8))
        foot = (fp > 0)
    else:
        foot = np.ones((H, W), bool)
    # fill pin-holes of the footprint by what the mesh itself spans (closing)
    closed = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    foot = foot & (closed > 0) | (occ > 0)
    cov = float(((occ > 0) & foot).sum() / max(foot.sum(), 1))
    return {"cell_m": cell, "footprint_m2": float(foot.sum() * cell * cell), "covered_m2": float(((occ > 0) & foot).sum() * cell * cell),
            "coverage_fraction": cov, "_occ": occ, "_foot": foot, "_origin": lo}


# ------------------------------------------------------------------------------------------------ floaters / spikes
def component_stats(V, F, params=None):
    p = _p(params)
    nc, vl, fl = T.face_components(F, len(V))
    fn, ar = T.face_normals_area(V, F)
    ca = np.bincount(fl, weights=ar, minlength=nc); ct = np.bincount(fl, minlength=nc)
    ext2 = np.zeros(nc)
    o = np.argsort(vl, kind="stable"); s0 = np.r_[0, np.nonzero(np.diff(vl[o]))[0] + 1]; ids = vl[o][s0]
    for d in range(3):
        col = V[o, d]
        ext2[ids] += (np.maximum.reduceat(col, s0) - np.minimum.reduceat(col, s0)) ** 2
    ext = np.sqrt(ext2)
    floater = (ca < p["floater_area"]) & (ext < p["floater_extent"]) & (ct > 0)     # components without faces = unreferenced vertices
    nc = int((ct > 0).sum()) if False else nc
    return {"n_with_faces": int((ct > 0).sum()), "n": nc, "vertex_label": vl, "face_label": fl, "area": ca, "tris": ct, "extent": ext, "floater": floater, "face_area": ar,
            "face_normal": fn}


def spike_vertices(V, F, ei, fn_area=None, params=None, boundary_mask=None):
    """-> (mask (N,), metrics dict).  See module docstring."""
    p = _p(params)
    A = T.vertex_adjacency(ei)
    deg = np.asarray(A.sum(1)).ravel()
    ok = deg > 0
    M = (A @ V) / np.maximum(deg, 1)[:, None]
    N = T.vertex_normals(V, F, fn_area)
    d = np.abs(np.einsum("ij,ij->i", M - V, N))
    Nn = A @ N
    Nn /= np.maximum(np.linalg.norm(Nn, axis=1), 1e-12)[:, None]
    dev = np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", N, Nn), -1, 1)))
    el = np.linalg.norm(V[ei.lo] - V[ei.hi], axis=1)
    voxel = float(np.median(el))
    if boundary_mask is None:
        boundary_mask = np.zeros(len(V), bool)
        be = ei.boundary_edges
        boundary_mask[ei.lo[be]] = True; boundary_mask[ei.hi[be]] = True
    thr = p["spike_voxel_factor"] * voxel
    # one-sidedness: fraction of neighbours on the positive side of the vertex normal (spike/pit: ~0 or ~1)
    dv = V[ei.hi] - V[ei.lo]
    s_lo = np.einsum("ij,ij->i", N[ei.lo], dv) > 0           # neighbour 'hi' above 'lo'
    s_hi = np.einsum("ij,ij->i", N[ei.hi], -dv) > 0
    pos = np.bincount(ei.lo, weights=s_lo, minlength=len(V)) + np.bincount(ei.hi, weights=s_hi, minlength=len(V))
    frac_pos = pos / np.maximum(deg, 1)
    one_sided = (frac_pos <= 1 - p["spike_one_sided"]) | (frac_pos >= p["spike_one_sided"])
    mask = ok & ~boundary_mask & (d > thr) & one_sided
    return mask, {"voxel_est_m": voxel, "dist_to_ring_plane_mm": _q(d[ok & ~boundary_mask] * 1000, (50, 90, 99, 99.9, 99.99)),
                  "normal_dev_deg": _q(dev[ok & ~boundary_mask], (50, 90, 99, 99.9)), "threshold_m": thr,
                  "one_sided_fraction": float(one_sided[ok & ~boundary_mask].mean()),
                  "max_dist_mm": float(d.max() * 1000)}


# ------------------------------------------------------------------------------------------------ breakage
def breakage_report(V, F, ei=None, loops=None, params=None, cam_xyz=None):
    p = _p(params)
    ei = ei or T.edge_info(F, len(V))
    n_v, n_f, n_e = len(V), len(F), len(ei.key_u)
    rep = {"vertices": n_v, "triangles": n_f, "edges": n_e}
    nm = ei.nonmanifold_edges
    rep["nonmanifold_edges"] = int(len(nm))
    bad_v = np.zeros(n_v, bool); bad_v[ei.lo[nm]] = True; bad_v[ei.hi[nm]] = True
    # pinch (bow-tie) vertices: boundary degree > 2
    be = ei.boundary_edges
    bd = np.bincount(np.r_[ei.lo[be], ei.hi[be]], minlength=n_v)
    pinch = bd > 2
    rep["nonmanifold_vertices"] = int((bad_v | pinch).sum()); rep["pinch_vertices"] = int(pinch.sum())
    rep["orientation_flipped_edges"] = T.orientation_flips(ei)
    rep["orientation_flipped_edge_fraction"] = rep["orientation_flipped_edges"] / max(n_e, 1)
    q = T.triangle_quality(V, F)
    rep["degenerate_zero_area"] = int((q["area"] < p["degenerate_area"]).sum())
    rep["sliver_q_lt"] = {"threshold": p["sliver_q"], "count": int((q["radius_ratio"] < p["sliver_q"]).sum()),
                          "fraction": float((q["radius_ratio"] < p["sliver_q"]).mean())}
    rep["radius_ratio"] = _q(q["radius_ratio"], (0.1, 1, 5, 25, 50)); rep["triangle_area_m2"] = _q(q["area"], (0.1, 1, 50, 99))
    aspect = q["longest"] ** 2 / np.maximum(2 * np.sqrt(3) * q["area"], 1e-30)
    rep["aspect_ratio"] = _q(aspect, (50, 90, 99, 99.9))
    el = np.linalg.norm(V[ei.lo] - V[ei.hi], axis=1)
    rep["edge_length_mm"] = _q(el * 1000, (0.1, 1, 5, 25, 50, 75, 95, 99, 99.9))
    rep["edge_length_hist_mm"] = {"bins": [0, 0.5, 1, 2, 4, 6, 8, 10, 12, 14, 16, 20, 1e9],
                                  "counts": np.histogram(el * 1000, [0, 0.5, 1, 2, 4, 6, 8, 10, 12, 14, 16, 20, 1e9])[0].tolist()}
    rep["edges_shorter_than_weld_tol"] = int((el < p["weld_fraction"] * float(np.median(el))).sum())
    rk = np.round(V / 1e-6).astype(np.int64)
    rep["duplicate_vertices"] = int(n_v - len(np.unique(rk, axis=0))) if n_v < 4_000_000 else int(n_v - len(np.unique(rk[:, 0] * 73856093 ^ rk[:, 1] * 19349663 ^ rk[:, 2] * 83492791)))
    rep["unreferenced_vertices"] = int(n_v - len(np.unique(F)))
    # topology
    nc, vl, fl = T.face_components(F, n_v)
    rep["components"] = int(nc)
    chi_v = np.bincount(vl, minlength=nc); chi_f = np.bincount(fl, minlength=nc)
    ec = np.bincount(vl[ei.lo], minlength=nc)
    chi = chi_v - ec + chi_f
    if loops is None:
        loops, _ = T.boundary_loops(V, F, ei)
    lc = np.zeros(nc, int)
    for l in loops:
        lc[vl[l.verts[0]]] += 1
    big = np.argsort(-chi_f)[:5]
    rep["topology_top_components"] = [{"component": int(c), "triangles": int(chi_f[c]), "euler": int(chi[c]), "boundary_loops": int(lc[c]),
                                       "genus_est": float((2 - chi[c] - lc[c]) / 2)} for c in big]
    rep["genus_note"] = "genus_est = (2 - chi - boundary_loops)/2 ; open scan meshes (many loops, non-simple borders) make it indicative only"
    # winding vs viewpoint: does the face normal point towards the nearest camera?
    if cam_xyz is not None and len(cam_xyz):
        from scipy.spatial import cKDTree
        fn, ar = T.face_normals_area(V, F)
        rng = np.random.default_rng(0)
        s = rng.choice(n_f, min(n_f, 200000), replace=False)
        cen = V[F[s]].mean(1)
        d, i = cKDTree(cam_xyz).query(cen)
        sgn = np.einsum("ij,ij->i", fn[s], cam_xyz[i] - cen)
        rep["normals_facing_nearest_camera_fraction"] = float((sgn > 0).mean())
        rep["normals_facing_note"] = "sample of 200k faces; nearest trajectory point is only a proxy for the observing camera (back faces of thin walls / occlusion legitimately face away)"
    return rep


def self_intersection_sample(V, F, params=None, seed=0):
    """Count self-intersecting triangles inside a few random boxes (box edge ``selfint_box_m``) with open3d; a SAMPLE, not a
    proof (cross-box and cross-scale intersections are not seen)."""
    import open3d as o3d
    p = _p(params)
    rng = np.random.default_rng(seed)
    cen = V[F].mean(1) if len(F) < 3_000_000 else V[F[:, 0]]
    tot = 0; boxes = []
    for b in range(p["selfint_boxes"]):
        c = cen[rng.integers(len(cen))]
        m = np.all(np.abs(cen - c) < p["selfint_box_m"] / 2, axis=1)
        if m.sum() < 100:
            continue
        v, f, _, _ = T.compact(V, F, None, m)
        mesh = T.to_o3d(v, f)
        try:
            n = len(mesh.get_self_intersecting_triangles())
        except Exception as e:  # pragma: no cover
            n = -1
        boxes.append({"triangles": int(len(f)), "self_intersecting": int(n)})
        tot += max(n, 0)
    tri = sum(b["triangles"] for b in boxes)
    return {"boxes": boxes, "triangles_sampled": int(tri), "self_intersecting": int(tot), "fraction": tot / max(tri, 1),
            "note": "sampled boxes only; open3d self-intersection test counts touching/neighbouring triangle pairs conservatively"}


# ------------------------------------------------------------------------------------------------ map.ply floaters
def map_floaters(map_ply, params=None, radius=0.03, min_neighbors=4, stat_k=20, stat_std=3.0, max_points=3_000_000, seed=0):
    """Outliers of the fused point cloud: radius outliers (< ``min_neighbors`` within ``radius``) and statistical outliers
    (mean kNN distance > mean + ``stat_std`` sigma).  -> dict (+ '_points', '_radius_mask' for plotting, optional)."""
    import open3d as o3d
    pc = o3d.io.read_point_cloud(str(map_ply))
    n = len(pc.points)
    if n > max_points:
        idx = np.random.default_rng(seed).choice(n, max_points, replace=False)
        pc = pc.select_by_index(idx.tolist())
    _, ind_r = pc.remove_radius_outlier(nb_points=min_neighbors, radius=radius)
    keep = np.zeros(len(pc.points), bool); keep[ind_r] = True
    _, ind_s = pc.remove_statistical_outlier(nb_neighbors=stat_k, std_ratio=stat_std)
    keep_s = np.zeros(len(pc.points), bool); keep_s[ind_s] = True
    # isolated clusters: DBSCAN-lite via voxel connectivity is expensive; use cluster_dbscan on the radius outliers only
    out = np.asarray(pc.points)[~keep]
    cl = {}
    if 10 < len(out) < 400000:
        lab = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(out)).cluster_dbscan(eps=0.05, min_points=1))
        sz = np.bincount(lab[lab >= 0]) if (lab >= 0).any() else np.zeros(0)
        cl = {"outlier_clusters": int(len(sz)), "largest_cluster_points": int(sz.max()) if len(sz) else 0}
    return {"points_checked": int(len(pc.points)), "radius": radius, "min_neighbors": min_neighbors,
            "radius_outliers": int((~keep).sum()), "radius_outlier_fraction": float((~keep).mean()),
            "stat_outliers": int((~keep_s).sum()), "stat_outlier_fraction": float((~keep_s).mean()), **cl,
            "_points": np.asarray(pc.points), "_radius_mask": ~keep}


def map_freespace_violations(P, ex, traj_csv, n_frames=40, n_points=300000, tol_abs=0.05, tol_rel=0.05, seed=0):
    """Free-space check of map points against the RAW depth images: a point that is clearly IN FRONT of the depth measured
    along its ray in a frame that sees it (z_pt < z_depth - tol) violates free space for that frame.  Per point: number of
    frames that see it (``seen``) and that contradict it (``viol``).  Self-consistency with the raw depth, not accuracy.
    -> dict with fractions: points contradicted by >= 3 views and never supported ('floaters')."""
    from ..p14 import depthq as dq
    rng = np.random.default_rng(seed)
    P = np.asarray(P)
    sel = rng.choice(len(P), min(n_points, len(P)), replace=False)
    Q0 = P[sel]
    seq = dq.DepthSeq(ex, traj_csv)
    K = seq.K; H, W = seq.cam.height, seq.cam.width
    seen = np.zeros(len(Q0), np.int32); viol = np.zeros(len(Q0), np.int32); supp = np.zeros(len(Q0), np.int32)
    for i in np.linspace(0, len(seq) - 1, min(n_frames, len(seq))).astype(int):
        z = seq.depth(i)
        Tcw = np.linalg.inv(seq.T_wd[i])
        Q = Q0 @ Tcw[:3, :3].T + Tcw[:3, 3]
        zq = Q[:, 2]
        ok = (zq > 0.3) & (zq < 3.0)
        u = np.zeros(len(Q), int); v = np.zeros(len(Q), int)
        u[ok] = np.round(Q[ok, 0] / zq[ok] * K[0, 0] + K[0, 2]).astype(int)
        v[ok] = np.round(Q[ok, 1] / zq[ok] * K[1, 1] + K[1, 2]).astype(int)
        ok &= (u >= 2) & (u < W - 2) & (v >= 2) & (v < H - 2)
        zd = np.zeros(len(Q), np.float32)
        zd[ok] = z[v[ok], u[ok]]
        ok &= zd > 0
        seen += ok
        tol = tol_abs + tol_rel * zq
        viol += ok & (zq < zd - tol)
        supp += ok & (np.abs(zq - zd) <= tol)
    flo = (viol >= 3) & (supp == 0)
    return {"points_sampled": int(len(Q0)), "frames": int(min(n_frames, len(seq))), "tol": [tol_abs, tol_rel],
            "points_seen_ge1": float((seen > 0).mean()), "violated_ge1_fraction": float((viol > 0).mean()),
            "floaters_viol_ge3_unsupported": int(flo.sum()), "floater_fraction": float(flo.mean()),
            "mean_viol_over_seen": float(viol.sum() / max(seen.sum(), 1)),
            "_mask": flo, "_sel": sel}
