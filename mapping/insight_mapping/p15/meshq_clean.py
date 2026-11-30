"""P1.5 B — non-destructive mesh clean-up (the original mesh.ply is never touched) and its verification.

Operations (in this order; each reports what it removed / added; all are individually switchable in ``params``):

 1. ``dedup``      drop exact duplicate triangles and unreferenced vertices
 2. ``weld``       merge vertices that are connected by an edge shorter than ``weld_fraction`` x voxel (0.05 x ~1 cm = 0.5 mm);
                   removes zero-area / sliver triangles WITHOUT opening holes (max vertex displacement is reported)
 3. ``degenerate`` drop faces with area < ``degenerate_area`` (and, only if ``remove_slivers``, radius ratio < ``sliver_q``)
 4. ``nonmanifold``drop faces incident to edges shared by > 2 faces
 5. ``floaters``   drop connected components with area < ``floater_area`` AND bbox extent < ``floater_extent`` (never more than
                   ``max_remove_fraction`` of the area)
 6. ``spikes``     drop faces around spike vertices (distance to the 1-ring plane > k x voxel AND normal deviation > deg)
 7. ``fill_holes`` fill ONLY simple, near-planar boundary loops with perimeter <= ``hole_small_perimeter`` (10 cm): centroid fan
                   if star-shaped, else ear clipping; new vertex colours = mean of the boundary colours.  Large holes stay open.
 8. ``smooth``     OFF by default.  Taubin (lambda/mu) on interior vertices, ``smooth_iters`` iterations.
 9. ``bleed``      OFF by default.  Diffuse colour into vertices flagged uncoloured (black or exact mid-grey) from neighbours.

``verify`` compares clean and original: exact point-to-surface distances (open3d ``RaycastingScene``) both ways on the
retained surface (fill faces excluded from clean->orig, removed faces excluded from orig->clean), curvature / thickness
metrics of ``p14.geomq`` on the vertices, triangle/area counts.  ``cleanup`` keeps the unmodified mesh as 'clean' if any
check fails.
"""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from . import meshq_topo as T
from . import meshq_diag as D

CLEAN_DEFAULTS = {
    "dedup": True, "weld": True, "degenerate": True, "remove_slivers": False, "nonmanifold": True, "floaters": True,
    "spikes": True, "fill_holes": True, "smooth_iters": 0, "bleed_iters": 0,
    "hole_max_vertices": 64, "hole_dp_max_vertices": 32, "max_remove_fraction": 0.02,
    "verify": True, "verify_thickness": True, "verify_samples": 400_000, "verify_voxel_factor": 0.5,
    "verify_curv_tol": 0.05, "verify_thick_tol": 0.05, "verify_area_tol": 0.03, "verify_max_subsample": 2_000_000,
}


def _params(params):
    d = dict(D.DEFAULTS); d.update(CLEAN_DEFAULTS); d.update(params or {}); return d


# ------------------------------------------------------------------------------------------------ hole filling
def _ear_clip(P2, ccw_sign=1.0):
    """Ear clipping of a simple polygon given in 2-D (n,2); returns list of (i,j,k) index triples (CCW if ccw_sign>0)."""
    n = len(P2)
    idx = list(range(n))
    tris = []
    area2 = 0.5 * np.sum(P2[:, 0] * np.roll(P2[:, 1], -1) - np.roll(P2[:, 0], -1) * P2[:, 1])
    s = ccw_sign * (1.0 if area2 >= 0 else -1.0)
    guard = 0
    while len(idx) > 3 and guard < 10 * n:
        guard += 1
        m = len(idx); found = False
        for a in range(m):
            i, j, k = idx[a - 1], idx[a], idx[(a + 1) % m]
            cr = s * ((P2[j, 0] - P2[i, 0]) * (P2[k, 1] - P2[i, 1]) - (P2[j, 1] - P2[i, 1]) * (P2[k, 0] - P2[i, 0]))
            if cr <= 1e-14:
                continue
            inside = False
            for q in idx:
                if q in (i, j, k):
                    continue
                d1 = s * ((P2[j, 0] - P2[i, 0]) * (P2[q, 1] - P2[i, 1]) - (P2[j, 1] - P2[i, 1]) * (P2[q, 0] - P2[i, 0]))
                d2 = s * ((P2[k, 0] - P2[j, 0]) * (P2[q, 1] - P2[j, 1]) - (P2[k, 1] - P2[j, 1]) * (P2[q, 0] - P2[j, 0]))
                d3 = s * ((P2[i, 0] - P2[k, 0]) * (P2[q, 1] - P2[k, 1]) - (P2[i, 1] - P2[k, 1]) * (P2[q, 0] - P2[k, 0]))
                if d1 >= 0 and d2 >= 0 and d3 >= 0:
                    inside = True; break
            if inside:
                continue
            tris.append((i, j, k)); idx.pop(a); found = True
            break
        if not found:
            return None
    if len(idx) == 3:
        i, j, k = idx
        cr = s * ((P2[j, 0] - P2[i, 0]) * (P2[k, 1] - P2[i, 1]) - (P2[j, 1] - P2[i, 1]) * (P2[k, 0] - P2[i, 0]))
        if cr <= 0:
            return None
        tris.append((i, j, k))
    return tris


def _min_area_triangulation(P):
    """Minimum total-area triangulation of a (possibly non-planar) polygon by DP, O(n^3), n <= ~32.  -> list of (i,k,j), i<k<j."""
    n = len(P)
    cost = np.zeros((n, n)); split = np.zeros((n, n), np.int64)
    for span in range(2, n):
        for i in range(n - span):
            j = i + span
            ks = np.arange(i + 1, j)
            a = 0.5 * np.linalg.norm(np.cross(P[ks] - P[i], P[j] - P[i]), axis=1)
            c = cost[i, ks] + cost[ks, j] + a
            b = int(np.argmin(c)); cost[i, j] = c[b]; split[i, j] = ks[b]
    out = []; st = [(0, n - 1)]
    while st:
        i, j = st.pop()
        if j - i < 2:
            continue
        k = int(split[i, j]); out.append((i, k, j)); st += [(i, k), (k, j)]
    return out


def fill_small_holes(V, F, C, loops, params):
    """-> V, F, C, fill_face_mask (bool per face of the returned F), info"""
    p = _params(params)
    newV, newC, newF = [], [], []
    nV = len(V)
    info = {"filled": 0, "skipped_nonplanar_or_nonsimple": 0, "skipped_failed_triangulation": 0, "triangles_added": 0,
            "vertices_added": 0, "fan": 0, "ear": 0, "perimeter_filled_total_m": 0.0, "area_filled_est_m2": 0.0}
    cinfo = D.classify_loops(loops, V, p)
    for l, ci in zip(loops, cinfo):
        if not ci["fillable"] or len(l.verts) > p["hole_max_vertices"]:
            if ci["class"] == "small":
                info["skipped_nonplanar_or_nonsimple"] += 1
            continue
        vs = l.verts
        n = len(vs)
        P = V[vs]
        nv = l.normal
        if n == 3:
            newF.append(np.array([[vs[2], vs[1], vs[0]]])); info["filled"] += 1; info["triangles_added"] += 1
            info["perimeter_filled_total_m"] += l.perimeter; info["area_filled_est_m2"] += l.area; info["fan"] += 1
            continue
        cen = P.mean(0)
        # fan triangles (vs[k+1], vs[k], c): normal must oppose the loop's Newell normal for every k
        a = P - cen; b = np.roll(P, -1, axis=0) - cen
        fan_n = np.cross(b, a)                     # triangle (k+1, k, c) ~ (b - c, a - c) ... orientation (v[k+1], v[k], c)
        fan_n = np.cross(np.roll(P, -1, axis=0) - cen, P - cen)
        ok_fan = np.all(fan_n @ nv < 0) or np.all(fan_n @ nv > 0)
        if ok_fan:
            cid = nV + sum(len(x) for x in newV)
            newV.append(cen[None]); newC.append((C[vs].mean(0) if C is not None else np.zeros(3))[None])
            f = np.stack([np.roll(vs, -1), vs, np.full(n, cid)], 1)
            # orientation: reversed relative to the boundary half-edges vs[k] -> vs[k+1]
            newF.append(f); info["fan"] += 1; info["vertices_added"] += 1; info["triangles_added"] += n
        else:
            e1 = np.cross(nv, [1, 0, 0] if abs(nv[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(nv, e1)
            P2 = np.stack([(P - cen) @ e1, (P - cen) @ e2], 1)
            tr = _ear_clip(P2, 1.0)
            if tr is None:
                if n > p["hole_dp_max_vertices"]:
                    info["skipped_failed_triangulation"] += 1
                    continue
                # polygon order is the loop order; DP triangles (i,k,j) i<k<j have the polygon's orientation
                tr = _min_area_triangulation(P)
                info["dp"] = info.get("dp", 0) + 1
            # polygon order vs is CCW w.r.t. nv; new faces must run opposite to the boundary half-edges -> reverse each ear
            newF.append(np.array([[vs[k], vs[j], vs[i]] for (i, j, k) in tr])); info["ear"] += 1; info["triangles_added"] += len(tr)
        info["filled"] += 1; info["perimeter_filled_total_m"] += l.perimeter; info["area_filled_est_m2"] += l.area
    if not newF:
        return V, F, C, np.zeros(len(F), bool), info
    Vn = np.concatenate([V] + newV) if newV else V
    Cn = (np.concatenate([C] + newC) if (C is not None and newV) else C)
    Fadd = np.concatenate(newF).astype(F.dtype)
    Fn = np.concatenate([F, Fadd])
    m = np.zeros(len(Fn), bool); m[len(F):] = True
    return Vn, Fn, Cn, m, info


# ------------------------------------------------------------------------------------------------ smoothing / bleeding
def taubin(V, F, iters, lam=0.5, mu=-0.53, ei=None):
    ei = ei or T.edge_info(F, len(V))
    A = T.vertex_adjacency(ei); deg = np.maximum(np.asarray(A.sum(1)).ravel(), 1)
    be = ei.boundary_edges
    fixed = np.zeros(len(V), bool); fixed[ei.lo[be]] = True; fixed[ei.hi[be]] = True
    X = V.copy()
    for _ in range(iters):
        for s in (lam, mu):
            d = (A @ X) / deg[:, None] - X
            d[fixed] = 0
            X = X + s * d
    return X


def bleed_colour(V, F, C, iters, ei=None):
    ei = ei or T.edge_info(F, len(V))
    A = T.vertex_adjacency(ei)
    bad = (C.sum(1) < 1e-6) | np.all(np.abs(C - 0.5) < 1e-3, axis=1)
    C = C.copy(); n0 = int(bad.sum())
    for _ in range(iters):
        if not bad.any():
            break
        good = (~bad).astype(np.float32)
        num = A @ (C * good[:, None]); den = A @ good
        upd = bad & (den > 0)
        C[upd] = num[upd] / den[upd, None]
        bad = bad & ~upd
    return C, n0, int(bad.sum())


# ------------------------------------------------------------------------------------------------ pipeline of operations
def cleanup_arrays(V, F, C, params=None, log=print):
    """-> V2, F2, C2, info, fill_mask (faces added by hole filling), orig_face (index of each returned face in the input F, -1 = new)."""
    p = _params(params)
    t0 = time.time()
    n_f0, n_v0 = len(F), len(V)
    area0 = float(T.face_normals_area(V, F)[1].sum())
    ops = {}
    fid = np.arange(len(F))
    V = V.copy(); F = F.copy(); C = None if C is None else C.copy()
    ei0 = T.edge_info(F, len(V))
    voxel = float(np.median(np.linalg.norm(V[ei0.lo] - V[ei0.hi], axis=1)))
    info = {"voxel_est_m": voxel, "input": {"vertices": n_v0, "triangles": n_f0, "area_m2": area0}}
    removed_area = 0.0

    def drop(mask_keep, name):
        nonlocal F, fid, removed_area
        n = int((~mask_keep).sum())
        a = float(T.face_normals_area(V, F[~mask_keep])[1].sum()) if n else 0.0
        removed_area += a
        F = F[mask_keep]; fid = fid[mask_keep]
        ops[name] = {**ops.get(name, {}), "triangles_removed": n, "area_removed_m2": a}

    # 1 dedup
    if p["dedup"]:
        key = np.sort(F, axis=1)
        _, first = np.unique(key[:, 0] * (len(V) ** 2) + key[:, 1] * len(V) + key[:, 2], return_index=True)
        keep = np.zeros(len(F), bool); keep[first] = True
        drop(keep, "dedup")
    # 2 weld
    if p["weld"]:
        tol = p["weld_fraction"] * voxel
        Vw, Fw, vmap, nm = T.weld_short_edges(V, F, tol)
        if nm:
            ok_faces = np.ones(len(F), bool)
            F2 = vmap[F]
            ok_faces = (F2[:, 0] != F2[:, 1]) & (F2[:, 1] != F2[:, 2]) & (F2[:, 2] != F2[:, 0])
            disp = np.linalg.norm(V - Vw[vmap], axis=1)
            if C is not None:
                nc = int(vmap.max()) + 1
                cnt = np.bincount(vmap, minlength=nc)
                Cw = np.stack([np.bincount(vmap, weights=C[:, d], minlength=nc) for d in range(3)], 1) / cnt[:, None]
                C = Cw.astype(np.float32)
            n_collapsed = int((~ok_faces).sum())
            V = Vw; F = F2[ok_faces]; fid = fid[ok_faces]
            ops["weld"] = {"tolerance_m": tol, "vertices_merged": nm, "triangles_removed": n_collapsed,
                           "max_vertex_displacement_m": float(disp.max()), "p99_vertex_displacement_m": float(np.percentile(disp, 99))}
        else:
            ops["weld"] = {"tolerance_m": tol, "vertices_merged": 0, "triangles_removed": 0}
    # 3 degenerate
    if p["degenerate"]:
        q = T.triangle_quality(V, F)
        bad = q["area"] < p["degenerate_area"]
        if p["remove_slivers"]:
            bad |= q["radius_ratio"] < p["sliver_q"]
        drop(~bad, "degenerate")
    # 4 non-manifold
    if p["nonmanifold"]:
        ei = T.edge_info(F, len(V))
        nm = ei.nonmanifold_edges
        if len(nm):
            badedge = np.zeros(len(ei.key_u), bool); badedge[nm] = True
            badface = badedge[ei.he_edge].reshape(-1, 3).any(1)
            drop(~badface, "nonmanifold")
        else:
            ops["nonmanifold"] = {"triangles_removed": 0, "area_removed_m2": 0.0}
        ops["nonmanifold"]["edges"] = int(len(nm))
    # 5 floaters
    if p["floaters"]:
        cs = D.component_stats(V, F, p)
        fl = cs["floater"].copy()
        a_tot = cs["area"].sum()
        # cap the removed area
        if fl.any() and cs["area"][fl].sum() > p["max_remove_fraction"] * a_tot:
            order = np.argsort(cs["area"]); acc = 0.0
            fl[:] = False
            for c in order:
                if cs["tris"][c] > 0 and cs["area"][c] < p["floater_area"] and cs["extent"][c] < p["floater_extent"] and acc + cs["area"][c] <= p["max_remove_fraction"] * a_tot:
                    fl[c] = True; acc += cs["area"][c]
        drop(~fl[cs["face_label"]], "floaters")
        ops["floaters"]["components_removed"] = int(fl.sum()); ops["floaters"]["components_total_before"] = int(cs["n_with_faces"])
    # 6 spikes
    if p["spikes"]:
        ei = T.edge_info(F, len(V))
        m, met = D.spike_vertices(V, F, ei, None, p)
        if m.any():
            drop(~m[F].any(1), "spikes")
        else:
            ops["spikes"] = {"triangles_removed": 0, "area_removed_m2": 0.0}
        ops["spikes"]["vertices_flagged"] = int(m.sum())
    # compact
    V, F, C, old = T.compact(V, F, C)
    ops["compact"] = {"vertices_dropped": int(n_v0 - len(V)) if not p["weld"] else None}
    fill_mask = np.zeros(len(F), bool)
    # 7 fill
    if p["fill_holes"]:
        ei = T.edge_info(F, len(V))
        loops, _ = T.boundary_loops(V, F, ei)
        n_before = len(loops)
        V, F, C, fill_mask, finfo = fill_small_holes(V, F, C, loops, p)
        fid = np.concatenate([fid, np.full(len(F) - len(fid), -1)])
        finfo["loops_before"] = n_before
        ops["fill_holes"] = finfo
    # 7b non-manifold edges left after filling (fill faces sharing an edge with a surviving non-manifold fan): drop, no refill
    if p["nonmanifold"] and p["fill_holes"]:
        ei = T.edge_info(F, len(V))
        nm = ei.nonmanifold_edges
        if len(nm):
            badedge = np.zeros(len(ei.key_u), bool); badedge[nm] = True
            badface = badedge[ei.he_edge].reshape(-1, 3).any(1)
            F = F[~badface]; fid = fid[~badface]; fill_mask = fill_mask[~badface]
            V, F, C, old = T.compact(V, F, C)
            ops["nonmanifold_after_fill"] = {"edges": int(len(nm)), "triangles_removed": int(badface.sum())}
    # 8 smooth
    if p["smooth_iters"] > 0:
        V = taubin(V, F, int(p["smooth_iters"]))
        ops["smooth"] = {"iters": int(p["smooth_iters"])}
    # 9 bleed
    if p["bleed_iters"] > 0 and C is not None:
        C, n0, n1 = bleed_colour(V, F, C, int(p["bleed_iters"]))
        ops["bleed"] = {"uncoloured_before": n0, "uncoloured_after": n1}
    info["operations"] = ops
    info["output"] = {"vertices": len(V), "triangles": len(F), "area_m2": float(T.face_normals_area(V, F)[1].sum())}
    info["removed_area_m2"] = removed_area; info["removed_area_fraction"] = removed_area / max(area0, 1e-12)
    info["seconds"] = time.time() - t0
    return V, F, C, info, fill_mask, fid


# ------------------------------------------------------------------------------------------------ verification
def _sample_surface(V, F, n, mask=None, seed=0):
    fn, ar = T.face_normals_area(V, F)
    w = ar if mask is None else ar * mask
    if w.sum() <= 0:
        return np.zeros((0, 3), np.float32)
    rng = np.random.default_rng(seed)
    pick = rng.choice(len(F), n, p=w / w.sum())
    r1 = np.sqrt(rng.random(n)); r2 = rng.random(n)
    a, b, c = V[F[pick, 0]], V[F[pick, 1]], V[F[pick, 2]]
    return ((1 - r1)[:, None] * a + (r1 * (1 - r2))[:, None] * b + (r1 * r2)[:, None] * c).astype(np.float32)


def surface_distance(Va, Fa, Vb, Fb, n=400_000, mask_a=None, seed=0):
    """Exact point-to-surface distances from n points sampled on mesh A (restricted to faces where mask_a) to mesh B.
    -> distances (m)."""
    import open3d as o3d, open3d.core as o3c
    sc = o3d.t.geometry.RaycastingScene()
    sc.add_triangles(o3c.Tensor(np.ascontiguousarray(Vb, np.float32)), o3c.Tensor(np.ascontiguousarray(Fb, np.uint32)))
    Q = _sample_surface(Va, Fa, n, mask_a, seed)
    if not len(Q):
        return np.zeros(0)
    out = []
    for s in range(0, len(Q), 200_000):
        out.append(sc.compute_distance(o3c.Tensor(Q[s:s + 200_000])).numpy())
    return np.concatenate(out)


def _stats(d, voxel):
    if not len(d):
        return {}
    return {"n": int(len(d)), "mean_mm": float(d.mean() * 1000), "p50_mm": float(np.median(d) * 1000), "p99_mm": float(np.percentile(d, 99) * 1000),
            "p999_mm": float(np.percentile(d, 99.9) * 1000), "max_mm": float(d.max() * 1000),
            "frac_gt_half_voxel": float((d > 0.5 * voxel).mean())}


def geometry_metrics(V, max_points=2_000_000, thickness=True, seed=0):
    from ..p14 import geomq
    P = V if len(V) <= max_points else V[np.random.default_rng(seed).choice(len(V), max_points, replace=False)]
    out = {"curvature": geomq.curvature_stats(P, 0.03, 60, 30000, seed)}
    if thickness:
        th = geomq.patch_thickness(P, 0.20)
        pl = th.get("planar", {})
        out["thickness_mad_mm_p50"] = (pl.get("mad_mm") or {}).get("p50")
        out["thickness_p90_mm_p50"] = (pl.get("p90_abs_mm") or {}).get("p50")
        out["bimodal_fraction"] = pl.get("bimodal_fraction")
        out["planar_patches"] = pl.get("patches")
    return out


def verify(V0, F0, V1, F1, fill_mask, orig_face, params=None, voxel=None, log=print):
    """Compare a cleaned mesh with the original.  Returns dict with ``checks`` (name -> {value, limit, ok}) and ``ok``."""
    p = _params(params)
    voxel = voxel or float(np.median(np.linalg.norm(V0[T.edge_info(F0, len(V0)).lo[:200000]] - V0[T.edge_info(F0, len(V0)).hi[:200000]], axis=1)))
    n = p["verify_samples"]
    t0 = time.time()
    # clean -> orig on faces that exist in the original (not fill faces)
    d_c2o = surface_distance(V1, F1, V0, F0, n, mask_a=(~fill_mask).astype(float))
    retained = np.zeros(len(F0), bool); retained[orig_face[orig_face >= 0]] = True
    d_o2c = surface_distance(V0, F0, V1, F1, n, mask_a=retained.astype(float))
    rep = {"clean_to_orig": _stats(d_c2o, voxel), "orig_to_clean_retained": _stats(d_o2c, voxel), "voxel_m": voxel}
    rep["chamfer_mm"] = float((d_c2o.mean() + d_o2c.mean()) * 500)
    rep["hausdorff_p99_mm"] = float(max(np.percentile(d_c2o, 99), np.percentile(d_o2c, 99)) * 1000)
    if fill_mask.any():
        # fill faces: distance of their centroids to the retained surface and the normal agreement with it (informational)
        import open3d as o3d, open3d.core as o3c
        Fn = F1[~fill_mask]
        sc = o3d.t.geometry.RaycastingScene()
        sc.add_triangles(o3c.Tensor(np.ascontiguousarray(V1, np.float32)), o3c.Tensor(np.ascontiguousarray(Fn, np.uint32)))
        fnn, _ = T.face_normals_area(V1, Fn); fnf, _ = T.face_normals_area(V1, F1[fill_mask])
        cen = V1[F1[fill_mask]].mean(1).astype(np.float32)
        a = sc.compute_closest_points(o3c.Tensor(cen))
        dd = np.linalg.norm(a["points"].numpy() - cen, axis=1)
        ang = np.degrees(np.arccos(np.clip(np.abs(np.einsum("ij,ij->i", fnf, fnn[a["primitive_ids"].numpy().astype(np.int64)])), 0, 1)))
        rep["fill_faces"] = {"n": int(fill_mask.sum()), "centroid_dist_to_surface_mm": {"p50": float(np.median(dd) * 1000), "p99": float(np.percentile(dd, 99) * 1000), "max": float(dd.max() * 1000)},
                             "normal_dev_deg": {"p50": float(np.median(ang)), "p90": float(np.percentile(ang, 90)), "p99": float(np.percentile(ang, 99))}}
    a0 = float(T.face_normals_area(V0, F0)[1].sum()); a1 = float(T.face_normals_area(V1, F1)[1].sum())
    rep["area_m2"] = {"orig": a0, "clean": a1, "rel_change": (a1 - a0) / a0}
    # curvature / thickness on the RETAINED surface: original vertices of faces that survived vs clean vertices of non-fill faces
    # (removed floaters carry most of the high-curvature tail; fill vertices have no original counterpart)
    v0 = np.unique(F0[retained].ravel()); v1 = np.unique(F1[~fill_mask].ravel())
    g0 = geometry_metrics(V0[v0], p["verify_max_subsample"], p["verify_thickness"]); g1 = geometry_metrics(V1[v1], p["verify_max_subsample"], p["verify_thickness"])
    rep["geometry_note"] = "curvature/thickness compared on the retained surface (removed faces / fill faces excluded)"
    rep["geometry_orig"] = g0; rep["geometry_clean"] = g1
    checks = {}
    lim = p["verify_voxel_factor"] * voxel
    checks["hausdorff_p99_retained_le_0.5voxel"] = {"value_m": rep["hausdorff_p99_mm"] / 1000, "limit_m": lim, "ok": rep["hausdorff_p99_mm"] / 1000 <= lim}
    c0, c1 = g0["curvature"].get("p99"), g1["curvature"].get("p99")
    if c0 and c1:
        r = c1 / c0
        checks["curvature_p99_retention"] = {"value": r, "limit": [1 - p["verify_curv_tol"], 1 + p["verify_curv_tol"] * 2], "ok": (1 - p["verify_curv_tol"]) <= r <= (1 + 2 * p["verify_curv_tol"])}
    if p["verify_thickness"] and g0.get("thickness_mad_mm_p50") and g1.get("thickness_mad_mm_p50"):
        r = g1["thickness_mad_mm_p50"] / g0["thickness_mad_mm_p50"]
        checks["thickness_mad_unchanged"] = {"value": r, "limit": [1 - p["verify_thick_tol"], 1 + p["verify_thick_tol"]], "ok": abs(r - 1) <= p["verify_thick_tol"]}
    checks["area_change"] = {"value": rep["area_m2"]["rel_change"], "limit": p["verify_area_tol"], "ok": abs(rep["area_m2"]["rel_change"]) <= p["verify_area_tol"]}
    rep["checks"] = checks; rep["ok"] = all(c["ok"] for c in checks.values()); rep["seconds"] = time.time() - t0
    return rep
