"""P1.6 B1 — surface noise study and optional detail-preserving smoothing (CPU only).

``analyze``   planar regions (multi-plane RANSAC on area-uniform surface samples) -> local-plane residual at 1/2/5 cm scales,
              height-map spectrum (wavelength bands), thin-structure thickness, residual vs observation range / incidence / view count.
``smooth``    ADDITIONAL file ``mesh_smooth_<variant>.ply`` (same topology & colours as the base, only vertex positions change) + a
              manifest json (base file, sha256, parameters). The base file is never opened for writing.
``evaluate_smoothing``  curvature / edge-rounding / thickness / chamfer / normal-noise before vs after.

CLI:  python -m insight_mapping.p16.surfq analyze <mesh.ply> [--cache <work dir> --traj <trajectory.csv>] --out <dir>
      python -m insight_mapping.p16.surfq smooth  <mesh.ply> --variant taubin_light|bilateral_light|bilateral_strong --out <dir> [--eval]
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy import sparse
from scipy.spatial import cKDTree

from . import common as Cm
from ..p15 import meshq_topo as T

SAMPLES_PER_M2 = 40000          # surface sample density for the local-plane study (~5 mm spacing)

VARIANTS = {
    # name: method, parameters.  sigma_s/sigma_r in metres.
    "taubin_light": {"method": "taubin", "iters": 3, "lam": 0.5, "mu": -0.53},
    "bilateral_light": {"method": "bilateral", "iters": 2, "rings": 2, "sigma_s": 0.012, "sigma_r": 0.004},
    "bilateral_strong": {"method": "bilateral", "iters": 3, "rings": 2, "sigma_s": 0.015, "sigma_r": 0.006},
}


# ------------------------------------------------------------------------------------------------ sampling / planes
def sample_surface(V, F, per_m2=SAMPLES_PER_M2, max_n=2_500_000, seed=0):
    """Area-uniform samples. -> P (n,3) float64, face id (n,)."""
    fn, area = T.face_normals_area(V, F)
    n = int(min(max_n, max(1000, area.sum() * per_m2)))
    rng = np.random.default_rng(seed)
    cum = np.cumsum(area)
    fid = np.searchsorted(cum, rng.random(n) * cum[-1])
    fid = np.minimum(fid, len(F) - 1)
    r1, r2 = rng.random(n), rng.random(n)
    s = np.sqrt(r1)
    b0, b1, b2 = 1 - s, s * (1 - r2), s * r2
    P = b0[:, None] * V[F[fid, 0]] + b1[:, None] * V[F[fid, 1]] + b2[:, None] * V[F[fid, 2]]
    return P, fid, fn[fid]


def detect_planes(P, N, area_per_sample, n_max=10, dist=0.02, min_area=0.4, min_cos=0.9, seed=0):
    """Iterative RANSAC on surface samples. -> list of dict(n, d (plane n.x+d=0), idx (sample indices of the region), area_m2)."""
    rng = np.random.default_rng(seed)
    o3d.utility.random.seed(seed)
    left = np.arange(len(P))
    planes = []
    sub = rng.choice(len(P), min(len(P), 400000), replace=False)
    for _ in range(n_max):
        cand = np.intersect1d(sub, left)
        if len(cand) * area_per_sample * (len(P) / max(len(sub), 1)) < min_area:
            break
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[cand]))
        model, inl = pc.segment_plane(dist, 3, 1500)
        n = np.array(model[:3]); n /= np.linalg.norm(n)
        d = model[3] / np.linalg.norm(model[:3])
        # refit with all remaining samples in the band + normal agreement
        dd = np.abs(P[left] @ n + d)
        ok = (dd < dist) & (np.abs(N[left] @ n) > min_cos)
        idx = left[ok]
        if len(idx) < 50:
            left = np.setdiff1d(left, cand[inl]); continue
        c = P[idx].mean(0); u, s, vt = np.linalg.svd(P[idx][::max(len(idx) // 50000, 1)] - c, full_matrices=False)
        n = vt[2]; d = -n @ c
        dd = np.abs(P[left] @ n + d)
        ok = (dd < dist) & (np.abs(N[left] @ n) > min_cos)
        idx = left[ok]
        area = len(idx) * area_per_sample
        left = np.setdiff1d(left, idx)
        if area >= min_area:
            planes.append({"n": n, "d": float(d), "idx": idx, "area_m2": float(area), "centroid": P[idx].mean(0)})
    return planes


# ------------------------------------------------------------------------------------------------ local residual
def local_plane_residual(Q, P, radii=(0.01, 0.02, 0.05), min_pts=8):
    """For each query point Q (m,3): plane fit (PCA) to the surface samples P within radius r -> sigma_r = sqrt(lambda_min) (std of the
    neighbours about their best plane), plus the signed distance of the query to that plane. -> dict r -> (sigma (m,), signed (m,), nnb (m,), local plane normal (m,3)); NaN if < min_pts."""
    tree = cKDTree(P)
    out = {}
    for r in radii:
        lists = tree.query_ball_point(Q, r)
        sig = np.full(len(Q), np.nan); sgn = np.full(len(Q), np.nan); nn = np.zeros(len(Q), np.int32); nrm = np.full((len(Q), 3), np.nan)
        for i, nb in enumerate(lists):
            k = len(nb)
            nn[i] = k
            if k < min_pts:
                continue
            X = P[nb]
            c = X.mean(0)
            Xc = X - c
            w, v = np.linalg.eigh(Xc.T @ Xc / k)
            sig[i] = np.sqrt(max(w[0], 0.0))
            sgn[i] = (Q[i] - c) @ v[:, 0]
            nrm[i] = v[:, 0]
        out[r] = (sig, sgn, nn, nrm)
    return out


def _stats(x):
    x = np.asarray(x, float); x = x[np.isfinite(x)]
    if not len(x):
        return None
    return {"n": int(len(x)), "median_mm": float(np.median(x) * 1e3), "p90_mm": float(np.percentile(x, 90) * 1e3), "mean_mm": float(x.mean() * 1e3)}


# ------------------------------------------------------------------------------------------------ spectrum
def height_spectrum(P, plane_n, plane_d, window=0.6, cell=0.01, bands_cm=((2, 5), (5, 10), (10, 20), (20, 60)), min_fill=0.75, seed=0):
    """Height-map of a planar region (distance to the plane, gridded at ``cell``, largest valid square window ``window``), Hann-windowed
    2-D FFT -> RMS (mm) in wavelength bands.  Returns None if no valid window.  The mean plane (best LSQ plane of the window) is removed first."""
    from scipy import ndimage
    n = plane_n / np.linalg.norm(plane_n)
    a = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0]); a /= np.linalg.norm(a)
    b = np.cross(n, a)
    uv = np.c_[P @ a, P @ b]
    h = P @ n + plane_d
    org = uv.min(0)
    ij = np.floor((uv - org) / cell).astype(np.int64)
    sh = ij.max(0) + 1
    if sh.prod() > 4e7:
        return None
    flat = ij[:, 0] * sh[1] + ij[:, 1]
    cnt = np.bincount(flat, minlength=sh.prod()); sm = np.bincount(flat, weights=h, minlength=sh.prod())
    valid = (cnt > 0).reshape(sh)
    hm = np.where(valid, (sm / np.maximum(cnt, 1)).reshape(sh), 0.0)
    w = int(round(window / cell))
    # largest valid fraction window by integral image (stride)
    ii = np.pad(valid.astype(np.int64).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    best, bi = 0, None
    step = max(w // 8, 1)
    for i in range(0, sh[0] - w + 1, step):
        for j in range(0, sh[1] - w + 1, step):
            f = (ii[i + w, j + w] - ii[i, j + w] - ii[i + w, j] + ii[i, j]) / (w * w)
            if f > best:
                best, bi = f, (i, j)
    if bi is None or best < min_fill:
        return {"valid": False, "best_fill": float(best)}
    i, j = bi
    v = valid[i:i + w, j:j + w]; hw = hm[i:i + w, j:j + w].copy()
    if not v.all():                                   # fill gaps by nearest valid cell
        idx = ndimage.distance_transform_edt(~v, return_distances=False, return_indices=True)
        hw = hw[tuple(idx)]
    yy, xx = np.mgrid[0:w, 0:w]
    A = np.c_[np.ones(w * w), xx.ravel() * cell, yy.ravel() * cell]
    coef = np.linalg.lstsq(A, hw.ravel(), rcond=None)[0]
    hw = hw - (A @ coef).reshape(w, w)
    win = np.outer(np.hanning(w), np.hanning(w))
    F2 = np.fft.fftshift(np.fft.fft2(hw * win))
    pw = np.abs(F2) ** 2 / (win ** 2).sum() / (w * w)           # Parseval-normalised power so that sum(pw) ~ mean(hw^2)
    fx = np.fft.fftshift(np.fft.fftfreq(w, cell))
    fr = np.hypot(*np.meshgrid(fx, fx))
    out = {"valid": True, "fill": float(best), "window_m": window, "cell_mm": cell * 1e3, "total_rms_mm": float(np.sqrt((hw ** 2).mean()) * 1e3), "bands": []}
    for lo, hi in bands_cm:
        m = (fr > 1 / (hi * 1e-2)) & (fr <= 1 / (lo * 1e-2))
        out["bands"].append({"wavelength_cm": [lo, hi], "rms_mm": float(np.sqrt(pw[m].sum()) * 1e3)})
    return out


# ------------------------------------------------------------------------------------------------ thickness
def thickness_samples(sc: Cm.Scene, P, fn_s, eps=1e-3, max_d=0.12):
    """Inward ray from each surface sample against its own normal: distance to the next surface (thin sheet / second layer).  NaN = no hit within max_d."""
    o = (P - fn_s * eps).astype(np.float32)
    d = (-fn_s).astype(np.float32)
    rays = o3d.core.Tensor(np.c_[o, d])
    t = sc.sc.cast_rays(rays)["t_hit"].numpy()
    t = np.where(np.isfinite(t) & (t < max_d), t, np.nan)
    return t + eps


def observation_stats(sess: Cm.Session, sc: Cm.Scene, V, vidx, normals, n_frames=40, tol=0.02, tol_rel=0.01, log=print):
    """Per selected vertex (vidx): number of depth frames seeing it, mean range, mean |cos(incidence)| (normal vs viewing ray)."""
    nV = len(vidx)
    cnt = np.zeros(nV, np.int32); zs = np.zeros(nV); cs = np.zeros(nV)
    pick = np.unique(np.linspace(0, len(sess.depth_idx) - 1, n_frames).astype(int))
    K = sess.cam_d.K_mat; W, H = sess.cam_d.width, sess.cam_d.height
    P = V[vidx]; Nn = normals[vidx]
    for n in pick:
        Tc = sess.T_wc_depth[n]
        r = sc.cast(K, Tc, W, H)
        Tcw = np.linalg.inv(Tc)
        Q = P @ Tcw[:3, :3].T + Tcw[:3, 3]
        z = Q[:, 2]
        ok = z > 0.2
        u = np.where(ok, Q[:, 0] / np.where(ok, z, 1) * K[0, 0] + K[0, 2], -1); v = np.where(ok, Q[:, 1] / np.where(ok, z, 1) * K[1, 1] + K[1, 2], -1)
        ui, vi = np.round(u).astype(int), np.round(v).astype(int)
        ok &= (ui >= 2) & (ui < W - 2) & (vi >= 2) & (vi < H - 2)
        sel = np.nonzero(ok)[0]
        zr = r["z"][vi[sel], ui[sel]]
        vis = np.abs(zr - z[sel]) < tol + tol_rel * z[sel]
        sel = sel[vis]
        if not len(sel):
            continue
        ray = P[sel] - Tc[:3, 3]; ray /= np.linalg.norm(ray, axis=1)[:, None]
        c = np.abs(np.einsum("ij,ij->i", ray, Nn[sel]))
        cnt[sel] += 1; zs[sel] += z[sel]; cs[sel] += c
    m = np.maximum(cnt, 1)
    return cnt, np.where(cnt > 0, zs / m, np.nan), np.where(cnt > 0, cs / m, np.nan)


def analyze(mesh_ply, cache_dir=None, traj_csv=None, out_dir=None, radii=(0.01, 0.02, 0.05), n_query=40000, n_frames=40, log=print, seed=0, crop=None) -> dict:
    """Surface-noise study of one mesh. All outputs in the returned dict (JSON-able except private '_' keys)."""
    t0 = time.time()
    V, F, _ = Cm.load_mesh(mesh_ply, colors=False)
    sc = Cm.Scene(V, F)
    Fs = F
    if crop is not None:                       # (xmin, ymin, xmax, ymax): study only faces whose centroid lies in the box (keeps the sample density on huge meshes)
        cen = V[F].mean(1)
        Fs = F[(cen[:, 0] >= crop[0]) & (cen[:, 1] >= crop[1]) & (cen[:, 0] <= crop[2]) & (cen[:, 1] <= crop[3])]
    P, fid, Ns = sample_surface(V, Fs, seed=seed)
    fn, area = T.face_normals_area(V, Fs)
    aps = area.sum() / len(P)
    rep = {"crop": crop, "mesh": str(mesh_ply), "vertices": len(V), "triangles": len(F), "area_m2": float(area.sum()), "samples": len(P), "sample_spacing_mm": float(np.sqrt(aps) * 1e3)}
    planes = detect_planes(P, Ns, aps, seed=seed)
    rep["planes"] = [{"n": p["n"].tolist(), "d": p["d"], "area_m2": p["area_m2"], "centroid": p["centroid"].tolist()} for p in planes]
    log(f"surfq: {len(planes)} planar regions, {sum(p['area_m2'] for p in planes):.1f} m2 of {area.sum():.1f}")
    rng = np.random.default_rng(seed)
    in_plane = np.zeros(len(P), bool)
    for p in planes:
        in_plane[p["idx"]] = True
    # local-plane residual at the three scales, planar vs non-planar queries
    qa = rng.choice(np.nonzero(in_plane)[0], min(n_query, in_plane.sum()), replace=False) if in_plane.any() else np.array([], int)
    qb = rng.choice(np.nonzero(~in_plane)[0], min(n_query, (~in_plane).sum()), replace=False)
    ra = local_plane_residual(P[qa], P, radii) if len(qa) else {}
    rb = local_plane_residual(P[qb], P, radii)
    rep["local_plane_sigma"] = {"planar": {f"{int(r * 100)}cm": _stats(ra[r][0]) for r in ra}, "non_planar": {f"{int(r * 100)}cm": _stats(rb[r][0]) for r in rb},
                                "note": "std of the surface samples about their best local plane within radius r (m). planar = samples of the RANSAC plane regions (>=0.4 m2), "
                                        "non_planar = everything else (curved, thin, edges, clutter). r=1 cm uses ~12 samples."}
    # per-plane
    per = []
    for k, p in enumerate(planes[:6]):
        sub = rng.choice(p["idx"], min(8000, len(p["idx"])), replace=False)
        rr = local_plane_residual(P[sub], P, (0.02, 0.05))
        spec = height_spectrum(P[p["idx"]], p["n"], p["d"])
        per.append({"plane": k, "area_m2": p["area_m2"], "normal": p["n"].tolist(), "sigma2cm_mm": _stats(rr[0.02][0]), "sigma5cm_mm": _stats(rr[0.05][0]),
                    "spectrum": spec, "mean_abs_normal_z": float(abs(p["n"][2]))})
    rep["per_plane"] = per
    # thin structures
    sub = rng.choice(len(P), min(400000, len(P)), replace=False)
    th = thickness_samples(sc, P[sub], Ns[sub])
    thp = th[in_plane[sub]]; thn = th[~in_plane[sub]]
    def frac(x, lim):
        return float(np.mean(np.isfinite(x) & (x < lim))) if len(x) else None
    rep["thickness"] = {"planar_fraction_with_back_surface_lt": {f"{int(l * 100)}cm": frac(thp, l) for l in (0.02, 0.04, 0.08, 0.12)},
                        "non_planar_fraction_with_back_surface_lt": {f"{int(l * 100)}cm": frac(thn, l) for l in (0.02, 0.04, 0.08, 0.12)},
                        "hist_cm_edges": [0, 1, 2, 3, 4, 6, 8, 12], "hist_all": np.histogram(th[np.isfinite(th)] * 100, [0, 1, 2, 3, 4, 6, 8, 12])[0].tolist(),
                        "note": "inward ray from each surface sample; hit = another surface within 12 cm behind it (thin sheet or a second layer). TSDF truncation (>=3 cm) limits what can be resolved."}
    # relation to range / incidence / view count
    if cache_dir is not None and traj_csv is not None and len(qa):
        sess = Cm.Session(cache_dir, traj_csv)
        vn = T.vertex_normals(V, F)
        # use the surface samples' nearest vertex? simpler: select mesh vertices belonging to planar samples (face of sample), residual from samples
        vsel = np.unique(Fs[fid[np.concatenate([p['idx'] for p in planes])][::3]].ravel()) if planes else np.array([], int)
        vsel = rng.choice(vsel, min(len(vsel), 60000), replace=False)
        cnt, zm, cm = observation_stats(sess, sc, V, vsel, vn, n_frames=n_frames, log=log)
        rv = local_plane_residual(V[vsel], P, (0.02, 0.05))
        s2 = rv[0.02][0]; s5 = rv[0.05][0]; sg5 = rv[0.05][1]
        ok = (cnt > 0) & np.isfinite(s5)
        rows = []
        for lo, hi in ((0.25, 0.75), (0.75, 1.25), (1.25, 1.75), (1.75, 2.25), (2.25, 3.2)):
            m = ok & (zm >= lo) & (zm < hi)
            if m.sum() >= 50:
                rows.append({"range_m": [lo, hi], "n": int(m.sum()), "sigma2cm_mm": float(np.median(s2[m & np.isfinite(s2)]) * 1e3), "sigma5cm_mm": float(np.median(s5[m]) * 1e3),
                             "height_rms5cm_mm": float(np.sqrt(np.nanmean(sg5[m] ** 2)) * 1e3)})
        rep["by_range"] = rows
        rows = []
        for lo, hi in ((0.0, 0.3), (0.3, 0.5), (0.5, 0.7), (0.7, 0.85), (0.85, 1.01)):
            m = ok & (cm >= lo) & (cm < hi)
            if m.sum() >= 50:
                rows.append({"cos_incidence": [lo, hi], "n": int(m.sum()), "sigma2cm_mm": float(np.median(s2[m & np.isfinite(s2)]) * 1e3), "sigma5cm_mm": float(np.median(s5[m]) * 1e3)})
        rep["by_incidence"] = rows
        rows = []
        for lo, hi in ((1, 2), (2, 4), (4, 8), (8, 100)):
            m = ok & (cnt >= lo) & (cnt < hi)
            if m.sum() >= 50:
                rows.append({"views": [lo, hi], "n": int(m.sum()), "sigma2cm_mm": float(np.median(s2[m & np.isfinite(s2)]) * 1e3), "sigma5cm_mm": float(np.median(s5[m]) * 1e3)})
        rep["by_views"] = rows
        rep["observation_note"] = f"{n_frames} depth frames, per-vertex mean range/incidence over the frames in which the vertex is visible (depth test 2 cm + 1 %). 'views' is a proxy for TSDF weight (weights are not exported)."
        ok2 = ok & np.isfinite(s2)
        if ok2.sum() > 100:
            from scipy.stats import spearmanr
            rep["spearman"] = {"sigma2cm_vs_range": float(spearmanr(zm[ok2], s2[ok2])[0]), "sigma2cm_vs_cos": float(spearmanr(cm[ok2], s2[ok2])[0]),
                               "sigma2cm_vs_views": float(spearmanr(cnt[ok2], s2[ok2])[0])}
    rep["seconds"] = time.time() - t0
    if out_dir:
        Path(out_dir).mkdir(parents=True, exist_ok=True)
        Cm.dump_json(Path(out_dir) / "surfq_analysis.json", rep)
    return rep


# ------------------------------------------------------------------------------------------------ smoothing
def _adjacency(F, n, rings=1):
    i = np.concatenate([F[:, 0], F[:, 1], F[:, 2], F[:, 1], F[:, 2], F[:, 0]])
    j = np.concatenate([F[:, 1], F[:, 2], F[:, 0], F[:, 0], F[:, 1], F[:, 2]])
    A = sparse.coo_matrix((np.ones(len(i), np.float32), (i, j)), shape=(n, n)).tocsr()
    A.data[:] = 1
    if rings >= 2:
        A = (A + A @ A).tocsr(); A.data[:] = 1
    A.setdiag(0); A.eliminate_zeros()
    return A


def boundary_vertex_mask(F, n):
    e = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), axis=1)
    key = e[:, 0].astype(np.int64) * n + e[:, 1]
    u, inv, c = np.unique(key, return_inverse=True, return_counts=True)
    b = u[c == 1]
    m = np.zeros(n, bool); m[b // n] = True; m[b % n] = True
    return m


def smooth(V, F, method="bilateral", iters=2, rings=2, sigma_s=0.012, sigma_r=0.004, lam=0.5, mu=-0.53, fix_boundary=True):
    """Return smoothed vertex positions (same topology). 'taubin' = Taubin lambda|mu (uniform Laplacian); 'bilateral' = Fleishman-style bilateral mesh denoising
    (vertex moves along its normal by the spatial x range weighted mean of the neighbours' normal offsets; range weight exp(-h^2/2 sigma_r^2) keeps edges/thin features)."""
    V = np.asarray(V, np.float64).copy()
    n = len(V)
    A = _adjacency(F, n, 1 if method == "taubin" else rings)
    fixed = boundary_vertex_mask(F, n) if fix_boundary else np.zeros(n, bool)
    coo = A.tocoo()
    r, c = coo.row, coo.col
    if method == "taubin":
        deg = np.maximum(np.asarray(A.sum(1)).ravel(), 1)
        D = sparse.diags(1.0 / deg) @ A
        for it in range(iters):
            for f in (lam, mu):
                L = D @ V - V
                L[fixed] = 0
                V += f * L
        return V
    if method != "bilateral":
        raise ValueError(method)
    for it in range(iters):
        N = T.vertex_normals(V, F)
        d = V[c] - V[r]
        h = np.einsum("ij,ij->i", d, N[r])
        ds2 = np.einsum("ij,ij->i", d, d)
        w = np.exp(-ds2 / (2 * sigma_s ** 2) - h ** 2 / (2 * sigma_r ** 2))
        num = np.bincount(r, weights=w * h, minlength=n)
        den = np.bincount(r, weights=w, minlength=n)
        delta = np.where(den > 1e-12, num / np.maximum(den, 1e-12) , 0.0)
        delta[fixed] = 0
        V += N * delta[:, None]
    return V


def evaluate_smoothing(V0, F0, V1, planes=None, seed=0, n_chamfer=300000) -> dict:  # planes: reuse across variants for comparable numbers
    """Before/after metrics for a same-topology smoothing: displacement, chamfer to the original (exact point-to-surface),
    local-plane sigma (2 cm) on planar regions, face-normal noise on planar regions, edge rounding at plane intersections,
    thin-sheet thickness retention, curvature (p99, geomq) retention, area change."""
    from ..p14 import geomq
    out = {}
    disp = np.linalg.norm(V1 - V0, axis=1)
    out["displacement_mm"] = {"mean": float(disp.mean() * 1e3), "p99": float(np.percentile(disp, 99) * 1e3), "max": float(disp.max() * 1e3)}
    s0 = Cm.Scene(V0, F0); s1 = Cm.Scene(V1, F0)
    P1, *_ = sample_surface(V1, F0, per_m2=SAMPLES_PER_M2, max_n=n_chamfer, seed=seed)
    P0, fid0, N0 = sample_surface(V0, F0, per_m2=SAMPLES_PER_M2, max_n=n_chamfer, seed=seed)
    d01, _ = s0.closest(P1); d10, _ = s1.closest(P0)
    out["chamfer_mm"] = float((d01.mean() + d10.mean()) / 2 * 1e3)
    out["hausdorff_p99_mm"] = float(max(np.percentile(d01, 99), np.percentile(d10, 99)) * 1e3)
    a0 = T.face_normals_area(V0, F0)[1].sum(); a1 = T.face_normals_area(V1, F0)[1].sum()
    out["area_change_pct"] = float((a1 / a0 - 1) * 100)
    rng = np.random.default_rng(seed)
    if planes is None:
        aps = a0 / len(P0)
        planes = detect_planes(P0, N0, aps, seed=seed)
    # local sigma at 2 cm & face-normal noise on planar regions
    P1b, fid1, N1 = sample_surface(V1, F0, per_m2=SAMPLES_PER_M2, max_n=2_500_000, seed=seed)
    P0b, fid0b, N0b = sample_surface(V0, F0, per_m2=SAMPLES_PER_M2, max_n=2_500_000, seed=seed)
    sig = {"before": [], "after": []}; ang = {"before": [], "after": []}
    for p in planes[:6]:
        m0 = (np.abs(P0b @ p["n"] + p["d"]) < 0.02) & (np.abs(N0b @ p["n"]) > 0.9)
        m1 = (np.abs(P1b @ p["n"] + p["d"]) < 0.02) & (np.abs(N1 @ p["n"]) > 0.9)
        for key, P_, m_, N_ in (("before", P0b, m0, N0b), ("after", P1b, m1, N1)):
            ii = np.nonzero(m_)[0]
            if len(ii) < 200:
                continue
            q = rng.choice(ii, min(4000, len(ii)), replace=False)
            lp = local_plane_residual(P_[q], P_, (0.02, 0.05))
            sig[key].append(lp[0.02][0])
            ang[key].append(np.degrees(np.arccos(np.clip(np.abs(np.einsum("ij,ij->i", N_[q], lp[0.05][3])), 0, 1))))
    for key in ("before", "after"):
        s = np.concatenate(sig[key]) if sig[key] else np.array([np.nan])
        a = np.concatenate(ang[key]) if ang[key] else np.array([np.nan])
        out[f"planar_sigma2cm_mm_{key}"] = float(np.nanmedian(s) * 1e3)
        out[f"planar_face_normal_vs_local5cm_deg_p50_{key}"] = float(np.nanmedian(a)); out[f"planar_face_normal_vs_local5cm_deg_p90_{key}"] = float(np.nanpercentile(a, 90))
    # edge rounding: samples near the intersection line of two big planes (within 3 cm of both); distance to the nearest plane (ideal fold) before/after
    er = []
    for i in range(min(len(planes), 6)):
        for j in range(i + 1, min(len(planes), 6)):
            pi, pj = planes[i], planes[j]
            if abs(pi["n"] @ pj["n"]) > 0.9:
                continue
            row = {"planes": [i, j], "angle_deg": float(np.degrees(np.arccos(abs(pi["n"] @ pj["n"]))))}
            ok = True
            for key, P_ in (("before", P0b), ("after", P1b)):
                di = np.abs(P_ @ pi["n"] + pi["d"]); dj = np.abs(P_ @ pj["n"] + pj["d"])
                m = (di < 0.03) & (dj < 0.03)
                if m.sum() < 200:
                    ok = False; break
                row[f"n_{key}"] = int(m.sum()); row[f"fold_dist_mm_{key}"] = float(np.minimum(di[m], dj[m]).mean() * 1e3)
            if ok:
                er.append(row)
    out["edge_rounding"] = er
    # thin sheet retention
    sub = rng.choice(len(P0), min(100000, len(P0)), replace=False)
    t0_ = thickness_samples(s0, P0[sub], N0[sub]); sub1 = rng.choice(len(P1b), min(100000, len(P1b)), replace=False)
    t1_ = thickness_samples(s1, P1b[sub1], N1[sub1])
    out["thin_fraction_lt4cm"] = {"before": float(np.mean(np.isfinite(t0_) & (t0_ < 0.04))), "after": float(np.mean(np.isfinite(t1_) & (t1_ < 0.04)))}
    # curvature p99 (geomq) on vertex clouds
    c0 = geomq.curvature_stats(V0[rng.choice(len(V0), min(len(V0), 400000), replace=False)]); c1 = geomq.curvature_stats(V1[rng.choice(len(V1), min(len(V1), 400000), replace=False)])
    out["curvature"] = {"before": {k: c0.get(k) for k in ("p50", "p90", "p99")}, "after": {k: c1.get(k) for k in ("p50", "p90", "p99")}}
    return out


def make_smooth_file(mesh_ply, out_dir, variant="bilateral_light", params=None, evaluate=False, log=print) -> dict:
    """Write ``<out_dir>/mesh_smooth_<variant>.ply`` (+ ``mesh_smooth_manifest.json``) from ``mesh_ply`` (never modified)."""
    mesh_ply = Path(mesh_ply); out_dir = Path(out_dir); out_dir.mkdir(parents=True, exist_ok=True)
    p = dict(VARIANTS[variant]); p.update(params or {})
    t0 = time.time()
    m = o3d.io.read_triangle_mesh(str(mesh_ply))
    V = np.asarray(m.vertices).copy(); F = np.asarray(m.triangles).astype(np.int64)
    V1 = smooth(V, F, **p)
    m2 = o3d.geometry.TriangleMesh(m)
    m2.vertices = o3d.utility.Vector3dVector(V1)
    m2.compute_vertex_normals()
    out = out_dir / f"mesh_smooth_{variant}.ply"
    o3d.io.write_triangle_mesh(str(out), m2)
    info = {"variant": variant, "seconds": time.time() - t0}
    if evaluate:
        info["evaluation"] = evaluate_smoothing(V, F, V1)
    man = Cm.write_manifest(out_dir / f"mesh_smooth_{variant}.manifest.json", mesh_ply, {"mesh_smooth": out}, {"variant": variant, **p}, "p16.surfq.smooth", {"info": Cm.jsonable(info)})
    return {"file": str(out), "manifest": man, "info": info}


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m insight_mapping.p16.surfq")
    sp = ap.add_subparsers(dest="cmd", required=True)
    a = sp.add_parser("analyze"); a.add_argument("mesh"); a.add_argument("--cache"); a.add_argument("--traj"); a.add_argument("--out", required=True); a.add_argument("--frames", type=int, default=40); a.add_argument("--crop", help="xmin,ymin,xmax,ymax")
    s = sp.add_parser("smooth"); s.add_argument("mesh"); s.add_argument("--variant", default="bilateral_light", choices=list(VARIANTS)); s.add_argument("--out", required=True)
    s.add_argument("--params", default="{}"); s.add_argument("--eval", action="store_true")
    ns = ap.parse_args(argv)
    if ns.cmd == "analyze":
        r = analyze(ns.mesh, ns.cache, ns.traj, ns.out, n_frames=ns.frames, crop=[float(x) for x in ns.crop.split(',')] if ns.crop else None)
        print(json.dumps(Cm.jsonable({k: r[k] for k in ("local_plane_sigma", "thickness") if k in r}), indent=1))
    else:
        r = make_smooth_file(ns.mesh, ns.out, ns.variant, json.loads(ns.params), ns.eval)
        print(json.dumps(Cm.jsonable(r["info"]), indent=1)); print(r["file"])


if __name__ == "__main__":
    main()
