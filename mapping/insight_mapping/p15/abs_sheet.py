"""P1.6 C — retro-referencing of EXISTING sessions: candidate measurable features, printable measurement sheet, import of the filled sheet.

    python -m insight_mapping.p15.absacc retro-sheet  <run_dir> [--out sheet_dir]
    python -m insight_mapping.p15.absacc retro-import <filled.csv|yaml> <run_dir> [--sheet sheet_dir] [--out reference.yaml]

WHAT THIS IS (and is not)
  * The tool looks for features of the map that a person can ALSO measure in the real room with a tape / laser meter if the room is
    unchanged: floor-ceiling height, wall-to-wall distances (plane fits), corner-to-corner baselines (plane intersections), table/shelf
    top edges, regular tile grid.  It renders annotated top / side / oblique figures with ids and candidate coordinates (VIO world, z up).
  * It NEVER prints a map-derived length as if it were truth and never fills the "measured value" fields.  A freshly generated sheet is a
    BLANK form: no real reference exists until a person fills it with real instrument readings -> **NOT EVALUATED – no independent reference**.
  * ``retro-import`` validates the filled sheet with the unchanged rules of ``abs_ref.validate_item`` (estimates / missing 1σ -> grade D,
    too coarse -> downgrade) and writes ``reference.yaml`` that ``absacc.evaluate_run`` / ``absacc scale`` consume.

Map-side uncertainty (used later by ``abs_scale.evaluate_scale`` via the item parameter ``sigma_d_m``)
  * plane-fit endpoints (height / wall_wall / corner_pair): σ_plane = sqrt(σ_wave² + 3 mm²) where σ_wave is the spread of 0.5 m cell medians of
    the plane's residuals (low-frequency distortion of a physically flat surface is map error, so it is charged as uncertainty);
    corner point σ = sqrt(σ_1²+σ_2²+σ_3²); length σ_d = sqrt(σ_a²+σ_b²) (independent -> conservative for corners sharing a wall).
  * table_edge / tile_span endpoints are edge/grid estimates of the tool, not clicks: if the user links console picks (proximity/id) the pick model of
    abs_scale applies (and ``pick_source`` weighting of ``evaluate_run``); otherwise a conservative edge σ of 20 mm per endpoint is used.
"""
from __future__ import annotations

import base64
import csv
import html
import io
import json
import math
import re
import time
from pathlib import Path
from typing import Optional

import numpy as np

from . import abs_sheetviz as viz
from .abs_ref import load_reference, validate_item, RefItem, _item_from_dict, check_report

SHEET_VERSION = "p16.abs_sheet 1.0"
REF_STATUS = "NOT EVALUATED – no independent reference (blank form: nothing has been measured yet)"
PLANE_SIGMA_FLOOR_M = 0.003
EDGE_SIGMA_M = 0.020                 # per endpoint for tool-estimated table edges / grid lines (no clicks involved)
LINK_TOL_M = 0.15                    # console pick <-> candidate endpoint proximity
CSV_FIELDS = ["id", "type", "what_to_measure", "where_hint", "a_x", "a_y", "a_z", "b_x", "b_y", "b_z", "measured_value", "unit", "u_1sigma_mm",
              "instrument", "measured_date", "measurer", "scene_unchanged", "console_measurement_id", "notes", "status"]
TYPE_NAMES = {"height": "高度（地面—天花板 / 地面—台面）", "wall_wall": "墙面到墙面的垂直距离", "corner_pair": "墙角到墙角基线",
              "table_edge": "桌面/台面/架板边长", "tile_span": "地砖格线间距（若干块砖的总长）"}


# ============================================================================================================== loading
def find_cloud(run_dir) -> Path:
    d = Path(run_dir)
    for n in ("map.ply", "map.pcd", "mesh_clean.ply", "mesh.ply"):
        if (d / n).exists():
            return d / n
    raise FileNotFoundError(f"no map.ply/map.pcd in {d}")


def load_cloud(run_dir, voxel=0.02, max_points=2_500_000):
    """-> P (N,3), N (N,3), C (N,3 uint8), info.  Voxel-downsampled copy of the ORIGINAL map (never modified)."""
    import open3d as o3d
    f = find_cloud(run_dir)
    pc = o3d.io.read_point_cloud(str(f))
    if len(pc.points) == 0:
        m = o3d.io.read_triangle_mesh(str(f))
        pc = o3d.geometry.PointCloud(m.vertices)
        if m.has_vertex_colors():
            pc.colors = m.vertex_colors
    n0 = len(pc.points)
    d = pc.voxel_down_sample(voxel)
    if len(d.points) > max_points:
        d = d.voxel_down_sample(voxel * 1.5)
    if not d.has_normals():
        d.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 4, max_nn=30))
        d.orient_normals_to_align_with_direction(np.array([0.0, 0.0, 1.0]))
    P = np.asarray(d.points, np.float64)
    N = np.asarray(d.normals, np.float64)
    C = (np.clip(np.asarray(d.colors), 0, 1) * 255).astype(np.uint8) if d.has_colors() else np.full((len(P), 3), 150, np.uint8)
    return P, N, C, {"file": f.name, "points_full": int(n0), "points_used": int(len(P)), "voxel_m": voxel}


def _smooth(h, k):
    return np.convolve(h, np.ones(k) / k, mode="same")


def _components(xy, cell=0.05, dilate=1):
    """Connected components of occupied grid cells.  -> (labels per point, n_comp, cells_per_comp (occupied cells))."""
    from scipy import ndimage
    if len(xy) == 0:
        return np.zeros(0, int), 0, np.zeros(0)
    mn = xy.min(0)
    ij = np.floor((xy - mn) / cell).astype(int)
    shape = tuple(ij.max(0) + 1 + 2 * dilate)
    occ = np.zeros(shape, bool)
    occ[ij[:, 0] + dilate, ij[:, 1] + dilate] = True
    big = ndimage.binary_dilation(occ, iterations=dilate) if dilate else occ
    lab, n = ndimage.label(big, structure=np.ones((3, 3)))
    pl = lab[ij[:, 0] + dilate, ij[:, 1] + dilate]
    cells = np.bincount(lab[occ], minlength=n + 1)[1:]
    return pl, n, cells


def _cell_medians(uv, res, cell=0.5, min_n=25):
    ij = np.floor((uv - uv.min(0)) / cell).astype(np.int64)
    key = ij[:, 0] * 100003 + ij[:, 1]
    order = np.argsort(key)
    ks, st = np.unique(key[order], return_index=True)
    out = []
    for a, b in zip(st, list(st[1:]) + [len(key)]):
        if b - a >= min_n:
            out.append(float(np.median(res[order[a:b]])))
    return np.array(out)


# ============================================================================================================== plane detection
class Plane:
    """Horizontal (kind='h', z-level surface) or vertical (kind='v', line n.x = rho in xy, extent in (t, z)) plane component."""

    def __init__(self, pid, kind, idx, P):
        self.id, self.kind, self.idx = pid, kind, idx
        self.n_pts = int(len(idx))
        self.role = ""            # floor|ceiling|table|wall
        self.facing = ""
        self.area_m2 = 0.0
        self.sigma_m = PLANE_SIGMA_FLOOR_M
        self.sigma_wave_m = None

    def pts(self, P):
        return P[self.idx]


def detect_horizontal(P, N, band=0.06, min_area=0.2, min_pts=500):
    """Peaks of the z-histogram of up-/down-facing points -> connected components (5 cm grid) of the inliers."""
    out = []
    zmin, zmax = float(P[:, 2].min()), float(P[:, 2].max())
    edges = np.arange(zmin - 0.01, zmax + 0.02, 0.01)
    for facing, sel in (("up", N[:, 2] > 0.93), ("down", N[:, 2] < -0.93)):
        ids = np.where(sel)[0]
        if len(ids) < min_pts:
            continue
        z = P[ids, 2]
        h, _ = np.histogram(z, bins=edges)
        h = h.astype(float)
        for _ in range(12):
            hs = _smooth(h, 5)
            k = int(np.argmax(hs))
            if hs[k] * 5 < min_pts * 0.7:
                break
            zc = 0.5 * (edges[k] + edges[k + 1])
            m = np.abs(z - zc) <= band
            lo, hi = np.searchsorted(edges, zc - band) - 1, np.searchsorted(edges, zc + band)
            h[max(lo, 0):hi] = 0
            sub = ids[m]
            if len(sub) < min_pts:
                continue
            zc = float(np.median(P[sub, 2]))
            lab, n, cells = _components(P[sub, :2])
            for c in range(1, n + 1):
                ci = sub[lab == c]
                area = float(len(np.unique(np.floor(P[ci, :2] / 0.05).astype(np.int64), axis=0))) * 0.0025
                if len(ci) >= min_pts * 0.4 and area >= min_area:
                    pl = Plane("", "h", ci, P)
                    pl.facing, pl.area_m2, pl.z = facing, area, float(np.median(P[ci, 2]))
                    res = P[ci, 2] - pl.z
                    cm = _cell_medians(P[ci, :2], res)
                    pl.sigma_wave_m = float(np.std(cm)) if len(cm) >= 3 else None
                    pl.sigma_m = math.sqrt((pl.sigma_wave_m or 0.0) ** 2 + PLANE_SIGMA_FLOOR_M ** 2)
                    pl.zspread = float(np.percentile(res, 95) - np.percentile(res, 5))
                    out.append(pl)
    return out


def detect_vertical(P, N, zlo, zhi, min_area=1.0, min_pts=1200):
    """Wall candidates: points with horizontal normals -> orientation histogram -> offset histogram -> refined line -> (t,z) components."""
    sel = np.where((np.abs(N[:, 2]) < 0.25) & (P[:, 2] > zlo) & (P[:, 2] < zhi))[0]
    out = []
    if len(sel) < min_pts:
        return out
    nh = N[sel, :2]
    nrm = np.linalg.norm(nh, axis=1)
    sel, nh = sel[nrm > 0.9], nh[nrm > 0.9] / nrm[nrm > 0.9, None]
    phi = np.degrees(np.arctan2(nh[:, 1], nh[:, 0])) % 180.0
    ph, _ = np.histogram(phi, bins=np.arange(0, 181, 1.0))
    ph = ph.astype(float)
    th_peaks = []
    for _ in range(4):
        hh = np.convolve(np.r_[ph[-3:], ph, ph[:3]], np.ones(7) / 7, mode="same")[3:-3]
        k = int(np.argmax(hh))
        if hh[k] * 7 < min_pts:
            break
        th_peaks.append(k + 0.5)
        for j in range(k - 8, k + 9):
            ph[j % 180] = 0
    for th0 in th_peaks:
        dang = np.abs((phi - th0 + 90) % 180 - 90)
        ids = np.where(dang < 8.0)[0]
        if len(ids) < min_pts:
            continue
        # unit normal at th0 (sign: use the dominant side of the actual normals)
        n0 = np.array([math.cos(math.radians(th0)), math.sin(math.radians(th0))])
        rho = P[sel[ids], :2] @ n0
        edges = np.arange(rho.min() - 0.01, rho.max() + 0.02, 0.01)
        h, _ = np.histogram(rho, bins=edges)
        h = h.astype(float)
        for _ in range(10):
            hs = _smooth(h, 5)
            k = int(np.argmax(hs))
            if hs[k] * 5 < min_pts * 0.6:
                break
            rc = 0.5 * (edges[k] + edges[k + 1])
            lo, hi = np.searchsorted(edges, rc - 0.06) - 1, np.searchsorted(edges, rc + 0.06)
            h[max(lo, 0):hi] = 0
            cand = sel[ids[np.abs(rho - rc) <= 0.05]]
            if len(cand) < min_pts * 0.5:
                continue
            # refine line orientation by PCA of the inlier xy
            xy = P[cand, :2]
            c = xy.mean(0)
            _, _, Vt = np.linalg.svd(xy - c, full_matrices=False)
            nn = np.array([-Vt[0][1], Vt[0][0]])
            if nn @ n0 < 0:
                nn = -nn
            rho_c = float(np.median(xy @ nn))
            allp = np.where((np.abs(P[:, :2] @ nn - rho_c) <= 0.04) & (P[:, 2] > zlo - 0.3) & (P[:, 2] < zhi + 0.3) & (np.abs(N[:, 2]) < 0.35))[0]
            if len(allp) < min_pts * 0.5:
                continue
            tdir = np.array([-nn[1], nn[0]])
            tz = np.stack([P[allp, :2] @ tdir, P[allp, 2]], 1)
            lab, n, cells = _components(tz, cell=0.05)
            for cc in range(1, n + 1):
                ci = allp[lab == cc]
                if len(ci) < min_pts * 0.4:
                    continue
                tzc = np.stack([P[ci, :2] @ tdir, P[ci, 2]], 1)
                area = float(len(np.unique(np.floor(tzc / 0.05).astype(np.int64), axis=0))) * 0.0025
                if area < min_area:
                    continue
                pl = Plane("", "v", ci, P)
                pl.n = nn.copy(); pl.t = tdir; pl.area_m2 = area
                pl.rho = float(np.median(P[ci, :2] @ nn))
                res = P[ci, :2] @ nn - pl.rho
                cm = _cell_medians(tzc, res)
                pl.sigma_wave_m = float(np.std(cm)) if len(cm) >= 3 else None
                pl.sigma_m = math.sqrt((pl.sigma_wave_m or 0.0) ** 2 + PLANE_SIGMA_FLOOR_M ** 2)
                pl.t_range = (float(np.percentile(tzc[:, 0], 1)), float(np.percentile(tzc[:, 0], 99)))
                pl.z_range = (float(np.percentile(tzc[:, 1], 1)), float(np.percentile(tzc[:, 1], 99)))
                out.append(pl)
    # dedupe near-identical components (same rho/theta & overlapping index sets)
    keep = []
    for pl in sorted(out, key=lambda p: -p.n_pts):
        dup = False
        for q in keep:
            if abs(abs(float(pl.n @ q.n)) - 1) < 0.01 and abs(float(pl.n @ q.n)) > 0 and abs(pl.rho * np.sign(pl.n @ q.n) - q.rho) < 0.08:
                if len(np.intersect1d(pl.idx[::5], q.idx[::5])) > 0.3 * len(pl.idx[::5]):
                    dup = True
                    break
        if not dup:
            keep.append(pl)
    return keep


def local_offset_h(P, pl: Plane, xy, radius=0.35, min_n=30):
    d = np.linalg.norm(P[pl.idx, :2] - np.asarray(xy)[:2], axis=1)
    m = d <= radius
    if m.sum() < min_n:
        return None, int(m.sum())
    return float(np.median(P[pl.idx[m], 2])), int(m.sum())


def local_offset_v(P, pl: Plane, t, z, radius=0.35, min_n=30):
    pp = P[pl.idx]
    tz = np.stack([pp[:, :2] @ pl.t, pp[:, 2]], 1)
    m = np.linalg.norm(tz - np.array([t, z]), axis=1) <= radius
    if m.sum() < min_n:
        return None, int(m.sum())
    return float(np.median(pp[m, :2] @ pl.n)), int(m.sum())


# ============================================================================================================== candidate generation
def _cand(cid, typ, a, b, kind, sigma_d, link_mode, what, where, direction, meta=None, priority=0.0):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return {"id": cid, "type": typ, "a": [round(float(x), 4) for x in a], "b": [round(float(x), 4) for x in b], "endpoint_kind": kind,
            "sigma_d_m": None if sigma_d is None else float(sigma_d), "link_mode": link_mode, "what": what, "where": where,
            "direction": "vertical" if abs((b - a)[2]) / max(np.linalg.norm(b - a), 1e-9) > 0.8 else "horizontal", "meta": meta or {}, "priority": float(priority)}


def _spread_pick(items, key_pts, k, min_sep):
    """Greedy: highest priority first, keep at least min_sep (m) between the mid-points of picked items."""
    out = []
    for it in sorted(items, key=lambda c: -c["priority"]):
        m = (np.asarray(it["a"]) + np.asarray(it["b"])) / 2
        if all(np.linalg.norm(m - o) > min_sep for o in key_pts(out)):
            out.append(it)
        if len(out) >= k:
            break
    return out


def find_candidates(P, N, C, max_per_type=None, log=print) -> dict:
    mpt = {"height": 3, "wall_wall": 6, "corner_pair": 6, "table_edge": 4, "tile_span": 2}
    mpt.update(max_per_type or {})
    H = detect_horizontal(P, N)
    ups = [h for h in H if h.facing == "up"]
    downs = [h for h in H if h.facing == "down"]
    floor = None
    if ups:
        big = max(h.area_m2 for h in ups)
        cand_f = [h for h in ups if h.area_m2 >= max(2.0, 0.3 * big)] or [max(ups, key=lambda h: h.area_m2)]
        floor = min(cand_f, key=lambda h: h.z)
        floor.role = "floor"
    ceiling = None
    if floor is not None and downs:
        cc = [h for h in downs if h.z > floor.z + 1.8 and h.area_m2 >= 2.0]
        if cc:
            ceiling = max(cc, key=lambda h: h.area_m2)
            ceiling.role = "ceiling"
    zlo = (floor.z + 0.15) if floor is not None else float(np.percentile(P[:, 2], 2) + 0.15)
    zhi = (ceiling.z - 0.15) if ceiling is not None else float(np.percentile(P[:, 2], 98) - 0.1)
    V = detect_vertical(P, N, zlo, zhi) if zhi - zlo > 0.5 else []
    V.sort(key=lambda v: -v.area_m2)
    for i, v in enumerate(V):
        v.id, v.role = f"V{i + 1}", "wall"
    tables = []
    if floor is not None:
        for h in ups:
            if h is floor or not (floor.z + 0.25 <= h.z <= floor.z + 1.6) or not (0.25 <= h.area_m2 <= 12.0):
                continue
            xy = P[h.idx, :2]
            c0 = np.median(xy, 0)
            _, _, Vt = np.linalg.svd(xy - c0, full_matrices=False)
            pu, pv = (xy - c0) @ Vt[0], (xy - c0) @ Vt[1]
            u0, u1 = np.percentile(pu, [0.5, 99.5]); v0, v1 = np.percentile(pv, [0.5, 99.5])
            h.rect = (c0, Vt[0], Vt[1], float(u0), float(u1), float(v0), float(v1))
            h.fill = float(h.area_m2 / max((u1 - u0) * (v1 - v0), 1e-6))
            h.role = "table"
            tables.append(h)
        tables = [h for h in tables if h.fill >= 0.6]
        tables.sort(key=lambda h: -h.area_m2 * min(h.fill, 1.0))
    info = {"n_horizontal": len(H), "floor": floor is not None, "ceiling": ceiling is not None, "n_walls": len(V), "n_table_tops": len(tables)}
    cands = []

    # --- heights ------------------------------------------------------------------------------------------------------
    hs = []
    if floor is not None and ceiling is not None:
        xy_f = P[floor.idx, :2]; xy_c = P[ceiling.idx, :2]
        from scipy.spatial import cKDTree
        tr = cKDTree(xy_c)
        sub = np.arange(0, len(xy_f), max(1, len(xy_f) // 4000))
        dist, _ = tr.query(xy_f[sub])
        both = sub[dist < 0.05]
        for j in both[:: max(1, len(both) // 600)]:
            xy = xy_f[j]
            zf, nf = local_offset_h(P, floor, xy)
            zc, nc = local_offset_h(P, ceiling, xy)
            if zf is None or zc is None:
                continue
            sig = math.sqrt(floor.sigma_m ** 2 + ceiling.sigma_m ** 2)
            hs.append(_cand("", "height", [xy[0], xy[1], zf], [xy[0], xy[1], zc], "plane_fit", sig, "none",
                            "地面到天花板的垂直高度（激光测距仪放在地面，垂直向上打到天花板；或两人配合卷尺）",
                            "图中标记 A（地面点）正上方到 B（天花板点）；避开灯具、通风口、吊顶开口", None,
                            {"floor": floor.id or "F", "ceiling": "C"}, priority=min(nf, nc)))
        hs = _spread_pick(hs, lambda L: [(np.asarray(c["a"]) + np.asarray(c["b"])) / 2 for c in L], 1, 2.5)    # ONE floor-ceiling item: the same two planes are not independent
        cands += hs
    if floor is not None:
        for ti, tb in enumerate(tables[:2]):
            xy = np.median(P[tb.idx, :2], 0)
            zt, nt = local_offset_h(P, tb, xy, radius=0.25, min_n=20)
            zf, nf = local_offset_h(P, floor, xy, radius=0.6, min_n=10)
            if zt is None:
                continue
            if zf is None:
                zf = floor.z
            sig = math.sqrt(floor.sigma_m ** 2 + tb.sigma_m ** 2)
            cands.append(_cand("", "height", [xy[0], xy[1], zf], [xy[0], xy[1], zt], "plane_fit", sig, "none",
                               "台面/架板上表面离地面的垂直高度（卷尺竖直量，从地面到上表面）", "图中标记的那张桌/架（A 在地面，B 在其上表面）；桌面须未被移动或改装", None,
                               {"table": True}, priority=nt * 0.05))

    # --- wall-wall --------------------------------------------------------------------------------------------------
    ww = []
    for i in range(len(V)):
        for j in range(i + 1, len(V)):
            a, b = V[i], V[j]
            cosang = abs(float(a.n @ b.n))
            if cosang < math.cos(math.radians(4.0)):
                continue
            nn = a.n if a.n @ b.n > 0 else a.n
            nb = b.n if a.n @ b.n > 0 else -b.n
            navg = (a.n + (b.n if a.n @ b.n > 0 else -b.n))
            navg /= np.linalg.norm(navg)
            ra, rb = float(np.median(P[a.idx, :2] @ navg)), float(np.median(P[b.idx, :2] @ navg))
            sep = abs(rb - ra)
            if sep < 1.0:
                continue
            tdir = np.array([-navg[1], navg[0]])
            ta = (P[a.idx, :2] @ tdir); tb_ = (P[b.idx, :2] @ tdir)
            t_lo, t_hi = max(np.percentile(ta, 2), np.percentile(tb_, 2)), min(np.percentile(ta, 98), np.percentile(tb_, 98))
            z_lo, z_hi = max(a.z_range[0], b.z_range[0]), min(a.z_range[1], b.z_range[1])
            if t_hi - t_lo < 0.8 or z_hi - z_lo < 0.4:
                continue
            for tt in np.linspace(t_lo + 0.3, t_hi - 0.3, 3) if t_hi - t_lo > 1.6 else [0.5 * (t_lo + t_hi)]:
                for zz in ([0.5 * (z_lo + z_hi)] if z_hi - z_lo < 1.2 else [z_lo + 0.4 * (z_hi - z_lo), z_lo + 0.7 * (z_hi - z_lo)]):
                    xa = a_t = None
                    oa, na = local_offset_v_dir(P, a, navg, tdir, tt, zz)
                    ob, nb_ = local_offset_v_dir(P, b, navg, tdir, tt, zz)
                    if oa is None or ob is None:
                        continue
                    base = tt * tdir
                    pa = np.r_[base + oa * navg, zz]; pb = np.r_[base + ob * navg, zz]
                    sig = math.sqrt(a.sigma_m ** 2 + b.sigma_m ** 2)
                    ww.append(_cand("", "wall_wall", pa, pb, "plane_fit", sig, "none",
                                    "两面墙之间的垂直距离（激光测距仪紧贴一面墙，垂直打到对面墙；每处读 3 次）",
                                    "图中标记 A 点所在墙面到 B 点所在墙面，沿连线方向、距地面一半高度附近；连线上不得有家具遮挡", None,
                                    {"walls": [a.id, b.id]}, priority=min(na, nb_) * (1 + 0.3 * min(sep, 8.0))))
    best_pair = {}
    for c in ww:                                                         # one candidate per wall pair: several items on the same two planes share the plane
        k = tuple(c["meta"]["walls"])                                    # error (not independent) and must not be counted as independent evidence
        if k not in best_pair or c["priority"] > best_pair[k]["priority"]:
            best_pair[k] = c
    ww = sorted(best_pair.values(), key=lambda c: -c["priority"])[:mpt["wall_wall"]]
    cands += ww

    # --- corner pairs ---------------------------------------------------------------------------------------------------
    corners = []
    for H_ in [h for h in (floor, ceiling) if h is not None]:
        for i in range(len(V)):
            for j in range(i + 1, len(V)):
                a, b = V[i], V[j]
                ca = float(a.n @ b.n)
                if abs(ca) > math.cos(math.radians(75)):          # need ~perpendicular walls (75..105 deg)
                    continue
                A = np.stack([a.n, b.n])
                xy = np.linalg.solve(A, np.array([a.rho, b.rho]))
                za, na_ = local_offset_h(P, H_, xy, radius=0.7, min_n=15)
                if za is None:
                    continue
                if not (a.t_range[0] - 0.4 <= xy @ a.t <= a.t_range[1] + 0.4 and b.t_range[0] - 0.4 <= xy @ b.t <= b.t_range[1] + 0.4):
                    continue
                # wall support near the corner (within 0.5 m horizontally, near the floor/ceiling level)
                sup = []
                for w in (a, b):
                    q = P[w.idx]
                    m = (np.linalg.norm(q[:, :2] - xy, axis=1) < 0.6) & (np.abs(q[:, 2] - za) < 0.9)
                    sup.append(int(m.sum()))
                if min(sup) < 40:
                    continue
                sig = math.sqrt(a.sigma_m ** 2 + b.sigma_m ** 2 + H_.sigma_m ** 2)
                corners.append({"xyz": np.r_[xy, za], "walls": (a.id, b.id), "level": H_.role, "sigma": sig, "support": sup, "ids": (i, j)})
    # dedupe corners
    ded = []
    for c in sorted(corners, key=lambda c: -min(c["support"])):
        if all(np.linalg.norm(c["xyz"] - d["xyz"]) > 0.4 for d in ded):
            ded.append(c)
    cp = []
    for i in range(len(ded)):
        for j in range(i + 1, len(ded)):
            ci, cj = ded[i], ded[j]
            d = ci["xyz"] - cj["xyz"]
            dist = float(np.linalg.norm(d))
            if dist < 1.5:
                continue
            same_level = ci["level"] == cj["level"]
            shared = set(ci["walls"]) & set(cj["walls"])
            vertical = (not same_level) and abs(d[2]) / dist > 0.9
            if not ((same_level and shared) or vertical):
                continue
            sig = math.sqrt(ci["sigma"] ** 2 + cj["sigma"] ** 2)
            what = ("墙角到墙角的高度（同一竖直墙角线上，地面墙角点到天花板墙角点）" if vertical else
                    "同一面墙脚线上两个墙角之间的距离（沿墙与地面的交线，量到墙面与地面相交处，不是踢脚线上沿）")
            where = "图中 A、B 两个墙角（红/蓝圈）；从墙角点 A 到墙角点 B，直线或贴墙脚拉直，读 3 次"
            cp.append(_cand("", "corner_pair", ci["xyz"], cj["xyz"], "plane_corner", sig, "none", what, where, None,
                            {"walls": sorted(set(ci["walls"]) | set(cj["walls"])), "levels": [ci["level"], cj["level"]]},
                            priority=dist * 10 + (5 if vertical else 0)))
    # keep diverse: prefer long, vary direction
    chosen = []
    for c in sorted(cp, key=lambda c: -c["priority"]):
        d = np.asarray(c["b"]) - np.asarray(c["a"]); d /= np.linalg.norm(d)
        if all(abs(float(d @ ((np.asarray(o["b"]) - np.asarray(o["a"])) / np.linalg.norm(np.asarray(o["b"]) - np.asarray(o["a"]))))) < 0.97 or
               np.linalg.norm((np.asarray(c["a"]) + np.asarray(c["b"])) / 2 - (np.asarray(o["a"]) + np.asarray(o["b"])) / 2) > 1.0 for o in chosen):
            chosen.append(c)
        if len(chosen) >= mpt["corner_pair"]:
            break
    cands += chosen

    # --- table / shelf edges -------------------------------------------------------------------------------------------
    for tb in tables[:3]:
        c0, u, v, u0, u1, v0, v1 = tb.rect
        fill = tb.fill
        if (u1 - u0) < 0.4:
            continue
        z = float(tb.z)
        for nm, (lo, hi, ax_, cross) in (("长边", (u0, u1, u, 0.5 * (v0 + v1))), ("短边", (v0, v1, v, 0.5 * (u0 + u1)))):
            if hi - lo < 0.3:
                continue
            if ax_ is u:
                pa, pb = c0 + lo * u + cross * v, c0 + hi * u + cross * v
            else:
                pa, pb = c0 + lo * v + cross * u, c0 + hi * v + cross * u
            cands.append(_cand("", "table_edge", np.r_[pa, z], np.r_[pb, z], "edge_candidate", None, "proximity",
                               f"台面/架板上表面的{nm}（外边缘到外边缘，卷尺贴着边量；不含包边/圆角以外的部分）",
                               "图中标记的桌面/架板；A、B 在两条对边中点。控制台里在同样的两个外边缘中点各点一次，系统会自动关联", None,
                               {"table_plane": tb.id or "tab", "fill_ratio": round(fill, 2), "edge": nm}, priority=tb.area_m2 * (2 if nm == "长边" else 1)))
    cap = mpt["table_edge"]
    te = sorted([c for c in cands if c["type"] == "table_edge"], key=lambda c: -c["priority"])[:cap]
    cands = [c for c in cands if c["type"] != "table_edge"] + te

    # --- tile grid -----------------------------------------------------------------------------------------------------
    tile = detect_tiles(P, C, floor) if floor is not None else {"detected": False, "reason": "no floor plane"}
    info["tile_grid"] = {k: v for k, v in tile.items() if k not in ("candidates",)}
    for t in tile.get("candidates", [])[:mpt["tile_span"]]:
        cands.append(t)

    # ids ------------------------------------------------------------------------------------------------------------------
    pref = {"height": "H", "wall_wall": "W", "corner_pair": "C", "table_edge": "T", "tile_span": "G"}
    cnt = {}
    for c in cands:
        cnt[c["type"]] = cnt.get(c["type"], 0) + 1
        c["id"] = f"{pref[c['type']]}{cnt[c['type']]}"
    for h_ in (floor, ceiling):
        if h_ is not None:
            h_.id = "F" if h_.role == "floor" else "C"
    for k, tb in enumerate(tables):
        tb.id = f"tab{k + 1}"
    return {"candidates": cands, "floor": floor, "ceiling": ceiling, "walls": V, "tables": tables, "info": info}


def local_offset_v_dir(P, pl: Plane, navg, tdir, t, z, radius=0.35, min_n=30):
    pp = P[pl.idx]
    tz = np.stack([pp[:, :2] @ tdir, pp[:, 2]], 1)
    m = np.linalg.norm(tz - np.array([t, z]), axis=1) <= radius
    if m.sum() < min_n:
        return None, int(m.sum())
    return float(np.median(pp[m, :2] @ navg)), int(m.sum())


# ============================================================================================================== tile grid
def detect_tiles(P, C, floor: Optional[Plane], px=0.01, min_period=0.15, max_period=1.2) -> dict:
    """Regular grout-line grid on the floor: colour image of the floor (1 cm px), orientation from gradient structure, period from the
    autocorrelation of the projected grout profile.  Reports ``detected: False`` unless the periodicity is significant in BOTH axes."""
    from scipy import ndimage
    res = {"detected": False, "candidates": []}
    if floor is None or floor.n_pts < 3000:
        res["reason"] = "floor too small"
        return res
    q = P[floor.idx]
    g = C[floor.idx].astype(np.float32) @ np.array([0.299, 0.587, 0.114], np.float32)
    mn = q[:, :2].min(0)
    ij = np.floor((q[:, :2] - mn) / px).astype(int)
    W, H = ij.max(0) + 1
    if W * H > 60_000_000:
        res["reason"] = "floor raster too large"
        return res
    s = np.zeros((W, H), np.float32); n = np.zeros((W, H), np.float32)
    np.add.at(s, (ij[:, 0], ij[:, 1]), g); np.add.at(n, (ij[:, 0], ij[:, 1]), 1)
    img = np.where(n > 0, s / np.maximum(n, 1), np.nan)
    mask = ndimage.binary_closing(n > 0, iterations=2)
    # fill by nearest
    idx = ndimage.distance_transform_edt(np.isnan(img), return_distances=False, return_indices=True)
    img = img[tuple(idx)]
    sm = ndimage.gaussian_filter(img, 2.0)
    hp = img - ndimage.gaussian_filter(img, 12.0)                    # grout lines = thin dark/bright ridges
    gx, gy = ndimage.sobel(sm, 0), ndimage.sobel(sm, 1)
    w = mask & (np.hypot(gx, gy) > np.percentile(np.hypot(gx, gy)[mask], 60))
    ang = np.arctan2(gy[w], gx[w]) % (math.pi / 2)                    # grid is 90-degree periodic
    if len(ang) < 5000:
        res["reason"] = "too little floor texture"
        return res
    hist, ed = np.histogram(ang, bins=90, range=(0, math.pi / 2), weights=np.hypot(gx[w], gy[w]))
    k = int(np.argmax(np.convolve(np.r_[hist[-2:], hist, hist[:2]], np.ones(5) / 5, "same")[2:-2]))
    theta = 0.5 * (ed[k] + ed[k + 1])
    peak_ratio = float(hist[k] / max(np.median(hist), 1e-9))
    res["orientation_peak_ratio"] = round(peak_ratio, 2)
    if peak_ratio < 2.5:
        res.update(reason="no dominant 0/90 degree orientation of floor texture (no regular grid)")
        return res
    c, s_ = math.cos(theta), math.sin(theta)
    X, Y = np.meshgrid(np.arange(W), np.arange(H), indexing="ij")
    out = {}
    for name, (dx, dy) in {"u": (c, s_), "v": (-s_, c)}.items():
        coord = (X * dx + Y * dy)[mask] * px
        val = np.abs(hp[mask])
        bins = np.arange(coord.min(), coord.max() + px, px)
        pr, _ = np.histogram(coord, bins=bins, weights=val)
        pc, _ = np.histogram(coord, bins=bins)
        prof = np.where(pc > 20, pr / np.maximum(pc, 1), 0.0)
        prof = prof - ndimage.uniform_filter1d(prof, 61)
        ac = np.correlate(prof, prof, "full")[len(prof) - 1:]
        ac /= max(ac[0], 1e-9)
        lo, hi = int(min_period / px), min(int(max_period / px), len(ac) - 2)
        if hi <= lo + 3:
            res["reason"] = "floor too small for periodicity"
            return res
        seg = ac[lo:hi]
        kk = int(np.argmax(seg)) + lo
        out[name] = {"period_m": kk * px, "ac_peak": float(ac[kk]), "n_bins": int(len(prof))}
    res["axes"] = {k: {"ac_peak": round(v["ac_peak"], 2)} for k, v in out.items()}
    if min(v["ac_peak"] for v in out.values()) < 0.35:
        res["reason"] = "grid periodicity not significant in both axes (autocorrelation peak < 0.35)"
        return res
    # grid detected: candidate = span of K tiles along one axis between two grout lines (tool-estimated, tile pitch itself NOT shown)
    res["detected"] = True
    res["note"] = "periodic floor texture found; the span candidates are grout-line pairs K tiles apart (tool estimate, edge sigma applies)"
    zf = float(floor.z)
    cen = np.median(q[:, :2], 0)
    for name, (dx, dy) in {"u": (c, s_), "v": (-s_, c)}.items():
        per = out[name]["period_m"]
        K = max(2, int(round(3.0 / per)))
        d = np.array([dx, dy])
        a = cen - d * (K * per / 2); b = cen + d * (K * per / 2)
        res["candidates"].append(_cand("", "tile_span", np.r_[a, zf], np.r_[b, zf], "grid_line", None, "none",
                                       f"从图中标记 A 的那条砖缝到 B 的那条砖缝，数 {K} 块砖，量总长（缝中心到缝中心，读 3 次，同时记下实际块数）",
                                       "A、B 在两条平行的砖缝上；以砖缝中线为准", None, {"tiles_K": K, "axis": name}, priority=5.0))
    return res


# ============================================================================================================== rendering
def render_sheet_images(P, N, C, found, out_dir, log=print):
    out_dir = Path(out_dir)
    img_dir = out_dir / "img"
    img_dir.mkdir(parents=True, exist_ok=True)
    floor, ceiling = found["floor"], found["ceiling"]
    zlo = (floor.z + 0.12) if floor is not None else float(np.percentile(P[:, 2], 3))
    zhi = (ceiling.z - 0.12) if ceiling is not None else float(np.percentile(P[:, 2], 99))
    keep = (P[:, 2] > zlo - 0.05) & (P[:, 2] < zhi)
    cut = P[keep]; cutc = C[keep]
    top, side_x, side_y = viz.View("top"), viz.View("side_x"), viz.View("side_y")
    obl = viz.View("oblique", viz.oblique_basis(35, 42))
    cands = found["candidates"]
    files = {}
    files["overview_top"] = viz.overview(cut, cutc, top, cands, img_dir / "overview_top.jpg",
                                         "俯视总览（天花板已去掉）· 编号 = 候选测量项；A/B 两端见各项详图；图中不含任何地图长度数值", px_m=0.03)
    files["overview_oblique"] = viz.overview(cut, cutc, obl, cands, img_dir / "overview_oblique.jpg", "斜视总览（天花板已去掉）", px_m=0.03)
    sx = viz.overview(P, C, side_x, [c for c in cands if c["type"] in ("height",)], img_dir / "overview_side.jpg", "侧视总览（沿 x 方向看，高度类候选）", px_m=0.03)
    files["overview_side"] = sx
    mm_img, mm_ext = viz.render(cut, cutc, top, px_m=0.06, max_px=500)
    minimap = (mm_img, mm_ext, top)
    for c in cands:
        a, b = np.asarray(c["a"]), np.asarray(c["b"])
        mid = (a + b) / 2
        L = float(np.linalg.norm(b - a))
        specs = []
        if c["type"] == "height":
            hv = max(L / 2 + 0.5, 0.9)
            slab_y = ((0, 1, 0), mid[1] - 0.35, mid[1] + 0.35)
            slab_x = ((1, 0, 0), mid[0] - 0.35, mid[0] + 0.35)
            specs = [dict(view=side_x, center=mid, half=(1.6, hv), slab=slab_y, title="侧视（沿 x，切片 0.7 m）"),
                     dict(view=side_y, center=mid, half=(1.6, hv), slab=slab_x, title="侧视（沿 y，切片 0.7 m）")]
        elif c["type"] == "wall_wall":
            hu = L / 2 + 0.9
            specs = [dict(view=top, center=mid, half=(hu, hu), slab=((0, 0, 1), mid[2] - 0.4, mid[2] + 0.4), title="俯视（该高度 0.8 m 切片）"),
                     dict(view=obl, center=mid, half=(hu, hu * 0.8), slab=((0, 0, 1), -9, mid[2] + 1.0), title="斜视")]
        elif c["type"] == "corner_pair":
            hu = L / 2 + 0.8 if abs(b[2] - a[2]) / L < 0.5 else 1.2
            if abs(b[2] - a[2]) / L > 0.9:
                specs = [dict(view=side_x, center=mid, half=(1.4, L / 2 + 0.5), slab=((0, 1, 0), mid[1] - 0.6, mid[1] + 0.6), title="侧视（沿 x）"),
                         dict(view=side_y, center=mid, half=(1.4, L / 2 + 0.5), slab=((1, 0, 0), mid[0] - 0.6, mid[0] + 0.6), title="侧视（沿 y）")]
            else:
                specs = [dict(view=top, center=mid, half=(hu, min(hu, 3.0) if hu < 3 else 2.5), slab=((0, 0, 1), min(a[2], b[2]) + 0.05, min(a[2], b[2]) + 0.7), title="俯视（地面以上 5–70 cm 切片）"),
                         dict(view=obl, center=a, half=(1.1, 0.9), slab=((0, 0, 1), -9, a[2] + 1.3), title="墙角 A 斜视"),
                         dict(view=obl, center=b, half=(1.1, 0.9), slab=((0, 0, 1), -9, b[2] + 1.3), title="墙角 B 斜视")]
        elif c["type"] in ("table_edge", "tile_span"):
            hu = max(L / 2 + 0.6, 1.0)
            specs = [dict(view=top, center=mid, half=(hu, hu), slab=((0, 0, 1), -9, mid[2] + 0.5), title="俯视（桌/地面）"),
                     dict(view=obl, center=mid, half=(hu, hu * 0.8), slab=((0, 0, 1), -9, mid[2] + 1.1), title="斜视")]
        f = img_dir / f"cand_{c['id']}.jpg"
        viz.panels(P, C, c, specs, f, f"{c['id']} · {TYPE_NAMES[c['type']]}（A 红圈 / B 蓝圈；黄虚线=测量方向）", minimap=minimap)
        files[c["id"]] = f
    return files


# ============================================================================================================== sheet writer
def _b64(path):
    return base64.b64encode(Path(path).read_bytes()).decode()


def candidate_public(c) -> dict:
    """What goes to candidates.json (no map-derived length).  Coordinates are VIO world (z up)."""
    return {k: c[k] for k in ("id", "type", "a", "b", "endpoint_kind", "sigma_d_m", "link_mode", "what", "where", "direction", "meta")}


GUIDE_CN = [
    "现在没有任何真实参考：本表是<b>空白表</b>，评估状态 = <b>NOT EVALUATED – no independent reference</b>。只有在您用<b>真实仪器</b>量出数值并填写不确定度后，才会产生参考。",
    "<b>只有场景自采集那天起没有变动过</b>（家具、门、架子、桌子都没动）才可以量；有任何变动请在该项标“无法测量/场景已变”，不要凑数。",
    "<b>不要估计</b>：目测、步测、“大概 3 米”、“标准门宽”、铭牌/说明书尺寸都不能填；这些会被工具直接判为 D 级拒收。",
    "每项用激光测距仪（最好）或钢卷尺<b>各读 3 次</b>，取平均，填入“实测值”；“不确定度 u (1σ)”填<b>您的总不确定度，单位永远是毫米 mm</b>（仪器标称精度、对点/读数误差合成；例如激光在墙上约 2–3 mm，卷尺 3 m 以内约 3–5 mm，每次落点不确定再加几毫米）。<b>不写 u 的项会被拒收。</b>",
    "图上只用来<b>找到位置</b>，图中和表中都不给地图长度，请不要先去比较地图；先量真实世界。",
    "仪器栏写明型号（如 “Bosch GLM 50-27 激光测距仪”、“Stanley 5 m 钢卷尺”），日期写测量当天，测量人写姓名。",
    "完成后把填好的 CSV（或 YAML）交给 <code>absacc retro-import</code>；工具会校验、并把条目关联到控制台中您已做的测量。",
]


def write_sheet(run_dir, found, out_dir, img_files, run_name, cloud_info, log=print) -> dict:
    out_dir = Path(out_dir)
    cands = found["candidates"]
    pub = [candidate_public(c) for c in cands]
    meta = {"tool": SHEET_VERSION, "run": run_name, "generated": time.strftime("%Y-%m-%dT%H:%M:%S"), "reference_status": REF_STATUS,
            "cloud": cloud_info, "counts": {t: sum(1 for c in cands if c["type"] == t) for t in TYPE_NAMES}, "n_candidates": len(cands),
            "info": found["info"], "units": "metres, VIO world frame, z up",
            "note": "candidate coordinates are locations, not measurements. Map-derived lengths are intentionally not stored/printed in the sheet."}
    (out_dir / "candidates.json").write_text(json.dumps({"meta": meta, "candidates": pub}, indent=1, ensure_ascii=False))
    # CSV (UTF-8 with BOM so Excel shows Chinese) ------------------------------------------------------------------------
    with open(out_dir / "measurement_sheet.csv", "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        for c in cands:
            a, b = c["a"], c["b"]
            w.writerow({"id": c["id"], "type": c["type"], "what_to_measure": re.sub(r"\s+", " ", c["what"]), "where_hint": c["where"],
                        "a_x": a[0], "a_y": a[1], "a_z": a[2], "b_x": b[0], "b_y": b[1], "b_z": b[2], "unit": "mm",
                        "status": "BLANK – not measured; NOT EVALUATED – no independent reference"})
    # HTML -------------------------------------------------------------------------------------------------------------------
    H = ["<!doctype html><html lang='zh'><head><meta charset='utf-8'><title>Retro measurement sheet</title><style>",
         "body{font-family:'Noto Sans CJK SC','Microsoft YaHei',sans-serif;max-width:1050px;margin:auto;padding:8px;color:#111}",
         ".warn{border:3px solid #b00;background:#fff0f0;padding:8px 12px;margin:10px 0;font-size:15px}",
         "table{border-collapse:collapse;width:100%}td,th{border:1px solid #444;padding:4px 6px;font-size:13px;vertical-align:top}",
         ".card{page-break-inside:avoid;border:1px solid #222;margin:14px 0;padding:8px}.card h3{margin:2px 0}",
         ".blank{display:inline-block;min-width:110px;border-bottom:1px solid #000;height:18px}.big{min-width:180px}",
         "img{max-width:100%}.mono{font-family:monospace;font-size:12px}@media print{.card{break-inside:avoid}body{max-width:none}}",
         "</style></head><body>"]
    H.append(f"<h1>回溯测量表（Retro measurement sheet）— {html.escape(run_name)}</h1>")
    H.append(f"<div class='warn'><b>状态：{html.escape(REF_STATUS)}</b><br>本表给出“可以在真实房间里量”的候选位置；<b>没有显示任何地图长度，也没有任何真实参考</b>。"
             "必须等您用真实仪器量完并通过 <code>absacc retro-import</code> 校验后，才可能得到绝对尺度结论（INDICATIVE 或 EVALUATED，取决于条数与方向）。"
             "在此之前所有精度类问题的答案都是 NOT EVALUATED。下一次真机采集仍然需要按完整/简易采集方案做，本表只是对已有数据的补救。</div>")
    H.append("<h2>怎么用</h2><ol>" + "".join(f"<li>{g}</li>" for g in GUIDE_CN) + "</ol>")
    H.append(f"<p>生成：{meta['generated']} · {SHEET_VERSION} · 坐标为 VIO 世界系（米，z 向上）· 候选共 {len(cands)} 项："
             + "，".join(f"{TYPE_NAMES[t]} {n}" for t, n in meta["counts"].items() if n) + "</p>")
    for k, ttl in (("overview_top", "俯视总览"), ("overview_oblique", "斜视总览"), ("overview_side", "侧视总览")):
        if k in img_files:
            H.append(f"<h3>{ttl}</h3><img src='data:image/jpeg;base64,{_b64(img_files[k])}'>")
    H.append("<h2>汇总表（空白，手填）</h2><table><tr><th>编号</th><th>类型</th><th>量什么</th><th>实测值</th><th>单位</th><th>u (1σ) <b>mm</b></th><th>仪器</th><th>日期</th><th>测量人</th><th>场景未变</th></tr>")
    for c in cands:
        H.append(f"<tr><td><b>{c['id']}</b></td><td>{TYPE_NAMES[c['type']]}</td><td>{html.escape(c['what'])}</td><td><span class='blank'></span></td><td>mm / m</td>"
                 "<td><span class='blank'></span></td><td><span class='blank'></span></td><td><span class='blank'></span></td><td><span class='blank'></span></td><td>☐ 是 ☐ 否</td></tr>")
    H.append("</table>")
    if not cands:
        H.append("<div class='warn'><b>没有找到适合回溯测量的候选</b>（这张地图里没有可靠的地面/天花板/成对墙面/桌面）。不要为凑数而臆造；请在下次采集时按简易/完整方案放置可量取的目标。</div>")
    H.append("<h2>逐项说明</h2>")
    for c in cands:
        H.append(f"<div class='card'><h3>{c['id']} · {TYPE_NAMES[c['type']]}</h3>")
        H.append(f"<p><b>量什么：</b>{html.escape(c['what'])}<br><b>在哪里：</b>{html.escape(c['where'])}<br>"
                 f"<span class='mono'>候选坐标 A = ({c['a'][0]:.3f}, {c['a'][1]:.3f}, {c['a'][2]:.3f}) · B = ({c['b'][0]:.3f}, {c['b'][1]:.3f}, {c['b'][2]:.3f}) （VIO 世界系，米；位置提示，非测量值）</span></p>")
        if c["id"] in img_files:
            H.append(f"<img src='data:image/jpeg;base64,{_b64(img_files[c['id']])}'>")
        H.append("<table><tr><td>实测值 ± 不确定度 u(1σ，毫米)：<span class='blank big'></span> ± <span class='blank'></span> mm　　3 次读数：<span class='blank'></span> <span class='blank'></span> <span class='blank'></span></td></tr>"
                 "<tr><td>仪器（型号/序列号）：<span class='blank big'></span>　日期：<span class='blank'></span>　测量人：<span class='blank'></span>　"
                 "场景自采集后未变动：☐ 是　☐ 否/无法测量　　控制台测量 id（若已在控制台点选）：<span class='blank'></span></td></tr></table></div>")
    H.append("</body></html>")
    (out_dir / "measurement_sheet.html").write_text("\n".join(H), encoding="utf-8")
    (out_dir / "README_NOT_EVALUATED.txt").write_text(
        f"{REF_STATUS}\n\nThis folder is a BLANK measurement form generated by {SHEET_VERSION} from map '{run_name}'. No reference value exists until a person measures\n"
        "the items with a real instrument, states a 1-sigma uncertainty and the file is imported with `absacc retro-import`. Map-derived lengths are intentionally not shown.\n"
        "Wait for the next real-device round / the physical retro-measurement; never replace measurements with estimates.\n", encoding="utf-8")
    return meta


def retro_sheet(run_dir, out_dir=None, log=print) -> dict:
    """Entry point.  Returns a summary dict {out_dir, counts, files, reference_status}."""
    run_dir = Path(run_dir)
    out_dir = Path(out_dir) if out_dir else run_dir / "retro_sheet"
    out_dir.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    P, N, C, info = load_cloud(run_dir)
    found = find_candidates(P, N, C, log=log)
    imgs = render_sheet_images(P, N, C, found, out_dir, log=log)
    rn = run_dir.name
    meta = write_sheet(run_dir, found, out_dir, imgs, rn, info, log=log)
    meta["seconds"] = round(time.time() - t0, 1)
    meta["out_dir"] = str(out_dir)
    meta["files"] = sorted(str(p.relative_to(out_dir)) for p in out_dir.rglob("*") if p.is_file())
    return meta


# ============================================================================================================== import
_YES = {"yes", "y", "true", "1", "是", "✓", "√", "x", "ok", "unchanged", "未变"}
_NO = {"no", "n", "false", "0", "否", "无法测量", "已变", "changed", "cannot"}
_UNIT = {"mm": 1e-3, "cm": 1e-2, "m": 1.0, "米": 1.0, "毫米": 1e-3, "厘米": 1e-2}


def _fnum(x):
    try:
        s = str(x).strip().replace(",", ".") if x is not None else ""
        return float(s) if s != "" else None
    except ValueError:
        return None


def read_filled(path) -> list:
    p = Path(path)
    if p.suffix.lower() in (".yaml", ".yml", ".json"):
        if p.suffix.lower() == ".json":
            d = json.loads(p.read_text())
        else:
            import yaml
            d = yaml.safe_load(p.read_text())
        rows = d.get("items", d) if isinstance(d, dict) else d
        return [dict(r) for r in rows]
    with open(p, newline="", encoding="utf-8-sig") as f:
        return [dict(r) for r in csv.DictReader(f)]


def link_to_measurements(a, b, measurements, tol=LINK_TOL_M):
    """Nearest console measurement whose two endpoints are both within ``tol`` of the candidate (either order) -> (measurement|None, score)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    best, bs = None, None
    for m in measurements or []:
        try:
            ma, mb = np.asarray(m["a"], float), np.asarray(m["b"], float)
        except Exception:
            continue
        s1 = max(np.linalg.norm(ma - a), np.linalg.norm(mb - b))
        s2 = max(np.linalg.norm(ma - b), np.linalg.norm(mb - a))
        s = min(s1, s2)
        if s <= tol and (bs is None or s < bs):
            best, bs = m, s
    return best, bs


def import_filled(filled, run_dir, sheet_dir=None, out=None, tol=LINK_TOL_M) -> dict:
    """Filled sheet -> reference.yaml (validated with abs_ref.validate_item) + import report.  Never invents values."""
    import yaml
    run_dir = Path(run_dir)
    rows = read_filled(filled)
    cand_by_id = {}
    for sd in [Path(sheet_dir)] if sheet_dir else [Path(filled).parent, run_dir / "retro_sheet"]:
        cj = sd / "candidates.json"
        if cj.exists():
            cand_by_id = {c["id"]: c for c in json.loads(cj.read_text())["candidates"]}
            break
    mfile = run_dir / "measurements.json"
    meas = json.loads(mfile.read_text()) if mfile.exists() else []
    meas_by_id = {str(m.get("id")): m for m in meas}
    dataset = ""
    rj = run_dir / "run.json"
    if rj.exists():
        dataset = json.loads(rj.read_text()).get("dataset_id", "")
    dataset = dataset or run_dir.name
    items, report = [], {"rows": len(rows), "skipped_blank": [], "items": []}
    for r in rows:
        cid = str(r.get("id", "")).strip()
        if not cid:
            continue
        c = cand_by_id.get(cid)
        val_raw = r.get("measured_value", r.get("value"))
        if val_raw in (None, "") or str(val_raw).strip() == "":
            rd = [_fnum(r.get(k)) for k in ("reading_1", "reading_2", "reading_3")]          # optional raw readings (same unit): mean is used
            rd = [x for x in rd if x is not None]
            if rd:
                val_raw = float(np.mean(rd))
        if val_raw in (None, "") or str(val_raw).strip() == "":
            report["skipped_blank"].append(cid)
            continue
        unit = str(r.get("unit", "") or "mm").strip().lower()
        fac = _UNIT.get(unit, None)
        problems = []
        if fac is None:
            problems.append(f"unknown unit '{unit}' (use mm|cm|m)")
            fac = 1.0
        val = _fnum(val_raw)
        # the uncertainty is ALWAYS in millimetres (column u_1sigma_mm; legacy `u_1sigma` is read as mm too); `u_m` is metres
        u_mm = _fnum(r.get("u_1sigma_mm", r.get("u_1sigma")))
        u = u_mm / 1e3 if u_mm is not None else _fnum(r.get("u_m", r.get("u")))
        if u_mm is not None:
            fac_u = 1.0
        # a number written with words (about/约/~) is not parsed -> value None -> rejected; keep the text in notes
        gname = str(r.get("grade", "") or "A").strip().upper()
        sc = str(r.get("scene_unchanged", "") or "").strip().lower()
        notes = str(r.get("notes", "") or "")
        if str(val_raw).strip() and val is None:
            notes += f" [raw value text: {val_raw!r}]"
        if u is not None and u_mm is not None and u_mm < 0.5:
            problems.append(f"u_1sigma_mm = {u_mm} mm is implausibly small for a hand-held instrument (the column is in MILLIMETRES: unit mix-up?) -> rejected")
            u = None
        scene_ok = sc in _YES
        if not scene_ok:
            problems.append("scene_unchanged not confirmed as yes -> retro measurement cannot be trusted (grade D)" if sc not in _NO else
                            "operator states the scene changed / not measurable -> not a valid retro reference (grade D)")
        from .abs_ref import ITEM_TYPES
        rtype = str(r.get("type", "") or "").strip()
        itype = ("known_object" if (c or {}).get("type") in ("table_edge", "tile_span") else "distance_points") if c else (rtype if rtype in ITEM_TYPES else "distance_points")
        d = {"id": cid, "type": itype,
             "value": None if val is None else val * fac, "u": u,
             "grade": "D" if not scene_ok or fac is None else gname,
             "instrument": str(r.get("instrument", "") or ""), "by": str(r.get("measurer", r.get("by", "")) or ""),
             "when": str(r.get("measured_date", r.get("when", "")) or ""), "notes": (notes + " ; retro-sheet " + SHEET_VERSION).strip(" ;")}
        params = {"retro": True, "candidate_type": (c or {}).get("type"), "endpoint_kind": (c or {}).get("endpoint_kind")}
        a = b = None
        if c:
            a, b = c["a"], c["b"]
        elif all(_fnum(r.get(k)) is not None for k in ("a_x", "a_y", "a_z", "b_x", "b_y", "b_z")):
            a = [_fnum(r[k]) for k in ("a_x", "a_y", "a_z")]; b = [_fnum(r[k]) for k in ("b_x", "b_y", "b_z")]
            c = {"endpoint_kind": "unknown", "sigma_d_m": None, "link_mode": "none", "type": r.get("type")}
        link = None
        mid = str(r.get("console_measurement_id", r.get("measurement_id", "")) or "").strip()
        if mid and mid in meas_by_id:
            link = ("id", meas_by_id[mid], 0.0)
        elif mid:
            problems.append(f"console_measurement_id '{mid}' not found in measurements.json")
        elif c is None and (str(r.get("console_label", "") or cid).strip().lower() in
                            {str(m.get("label", "")).strip().lower() for m in meas}):
            lab = str(r.get("console_label", "") or cid).strip().lower()
            cm = [m for m in meas if str(m.get("label", "")).strip().lower() == lab]
            if len(cm) == 1:
                link = ("label", cm[0], 0.0)
        elif c and c.get("link_mode") == "proximity" and a is not None:
            m, s = link_to_measurements(a, b, meas, tol)
            if m is not None:
                link = ("proximity", m, s)
        if link:
            how, m, s = link
            params.update(a=m["a"], b=m["b"], measurement_id=str(m["id"]), endpoint_source="console_measurement", link=how, link_score_m=None if s is None else round(float(s), 4),
                          pick_source=m.get("pick_source"), link_mode="live")
        elif a is not None and (c or {}).get("link_mode") == "proximity":
            # table/shelf edges are tool estimates that a person must confirm: no console pick -> no map endpoints -> not evaluated
            params.update(candidate_a=a, candidate_b=b, endpoint_source="awaiting_console_pick", link_mode="proximity")
            problems.append("awaiting console pick: pick the same two edge points in the console and label them with the item id (or give console_measurement_id)")
            a = b = None
        elif a is not None:
            params.update(a=a, b=b, endpoint_source="tool_candidate", link_mode=(c or {}).get("link_mode", "none"))
            if (c or {}).get("sigma_d_m") is not None:
                params["sigma_d_m"] = c["sigma_d_m"]
            elif (c or {}).get("endpoint_kind") in ("edge_candidate", "grid_line"):
                params["sigma_d_m"] = math.sqrt(2) * EDGE_SIGMA_M
        d["params"] = params
        if (c or {}).get("type") == "tile_span":
            problems.append("tile_span: map side is a tool-estimated grid span; treat as indicative item")
        item = validate_item(_item_from_dict(d, len(items)))
        item.problems = problems + item.problems
        if not scene_ok:
            item.usable = False
            item.eff_grade = "D"
        if a is None and not link:
            item.usable = False
            item.problems.append("no map endpoints (candidate id unknown and no coordinates / console measurement)")
        items.append(item)
        report["items"].append({"id": cid, "usable": item.usable, "claimed_grade": gname, "effective_grade": item.eff_grade, "problems": item.problems,
                                "endpoint_source": params.get("endpoint_source"), "linked_measurement": params.get("measurement_id")})
    ref = {"dataset_id": dataset, "created": time.strftime("%Y-%m-%dT%H:%M:%S"), "operator": "", "source": "retro-import " + SHEET_VERSION,
           "note": "RETRO reference: measured on an existing, unchanged scene after the capture. Only items with real instrument readings + 1-sigma are usable; others are kept as rejected.",
           "items": [{k: v for k, v in dict(id=i.id, type=i.type, value=i.value, u=i.u, grade=i.grade, instrument=i.instrument, by=i.by, when=i.when,
                                            notes=i.notes, params=i.params).items() if v not in (None, "")} for i in items]}
    out = Path(out) if out else run_dir / "reference.yaml"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(ref, allow_unicode=True, sort_keys=False))
    rs = load_reference(out)
    report["reference_file"] = str(out)
    report["check"] = check_report(rs)
    report["n_usable"] = len(rs.usable)
    report["verdict"] = report["check"]["verdict"]
    return report


# ============================================================================================================== printable marker sheets (simple plan)
PAPER_MM = {"A4": (210.0, 297.0), "A3": (297.0, 420.0)}
MARKER_MM = {"A4": 120.0, "A3": 200.0}          # nominal black outer square; the printed size MUST be measured (printers scale)
DPI = 300


def _pil_font(size):
    from PIL import ImageFont
    from matplotlib import font_manager as fm
    for fam in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Droid Sans Fallback", "AR PL UMing CN", "DejaVu Sans"):
        try:
            return ImageFont.truetype(fm.findfont(fm.FontProperties(family=fam), fallback_to_default=False), size)
        except Exception:
            continue
    return ImageFont.load_default()


def make_marker_sheets(out_dir, paper="A4", ids=(0, 1, 2, 3), dictionary="DICT_4X4_50") -> dict:
    """Print-ready sheets (300 dpi PNG + one PDF): one ArUco marker per page, large white quiet zone, a 100 mm print-scale check bar.
    The black outer square is the pick target in the console AND (optionally) a fiducial of known size once its printed edge was MEASURED."""
    import cv2
    from PIL import Image, ImageDraw
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    W_mm, H_mm = PAPER_MM[paper]
    Wp, Hp = int(round(W_mm / 25.4 * DPI)), int(round(H_mm / 25.4 * DPI))
    cells = 6
    k = int(round(MARKER_MM[paper] / 25.4 * DPI / cells))
    msz = cells * k
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    pages, files = [], []
    for mid in ids:
        mk = cv2.aruco.drawMarker(d, int(mid), msz, borderBits=1)
        im = Image.new("L", (Wp, Hp), 255)
        x0, y0 = (Wp - msz) // 2, int(Hp * 0.06)
        im.paste(Image.fromarray(mk), (x0, y0))
        dr = ImageDraw.Draw(im)
        # target plus-sign: THIS is the baseline end point (laser spot / tape end / console pick), not the marker pattern
        cy = y0 + msz + int(0.30 * msz)
        cx = Wp // 2
        arm, th = int(0.22 * msz), max(int(0.11 * msz), 6)
        dr.rectangle([cx - arm, cy - th // 2, cx + arm, cy + th // 2], fill=0)
        dr.rectangle([cx - th // 2, cy - arm, cx + th // 2, cy + arm], fill=0)
        sc = 0.9
        f1, f2 = _pil_font(int(DPI * 0.27)), _pil_font(int(DPI * 0.15))
        y = cy + arm + int(DPI * 0.12)
        dr.text((Wp // 2, y), f"{dictionary}  id {mid}   ·   十字靶心 = 测量端点 (target = plus centre)", fill=0, font=f2, anchor="ma")
        y += int(DPI * 0.28 * sc)
        dr.text((Wp // 2, y), f"{paper} · 请按 100 % 实际大小打印，不要“适应页面”  /  Print at 100 %, do not 'fit to page'", fill=0, font=f2, anchor="ma")
        y += int(DPI * 0.30 * sc)
        bar = int(round(100.0 / 25.4 * DPI))
        bx = (Wp - bar) // 2
        dr.rectangle([bx, y, bx + bar, y + int(DPI * 0.05)], fill=0)
        y += int(DPI * 0.07)
        dr.text((Wp // 2, y), "↑ 打印后这条黑杠应为 100 mm（钢尺核对）/ should measure 100 mm", fill=0, font=f2, anchor="ma")
        y += int(DPI * 0.32 * sc)
        dr.text((Wp // 2, y), "黑色外框边长实测 measured edge: ________ mm (±0.5 mm)  量 4 边各 2 次取平均", fill=0, font=f2, anchor="ma")
        y += int(DPI * 0.28 * sc)
        dr.text((Wp // 2, y), "日期 date: ________  测量人 by: ________  仪器 instrument: ________  编号 M__", fill=0, font=f2, anchor="ma")
        y += int(DPI * 0.28 * sc)
        dr.text((Wp // 2, y), "贴在平整硬板/地面上；白边勿裁；哑光纸，不反光", fill=0, font=f2, anchor="ma")
        fn = out_dir / f"marker_{paper}_id{mid}.png"
        im.save(fn, dpi=(DPI, DPI))
        files.append(str(fn))
        pages.append(im.convert("RGB"))
    pdf = out_dir / f"markers_{paper}.pdf"
    pages[0].save(pdf, "PDF", resolution=float(DPI), save_all=True, append_images=pages[1:])
    spec = {"paper": paper, "dictionary": dictionary, "ids": list(map(int, ids)), "nominal_marker_mm": round(msz / DPI * 25.4, 2), "dpi": DPI,
            "quiet_zone_mm": round((W_mm - msz / DPI * 25.4) / 2, 1), "files": files + [str(pdf)],
            "note": "nominal size only: measure the PRINTED black outer square with a steel ruler/caliper (4 edges x 2) and use that value (1σ ~0.5 mm)"}
    (out_dir / f"markers_{paper}.json").write_text(json.dumps(spec, indent=1, ensure_ascii=False))
    return spec


# ============================================================================================================== simple-plan schematic
def make_simple_plan_figure(path, dpi=130):
    """Schematic (NOT to scale, no map data) of the simple plan: marker sheets M01..M04, baselines B01..B03, wall-to-wall W01/W02, height H01, table K01/K02."""
    viz.plt.rcParams["axes.unicode_minus"] = False
    fig, ax = viz.plt.subplots(figsize=(10.5, 7), dpi=dpi)
    ax.set_xlim(-0.6, 10.6); ax.set_ylim(-0.9, 7.2); ax.set_aspect("equal"); ax.axis("off")
    ax.add_patch(viz.plt.Rectangle((0, 0), 10, 6.4, fill=False, lw=3, ec="#333"))
    ax.text(5, 6.65, "房间俯视示意图（schematic, NOT to scale）· 实际房间大小不限，长边/短边按你的房间走", ha="center", fontsize=11)
    ax.add_patch(viz.plt.Rectangle((4.6, 2.6), 2.4, 1.2, fc="#d9c7a3", ec="#664", lw=1.5)); ax.text(5.8, 3.2, "桌子 table", ha="center", fontsize=9)
    ax.add_patch(viz.plt.Rectangle((-0.05, 3.2), 0.1, 1.2, fc="w", ec="#333")); ax.text(0.15, 3.8, "门 door", fontsize=8)
    M = {"M01": (1.0, 1.0), "M02": (8.8, 1.0), "M03": (8.8, 5.2), "M04": (2.0, 4.6)}
    for k, (x, y) in M.items():
        ax.add_patch(viz.plt.Rectangle((x - 0.25, y - 0.25), 0.5, 0.5, fc="k")); ax.text(x, y + 0.5, k, ha="center", fontsize=10, weight="bold")
    def arr(p, q, lab, col, off=(0, 0.18)):
        ax.annotate("", q, p, arrowprops=dict(arrowstyle="<->", color=col, lw=2))
        ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], lab, ha="center", color=col, fontsize=10, weight="bold",
                bbox=dict(fc="w", ec=col, boxstyle="round,pad=0.15"))
    arr(M["M01"], M["M02"], "B01 激光", "#d62728", (0, -0.45))
    arr(M["M02"], M["M03"], "B02 激光（与 B01 垂直）", "#d62728", (-1.55, 0))
    arr(M["M01"], M["M03"], "B03 对角线", "#9467bd", (-1.0, 0.35))
    arr((0.0, 5.9), (10.0, 5.9), "W01 墙到墙（激光，垂直于墙）", "#2ca02c", (0, 0.3))
    arr((3.3, 0.0), (3.3, 6.4), "W02 墙到墙（另一方向）", "#2ca02c", (-1.0, 0))
    arr((4.6, 2.45), (7.0, 2.45), "K01 桌长（卷尺）", "#1f77b4", (0, -0.4))
    arr((7.15, 2.6), (7.15, 3.8), "K02", "#1f77b4", (0.4, 0))
    ax.plot(*M["M04"], "o", ms=22, mfc="none", mec="#ff7f0e", mew=3)
    ax.text(M["M04"][0] + 0.9, M["M04"][1] - 0.2, "H01：M04 正上方到天花板\n（激光竖直向上）", fontsize=9, color="#ff7f0e")
    ax.text(0, -0.7, "● M01–M04 = 打印的 A4/A3 标记页（黑色外框边长要用钢尺实测）　红=地面基线　绿=墙到墙　蓝=卷尺量的固定物体　橙=高度", fontsize=8.5)
    fig.savefig(path, bbox_inches="tight")
    viz.plt.close(fig)
    return str(path)


if __name__ == "__main__":
    import sys
    if len(sys.argv) >= 3 and sys.argv[1] == "figure":
        print(make_simple_plan_figure(sys.argv[2]))
