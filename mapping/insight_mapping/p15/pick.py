"""Exact-geometry picking on the ORIGINAL full-resolution mesh.ply / map.ply (never on display LODs).

* Mesh: Open3D RaycastingScene (CPU/Embree, float32 BVH) is only used to find the nearest/hit TRIANGLE; the reported point is then
  computed in float64 on that triangle from the original vertex data, so a refined point lies on the stored mesh to ~1e-12 m (the
  float32 BVH can only mis-rank triangles whose distances tie within ~1e-6 m).
* Points: scipy cKDTree on the original points (used when a run has no mesh, or source="points").
* Scenes are built lazily, once per (run, file version), in a background thread (`Building` -> HTTP 202), cached in memory with an LRU of
  MAX_SCENES entries, and the build is memory aware (estimated bytes vs. available RAM; refuses instead of swapping the host).
"""
from __future__ import annotations

import threading
import time
from pathlib import Path

import numpy as np

from . import assets, plyio

MAX_SCENES = 2
BYTES_PER_TRI_EST = 150          # float64 verts + uint32 faces + float32 Embree BVH: measured 128 B/tri RSS on room_loop (12.25 M tris -> +1.5 GiB)
BYTES_PER_PT_EST = 120           # float64 xyz + cKDTree
MAX_POINTS = 16
MAX_RADIUS = 0.5
DEFAULT_RADIUS = 0.05


class PickError(Exception):
    def __init__(self, msg, status=400):
        super().__init__(msg); self.status = status


class Building(Exception):
    def __init__(self, state): self.state = state


# ------------------------------------------------------------------------------------------------ geometry
def closest_on_triangles(p, a, b, c):
    """Exact closest point of p (N,3) on triangles (a,b,c) (N,3 each), float64 (Ericson, Real-Time Collision Detection 5.1.5)."""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = (ab * ap).sum(1), (ac * ap).sum(1)
    bp = p - b; d3, d4 = (ab * bp).sum(1), (ac * bp).sum(1)
    cp = p - c; d5, d6 = (ab * cp).sum(1), (ac * cp).sum(1)
    vc = d1 * d4 - d3 * d2; vb = d5 * d2 - d1 * d6; va = d3 * d6 - d5 * d4
    out = np.empty_like(p)
    done = np.zeros(len(p), bool)

    def setm(mask, val):
        m = mask & ~done
        out[m] = val[m]; done[m] = True
    setm((d1 <= 0) & (d2 <= 0), a)
    setm((d3 >= 0) & (d4 <= d3), b)
    with np.errstate(all="ignore"):
        setm((vc <= 0) & (d1 >= 0) & (d3 <= 0), a + (d1 / (d1 - d3))[:, None] * ab)
        setm((d6 >= 0) & (d5 <= d6), c)
        setm((vb <= 0) & (d2 >= 0) & (d6 <= 0), a + (d2 / (d2 - d6))[:, None] * ac)
        setm((va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0), b + ((d4 - d3) / ((d4 - d3) + (d5 - d6)))[:, None] * (c - b))
        den = 1.0 / (va + vb + vc)
        v, w = vb * den, vc * den
        setm(np.ones(len(p), bool), a + ab * v[:, None] + ac * w[:, None])
    bad = ~np.isfinite(out).all(1)
    if bad.any():                      # degenerate (zero-area / collinear) triangles: closest point of the three edges
        pb = p[bad]; best = None
        for u0, u1 in ((a[bad], b[bad]), (b[bad], c[bad]), (c[bad], a[bad])):
            e = u1 - u0; ee = (e * e).sum(1)
            t = np.clip(((pb - u0) * e).sum(1) / np.where(ee > 0, ee, 1.0), 0.0, 1.0)
            cand = u0 + e * t[:, None]
            dd = ((cand - pb) ** 2).sum(1)
            if best is None: best, bd = cand, dd
            else:
                m = dd < bd; best = np.where(m[:, None], cand, best); bd = np.where(m, dd, bd)
        out[bad] = best
    return out


def ray_triangle(o, d, a, b, c):
    """Möller–Trumbore in float64.  Returns t (nan when no hit)."""
    e1, e2 = b - a, c - a
    h = np.cross(d, e2); det = (e1 * h).sum(1)
    with np.errstate(all="ignore"):
        f = 1.0 / det; s = o - a; u = f * (s * h).sum(1)
        q = np.cross(s, e1); v = f * (d * q).sum(1); t = f * (e2 * q).sum(1)
    ok = (np.abs(det) > 1e-30) & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t >= 0)
    return np.where(ok, t, np.nan)


def tri_normals(a, b, c):
    n = np.cross(b - a, c - a); l = np.linalg.norm(n, axis=1, keepdims=True)
    return n / np.maximum(l, 1e-300)


# ------------------------------------------------------------------------------------------------ scenes
class MeshScene:
    kind = "mesh"

    def __init__(self, path: Path, progress=lambda f, m="": None):
        import open3d as o3d
        import open3d.core as o3c
        t0 = time.time()
        progress(0.05, "reading mesh.ply")
        m = plyio.read_mesh(path)
        self.xyz, self.faces = m["xyz"], m["faces"]                       # float64 / uint32: exact data
        self.tri = int(len(self.faces)); self.path = Path(path)
        progress(0.3, f"BVH for {self.tri:,} triangles")
        sc = o3d.t.geometry.RaycastingScene()
        sc.add_triangles(o3c.Tensor(self.xyz.astype(np.float32)), o3c.Tensor(self.faces.astype(np.uint32, copy=False)))
        self.scene = sc
        progress(0.6, "committing BVH (first query)")
        sc.compute_closest_points(o3c.Tensor(self.xyz[self.faces[0, :1]].astype(np.float32)))      # Embree commits the BVH lazily: force it now
        self.build_s = time.time() - t0
        self.mem_mib = (self.xyz.nbytes + self.faces.nbytes) / 2 ** 20 + self.tri * 64 / 2 ** 20      # BVH node estimate; measured RSS delta in `stats`
        self.stats = {}

    def _tri(self, ids):
        f = self.faces[ids]
        return self.xyz[f[:, 0]], self.xyz[f[:, 1]], self.xyz[f[:, 2]]

    def closest(self, pts, radius):
        import open3d.core as o3c
        q = np.ascontiguousarray(pts, np.float32)
        r = self.scene.compute_closest_points(o3c.Tensor(q))
        ids = r["primitive_ids"].numpy().astype(np.int64)
        a, b, c = self._tri(ids)
        cp = closest_on_triangles(pts, a, b, c)
        nrm = tri_normals(a, b, c)
        return ids, cp, nrm

    def ray(self, o, d):
        import open3d.core as o3c
        r = self.scene.cast_rays(o3c.Tensor(np.concatenate([o, d])[None].astype(np.float32)))
        t = float(r["t_hit"].numpy()[0])
        if not np.isfinite(t):
            return None
        tid = int(r["primitive_ids"].numpy()[0])
        a, b, c = self._tri(np.array([tid]))
        t64 = ray_triangle(o[None], d[None], a, b, c)[0]
        if not np.isfinite(t64): t64 = t
        pt = o + d * t64
        return tid, float(t64), pt, tri_normals(a, b, c)[0]


class PointScene:
    kind = "points"

    def __init__(self, path: Path, progress=lambda f, m="": None):
        from scipy.spatial import cKDTree
        t0 = time.time()
        progress(0.05, "reading map.ply")
        d = plyio.read_points(path, with_nrm=True)
        self.xyz, self.nrm = d["xyz"], d.get("nrm")
        self.n = int(len(self.xyz)); self.path = Path(path)
        progress(0.3, f"KD tree for {self.n:,} points")
        self.tree = cKDTree(self.xyz, balanced_tree=False, compact_nodes=False)
        self.build_s = time.time() - t0
        self.mem_mib = self.xyz.nbytes / 2 ** 20 * 2.2
        self.stats = {}

    def closest(self, pts, radius):
        d, i = self.tree.query(pts, k=1)
        return i.astype(np.int64), self.xyz[i], (self.nrm[i].astype(np.float64) if self.nrm is not None else None)


class SceneStore:
    """Lazy per-run scene cache (LRU, MAX_SCENES), background builds, memory-aware."""

    def __init__(self, max_scenes=MAX_SCENES):
        self.max = max_scenes
        self._lock = threading.RLock()
        self._scenes: dict[tuple, object] = {}           # key -> scene (insertion order = LRU order)
        self._jobs: dict[tuple, dict] = {}

    @staticmethod
    def _key(rid, kind, path: Path):
        return (rid, kind, assets.src_key(path))

    @staticmethod
    def estimate_bytes(kind, path: Path) -> int:
        c = plyio.counts(path)
        return c["faces"] * BYTES_PER_TRI_EST + c["vertices"] * 40 if kind == "mesh" else c["vertices"] * BYTES_PER_PT_EST

    def stats(self):
        with self._lock:
            return [{"run": k[0], "kind": k[1], "build_s": round(s.build_s, 2), "mem_mib": round(s.mem_mib, 1)} for k, s in self._scenes.items()]

    def clear(self, rid=None):
        with self._lock:
            for k in [k for k in self._scenes if rid is None or k[0] == rid]:
                self._scenes.pop(k, None)

    def get(self, rid, kind, path: Path, wait_s=1.5):
        """Return (scene, cached:bool); raises Building (-> HTTP 202) / PickError."""
        key = self._key(rid, kind, path)
        with self._lock:
            s = self._scenes.get(key)
            if s is not None:
                self._scenes.pop(key); self._scenes[key] = s          # touch (LRU)
                return s, True
            job = self._jobs.get(key)
            if job is None:
                try:
                    import psutil
                    need = self.estimate_bytes(kind, path); avail = psutil.virtual_memory().available
                    if need * 1.3 > avail:
                        raise PickError(f"not enough free host memory to build the picking scene ({need / 2 ** 30:.1f} GiB needed, "
                                        f"{avail / 2 ** 30:.1f} GiB available)", 507)
                except ImportError:
                    pass
                job = {"state": "building", "progress": 0.0, "msg": "starting", "error": None, "t0": time.time(), "done": threading.Event()}
                self._jobs[key] = job
                threading.Thread(target=self._build, args=(key, kind, path, job), daemon=True, name="p15-pick-build").start()
        job["done"].wait(wait_s)
        with self._lock:
            if job["error"]:
                self._jobs.pop(key, None)
                raise PickError(f"picking scene build failed: {job['error']}", 500)
            s = self._scenes.get(key)
            if s is not None:
                return s, False
        raise Building({"state": "building", "progress": job["progress"], "msg": job["msg"], "elapsed_s": round(time.time() - job["t0"], 1),
                        "retry_after_s": 1})

    def _build(self, key, kind, path, job):
        def prog(f, m=""): job["progress"] = f; job["msg"] = m or job["msg"]
        try:
            rss0 = _rss_mib()
            s = (MeshScene if kind == "mesh" else PointScene)(path, prog)
            s.stats = {"rss_delta_mib": round(_rss_mib() - rss0, 1)}
            with self._lock:
                self._scenes[key] = s
                while len(self._scenes) > self.max:
                    self._scenes.pop(next(iter(self._scenes)))       # evict least recently used
                self._jobs.pop(key, None)
        except BaseException as e:           # noqa
            job["error"] = f"{type(e).__name__}: {e}"
        finally:
            job["done"].set()


def _rss_mib():
    try:
        import psutil
        return psutil.Process().memory_info().rss / 2 ** 20
    except Exception:
        return 0.0


# ------------------------------------------------------------------------------------------------ public API
def _pts(v, maxn=MAX_POINTS):
    if not isinstance(v, (list, tuple)) or not v or len(v) > maxn:
        raise PickError(f"points must be a list of 1..{maxn} [x,y,z]")
    try:
        a = np.asarray(v, np.float64)
    except Exception:
        raise PickError("points must be numeric [x,y,z]")
    if a.ndim != 2 or a.shape[1] != 3 or not np.isfinite(a).all():
        raise PickError("each point must be [x,y,z] (finite numbers)")
    return a


def pick_geometry(run_dir: Path, source: str):
    """(kind, path) of the ORIGINAL geometry for source mesh|points|auto."""
    mesh, pts = Path(run_dir) / "mesh.ply", Path(run_dir) / "map.ply"
    if source not in ("mesh", "points", "auto"):
        raise PickError("source must be mesh|points|auto")
    if source in ("mesh", "auto") and mesh.exists() and plyio.counts(mesh)["faces"] > 0:
        return "mesh", mesh
    if source == "mesh":
        raise PickError("run has no original mesh.ply", 404)
    if pts.exists():
        return "points", pts
    raise PickError("run has no original geometry (mesh.ply / map.ply)", 404)


def refine(store: SceneStore, rid: str, run_dir: Path, points, radius_m=DEFAULT_RADIUS, source="auto", wait_s=1.5) -> dict:
    p = _pts(points)
    try:
        radius = float(radius_m)
    except (TypeError, ValueError):
        raise PickError("radius_m must be a number")
    if not (0 < radius <= MAX_RADIUS):
        raise PickError(f"radius_m must be in (0, {MAX_RADIUS}]")
    kind, path = pick_geometry(run_dir, source)
    sc, cached = store.get(rid, kind, path, wait_s)
    t0 = time.time()
    ids, cp, nrm = sc.closest(p, radius)
    dist = np.linalg.norm(cp - p, axis=1)
    res = []
    for k in range(len(p)):
        ok = bool(dist[k] <= radius)
        n = None
        if nrm is not None:
            n = np.asarray(nrm[k], np.float64)
            if kind == "mesh" and dist[k] > 1e-12 and float(n @ (p[k] - cp[k])) < 0:
                n = -n
        res.append({"input": p[k].tolist(), "point": (cp[k] if ok else p[k]).tolist(), "normal": None if n is None else n.tolist(),
                    "dist_to_input_m": float(dist[k]) if ok else None, "nearest_dist_m": float(dist[k]),
                    "source": "original_mesh" if kind == "mesh" else "original_points", "triangle": int(ids[k]) if (kind == "mesh" and ok) else None,
                    "snap": "surface" if ok else "none", "radius_used_m": radius})
    geom = {"file": path.name, "triangles": sc.tri, "exact": True} if kind == "mesh" else {"file": path.name, "points": sc.n, "exact": True}
    return {"results": res, "geometry": geom,
            "scene": {"build_s": round(sc.build_s, 2), "mem_mib": round(sc.mem_mib, 1), "cached": cached, "query_s": round(time.time() - t0, 4), **sc.stats}}


def ray(store: SceneStore, rid: str, run_dir: Path, origin, direction, source="mesh", wait_s=1.5) -> dict:
    o, d = _pts([origin])[0], _pts([direction])[0]
    n = np.linalg.norm(d)
    if n < 1e-12:
        raise PickError("dir must be a non-zero vector")
    d = d / n
    if source not in ("mesh", "auto"):
        raise PickError("pick/ray works on the mesh (source=mesh)")
    kind, path = pick_geometry(run_dir, "mesh")
    sc, cached = store.get(rid, kind, path, wait_s)
    h = sc.ray(o, d)
    geom = {"file": path.name, "triangles": sc.tri, "exact": True}
    scene = {"build_s": round(sc.build_s, 2), "mem_mib": round(sc.mem_mib, 1), "cached": cached}
    if h is None:
        return {"hit": False, "point": None, "normal": None, "t": None, "triangle": None, "source": "original_mesh", "geometry": geom, "scene": scene}
    tid, t, pt, nrm = h
    if float(nrm @ d) > 0: nrm = -nrm
    return {"hit": True, "point": pt.tolist(), "normal": nrm.tolist(), "t": t, "triangle": tid, "source": "original_mesh", "geometry": geom, "scene": scene}


# ------------------------------------------------------------------------------------------------ LOD display error bounds
BOUNDS_FILE = "lod_bounds.json"
BOUND_SAMPLES = 20000


def _quant_err(bbox) -> float:
    span = np.asarray(bbox[1], float) - np.asarray(bbox[0], float)
    return float(np.linalg.norm(span / 65535.0 / 2.0))


def read_bounds(cache_dir: Path) -> dict:
    import json
    p = Path(cache_dir) / BOUNDS_FILE
    try:
        return json.loads(p.read_text()) if p.exists() else {}
    except Exception:
        return {}


def _save_bounds(cache_dir: Path, d: dict):
    import json, os
    p = Path(cache_dir) / BOUNDS_FILE
    tmp = p.with_name(p.name + f".tmp{os.getpid()}_{threading.get_ident()}")
    tmp.write_text(json.dumps(d, indent=1)); os.replace(tmp, p)


BOUND_KIND_SAMPLED_MAX = "sampled_max_plus_quant"       # max over BOUND_SAMPLES random samples + position quantisation: an ESTIMATE of the maximum, not a guarantee
BOUND_KIND_EXACT_QUANT = "exact_points_quant_only"      # every original point is displayed: only the 16-bit position quantisation remains
BOUND_KIND_EXACT = "exact"                              # the original geometry itself
BOUND_NOTE = ("display_error_bound_m = largest observed distance (n random samples, see bound_samples) between the displayed LOD and the ORIGINAL geometry "
              "+ half a 16-bit quantisation step. It is a sampled MAXIMUM (an estimate: one more random sample exceeds it with probability 1/(n+1), but small local worst spots can be missed), "
              "NOT a mathematically guaranteed upper bound; display_error_p99_m is the 99th percentile (1 % of samples are worse). "
              "Mesh LODs: distance from points on the LOD surface to the original mesh. Point LODs: distance from original points to the nearest displayed point (subsampling spacing). "
              "A measurement taken on the original geometry (pick_source original_*) does not inherit this error.")


def _describe(d: dict) -> dict:
    """Add the P1.7 statistic labels to a cached bound record (also for records written before P1.7)."""
    d = dict(d)
    n = int(d.get("samples") or 0)
    q = float(d.get("quant_m") or 0.0)
    if "bound_kind" not in d:
        d["bound_kind"] = BOUND_KIND_EXACT_QUANT if n == 0 and d.get("kind") == "points" else BOUND_KIND_SAMPLED_MAX
    d["bound_samples"] = n
    d["display_error_max_m"] = float(d.get("max_m", 0.0)) + q
    d.setdefault("display_error_p99_m", float(d.get("p99_m", 0.0)) + q)
    d["bound_is_guaranteed"] = False if d["bound_kind"] == BOUND_KIND_SAMPLED_MAX else d["bound_kind"] == BOUND_KIND_EXACT
    d["bound_confidence"] = (f"n={n} random samples: a further random sample exceeds the maximum with probability 1/(n+1) = {100.0 / (n + 1):.4f} %" if n else None)
    return d


def mesh_container_bound(scene: MeshScene, container: Path, n=BOUND_SAMPLES) -> dict:
    """Display error of a mesh LOD container vs the ORIGINAL mesh: distance of n random points on the LOD's triangles to the original surface
    (RaycastingScene, float32) + the container's 16-bit position quantisation.  ``display_error_bound_m`` = sampled MAX + quantisation
    (an estimate, ``bound_kind``), ``display_error_p99_m`` = p99 + quantisation."""
    import open3d.core as o3c
    c = assets.parse_container(container)
    pos, idx = c["pos"], c["idx"].astype(np.int64)
    rng = np.random.default_rng(20261130)
    t = rng.integers(0, len(idx), min(n, len(idx)) if len(idx) else 0)
    w = rng.dirichlet([1, 1, 1], len(t))
    p = w[:, :1] * pos[idx[t, 0]] + w[:, 1:2] * pos[idx[t, 1]] + w[:, 2:] * pos[idx[t, 2]]
    d = scene.scene.compute_distance(o3c.Tensor(p.astype(np.float32))).numpy().astype(np.float64)
    q = _quant_err(c["header"]["bbox"])
    return _describe({"kind": "mesh", "samples": int(len(t)), "max_m": float(d.max()) if len(d) else 0.0, "p99_m": float(np.percentile(d, 99)) if len(d) else 0.0,
                      "mean_m": float(d.mean()) if len(d) else 0.0, "quant_m": q, "display_error_bound_m": float((d.max() if len(d) else 0.0) + q),
                      "display_error_p99_m": float((np.percentile(d, 99) if len(d) else 0.0) + q), "bound_kind": BOUND_KIND_SAMPLED_MAX,
                      "basis": "sampled max / p99 distance of LOD-surface samples to the original mesh + position quantisation"})


def points_container_bound(orig_xyz: np.ndarray, container: Path, n=BOUND_SAMPLES) -> dict:
    """Display error of a point LOD = how far the nearest displayed point can be from an original point (subsampling spacing) + quantisation."""
    from scipy.spatial import cKDTree
    c = assets.parse_container(container)
    pos = c["pos"]; q = _quant_err(c["header"]["bbox"])
    if len(pos) >= len(orig_xyz):
        return _describe({"kind": "points", "samples": 0, "max_m": 0.0, "p99_m": 0.0, "quant_m": q, "display_error_bound_m": q, "display_error_p99_m": q,
                          "bound_kind": BOUND_KIND_EXACT_QUANT, "basis": "all points shown (position quantisation only)"})
    rng = np.random.default_rng(20261130)
    s = orig_xyz[rng.integers(0, len(orig_xyz), min(n, len(orig_xyz)))]
    d, _ = cKDTree(pos).query(s, k=1)
    return _describe({"kind": "points", "samples": int(len(s)), "max_m": float(d.max()), "p99_m": float(np.percentile(d, 99)), "quant_m": q,
                      "display_error_bound_m": float(d.max() + q), "display_error_p99_m": float(np.percentile(d, 99) + q), "bound_kind": BOUND_KIND_SAMPLED_MAX,
                      "basis": "sampled max / p99 distance from original points to the nearest displayed point (subsampling spacing) + position quantisation"})


_BOUND_LOCK = threading.Lock()
_BOUND_RUNNING: set = set()


def compute_bounds(store: SceneStore, rid: str, run_dir: Path, cache_dir: Path, log=print) -> dict:
    """Compute (and cache in viewer_cache/lod_bounds.json) the display error bound of every EXISTING LOD container of the run.  Idempotent."""
    run_dir, cache_dir = Path(run_dir), Path(cache_dir)
    res = read_bounds(cache_dir); changed = False
    pf = assets.points_file(run_dir)
    todo_pts = []
    if pf:
        for lod in (0, 1, 2):
            f = cache_dir / assets.cache_name("points", "original", lod, pf)
            if f.exists() and f.name not in res: todo_pts.append((lod, f))
    mv = assets.mesh_variants(run_dir)
    todo_mesh = []
    for vid, src in mv.items():
        for lod in (0, 1, 2):
            f = cache_dir / assets.cache_name("mesh", vid, lod, src)
            if f.exists() and f.name not in res: todo_mesh.append((vid, lod, f))
    if todo_pts:
        xyz = plyio.read_points(pf)["xyz"]
        for lod, f in todo_pts:
            res[f.name] = {"lod": lod, **points_container_bound(xyz, f)}; changed = True
    if todo_mesh and "original" in mv:
        sc, _ = store.get(rid, "mesh", mv["original"], wait_s=600)
        for vid, lod, f in todo_mesh:
            res[f.name] = {"variant": vid, "lod": lod, **mesh_container_bound(sc, f)}; changed = True
    if changed:
        _save_bounds(cache_dir, res)
        log(f"lod error bounds computed for {rid}")
    return res


def ensure_bounds_async(store: SceneStore, rid: str, run_dir: Path, cache_dir: Path):
    """Background computation for runs whose containers exist but have no bounds yet (old / imported runs).  Never blocks."""
    key = (rid, str(cache_dir))
    with _BOUND_LOCK:
        if key in _BOUND_RUNNING: return
        _BOUND_RUNNING.add(key)

    def work():
        try: compute_bounds(store, rid, run_dir, cache_dir, log=lambda *a: None)
        except Exception: pass
        finally:
            with _BOUND_LOCK: _BOUND_RUNNING.discard(key)
    threading.Thread(target=work, daemon=True, name="p15-lod-bounds").start()


def bounds_detail(run_dir: Path, cache_dir: Path) -> dict:
    """Like bounds_for but with the full statistic record: {'points': {lod: rec}, 'mesh': {variant: {lod: rec}}} (rec = _describe(cached))."""
    run_dir, cache_dir = Path(run_dir), Path(cache_dir)
    res = read_bounds(cache_dir); out = {"points": {}, "mesh": {}}
    pf = assets.points_file(run_dir)
    if pf:
        for lod in (0, 1, 2):
            f = cache_dir / assets.cache_name("points", "original", lod, pf)
            if f.name in res: out["points"][lod] = _describe(res[f.name])
    for vid, src in assets.mesh_variants(run_dir).items():
        for lod in (0, 1, 2):
            f = cache_dir / assets.cache_name("mesh", vid, lod, src)
            if f.name in res: out["mesh"].setdefault(vid, {})[lod] = _describe(res[f.name])
    return out


def bounds_for(run_dir: Path, cache_dir: Path) -> dict:
    """{'points': {lod: bound|None}, 'mesh': {variant: {lod: bound}}} from the cache file (no computation)."""
    run_dir, cache_dir = Path(run_dir), Path(cache_dir)
    res = read_bounds(cache_dir); out = {"points": {}, "mesh": {}, "missing": False}
    pf = assets.points_file(run_dir)
    if pf:
        for lod in (0, 1, 2):
            f = cache_dir / assets.cache_name("points", "original", lod, pf)
            if f.name in res: out["points"][lod] = res[f.name]["display_error_bound_m"]
            elif f.exists(): out["missing"] = True
    for vid, src in assets.mesh_variants(run_dir).items():
        for lod in (0, 1, 2):
            f = cache_dir / assets.cache_name("mesh", vid, lod, src)
            if f.name in res: out["mesh"].setdefault(vid, {})[lod] = res[f.name]["display_error_bound_m"]
            elif f.exists(): out["missing"] = True
    return out
