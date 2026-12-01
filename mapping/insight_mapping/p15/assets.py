"""Viewer assets: P15 binary containers (uint16-quantised positions), point / mesh LODs, trajectory JSON, layer manifest.

Cache lives in <meta_dir>/viewer_cache (never inside a read-only imported result dir).  File names carry a hash of the
source file (name, size, mtime) so a changed source invalidates automatically; the original PLY files are never modified.

Container: uint32 LE header_len | UTF-8 JSON header | pad to 4 | blobs (each 4-aligned, offsets relative to blob area start).
"""
from __future__ import annotations

import hashlib
import json
import os
import struct
import threading
import time
from pathlib import Path

import numpy as np

from . import plyio

POINT_LOD = {0: 1_000_000, 1: 4_000_000, 2: 12_000_000}
MESH_LOD = {0: 1_000_000, 1: 3_000_000, 2: None}       # None = every triangle (lod 2 == "full")
SEED = 20261130
MESH_FILES = {"original": "mesh.ply", "clean": "mesh_clean.ply"}


# ------------------------------------------------------------------------------------------------ container
def write_container(path: Path, kind: str, count: int, bbox, blobs: dict, extra: dict | None = None, tri_count: int | None = None):
    """blobs: name -> (array, extra_meta).  Arrays must be C-contiguous little-endian.  Atomic (tmp + rename)."""
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    meta, off = {}, 0
    for name, (arr, ex) in blobs.items():
        arr = np.ascontiguousarray(arr)
        meta[name] = {"dtype": arr.dtype.name, "shape": list(arr.shape), "offset": off, "length": int(arr.nbytes), **(ex or {})}
        off += (arr.nbytes + 3) & ~3
    hdr = {"kind": kind, "version": 1, "count": int(count), "bbox": [list(map(float, bbox[0])), list(map(float, bbox[1]))], "blobs": meta}
    if tri_count is not None:
        hdr["tri_count"] = int(tri_count)
    hdr.update(extra or {})
    hb = json.dumps(hdr, separators=(",", ":")).encode("utf-8")
    pad = (-(4 + len(hb))) % 4
    tmp = path.with_name(path.name + f".tmp{os.getpid()}")
    with open(tmp, "wb") as f:
        f.write(struct.pack("<I", len(hb) + pad)); f.write(hb); f.write(b" " * pad)     # JSON padding = spaces (valid JSON)
        for name, (arr, _) in blobs.items():
            a = np.ascontiguousarray(arr); f.write(memoryview(a).cast("B")); f.write(b"\0" * (((a.nbytes + 3) & ~3) - a.nbytes))
    os.replace(tmp, path)


def parse_container(data) -> dict:
    """Decode a container (bytes / path) -> {'header', arrays...}; 'pos' dequantised to float64."""
    if isinstance(data, (str, Path)):
        data = Path(data).read_bytes()
    n = struct.unpack_from("<I", data, 0)[0]
    hdr = json.loads(bytes(data[4:4 + n]).decode("utf-8"))
    base = 4 + n
    out = {"header": hdr}
    for k, m in hdr["blobs"].items():
        a = np.frombuffer(data, dtype=np.dtype(m["dtype"]).newbyteorder("<"), count=int(np.prod(m["shape"])), offset=base + m["offset"]).reshape(m["shape"])
        out[k] = a
    if "pos" in out and out["pos"].dtype == np.uint16:
        lo, hi = np.array(hdr["bbox"][0]), np.array(hdr["bbox"][1])
        out["pos"] = lo + out["pos"].astype(np.float64) / 65535.0 * (hi - lo)
    return out


def quantise(xyz, bbox):
    lo, hi = np.asarray(bbox[0], np.float64), np.asarray(bbox[1], np.float64)
    span = np.where(hi > lo, hi - lo, 1.0)
    q = np.rint((xyz - lo) / span * 65535.0)
    return np.clip(q, 0, 65535).astype(np.uint16)


# ------------------------------------------------------------------------------------------------ helpers
def src_key(p: Path) -> str:
    st = Path(p).stat()
    return hashlib.sha1(f"{Path(p).name}|{st.st_size}|{st.st_mtime_ns}".encode()).hexdigest()[:10]


def _noop(f, msg=""): pass


def vertex_normals(xyz, faces):
    """Area-weighted vertex normals from faces (float32, unit length)."""
    n = len(xyz); acc = np.zeros((n, 3), np.float64)
    step = 2_000_000
    for s in range(0, len(faces), step):
        f = faces[s:s + step]
        a, b, c = xyz[f[:, 0]], xyz[f[:, 1]], xyz[f[:, 2]]
        fn = np.cross(b - a, c - a)
        for k in range(3):
            for ax in range(3):
                acc[:, ax] += np.bincount(f[:, k], weights=fn[:, ax], minlength=n)
    l = np.linalg.norm(acc, axis=1, keepdims=True)
    return (acc / np.maximum(l, 1e-20)).astype(np.float32)


def cluster_decimate(P, C, F, target, progress=_noop, max_iter=10):
    """Vertex-clustering decimation to <= target triangles (colour/position averaged per cell).  Deterministic."""
    T = len(F)
    if T <= target:
        return P, C, F
    pmin = P.min(0)
    sm = F[np.linspace(0, T - 1, min(T, 200_000)).astype(np.int64)]
    edge = float(np.median(np.linalg.norm(P[sm[:, 0]] - P[sm[:, 1]], axis=1))) or 1e-3
    s = edge * np.sqrt(T / target) * 1.0
    dims = np.ceil((P.max(0) - pmin) / s).astype(np.int64) + 2
    best = None
    for it in range(max_iter):
        progress(0.1 + 0.6 * it / max_iter, f"decimate pass {it + 1}")
        dims = np.ceil((P.max(0) - pmin) / s).astype(np.int64) + 2
        ijk = ((P - pmin) / s).astype(np.int64)
        key = ijk[:, 0] + dims[0] * (ijk[:, 1] + dims[1] * ijk[:, 2])
        uniq, inv = np.unique(key, return_inverse=True)
        f = inv[F]
        ok = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
        n = int(ok.sum())
        if n <= target and (best is None or n > best[0]):
            best = (n, s, inv, f, ok, len(uniq))
        if best is not None and n <= target and n >= 0.8 * target:
            break
        s *= float(np.clip(np.sqrt(max(n, 1) / target) * (1.0 if n > target else 0.97), 0.6, 1.8))
        if n > target: s *= 1.03
    if best is None:                                  # could not reach target: take the last pass
        best = (n, s, inv, f, ok, len(uniq))
    _, s, inv, f, ok, K = best
    f = f[ok]
    used = np.zeros(K, bool); used[f.ravel()] = True
    remap = np.cumsum(used) - 1
    cnt = np.bincount(inv, minlength=K).astype(np.float64)
    Pn = np.stack([np.bincount(inv, weights=P[:, a], minlength=K) for a in range(3)], 1) / np.maximum(cnt, 1)[:, None]
    Cn = None
    if C is not None:
        Cn = np.stack([np.bincount(inv, weights=C[:, a].astype(np.float64), minlength=K) for a in range(3)], 1) / np.maximum(cnt, 1)[:, None]
        Cn = np.clip(Cn + 0.5, 0, 255).astype(np.uint8)
    return Pn[used], (Cn[used] if Cn is not None else None), remap[f].astype(np.uint32)


# ------------------------------------------------------------------------------------------------ builders
def build_points(src: Path, out: Path, lod: int, progress=_noop, bbox=None) -> dict:
    progress(0.02, "read points")
    d = plyio.read_points(src)
    xyz, rgb, N = d["xyz"], d["rgb"], d["n"]
    bbox = bbox or [xyz.min(0).tolist(), xyz.max(0).tolist()]
    target = POINT_LOD[lod]
    if N > target:
        perm = np.random.default_rng(SEED).permutation(N)[:target]     # same seed -> LODs are nested
        idx = np.sort(perm)
        xyz = xyz[idx]; rgb = rgb[idx] if rgb is not None else None
    progress(0.6, "quantise")
    if rgb is None:
        rgb = np.full((len(xyz), 3), 200, np.uint8)
    write_container(out, "points", len(xyz), bbox, {"pos": (quantise(xyz, bbox), {"quant": "bbox"}), "col": (rgb, {})},
                    {"lod": lod, "source_count": int(N), "frame": "world", "decimation": "random-uniform" if N > target else "none"})
    progress(1.0, "done")
    return {"count": len(xyz)}


def build_mesh(src: Path, out: Path, lod: int, progress=_noop, bbox=None) -> dict:
    progress(0.02, "read mesh")
    m = plyio.read_mesh(src)
    P, C, F, T = m["xyz"], m["rgb"], m["faces"], m["tri"]
    bbox = bbox or [P.min(0).tolist(), P.max(0).tolist()]
    target = MESH_LOD[lod]
    nrm = m["nrm"]
    dec = False
    if target is not None and T > target:
        P, C, F = cluster_decimate(P, C, F, target, lambda f, msg="": progress(f, msg))
        nrm = None; dec = True
    progress(0.75, "normals")
    if nrm is None:
        nrm = vertex_normals(P, F)
    n8 = np.clip(np.rint(nrm * 127.0), -127, 127).astype(np.int8)
    if C is None:
        C = np.full((len(P), 3), 190, np.uint8)
    progress(0.9, "write")
    write_container(out, "mesh", len(P), bbox, {"pos": (quantise(P, bbox), {"quant": "bbox"}), "col": (C, {}), "nrm": (n8, {"scale": 127}),
                                                "idx": (F.astype(np.uint32, copy=False), {})},
                    {"lod": lod, "source_triangles": int(T), "frame": "world", "decimation": "vertex-clustering" if dec else "none"},
                    tri_count=len(F))
    progress(1.0, "done")
    return {"count": len(P), "triangles": len(F)}


def trajectory_json(csv_path: Path) -> dict:
    import csv as _csv
    st, pos, q = [], [], []
    with open(csv_path, newline="") as f:
        for r in _csv.DictReader(f):
            st.append(round(int(r["stamp_ns"]) * 1e-9, 6)); pos.append([float(r[k]) for k in ("tx", "ty", "tz")]); q.append([float(r[k]) for k in ("qx", "qy", "qz", "qw")])
    pa = np.asarray(pos)
    length = float(np.linalg.norm(np.diff(pa, axis=0), axis=1).sum()) if len(pa) > 1 else 0.0
    return {"stamps_s": st, "positions": [[round(v, 5) for v in p] for p in pos], "quats": [[round(v, 6) for v in x] for x in q],
            "length_m": round(length, 4), "n": len(st), "frame": "world"}


# ------------------------------------------------------------------------------------------------ manager
class Building(Exception):
    def __init__(self, state): self.state = state


class AssetStore:
    """Lazy, locked, de-duplicated builds of viewer-cache files.  `get()` returns a ready Path or raises Building."""

    def __init__(self, max_parallel=2):
        self._lock = threading.Lock()
        self._jobs: dict[str, dict] = {}
        self._sem = threading.Semaphore(max_parallel)

    def ensure(self, key: str, out: Path, fn, wait_s: float = 1.5):
        out = Path(out)
        if out.exists():
            return out
        with self._lock:
            j = self._jobs.get(key)
            if j is None or (j["state"] == "failed" and time.time() - j["t"] > 5):
                j = {"state": "building", "progress": 0.0, "msg": "queued", "t": time.time(), "error": None}
                self._jobs[key] = j
                threading.Thread(target=self._run, args=(j, out, fn), daemon=True, name=f"asset-{key[:40]}").start()
        t0 = time.time()
        while time.time() - t0 < wait_s and j["state"] == "building":
            time.sleep(0.05)
        if j["state"] == "failed":
            raise RuntimeError(j["error"])
        if j["state"] == "done" or out.exists():
            return out
        raise Building({"state": "building", "progress": round(j["progress"], 3), "msg": j["msg"]})

    def _run(self, j, out, fn):
        with self._sem:
            try:
                def prog(f, msg=""):
                    j["progress"] = float(f); j["msg"] = msg or j["msg"]
                fn(out, prog)
                j["state"] = "done"; j["progress"] = 1.0
            except Exception as e:                      # surfaced to the client as HTTP 500 {"error"}
                import traceback; traceback.print_exc()
                j["state"] = "failed"; j["error"] = f"{type(e).__name__}: {e}"
                try: out.unlink()
                except Exception: pass
            j["t"] = time.time()
            with self._lock:
                if j["state"] == "done":
                    self._jobs.pop(next((k for k, v in self._jobs.items() if v is j), None), None)

    def status(self, key):
        return self._jobs.get(key)


# ------------------------------------------------------------------------------------------------ per-run view
def mesh_variants(run_dir: Path) -> dict[str, Path]:
    """variant id -> mesh file in the run dir (original, clean, lod1, lod2, ...)."""
    v = {}
    for vid, name in MESH_FILES.items():
        if (run_dir / name).exists():
            v[vid] = run_dir / name
    for p in sorted(run_dir.glob("mesh_lod*.ply")):
        vid = p.stem[len("mesh_"):]
        if vid[3:].isdigit():
            v[vid] = p
    return v


def points_file(run_dir: Path) -> Path | None:
    p = run_dir / "map.ply"
    return p if p.exists() else None


def cache_name(kind: str, variant: str, lod, src: Path) -> str:
    return f"{kind}_{variant}_L{lod}_{src_key(src)}.p15"


def prune_cache(cache_dir: Path):
    """Drop cache files whose source hash no longer matches (stale after a re-run overwrote a source)."""
    pass


def bbox_cached(cache_dir: Path, src: Path) -> list:
    cache_dir.mkdir(parents=True, exist_ok=True)
    f = cache_dir / f"bbox_{src.name}_{src_key(src)}.json"
    if f.exists():
        return json.loads(f.read_text())
    bb = plyio.bbox_of(src)
    f.write_text(json.dumps(bb))
    return bb


def trajectory_cached(cache_dir: Path, csv_path: Path) -> Path:
    out = cache_dir / f"trajectory_{src_key(csv_path)}.json"
    if not out.exists():
        cache_dir.mkdir(parents=True, exist_ok=True)
        tmp = out.with_suffix(f".tmp{os.getpid()}")
        tmp.write_text(json.dumps(trajectory_json(csv_path), separators=(",", ":")))
        os.replace(tmp, out)
    return out


BOUNDS_HOOK = None        # set by the server: callable(run_dir, cache_dir) that computes missing LOD error bounds in the background


def layer_manifest(run_dir: Path, cache_dir: Path) -> dict:
    """GET /api/runs/<run>/layers payload.  Variants carry `display_error_bound_m` = SAMPLED MAXIMUM distance (+ quantisation) between the display LOD and the
    ORIGINAL geometry (an estimate, not a guaranteed upper bound; legacy field name kept) with `display_error_p99_m`, `display_error_max_m`, `bound_kind`,
    `bound_samples`; points: scalar per lodN variant; mesh: {lod: metres}; null while not yet computed (computed lazily and cached in viewer_cache).
    `display_error_note` (layer-level `bound_note`) states the exact definition."""
    layers, bbox = [], None
    try:
        from . import pick
        bnd = pick.bounds_for(run_dir, cache_dir)
        bdt = pick.bounds_detail(run_dir, cache_dir)
        if bnd["missing"] and BOUNDS_HOOK is not None: BOUNDS_HOOK(run_dir, cache_dir)
    except Exception:
        bnd = {"points": {}, "mesh": {}, "missing": False}; bdt = {"points": {}, "mesh": {}}
    pf = points_file(run_dir)
    if pf:
        c = plyio.counts(pf); bbox = bbox_cached(cache_dir, pf)
        n = c["vertices"]
        vs = [{"id": "original", "points": n, "bytes": pf.stat().st_size, "note": "map.ply (exact)"}]
        for lod, cap in POINT_LOD.items():
            vs.append({"id": f"lod{lod}", "points": min(n, cap), "lod_of": "original", "bytes": None,
                       "note": "display LOD (random uniform subsample)" if n > cap else "all points", "display_error_bound_m": bnd["points"].get(lod)})
        vs[0]["display_error_bound_m"] = 0.0; vs[0]["bound_kind"] = "exact"; vs[0]["display_error_p99_m"] = 0.0; vs[0]["display_error_max_m"] = 0.0
        for v in vs[1:]:
            r = bdt["points"].get(int(v["id"][3:]))
            if r: v.update(display_error_p99_m=r["display_error_p99_m"], display_error_max_m=r["display_error_max_m"], bound_kind=r["bound_kind"], bound_samples=r["bound_samples"])
        layers.append({"id": "points", "variants": vs, "default_lod": 0, "bound_note": pick.BOUND_NOTE})
    mv = mesh_variants(run_dir)
    if mv:
        vs = []
        for vid, p in mv.items():
            c = plyio.counts(p)
            d = {"id": vid, "triangles": c["faces"], "vertices": c["vertices"], "bytes": p.stat().st_size}
            if vid == "original": d["note"] = "mesh.ply (exact, never modified)"
            elif vid == "clean": d["note"] = "post-processed (mesh_clean.ply)"; d["lod_of"] = "original"
            else: d["lod_of"] = "clean" if "clean" in mv else "original"; d["note"] = f"{p.name}"
            d["display_error_bound_m"] = {str(k): v for k, v in (bnd["mesh"].get(vid) or {}).items()}
            rr = bdt["mesh"].get(vid) or {}
            d["display_error_p99_m"] = {str(k): r["display_error_p99_m"] for k, r in rr.items()}
            d["display_error_max_m"] = {str(k): r["display_error_max_m"] for k, r in rr.items()}
            d["bound_kind"] = {str(k): r["bound_kind"] for k, r in rr.items()}
            d["bound_samples"] = {str(k): r["bound_samples"] for k, r in rr.items()}
            vs.append(d)
        base = c0 = plyio.counts(mv[next(iter(mv))])["faces"]
        layers.append({"id": "mesh", "variants": vs, "default_variant": "clean" if "clean" in mv else "original", "default_lod": 0,
                       "display_lods": [{"lod": l, "max_triangles": t} for l, t in MESH_LOD.items()], "bound_note": pick.BOUND_NOTE})
        if bbox is None:
            bbox = bbox_cached(cache_dir, next(iter(mv.values())))
    if (run_dir / "trajectory.csv").exists():
        layers.append({"id": "trajectory", "variants": [{"id": "original", "bytes": (run_dir / "trajectory.csv").stat().st_size}]})
    return {"bbox": bbox, "layers": layers}


def build_all(run_dir: Path, cache_dir: Path, log=print, progress=_noop, with_mesh_lod2=False) -> dict:
    """Pre-build the viewer cache (pipeline `assets` stage)."""
    run_dir, cache_dir = Path(run_dir), Path(cache_dir); cache_dir.mkdir(parents=True, exist_ok=True)
    jobs = []
    pf = points_file(run_dir)
    if pf:
        bb = bbox_cached(cache_dir, pf)
        for lod in (0, 1, 2):
            jobs.append((f"points lod{lod}", cache_dir / cache_name("points", "original", lod, pf), lambda o, pr, lod=lod: build_points(pf, o, lod, pr, bb)))
    mv = mesh_variants(run_dir)
    for vid in ("clean", "original"):
        if vid in mv and vid == next((v for v in ("clean", "original") if v in mv), None):
            for lod in (0, 1) + ((2,) if with_mesh_lod2 else ()):
                jobs.append((f"mesh {vid} lod{lod}", cache_dir / cache_name("mesh", vid, lod, mv[vid]), lambda o, pr, lod=lod, vid=vid: build_mesh(mv[vid], o, lod, pr)))
    res = {}
    for i, (name, out, fn) in enumerate(jobs):
        t0 = time.time()
        if out.exists():
            log(f"assets: {name}: cached"); continue
        fn(out, lambda f, msg="", i=i: progress((i + f) / max(len(jobs), 1), name + (": " + msg if msg else "")))
        res[name] = {"bytes": out.stat().st_size, "s": round(time.time() - t0, 1)}
        log(f"assets: {name}: {out.stat().st_size / 2 ** 20:.1f} MiB in {time.time() - t0:.1f}s")
    if (run_dir / "trajectory.csv").exists():
        trajectory_cached(cache_dir, run_dir / "trajectory.csv")
    try:
        from . import pick
        st = pick.SceneStore(max_scenes=1)
        pick.compute_bounds(st, run_dir.name, run_dir, cache_dir, log=log)
    except Exception as e:
        log(f"assets: lod error bounds skipped ({type(e).__name__}: {e})")
    progress(1.0, "assets ready")
    return res
