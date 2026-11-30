"""Exports: ply/pcd/obj/glb/stl of points|mesh variants, trajectory tum/csv/json, report, measurements csv/json, bundle zip.

Original PLY/PCD are streamed untouched (frame=world).  Everything else is converted on demand into
<meta>/viewer_cache/exports/ (cached by source hash) with float32 positions.  frame=yup rotates (x,y,z)->(x,z,-y) (glTF convention).
GLB is y-up by default and is NEVER silently decimated (use variant lodN for a reduced mesh).
"""
from __future__ import annotations

import csv
import io
import json
import os
import struct
import time
import zipfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import assets, plyio


class ExportError(Exception):
    def __init__(self, msg, status=400):
        super().__init__(msg); self.status = status


@dataclass
class Export:
    path: Path
    name: str
    mimetype: str = "application/octet-stream"
    delete_after: bool = False


MIME = {"ply": "application/octet-stream", "pcd": "application/octet-stream", "obj": "text/plain", "glb": "model/gltf-binary",
        "stl": "model/stl", "tum": "text/plain", "csv": "text/csv", "json": "application/json", "zip": "application/zip"}
R_YUP = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], np.float64)


def _rot(a, yup):
    return (a @ R_YUP.T) if yup else a


# ------------------------------------------------------------------------------------------------ writers
def write_glb(path: Path, xyz, rgb=None, nrm=None, faces=None, yup=True):
    """glTF 2.0 binary: POSITION float32 (+NORMAL, COLOR_0 uint8 normalised), uint32 indices, mode 4 (triangles) or 0 (points)."""
    n = len(xyz)
    pos = np.empty((n, 3), np.float32)
    step = 2_000_000
    for s in range(0, n, step):
        pos[s:s + step] = _rot(xyz[s:s + step], yup)
    lo, hi = pos.min(0).tolist(), pos.max(0).tolist()
    nr = None
    if nrm is not None:
        nr = np.empty((n, 3), np.float32)
        for s in range(0, n, step):
            nr[s:s + step] = _rot(nrm[s:s + step].astype(np.float64), yup)
    views, acc, attrs = [], [], {}
    off = 0

    def add_view(arr, target):
        nonlocal off
        arr = np.ascontiguousarray(arr)
        views.append({"buffer": 0, "byteOffset": off, "byteLength": int(arr.nbytes), "target": target})
        off += (arr.nbytes + 3) & ~3
        return arr, len(views) - 1
    blobs = []
    a, v = add_view(pos, 34962); blobs.append(a)
    acc.append({"bufferView": v, "componentType": 5126, "count": n, "type": "VEC3", "min": lo, "max": hi}); attrs["POSITION"] = len(acc) - 1
    if nr is not None:
        a, v = add_view(nr, 34962); blobs.append(a)
        acc.append({"bufferView": v, "componentType": 5126, "count": n, "type": "VEC3"}); attrs["NORMAL"] = len(acc) - 1
    if rgb is not None:
        a, v = add_view(rgb.astype(np.uint8), 34962); blobs.append(a)
        acc.append({"bufferView": v, "componentType": 5121, "normalized": True, "count": n, "type": "VEC3"}); attrs["COLOR_0"] = len(acc) - 1
    prim = {"attributes": attrs, "mode": 4 if faces is not None else 0}
    if faces is not None:
        a, v = add_view(faces.astype(np.uint32, copy=False).reshape(-1), 34963); blobs.append(a)
        acc.append({"bufferView": v, "componentType": 5125, "count": int(faces.size), "type": "SCALAR"}); prim["indices"] = len(acc) - 1
    gltf = {"asset": {"version": "2.0", "generator": "insight_mapping.p15.exports"}, "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
            "meshes": [{"primitives": [prim]}], "accessors": acc, "bufferViews": views, "buffers": [{"byteLength": off}],
            "extras": {"frame": "y-up (VIO world z-up rotated: x,z,-y)" if yup else "VIO world z-up"}}
    if rgb is None:
        gltf["materials"] = [{"pbrMetallicRoughness": {"baseColorFactor": [0.75, 0.75, 0.75, 1], "metallicFactor": 0}}]
        prim["material"] = 0
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((-len(js)) % 4)
    with open(path, "wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, 12 + 8 + len(js) + 8 + off))
        f.write(struct.pack("<I4s", len(js), b"JSON")); f.write(js)
        f.write(struct.pack("<I4s", off, b"BIN\0"))
        for b in blobs:
            f.write(memoryview(b).cast("B")); f.write(b"\0" * (((b.nbytes + 3) & ~3) - b.nbytes))


def write_obj(path: Path, xyz, rgb=None, faces=None):
    with open(path, "w") as f:
        f.write("# P15 export, VIO world (or y-up if requested), metres. 'v x y z r g b' vertex colours (0..1)\n")
        for s in range(0, len(xyz), 500_000):
            blk = xyz[s:s + 500_000]
            if rgb is not None:
                arr = np.hstack([blk, rgb[s:s + 500_000] / 255.0]); fmt = "v %.5f %.5f %.5f %.4f %.4f %.4f"
            else:
                arr = blk; fmt = "v %.5f %.5f %.5f"
            np.savetxt(f, arr, fmt=fmt)
        if faces is not None:
            for s in range(0, len(faces), 500_000):
                np.savetxt(f, faces[s:s + 500_000].astype(np.int64) + 1, fmt="f %d %d %d")


def write_stl(path: Path, xyz, faces):
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    with open(path, "wb") as f:
        f.write(b"P15 binary STL export".ljust(80, b" ")); f.write(struct.pack("<I", len(faces)))
        for s in range(0, len(faces), 1_000_000):
            fc = faces[s:s + 1_000_000]; v = xyz[fc].astype(np.float32)
            nn = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]); nn /= np.maximum(np.linalg.norm(nn, axis=1, keepdims=True), 1e-20)
            a = np.zeros(len(fc), rec); a["n"] = nn; a["v"] = v
            f.write(a.tobytes())


# ------------------------------------------------------------------------------------------------ resolution
def _points_src(run, variant: str) -> tuple[Path, int | None]:
    p = assets.points_file(run.dir)
    if p is None:
        raise ExportError("run has no points layer", 404)
    if variant in ("original", "clean", "lod2"):
        return p, None
    if variant in ("lod0", "lod1"):
        return p, int(variant[3:])
    raise ExportError(f"points variant {variant!r} not available (original|lod0|lod1|lod2)", 404)


def _mesh_src(run, variant: str) -> Path:
    mv = assets.mesh_variants(run.dir)
    if variant not in mv:
        raise ExportError(f"mesh variant {variant!r} not available (have: {', '.join(mv) or 'none'})", 404)
    return mv[variant]


def _points_data(src: Path, lod: int | None):
    d = plyio.read_points(src, with_nrm=True)
    xyz, rgb, nrm, N = d["xyz"], d["rgb"], d["nrm"], d["n"]
    if lod is not None and N > assets.POINT_LOD[lod]:
        idx = np.sort(np.random.default_rng(assets.SEED).permutation(N)[:assets.POINT_LOD[lod]])
        xyz, rgb = xyz[idx], (rgb[idx] if rgb is not None else None); nrm = nrm[idx] if nrm is not None else None
    return xyz, rgb, nrm


def resolve(run, layer: str, variant: str = "original", fmt: str | None = None, frame: str | None = None, store=None, store_wait=3600) -> Export:
    """Return the file to send.  Conversions are built into run.cache_dir/exports with a lock (assets.AssetStore)."""
    layer = layer or "points"; variant = variant or "original"
    if frame not in (None, "world", "yup"):
        raise ExportError("frame must be world|yup")
    rid = run.run_id
    exp_dir = run.cache_dir / "exports"

    def cached(srcs: list[Path], ext: str, fn, tag: str):
        key = "".join(assets.src_key(s) for s in srcs)
        out = exp_dir / f"{tag}_{key[:10]}.{ext}"
        exp_dir.mkdir(parents=True, exist_ok=True)
        (store or _STORE).ensure(f"export:{rid}:{out.name}", out, lambda o, pr: _atomic(o, fn), wait_s=store_wait)
        return out

    if layer == "points":
        fmt = fmt or "ply"
        if fmt not in ("ply", "pcd", "obj", "glb"):
            raise ExportError("points formats: ply|pcd|obj|glb")
        src, lod = _points_src(run, variant)
        yup = (frame == "yup") if frame else (fmt == "glb")
        name = f"{rid}_points_{variant}{'_yup' if yup and fmt != 'glb' else ''}.{fmt}"
        if lod is None and not yup and fmt in ("ply", "pcd"):
            raw = run.dir / ("map.ply" if fmt == "ply" else "map.pcd")
            if raw.exists():
                return Export(raw, name)
        def conv(o):
            xyz, rgb, nrm = _points_data(src, lod)
            if fmt == "ply": plyio.write_ply(o, _rot(xyz, yup), rgb, _rot(nrm, yup) if nrm is not None else None)
            elif fmt == "pcd": plyio.write_pcd(o, _rot(xyz, yup), rgb, _rot(nrm, yup) if nrm is not None else None)
            elif fmt == "obj": write_obj(o, _rot(xyz, yup), rgb)
            else: write_glb(o, xyz, rgb, nrm, None, yup=yup)
        out = cached([src], fmt, conv, f"points_{variant}_{'y' if yup else 'w'}_{fmt}")
        return Export(out, name, MIME[fmt])

    if layer == "mesh":
        fmt = fmt or "ply"
        if fmt not in ("ply", "obj", "glb", "stl"):
            raise ExportError("mesh formats: ply|obj|glb|stl")
        src = _mesh_src(run, variant)
        yup = (frame == "yup") if frame else (fmt == "glb")
        name = f"{rid}_mesh_{variant}{'_yup' if yup and fmt != 'glb' else ''}.{fmt}"
        if fmt == "ply" and not yup:
            return Export(src, name)
        def conv(o):
            m = plyio.read_mesh(src)
            xyz = _rot(m["xyz"], yup); rgb = m["rgb"]
            if fmt == "ply": plyio.write_ply(o, xyz, rgb, _rot(m["nrm"], yup) if m["nrm"] is not None else None, m["faces"])
            elif fmt == "obj": write_obj(o, xyz, rgb, m["faces"])
            elif fmt == "stl": write_stl(o, xyz, m["faces"])
            else:
                nrm = m["nrm"] if m["nrm"] is not None else assets.vertex_normals(m["xyz"], m["faces"])
                write_glb(o, m["xyz"], rgb, nrm, m["faces"], yup=yup)
        out = cached([src], fmt, conv, f"mesh_{variant}_{'y' if yup else 'w'}_{fmt}")
        return Export(out, name, MIME[fmt])

    if layer == "trajectory":
        fmt = fmt or "tum"
        csvp = run.dir / "trajectory.csv"
        if not csvp.exists():
            raise ExportError("run has no trajectory", 404)
        if fmt == "csv": return Export(csvp, f"{rid}_trajectory.csv", MIME["csv"])
        if fmt == "tum":
            t = run.dir / "trajectory.tum"
            if t.exists(): return Export(t, f"{rid}_trajectory.tum", MIME["tum"])
            def conv(o):
                with open(csvp, newline="") as f, open(o, "w") as w:
                    for r in csv.DictReader(f):
                        w.write(f"{int(r['stamp_ns']) * 1e-9:.9f} " + " ".join(f"{float(r[k]):.7f}" for k in ("tx", "ty", "tz", "qx", "qy", "qz", "qw")) + "\n")
            return Export(cached([csvp], "tum", conv, "trajectory"), f"{rid}_trajectory.tum", MIME["tum"])
        if fmt == "json":
            return Export(assets.trajectory_cached(run.cache_dir, csvp), f"{rid}_trajectory.json", MIME["json"])
        raise ExportError("trajectory formats: tum|csv|json")

    if layer == "report":
        p = run.dir / "mapping_report.json"
        if not p.exists(): raise ExportError("run has no mapping_report.json", 404)
        return Export(p, f"{rid}_mapping_report.json", MIME["json"])

    if layer == "measurements":
        fmt = fmt or "csv"
        raise ExportError("internal: measurements are handled by resolve_measurements")

    raise ExportError("layer must be points|mesh|trajectory|report|measurements|bundle")


def measurements_export(run, items: list[dict], fmt: str) -> tuple[bytes, str, str]:
    if fmt == "json":
        return json.dumps(items, indent=1, ensure_ascii=False).encode(), f"{run.run_id}_measurements.json", MIME["json"]
    if fmt != "csv":
        raise ExportError("measurements formats: csv|json")
    cols = ["id", "label", "layer", "ax", "ay", "az", "bx", "by", "bz", "distance_m", "reference_m", "reference_source", "created",
            "pick_source", "pick_error_bound_m", "a_input_x", "a_input_y", "a_input_z", "b_input_x", "b_input_y", "b_input_z", "pick_error_kind"]
    bio = io.StringIO(); w = csv.writer(bio); w.writerow(cols)
    for m in items:
        w.writerow([m["id"], m.get("label"), m.get("layer"), *m["a"], *m["b"], f"{m['distance_m']:.6f}", m.get("reference_m"), m.get("reference_source"), m.get("created"),
                    m.get("pick_source"), m.get("pick_error_bound_m"), *(m.get("a_input") or [None] * 3), *(m.get("b_input") or [None] * 3), m.get("pick_error_kind")])
    return bio.getvalue().encode("utf-8-sig"), f"{run.run_id}_measurements.csv", MIME["csv"]


def bundle(run, items: list[dict]) -> Export:
    exp_dir = run.cache_dir / "exports"; exp_dir.mkdir(parents=True, exist_ok=True)
    for old in exp_dir.glob("bundle_*.zip"):
        try:
            if time.time() - old.stat().st_mtime > 3600: old.unlink()
        except OSError: pass
    out = exp_dir / f"bundle_{int(time.time() * 1000)}_{os.getpid()}.zip"
    mv = assets.mesh_variants(run.dir)
    best = "clean" if "clean" in mv else ("original" if "original" in mv else None)
    readme = (f"Run {run.run_id}\nCoordinates: VIO world, z up, metres (same as map.ply). Positions are not georeferenced.\n"
              f"mesh: {'mesh_clean.ply (post-processed)' if best == 'clean' else 'mesh.ply'}; mesh.ply original is the unmodified fusion output.\n")
    with zipfile.ZipFile(out, "w", allowZip64=True) as z:
        z.writestr("README.txt", readme)
        for name in ("run.json", "mapping_report.json", "mesh_quality.json", "trajectory.tum", "trajectory.csv"):
            p = run.file(name) if name == "run.json" else (run.dir / name)
            if p and Path(p).exists(): z.write(p, name, compress_type=zipfile.ZIP_DEFLATED)
        for name in ("map.ply", "mesh.ply", "mesh_clean.ply"):
            if (run.dir / name).exists(): z.write(run.dir / name, name, compress_type=zipfile.ZIP_STORED)
        z.writestr("measurements.json", measurements_export(run, items, "json")[0])
        z.writestr("measurements.csv", measurements_export(run, items, "csv")[0])
    return Export(out, f"{run.run_id}_bundle.zip", MIME["zip"], delete_after=True)


def _atomic(o: Path, fn):
    tmp = o.with_name(o.name + f".tmp{os.getpid()}")
    # converters write to a path with the right extension for format sniffing: keep extension last
    tmp = o.with_name(f"tmp{os.getpid()}_" + o.name)
    try:
        fn(tmp); os.replace(tmp, o)
    finally:
        if tmp.exists():
            try: tmp.unlink()
            except OSError: pass


_STORE = assets.AssetStore(max_parallel=2)
