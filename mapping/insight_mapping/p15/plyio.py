"""Fast binary-PLY access via numpy memmap (P1.4 / Open3D files are binary_little_endian) with an Open3D fallback.

    h = header(path)                                  # elements, offsets, counts (header only, cheap)
    pts = read_points(path)    -> dict(xyz float64 (N,3) memmap-backed view-free array, rgb uint8|None, nrm float32|None, n)
    msh = read_mesh(path)      -> dict(xyz, rgb, nrm, faces uint32 (T,3), n, tri)
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

_T = {"char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1", "short": "<i2", "int16": "<i2", "ushort": "<u2", "uint16": "<u2",
      "int": "<i4", "int32": "<i4", "uint": "<u4", "uint32": "<u4", "float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8"}


class PlyError(Exception):
    pass


def header(path) -> dict:
    path = Path(path)
    elements, fmt, n = [], None, 0
    with open(path, "rb") as f:
        if f.readline().strip() != b"ply":
            raise PlyError("not a PLY file")
        n += 4
        while True:
            ln = f.readline()
            if not ln:
                raise PlyError("truncated PLY header")
            n += len(ln)
            t = ln.decode("ascii", "replace").split()
            if not t:
                continue
            if t[0] == "format":
                fmt = t[1]
            elif t[0] == "element":
                elements.append({"name": t[1], "count": int(t[2]), "props": []})
            elif t[0] == "property" and elements:
                if t[1] == "list":
                    elements[-1]["props"].append({"name": t[4], "list": (t[2], t[3])})
                else:
                    elements[-1]["props"].append({"name": t[2], "type": t[1]})
            elif t[0] == "end_header":
                break
    return {"format": fmt, "elements": elements, "header_len": n, "size": path.stat().st_size}


def counts(path) -> dict:
    h = header(path)
    d = {e["name"]: e["count"] for e in h["elements"]}
    return {"vertices": d.get("vertex", 0), "faces": d.get("face", 0)}


def _vertex_dtype(el):
    try:
        return np.dtype([(p["name"], _T[p["type"]]) for p in el["props"]])
    except KeyError:
        raise PlyError("unsupported vertex property type")


def _open3d_points(path):
    import open3d as o3d
    pc = o3d.io.read_point_cloud(str(path))
    xyz = np.asarray(pc.points, dtype=np.float64)
    rgb = (np.clip(np.asarray(pc.colors), 0, 1) * 255 + 0.5).astype(np.uint8) if pc.has_colors() else None
    nrm = np.asarray(pc.normals, dtype=np.float32) if pc.has_normals() else None
    return {"xyz": xyz, "rgb": rgb, "nrm": nrm, "n": len(xyz)}


def _cols(mm, names):
    return all(k in mm.dtype.names for k in names)


def _vertex_fields(mm):
    n = len(mm)
    xyz = np.empty((n, 3), np.float64)
    for i, k in enumerate("xyz"):
        xyz[:, i] = mm[k]
    rgb = None
    for names in (("red", "green", "blue"), ("r", "g", "b")):
        if _cols(mm, names):
            rgb = np.empty((n, 3), np.uint8)
            for i, k in enumerate(names):
                a = mm[k]
                rgb[:, i] = a if a.dtype == np.uint8 else np.clip(a * 255 + 0.5, 0, 255)
            break
    nrm = None
    if _cols(mm, ("nx", "ny", "nz")):
        nrm = np.empty((n, 3), np.float32)
        for i, k in enumerate(("nx", "ny", "nz")):
            nrm[:, i] = mm[k]
    return xyz, rgb, nrm


def memmap_vertices(path, h=None):
    h = h or header(path)
    if h["format"] != "binary_little_endian":
        raise PlyError("not binary little endian")
    el = next((e for e in h["elements"] if e["name"] == "vertex"), None)
    if el is None or any("list" in p for p in el["props"]):
        raise PlyError("no plain vertex element")
    dt = _vertex_dtype(el)
    if h["header_len"] + el["count"] * dt.itemsize > h["size"]:
        raise PlyError("file truncated")
    return np.memmap(path, mode="r", dtype=dt, offset=h["header_len"], shape=(el["count"],)), dt


def read_points(path, with_nrm=False) -> dict:
    """Return the vertices of a PLY (cloud or mesh) as dense arrays: xyz float64, rgb uint8|None, nrm float32|None."""
    try:
        mm, _ = memmap_vertices(path)
        xyz, rgb, nrm = _vertex_fields(mm)
        del mm
        return {"xyz": xyz, "rgb": rgb, "nrm": nrm if with_nrm else None, "n": len(xyz)}
    except PlyError:
        d = _open3d_points(path)
        if not with_nrm: d["nrm"] = None
        return d


def read_mesh(path) -> dict:
    h = header(path)
    try:
        mm, dt = memmap_vertices(path, h)
        fe = next((e for e in h["elements"] if e["name"] == "face"), None)
        if fe is None or len(fe["props"]) != 1 or "list" not in fe["props"][0]:
            raise PlyError("no simple face list")
        ct, it = fe["props"][0]["list"]
        idt = np.dtype(_T[it]); cdt = np.dtype(_T[ct])
        off = h["header_len"] + len(mm) * dt.itemsize
        rec = np.dtype([("n", cdt), ("i", idt, (3,))])
        if off + fe["count"] * rec.itemsize != h["size"]:
            raise PlyError("non-triangle faces")
        fm = np.memmap(path, mode="r", dtype=rec, offset=off, shape=(fe["count"],))
        if fe["count"] and (fm["n"][:1000] != 3).any():
            raise PlyError("non-triangle faces")
        faces = np.ascontiguousarray(fm["i"]).astype(np.uint32, copy=False)
        if fe["count"] and (fm["n"] != 3).any():
            raise PlyError("non-triangle faces")
        xyz, rgb, nrm = _vertex_fields(mm)
        return {"xyz": xyz, "rgb": rgb, "nrm": nrm, "faces": faces, "n": len(xyz), "tri": len(faces)}
    except PlyError:
        import open3d as o3d
        m = o3d.io.read_triangle_mesh(str(path))
        xyz = np.asarray(m.vertices, dtype=np.float64)
        rgb = (np.clip(np.asarray(m.vertex_colors), 0, 1) * 255 + 0.5).astype(np.uint8) if m.has_vertex_colors() else None
        nrm = np.asarray(m.vertex_normals, dtype=np.float32) if m.has_vertex_normals() else None
        f = np.asarray(m.triangles).astype(np.uint32)
        return {"xyz": xyz, "rgb": rgb, "nrm": nrm, "faces": f, "n": len(xyz), "tri": len(f)}


def bbox_of(path) -> list:
    """Vertex bbox of a PLY without loading it (memmap column min/max)."""
    try:
        mm, _ = memmap_vertices(path)
        lo = [float(np.min(mm[k])) for k in "xyz"]; hi = [float(np.max(mm[k])) for k in "xyz"]
    except PlyError:
        p = read_points(path); lo, hi = p["xyz"].min(0).tolist(), p["xyz"].max(0).tolist()
    return [lo, hi]


# --------------------------------------------------------------------------------------------- writers
def write_ply(path, xyz, rgb=None, nrm=None, faces=None):
    """Binary little-endian PLY, float32 positions/normals, uchar colours (own writer: streaming, no Open3D copies)."""
    n = len(xyz)
    props = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    if nrm is not None: props += [("nx", "<f4"), ("ny", "<f4"), ("nz", "<f4")]
    if rgb is not None: props += [("red", "u1"), ("green", "u1"), ("blue", "u1")]
    names = {"<f4": "float", "u1": "uchar"}
    hdr = ["ply", "format binary_little_endian 1.0", "comment P15 export", f"element vertex {n}"]
    hdr += [f"property {names[t]} {k}" for k, t in props]
    if faces is not None:
        hdr += [f"element face {len(faces)}", "property list uchar uint vertex_indices"]
    hdr.append("end_header")
    dt = np.dtype(props)
    with open(path, "wb") as f:
        f.write(("\n".join(hdr) + "\n").encode())
        step = 1_000_000
        for s in range(0, n, step):
            e = min(n, s + step); a = np.empty(e - s, dt)
            a["x"], a["y"], a["z"] = xyz[s:e, 0], xyz[s:e, 1], xyz[s:e, 2]
            if nrm is not None: a["nx"], a["ny"], a["nz"] = nrm[s:e, 0], nrm[s:e, 1], nrm[s:e, 2]
            if rgb is not None: a["red"], a["green"], a["blue"] = rgb[s:e, 0], rgb[s:e, 1], rgb[s:e, 2]
            f.write(a.tobytes())
        if faces is not None:
            rec = np.dtype([("n", "u1"), ("i", "<u4", (3,))])
            for s in range(0, len(faces), step):
                e = min(len(faces), s + step); a = np.empty(e - s, rec); a["n"] = 3; a["i"] = faces[s:e]
                f.write(a.tobytes())


def write_pcd(path, xyz, rgb=None, nrm=None):
    """Binary PCD v0.7 (x y z [normal_x..] [rgb packed float]), same field layout as Open3D."""
    n = len(xyz)
    fields = ["x", "y", "z"]; dts = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    if nrm is not None:
        fields += ["normal_x", "normal_y", "normal_z"]; dts += [("normal_x", "<f4"), ("normal_y", "<f4"), ("normal_z", "<f4")]
    if rgb is not None:
        fields.append("rgb"); dts.append(("rgb", "<u4"))
    k = len(fields)
    hdr = (f"# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS {' '.join(fields)}\nSIZE {' '.join(['4'] * k)}\n"
           f"TYPE {' '.join('U' if f == 'rgb' else 'F' for f in fields)}\nCOUNT {' '.join(['1'] * k)}\nWIDTH {n}\nHEIGHT 1\n"
           f"VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    dt = np.dtype(dts)
    with open(path, "wb") as f:
        f.write(hdr.encode())
        for s in range(0, n, 1_000_000):
            e = min(n, s + 1_000_000); a = np.empty(e - s, dt)
            a["x"], a["y"], a["z"] = xyz[s:e, 0], xyz[s:e, 1], xyz[s:e, 2]
            if nrm is not None: a["normal_x"], a["normal_y"], a["normal_z"] = nrm[s:e, 0], nrm[s:e, 1], nrm[s:e, 2]
            if rgb is not None:
                c = rgb[s:e].astype(np.uint32); a["rgb"] = (c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]
            f.write(a.tobytes())
