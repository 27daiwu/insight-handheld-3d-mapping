"""P1.5 C — streaming writers that produce the same files as ``o3d.io.write_point_cloud / write_triangle_mesh`` (binary PLY with
double xyz/normals + uchar rgb, binary PCD v0.7 float x6 + packed rgb, binary PLY mesh with ``list uchar uint``), so that
host RAM stays bounded for arbitrarily large maps: data is appended chunk by chunk, the header is written once the totals
are known (the block pipeline knows them before the first byte is written)."""
from __future__ import annotations

import numpy as np

PT_DTYPE = np.dtype([("x", "<f8"), ("y", "<f8"), ("z", "<f8"), ("nx", "<f8"), ("ny", "<f8"), ("nz", "<f8"),
                     ("r", "u1"), ("g", "u1"), ("b", "u1")])
FACE_DTYPE = np.dtype([("n", "u1"), ("a", "<u4"), ("b", "<u4"), ("c", "<u4")])


def to_u8(c):
    """Open3D PLY/PCD colour quantisation: round(clip(c, 0, 1) * 255)."""
    return np.floor(np.clip(np.asarray(c, np.float64), 0.0, 1.0) * 255.0 + 0.5).astype(np.uint8)


def point_records(P, N, C):
    r = np.empty(len(P), PT_DTYPE)
    r["x"], r["y"], r["z"] = P[:, 0], P[:, 1], P[:, 2]
    r["nx"], r["ny"], r["nz"] = N[:, 0], N[:, 1], N[:, 2]
    u = to_u8(C)
    r["r"], r["g"], r["b"] = u[:, 0], u[:, 1], u[:, 2]
    return r


class PlyPointWriter:
    def __init__(self, path, n_points):
        self.f = open(path, "wb")
        self.n_expected, self.n = int(n_points), 0
        h = ("ply\nformat binary_little_endian 1.0\ncomment Created by Open3D\n"
             f"element vertex {self.n_expected}\nproperty double x\nproperty double y\nproperty double z\n"
             "property double nx\nproperty double ny\nproperty double nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
             "end_header\n")
        self.f.write(h.encode("ascii"))

    def write(self, P, N, C):
        self.f.write(point_records(P, N, C).tobytes())
        self.n += len(P)

    def close(self):
        self.f.close()
        if self.n != self.n_expected:
            raise RuntimeError(f"PLY writer: {self.n} points written, header says {self.n_expected}")


class PcdPointWriter:
    def __init__(self, path, n_points):
        self.f = open(path, "wb")
        self.n_expected, self.n = int(n_points), 0
        h = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z normal_x normal_y normal_z rgb\n"
             "SIZE 4 4 4 4 4 4 4\nTYPE F F F F F F U\nCOUNT 1 1 1 1 1 1 1\n"
             f"WIDTH {self.n_expected}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {self.n_expected}\nDATA binary\n")
        self.f.write(h.encode("ascii"))

    def write(self, P, N, C):
        r = np.empty(len(P), np.dtype([("v", "<f4", 6), ("rgb", "<u4")]))
        r["v"] = np.concatenate([P, N], 1).astype(np.float32)
        u = to_u8(C).astype(np.uint32)
        r["rgb"] = (u[:, 0] << 16) | (u[:, 1] << 8) | u[:, 2]
        self.f.write(r.tobytes())
        self.n += len(P)

    def close(self):
        self.f.close()
        if self.n != self.n_expected:
            raise RuntimeError(f"PCD writer: {self.n} points written, header says {self.n_expected}")


class PlyMeshWriter:
    """Two-phase writer: ``write_vertices`` for every chunk first, then ``write_faces`` (PLY needs the vertex block first)."""

    def __init__(self, path, n_vertices, n_faces):
        self.f = open(path, "wb")
        self.nv_expected, self.nf_expected, self.nv, self.nf = int(n_vertices), int(n_faces), 0, 0
        h = ("ply\nformat binary_little_endian 1.0\ncomment Created by Open3D\n"
             f"element vertex {self.nv_expected}\nproperty double x\nproperty double y\nproperty double z\n"
             "property double nx\nproperty double ny\nproperty double nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
             f"element face {self.nf_expected}\nproperty list uchar uint vertex_indices\nend_header\n")
        self.f.write(h.encode("ascii"))

    def write_vertices(self, V, N, C):
        self.f.write(point_records(V, N, C).tobytes())
        self.nv += len(V)

    def write_faces(self, T):
        r = np.empty(len(T), FACE_DTYPE)
        r["n"] = 3
        r["a"], r["b"], r["c"] = T[:, 0], T[:, 1], T[:, 2]
        self.f.write(r.tobytes())
        self.nf += len(T)

    def close(self):
        self.f.close()
        if (self.nv, self.nf) != (self.nv_expected, self.nf_expected):
            raise RuntimeError(f"PLY mesh writer: wrote {self.nv} vertices / {self.nf} faces, header says "
                               f"{self.nv_expected} / {self.nf_expected}")


def ply_point_header(n):
    return ("ply\nformat binary_little_endian 1.0\ncomment Created by Open3D\n"
            f"element vertex {int(n)}\nproperty double x\nproperty double y\nproperty double z\n"
            "property double nx\nproperty double ny\nproperty double nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
            "end_header\n").encode("ascii")


def pcd_header(n):
    return ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z normal_x normal_y normal_z rgb\n"
            "SIZE 4 4 4 4 4 4 4\nTYPE F F F F F F U\nCOUNT 1 1 1 1 1 1 1\n"
            f"WIDTH {int(n)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {int(n)}\nDATA binary\n").encode("ascii")


def pcd_records(P, N, C):
    r = np.empty(len(P), np.dtype([("v", "<f4", 6), ("rgb", "<u4")]))
    r["v"] = np.concatenate([P, N], 1).astype(np.float32)
    u = to_u8(C).astype(np.uint32)
    r["rgb"] = (u[:, 0] << 16) | (u[:, 1] << 8) | u[:, 2]
    return r


def assemble(path, header: bytes, body_path, chunk=1 << 24):
    """header + body file -> final file (body file is removed)."""
    import os
    with open(path, "wb") as out, open(body_path, "rb") as b:
        out.write(header)
        while True:
            x = b.read(chunk)
            if not x:
                break
            out.write(x)
    os.remove(body_path)
