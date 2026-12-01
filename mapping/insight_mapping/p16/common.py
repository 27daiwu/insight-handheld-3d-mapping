"""P1.6 B — shared helpers for the visual-quality tooling (CPU only; reuses frozen P1.4/P1.5 code read-only).

* ``sha256_file`` / ``write_manifest``  — every product file is an ADDITIONAL file; the manifest lists base file + sha256 + parameters
  so that nothing has to be "reverted": delete the extra files, the originals were never touched.
* ``load_mesh``                         — (V float64, F int64, C float32 0..1 | None)
* ``Session``                           — extracted cache + trajectory -> RGB / depth camera poses and ray-casting renders
* ``Scene``                             — Embree ray-casting scene of a mesh (render depth / triangle id / normals into any pinhole camera)
"""
from __future__ import annotations

import hashlib
import json
import time
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
import open3d.core as o3c

NO_HIT = 4294967295


def sha256_file(path, chunk=1 << 22) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        while True:
            b = f.read(chunk)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def write_manifest(path, base_file, outputs: dict, params: dict, tool: str, extra: dict | None = None) -> dict:
    """Manifest json: {"tool","created","base":{"file","sha256","bytes"},"outputs":{name:{"file","sha256","bytes"}},"params"}.
    ``outputs`` maps a label -> file path. The base file is only READ (hashed)."""
    base = Path(base_file)
    man = {"schema": "p16.manifest.v1", "tool": tool, "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
           "base": {"file": str(base.resolve()), "sha256": sha256_file(base), "bytes": base.stat().st_size},
           "outputs": {k: {"file": str(Path(v).resolve()), "sha256": sha256_file(v), "bytes": Path(v).stat().st_size} for k, v in outputs.items()},
           "params": params,
           "revert": "all outputs are separate files; delete them to revert. The base file is never modified (compare base.sha256)."}
    if extra:
        man.update(extra)
    Path(path).write_text(json.dumps(man, indent=1, default=float))
    return man


def verify_manifest(path) -> dict:
    """Re-hash base + outputs; -> {"base_ok","outputs_ok":{label:bool}}."""
    m = json.loads(Path(path).read_text())
    ok = {k: (Path(v["file"]).exists() and sha256_file(v["file"]) == v["sha256"]) for k, v in m["outputs"].items()}
    return {"base_ok": Path(m["base"]["file"]).exists() and sha256_file(m["base"]["file"]) == m["base"]["sha256"], "outputs_ok": ok}


def load_mesh(path, colors=True):
    from ..p15 import meshq_topo as T
    return T.load_mesh(path, colors)


def save_mesh(path, V, F, C=None, normals=True):
    from ..p15 import meshq_topo as T
    T.save_mesh(path, V, F, C, normals)


def to_o3d(V, F, C=None):
    from ..p15 import meshq_topo as T
    return T.to_o3d(V, F, C)


def jsonable(o):
    if isinstance(o, dict):
        return {str(k): jsonable(v) for k, v in o.items() if not str(k).startswith("_")}
    if isinstance(o, (list, tuple)):
        return [jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return jsonable(o.tolist())
    if isinstance(o, (np.floating, float)):
        return None if not np.isfinite(o) else float(o)
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


def dump_json(path, obj):
    Path(path).write_text(json.dumps(jsonable(obj), indent=1))


# ------------------------------------------------------------------------------------------------ ray casting
class Scene:
    """Ray-casting scene for a triangle mesh (float32 Embree)."""

    def __init__(self, V, F):
        self.V = np.asarray(V, np.float32)
        self.F = np.asarray(F, np.int64)
        self.sc = o3d.t.geometry.RaycastingScene()
        self.sc.add_triangles(o3c.Tensor(self.V), o3c.Tensor(self.F.astype(np.uint32)))

    def cast(self, K, T_wc, W, H, shift=(0.0, 0.0)):
        """Pinhole render (OpenCV pixel convention, pixel i centre at i). -> dict(z (H,W) float32 camera depth (inf = miss), tri (H,W) int64 (-1 miss),
        b1,b2 barycentric (H,W) float32, hit bool mask, ndc normals)"""
        K = np.array(K, np.float64).copy()
        K[0, 2] += 0.5 - shift[0]; K[1, 2] += 0.5 - shift[1]
        rays = self.sc.create_rays_pinhole(o3c.Tensor(K), o3c.Tensor(np.linalg.inv(T_wc)), W, H)
        ans = self.sc.cast_rays(rays)
        pid = ans["primitive_ids"].numpy().astype(np.int64)
        uv = ans["primitive_uvs"].numpy()
        t = ans["t_hit"].numpy()
        hit = pid != NO_HIT
        # t_hit is along the (non-normalised) ray direction: direction = K^-1 (u,v,1) rotated; camera z = t * dir_c.z
        # create_rays_pinhole normalises nothing: direction has z_c = 1, so t_hit = camera depth.
        z = np.where(hit, t, np.inf).astype(np.float32)
        tri = np.where(hit, pid, -1)
        return {"z": z, "tri": tri, "b1": uv[..., 0].astype(np.float32), "b2": uv[..., 1].astype(np.float32), "hit": hit}

    def closest(self, P):
        """-> (distance (n,), triangle id (n,)) exact unsigned point-to-surface distance."""
        a = self.sc.compute_closest_points(o3c.Tensor(np.asarray(P, np.float32)))
        d = np.linalg.norm(a["points"].numpy() - np.asarray(P, np.float32), axis=1)
        return d, a["primitive_ids"].numpy().astype(np.int64)


def shade(V, F, K, T_wc, W, H, scene: Scene | None = None, light=(0.3, -0.5, 0.8)):
    """Lambert-shaded grey image (uint8) of a mesh from a pinhole camera (CPU ray casting); light direction in the camera frame."""
    from ..p15 import meshq_topo as T
    sc = scene or Scene(V, F)
    r = sc.cast(K, T_wc, W, H)
    fn, _ = T.face_normals_area(np.asarray(V, np.float64), np.asarray(F, np.int64))
    img = np.full((H, W), 40, np.uint8)
    h = r["hit"]
    n_w = fn[r["tri"][h]]
    n_c = n_w @ T_wc[:3, :3]
    L = np.asarray(light, np.float64); L /= np.linalg.norm(L)
    v = -(np.asarray([0, 0, 1.0]))
    lam = np.abs(n_c @ L)
    img[h] = np.clip(45 + 200 * lam, 0, 255).astype(np.uint8)
    return img, r


# ------------------------------------------------------------------------------------------------ session
class Session:
    """Extracted cache + P1.4 trajectory -> RGB/depth cameras and poses (all VIO world, z up, metres).

    ``traj_csv`` is T_world_rgb at the RGB stamps (the P1.4 convention); the depth camera pose is pose(t_depth) @ T_rd."""

    def __init__(self, work_dir, traj_csv, rgb_scale=0.5):
        from ..extract import Extracted
        from ..calib import rectified_model
        from ..slam import pipeline as sp
        from .. import se3
        cd = Path(work_dir)
        if cd.name == "extracted":
            cd = cd.parent
        self.ex = Extracted(cd)
        self.se3 = se3
        c = rectified_model(self.ex.cams["rgb_info"])
        self.cam_rgb_full = c
        self.rgb_scale = rgb_scale
        self.cam_rgb = c.scaled(int(round(c.width * rgb_scale)), int(round(c.height * rgb_scale)))
        self.cam_d = rectified_model(self.ex.cams["depth_info"])
        self.T_rd = self.ex.tf.lookup(self.ex.cams["rgb_info"].frame_id, self.ex.cams["depth_info"].frame_id)
        self.ts, self.Tw = sp.read_trajectory_csv(traj_csv)
        self.ri = self.ex.index("rgb")
        self.di = self.ex.index("depth")
        lo, hi = self.ts[0], self.ts[-1]
        rs = np.asarray(self.ri["stamp_ns"], np.int64)
        ds = np.asarray(self.di["stamp_ns"], np.int64)
        self.rgb_idx = np.nonzero((rs >= lo) & (rs <= hi))[0]
        self.depth_idx = np.nonzero((ds >= lo) & (ds <= hi))[0]
        self.rgb_stamps = rs[self.rgb_idx]
        self.depth_stamps = ds[self.depth_idx]
        self._Trgb = None
        self._Tdep = None

    @property
    def T_wc_rgb(self):
        if self._Trgb is None:
            self._Trgb, *_ = self.se3.interpolate_poses(self.ts.astype(np.float64), self.Tw, self.rgb_stamps.astype(np.float64))
        return self._Trgb

    @property
    def T_wc_depth(self):
        if self._Tdep is None:
            T, *_ = self.se3.interpolate_poses(self.ts.astype(np.float64), self.Tw, self.depth_stamps.astype(np.float64))
            self._Tdep = T @ self.T_rd
        return self._Tdep

    def rgb_image(self, n, scale=None):
        """BGR uint8 of local RGB frame n at ``scale`` (default rgb_scale)."""
        s = self.rgb_scale if scale is None else scale
        im = self.ex.read(self.ri["file"][self.rgb_idx[n]])
        if s != 1.0:
            im = cv2.resize(im, (int(round(im.shape[1] * s)), int(round(im.shape[0] * s))), interpolation=cv2.INTER_AREA)
        return im

    def depth_image(self, n):
        """float32 metres (0 = invalid) of local depth frame n."""
        return self.ex.read(self.di["file"][self.depth_idx[n]]).astype(np.float32) / 1000.0

    def K_rgb(self, scale=None):
        s = self.rgb_scale if scale is None else scale
        c = self.cam_rgb_full
        K = c.K_mat.copy()
        K[:2] *= s          # (K[0,2],K[1,2] scale with the resolution; pixel centre convention: i -> i)
        return K, int(round(c.width * s)), int(round(c.height * s))


def gray(img_bgr):
    return cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY) if img_bgr.ndim == 3 else img_bgr


def fig_save(path, img):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, 88] if str(path).endswith(".jpg") else [])
    return str(path)


def label(img, text, org=(8, 22), scale=0.55):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), 1, cv2.LINE_AA)
    return img
