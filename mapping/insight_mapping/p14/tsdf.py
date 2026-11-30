"""P1.4 C — reusable CUDA TSDF fusion with per-pixel weights, depth-adaptive truncation and calibrated colour.

Integration is a custom Open3D tensor kernel (VoxelBlockGrid.compute_unique_block_coordinates + hashmap activate/find +
voxel_coordinates_and_flattened_indices + tensor indexing, cf. Open3D examples/t_reconstruction_system/integrate_custom.py),
so every depth pixel carries its own weight w(u,v) and truncation band tau(u,v):

    sdf   = z_meas(u,v) - z_voxel           (projective, along the optical axis)
    obs   = clip(sdf, -, tau(u,v)) / tau_max  (stored normalised by the GLOBAL tau_max so one zero crossing semantic holds)
    keep  = z_meas > 0  and  sdf >= -tau(u,v)
    tsdf  = (tsdf*W + obs*w) / (W + w);   W = min(W + w, max_weight)

Colour: RGB is NOT pixel aligned with depth.  Each depth pixel gets its colour by transforming its 3-D point with the
TF extrinsic RGB<-depth and the trajectory pose at the RGB stamp, projecting into the (half-res) RGB image, and a z-buffer
visibility test against the depth registered into the RGB camera (``p13.fuse.Frames.colour``).  Pixels without a visible
colour do not update the colour channel (separate colour weight ``cw``).

Public API
----------
    cfg = TSDFConfig()                                  # defaults == recommended configuration (depth_study/summary.json)
    rep = fuse_session(Extracted(work), traj_csv, out_dir, cfg)
    -> out_dir/map.ply, map.pcd (coloured TSDF surface points + normals), mesh.ply (coloured marching-cubes mesh),
       report dict (also out_dir/fuse_report.json): timings, GPU memory (this process), points, frame/pixel retention ...

The trajectory csv is the P1.3 format (stamp_ns,tx..qw = T_world_rgb at RGB stamps, ``p13.fuse.write_traj``); depth poses
are interpolated at the depth stamps and composed with TF.  No depth ICP is done here.
"""
from __future__ import annotations

import json
import os
import subprocess
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
import open3d.core as o3c

from ..p13 import fuse as p13fuse
from ..recon import fusion as F
from . import depthq as dq


@dataclass
class TSDFConfig:
    """Fusion configuration.  The defaults are the P1.4-C recommended values (wall_test search, cross-checked on
    scale_test / room_loop)."""
    voxel: float = 0.01                 # [m]
    block_resolution: int = 8
    block_count: int = 40000            # initial hash capacity (fuse_session pre-sizes it from a dry allocation pass)
    gpu_budget_mib: float = 6000.0      # voxel-block memory budget; fuse_session coarsens the voxel if exceeded
    auto_voxel: bool = True             # allow voxel -> 1.5x / 2x / 3x when the dry pass predicts > gpu_budget_mib
    # truncation: tau(z) = clip(trunc_k * sigma_t(z), trunc_min, trunc_max),  sigma_t(z) = trunc_a + trunc_b*z^2
    trunc_mode: str = "adaptive"        # fixed (tau = trunc_max everywhere) | adaptive
    trunc_min: float = 0.03
    trunc_max: float = 0.15
    trunc_k: float = 3.0
    trunc_a: float = 0.0
    trunc_b: float = 0.04               # wall_test effective (low-frequency) depth error ~ 4 % z  -> 0.04 z^2 near 1 m
    # per-pixel observation weight w = w_z * w_border * w_angle
    weight_mode: str = "const"          # const | sigma (w_z = (sigma(z_ref)/sigma(z))^2, clipped)
    sigma_a: float = 0.0005             # weight noise model sigma(z) = a + b z^2 (depthq.SigmaModel)
    sigma_b: float = 0.0012
    weight_z_ref: float = 1.0
    weight_clip: tuple = (0.05, 4.0)
    border_falloff_px: int = 80         # linear weight ramp from the image border (0 = off); stereo edges are worse
    border_min_weight: float = 0.2
    radial_sigma: float = 0.9           # >0: w *= exp(-rho^2 / (2 s^2)), rho = normalised image radius (1 = mid-edge)
    angle_weight: bool = False          # multiply by |cos(normal, ray)| (from depth gradients)
    max_weight: float = 0.0             # cap accumulated weight (0 = no cap)
    min_weight: float = 5.0             # extraction threshold (accumulated weight)
    # depth pre-filter chain (depthq.FilterConfig)
    filt: dq.FilterConfig = field(default_factory=dq.FilterConfig)
    # frames / colour / outputs
    frame_stride: int = 1
    color: bool = True
    rgb_scale: float = 0.5
    max_rgb_dt_ms: float = 20.0
    mesh: bool = True
    mesh_min_triangles: int = 200
    split_half: bool = False            # also fuse even / odd frames into two extra grids (ghosting metric)
    device: str = "CUDA:0"

    def sigma(self):
        return dq.SigmaModel(self.sigma_a, self.sigma_b)


def cfg_from_dict(d: dict) -> TSDFConfig:
    d = dict(d); f = d.pop("filt", None)
    c = TSDFConfig(**{k: v for k, v in d.items() if k in TSDFConfig.__dataclass_fields__})
    if f is not None:
        c.filt = f if isinstance(f, dq.FilterConfig) else dq.FilterConfig(**f)
    if isinstance(c.weight_clip, list):
        c.weight_clip = tuple(c.weight_clip)
    return c


def gpu_mem_this_process_mib():
    """GPU memory held by THIS process (nvidia-smi compute-apps), None if unavailable."""
    try:
        out = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10).stdout
        for ln in out.strip().splitlines():
            p, m = [x.strip() for x in ln.split(",")]
            if int(p) == os.getpid():
                return float(m)
        return 0.0
    except Exception:
        return None


# ------------------------------------------------------------------------------------------------ per-pixel maps
def trunc_map(z, cfg: TSDFConfig):
    if cfg.trunc_mode == "fixed":
        return np.full(z.shape, cfg.trunc_max, np.float32)
    t = cfg.trunc_k * (cfg.trunc_a + cfg.trunc_b * z.astype(np.float32) ** 2)
    return np.clip(t, cfg.trunc_min, cfg.trunc_max).astype(np.float32)


_BORDER_CACHE = {}


def weight_map(z, cfg: TSDFConfig, K=None):
    w = np.ones(z.shape, np.float32)
    if cfg.weight_mode == "sigma":
        s = cfg.sigma()
        w = (s(cfg.weight_z_ref) / s(np.maximum(z, 0.05))) ** 2
        w = np.clip(w, *cfg.weight_clip).astype(np.float32)
    elif cfg.weight_mode != "const":
        raise ValueError(cfg.weight_mode)
    if cfg.border_falloff_px > 0:
        key = (z.shape, cfg.border_falloff_px, cfg.border_min_weight)
        if key not in _BORDER_CACHE:
            H, W = z.shape
            uu, vv = np.meshgrid(np.arange(W), np.arange(H))
            b = np.minimum.reduce([uu, vv, W - 1 - uu, H - 1 - vv]).astype(np.float32)
            _BORDER_CACHE[key] = np.clip(b / cfg.border_falloff_px, cfg.border_min_weight, 1.0).astype(np.float32)
        w = w * _BORDER_CACHE[key]
    if cfg.radial_sigma > 0:
        key = ("rad", z.shape, cfg.radial_sigma, None if K is None else (K[0, 2], K[1, 2]))
        if key not in _BORDER_CACHE:
            H, W = z.shape
            cx, cy = (W / 2, H / 2) if K is None else (K[0, 2], K[1, 2])
            uu, vv = np.meshgrid(np.arange(W), np.arange(H))
            rho2 = ((uu - cx) / (W / 2)) ** 2 + ((vv - cy) / (H / 2)) ** 2
            _BORDER_CACHE[key] = np.exp(-rho2 / (2 * cfg.radial_sigma ** 2)).astype(np.float32)
        w = w * _BORDER_CACHE[key]
    if cfg.angle_weight and K is not None:
        H, W = z.shape
        uu, vv = np.meshgrid(np.arange(W), np.arange(H))
        X = np.stack([(uu - K[0, 2]) * z / K[0, 0], (vv - K[1, 2]) * z / K[1, 1], z], -1).astype(np.float32)
        dx = np.zeros_like(X); dy = np.zeros_like(X)
        dx[:, 1:-1] = X[:, 2:] - X[:, :-2]; dy[1:-1] = X[2:] - X[:-2]
        n = np.cross(dx, dy); n /= np.linalg.norm(n, axis=-1, keepdims=True) + 1e-12
        ray = X / (np.linalg.norm(X, axis=-1, keepdims=True) + 1e-12)
        w = w * np.clip(np.abs((n * ray).sum(-1)), 0.2, 1.0)
    return np.where(z > 0, w, 0).astype(np.float32)


# ------------------------------------------------------------------------------------------------ the volume
class WeightedTSDF:
    """VoxelBlockGrid with attributes tsdf, weight, color (0..255 RGB), cw (colour weight); custom per-pixel integration."""

    def __init__(self, cfg: TSDFConfig, K: np.ndarray, shape):
        self.cfg = cfg
        self.dev = o3c.Device(cfg.device)
        self.vbg = o3d.t.geometry.VoxelBlockGrid(
            attr_names=("tsdf", "weight", "color", "cw"),
            attr_dtypes=(o3c.float32, o3c.float32, o3c.float32, o3c.float32),
            attr_channels=((1), (1), (3), (1)),
            voxel_size=cfg.voxel, block_resolution=cfg.block_resolution, block_count=cfg.block_count, device=self.dev)
        self.K = K
        self.intr64 = o3c.Tensor(K, o3c.float64)
        self.intr = o3c.Tensor(K.astype(np.float32), device=self.dev)
        self.H, self.W = shape
        self.tau_max = cfg.trunc_max
        self.mult = float(cfg.trunc_max / cfg.voxel)
        self.frames = 0

    def integrate(self, z, T_wd, w_img, tau_img, col_img=None, col_mask=None):
        """z (H,W) metres; T_wd world<-depth; w_img / tau_img per-pixel weight and truncation; col_img (H,W,3) 0..255 (Open3D divides by 255 on extraction)."""
        if not np.any(z > 0):
            return
        dev = self.dev
        zmm = o3d.t.geometry.Image(o3c.Tensor(np.round(z * 1000).astype(np.uint16), device=dev))
        T_dw = np.linalg.inv(T_wd)
        ext64 = o3c.Tensor(T_dw, o3c.float64)
        dmax = float(z.max()) + 0.01
        coords = self.vbg.compute_unique_block_coordinates(zmm, self.intr64, ext64, 1000.0, dmax, self.mult)
        hm = self.vbg.hashmap()
        hm.activate(coords)
        buf, _ = hm.find(coords)
        vox, vidx = self.vbg.voxel_coordinates_and_flattened_indices(buf)
        ext = o3c.Tensor(T_dw.astype(np.float32), device=dev)
        xyz = ext[:3, :3] @ vox.T() + ext[:3, 3:]
        uvd = self.intr @ xyz
        d = uvd[2]
        u = (uvd[0] / d).round().to(o3c.int64)
        v = (uvd[1] / d).round().to(o3c.int64)
        mp = (d > 0) & (u >= 0) & (v >= 0) & (u < self.W) & (v < self.H)
        up, vp, dp = u[mp], v[mp], d[mp]
        zt = o3c.Tensor(z.astype(np.float32), device=dev)
        wt = o3c.Tensor(w_img.astype(np.float32), device=dev)
        tt = o3c.Tensor(tau_img.astype(np.float32), device=dev)
        zr = zt[vp, up]
        tau = tt[vp, up]
        sdf = zr - dp
        inl = (zr > 0) & (sdf >= -tau)
        big = sdf > tau
        sdf[big] = tau[big]
        sdf = sdf / self.tau_max
        idx = vidx[mp][inl]
        wo = wt[vp, up][inl].reshape((-1, 1)).clip(1e-4, 1e9)
        obs = sdf[inl].reshape((-1, 1))
        W = self.vbg.attribute("weight").reshape((-1, 1))
        T = self.vbg.attribute("tsdf").reshape((-1, 1))
        w0 = W[idx]
        wn = w0 + wo
        T[idx] = (T[idx] * w0 + obs * wo) / wn
        if self.cfg.max_weight > 0:
            wn = wn.clip(0.0, float(self.cfg.max_weight))
        W[idx] = wn
        if col_img is not None:
            # colour only from voxels within half a truncation band of the observed surface
            ct = o3c.Tensor(col_img.astype(np.float32), device=dev)
            cm = o3c.Tensor(col_mask.astype(np.bool_), device=dev)
            near = (o3c.Tensor.abs(sdf[inl] * self.tau_max) < tau[inl] * 0.5) & cm[vp, up][inl]
            ci = idx[near]
            if ci.shape[0] > 0:
                CW = self.vbg.attribute("cw").reshape((-1, 1)); C = self.vbg.attribute("color").reshape((-1, 3))
                c0 = CW[ci]; wc = wo[near]
                cn = c0 + wc
                C[ci] = (C[ci] * c0 + ct[vp, up][inl][near] * wc) / cn
                CW[ci] = cn
        self.frames += 1

    ATTRS = (("tsdf", 1), ("weight", 1), ("color", 3), ("cw", 1))
    MAX_EXTRACT_BLOCKS = 200000     # Open3D CUDA marching cubes fails ("assistance mesh structure") around ~5e5 blocks

    def prune(self) -> int:
        """Erase blocks whose max weight < min_weight (never extractable).  Returns the number of erased blocks."""
        hm = self.vbg.hashmap()
        buf = hm.active_buf_indices().to(o3c.int64)
        if buf.shape[0] == 0:
            return 0
        R = self.cfg.block_resolution ** 3
        W = self.vbg.attribute("weight").reshape((-1, R))[buf]
        drop = W.max(dim=[1]) < float(self.cfg.min_weight)
        keys = hm.key_tensor()[buf][drop]
        n = int(keys.shape[0])
        if n:
            hm.erase(keys)
        return n

    def _sub_grid(self, keys):
        sub = o3d.t.geometry.VoxelBlockGrid(
            attr_names=tuple(a for a, _ in self.ATTRS), attr_dtypes=(o3c.float32,) * 4, attr_channels=tuple((c) for _, c in self.ATTRS),
            voxel_size=self.cfg.voxel, block_resolution=self.cfg.block_resolution, block_count=int(keys.shape[0]) + 1000, device=self.dev)
        sub.hashmap().activate(keys)
        bs, _ = sub.hashmap().find(keys); bsrc, _ = self.vbg.hashmap().find(keys)
        bs, bsrc = bs.to(o3c.int64), bsrc.to(o3c.int64)
        R = self.cfg.block_resolution ** 3
        for a, c in self.ATTRS:
            dst = sub.attribute(a).reshape((-1, R * c))
            dst[bs] = self.vbg.attribute(a).reshape((-1, R * c))[bsrc]
        return sub

    def _chunks(self):
        """None if the grid is small enough, else a list of (key tensor incl. 1-block overlap, lo, hi, axis) slabs."""
        hm = self.vbg.hashmap()
        buf = hm.active_buf_indices().to(o3c.int64)
        nb = int(buf.shape[0])
        if nb <= self.MAX_EXTRACT_BLOCKS:
            return None
        keys = hm.key_tensor()[buf]
        kn = keys.cpu().numpy()
        ax = int(np.argmax(np.ptp(kn, axis=0)))
        n = int(np.ceil(nb / (0.8 * self.MAX_EXTRACT_BLOCKS)))
        edges = np.unique(np.quantile(kn[:, ax], np.linspace(0, 1, n + 1)).round().astype(int))
        edges[-1] = kn[:, ax].max() + 1
        out = []
        for lo, hi in zip(edges[:-1], edges[1:]):
            m = (kn[:, ax] >= lo - 1) & (kn[:, ax] < hi + 1)
            out.append((o3c.Tensor(kn[m], device=self.dev), lo, hi, ax))
        return out

    def _extract(self, kind):
        chunks = self._chunks()
        bs = self.cfg.voxel * self.cfg.block_resolution
        if chunks is None:
            g = self.vbg.extract_point_cloud(weight_threshold=self.cfg.min_weight) if kind == "pcd" else \
                self.vbg.extract_triangle_mesh(weight_threshold=self.cfg.min_weight)
            return g.to_legacy()
        merged = o3d.geometry.PointCloud() if kind == "pcd" else o3d.geometry.TriangleMesh()
        for keys, lo, hi, ax in chunks:
            sub = self._sub_grid(keys)
            if kind == "pcd":
                g = sub.extract_point_cloud(weight_threshold=self.cfg.min_weight).to_legacy()
                P = np.asarray(g.points)
                g = g.select_by_index(np.nonzero((P[:, ax] >= lo * bs) & (P[:, ax] < hi * bs))[0])
            else:
                g = sub.extract_triangle_mesh(weight_threshold=self.cfg.min_weight).to_legacy()
                V = np.asarray(g.vertices); T = np.asarray(g.triangles)
                if len(T):
                    cen = V[T].mean(1)[:, ax]
                    g.remove_triangles_by_mask((cen < lo * bs) | (cen >= hi * bs))
                    g.remove_unreferenced_vertices()
            merged += g
            del sub
            o3c.cuda.release_cache()
        if kind == "mesh":
            merged.remove_duplicated_vertices()
        return merged

    def point_cloud(self):
        return self._extract("pcd")

    def mesh(self):
        return self._extract("mesh")

    def active_blocks(self):
        return int(self.vbg.hashmap().size())


# ------------------------------------------------------------------------------------------------ session fusion
def depth_colour(fr: p13fuse.Frames, n, z, T_wd, tol=0.03, tol_rel=0.03):
    """Depth-aligned colour image (H,W,3 float 0..255) + mask.

    Every valid depth pixel -> world (pose at the DEPTH stamp) -> RGB camera at the RGB stamp (trajectory pose; the
    trajectory is T_world_rgb) -> half-res RGB pixel.  Visibility: z-buffer of the same projected points in the RGB image
    (nearest wins, 3x3 min-filter closes splat holes); a pixel is coloured only if it is within tol + tol_rel*z of the
    z-buffer, so surfaces occluded from the RGB viewpoint never receive foreground colour."""
    H, W = z.shape
    col = np.zeros((H, W, 3), np.float32); m = np.zeros((H, W), bool)
    k, j, t = fr.items[n]
    if j is None:
        return col, m
    P, v, u = dq.backproject(z, fr.cam_d.K_mat.astype(np.float64), 1)
    if len(P) == 0:
        return col, m
    cc = fr.cam_c
    img = fr.ex.read(fr.ri["file"][j])
    img = cv2.resize(img, (cc.width, cc.height), interpolation=cv2.INTER_AREA)
    T_cw = np.linalg.inv(fr.pose(int(fr.ri["stamp_ns"][j])))
    T_cd = T_cw @ T_wd
    Q = (P @ T_cd[:3, :3].T + T_cd[:3, 3]).astype(np.float32)
    zc = Q[:, 2]
    ok = zc > 0.05
    uc = np.full(len(Q), -1, np.int64); vc = np.full(len(Q), -1, np.int64)
    uc[ok] = np.round(Q[ok, 0] / zc[ok] * cc.fx + cc.cx).astype(np.int64)
    vc[ok] = np.round(Q[ok, 1] / zc[ok] * cc.fy + cc.cy).astype(np.int64)
    ok &= (uc >= 0) & (uc < cc.width) & (vc >= 0) & (vc < cc.height)
    idx = np.nonzero(ok)[0]
    order = idx[np.argsort(-zc[idx])]            # far first; later (nearer) writes win
    zb = np.full((cc.height, cc.width), 1e6, np.float32)
    zb[vc[order], uc[order]] = zc[order]
    zb = cv2.erode(zb, np.ones((3, 3), np.uint8))
    vis = idx[zc[idx] <= zb[vc[idx], uc[idx]] + tol + tol_rel * zc[idx]]
    col[v[vis], u[vis]] = img[vc[vis], uc[vis], ::-1].astype(np.float32)    # BGR -> RGB, 0..255
    m[v[vis], u[vis]] = True
    return col, m


BYTES_PER_VOXEL = 24        # tsdf f32 + weight f32 + colour 3xf32 + colour weight f32


def plan_allocation(ex, fr, sel, cfg: TSDFConfig, K, every: int = 2) -> dict:
    """Dry allocation pass (weight-only grid, range-gated raw depth, every `every`-th selected frame) -> number of voxel
    blocks the fusion will touch, the predicted GPU memory, the voxel to use under cfg.gpu_budget_mib and a block_count
    that avoids hash-map rehash peaks (a rehash briefly needs old+new buffers)."""
    dev = o3c.Device(cfg.device)
    v = o3d.t.geometry.VoxelBlockGrid(attr_names=("weight",), attr_dtypes=(o3c.float32,), attr_channels=((1),),
                                      voxel_size=cfg.voxel, block_resolution=cfg.block_resolution, block_count=50000, device=dev)
    intr = o3c.Tensor(K, o3c.float64)
    mult = float(cfg.trunc_max / cfg.voxel)
    for n in sel[::every]:
        k = fr.items[n][0]
        z = ex.read(fr.di["file"][k])
        z[(z < cfg.filt.depth_min * 1000) | (z > cfg.filt.depth_max * 1000)] = 0
        if not z.any():
            continue
        T_dw = np.linalg.inv(fr.pose(fr.items[n][2]) @ fr.T_rd)
        c = v.compute_unique_block_coordinates(o3d.t.geometry.Image(o3c.Tensor(z, device=dev)), intr,
                                               o3c.Tensor(T_dw, o3c.float64), 1000.0, float(z.max()) / 1000 + 0.01, mult)
        v.hashmap().activate(c)
    nb = int(v.hashmap().size() * (1.0 + 0.1 * (every > 1)))
    del v
    o3c.cuda.release_cache()
    per_block = cfg.block_resolution ** 3 * BYTES_PER_VOXEL / 2 ** 20
    grids = 3 if cfg.split_half else 1
    overhead = 900.0
    voxel, pred = cfg.voxel, []
    for f in ((1.0, 1.5, 2.0, 3.0) if cfg.auto_voxel else (1.0,)):
        b = nb / f ** 2      # surface blocks scale ~ 1/voxel^2 (the band in voxels is constant only if trunc scales; conservative)
        m = b * per_block * grids + overhead
        pred.append(m)
        voxel = round(cfg.voxel * f, 4)
        if m <= cfg.gpu_budget_mib:
            break
    nb_used = int(nb / (voxel / cfg.voxel) ** 2)
    return {"blocks_at_requested_voxel": nb, "requested_voxel": cfg.voxel, "voxel": voxel, "predicted_mib": pred,
            "block_count": int(nb_used * 1.2) + 2000, "budget_mib": cfg.gpu_budget_mib}


def fill_missing_colour(geom, radius=0.05, grey=0.5):
    """Points/vertices never seen by the (narrower-FOV) RGB camera have colour 0: copy the nearest coloured neighbour
    within `radius`, else mid-grey.  Returns the fraction that had no direct colour."""
    is_mesh = isinstance(geom, o3d.geometry.TriangleMesh)
    P = np.asarray(geom.vertices if is_mesh else geom.points)
    C = np.asarray(geom.vertex_colors if is_mesh else geom.colors)
    if len(P) == 0 or len(C) != len(P):
        return None
    miss = C.sum(1) <= 1e-6
    if miss.any() and (~miss).any():
        from scipy.spatial import cKDTree
        d, i = cKDTree(P[~miss]).query(P[miss], k=1, distance_upper_bound=radius)
        fill = np.full((miss.sum(), 3), grey)
        ok = np.isfinite(d)
        fill[ok] = C[~miss][i[ok]]
        C = C.copy(); C[miss] = fill
        if is_mesh:
            geom.vertex_colors = o3d.utility.Vector3dVector(C)
        else:
            geom.colors = o3d.utility.Vector3dVector(C)
    return float(miss.mean())


def fuse_session(ex, traj_csv, out_dir, cfg: TSDFConfig | None = None, frames=None, log=print, write=True) -> dict:
    """Fuse all (or the given subset of) depth frames of an Extracted session along a trajectory csv.

    Args:
      ex: insight_mapping.extract.Extracted
      traj_csv: P1.3 trajectory csv (T_world_rgb at RGB stamps), e.g. runs/p13_vio_jumpfix/trajectory.csv
      out_dir: output directory (map.ply, map.pcd, mesh.ply, fuse_report.json)
      cfg: TSDFConfig (defaults = recommended)
      frames: optional iterable of indices into the trajectory-covered depth frames (for subset runs)
      write: write the files (False = return the report + clouds in memory only; see report['_pcd'] / ['_mesh'])
    Returns: report dict (JSON-serialisable except the private '_pcd', '_mesh', '_halves' keys when write=False).
    """
    cfg = cfg or TSDFConfig()
    out = Path(out_dir)
    if write:
        out.mkdir(parents=True, exist_ok=True)
    t_all = time.time()
    fc = p13fuse.FuseConfig(depth_min=cfg.filt.depth_min, depth_max=cfg.filt.depth_max, stride=1,
                            max_rgb_dt_ms=cfg.max_rgb_dt_ms, rgb_scale=cfg.rgb_scale)
    fr = p13fuse.Frames(ex, traj_csv, fc)
    K = fr.cam_d.K_mat.astype(np.float64)
    H, W = fr.cam_d.height, fr.cam_d.width
    sigma = cfg.sigma()
    fB = None
    ri = ex.cams.get("right_info")
    if ri is not None and ri.P is not None and abs(ri.P[3]) > 0:
        fB = float(-ri.P[3])
    sel = list(range(0, len(fr.items), cfg.frame_stride)) if frames is None else list(frames)
    t0 = time.time()
    plan = plan_allocation(ex, fr, sel, cfg, K)
    tm_plan = time.time() - t0
    if plan["voxel"] != cfg.voxel:
        log(f"fuse_session: predicted {plan['predicted_mib'][0]:.0f} MiB at voxel {cfg.voxel} > budget "
            f"{cfg.gpu_budget_mib:.0f} MiB -> voxel {plan['voxel']}")
    cfg = cfg_from_dict({**asdict(cfg), "voxel": plan["voxel"], "block_count": plan["block_count"]})
    vol = WeightedTSDF(cfg, K, (H, W))
    halves = [WeightedTSDF(cfg, K, (H, W)), WeightedTSDF(cfg, K, (H, W))] if cfg.split_half else None
    tm = {"alloc_plan_s": tm_plan, "load_filter_s": 0.0, "colour_s": 0.0, "integrate_s": 0.0}
    gpu_peak = 0.0
    px_raw = px_kept = 0
    li = ex.index("left")
    cache = {}

    def load(n):
        if n not in cache:
            k = fr.items[n][0]
            cache[n] = ex.read(fr.di["file"][k]).astype(np.float32) / 1000.0
            if len(cache) > 2 * cfg.filt.temporal + 3:
                cache.pop(next(iter(cache)))
        return cache[n]

    def T_wd_of(n):
        return fr.pose(fr.items[n][2]) @ fr.T_rd

    for c, n in enumerate(sel):
        t0 = time.time()
        k, j, t = fr.items[n]
        z_raw = load(n)
        rv = (z_raw >= cfg.filt.depth_min) & (z_raw <= cfg.filt.depth_max)
        T_wd = T_wd_of(n)
        ir = None
        if cfg.filt.spatial == "jbf_ir" and li is not None:
            jj = int(np.argmin(np.abs(li["stamp_ns"] - t)))
            ir = ex.read(li["file"][jj]); ir = ir if ir.ndim == 2 else cv2.cvtColor(ir, cv2.COLOR_BGR2GRAY)
        nb = None
        if cfg.filt.temporal > 0:
            nb = []
            T_dw = np.linalg.inv(T_wd)
            for m in range(n - cfg.filt.temporal, n + cfg.filt.temporal + 1):
                if m == n or m < 0 or m >= len(fr.items):
                    continue
                nb.append((load(m), T_dw @ T_wd_of(m)))
        z = dq.prefilter(z_raw, cfg.filt, sigma, K, fB, ir, nb)
        px_raw += int(rv.sum()); px_kept += int((z > 0).sum())
        wimg = weight_map(z, cfg, K); timg = trunc_map(z, cfg)
        tm["load_filter_s"] += time.time() - t0
        col = cm = None
        if cfg.color and j is not None:
            t0 = time.time()
            col, cm = depth_colour(fr, n, z, T_wd)
            tm["colour_s"] += time.time() - t0
        t0 = time.time()
        vol.integrate(z, T_wd, wimg, timg, col, cm)
        if halves is not None:
            halves[c % 2].integrate(z, T_wd, wimg, timg, None, None)
        o3c.cuda.synchronize()
        tm["integrate_s"] += time.time() - t0
        if c % 50 == 0:
            g = gpu_mem_this_process_mib()
            gpu_peak = max(gpu_peak, g or 0)
    t0 = time.time()
    pruned = vol.prune()
    pcd = vol.point_cloud()
    pcd.normalize_normals() if pcd.has_normals() else None
    if pcd.has_colors():
        pcd.colors = o3d.utility.Vector3dVector(np.clip(np.asarray(pcd.colors), 0, 1))
    uncol = fill_missing_colour(pcd) if cfg.color else None
    tm["extract_points_s"] = time.time() - t0
    mesh = None
    if cfg.mesh:
        t0 = time.time()
        mesh = F.clean_mesh(vol.mesh(), cfg.mesh_min_triangles)
        mesh.compute_vertex_normals()
        if cfg.color and mesh.has_vertex_colors():
            mesh.vertex_colors = o3d.utility.Vector3dVector(np.clip(np.asarray(mesh.vertex_colors), 0, 1))
            fill_missing_colour(mesh)
        tm["extract_mesh_s"] = time.time() - t0
    g = gpu_mem_this_process_mib(); gpu_peak = max(gpu_peak, g or 0)
    rep = {"config": asdict(cfg), "voxel_used": cfg.voxel, "alloc_plan": plan, "trajectory": str(traj_csv), "frames_integrated": len(sel),
           "frames_in_traj": len(fr.items), "frames_outside_traj": fr.skipped_traj,
           "rgb_paired": int(sum(1 for n in sel if fr.items[n][1] is not None)) if cfg.color else 0,
           "pixel_retention_after_filter": px_kept / max(px_raw, 1),
           "points": len(pcd.points), "points_without_direct_colour": uncol, "mesh_vertices": len(mesh.vertices) if mesh is not None else 0,
           "mesh_triangles": len(mesh.triangles) if mesh is not None else 0,
           "active_blocks": vol.active_blocks(), "pruned_blocks": pruned,
           "extract_chunks": len(vol._chunks() or [None]),
           "voxel_memory_mib_est": vol.active_blocks() * cfg.block_resolution ** 3 * 24 / 2 ** 20,
           "gpu_mem_this_process_mib_peak": gpu_peak, "peak_rss_mib": F.rss_mib()}
    if len(pcd.points):
        bb = pcd.get_axis_aligned_bounding_box(); rep["map_extent_m"] = (bb.get_max_bound() - bb.get_min_bound()).tolist()
    if halves is not None:
        ha = [h.point_cloud() for h in halves]
        rep["split_half"] = p13fuse.split_half_distance(ha[0], ha[1], cfg.voxel)
    tm["total_s"] = time.time() - t_all
    rep["timings_s"] = tm
    rep["fps"] = len(sel) / max(tm["total_s"], 1e-6)
    if write:
        o3d.io.write_point_cloud(str(out / "map.ply"), pcd)
        o3d.io.write_point_cloud(str(out / "map.pcd"), pcd)
        if mesh is not None:
            o3d.io.write_triangle_mesh(str(out / "mesh.ply"), mesh)
        (out / "fuse_report.json").write_text(json.dumps(rep, indent=1, default=float))
    else:
        rep["_pcd"] = pcd; rep["_mesh"] = mesh
    log(f"fuse_session: {len(sel)} frames, {rep['points']} pts, {tm['total_s']:.1f}s, gpu {gpu_peak} MiB")
    del vol, halves
    o3c.cuda.release_cache()
    return rep


if __name__ == "__main__":
    import argparse
    from ..extract import Extracted
    ap = argparse.ArgumentParser(description="P1.4 weighted CUDA TSDF fusion (recommended defaults)")
    ap.add_argument("work"); ap.add_argument("traj"); ap.add_argument("out")
    ap.add_argument("--cfg", help="json file with TSDFConfig overrides")
    a = ap.parse_args()
    c = cfg_from_dict({**asdict(TSDFConfig()), **(json.loads(Path(a.cfg).read_text()) if a.cfg else {})})
    fuse_session(Extracted(a.work), a.traj, a.out, c)
