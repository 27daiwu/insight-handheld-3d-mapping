"""P1.5 B — figures: real triangle rendering (open3d ray casting, CPU) with diagnostic overlays, top-down maps, heat maps."""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
import open3d.core as o3c

from . import meshq_topo as T


class Renderer:
    def __init__(self, V, F, C=None, N=None):
        self.V = np.ascontiguousarray(V, np.float32); self.F = F; self.C = C
        self.sc = o3d.t.geometry.RaycastingScene()
        self.sc.add_triangles(o3c.Tensor(self.V), o3c.Tensor(np.ascontiguousarray(F, np.uint32)))
        self.N = N

    def view(self, eye, target, size=(960, 640), fov=60.0, up=(0, 0, 1), bg=(28, 28, 28), colours=None, shade=0.55):
        """-> img BGR uint8, depth (H,W) float32 (inf = no hit), (K, T_cw) for overlay projection."""
        W, H = size
        f = W / (2 * np.tan(np.radians(fov) / 2))
        K = np.array([[f, 0, W / 2 - 0.5 + 0.5], [0, f, H / 2 - 0.5 + 0.5], [0, 0, 1.0]])
        eye = np.asarray(eye, float); target = np.asarray(target, float)
        z = target - eye; z /= np.linalg.norm(z)
        x = np.cross(z, up); x /= np.linalg.norm(x); y = np.cross(z, x)
        R = np.stack([x, y, z], 0)            # world -> camera
        Tcw = np.eye(4); Tcw[:3, :3] = R; Tcw[:3, 3] = -R @ eye
        rays = self.sc.create_rays_pinhole(o3c.Tensor(K), o3c.Tensor(Tcw), W, H)
        ans = self.sc.cast_rays(rays)
        pid = ans["primitive_ids"].numpy().astype(np.int64); uv = ans["primitive_uvs"].numpy(); th = ans["t_hit"].numpy()
        hit = pid != 4294967295
        img = np.empty((H, W, 3), np.float32); img[:] = np.array(bg, np.float32)[::-1] / 255.0
        dep = np.full((H, W), np.inf, np.float32)
        if hit.any():
            tri = self.F[pid[hit]]
            b1, b2 = uv[hit, 0:1], uv[hit, 1:2]; b0 = 1 - b1 - b2
            C = self.C if colours is None else colours
            col = (b0 * C[tri[:, 0]] + b1 * C[tri[:, 1]] + b2 * C[tri[:, 2]]) if C is not None else np.full((hit.sum(), 3), 0.7)
            nrm = ans["primitive_normals"].numpy()[hit]
            d = -(nrm * (-0 + (np.asarray(rays.numpy()[..., 3:])[hit]))).sum(1)    # |cos| to the viewing ray
            lam = np.abs(d) / np.maximum(np.linalg.norm(rays.numpy()[..., 3:][hit], axis=1), 1e-9)
            img[hit] = col * ((1 - shade) + shade * lam[:, None])
            dep[hit] = th[hit]
        return (np.clip(img, 0, 1) * 255).astype(np.uint8)[:, :, ::-1].copy(), dep, (K, Tcw)


def overlay_points(img, dep, cam, P, color, radius=3, tol=0.03, thickness=-1):
    """Draw 3-D points (visible only: depth test against the rendered depth) as circles."""
    K, Tcw = cam
    Q = P @ Tcw[:3, :3].T + Tcw[:3, 3]
    ok = Q[:, 2] > 0.05
    u = Q[ok, 0] / Q[ok, 2] * K[0, 0] + K[0, 2] - 0.5; v = Q[ok, 1] / Q[ok, 2] * K[1, 1] + K[1, 2] - 0.5
    H, W = dep.shape
    inb = (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
    u, v, zq = u[inb], v[inb], np.linalg.norm(Q[ok][inb], axis=1)
    for a, b, zz in zip(u, v, zq):
        d = dep[int(round(b)), int(round(a))]
        if zz <= d + tol + 0.02 * zz:
            cv2.circle(img, (int(round(a)), int(round(b))), radius, color, thickness, cv2.LINE_AA)
    return img


def label(img, text, org=(10, 24), scale=0.6):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), 1, cv2.LINE_AA)
    return img


CLASS_COLOR = {"small": (0, 255, 255), "medium": (0, 140, 255), "large": (0, 0, 255)}     # BGR


def top_overview(V, C, loops, info, floater_vertices=None, size=900, path=None, traj=None, spike_vertices=None):
    """Top-down vertex map; boundary loops coloured by class; floater components magenta."""
    from ..p13.viz import render_ortho
    col = (np.clip(C if C is not None else np.full((len(V), 3), 0.6), 0, 1) * 255).astype(np.uint8)
    sub = np.arange(len(V)) if len(V) < 3_000_000 else np.random.default_rng(0).choice(len(V), 3_000_000, replace=False)
    img, proj = render_ortho(V[sub], col[sub], (0, 1), (size, size), zaxis=2)
    img = img[:, :, ::-1].copy()                      # render_ortho wants RGB colours -> flip: we passed RGB, cv2 needs BGR
    cen, s, sz = proj
    bgm = np.all(img == np.array([24, 24, 24], np.uint8), axis=2)
    gap = (cv2.morphologyEx((~bgm).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0) & bgm
    if gap.any():
        img = cv2.inpaint(img, gap.astype(np.uint8) * 255, 2, cv2.INPAINT_TELEA)

    def px(P):
        x = ((P[:, 0] - cen[0]) * s + sz[0] / 2).astype(int); y = sz[1] - 1 - ((P[:, 1] - cen[1]) * s + sz[1] / 2).astype(int)
        return x, y
    for l, ci in zip(loops, info):
        if not len(l.verts):
            continue
        x, y = px(V[l.verts][::max(1, len(l.verts) // 400)])
        c = CLASS_COLOR[ci["class"]]
        r = 1 if ci["class"] != "small" else 2
        for a, b in zip(x, y):
            if 0 <= a < size and 0 <= b < size:
                cv2.circle(img, (a, b), r, c, -1)
    if floater_vertices is not None and len(floater_vertices):
        x, y = px(V[floater_vertices])
        for a, b in zip(x, y):
            if 0 <= a < size and 0 <= b < size:
                cv2.circle(img, (a, b), 4, (255, 0, 255), 1)
    if spike_vertices is not None and len(spike_vertices):
        x, y = px(V[spike_vertices])
        for a, b in zip(x, y):
            if 0 <= a < size and 0 <= b < size:
                cv2.circle(img, (a, b), 5, (0, 255, 0), 1)
    if traj is not None and len(traj):
        x, y = px(traj)
        cv2.polylines(img, [np.stack([x, y], 1).reshape(-1, 1, 2)], False, (255, 255, 0), 1, cv2.LINE_AA)
    label(img, "holes: yellow<=10cm orange<=50cm red>50cm | floaters: magenta ring | cyan: trajectory")
    if path:
        cv2.imwrite(str(path), img)
    return img


def heat_png(grid, mask, path, vmin=None, vmax=None, cmap=cv2.COLORMAP_TURBO, title=""):
    g = grid.astype(np.float32).copy()
    ok = mask & np.isfinite(g)
    lo = np.nanpercentile(g[ok], 2) if vmin is None else vmin; hi = np.nanpercentile(g[ok], 98) if vmax is None else vmax
    n = np.clip((g - lo) / max(hi - lo, 1e-9), 0, 1)
    im = cv2.applyColorMap((n * 255).astype(np.uint8), cmap)
    im[~ok] = (30, 30, 30)
    im = cv2.flip(im, 0)
    label(im, f"{title}  [{lo:.1f} .. {hi:.1f}]")
    cv2.imwrite(str(path), im)


def vertex_attr_to_top(V, attr, cell=0.05, reduce="mean", extent=None):
    lo = V[:, :2].min(0) - cell; hi = V[:, :2].max(0) + cell
    W, H = np.ceil((hi - lo) / cell).astype(int)
    ij = np.floor((V[:, :2] - lo) / cell).astype(np.int64)
    ok = np.isfinite(attr)
    k = ij[ok, 1] * W + ij[ok, 0]
    s = np.bincount(k, weights=attr[ok], minlength=W * H); c = np.bincount(k, minlength=W * H)
    g = np.where(c > 0, s / np.maximum(c, 1), np.nan).reshape(H, W)
    return g, c.reshape(H, W) > 0


def write_heat_ply(path, V, F, attr, lo=None, hi=None):
    """Mesh with vertex colours = turbo(attr) for the console (additional file; never replaces mesh*.ply)."""
    a = np.asarray(attr, np.float32)
    ok = np.isfinite(a)
    lo = np.nanpercentile(a[ok], 2) if lo is None else lo; hi = np.nanpercentile(a[ok], 98) if hi is None else hi
    n = np.clip((a - lo) / max(hi - lo, 1e-9), 0, 1)
    rgb = cv2.applyColorMap((np.nan_to_num(n) * 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)[:, ::-1] / 255.0
    rgb[~ok] = 0.3
    T.save_mesh(path, V, F, rgb, normals=False)
    return {"lo": float(lo), "hi": float(hi)}
