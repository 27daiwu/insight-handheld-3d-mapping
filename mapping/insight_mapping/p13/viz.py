"""Software point-cloud / trajectory rendering (no GL): z-buffered splats with numpy + cv2, matplotlib for trajectory plots.
(Open3D's offscreen renderer returns black images on this headless host.)  World frame = VIO world (gravity-aligned, z up)."""
from __future__ import annotations

import cv2
import numpy as np


def _look(eye, target, up=(0, 0, 1)):
    f = np.asarray(target, float) - np.asarray(eye, float); f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r); u = np.cross(r, f)
    return r, u, f


def render_persp(P, C, eye, target, size=(1280, 800), fov=70.0, splat=1, bg=(24, 24, 24), up=(0, 0, 1)):
    r, u, f = _look(eye, target, up)
    X = P - np.asarray(eye)
    x, y, z = X @ r, -(X @ u), X @ f
    m = z > 0.15
    fx = size[0] / (2 * np.tan(np.radians(fov) / 2))
    px = np.round(fx * x[m] / z[m] + size[0] / 2).astype(int); py = np.round(fx * y[m] / z[m] + size[1] / 2).astype(int)
    zz, cc = z[m], C[m]
    ok = (px >= 0) & (px < size[0]) & (py >= 0) & (py < size[1])
    px, py, zz, cc = px[ok], py[ok], zz[ok], cc[ok]
    order = np.argsort(-zz)               # far first, near overwrites
    img = np.empty((size[1], size[0], 3), np.uint8); img[:] = bg
    s = max(1, int(splat))
    for dy in range(-s + 1, s):
        for dx in range(-s + 1, s):
            xx = np.clip(px[order] + dx, 0, size[0] - 1); yy = np.clip(py[order] + dy, 0, size[1] - 1)
            img[yy, xx] = cc[order]
    return img


def render_ortho(P, C, axes=(0, 1), size=(900, 900), bg=(24, 24, 24), margin=0.05, flip_v=True, extent=None, zaxis=None):
    a, b = axes
    lo = P[:, [a, b]].min(0) if extent is None else np.asarray(extent[0]); hi = P[:, [a, b]].max(0) if extent is None else np.asarray(extent[1])
    span = (hi - lo).max() * (1 + 2 * margin)
    cen = (hi + lo) / 2
    s = min(size) / span
    px = ((P[:, a] - cen[0]) * s + size[0] / 2).astype(int)
    py = ((P[:, b] - cen[1]) * s + size[1] / 2).astype(int)
    if flip_v:
        py = size[1] - 1 - py
    ok = (px >= 0) & (px < size[0]) & (py >= 0) & (py < size[1])
    zc = P[:, zaxis] if zaxis is not None else P[:, [i for i in range(3) if i not in axes][0]]
    order = np.argsort(zc[ok])            # low first -> high overwrites (top-down view shows the top)
    img = np.empty((size[1], size[0], 3), np.uint8); img[:] = bg
    img[py[ok][order], px[ok][order]] = C[ok][order]
    return img, (cen, s, size)


def draw_traj(img, T_xyz, proj, axes=(0, 1), color=(0, 255, 255), flip_v=True, thick=2):
    cen, s, size = proj
    a, b = axes
    px = ((T_xyz[:, a] - cen[0]) * s + size[0] / 2).astype(int)
    py = ((T_xyz[:, b] - cen[1]) * s + size[1] / 2).astype(int)
    if flip_v:
        py = size[1] - 1 - py
    pts = np.stack([px, py], 1).reshape(-1, 1, 2)
    cv2.polylines(img, [pts], False, color, thick, cv2.LINE_AA)
    cv2.circle(img, tuple(pts[0, 0]), 7, (0, 255, 0), -1); cv2.circle(img, tuple(pts[-1, 0]), 7, (0, 0, 255), -1)
    return img


def label(img, text, org=(12, 28), scale=0.8):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), 2, cv2.LINE_AA)
    return img
