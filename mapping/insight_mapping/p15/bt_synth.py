"""P1.5 C — synthetic RGB-D scenes for tests / benchmarks (analytic ray casting, no data needed)."""
from __future__ import annotations

import numpy as np

from .bt_frames import ArrayFrames


def look_at(pos, target, up=(0, 0, 1)):
    """T_world_cam, camera optical frame: x right, y down, z forward."""
    f = np.asarray(target, float) - np.asarray(pos, float); f /= np.linalg.norm(f)
    r = np.cross(f, np.asarray(up, float)); r /= np.linalg.norm(r)
    d = np.cross(f, r)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = r, d, f, pos
    return T


def raycast_box_room(T, K, shape, box_lo, box_hi, pillars=(), max_z=3.0, noise=0.0, rng=None):
    """Depth (z along optical axis) of the inside of an axis aligned box + vertical square pillars (centre x,y, half size, height)."""
    H, W = shape
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    dirs = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1).reshape(-1, 3)
    R, o = T[:3, :3], T[:3, 3]
    dw = dirs @ R.T
    tmin = np.full(len(dw), np.inf)
    lo, hi = np.asarray(box_lo, float), np.asarray(box_hi, float)
    for ax in range(3):
        for plane in (lo[ax], hi[ax]):
            with np.errstate(divide="ignore", invalid="ignore"):
                t = (plane - o[ax]) / dw[:, ax]
            p = o + t[:, None] * dw
            ok = (t > 0) & np.all((p >= lo - 1e-9) & (p <= hi + 1e-9), 1)
            tmin = np.where(ok & (t < tmin), t, tmin)
    for cx, cy, hs, h in pillars:
        plo, phi = np.array([cx - hs, cy - hs, lo[2]]), np.array([cx + hs, cy + hs, lo[2] + h])
        for ax in range(3):
            for plane in (plo[ax], phi[ax]):
                with np.errstate(divide="ignore", invalid="ignore"):
                    t = (plane - o[ax]) / dw[:, ax]
                p = o + t[:, None] * dw
                ok = (t > 0) & np.all((p >= plo - 1e-9) & (p <= phi + 1e-9), 1) & (np.all((o < plo) | (o > phi)))
                tmin = np.where(ok & (t < tmin), t, tmin)
    z = (tmin).reshape(H, W).astype(np.float32)          # direction has z-component 1 in camera frame -> t == z
    z[~np.isfinite(z) | (z > max_z)] = 0
    if noise > 0:
        rng = rng or np.random.default_rng(0)
        z = np.where(z > 0, z + rng.normal(0, noise, z.shape).astype(np.float32), 0).astype(np.float32)
    z = (np.round(z * 1000) / 1000).astype(np.float32)   # millimetre quantisation like the sensor
    return z


def colour_of_world(P):
    """Deterministic texture: colour from the world position (stripes), uint8."""
    r = (127 + 120 * np.sin(P[..., 0] * 2.1)).astype(np.uint8)
    g = (127 + 120 * np.sin(P[..., 1] * 1.7 + 1)).astype(np.uint8)
    b = (127 + 120 * np.sin(P[..., 2] * 3.3 + 2)).astype(np.uint8)
    return np.stack([r, g, b], -1)


def synthetic_room(n_frames=40, shape=(96, 128), f=90.0, size=(6.0, 5.0, 2.5), origin=(0.0, 0.0, 0.0), pillars=((1.0, 1.0, 0.25, 2.0),),
                   noise=0.0, colour=True, seed=0, loops=1.0, radius=None, height=1.3):
    """Camera walking a circle inside a box room.  Returns ArrayFrames (world coordinates incl. ``origin``)."""
    H, W = shape
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])
    org = np.asarray(origin, float)
    lo, hi = org, org + np.asarray(size, float)
    centre = (lo + hi) / 2
    rad = radius if radius is not None else min(size[0], size[1]) * 0.28
    poses, depths, cols, masks = [], [], [], []
    rng = np.random.default_rng(seed)
    pil = [(cx + org[0], cy + org[1], hs, h) for cx, cy, hs, h in pillars]
    for i in range(n_frames):
        a = 2 * np.pi * loops * i / n_frames
        pos = centre + np.array([rad * np.cos(a), rad * np.sin(a), 0]); pos[2] = org[2] + height
        yaw = a + np.pi + 0.8 * np.sin(3 * a)                     # look across the room, wobbling
        tgt = pos + np.array([np.cos(yaw), np.sin(yaw), -0.15])
        T = look_at(pos, tgt)
        z = raycast_box_room(T, K, shape, lo, hi, pil, max_z=3.0, noise=noise, rng=rng)
        poses.append(T); depths.append(z)
        if colour:
            u, v = np.meshgrid(np.arange(W), np.arange(H))
            P = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], -1) @ T[:3, :3].T + T[:3, 3]
            cols.append(colour_of_world(P)); masks.append(z > 0)
    return ArrayFrames(K, shape, poses, depths, cols if colour else None, masks if colour else None)
