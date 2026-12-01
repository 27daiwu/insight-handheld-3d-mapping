"""P1.5 C — frame sources for block-wise fusion: per-frame prefiltered depth + depth-aligned colour, computed ONCE and
cached on disk (memmap), shared by all spatial blocks.

A *frame source* is any object with

    n               number of frames
    K               (3,3) float64 depth intrinsics
    shape           (H, W)
    has_colour      bool
    pose(i)         (4,4) float64 T_world_depth
    get(i)          -> (z float32 (H,W) metres filtered, 0 = invalid ; col uint8 (H,W,3) RGB or None ; mask bool (H,W) or None)
    stats           dict (px_raw, px_kept, rgb_paired, frames_in_traj, frames_outside_traj, ...)

``SessionFrames`` builds this from a P1.4 ``Extracted`` session with exactly the p14.tsdf.fuse_session chain
(prefilter -> depth_colour); ``TiledFrames`` replicates a source at rigid offsets (stress tests); ``ArrayFrames`` wraps
in-memory arrays (unit tests).
"""
from __future__ import annotations

import hashlib
import json
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

CACHE_VERSION = 2


class ArrayFrames:
    """In-memory frame source (tests / synthetic scenes)."""

    def __init__(self, K, shape, poses, depths, colours=None, masks=None):
        self.K = np.asarray(K, np.float64)
        self.shape = tuple(shape)
        self._T = [np.asarray(p, np.float64) for p in poses]
        self._z = depths
        self._c = colours
        self._m = masks
        self.n = len(self._T)
        self.has_colour = colours is not None
        self.stats = {"px_raw": int(sum((z > 0).sum() for z in depths)), "px_kept": int(sum((z > 0).sum() for z in depths)),
                      "rgb_paired": self.n if colours is not None else 0, "frames_in_traj": self.n, "frames_outside_traj": 0}

    def pose(self, i):
        return self._T[i]

    def depth(self, i):
        return np.asarray(self._z[i], np.float32)

    def get(self, i):
        z = np.asarray(self._z[i], np.float32)
        if self._c is None:
            return z, None, None
        c = np.asarray(self._c[i], np.uint8)
        m = np.asarray(self._m[i], bool) if self._m is not None else (z > 0)
        return z, c, m


class TiledFrames:
    """Virtual frame source: ``base`` replicated at rigid offsets (list of 4x4 world transforms, or xyz translations).

    Frame i = copy (i // base.n), frame (i % base.n): pose = offset[copy] @ base.pose(...).  Depth / colour are pose-invariant,
    so the copies are distinct world regions with identical per-frame cost — a faithful stand-in for a genuinely large scene."""

    def __init__(self, base, offsets):
        self.base = base
        offs = []
        for o in offsets:
            o = np.asarray(o, np.float64)
            if o.shape == (3,):
                T = np.eye(4); T[:3, 3] = o
                o = T
            offs.append(o)
        self.offsets = offs
        self.n = base.n * len(offs)
        self.K, self.shape, self.has_colour = base.K, base.shape, base.has_colour
        s = dict(base.stats)
        for k in ("px_raw", "px_kept", "rgb_paired", "frames_in_traj"):
            if k in s:
                s[k] = s[k] * len(offs)
        s["tiles"] = len(offs)
        self.stats = s

    def pose(self, i):
        c, j = divmod(i, self.base.n)
        return self.offsets[c] @ self.base.pose(j)

    def depth(self, i):
        return self.base.depth(i % self.base.n)

    def get(self, i):
        return self.base.get(i % self.base.n)


class SubsetFrames:
    """View of a frame source restricted to the given indices (time windows, benchmarks)."""

    def __init__(self, base, idx):
        self.base, self.idx = base, list(idx)
        self.n = len(self.idx)
        self.K, self.shape, self.has_colour = base.K, base.shape, base.has_colour
        self.stats = dict(base.stats)

    def pose(self, i):
        return self.base.pose(self.idx[i])

    def depth(self, i):
        return self.base.depth(self.idx[i])

    def get(self, i):
        return self.base.get(self.idx[i])


def tile_offsets(nx, ny, dx, dy, dz=0.0):
    return [np.array([ix * dx, iy * dy, dz]) for ix in range(nx) for iy in range(ny)]


class SessionFrames:
    """Frames of a P1.4 ``Extracted`` session: prefiltered depth + calibrated colour, disk cached.

    The computation is the one of p14.tsdf.fuse_session (same functions): load -> dq.prefilter -> weight/trunc (computed later,
    per integrate) and p14.tsdf.depth_colour.  The cache holds the pose-independent results (z, colour, mask) so that every
    spatial block re-reads them instead of recomputing (load/filter 15 s + colour 44 s for room_loop)."""

    def __init__(self, ex, traj_csv, cfg, cache_dir=None, sel=None, threads=8, log=print, progress=lambda f, m="": None):
        from ..p13 import fuse as p13fuse
        from ..p14 import depthq as dq
        self.ex, self.cfg, self.log, self.progress = ex, cfg, log, progress
        fc = p13fuse.FuseConfig(depth_min=cfg.filt.depth_min, depth_max=cfg.filt.depth_max, stride=1,
                                max_rgb_dt_ms=cfg.max_rgb_dt_ms, rgb_scale=cfg.rgb_scale)
        self.fr = p13fuse.Frames(ex, traj_csv, fc)
        fr = self.fr
        self.K = fr.cam_d.K_mat.astype(np.float64)
        self.shape = (fr.cam_d.height, fr.cam_d.width)
        self.sel = list(range(0, len(fr.items), cfg.frame_stride)) if sel is None else list(sel)
        self.n = len(self.sel)
        self.has_colour = bool(cfg.color)
        self.sigma = cfg.sigma()
        self.fB = None
        ri = ex.cams.get("right_info")
        if ri is not None and ri.P is not None and abs(ri.P[3]) > 0:
            self.fB = float(-ri.P[3])
        self.li = ex.index("left")
        self.T = np.stack([fr.pose(fr.items[m][2]) @ fr.T_rd for m in self.sel]) if self.n else np.zeros((0, 4, 4))
        self.paired = np.array([fr.items[m][1] is not None for m in self.sel], bool)
        self.lossless_u16 = (cfg.filt.spatial == "none" and not cfg.filt.temporal_avg)
        self.threads = threads
        self.dir = Path(cache_dir) if cache_dir else None
        self._z = self._c = self._m = None
        self.stats = {"frames_in_traj": len(fr.items), "frames_outside_traj": fr.skipped_traj,
                      "rgb_paired": int(self.paired.sum()) if cfg.color else 0, "px_raw": 0, "px_kept": 0}
        self.cache_info = {"hit": False, "build_s": 0.0, "bytes": 0}
        self._dq = dq
        self._memo = {}
        if self.dir is not None:
            self._open_or_build(traj_csv)

    # ---------------------------------------------------------------------------------------- computation
    def _key(self, traj_csv):
        cfg = self.cfg
        h = hashlib.sha1()
        h.update(Path(traj_csv).read_bytes())
        d = {"v": CACHE_VERSION, "ex": str(self.ex.dir.resolve()), "filt": asdict(cfg.filt), "color": cfg.color,
             "rgb_scale": cfg.rgb_scale, "max_rgb_dt_ms": cfg.max_rgb_dt_ms, "sel": hashlib.sha1(np.asarray(self.sel).tobytes()).hexdigest(),
             "traj": h.hexdigest(), "sigma": [cfg.sigma_a, cfg.sigma_b], "u16": self.lossless_u16, "shape": list(self.shape)}
        return d

    def _raw(self, n):
        fr = self.fr
        k = fr.items[n][0]
        return self.ex.read(fr.di["file"][k]).astype(np.float32) / 1000.0

    def compute(self, i):
        """Filtered depth + colour of selected frame i (the p14.tsdf.fuse_session chain)."""
        from ..p14 import tsdf as P
        dq, cfg, fr = self._dq, self.cfg, self.fr
        n = self.sel[i]
        k, j, t = fr.items[n]
        z_raw = self._raw(n)
        rv = (z_raw >= cfg.filt.depth_min) & (z_raw <= cfg.filt.depth_max)
        T_wd = self.T[i]
        ir = None
        if cfg.filt.spatial == "jbf_ir" and self.li is not None:
            jj = int(np.argmin(np.abs(self.li["stamp_ns"] - t)))
            ir = self.ex.read(self.li["file"][jj]); ir = ir if ir.ndim == 2 else cv2.cvtColor(ir, cv2.COLOR_BGR2GRAY)
        nb = None
        if cfg.filt.temporal > 0:
            nb = []
            T_dw = np.linalg.inv(T_wd)
            for m in range(n - cfg.filt.temporal, n + cfg.filt.temporal + 1):
                if m == n or m < 0 or m >= len(fr.items):
                    continue
                nb.append((self._raw(m), T_dw @ (fr.pose(fr.items[m][2]) @ fr.T_rd)))
        z = dq.prefilter(z_raw, cfg.filt, self.sigma, self.K, self.fB, ir, nb)
        col = cm = None
        if cfg.color and j is not None:
            col, cm = P.depth_colour(fr, n, z, T_wd)
        return z, col, cm, int(rv.sum()), int((z > 0).sum())

    # ---------------------------------------------------------------------------------------- cache
    def _open_or_build(self, traj_csv):
        d = self.dir
        d.mkdir(parents=True, exist_ok=True)
        key = self._key(traj_csv)
        meta_p = d / "meta.json"
        N, (H, W) = self.n, self.shape
        ok = False
        if meta_p.exists():
            try:
                m = json.loads(meta_p.read_text())
                ok = (m.get("key") == key and m.get("complete") is True)
            except Exception:
                ok = False
        zdt = np.uint16 if self.lossless_u16 else np.float32
        mode = "r+" if ok else "w+"
        mm = np.lib.format.open_memmap
        self._z = mm(d / "z.npy", mode=mode if ok else "w+", dtype=zdt, shape=(N, H, W)) if not ok else np.load(d / "z.npy", mmap_mode="r")
        if self.has_colour:
            self._c = mm(d / "col.npy", mode="w+", dtype=np.uint8, shape=(N, H, W, 3)) if not ok else np.load(d / "col.npy", mmap_mode="r")
            self._m = mm(d / "mask.npy", mode="w+", dtype=np.uint8, shape=(N, H, W)) if not ok else np.load(d / "mask.npy", mmap_mode="r")
        if ok:
            st = np.load(d / "stats.npy")
            self.stats["px_raw"], self.stats["px_kept"] = int(st[0].sum()), int(st[1].sum())
            self.cache_info = {"hit": True, "build_s": 0.0, "bytes": self._bytes()}
            self.log(f"frame cache hit: {N} frames in {d}")
            return
        t0 = time.time()
        stat = np.zeros((2, N), np.int64)
        done = [0]

        def work(i):
            z, col, cm, raw, kept = self.compute(i)
            if self.lossless_u16:
                zq = np.round(z * 1000).astype(np.uint16)
                self._z[i] = zq
            else:
                self._z[i] = z
            if self.has_colour:
                if col is not None:
                    self._c[i] = col.astype(np.uint8)
                    self._m[i] = cm.astype(np.uint8)
                else:
                    self._c[i] = 0
                    self._m[i] = 0
            stat[0, i], stat[1, i] = raw, kept
            return i

        with ThreadPoolExecutor(self.threads) as ex:
            for i in ex.map(work, range(N)):
                done[0] += 1
                if done[0] % 50 == 0:
                    self.progress(done[0] / max(N, 1), f"frame cache {done[0]}/{N}")
        self._z.flush()
        if self.has_colour:
            self._c.flush(); self._m.flush()
        np.save(d / "stats.npy", stat)
        self.stats["px_raw"], self.stats["px_kept"] = int(stat[0].sum()), int(stat[1].sum())
        meta_p.write_text(json.dumps({"key": key, "complete": True, "n": N}))
        self.cache_info = {"hit": False, "build_s": time.time() - t0, "bytes": self._bytes()}
        self.log(f"frame cache built: {N} frames, {self.cache_info['bytes'] / 2**30:.2f} GiB, {self.cache_info['build_s']:.1f}s")

    def _bytes(self):
        return sum(p.stat().st_size for p in self.dir.glob("*.npy"))

    # ---------------------------------------------------------------------------------------- access
    def pose(self, i):
        return self.T[i]

    def depth(self, i):
        """Filtered depth only (no colour read)."""
        if self._z is None:
            return self.compute(i)[0]
        z = np.asarray(self._z[i])
        return (z.astype(np.float32) / 1000.0) if self.lossless_u16 else z.astype(np.float32)

    def get(self, i):
        if self._z is None:                      # no cache dir: compute on the fly
            z, col, cm, raw, kept = self.compute(i)
            return z, (col.astype(np.uint8) if col is not None else None), cm
        z = np.asarray(self._z[i])
        z = (z.astype(np.float32) / 1000.0) if self.lossless_u16 else z.astype(np.float32)
        if not self.has_colour:
            return z, None, None
        if not self.paired[i]:
            return z, None, None
        return z, np.asarray(self._c[i]), np.asarray(self._m[i]).astype(bool)
