"""P1.5 C — measurement of the GPU memory model on the real GPU (run under ``flock /tmp/p15_gpu.lock``).

    flock /tmp/p15_gpu.lock .venv/bin/python -m insight_mapping.p15.bt_membench --cache work/p15/reports/C/cache/room_loop \
        --session room_loop --out work/p15/reports/C/membench.json [--max-mib 11000]

Experiments (every figure is the memory held by THIS process according to NVML, sampled at 50 Hz, i.e. including the CUDA
context and the Open3D caching allocator):
  ctx       fixed cost of CUDA context + kernels
  capacity  VoxelBlockGrid(tsdf, weight, colour(3), cw; block 8^3) vs hash capacity -> bytes per capacity block (+ activation changes nothing)
  rehash    activating more blocks than the capacity: growth factor and old+new transient
  integrate real frames -> transient of one integrate() call vs unique blocks of the frame, allocator cache after
  extract   prune + point / mesh extraction transient (the 17.6 GB driver of P1.4) vs active blocks
"""
from __future__ import annotations

import argparse
import json
import time

import numpy as np
import open3d as o3d
import open3d.core as o3c

from .bt_gpu import GpuMeter, process_gpu_mib


def _sync():
    o3c.cuda.synchronize()


def _mem():
    _sync()
    return process_gpu_mib() or 0.0


def _grid(cap, voxel=0.01, attrs="full"):
    names = ("tsdf", "weight", "color", "cw") if attrs == "full" else ("weight",)
    ch = ((1), (1), (3), (1)) if attrs == "full" else ((1),)
    return o3d.t.geometry.VoxelBlockGrid(attr_names=names, attr_dtypes=(o3c.float32,) * len(names), attr_channels=ch,
                                         voxel_size=voxel, block_resolution=8, block_count=cap, device=o3c.Device("CUDA:0"))


def exp_ctx():
    base0 = process_gpu_mib() or 0.0
    t = o3c.Tensor.zeros((16,), o3c.float32, o3c.Device("CUDA:0"))
    _sync()
    m1 = _mem()
    x = o3c.Tensor.zeros((1024, 1024), o3c.float32, o3c.Device("CUDA:0")); (x + 1).sum(); _sync()
    m2 = _mem()
    del t, x
    return {"before_mib": base0, "ctx_after_first_tensor_mib": m1, "ctx_after_kernel_mib": m2}


def exp_capacity(caps=(25000, 50000, 100000, 200000, 400000)):
    rows = []
    for cap in caps:
        o3c.cuda.release_cache()
        m0 = _mem()
        with GpuMeter() as mt:
            g = _grid(cap)
            _sync()
        m1 = _mem()
        # activate 60 % of the capacity
        n = int(cap * 0.6)
        rng = np.random.default_rng(0)
        k = np.unique(rng.integers(-300, 300, (n * 2, 3)).astype(np.int32), axis=0)[:n]
        g.hashmap().activate(o3c.Tensor(k, device=o3c.Device("CUDA:0")))
        m2 = _mem()
        rows.append({"capacity": cap, "mib_after_alloc": m1 - m0, "mib_peak_alloc": mt.peak_mib - m0, "mib_after_activate": m2 - m0,
                     "bytes_per_capacity_block": (m1 - m0) * 2 ** 20 / cap, "active": int(g.hashmap().size()),
                     "hashmap_capacity": int(g.hashmap().capacity())})
        del g
        o3c.cuda.release_cache()
    # linear fit
    c = np.array([r["capacity"] for r in rows], float); m = np.array([r["mib_after_alloc"] for r in rows], float)
    A = np.vstack([c, np.ones_like(c)]).T
    slope, icpt = np.linalg.lstsq(A, m, rcond=None)[0]
    return {"rows": rows, "bytes_per_block_fit": float(slope * 2 ** 20), "fixed_mib_fit": float(icpt),
            "ideal_bytes_per_block": 512 * 24}


def exp_rehash(cap=100000):
    o3c.cuda.release_cache()
    m0 = _mem()
    g = _grid(cap)
    m1 = _mem()
    rng = np.random.default_rng(1)
    k = np.unique(rng.integers(-400, 400, (int(cap * 3), 3)).astype(np.int32), axis=0)[: int(cap * 1.5)]
    with GpuMeter() as mt:
        g.hashmap().activate(o3c.Tensor(k, device=o3c.Device("CUDA:0")))
        _sync()
    m2 = _mem()
    out = {"capacity_before": cap, "capacity_after": int(g.hashmap().capacity()), "active": int(g.hashmap().size()),
           "mib_grid": m1 - m0, "mib_after": m2 - m0, "mib_peak_during": mt.peak_mib - m0}
    del g
    o3c.cuda.release_cache()
    return out


def _fuse(src, cfg, frames, cap, log=None):
    from ..p14 import tsdf as P
    K = src.K
    vol = P.WeightedTSDF(P.cfg_from_dict({**__import__("dataclasses").asdict(cfg), "block_count": cap}), K, src.shape)
    per = []
    for i in frames:
        z, col, cm = src.get(i)
        T = src.pose(i)
        before = vol.active_blocks()
        vol.integrate(z, T, P.weight_map(z, cfg, K), P.trunc_map(z, cfg), None if col is None else col.astype(np.float32), cm)
        per.append(vol.active_blocks() - before)
    _sync()
    return vol, per


def exp_integrate(src, cfg, n_frames=200, step=1):
    from ..p14 import tsdf as P
    o3c.cuda.release_cache()
    m0 = _mem()
    cap = 150000
    frames = list(range(0, min(src.n, n_frames * step), step))
    with GpuMeter() as mt:
        vol, per = _fuse(src, cfg, frames, cap)
    m_cached = _mem()
    nb = vol.active_blocks()
    o3c.cuda.release_cache()
    m_clean = _mem()
    # per-frame unique block coordinates (transient driver)
    dev = o3c.Device("CUDA:0")
    g0 = _grid(1000, attrs="w")
    nbl = []
    for i in frames[:: max(1, len(frames) // 20)]:
        z, *_ = src.get(i)
        zmm = o3d.t.geometry.Image(o3c.Tensor(np.round(z * 1000).astype(np.uint16), device=dev))
        c = g0.compute_unique_block_coordinates(zmm, o3c.Tensor(src.K, o3c.float64), o3c.Tensor(np.linalg.inv(src.pose(i)), o3c.float64),
                                                1000.0, float(z.max()) + 0.01, float(cfg.trunc_max / cfg.voxel))
        nbl.append(int(c.shape[0]))
    del g0
    out = {"frames": len(frames), "capacity": cap, "active_blocks": nb, "grid_mib": m_clean - m0,
           "mib_peak_during": mt.peak_mib - m0, "cache_after_mib": m_cached - m_clean, "transient_mib": mt.peak_mib - m_clean,
           "blocks_per_frame_mean": float(np.mean(nbl)), "blocks_per_frame_max": int(np.max(nbl)),
           "transient_bytes_per_frame_block": (mt.peak_mib - m_clean) * 2 ** 20 / max(int(np.max(nbl)), 1)}
    del vol
    o3c.cuda.release_cache()
    return out


def exp_chunk(src, cfg, chunks=(0, 6000, 3000, 1500, 750), n_frames=40):
    """Integrate temporaries vs frame slice size (RegionTSDF chunk): reserved memory above the clean grid."""
    import dataclasses
    from . import blocktsdf as BT
    from ..p14 import tsdf as P
    rows = []
    for ch in chunks:
        o3c.cuda.release_cache()
        m0 = _mem()
        cap = 80000
        vol = BT.RegionTSDF(P.cfg_from_dict({**dataclasses.asdict(cfg), "block_count": cap}), src.K, src.shape, (-10 ** 7,) * 3, (10 ** 7,) * 3, chunk=ch)
        o3c.cuda.release_cache(); m_grid = _mem()
        t = time.time(); calls = 0
        for i in range(0, n_frames * 3, 3):
            z, col, cm = src.get(i)
            calls += vol.integrate_region(z, src.pose(i), P.weight_map(z, cfg, src.K), P.trunc_map(z, cfg), col.astype(np.float32), cm)
        _sync(); dt = time.time() - t
        m_after = _mem()
        rows.append({"chunk": ch, "grid_mib": m_grid - m0, "transient_mib": m_after - m_grid, "calls": calls, "seconds": dt,
                     "active_blocks": vol.active_blocks()})
        del vol
        o3c.cuda.release_cache()
    return rows


def exp_extract(src, cfg, counts=(60, 150, 300, 500, 800), max_mib=7000, do_mesh=True, out_cb=None):
    """Prune + extraction memory vs surviving blocks.  Reserved memory after an operation (allocator cache NOT released)
    is the operation's peak: Open3D never returns memory by itself, so ``after - before`` is the transient."""
    from . import budget
    from .bt_frames import SubsetFrames
    rows = []
    for nf in counts:
        if nf > src.n:
            continue
        frames = list(range(0, nf))
        dp = budget.dry_pass(SubsetFrames(src, frames), cfg)
        cap = int(dp.n_blocks * 1.03) + 2000
        if cap * 12415 / 2 ** 20 + 2500 > max_mib:
            rows.append({"frames": nf, "skipped": f"grid {cap * 12415 / 2 ** 20:.0f} MiB too large"}); break
        o3c.cuda.release_cache()
        m0 = _mem()
        vol, per = _fuse(src, cfg, frames, cap)
        nb_raw = vol.active_blocks()
        o3c.cuda.release_cache()
        m_int = _mem()
        pr = vol.prune()
        nb = vol.active_blocks()
        m_pr = _mem()
        row = {"frames": nf, "blocks_raw": nb_raw, "blocks_kept": nb, "capacity": cap, "prune_frac_kept": nb / max(nb_raw, 1),
               "mib_grid_after_integrate": m_int - m0}
        t = time.time(); pc = vol.vbg.extract_point_cloud(weight_threshold=cfg.min_weight); _sync(); row["pcd_s"] = time.time() - t
        row["pcd_points"] = int(pc.point.positions.shape[0])
        m_a = _mem()
        row["pcd_extra_mib"] = m_a - m_pr
        row["pcd_transient_bytes_per_block"] = (m_a - m_pr) * 2 ** 20 / max(nb, 1)
        del pc
        o3c.cuda.release_cache()
        if do_mesh:
            m_b0 = _mem()
            t = time.time(); me = vol.vbg.extract_triangle_mesh(weight_threshold=cfg.min_weight); _sync(); row["mesh_s"] = time.time() - t
            row["mesh_tris"] = int(me.triangle.indices.shape[0])
            m_b = _mem()
            row["mesh_extra_mib"] = m_b - m_b0
            row["mesh_transient_bytes_per_block"] = (m_b - m_b0) * 2 ** 20 / max(nb, 1)
            del me
        rows.append(row)
        if out_cb:
            out_cb(row)
        del vol
        o3c.cuda.release_cache()
    return rows


def main():
    from ..extract import Extracted
    from ..p14 import tsdf as P
    from .bt_frames import SessionFrames
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache", required=True); ap.add_argument("--session", default="room_loop"); ap.add_argument("--out", required=True)
    ap.add_argument("--max-mib", type=float, default=11000); ap.add_argument("--skip", default="")
    a = ap.parse_args()
    skip = set(a.skip.split(","))
    cfg = P.TSDFConfig()
    ex = Extracted(f"work/p14/{a.session}")
    src = SessionFrames(ex, f"work/p14/final/{a.session}/trajectory.csv", cfg, cache_dir=a.cache)
    res = {"gpu": "RTX 4090", "open3d": o3d.__version__}
    for name, fn in (("ctx", lambda: exp_ctx()), ("capacity", lambda: exp_capacity()), ("rehash", lambda: exp_rehash()),
                     ("integrate", lambda: exp_integrate(src, cfg)), ("chunk", lambda: exp_chunk(src, cfg)), ("extract", lambda: exp_extract(src, cfg, max_mib=a.max_mib, out_cb=lambda r: print('  row', json.dumps(r), flush=True)))):
        if name in skip:
            continue
        t = time.time(); res[name] = fn(); print(name, json.dumps(res[name])[:1500], f"{time.time() - t:.1f}s", flush=True)
        json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
