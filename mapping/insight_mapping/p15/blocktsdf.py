"""P1.5 C — block-wise (spatially partitioned) weighted TSDF fusion with an explicit GPU memory budget.

    rep = fuse_session_blocks(ex, traj_csv, out_dir, cfg, block_size_m=None, budget_mib=None)

Same inputs, outputs (map.ply, map.pcd, mesh.ply, fuse_report.json) and report keys as ``p14.tsdf.fuse_session``; the voxel size is
NOT changed.  How it works (details: docs/P15_LARGE_SCENE.md):

  1. per-frame filtered depth + colour are computed once and cached on disk (``bt_frames.SessionFrames``);
  2. ``budget.plan``: an exact dry pass lists every voxel block the integration will touch; the scene is cut into disjoint
     axis-aligned *units* (kd split by block count, or a regular grid of ``block_size_m``) such that the predicted peak GPU memory
     of every unit <= budget;
  3. for every unit (sequentially, GPU memory released in between): a ``WeightedTSDF`` (p14, unmodified) integrates every frame
     whose frustum touches core+margin, restricted to blocks inside core+margin (``_RegionVBG`` filters the unique-block list; the
     integration kernel itself is untouched, so each voxel receives bit-identical updates in the same frame order), then prune,
     point extraction and mesh extraction of core+margin, keeping only what the CORE owns;
  4. per-unit results are spilled to disk and merged by streaming writers (``bt_io``, ``bt_mesh.stitch_meshes``): no duplicates,
     seam vertices shared, global small-component removal, vertex normals accumulated across seams.

Voxel lattices of all units are the monolithic lattice (unit boundaries are multiples of the 8-voxel block), hence the result is
statistically (almost bit-) identical to the monolithic one.
"""
from __future__ import annotations

import gc
import json
import os
import shutil
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np
import open3d as o3d
import open3d.core as o3c

from ..p14 import tsdf as P14
from . import budget as B
from . import bt_io, bt_mesh
from .bt_frames import SessionFrames
from .bt_gpu import GpuMeter, process_gpu_mib


class _NoBlocks(Exception):
    pass


class _RegionVBG:
    """Proxy around ``VoxelBlockGrid``: ``compute_unique_block_coordinates`` returns only blocks inside the region box
    (optionally one slice of them, to bound the integrate temporaries); everything else is delegated unchanged."""

    def __init__(self, vbg, owner):
        object.__setattr__(self, "_vbg", vbg)
        object.__setattr__(self, "_owner", owner)

    def __getattr__(self, name):
        return getattr(self._vbg, name)

    def compute_unique_block_coordinates(self, *a):
        o = self._owner
        if o._piece is not None:
            return o._pieces[o._piece]
        c = self._vbg.compute_unique_block_coordinates(*a)
        cn = c.cpu().numpy()
        m = np.all((cn >= o.rlo) & (cn < o.rhi), axis=1)
        if not m.all():
            cn = cn[m]
        if len(cn) == 0:
            raise _NoBlocks()
        if o.chunk and len(cn) > o.chunk:
            cn = cn[np.lexsort((cn[:, 2], cn[:, 1], cn[:, 0]))]
            parts = np.array_split(cn, int(np.ceil(len(cn) / o.chunk)))
        else:
            parts = [cn]
        if o.pad:
            # cuBLAS picks a different sgemm kernel below ~5.5e4 columns (= 110 blocks); the projected voxel depths then differ in the
            # last bit between a small and a large call.  Padding every call to >= o.pad blocks (repeating blocks; the repeated
            # voxels receive the same update from the same old value, i.e. idempotent) keeps every call on the large-N kernel,
            # so a voxel gets the same value in every unit and in the monolithic grid (verified against the monolithic path).
            parts = [p if len(p) >= o.pad else p[np.arange(o.pad) % len(p)] for p in parts]
        o._pieces = [o3c.Tensor(np.ascontiguousarray(p, np.int32), device=o.dev) for p in parts]
        return o._pieces[0]


class RegionTSDF(P14.WeightedTSDF):
    """p14.tsdf.WeightedTSDF restricted to the blocks of a region box [rlo, rhi) (block coordinates)."""

    PAD_BLOCKS = 400

    def __init__(self, cfg, K, shape, rlo, rhi, chunk=0, pad=None):
        super().__init__(cfg, K, shape)
        self.rlo, self.rhi, self.chunk = np.asarray(rlo), np.asarray(rhi), int(chunk)
        self.pad = self.PAD_BLOCKS if pad is None else int(pad)
        self._pieces, self._piece = None, None
        self.vbg = _RegionVBG(self.vbg, self)

    def close(self):
        """Break the vol <-> proxy reference cycle so the GPU buffers are freed immediately (not at the next GC run)."""
        self._pieces = None
        raw = self.vbg._vbg
        self.vbg = None
        del raw

    def integrate_region(self, z, T_wd, w_img, tau_img, col_img=None, col_mask=None) -> int:
        """One frame -> the region.  Returns the number of integrate() calls (>1 when the frame's blocks were sliced)."""
        self._pieces, self._piece = None, None
        try:
            self.integrate(z, T_wd, w_img, tau_img, col_img, col_mask)
        except _NoBlocks:
            return 0
        n = len(self._pieces)
        for j in range(1, n):
            self._piece = j
            self.integrate(z, T_wd, w_img, tau_img, col_img, col_mask)
        self._pieces, self._piece = None, None
        return n


def _fill_stats(geom):
    return P14.fill_missing_colour(geom)


def _extract_points(vol, cfg, lo, hi, bs):
    """Core-owned points (xyz, normal, colour 0..1) of the unit + #points without direct colour."""
    g = vol.vbg.extract_point_cloud(weight_threshold=cfg.min_weight).to_legacy()
    if len(g.points) == 0:
        return None
    if g.has_normals():
        g.normalize_normals()
    if g.has_colors():
        g.colors = o3d.utility.Vector3dVector(np.clip(np.asarray(g.colors), 0, 1))
    P = np.asarray(g.points)
    miss = None
    if cfg.color and g.has_colors():
        C0 = np.asarray(g.colors)
        miss = C0.sum(1) <= 1e-6
        P14.fill_missing_colour(g)                 # neighbours within 5 cm are inside the region (margin >= 1 block)
    own = bt_mesh.owner_mask_points(P, lo, hi, bs)
    P = P[own]
    N = np.asarray(g.normals)[own] if g.has_normals() else np.zeros_like(P)
    C = np.asarray(g.colors)[own] if g.has_colors() else np.full((len(P), 3), 0.5)
    return {"P": P, "N": N, "C": C.astype(np.float32), "uncol": int(miss[own].sum()) if miss is not None else 0}


def _core_blocks(vol, lo, hi):
    hm = vol.vbg.hashmap()
    buf = hm.active_buf_indices().to(o3c.int64)
    if buf.shape[0] == 0:
        return 0
    k = hm.key_tensor()[buf].cpu().numpy()
    return int(np.all((k >= np.asarray(lo)) & (k < np.asarray(hi)), 1).sum())


def process_unit(src, unit, cfg, tmp: Path, meter: GpuMeter, log=print, tick=lambda n=1: None) -> dict:
    """Integrate + extract one unit; spills ``u<idx>_pts.npz`` / ``u<idx>_mesh.npz`` into tmp.  Returns the unit record."""
    bs = cfg.voxel * cfg.block_resolution
    K = src.K
    rlo, rhi = unit.region_lo, unit.region_hi
    ucfg = P14.cfg_from_dict({**asdict(cfg), "block_count": int(unit.capacity)})
    rec = {"idx": unit.idx, "lo": unit.lo, "hi": unit.hi, "core_blocks_pred": unit.core_blocks, "region_blocks_pred": unit.region_blocks,
           "capacity": unit.capacity, "frames": int(len(unit.frames)), "predicted_mib": unit.predicted_mib}
    o3c.cuda.release_cache()
    rec["mem_at_start_mib"] = process_gpu_mib()
    meter.reset_peak()
    t_load = t_int = 0.0
    calls = 0
    vol = RegionTSDF(ucfg, K, src.shape, rlo, rhi, chunk=unit.int_chunk_blocks)
    for i in unit.frames:
        t0 = time.time()
        z, col, cm = src.get(int(i))
        T = src.pose(int(i))
        wimg = P14.weight_map(z, ucfg, K); timg = P14.trunc_map(z, ucfg)
        colf = None if col is None else col.astype(np.float32)
        t_load += time.time() - t0
        t0 = time.time()
        calls += vol.integrate_region(z, T, wimg, timg, colf, cm)
        t_int += time.time() - t0
        tick()
    o3c.cuda.synchronize()
    rec["integrate_s"], rec["load_s"], rec["integrate_calls"] = t_int, t_load, calls
    rec["active_blocks_region"] = vol.active_blocks()
    rec["hash_capacity"] = int(vol.vbg.hashmap().capacity())
    rec["mem_after_integrate_mib"] = process_gpu_mib()
    rec["peak_integrate_mib"] = meter.peak_mib
    meter.reset_peak(); unit_peak = rec["peak_integrate_mib"]
    o3c.cuda.release_cache()
    pruned = vol.prune()
    rec["pruned_region"] = int(pruned)
    rec["active_core_blocks"] = _core_blocks(vol, unit.lo, unit.hi)
    rec["active_blocks_region_after_prune"] = vol.active_blocks()
    o3c.cuda.release_cache()
    t0 = time.time()
    empty = vol.active_blocks() == 0           # every block pruned (too few observations): Open3D refuses to extract from an empty grid
    rec["empty_after_prune"] = bool(empty)
    pts = None if empty else _extract_points(vol, cfg, unit.lo, unit.hi, bs)
    rec["extract_points_s"] = time.time() - t0
    rec["peak_points_mib"] = meter.peak_mib; unit_peak = max(unit_peak, meter.peak_mib); meter.reset_peak()
    rec["points"] = 0
    if pts is not None and len(pts["P"]):
        np.savez(tmp / f"u{unit.idx}_pts.npz", P=pts["P"], N=pts["N"], C=pts["C"])
        rec["points"] = int(len(pts["P"])); rec["points_without_colour"] = pts["uncol"]
    o3c.cuda.release_cache()
    rec["mesh_triangles"] = 0
    if cfg.mesh and not empty:
        t0 = time.time()
        m = vol.vbg.extract_triangle_mesh(weight_threshold=cfg.min_weight).to_legacy()
        d = bt_mesh.unit_mesh(m, unit.lo, unit.hi, bs, fill_fn=_fill_stats if cfg.color else None)
        rec["extract_mesh_s"] = time.time() - t0
        if d is not None:
            bt_mesh.save_unit_mesh(tmp / f"u{unit.idx}_mesh.npz", d)
            rec["mesh_triangles"] = int(len(d["T"]))
        del m
    rec["peak_mesh_mib"] = meter.peak_mib; unit_peak = max(unit_peak, meter.peak_mib)
    vol.close()
    del vol
    gc.collect()
    o3c.cuda.synchronize()
    o3c.cuda.release_cache()
    rec["measured_peak_mib"] = unit_peak
    rec["mem_after_release_mib"] = process_gpu_mib()
    return rec


def fuse_frames_blocks(src, out_dir, cfg: P14.TSDFConfig | None = None, block_size_m=None, budget_mib=None, log=print,
                       progress=lambda f, msg="": None, plan_obj: B.Plan | None = None, dry: B.DryPass | None = None,
                       model: B.MemModel | None = None, keep_tmp=False, write=True, max_edge_m=None, extra_report=None) -> dict:
    """Block-wise fusion of any frame source (see bt_frames).  ``plan_obj`` may be given (e.g. from ``budget.plan``)."""
    cfg = cfg or P14.TSDFConfig()
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    tmp = out / "bt_tmp"
    if tmp.exists():
        shutil.rmtree(tmp)
    tmp.mkdir()
    t_all = time.time()
    tm = {"alloc_plan_s": 0.0, "load_filter_s": 0.0, "colour_s": 0.0, "integrate_s": 0.0, "extract_points_s": 0.0, "extract_mesh_s": 0.0}
    budget_mib = float(budget_mib) if budget_mib else B.auto_budget_mib()
    t0 = time.time()
    if plan_obj is None:
        plan_obj = B.plan(src, cfg, budget_mib, dp=dry, block_size_m=block_size_m, model=model, max_edge_m=max_edge_m, mesh=cfg.mesh,
                          progress=lambda f, m="": progress(0.05 * f, m))
    tm["alloc_plan_s"] = time.time() - t0
    for w in plan_obj.warnings:
        log(f"blocks WARNING: {w}")
    log(f"blocks: {len(plan_obj.units)} units, {plan_obj.total_blocks} blocks, predicted peak {plan_obj.predicted_peak_mib:.0f} MiB "
        f"(budget {budget_mib:.0f}), monolithic would need {plan_obj.monolithic_mib:.0f} MiB, voxel {cfg.voxel} (unchanged)")
    total_visits = max(plan_obj.frame_visits, 1)
    done = [0]

    def tick(n=1):
        done[0] += n
        progress(0.05 + 0.80 * done[0] / total_visits, f"integrate {done[0]}/{total_visits} frame-visits")

    recs = []
    meter = GpuMeter(0.05).start()
    peak_pre = meter.peak_mib                  # planning / dry pass
    t_units = time.time()
    for u in plan_obj.units:
        if u.frames is None or len(u.frames) == 0:
            continue
        r = process_unit(src, u, cfg, tmp, meter, log=log, tick=tick)
        recs.append(r)
        log(f"  unit {u.idx + 1}/{len(plan_obj.units)}: {r['frames']} frames, {r['active_blocks_region']} blocks, {r['points']} pts, "
            f"{r['mesh_triangles']} tris, peak {r['measured_peak_mib']:.0f} MiB (pred {u.predicted_mib:.0f})")
    meter.stop()
    gpu_peak = max([peak_pre] + [r['measured_peak_mib'] for r in recs])
    tm["integrate_s"] = sum(r["integrate_s"] for r in recs)
    tm["load_filter_s"] += sum(r["load_s"] for r in recs)
    tm["extract_points_s"] = sum(r["extract_points_s"] for r in recs)
    tm["extract_mesh_s"] = sum(r.get("extract_mesh_s", 0.0) for r in recs)
    tm["units_total_s"] = time.time() - t_units
    # ---------------------------------------------------------------- merge (streaming, host RAM bounded by one unit)
    t0 = time.time()
    progress(0.88, "merge points")
    pfiles = [tmp / f"u{r['idx']}_pts.npz" for r in recs if r["points"]]
    n_pts = int(sum(r["points"] for r in recs))
    ext_lo = np.full(3, np.inf); ext_hi = np.full(3, -np.inf)
    if write:
        wp, wc = bt_io.PlyPointWriter(out / "map.ply", n_pts), bt_io.PcdPointWriter(out / "map.pcd", n_pts)
        for f in pfiles:
            z = np.load(f)
            wp.write(z["P"], z["N"], z["C"]); wc.write(z["P"], z["N"], z["C"])
            ext_lo = np.minimum(ext_lo, z["P"].min(0)); ext_hi = np.maximum(ext_hi, z["P"].max(0))
        wp.close(); wc.close()
    mesh_stats = {}
    mfiles = [tmp / f"u{r['idx']}_mesh.npz" for r in recs if r["mesh_triangles"]]
    if cfg.mesh and write and mfiles:
        progress(0.93, "stitch mesh")
        mesh_stats = bt_mesh.stitch_meshes(mfiles, out / "mesh.ply", cfg.mesh_min_triangles, tmp, voxel=cfg.voxel, log=log)
    elif cfg.mesh and write:
        bt_io.PlyMeshWriter(out / "mesh.ply", 0, 0).close()
    tm["write_s"] = time.time() - t0
    nf = src.n
    s = src.stats
    n_noncol = int(sum(r.get("points_without_colour", 0) for r in recs))
    rep = {"config": asdict(cfg), "voxel_used": cfg.voxel,
           "alloc_plan": {"blocks_at_requested_voxel": plan_obj.total_blocks, "requested_voxel": cfg.voxel, "voxel": cfg.voxel,
                          "predicted_mib": [plan_obj.predicted_peak_mib], "block_count": int(max((u.capacity for u in plan_obj.units), default=0)),
                          "budget_mib": budget_mib, "monolithic_predicted_mib": plan_obj.monolithic_mib},
           "trajectory": s.get("trajectory", ""), "frames_integrated": nf, "frames_in_traj": s.get("frames_in_traj", nf),
           "frames_outside_traj": s.get("frames_outside_traj", 0), "rgb_paired": s.get("rgb_paired", 0),
           "pixel_retention_after_filter": s.get("px_kept", 0) / max(s.get("px_raw", 0), 1) if s.get("px_raw") else None,
           "points": n_pts, "points_without_direct_colour": (n_noncol / max(n_pts, 1)) if cfg.color else None,
           "mesh_vertices": mesh_stats.get("vertices", 0), "mesh_triangles": mesh_stats.get("triangles", 0),
           "active_blocks": int(sum(r["active_core_blocks"] for r in recs)),
           "pruned_blocks": int(sum(r["active_blocks_region"] - r["active_blocks_region_after_prune"] for r in recs)),
           "extract_chunks": len(recs),
           "voxel_memory_mib_est": sum(r["active_core_blocks"] for r in recs) * cfg.block_resolution ** 3 * 24 / 2 ** 20,
           "gpu_mem_this_process_mib_peak": gpu_peak, "peak_rss_mib": _rss_mib()}
    if n_pts and write:
        rep["map_extent_m"] = (ext_hi - ext_lo).tolist()
    rep["blocks"] = {"mode": "blocks", "budget_mib": budget_mib, "n_units": len(plan_obj.units), "unit_block_size_requested_m": block_size_m,
                     "margin_blocks": plan_obj.margin_blocks, "block_m": plan_obj.block_m, "predicted_peak_mib": plan_obj.predicted_peak_mib,
                     "measured_peak_mib": gpu_peak, "monolithic_predicted_mib": plan_obj.monolithic_mib,
                     "frame_visits": plan_obj.frame_visits, "frame_visits_per_frame": plan_obj.frame_visits / max(nf, 1),
                     "dry_pass_s": plan_obj.dry_seconds, "fits": plan_obj.fits, "warnings": plan_obj.warnings, "mesh_stitch": mesh_stats,
                     "units": recs}
    if extra_report:
        rep["blocks"].update(extra_report)
    tm["total_s"] = time.time() - t_all
    rep["timings_s"] = tm
    rep["fps"] = nf / max(tm["total_s"], 1e-6)
    if write:
        (out / "fuse_report.json").write_text(json.dumps(rep, indent=1, default=float))
    if not keep_tmp:
        shutil.rmtree(tmp, ignore_errors=True)
    log(f"fuse_session_blocks: {nf} frames, {n_pts} pts, {rep['mesh_triangles']} tris, {tm['total_s']:.1f}s, gpu peak {gpu_peak:.0f} MiB "
        f"(budget {budget_mib:.0f}, predicted {plan_obj.predicted_peak_mib:.0f})")
    o3c.cuda.release_cache()
    return rep


def _rss_mib():
    import resource
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0


def fuse_session_blocks(ex, traj_csv, out_dir, cfg: P14.TSDFConfig | None = None, block_size_m=None, budget_mib=None, log=print,
                        progress=lambda f, msg="": None, frames=None, cache_dir=None, keep_cache=False, threads=8,
                        model: B.MemModel | None = None, **kw) -> dict:
    """Drop-in for ``p14.tsdf.fuse_session`` with a GPU memory budget.

    Args (beyond fuse_session): block_size_m — regular unit grid size in metres (None = automatic kd partition under the budget);
    budget_mib — peak GPU memory of THIS process (None = free GPU memory - 1.5 GiB, capped at 12 GiB); cache_dir — where the per-frame
    depth/colour cache lives (default ``out_dir/bt_cache``, deleted afterwards unless keep_cache=True; give a persistent directory
    to reuse it across runs).  Extra keyword arguments go to ``fuse_frames_blocks``."""
    cfg = cfg or P14.TSDFConfig()
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    cdir = Path(cache_dir) if cache_dir else out / "bt_cache"
    t0 = time.time()
    src = SessionFrames(ex, traj_csv, cfg, cache_dir=cdir, sel=frames, threads=threads, log=log,
                        progress=lambda f, m="": progress(0.0, m))
    t_cache = time.time() - t0
    src.stats["trajectory"] = str(traj_csv)
    rep = fuse_frames_blocks(src, out, cfg, block_size_m=block_size_m, budget_mib=budget_mib, log=log, progress=progress, model=model,
                             extra_report={"frame_cache": {**src.cache_info, "dir": str(cdir), "seconds_total": t_cache}}, **kw)
    rep["timings_s"]["frame_cache_s"] = t_cache
    rep["timings_s"]["load_filter_s"] += t_cache
    rep["timings_s"]["total_s"] += t_cache
    (out / "fuse_report.json").write_text(json.dumps(rep, indent=1, default=float))
    if not keep_cache and not cache_dir:
        shutil.rmtree(cdir, ignore_errors=True)
    return rep


def should_use_blocks(ex_or_frames, traj_csv=None, cfg: P14.TSDFConfig | None = None, budget_mib=None, cache_dir=None, **kw):
    """``fusion_mode=auto`` helper for the pipeline: does the monolithic P1.4 grid fit the budget?

    ``ex_or_frames`` is an ``Extracted`` (then ``traj_csv`` is required; the frame cache is built in ``cache_dir`` and reused by
    ``fuse_session_blocks(cache_dir=...)``) or a frame source.  Returns (use_blocks, info)."""
    cfg = cfg or P14.TSDFConfig()
    budget_mib = float(budget_mib) if budget_mib else B.auto_budget_mib()
    src = ex_or_frames
    if traj_csv is not None:
        src = SessionFrames(ex_or_frames, traj_csv, cfg, cache_dir=cache_dir)
    use, info = B.should_use_blocks(src, cfg, budget_mib, **kw)
    info.pop("dry_pass", None)
    return use, info


if __name__ == "__main__":
    import argparse
    from ..extract import Extracted
    ap = argparse.ArgumentParser(description="P1.5 block-wise TSDF fusion (GPU memory budget)")
    ap.add_argument("work"); ap.add_argument("traj"); ap.add_argument("out")
    ap.add_argument("--budget-mib", type=float); ap.add_argument("--block-size", type=float)
    ap.add_argument("--cache-dir"); ap.add_argument("--cfg", help="json with TSDFConfig overrides")
    a = ap.parse_args()
    c = P14.cfg_from_dict({**asdict(P14.TSDFConfig()), **(json.loads(Path(a.cfg).read_text()) if a.cfg else {})})
    fuse_session_blocks(Extracted(a.work), a.traj, a.out, c, block_size_m=a.block_size, budget_mib=a.budget_mib, cache_dir=a.cache_dir,
                        keep_cache=bool(a.cache_dir))
