"""P1.5 C / P1.7 M — GPU memory model, budget planner and spatial partition for block-wise TSDF fusion.

UNIT (P1.7): every number here — predictions, ``budget_mib``, ``Plan.predicted_peak_mib``, ``auto_budget_mib`` — is the unified *GPU peak*
(p15.gpupeak): max over time of the nvidia-smi/NVML per-pid ``used_memory`` of the job process (tree) = CUDA context + allocator pool + live tensors.

Block-wise (unit) model, measured on RTX 4090 / Open3D 0.20 CUDA (``bt_membench`` + the P1.7 refit, docs/P15_LARGE_SCENE.md §3)::

    peak(unit) = unit_pad * ( ctx + cap * block_bytes + max( integrate_transient, extract_transient ) )

    ctx                 CUDA context + kernels held by the process (~0.56 GiB steady state)
    cap * block_bytes   VoxelBlockGrid with `cap` hash-map slots; every slot owns 8^3 voxels x (tsdf, weight, colour x3, cw)
                        = 12288 B + ~1 % hash-map overhead, allocated at construction (capacity, NOT active blocks)
    integrate_transient per-call temporaries of WeightedTSDF.integrate ~ c_int * (blocks touched by ONE frame inside the unit)
    extract_transient   marching cubes / point extraction temporaries ~ c_pcd|c_mesh * (blocks that survive pruning)

Monolithic (P1.4 ``fuse_session``) model (P1.7 refit against per-pid peaks; the caching allocator never returns the integrate temporaries)::

    peak(mono) = mono_margin * ( ctx + grid(1.2 N + 2000) + a * f_mean + b * N )        N = blocks of the scene, f_mean = mean blocks per frame

A hash-map growth (activating more blocks than ``cap``) briefly needs old + new (= 3 x old capacity): ``plan`` therefore
pre-sizes ``cap`` from an exact dry pass (never grows).  The Open3D CUDA caching allocator never returns memory to the driver by itself, so
the block pipeline calls ``release_cache`` between phases and units; the model assumes that.

Safety rule: ``unit_pad`` / ``mono_margin`` are chosen so that predicted >= measured for EVERY known measurement (and for every leave-one-out
refit of the monolithic model); see ``fit_report()`` and docs/P15_LARGE_SCENE.md for the prediction-error table.

Public API
----------
    dp   = dry_pass(frames, cfg)                  # exact unique voxel blocks of every frame (GPU, ~2 ms / frame)
    plan = plan(frames, cfg, budget_mib, ...)     # -> Plan (units = disjoint cores, frame lists, predicted peak)
    should_use_blocks(frames, cfg, budget_mib)    # -> (bool, info): does the monolithic grid fit?
    model = MemModel()                            # measured constants; MemModel.from_json(membench.json) to recalibrate

Coordinates: block coordinates are integers b = floor(p / (voxel * block_resolution)) in world frame, so every unit boundary is a
multiple of the block size (8 voxels) and all units share the same voxel lattice as the monolithic grid.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, dataclass, field

import numpy as np
import open3d as o3d
import open3d.core as o3c

OFF = 1 << 20
MASK = (1 << 21) - 1


def pack(b: np.ndarray) -> np.ndarray:
    """(N,3) int block coords -> int64 keys (21 bits / axis, +-1M blocks)."""
    b = b.astype(np.int64) + OFF
    return (b[:, 0] << 42) | (b[:, 1] << 21) | b[:, 2]


def unpack(k: np.ndarray) -> np.ndarray:
    k = np.asarray(k, np.int64)
    return np.stack([(k >> 42) & MASK, (k >> 21) & MASK, k & MASK], 1) - OFF


# ------------------------------------------------------------------------------------------------ memory model
@dataclass
class MemModel:
    """Constants measured with bt_membench on RTX 4090 / Open3D 0.20.0 (MiB / bytes).  ``safety`` multiplies the variable part."""
    ctx_mib: float = 560.0                     # CUDA context 460 MiB + cuBLAS/marching-cubes modules + allocator residue after the first unit (steady state ~1.05-1.1 GiB)
    block_bytes: float = 12361.0                # per hash-map slot (linear fit over capacity 25k..400k; 12288 data + hash overhead)
    fixed_mib: float = 16.0
    rehash_factor: float = 3.0                  # transient old+new = 3 x grid of the old capacity when the map grows
    # integrate() temporaries as a function of the blocks k of ONE integrate call (reserved memory above grid + base; unit runs on
    # room_loop: k=1500 -> 0.23..0.51 GiB, k=3000 -> 0.77 GiB; unsliced 8.8k-block frame -> 2.75 GiB).  The caching allocator fragments
    # with the varying call sizes, hence the generous small-k coefficient.
    int_mib_per_block_small: float = 0.30       # k <= 1500
    int_mib_per_block_mid: float = 0.36         # beyond 1500 (up to ~6000)
    int_mib_per_block_large: float = 0.33       # unsliced frames (monolithic p14 path)
    int_small_limit: int = 1500
    pcd_bytes_per_block: float = 1.0e3          # point extraction transient per surviving block (measured 0 .. 0.75 KB)
    mesh_bytes_per_block: float = 10.0e3        # marching cubes transient per surviving block (measured 7.6 .. 10.0 KB)
    keep_frac: float = 0.5                      # fraction of activated blocks that survive prune(min_weight) (measured 0.41 .. 0.68)
    cap_slack: float = 1.04                     # hash capacity = active * slack + 2000
    safety: float = 1.10
    alloc_cache_extra: float = 0.0              # extra fraction for allocator fragmentation (measured ~0 with release_cache)
    unit_pad: float = 1.05                      # P1.7 safety margin on the block (unit) prediction: the worst measured under-prediction was -4 % (scale_test, 1.2 GiB budget)
    # P1.7 monolithic refit (12 per-pid measurements, LP envelope pred >= measured, then x mono_margin; see fit_report())
    mono_a_fmean: float = 0.3264                # MiB per (mean blocks touched by one frame): pooled, never-released integrate temporaries
    mono_b_blocks: float = 0.01464              # MiB per scene block: extraction sub-grids + marching cubes + pool growth with scene size
    mono_margin: float = 1.10                   # leave-one-out worst under-prediction -8 % -> x1.10 (all LOO predictions >= measured)
    plan_base_mib: float = 0.0                  # decision / dry pass above ctx: measured 460-556 MiB total (the key set lives in ~16 B/block)
    plan_mib_per_block: float = 0.001
    measured: dict = field(default_factory=dict)

    def grid_mib(self, cap):
        return cap * self.block_bytes / 2 ** 20 + self.fixed_mib

    def capacity_for(self, active_blocks):
        return int(active_blocks * self.cap_slack) + 2000

    def int_transient_mib(self, k, sliced=True):
        if not sliced:
            return self.int_mib_per_block_large * k
        if k <= self.int_small_limit:
            return self.int_mib_per_block_small * k
        return self.int_mib_per_block_small * self.int_small_limit + self.int_mib_per_block_mid * (k - self.int_small_limit)

    def phase_integrate(self, cap, frame_blocks, chunk=None):
        k = frame_blocks if not chunk else min(frame_blocks, chunk)
        return self.ctx_mib + self.grid_mib(cap) + self.safety * self.int_transient_mib(k, bool(chunk))

    def phase_extract(self, cap, blocks, mesh=True):
        per = self.mesh_bytes_per_block if mesh else self.pcd_bytes_per_block
        return self.ctx_mib + self.grid_mib(cap) + self.safety * blocks * self.keep_frac * per / 2 ** 20

    def predict_unit(self, active_blocks, frame_blocks_max, mesh=True, chunk=None):
        cap = self.capacity_for(active_blocks)
        return max(self.phase_integrate(cap, min(frame_blocks_max, active_blocks), chunk), self.phase_extract(cap, active_blocks, mesh)) \
            * (1 + self.alloc_cache_extra) * self.unit_pad

    def plan_phase_mib(self, n_blocks):
        """Peak of the planning / decision dry pass (a hash set of block keys; no voxel data)."""
        return self.ctx_mib + self.plan_base_mib + self.plan_mib_per_block * n_blocks

    def predict_monolithic(self, active_blocks, frame_blocks_mean, mesh=True):
        """P1.4 ``fuse_session`` path (ONE grid, capacity 1.2 x blocks, unsliced integrate whose cached temporaries stay reserved; extraction
        from slab sub-grids on top).  P1.7 refit: ``peak = margin * (ctx + grid + a * f_mean + b * N)`` with ``f_mean`` = mean number of blocks one
        frame touches (the per-frame temporaries pool; scale_test 0.35 MiB/block-of-f_mean, wall_test 0.14-0.26) and ``N`` = scene blocks."""
        cap = int(active_blocks * 1.2) + 2000
        raw = self.ctx_mib + self.grid_mib(cap) + self.mono_a_fmean * frame_blocks_mean + self.mono_b_blocks * active_blocks
        return raw * self.mono_margin

    def to_json(self):
        return asdict(self)

    @classmethod
    def from_json(cls, path_or_dict):
        """Recalibrate from a bt_membench.json (fields ``ctx``, ``capacity``, ``extract``)."""
        d = json.load(open(path_or_dict)) if not isinstance(path_or_dict, dict) else path_or_dict
        m = cls()
        if "ctx" in d:
            m.ctx_mib = float(d["ctx"].get("ctx_after_kernel_mib", m.ctx_mib))
        if "capacity" in d:
            m.block_bytes = float(d["capacity"]["bytes_per_block_fit"]); m.fixed_mib = float(d["capacity"]["fixed_mib_fit"])
        rows = [r for r in d.get("extract", []) if "mesh_transient_bytes_per_block" in r]
        if rows:
            m.mesh_bytes_per_block = float(max(r["mesh_transient_bytes_per_block"] for r in rows))
            m.pcd_bytes_per_block = float(max(r["pcd_transient_bytes_per_block"] for r in rows))
            m.keep_frac = float(max(x["prune_frac_kept"] for x in rows))
        m.measured = {"source": "bt_membench"}
        return m


DEFAULT_MODEL = MemModel()


# ------------------------------------------------------------------------------------------------ dry pass
@dataclass
class DryPass:
    """Exact unique voxel blocks touched by the integration of every frame (no voxel data is allocated)."""
    keys: np.ndarray                     # (U,) int64 packed unique block coords of the whole scene
    frame_blocks: np.ndarray             # (N,) blocks touched by each frame
    frame_cells: list                    # per frame: sorted unique int64 packed COARSE cells (coarse = 8 x 8 x 8 blocks)
    coarse: int
    block_m: float
    seconds: float
    every: int = 1

    @property
    def n_blocks(self):
        return int(len(self.keys))


def dry_pass(frames, cfg, every: int = 1, coarse: int = 8, progress=lambda f, m="": None, device="CUDA:0") -> DryPass:
    """Dry allocation pass over ALL frames (``every``=1: exact for the filtered depth in the frame source)."""
    dev = o3c.Device(device)
    t0 = time.time()
    g = o3d.t.geometry.VoxelBlockGrid(attr_names=("weight",), attr_dtypes=(o3c.float32,), attr_channels=((1),), voxel_size=cfg.voxel,
                                      block_resolution=cfg.block_resolution, block_count=1000, device=dev)
    hs = o3c.HashSet(1 << 18, o3c.int32, (3,), dev)
    intr = o3c.Tensor(frames.K, o3c.float64)
    mult = float(cfg.trunc_max / cfg.voxel)
    fb = np.zeros(frames.n, np.int64)
    fc = [np.zeros(0, np.int64) for _ in range(frames.n)]
    for i in range(0, frames.n, every):
        z = frames.depth(i)
        if not np.any(z > 0):
            continue
        zmm = o3d.t.geometry.Image(o3c.Tensor(np.round(z * 1000).astype(np.uint16), device=dev))
        T_dw = np.linalg.inv(frames.pose(i))
        c = g.compute_unique_block_coordinates(zmm, intr, o3c.Tensor(T_dw, o3c.float64), 1000.0, float(z.max()) + 0.01, mult)
        hs.insert(c)
        cn = c.cpu().numpy()
        fb[i] = len(cn)
        fc[i] = np.unique(pack(np.floor_divide(cn, coarse)))
        if i % 100 == 0:
            progress(i / max(frames.n, 1), f"dry pass {i}/{frames.n}")
    keys = hs.key_tensor()[hs.active_buf_indices().to(o3c.int64)].cpu().numpy()
    del hs, g
    o3c.cuda.release_cache()
    keys = np.unique(pack(keys))
    return DryPass(keys=keys, frame_blocks=fb, frame_cells=fc, coarse=coarse, block_m=cfg.voxel * cfg.block_resolution,
                   seconds=time.time() - t0, every=every)


# ------------------------------------------------------------------------------------------------ partition
@dataclass
class Unit:
    """One spatial unit.  Core = [lo, hi) in block coordinates (disjoint across units, together they tile the scene);
    region = core expanded by ``margin`` blocks (what is integrated / extracted)."""
    idx: int
    lo: tuple
    hi: tuple
    margin: int
    core_blocks: int                     # activated blocks in the core
    region_blocks: int                   # activated blocks in the region (hash capacity is sized from this)
    frames: np.ndarray = None            # frame indices (ascending) whose frustum touches the region
    frame_blocks_max: int = 0
    capacity: int = 0
    int_chunk_blocks: int = 0
    predicted_mib: float = 0.0
    predicted_integrate_mib: float = 0.0
    predicted_extract_mib: float = 0.0

    @property
    def region_lo(self):
        return tuple(int(v) - self.margin for v in self.lo)

    @property
    def region_hi(self):
        return tuple(int(v) + self.margin for v in self.hi)

    def to_dict(self):
        d = asdict(self)
        d["frames"] = None if self.frames is None else len(self.frames)
        return d


@dataclass
class Plan:
    voxel: float
    requested_voxel: float
    budget_mib: float
    block_m: float
    margin_blocks: int
    units: list
    predicted_peak_mib: float            # max over units
    monolithic_mib: float                # model prediction of the P1.4 single-grid path
    total_blocks: int
    n_frames: int
    model: dict
    coarse_voxel_note: str = ""
    warnings: list = field(default_factory=list)
    fits: bool = True
    dry_seconds: float = 0.0
    frame_visits: int = 0                # sum over units of frames integrated (cost of the partition)

    def summary(self):
        d = {k: v for k, v in asdict(self).items() if k not in ("units", "model")}
        d["n_units"] = len(self.units)
        d["unit_core_blocks_max"] = max((u.core_blocks for u in self.units), default=0)
        d["unit_region_blocks_max"] = max((u.region_blocks for u in self.units), default=0)
        d["frame_visits_per_frame"] = self.frame_visits / max(self.n_frames, 1)
        return d


def margin_blocks(cfg, fill_radius=0.05) -> int:
    """Margin in blocks: the marching cubes / normal stencil needs 1 voxel, the colour fill of missing colours looks
    ``fill_radius`` (p14 fill_missing_colour: 5 cm) around a point and the outermost region voxels are incomplete."""
    bs = cfg.voxel * cfg.block_resolution
    return max(1, int(math.ceil((fill_radius + 2 * cfg.voxel) / bs - 1e-9)))


def _split(keys_k, lo, hi, m, cap_blocks, depth, out, max_edge_blocks=None, min_edge=2):
    """kd-split of the box [lo,hi) until #activated blocks in core+margin <= cap_blocks.  keys_k: (n,3) int block coords of
    all activated blocks within the parent's region."""
    lo = np.asarray(lo); hi = np.asarray(hi)
    rlo, rhi = lo - m, hi + m
    inreg = np.all((keys_k >= rlo) & (keys_k < rhi), 1)
    kr = keys_k[inreg]
    if len(kr) == 0:
        return
    core = np.all((kr >= lo) & (kr < hi), 1)
    ncore = int(core.sum())
    if ncore == 0:
        return
    edge = hi - lo
    too_big = len(kr) > cap_blocks or (max_edge_blocks is not None and edge.max() > max_edge_blocks)
    if not too_big or edge.max() <= min_edge:
        out.append((lo, hi, ncore, len(kr)))
        return
    ax = int(np.argmax(edge))
    if max_edge_blocks is not None and edge.max() > max_edge_blocks and len(kr) <= cap_blocks:
        cut = int(lo[ax] + edge[ax] // 2)                       # geometric split to honour the max edge
    else:
        cut = int(np.median(kr[core][:, ax]))                    # median split: balanced block counts
        cut = min(max(cut, lo[ax] + 1), hi[ax] - 1)
    h1 = hi.copy(); h1[ax] = cut
    l2 = lo.copy(); l2[ax] = cut
    _split(kr, lo, h1, m, cap_blocks, depth + 1, out, max_edge_blocks, min_edge)
    _split(kr, l2, hi, m, cap_blocks, depth + 1, out, max_edge_blocks, min_edge)


def partition(dp: DryPass, cfg, cap_blocks: int, block_size_m: float | None = None, margin: int | None = None,
              max_edge_m: float | None = None) -> list:
    """Disjoint units tiling the scene.  Without ``block_size_m`` a kd median split by activated-block count is used (units are as
    large as ``cap_blocks`` allows); with ``block_size_m`` a regular grid of that cell size is laid out first (each cell is
    then split further only if it exceeds ``cap_blocks``)."""
    m = margin_blocks(cfg) if margin is None else int(margin)
    kb = unpack(dp.keys)
    if len(kb) == 0:
        return [], m
    lo0 = kb.min(0); hi0 = kb.max(0) + 1
    out = []
    if block_size_m:
        ncell = max(int(round(block_size_m / dp.block_m)), 2 * m + 1)
        gl = (np.floor_divide(lo0, ncell)) * ncell
        gh = (np.floor_divide(hi0 - 1, ncell) + 1) * ncell
        cid = np.floor_divide(kb, ncell)
        cells = np.unique(cid, axis=0)
        for c in cells:                                     # only cells containing activated blocks
            clo = c * ncell; chi = clo + ncell
            _split(kb, clo, chi, m, cap_blocks, 0, out, None)
    else:
        mx = None if max_edge_m is None else max(int(max_edge_m / dp.block_m), 2)
        _split(kb, lo0, hi0, m, cap_blocks, 0, out, mx)
    return list(out), m


def assign_frames(dp: DryPass, units_boxes, m):
    """Frames (ascending) whose coarse cells overlap each unit's region box (conservative superset of the exact block test)."""
    sizes = np.array([len(c) for c in dp.frame_cells])
    allc = np.concatenate([c for c in dp.frame_cells if len(c)]) if sizes.sum() else np.zeros(0, np.int64)
    fid = np.repeat(np.arange(len(sizes)), sizes)
    cb = unpack(allc) * dp.coarse
    res = []
    for lo, hi, _, _ in units_boxes:
        rlo, rhi = np.asarray(lo) - m, np.asarray(hi) + m
        ov = np.all((cb < rhi) & (cb + dp.coarse > rlo), 1)
        res.append(np.unique(fid[ov]))
    return res


def plan(frames, cfg, budget_mib: float, dp: DryPass | None = None, block_size_m: float | None = None, margin: int | None = None,
         model: MemModel | None = None, max_edge_m: float | None = None, mesh: bool = True, every: int = 1,
         allow_coarser_voxel: bool = False, headroom: float = 0.0, pre_phase_mib: float = 0.0, int_chunk_blocks: int | None = None, max_region_blocks: int = 150000, progress=lambda f, m="": None) -> Plan:
    """Plan block-wise fusion of ``frames`` (a frame source, see bt_frames) under a GPU budget (MiB, process-total incl. CUDA context).

    Chooses the unit partition (kd split by activated blocks, or a regular grid of ``block_size_m``), hash capacity per unit and the
    frame lists such that the predicted peak <= budget.  The voxel size is NEVER changed unless ``allow_coarser_voxel`` and even
    a 2^3-block unit cannot fit (reported in ``warnings`` / ``coarse_voxel_note``)."""
    model = model or DEFAULT_MODEL
    dp = dp or dry_pass(frames, cfg, every=every, progress=progress)
    warnings = []
    user_budget = float(budget_mib)
    budget_mib = user_budget * (1.0 - headroom)       # planner target (P1.7: the margin lives in model.unit_pad, headroom defaults to 0)
    fb_max = int(dp.frame_blocks.max()) if len(dp.frame_blocks) else 0
    chunk = int_chunk_blocks if int_chunk_blocks is not None else (3000 if budget_mib >= 4500 else 1500)
    # largest region (blocks) whose predicted peak fits the budget (Open3D CUDA marching cubes also fails above ~5e5 blocks)
    lo_, hi_ = 100, max(min(dp.n_blocks, max_region_blocks), 200)
    while lo_ < hi_:
        mid = (lo_ + hi_ + 1) // 2
        if model.predict_unit(mid, fb_max, mesh, chunk) <= budget_mib:
            lo_ = mid
        else:
            hi_ = mid - 1
    cap_blocks = lo_
    if model.predict_unit(cap_blocks, fb_max, mesh, chunk) > budget_mib:
        warnings.append(f"budget {budget_mib:.0f} MiB is below the minimum (~{model.predict_unit(100, fb_max, mesh, chunk):.0f} MiB: "
                        f"CUDA context + integrate temporaries of one frame); results will exceed it")
    boxes, m = partition(dp, cfg, cap_blocks, block_size_m, margin, max_edge_m)
    flist = assign_frames(dp, boxes, m)
    units = []
    for i, ((lo, hi, nc, nr), fr) in enumerate(zip(boxes, flist)):
        fbm = int(dp.frame_blocks[fr].max()) if len(fr) else 0
        cap = model.capacity_for(nr)
        pi = model.phase_integrate(cap, min(fbm, nr), chunk); pe = model.phase_extract(cap, nr, mesh)
        units.append(Unit(idx=i, lo=tuple(int(v) for v in lo), hi=tuple(int(v) for v in hi), margin=m, core_blocks=nc, region_blocks=nr,
                          frames=fr, frame_blocks_max=fbm, capacity=cap, int_chunk_blocks=chunk, predicted_mib=max(pi, pe) * (1 + model.alloc_cache_extra) * model.unit_pad,
                          predicted_integrate_mib=pi, predicted_extract_mib=pe))
    # order: time order of the first frame touching the unit (frames are time ordered -> small active window), then x/y/z
    units.sort(key=lambda u: (int(u.frames[0]) if u.frames is not None and len(u.frames) else 1 << 30, u.lo))
    for i, u in enumerate(units):
        u.idx = i
    peak = max([u.predicted_mib for u in units] + [float(pre_phase_mib), model.plan_phase_mib(dp.n_blocks)], default=model.ctx_mib)
    fm = float(dp.frame_blocks[dp.frame_blocks > 0].mean()) if (dp.frame_blocks > 0).any() else 0.0
    mono = model.predict_monolithic(dp.n_blocks, fm, mesh)
    mono_cap = model.capacity_for(int(dp.n_blocks))
    mono_rehash_free = mono
    voxel = cfg.voxel
    note = ""
    fits = peak <= user_budget
    if not fits and allow_coarser_voxel:
        note = (f"LAST RESORT: even the smallest unit does not fit; a coarser voxel (x1.5 -> {cfg.voxel * 1.5:.4f} m) would be needed "
                f"(predicted {peak:.0f} MiB > budget {budget_mib:.0f} MiB)")
        warnings.append(note)
    return Plan(voxel=voxel, requested_voxel=cfg.voxel, budget_mib=user_budget, block_m=dp.block_m, margin_blocks=m, units=units,
                predicted_peak_mib=peak, monolithic_mib=mono_rehash_free, total_blocks=dp.n_blocks, n_frames=frames.n,
                model=model.to_json(), coarse_voxel_note=note, warnings=warnings, fits=fits, dry_seconds=dp.seconds,
                frame_visits=int(sum(len(u.frames) for u in units)))


def should_use_blocks(frames, cfg, budget_mib: float, dp: DryPass | None = None, model: MemModel | None = None, mesh: bool = True,
                      every: int = 1):
    """``fusion_mode=auto``: True when the monolithic single grid (P1.4 path) is predicted NOT to fit ``budget_mib``.

    Returns (use_blocks, info) with info = {monolithic_mib, budget_mib, total_blocks, dry_pass_s, dry_pass (reusable)}."""
    model = model or DEFAULT_MODEL
    dp = dp or dry_pass(frames, cfg, every=every)
    fm = float(dp.frame_blocks[dp.frame_blocks > 0].mean()) if (dp.frame_blocks > 0).any() else 0.0
    # monolithic p14 path (P1.7 refit, per-pid peak): grid + pooled integrate temporaries (~ mean blocks per frame) + extraction (~ scene blocks)
    mono = model.predict_monolithic(dp.n_blocks, fm, mesh)
    return mono > budget_mib, {"monolithic_mib": mono, "budget_mib": budget_mib, "total_blocks": dp.n_blocks,
                               "dry_pass_s": dp.seconds, "dry_pass": dp}


def auto_budget_mib(reserve_mib=2000.0, cap_mib=10000.0, floor_mib=3000.0) -> float:
    """Default ``gpu_budget_mib`` from the currently free GPU memory (P1.7: the budget is a limit on the unified per-pid GPU peak, so only a
    reserve for other users' growth is subtracted; capped at 10000 MiB — the shared-GPU rule is 12 GB)."""
    from .bt_gpu import free_gpu_mib
    f = free_gpu_mib()
    if f is None:
        return 6000.0
    return float(max(floor_mib, min(cap_mib, f - reserve_mib)))


# ------------------------------------------------------------------------------------------------ refit evidence
# (tag, session, voxel_m, N blocks (p14 plan: every 2nd frame, x1.1), f_mean blocks/frame, measured per-pid GPU peak MiB of the whole fusion stage)
MONO_MEASUREMENTS = [
    ("w20", "wall_test", 0.02, 1076, 358.0, 570.0), ("w15", "wall_test", 0.015, 2228, 705.0, 666.0), ("w10", "wall_test", 0.01, 6540, 1902.0, 954.0),
    ("w07", "wall_test", 0.007, 17529, 4057.0, 1690.0), ("w05", "wall_test", 0.005, 44779, 7844.0, 3290.0),
    ("s20", "scale_test", 0.02, 10498, 2392.0, 1562.0), ("s15", "scale_test", 0.015, 22446, 4511.0, 2714.0),
    ("s12.5", "scale_test", 0.0125, 36408, 6777.0, 3482.0), ("s10", "scale_test", 0.01, 66195, 10966.0, 5562.0),
    ("t15", "test_object_pc", 0.015, 21725, 674.0, 1402.0), ("t10", "test_object_pc", 0.01, 58356, 1638.0, 2810.0),
    ("room10", "room_loop", 0.01, 571732, 8543.0, 17626.0)]


def fit_report(model: "MemModel | None" = None) -> list:
    """Prediction vs measured table of the monolithic model for the P1.7 evidence set (old = P1.5 model, new = current)."""
    model = model or DEFAULT_MODEL
    old = MemModel()
    rows = []
    for tag, sess, v, n, fm, y in MONO_MEASUREMENTS:
        new = model.predict_monolithic(n, fm)
        rows.append({"tag": tag, "session": sess, "voxel_m": v, "blocks": n, "frame_blocks_mean": fm, "measured_mib": y,
                     "predicted_mib": round(new, 1), "error_pct": round(100 * (new - y) / y, 1)})
    return rows
