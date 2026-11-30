"""P1.5 B — mesh quality: diagnostics, clean-up, decimation / LOD, optional re-colouring.  Entry points:

    analyze(mesh_ply, map_ply=None, ...)            -> dict   (+ JSON / figures when out_dir is given)
    cleanup(in_mesh, out_mesh, params)              -> dict   (verified; falls back to a byte copy of the input on failure)
    decimate(in_mesh, out_mesh, target_triangles=…) -> dict
    postprocess(run_dir, params, log, progress)     -> dict   (mesh_clean.ply, mesh_lod1.ply, mesh_lod2.ply, mesh_quality.json)

CLI: ``python -m insight_mapping.p15.meshq {analyze,cleanup,decimate,postprocess} ...``.
Algorithms live in ``meshq_topo`` (topology), ``meshq_diag`` (diagnostics), ``meshq_clean`` (clean-up + verification),
``meshq_dec`` (decimation), ``meshq_photo`` (texture checks, re-colouring), ``meshq_fig`` (figures).
The original mesh.ply / map.ply are only ever READ.
"""
from __future__ import annotations

import json
import shutil
import time
from pathlib import Path

import numpy as np

from . import meshq_clean as K
from . import meshq_dec as M
from . import meshq_diag as D
from . import meshq_topo as T

SCHEMA_VERSION = 1

DEFAULT_PARAMS = {
    # clean-up (see meshq_clean.CLEAN_DEFAULTS / meshq_diag.DEFAULTS for the individual thresholds)
    "cleanup": {},
    # LODs: configured targets, capped at max_ratio x previous level so that small meshes still get coarser LODs
    "lod_targets": [2_000_000, 500_000], "lod_max_ratio": 0.5, "lod_method": "auto", "lod_from_prev": True,
    "lod_limits": {"hausdorff_p99_voxel": [0.5, 1.5], "normal_p50_deg": [15.0, 20.0]},
    "decimate": {}, "evaluate_lods": True,
    # diagnostics
    "texture_check": True, "texture_frames": 24, "map_checks": True, "figures": True, "heat_ply": False,
    "recolor": False, "recolor_params": {"stride": 4, "iters": 2, "per_frame_shift": False, "max_frames": None},
    "cache_dir": None, "write_after_metrics": True,
}


def _clean_json(o):
    if isinstance(o, dict):
        return {str(k): _clean_json(v) for k, v in o.items() if not str(k).startswith("_")}
    if isinstance(o, (list, tuple)):
        return [_clean_json(v) for v in o]
    if isinstance(o, np.ndarray):
        return _clean_json(o.tolist())
    if isinstance(o, (np.floating,)):
        v = float(o); return v if np.isfinite(v) else None
    if isinstance(o, float):
        return o if np.isfinite(o) else None
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, Path):
        return str(o)
    return o


def _traj_xyz(trajectory):
    if trajectory is None or not Path(trajectory).exists():
        return None
    a = np.loadtxt(trajectory, delimiter=",", skiprows=1, ndmin=2)
    return a[:, 1:4]


# ------------------------------------------------------------------------------------------------ analyze
def analyze_arrays(V, F, C, params=None, trajectory=None, log=print, map_ply=None, cache_dir=None, with_self_intersection=True,
                   keep_internal=False):
    """Topology-level diagnostics of in-memory arrays (holes, floaters, spikes, breakage, coverage)."""
    p = dict(D.DEFAULTS); p.update(params or {})
    t0 = time.time()
    cam = _traj_xyz(trajectory)
    ei = T.edge_info(F, len(V))
    loops, _ = T.boundary_loops(V, F, ei)
    rep = {"vertices": int(len(V)), "triangles": int(len(F))}
    fn_ar = T.face_normals_area(V, F)
    rep["area_m2"] = float(fn_ar[1].sum())
    rep["bbox_m"] = [V.min(0).tolist(), V.max(0).tolist()]
    h = D.holes_report(V, F, ei, loops, p)
    info = h.pop("_info")
    rep["holes"] = h
    cov = D.coverage_map(V, cam)
    rep["coverage"] = {k: v for k, v in cov.items() if not k.startswith("_")}
    cs = D.component_stats(V, F, p)
    order = np.argsort(-cs["area"])
    fl = cs["floater"]
    rep["floaters"] = {"components": int(cs["n_with_faces"]), "floater_components": int(fl.sum()), "floater_triangles": int(cs["tris"][fl].sum()),
                       "floater_area_m2": float(cs["area"][fl].sum()), "floater_area_fraction": float(cs["area"][fl].sum() / max(cs["area"].sum(), 1e-12)),
                       "largest_components": [{"triangles": int(cs["tris"][c]), "area_m2": float(cs["area"][c]), "extent_m": float(cs["extent"][c])} for c in order[:8]],
                       "component_area_hist": {"bins_m2": [0, 0.005, 0.01, 0.02, 0.05, 0.1, 0.5, 1, 1e9],
                                               "counts": np.histogram(cs["area"], [0, 0.005, 0.01, 0.02, 0.05, 0.1, 0.5, 1, 1e9])[0].tolist()},
                       "isolated_vertices": int(len(V) - len(np.unique(F)))}
    sp, met = D.spike_vertices(V, F, ei, (cs["face_normal"], cs["face_area"]), p)
    rep["floaters"]["spike_vertices"] = int(sp.sum()); rep["floaters"]["spike_metrics"] = met
    rep["breakage"] = D.breakage_report(V, F, ei, loops, p, cam)
    if with_self_intersection:
        rep["self_intersection_sample"] = D.self_intersection_sample(V, F, p)
    rep["seconds_topology"] = time.time() - t0
    if keep_internal:
        rep["_loops"] = loops; rep["_loop_info"] = info; rep["_cov"] = cov; rep["_cs"] = cs; rep["_spikes"] = sp; rep["_ei"] = ei
    return rep


def analyze(mesh_ply, map_ply=None, trajectory=None, cache_dir=None, out_dir=None, params=None, log=print,
            texture=True, figures=True, progress=lambda f, msg="": None, tag=None) -> dict:
    """Full diagnostics of ``mesh_ply`` (+ optional ``map_ply``, ``trajectory`` csv, extracted-image ``cache_dir`` for the
    photometric checks).  Returns a JSON-serialisable dict; with ``out_dir`` also writes ``<tag>_analysis.json`` and figures."""
    t0 = time.time()
    mesh_ply = Path(mesh_ply)
    tag = tag or mesh_ply.parent.name
    out = Path(out_dir) if out_dir else None
    if out:
        out.mkdir(parents=True, exist_ok=True)
    V, F, C = T.load_mesh(mesh_ply)
    log(f"analyze: {mesh_ply} {len(V)} V {len(F)} F")
    progress(0.05, "loaded")
    rep = analyze_arrays(V, F, C, params, trajectory, log, keep_internal=True)
    rep["input"] = {"mesh": str(mesh_ply), "map": str(map_ply) if map_ply else None, "trajectory": str(trajectory) if trajectory else None}
    progress(0.4, "topology done")
    figs = []
    if map_ply and Path(map_ply).exists():
        mf = D.map_floaters(map_ply, params)
        rep["map_floaters"] = {k: v for k, v in mf.items() if not k.startswith("_")}
        if cache_dir and trajectory:
            try:
                from ..extract import Extracted
                ex = Extracted(Path(cache_dir).parent if Path(cache_dir).name == "extracted" else cache_dir)
                fs = D.map_freespace_violations(mf["_points"], ex, trajectory)
                rep["map_freespace"] = {k: v for k, v in fs.items() if not k.startswith("_")}
                rep["_map_pts"] = mf["_points"]; rep["_map_mask"] = mf["_radius_mask"]
            except Exception as e:
                rep["map_freespace"] = {"skipped": f"{type(e).__name__}: {e}"}
        else:
            rep["map_freespace"] = {"skipped": "needs cache_dir and trajectory"}
    progress(0.55, "map checks done")
    if texture and cache_dir and trajectory:
        try:
            from . import meshq_photo as P
            ph = P.Photo(V, F, C, cache_dir, trajectory, log=log)
            tr = P.texture_report(ph, n_frames=int((params or {}).get("texture_frames", 24)), log=log)
            if out:
                figs += P.save_texture_figs(tr, out, tag)
            rep["texture"] = {k: v for k, v in tr.items() if not k.startswith("_") and k != "rows"}
            rep["texture"]["per_frame"] = tr["rows"]
            rep["_vertex_std"] = tr.get("_vertex_std")
            del ph
        except Exception as e:  # pragma: no cover
            rep["texture"] = {"skipped": f"{type(e).__name__}: {e}"}
    else:
        rep["texture"] = {"skipped": "needs cache_dir and trajectory"} if texture else {"skipped": "disabled"}
    progress(0.8, "texture done")
    if out and figures:
        figs += make_figures(V, F, C, rep, out, tag, _traj_xyz(trajectory))
    rep["figures"] = [str(f) for f in figs]
    rep["seconds"] = time.time() - t0
    rep["schema"] = SCHEMA_VERSION
    internal = {k: v for k, v in rep.items() if k.startswith("_")}
    res = _clean_json(rep)
    if out:
        (out / f"{tag}_analysis.json").write_text(json.dumps(res, indent=1))
    res["_internal"] = internal
    progress(1.0, "done")
    return res


def make_figures(V, F, C, rep, out, tag, traj):
    from . import meshq_fig as G
    import cv2
    files = []
    loops, info, cs = rep["_loops"], rep["_loop_info"], rep["_cs"]
    flv = np.nonzero(cs["floater"][cs["vertex_label"]])[0]
    spv = np.nonzero(rep["_spikes"])[0]
    p = out / f"{tag}_holes_floaters_top.png"
    G.top_overview(V, C, loops, info, flv[::max(1, len(flv) // 3000)], 1000, p, traj, spv)
    files.append(p)
    cov = rep["_cov"]
    occ = cov["_occ"].astype(np.float32); foot = cov["_foot"]
    im = np.zeros(occ.shape + (3,), np.uint8); im[...] = (30, 30, 30)
    im[foot & (occ == 0)] = (0, 0, 255); im[occ > 0] = (90, 200, 90)
    im = cv2.flip(im, 0)
    G.label(im, f"coverage {100 * rep['coverage']['coverage_fraction']:.1f}%: green=mesh, red=footprint cell without mesh ({rep['coverage']['cell_m'] * 100:.0f} cm)")
    p = out / f"{tag}_coverage.png"; cv2.imwrite(str(p), im); files.append(p)
    vs = rep.get("_vertex_std")
    if vs is not None and np.isfinite(vs).any():
        g, m = G.vertex_attr_to_top(V, vs, 0.05)
        p = out / f"{tag}_colour_std_top.png"; G.heat_png(g, m, p, 0, 60, title="per-vertex colour std (grey levels)"); files.append(p)
    # perimeter histogram (cv2 bar chart)
    h = rep["holes"]
    cnts = h["perimeter_hist"]; bins = h["perimeter_hist_bins_m"]
    W, H = 640, 300; img = np.full((H, W, 3), 255, np.uint8)
    mx = max(max(cnts), 1)
    for i, c in enumerate(cnts):
        x0 = 40 + i * 60; hh = int(200 * np.log1p(c) / np.log1p(mx))
        cv2.rectangle(img, (x0, 250 - hh), (x0 + 50, 250), (200, 120, 40), -1)
        cv2.putText(img, str(c), (x0, 245 - hh), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
        lab = f"{bins[i]:g}-{bins[i + 1]:g}" if bins[i + 1] < 1e8 else f">{bins[i]:g}"
        cv2.putText(img, lab, (x0, 270), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(img, "hole perimeter histogram [m] (log height)", (40, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
    p = out / f"{tag}_hole_hist.png"; cv2.imwrite(str(p), img); files.append(p)
    return files


# ------------------------------------------------------------------------------------------------ cleanup
def cleanup(in_mesh, out_mesh, params=None, log=print, trajectory=None) -> dict:
    """Clean ``in_mesh`` into ``out_mesh`` (see meshq_clean).  If verification fails, ``out_mesh`` is a byte-for-byte copy of the
    input and ``result['fallback']`` is True.  Returns {info, verification, fallback, ...}."""
    t0 = time.time()
    V, F, C = T.load_mesh(in_mesh)
    V1, F1, C1, info, fm, fid = K.cleanup_arrays(V, F, C, params, log)
    res = {"cleanup": info, "fallback": False, "input": str(in_mesh), "output": str(out_mesh)}
    ok = True
    p = dict(K.CLEAN_DEFAULTS); p.update(params or {})
    if p["verify"]:
        ver = K.verify(V, F, V1, F1, fm, fid, params, voxel=info["voxel_est_m"], log=log)
        res["verification"] = ver; ok = ver["ok"]
    if ok:
        T.save_mesh(out_mesh, V1, F1, C1)
    else:
        log("cleanup: verification FAILED -> keeping the unmodified mesh as 'clean'")
        shutil.copyfile(in_mesh, out_mesh)
        res["fallback"] = True
        res["fallback_reason"] = [k for k, c in res["verification"]["checks"].items() if not c["ok"]]
    res["seconds"] = time.time() - t0
    return _clean_json(res)


# ------------------------------------------------------------------------------------------------ decimate
def decimate(in_mesh, out_mesh, target_triangles=None, ratio=None, method="auto", params=None, evaluate=True, log=print) -> dict:
    V, F, C = T.load_mesh(in_mesh)
    if target_triangles is None:
        target_triangles = int(len(F) * (ratio if ratio is not None else 0.25))
    V1, F1, C1, info = M.decimate_arrays(V, F, C, int(target_triangles), method, params, log)
    T.save_mesh(out_mesh, V1, F1, C1)
    res = {"input": str(in_mesh), "output": str(out_mesh), "decimation": info}
    if evaluate:
        res["evaluation"] = M.evaluate_decimation(V, F, C, V1, F1, C1)
    return _clean_json(res)


# ------------------------------------------------------------------------------------------------ postprocess
def postprocess(run_dir, params=None, log=print, progress=lambda f, msg="": None) -> dict:
    """Post-process ``run_dir/mesh.ply`` (never modified).  Writes mesh_clean.ply, mesh_lod1.ply, mesh_lod2.ply (+ optional
    mesh_clean_recolor.ply, figures/meshq_*.png) and mesh_quality.json.  ``params``: see DEFAULT_PARAMS; safe defaults."""
    t_all = time.time()
    run = Path(run_dir)
    p = json.loads(json.dumps(DEFAULT_PARAMS)); p.update(params or {})
    mesh_p = run / "mesh.ply"
    if not mesh_p.exists():
        raise FileNotFoundError(mesh_p)
    traj = run / "trajectory.csv"; traj = traj if traj.exists() else None
    mapp = run / "map.ply"; mapp = mapp if mapp.exists() else None
    cache = p.get("cache_dir")
    figdir = run / "figures"
    decisions = []
    out = {"schema": SCHEMA_VERSION, "run_dir": str(run), "params": _clean_json(p), "versions": {"meshq": SCHEMA_VERSION}}
    log(f"meshq.postprocess: {mesh_p}")
    V0, F0, C0 = T.load_mesh(mesh_p)
    out["input"] = {"mesh": str(mesh_p), "bytes": mesh_p.stat().st_size, "vertices": int(len(V0)), "triangles": int(len(F0))}
    progress(0.03, "mesh loaded")
    # ---- before
    before = analyze_arrays(V0, F0, C0, None, traj, log, with_self_intersection=False)
    out["before"] = _clean_json(before)
    progress(0.2, "diagnostics (before)")
    # ---- clean
    cl = dict(p["cleanup"])
    V1, F1, C1, cinfo, fm, fid = K.cleanup_arrays(V0, F0, C0, cl, log)
    ver = K.verify(V0, F0, V1, F1, fm, fid, cl, voxel=cinfo["voxel_est_m"], log=log) if cl.get("verify", True) else None
    clean_ok = ver is None or ver["ok"]
    out["cleanup"] = {"info": _clean_json(cinfo), "verification": _clean_json(ver), "applied": bool(clean_ok)}
    clean_p = run / "mesh_clean.ply"
    if clean_ok:
        T.save_mesh(clean_p, V1, F1, C1)
        Vc, Fc, Cc = V1, F1, C1
        decisions.append(f"mesh_clean.ply = cleaned mesh ({len(F0)} -> {len(F1)} triangles; verification passed)")
    else:
        failed = [k for k, c in ver["checks"].items() if not c["ok"]]
        shutil.copyfile(mesh_p, clean_p)
        Vc, Fc, Cc = V0, F0, C0
        out["cleanup"]["fallback_reason"] = failed
        decisions.append(f"mesh_clean.ply = UNMODIFIED copy of mesh.ply: verification failed ({', '.join(failed)})")
    progress(0.4, "cleanup done")
    if p["write_after_metrics"]:
        out["after"] = _clean_json(analyze_arrays(Vc, Fc, Cc, None, traj, log, with_self_intersection=False))
    progress(0.5, "diagnostics (after)")
    # ---- LODs
    lods = {}
    targets = M.lod_targets(len(Fc), p["lod_targets"], p["lod_max_ratio"])
    src = (Vc, Fc, Cc)
    limits = p["lod_limits"]
    for li, tgt in enumerate(targets, 1):
        name = f"mesh_lod{li}.ply"
        if tgt >= len(src[1]) * 0.95:
            decisions.append(f"{name}: skipped (target {tgt} not meaningfully below {len(src[1])} triangles)")
            continue
        V2, F2, C2, dinfo = M.decimate_arrays(*(src if p["lod_from_prev"] else (Vc, Fc, Cc)), tgt, p["lod_method"], p["decimate"], log)
        T.save_mesh(run / name, V2, F2, C2)
        entry = {"file": name, "triangles": int(len(F2)), "vertices": int(len(V2)), "target": int(tgt), "decimation": _clean_json(dinfo),
                 "bytes": (run / name).stat().st_size}
        if p["evaluate_lods"]:
            ev = M.evaluate_decimation(Vc, Fc, Cc, V2, F2, C2)
            entry["evaluation_vs_clean"] = _clean_json(ev)
            lim_h = limits["hausdorff_p99_voxel"][min(li - 1, len(limits["hausdorff_p99_voxel"]) - 1)]
            lim_n = limits["normal_p50_deg"][min(li - 1, len(limits["normal_p50_deg"]) - 1)]
            entry["within_limits"] = bool(ev["hausdorff_p99_over_voxel"] <= lim_h and ev["normal_dev_deg"]["p50"] <= lim_n)
            entry["limits"] = {"hausdorff_p99_voxel": lim_h, "normal_p50_deg": lim_n}
            if not entry["within_limits"]:
                decisions.append(f"{name}: exceeds its limits (hausdorff p99 {ev['hausdorff_p99_over_voxel']:.2f} voxel, normal p50 {ev['normal_dev_deg']['p50']:.1f} deg) - flagged, written anyway")
        lods[f"lod{li}"] = entry
        if p["lod_from_prev"]:
            src = (V2, F2, C2)
        progress(0.5 + 0.2 * li / max(len(targets), 1), f"lod{li} done")
    out["lods"] = lods
    # ---- texture / recolour
    if p["texture_check"] and cache and traj is not None:
        try:
            from . import meshq_photo as P
            ph = P.Photo(Vc, Fc, Cc, cache, traj, log=log)
            tr = P.texture_report(ph, n_frames=int(p["texture_frames"]), log=log)
            figdir.mkdir(exist_ok=True)
            P.save_texture_figs(tr, figdir, "meshq_texture")
            out["texture"] = _clean_json({k: v for k, v in tr.items() if k not in ("rows",)})
            vstd = tr.get("_vertex_std")
            if p["recolor"]:
                rp = dict(p["recolor_params"])
                col, rinfo = P.recolor(ph, log=log, progress=lambda f, m="": progress(0.75 + 0.15 * f, m), **rp)
                T.save_mesh(run / "mesh_clean_recolor.ply", Vc, Fc, col)
                used = set(rinfo.get("_use", []))
                hold = np.array([i for i in range(2, len(ph.frames) - 2) if i not in used])
                pick = hold[np.linspace(0, len(hold) - 1, min(int(p["texture_frames"]), len(hold))).astype(int)] if len(hold) else None
                trb = P.texture_report(ph, n_frames=int(p["texture_frames"]), log=log, with_vertex_std=False, example_frames=0, pick=pick)
                ph.C = col
                tr2 = P.texture_report(ph, n_frames=int(p["texture_frames"]), log=log, with_vertex_std=False, example_frames=0, pick=pick)
                strip = lambda t: _clean_json({k: v for k, v in t.items() if k not in ("rows", "_examples")})
                out["recolor"] = {"info": _clean_json(rinfo), "heldout_frames": int(len(pick)) if pick is not None else 0,
                                  "texture_before_heldout": strip(trb), "texture_after_heldout": strip(tr2), "file": "mesh_clean_recolor.ply",
                                  "note": "evaluated on RGB frames NOT used for the re-colouring"}
                decisions.append("mesh_clean_recolor.ply written (optional; compare texture_after vs texture)")
            if p["heat_ply"] and vstd is not None:
                from . import meshq_fig as G
                out["heat_ply"] = G.write_heat_ply(run / "mesh_quality_colour_std.ply", Vc, Fc, vstd)
        except Exception as e:  # pragma: no cover
            out["texture"] = {"skipped": f"{type(e).__name__}: {e}"}
            log(f"texture check failed: {e}")
    else:
        out["texture"] = {"skipped": "disabled or no cache_dir/trajectory"}
    progress(0.92, "texture done")
    # ---- figures
    if p["figures"]:
        try:
            figdir.mkdir(exist_ok=True)
            rep = analyze_arrays(V0, F0, C0, None, traj, log, with_self_intersection=False, keep_internal=True)
            out["figures"] = [str(f.relative_to(run)) for f in make_figures(V0, F0, C0, rep, figdir, "meshq", _traj_xyz(traj))]
        except Exception as e:  # pragma: no cover
            log(f"figures failed: {e}")
    out["decisions"] = decisions
    out["files"] = {n: {"bytes": (run / n).stat().st_size} for n in ["mesh_clean.ply", "mesh_lod1.ply", "mesh_lod2.ply", "mesh_clean_recolor.ply"] if (run / n).exists()}
    out["seconds"] = time.time() - t_all
    (run / "mesh_quality.json").write_text(json.dumps(_clean_json(out), indent=1))
    summary = {"ok": True, "clean_applied": bool(clean_ok), "triangles": {"original": int(len(F0)), "clean": int(len(Fc)), **{k: v["triangles"] for k, v in lods.items()}},
               "files": out["files"], "decisions": decisions, "seconds": out["seconds"], "quality_json": str(run / "mesh_quality.json"),
               "holes_before": before["holes"]["loops"], "floater_components_before": before["floaters"]["floater_components"]}
    progress(1.0, "mesh post-processing done")
    return summary


# ------------------------------------------------------------------------------------------------ CLI
def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(prog="python -m insight_mapping.p15.meshq")
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("analyze"); a.add_argument("mesh"); a.add_argument("--map"); a.add_argument("--traj"); a.add_argument("--cache")
    a.add_argument("--out"); a.add_argument("--no-texture", action="store_true"); a.add_argument("--params", help="json string/file")
    c = sub.add_parser("cleanup"); c.add_argument("mesh"); c.add_argument("out"); c.add_argument("--params")
    d = sub.add_parser("decimate"); d.add_argument("mesh"); d.add_argument("out"); d.add_argument("--target", type=int); d.add_argument("--ratio", type=float)
    d.add_argument("--method", default="auto", choices=["auto", "quadric", "cluster", "tiled"]); d.add_argument("--params"); d.add_argument("--no-eval", action="store_true")
    r = sub.add_parser("postprocess"); r.add_argument("run_dir"); r.add_argument("--params"); r.add_argument("--cache")
    r.add_argument("--recolor", action="store_true")
    ns = ap.parse_args(argv)

    def pj(s):
        if not s:
            return {}
        return json.loads(Path(s).read_text() if Path(s).exists() else s)
    if ns.cmd == "analyze":
        res = analyze(ns.mesh, ns.map, ns.traj, ns.cache, ns.out, pj(ns.params), texture=not ns.no_texture)
        res.pop("_internal", None)
        print(json.dumps({k: res[k] for k in ("holes", "floaters", "breakage", "texture") if k in res}, indent=1)[:6000])
    elif ns.cmd == "cleanup":
        print(json.dumps(cleanup(ns.mesh, ns.out, pj(ns.params)), indent=1)[:6000])
    elif ns.cmd == "decimate":
        print(json.dumps(decimate(ns.mesh, ns.out, ns.target, ns.ratio, ns.method, pj(ns.params), not ns.no_eval), indent=1)[:6000])
    else:
        pr = pj(ns.params)
        if ns.cache:
            pr["cache_dir"] = ns.cache
        if ns.recolor:
            pr["recolor"] = True
        print(json.dumps(postprocess(ns.run_dir, pr), indent=1))


if __name__ == "__main__":
    main()
