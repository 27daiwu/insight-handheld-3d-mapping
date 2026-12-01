"""P1.4 C-6: re-evaluate every study map with the final geomq metrics, build the parameter table (markdown), the
before/after renders (software rasteriser, p13.viz) and summary.json.

usage: PYTHONPATH=. .venv/bin/python scripts/p14_depth_report.py
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import open3d as o3d

from insight_mapping.extract import Extracted
from insight_mapping.p13 import viz
from insight_mapping.p14 import depthq as dq, geomq

W14 = Path("work/p14")
DS = W14 / "wall_test/depth_study"
COLS = ["points", "thick_mad_mm", "thick_p90_mm", "thick_fwhm_mm", "bimodal_frac", "plane0_mad_mm", "plane0_p90_mm",
        "plane0_waviness_mm", "plane0_area_m2", "retention", "split_med_mm", "split_p90_mm", "curv_p50", "curv_p99",
        "corner_rms_mm", "fuse_s", "gpu_mib"]


def load_runs(d: Path):
    rows = []
    if (d / "runs.jsonl").exists():
        for l in (d / "runs.jsonl").read_text().splitlines():
            if l.strip():
                rows.append(json.loads(l))
    return rows


def reeval(rows, session, d: Path):
    ex = Extracted(W14 / session); tr = W14 / session / "runs/p13_vio_jumpfix/trajectory.csv"
    for r in rows:
        if r["status"] != "ok":
            continue
        f = d / r["name"] / "map.ply"
        if not f.exists():
            continue
        m = geomq.evaluate_map(f, (ex, tr), depth_max=r["cfg"]["filt"]["depth_max"])
        h = r["headline"]
        r["headline"] = {**{k: h.get(k) for k in ("split_med_mm", "split_p90_mm", "pix_ret", "fuse_s", "gpu_mib")}, **m["headline"]}
        r["metrics"] = m
    return rows


def fmt(v):
    if v is None:
        return "–"
    if isinstance(v, float):
        return f"{v:.3f}" if abs(v) < 1 else f"{v:.1f}"
    return str(v)


def describe(cfg):
    f = cfg["filt"]
    s = [f"v{int(cfg['voxel']*1000)}mm"]
    s.append(f"τ={cfg['trunc_max']}" if cfg["trunc_mode"] == "fixed" else f"τ=clip({cfg['trunc_k']}·{cfg['trunc_b']}z²,{cfg['trunc_min']},{cfg['trunc_max']})")
    s.append(f"w={cfg['weight_mode']}")
    if cfg.get("border_falloff_px"):
        s.append(f"border{cfg['border_falloff_px']}")
    if cfg.get("radial_sigma"):
        s.append(f"radial{cfg['radial_sigma']}")
    if cfg.get("angle_weight"):
        s.append("angle")
    if cfg.get("max_weight"):
        s.append(f"cap{cfg['max_weight']}")
    s.append(f"minW{cfg['min_weight']}")
    s.append(f"z∈[{f['depth_min']},{f['depth_max']}]")
    s.append(f"fly={f['flying']}")
    if f.get("spatial", "none") != "none":
        s.append(f["spatial"])
    if f.get("border_px"):
        s.append(f"crop{f['border_px']}")
    if f.get("temporal"):
        s.append(f"temporal{f['temporal']}/{f.get('temporal_min')}{'avg' if f.get('temporal_avg') else ''}")
    if f.get("grazing_deg"):
        s.append(f"graze{f['grazing_deg']}")
    return " ".join(s)


def table(rows, title, refs=None):
    hdr = ["run", "stage", "config"] + COLS
    out = [f"### {title}", "", "| " + " | ".join(hdr) + " |", "|" + "---|" * len(hdr)]
    for name, h in (refs or {}).items():
        out.append("| " + " | ".join([f"**{name}**", "ref", "frozen P1.3 output"] + [fmt(h.get(c)) for c in COLS]) + " |")
    for r in rows:
        if r["status"] != "ok":
            out.append(f"| {r['name']} | {r.get('stage')} | {describe(r['cfg'])} | FAILED: {r.get('error','')[:120]} |")
            continue
        h = r["headline"]
        out.append("| " + " | ".join([r["name"], str(r.get("stage")), describe(r["cfg"])] + [fmt(h.get(c)) for c in COLS]) + " |")
    return "\n".join(out) + "\n"


# ------------------------------------------------------------------------------------------------ renders
def wall_frame(P):
    n, d, _ = dq.robust_plane(P, 0.08)
    if n @ np.array([0, 0, 1.0]) > 0.9:
        pass
    e1 = np.cross(n, [0, 0, 1]); e1 /= np.linalg.norm(e1)
    return n, d, e1


def render_front(P, C, n, d, e1, size=(900, 900), extent=None):
    """Orthographic view looking along the wall normal (colour)."""
    up = np.cross(e1, n)
    if up[2] < 0:
        up = -up
    Q = np.stack([P @ e1, P @ up, P @ n], 1)
    img, proj = viz.render_ortho(Q, (np.clip(C, 0, 1) * 255).astype(np.uint8)[:, ::-1], axes=(0, 1), size=size, extent=extent, zaxis=2)
    return img


def render_dev(P, n, d, e1, size=(900, 900), extent=None, rng_mm=60):
    """Same view, coloured by signed distance to the robust wall plane (+-rng_mm, jet)."""
    up = np.cross(e1, n)
    if up[2] < 0:
        up = -up
    r = (P @ n + d) * 1000
    c = cv2.applyColorMap(np.clip(r / rng_mm * 127 + 128, 0, 255).astype(np.uint8)[:, None], cv2.COLORMAP_JET)[:, 0]
    Q = np.stack([P @ e1, P @ up, P @ n], 1)
    img, _ = viz.render_ortho(Q, c, axes=(0, 1), size=size, extent=extent, zaxis=2)
    return img


def render_xsec(P, n, d, e1, size=(900, 360), band_up=(0.1, 0.3), rng=0.15):
    """Top-down slab (heights band_up around the wall centre) — horizontal position vs distance to plane (x4 exaggerated)."""
    up = np.cross(e1, n); up = up if up[2] > 0 else -up
    h = P @ up; h0 = np.median(h)
    m = np.abs(h - h0 - 0.0) < 0.10
    x = P[m] @ e1; y = (P[m] @ n + d)
    img = np.full((size[1], size[0], 3), 24, np.uint8)
    if not m.any():
        return img
    xs = (x - x.min()) / max(np.ptp(x), 1e-6) * (size[0] - 20) + 10
    ys = size[1] / 2 - y / rng * (size[1] / 2 - 10)
    ok = (ys >= 0) & (ys < size[1])
    img[ys[ok].astype(int), xs[ok].astype(int)] = (255, 255, 255)
    cv2.line(img, (0, size[1] // 2), (size[0], size[1] // 2), (0, 160, 255), 1)
    return img


def screenshots(maps: dict, out: Path, tag: str, ref: str | None = None):
    """maps: {label: path}.  The wall frame is fitted on maps[ref] (default: last) and shared by all."""
    clouds = {}
    for k, f in maps.items():
        g = o3d.io.read_point_cloud(str(f))
        if len(g.points) == 0:
            m = o3d.io.read_triangle_mesh(str(f)); g = o3d.geometry.PointCloud(m.vertices); g.colors = m.vertex_colors
        clouds[k] = (np.asarray(g.points), np.asarray(g.colors) if g.has_colors() else np.full((len(g.points), 3), 0.7))
    P0 = clouds[ref or list(clouds)[-1]][0]
    n, d, e1 = wall_frame(P0)
    up = np.cross(e1, n); up = up if up[2] > 0 else -up
    ext = (np.array([np.percentile(P0 @ e1, 1) - 0.1, np.percentile(P0 @ up, 1) - 0.1]),
           np.array([np.percentile(P0 @ e1, 99) + 0.1, np.percentile(P0 @ up, 99) + 0.1]))
    rows = []
    for k, (P, C) in clouds.items():
        a = viz.label(render_front(P, C, n, d, e1, (600, 700), ext), f"{k}: colour")
        b = viz.label(render_dev(P, n, d, e1, (600, 700), ext), "dist to wall plane +-6 cm")
        c = render_xsec(P, n, d, e1, (600, 700))
        c = viz.label(c, "slab 20 cm: x vs dist (+-15 cm)")
        rows.append(np.hstack([a, b, c]))
    cv2.imwrite(str(out / f"compare_{tag}.png"), np.vstack(rows))
    # cross-section plot (matplotlib) for all maps in one figure
    fig, ax = plt.subplots(len(clouds), 1, figsize=(10, 2.4 * len(clouds)), sharex=True)
    ax = np.atleast_1d(ax)
    for i, (k, (P, C)) in enumerate(clouds.items()):
        h = P @ up; m = np.abs(h - np.median(P0 @ up)) < 0.10
        ax[i].scatter(P[m] @ e1, (P[m] @ n + d) * 1000, s=0.3); ax[i].set_ylim(-150, 150); ax[i].set_ylabel("mm"); ax[i].set_title(k, fontsize=9)
        ax[i].grid(alpha=.3)
    ax[-1].set_xlabel("horizontal position along wall [m]  (20 cm high slab at wall centre)")
    fig.tight_layout(); fig.savefig(out / f"xsec_{tag}.png", dpi=90); plt.close(fig)


FAILED_NOTES = [
    {"experiment": "per-pixel depth undistortion (deg-4 polynomial in u,v; multiplicative or disparity-offset)",
     "result": "wall_test holdout (2nd half frames) per-frame plane MAD 38.6 -> 25.5 mm, BUT room_loop planar frames 11.3 -> 23.6..27.8 mm",
     "verdict": "rejected: the wall_test bowl is a textureless-stereo artefact of that scene, not a sensor-fixed distortion"},
    {"experiment": "sigma(z)-based per-pixel weights (w = (sigma(1m)/sigma(z))^2, hf model 0.5 mm + 1.2 mm z^2)",
     "result": "wall_test worse on every metric (local MAD 5.0 -> 6.2 mm, plane0 MAD 47 -> 59 mm, split p90 19.9 -> 23.3 mm)",
     "verdict": "rejected: on this sensor the near-range (0.45-0.6 m) low-frequency error is LARGER (temporal pair MAD 100 mm at 0.47 m), so up-weighting near depth hurts"},
    {"experiment": "spatial pre-filters (median3/5, bilateral in disparity d7/d15, joint bilateral guided by IR)",
     "result": "all within +-0.2 mm local MAD and +-0.5 mm split-half of the unfiltered reference; median/bilateral slightly worse",
     "verdict": "no benefit: pixel noise is ~1.3 mm, error is dominated by low-frequency (cm-scale) bias which 3-15 px kernels cannot touch; TSDF averaging already removes pixel noise"},
    {"experiment": "temporal consistency filter (neighbour frames warped by VIO, keep if confirmed)",
     "result": "temporal1: split p90 14.1 -> 9.7 mm but pixel retention 54 %, local MAD 2.3 -> 3.2 mm; temporal2: worse; temporal2_avg: split p90 12.2, retention 70 %, 3.5x slower",
     "verdict": "not recommended as default (drops half of the pixels; ghost reduction is better obtained by radial weighting at no pixel loss)"},
    {"experiment": "hard image-border crops 24/64/96 px", "result": "plane flatness improves but coverage retention falls to 0.85/0.78/0.65",
     "verdict": "replaced by soft weighting (border ramp + radial Gaussian) which keeps coverage"},
    {"experiment": "5 mm voxels", "result": "4-10x points but noisier surface (curv p50 0.07-0.12 vs 0.02), plane MAD 40-56 mm, GPU 3-6.6 GB",
     "verdict": "not worth it: depth error (cm) >> 5 mm; 10 mm is the sweet spot, 20 mm quantises the surface (local MAD ~10 mm)"},
    {"experiment": "small fixed truncation (3 cm)", "result": "20 mm voxels: bimodal 32 %, retention 0.80; truncation below the ~3-4 cm per-frame bias splits the surface",
     "verdict": "use adaptive tau = clip(3 * 0.04 z^2, 3 cm, 15 cm)"},
]


def main():
    out = DS
    refs_all = json.loads((DS / "p13_reference_metrics.json").read_text())
    wall = reeval(load_runs(DS / "runs"), "wall_test", DS / "runs")
    (DS / "runs_reeval.json").write_text(json.dumps(wall, indent=1, default=float))
    md = ["# P1.4-C depth quality study — parameter table (wall_test)", "",
          "Metrics: geomq.evaluate_map (final version, all maps re-evaluated).  thick_* = median over planar 20 cm patches "
          "(1 mm bins); plane0_* = dominant wall plane (1 cm grid, +-15 cm band); waviness = std of 20 cm patch offsets; "
          "retention = coverage of raw-valid depth (8x8 px cells, 40 frames); split = even/odd-frame sub-map distance; "
          "curv = surface variation at 3 cm.  All runs: P1.3 vio_jumpfix trajectory, no depth ICP, no colour.", ""]
    refs = {f"P1.3 {k.split('/')[1]}": v["headline"] for k, v in refs_all.items() if k.startswith("wall_test/")}
    refs["P1.3 map.ply"]["split_med_mm"] = 9.5; refs["P1.3 map.ply"]["split_p90_mm"] = 15.7
    for st, title in (("s1", "Stage 1 — voxel x fixed truncation (P1.3 flying-pixel rule, const weights, minW 3)"),
                      ("s2", "Stage 2 — truncation adaptivity / weights / min_weight / depth cap (base v10 tau 0.15)"),
                      ("s3", "Stage 3 — depth pre-filters and image-position weighting (base: v10, adaptive tau, border80, minW5)")):
        md.append(table([r for r in wall if r.get("stage") == st], title, refs if st == "s1" else None))
    xv = {}
    for s in ("scale_test", "room_loop"):
        d = DS / "runs" / s
        rows = reeval(load_runs(d), s, d) if (d / "runs.jsonl").exists() else []
        xv[s] = rows
        r2 = {f"P1.3 {k.split('/')[1]}": v["headline"] for k, v in refs_all.items() if k.startswith(s + "/")}
        md.append(table(rows, f"Cross-validation — {s}" + (" (every 2nd depth frame)" if s == "room_loop" else ""), r2))
    (DS / "xval_reeval.json").write_text(json.dumps(xv, indent=1, default=float))
    md.append("### Failed / rejected experiments\n")
    for f in FAILED_NOTES:
        md.append(f"* **{f['experiment']}** — {f['result']}. _{f['verdict']}_")
    (DS / "params_table.md").write_text("\n".join(md) + "\n")
    D = W14 / "wall_test"
    screenshots({"P1.3 map.ply (accumulated points)": D / "runs/p13_vio_jumpfix/map.ply",
                 "P1.3 mesh.ply (TSDF 2 cm)": D / "runs/p13_vio_jumpfix/mesh.ply",
                 "P1.4 recommended mesh.ply": DS / "final_wall_test/mesh.ply",
                 "P1.4 recommended map.ply": DS / "final_wall_test/map.ply"}, DS, "wall_test")
    return wall, xv


if __name__ == "__main__":
    main()
