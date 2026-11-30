"""P1.6 B3 — texture sharpness / effective colour resolution of vertex colours vs RGB keyframes (CPU).

Per sampled RGB frame the mesh (vertex colours, barycentric interpolation) is ray-cast into the RGB camera at the trajectory pose of the RGB stamp
and compared with the image.  Everything is SELF-CONSISTENCY (no ground truth).

``mtf_ratio``  Welch spectrum ratio  R(f) = sqrt(P_render(f) / P_image(f))  over 64x64 grey patches fully covered by the render (radial mean over
               spatial frequency f in cycles/px of the evaluation image).  MTF-like: f50 = first f with R <= 0.5.  Converted to object space with the
               median range of the patch set: wavelength_mm = 1000 * z / (f_px * F), F = focal length in px of the evaluation image (a patch pair
               is only meaningful when the images are co-registered: shift/exposure errors lower R, so R is a LOWER bound of the true colour MTF).
``footprint``  size of one image pixel on the surface at range z: z / F  (mm);  the vertex colours have a spacing s_v (1 cm voxel -> 8-10 mm).
``sharpness``  Laplacian variance of the full-resolution RGB image (frame-level), its relation to camera angular/linear speed (motion blur),
               fraction of frames below half of the median.
``exposure``   per-frame mean grey (covered region), frame-to-frame change, gain image/render (median ratio over covered pixels).

CLI: python -m insight_mapping.p16.texq <mesh.ply> --cache <work dir> --traj <trajectory.csv> --out <dir> [--frames 30] [--scale 0.5]
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2
import numpy as np

from . import common as Cm


def render_colour(sc: Cm.Scene, C, K, T_wc, W, H):
    """-> dict(z, hit, tri, col (H,W,3) float32 0..255 RGB order (vertex colours interpolated))."""
    r = sc.cast(K, T_wc, W, H)
    h = r["hit"]
    tri = sc.F[r["tri"][h]]
    b1, b2 = r["b1"][h], r["b2"][h]; b0 = 1 - b1 - b2
    col = np.zeros((H, W, 3), np.float32)
    col[h] = (b0[:, None] * C[tri[:, 0]] + b1[:, None] * C[tri[:, 1]] + b2[:, None] * C[tri[:, 2]]) * 255.0
    r["col"] = col
    return r


def radial_spectrum(patches, nbins=16):
    """patches (n,p,p) float32 -> mean power per radial frequency bin (cycles/px 0..0.5)."""
    n, p, _ = patches.shape
    win = np.outer(np.hanning(p), np.hanning(p)).astype(np.float32)
    x = patches - patches.mean((1, 2), keepdims=True)
    F2 = np.abs(np.fft.fftshift(np.fft.fft2(x * win), axes=(1, 2))) ** 2
    P = F2.mean(0)
    fx = np.fft.fftshift(np.fft.fftfreq(p))
    fr = np.hypot(*np.meshgrid(fx, fx))
    edges = np.linspace(0, 0.5, nbins + 1)
    out = np.array([P[(fr >= edges[i]) & (fr < edges[i + 1])].mean() for i in range(nbins)])
    return 0.5 * (edges[1:] + edges[:-1]), out


def covered_patches(hit_er, g_r, g_i, p=64, stride=48, max_n=40, textured=2.0):
    """Patches (p x p) fully inside ``hit_er`` and with some texture (grey std >= textured in the IMAGE)."""
    H, W = hit_er.shape
    pa, pb, pos = [], [], []
    ii = cv2.integral(hit_er.astype(np.uint8))
    for y in range(0, H - p, stride):
        for x in range(0, W - p, stride):
            s = ii[y + p, x + p] - ii[y, x + p] - ii[y + p, x] + ii[y, x]
            if s < p * p:
                continue
            b = g_i[y:y + p, x:x + p]
            if b.std() < textured:
                continue
            pa.append(g_r[y:y + p, x:x + p]); pb.append(b); pos.append((y + p // 2, x + p // 2))
    if len(pa) > max_n:
        sel = np.linspace(0, len(pa) - 1, max_n).astype(int)
        pa = [pa[k] for k in sel]; pb = [pb[k] for k in sel]; pos = [pos[k] for k in sel]
    return (np.array(pa, np.float32), np.array(pb, np.float32), pos) if pa else (None, None, [])


def f50(freqs, ratio, th=0.5):
    """first frequency where ratio drops below th (linear interpolation); None if never."""
    for i in range(len(ratio)):
        if ratio[i] <= th:
            if i == 0:
                return float(freqs[0])
            a, b = ratio[i - 1], ratio[i]
            return float(freqs[i - 1] + (a - th) / max(a - b, 1e-9) * (freqs[i] - freqs[i - 1]))
    return None


def analyze(mesh_ply, cache_dir, traj_csv, out_dir=None, n_frames=30, scale=0.5, log=print, vertex_spacing_mm=None) -> dict:
    t0 = time.time()
    V, F, C = Cm.load_mesh(mesh_ply, colors=True)
    sc = Cm.Scene(V, F)
    sess = Cm.Session(cache_dir, traj_csv, rgb_scale=scale)
    K, W, H = sess.K_rgb()
    fpx = float(K[0, 0])
    n = len(sess.rgb_idx)
    pick = np.unique(np.linspace(3, n - 4, min(n_frames, n - 6)).astype(int))
    # mean edge length -> vertex spacing
    e = np.linalg.norm(V[F[:, 0]] - V[F[:, 1]], axis=1)
    spacing = float(np.median(e) * 1e3) if vertex_spacing_mm is None else vertex_spacing_mm
    rows = []
    spec_by_range: dict = {}
    for k, i in enumerate(pick):
        T = sess.T_wc_rgb[i]
        r = render_colour(sc, C, K, T, W, H)
        hit = r["hit"]
        if hit.mean() < 0.15:
            continue
        im = sess.rgb_image(i)
        g_i = Cm.gray(im).astype(np.float32)
        g_r = cv2.cvtColor(np.clip(r["col"], 0, 255).astype(np.uint8)[:, :, ::-1], cv2.COLOR_BGR2GRAY).astype(np.float32)
        er = cv2.erode(hit.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
        # geometry-edge pixels (depth jumps) are excluded: mesh render and image differ there for reasons unrelated to colour resolution
        zz = np.where(hit, r["z"], 0).astype(np.float32)
        jump = (cv2.dilate(zz, np.ones((3, 3), np.uint8)) - cv2.erode(np.where(hit, zz, 9e3).astype(np.float32), np.ones((3, 3), np.uint8))) > 0.03 * np.maximum(zz, 0.3)
        er &= ~(cv2.dilate(jump.astype(np.uint8), np.ones((15, 15), np.uint8)) > 0)
        # RGB full-resolution sharpness (frame level)
        imf = sess.rgb_image(i, scale=1.0)
        lap = float(cv2.Laplacian(Cm.gray(imf), cv2.CV_32F).var())
        v, w = _vel(sess, i)
        row = {"frame": int(i), "stamp_ns": int(sess.rgb_stamps[i]), "cover": float(hit.mean()), "z_med": float(np.median(r["z"][hit])), "lap_var_fullres": lap,
               "speed_m_s": float(np.linalg.norm(v)), "rot_deg_s": float(np.degrees(np.linalg.norm(w))), "mean_grey_image": float(g_i[er].mean()) if er.any() else None,
               "gain_image_over_render": float(np.median(g_i[er]) / max(np.median(g_r[er]), 1)) if er.any() else None}
        pa, pb, pos = covered_patches(er, g_r, g_i)
        if pa is not None and len(pa) >= 3:
            zp = np.array([r["z"][y, x] for y, x in pos])
            for zlo, zhi in ((0.3, 1.0), (1.0, 1.5), (1.5, 2.2), (2.2, 3.5)):
                m = (zp >= zlo) & (zp < zhi)
                if m.sum() >= 2:
                    spec_by_range.setdefault((zlo, zhi), []).append((pa[m], pb[m], float(np.median(zp[m]))))
        # gradient energy ratio on covered pixels
        if er.sum() > 5000:
            gx = lambda g: np.hypot(cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3))
            row["grad_ratio_render_over_image"] = float(np.median(gx(g_r)[er]) / max(np.median(gx(g_i)[er]), 1e-6))
        rows.append(row)
        if (k + 1) % 10 == 0:
            log(f"texq: {k + 1}/{len(pick)}")
    rep = {"mesh": str(mesh_ply), "scale": scale, "image_wh": [W, H], "F_px": fpx, "frames": len(rows), "vertex_spacing_mm": spacing,
           "footprint_mm_at_1m": 1000.0 / fpx, "footprint_range_equal_vertex_spacing_m": spacing / 1000.0 * fpx}
    # MTF by range band
    mt = []
    for (zlo, zhi), L in sorted(spec_by_range.items()):
        A = np.concatenate([a for a, _, _ in L]); B = np.concatenate([b for _, b, _ in L]); zmed = float(np.median([z for _, _, z in L]))
        fr, Pa = radial_spectrum(A); _, Pb = radial_spectrum(B)
        ratio = np.sqrt(Pa / np.maximum(Pb, 1e-9))
        f5 = f50(fr, ratio)
        mt.append({"range_m": [zlo, zhi], "z_med": zmed, "patches": int(len(A)), "freq_cycles_per_px": fr.tolist(), "ratio": ratio.tolist(), "f50_cycles_per_px": f5,
                   "footprint_mm": zmed / fpx * 1e3,
                   "wavelength_f50_mm": None if not f5 else float(zmed / (f5 * fpx) * 1e3),
                   "image_nyquist_wavelength_mm": float(2 * zmed / fpx * 1e3), "vertex_nyquist_wavelength_mm": 2 * spacing})
    rep["mtf"] = mt
    if rows:
        lap = np.array([r["lap_var_fullres"] for r in rows]); med = np.median(lap)
        rot = np.array([r["rot_deg_s"] for r in rows]); sp = np.array([r["speed_m_s"] for r in rows])
        from scipy.stats import spearmanr
        rep["frame_sharpness"] = {"lap_var_median": float(med), "lap_var_p10": float(np.percentile(lap, 10)), "lap_var_p90": float(np.percentile(lap, 90)),
                                  "fraction_below_half_median": float(np.mean(lap < 0.5 * med)),
                                  "spearman_lap_vs_rot_speed": float(spearmanr(lap, rot)[0]), "spearman_lap_vs_lin_speed": float(spearmanr(lap, sp)[0]),
                                  "note": "Laplacian variance depends on scene content; the correlation with camera speed indicates motion blur. Use only for relative frame ranking."}
        gr = np.array([r["grad_ratio_render_over_image"] for r in rows if "grad_ratio_render_over_image" in r])
        rep["gradient_ratio_render_over_image"] = {"median": float(np.median(gr)), "p10": float(np.percentile(gr, 10)), "p90": float(np.percentile(gr, 90)),
                                                   "note": "<1: render smoother than the image (expected for 1 cm colours); >1: noisier (ghost/colour noise)"}
        mg = np.array([r["mean_grey_image"] for r in rows if r["mean_grey_image"] is not None]); gain = np.array([r["gain_image_over_render"] for r in rows if r["gain_image_over_render"]])
        dm = np.abs(np.diff(mg)) if len(mg) > 1 else np.array([0.0])
        rep["exposure"] = {"mean_grey_std_over_frames": float(mg.std()), "mean_grey_range": [float(mg.min()), float(mg.max())], "gain_image_over_render_median": float(np.median(gain)),
                           "gain_std": float(gain.std()), "gain_range": [float(gain.min()), float(gain.max())],
                           "note": "mean grey over covered pixels depends on the viewed content too; gain = median(image)/median(render) is the content-free part (auto-exposure + vertex colours averaged over other frames)"}
        rep["_rows"] = rows
    # exposure continuity over the WHOLE sequence: grey of a fixed central crop (content changes slowly) every 10th frame
    ids = np.arange(0, n, max(n // 150, 1))
    cm = []
    for i in ids:
        g = Cm.gray(sess.rgb_image(int(i), scale=0.25))
        h, w = g.shape
        cm.append(float(g[h // 3: 2 * h // 3, w // 3: 2 * w // 3].mean()))
    cm = np.array(cm)
    rep["exposure_sequence"] = {"frames": int(len(ids)), "central_crop_mean_grey_std": float(cm.std()), "central_crop_step_p95": float(np.percentile(np.abs(np.diff(cm)), 95)),
                                "central_crop_step_max": float(np.abs(np.diff(cm)).max())}
    rep["seconds"] = time.time() - t0
    if out_dir:
        Path(out_dir).mkdir(parents=True, exist_ok=True)
        Cm.dump_json(Path(out_dir) / "texq_analysis.json", rep)
    return rep


def _vel(sess, i, dt_ns=50_000_000):
    from scipy.spatial.transform import Rotation as R
    t0 = sess.rgb_stamps[i]
    Tq, *_ = sess.se3.interpolate_poses(sess.ts.astype(np.float64), sess.Tw, np.array([t0 - dt_ns, t0 + dt_ns], np.float64))
    dt = 2 * dt_ns / 1e9
    Rc = sess.T_wc_rgb[i][:3, :3]
    v = Rc.T @ (Tq[1][:3, 3] - Tq[0][:3, 3]) / dt
    w = R.from_matrix(Tq[0][:3, :3].T @ Tq[1][:3, :3]).as_rotvec() / dt
    return v, w


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m insight_mapping.p16.texq")
    ap.add_argument("mesh"); ap.add_argument("--cache", required=True); ap.add_argument("--traj", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--frames", type=int, default=30); ap.add_argument("--scale", type=float, default=0.5)
    ns = ap.parse_args(argv)
    r = analyze(ns.mesh, ns.cache, ns.traj, ns.out, ns.frames, ns.scale)
    for m in r["mtf"]:
        print(f"range {m['range_m']} f50 {m['f50_cycles_per_px']} wavelength_f50_mm {m['wavelength_f50_mm']} footprint {m['footprint_mm']:.1f} mm")
    print({k: r.get(k) for k in ("frame_sharpness", "gradient_ratio_render_over_image", "exposure", "exposure_sequence")})


if __name__ == "__main__":
    main()
