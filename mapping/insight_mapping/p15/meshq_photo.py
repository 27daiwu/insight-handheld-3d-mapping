"""P1.5 B — photometric (texture) diagnostics and optional re-colouring of a vertex-coloured mesh from RGB keyframes.

Everything here is SELF-CONSISTENCY between the mesh colours, the RGB images and the trajectory/calibration that produced
them — it is NOT an accuracy measurement against ground truth.

Geometry/visibility: the mesh is ray-cast (open3d ``RaycastingScene``, CPU/Embree) into the RGB camera (half resolution,
as used by the P1.4 colouring) with the trajectory pose at the RGB stamp (``trajectory.csv`` is T_world_rgb at RGB stamps).
A vertex is visible in a frame if its camera depth equals the ray-cast depth at its pixel (tolerance ``vis_tol``) and the
incidence angle is not grazing.

Metrics (per sampled frame, then aggregated):
* ``photometric_error``  |rendered mesh colour - RGB| (grey 0..255) on covered pixels, and the same after the best
  integer-free 2-D shift ("shift-compensated") -> how much of the error is a rigid image-plane misalignment.
* ``shift``              2-D shift (px, half-res RGB) of the RGB image relative to the mesh render, by phase correlation of
  blurred gradient-magnitude images (global + 3x3 tiles -> ``tile_spread``).
* ``vertex_colour_std``  per-vertex std (0..255) of the colour seen over the sampled frames (view-dependent ghosting /
  mis-registration / exposure change).
* ``time_offset``        regression of the measured shift on the predicted image-plane motion (camera velocity from the
  trajectory): slope = apparent capture-time offset of the RGB image relative to its stamp [ms].
"""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
import open3d.core as o3c

from . import meshq_topo as T

NO_HIT = 4294967295


class Photo:
    """Frames + poses + ray-casting scene for one (mesh, extracted cache, trajectory) triple."""

    def __init__(self, V, F, C, cache_dir, traj_csv, scale: float = 0.5, log=print):
        from ..extract import Extracted
        from ..calib import rectified_model
        from ..slam import pipeline as sp
        cd = Path(cache_dir)
        if cd.name == "extracted":
            cd = cd.parent
        self.ex = Extracted(cd)
        self.log = log
        self.V32 = V.astype(np.float32)
        self.F = F
        self.C = C
        cam = rectified_model(self.ex.cams["rgb_info"])
        self.cam = cam.scaled(int(round(cam.width * scale)), int(round(cam.height * scale)))
        self.scale = scale
        self.K = self.cam.K_mat
        self.W, self.H = self.cam.width, self.cam.height
        self.ri = self.ex.index("rgb")
        ts, Tw = sp.read_trajectory_csv(traj_csv)
        self.ts, self.Tw = ts, Tw
        st = np.asarray(self.ri["stamp_ns"], np.int64)
        inr = np.nonzero((st >= ts[0]) & (st <= ts[-1]))[0]
        from .. import se3
        self.frames = inr
        Ti, *_ = se3.interpolate_poses(ts.astype(np.float64), Tw, st[inr].astype(np.float64))
        self.T_wc = Ti
        self.stamps = st[inr]
        self._scene = None
        self._normals = None
        self._img_cache = {}

    # -------------------------------------------------------------------------------------- scene
    @property
    def scene(self):
        if self._scene is None:
            sc = o3d.t.geometry.RaycastingScene()
            sc.add_triangles(o3c.Tensor(self.V32), o3c.Tensor(self.F.astype(np.uint32)))
            self._scene = sc
        return self._scene

    @property
    def normals(self):
        if self._normals is None:
            self._normals = T.vertex_normals(self.V32.astype(np.float64), self.F).astype(np.float32)
        return self._normals

    # -------------------------------------------------------------------------------------- images
    def image(self, i) -> np.ndarray:
        """BGR uint8 half-res image of local frame index i."""
        if i in self._img_cache:
            return self._img_cache[i]
        im = self.ex.read(self.ri["file"][self.frames[i]])
        im = cv2.resize(im, (self.W, self.H), interpolation=cv2.INTER_AREA)
        if len(self._img_cache) > 8:
            self._img_cache.pop(next(iter(self._img_cache)))
        self._img_cache[i] = im
        return im

    def cam_velocity(self, i, dt_ns=50_000_000):
        """-> (v_cam (3,) m/s in the camera frame, w_cam (3,) rad/s) by central differences of the trajectory."""
        from .. import se3
        from scipy.spatial.transform import Rotation as R
        t0 = self.stamps[i]
        Tq, *_ = se3.interpolate_poses(self.ts.astype(np.float64), self.Tw, np.array([t0 - dt_ns, t0 + dt_ns], np.float64))
        dt = 2 * dt_ns / 1e9
        Rc = self.T_wc[i][:3, :3]
        v = Rc.T @ (Tq[1][:3, 3] - Tq[0][:3, 3]) / dt
        w = R.from_matrix(Tq[0][:3, :3].T @ Tq[1][:3, :3]).as_rotvec() / dt
        return v, w

    # -------------------------------------------------------------------------------------- geometry
    def render(self, i, shift=(0.0, 0.0), colours=None):
        """Ray-cast the mesh into frame i.  ``shift`` (dx,dy px) moves the *camera ray grid* so that the render corresponds to an
        image displaced by +shift (used by re-colouring to apply a per-frame correction).
        -> dict(z (H,W) float32 camera depth, inf where no hit; col (H,W,3) float32 0..1 | None; tri (H,W) int64, -1 no hit)."""
        K = self.K.copy()
        K[0, 2] += 0.5 - shift[0]; K[1, 2] += 0.5 - shift[1]     # open3d pixel i is centred at i+0.5; OpenCV/ROS at i
        Twc = self.T_wc[i]
        rays = self.scene.create_rays_pinhole(o3c.Tensor(K), o3c.Tensor(np.linalg.inv(Twc)), self.W, self.H)
        ans = self.scene.cast_rays(rays)
        pid = ans["primitive_ids"].numpy().astype(np.int64)
        uv = ans["primitive_uvs"].numpy()
        hit = pid != NO_HIT
        z = np.full((self.H, self.W), np.inf, np.float32)
        col = None
        pid_h = pid[hit]
        tri = self.F[pid_h]
        b1, b2 = uv[hit, 0], uv[hit, 1]; b0 = 1 - b1 - b2
        P = b0[:, None] * self.V32[tri[:, 0]] + b1[:, None] * self.V32[tri[:, 1]] + b2[:, None] * self.V32[tri[:, 2]]
        Tcw = np.linalg.inv(Twc)
        z[hit] = (P @ Tcw[:3, :3].T.astype(np.float32) + Tcw[:3, 3].astype(np.float32))[:, 2]
        C = self.C if colours is None else colours
        if C is not None:
            col = np.zeros((self.H, self.W, 3), np.float32)
            col[hit] = b0[:, None] * C[tri[:, 0]] + b1[:, None] * C[tri[:, 1]] + b2[:, None] * C[tri[:, 2]]
        tid = np.full((self.H, self.W), -1, np.int64); tid[hit] = pid_h
        return {"z": z, "col": col, "tri": tid, "hit": hit}

    def project(self, i, idx=None):
        """-> u, v, z (float32) of vertices (all or idx) in frame i."""
        Tcw = np.linalg.inv(self.T_wc[i])
        P = self.V32 if idx is None else self.V32[idx]
        Q = P @ Tcw[:3, :3].T.astype(np.float32) + Tcw[:3, 3].astype(np.float32)
        z = Q[:, 2]
        zs = np.where(z > 1e-3, z, 1.0)
        return Q[:, 0] / zs * self.K[0, 0] + self.K[0, 2], Q[:, 1] / zs * self.K[1, 1] + self.K[1, 2], z

    def visible_samples(self, i, z_img, vis_tol=0.02, min_cos=0.25, border=4, idx=None):
        """Vertices visible in frame i given its ray-cast depth image.  -> idx (into V), u, v, z, cos."""
        u, v, z = self.project(i, idx)
        ok = (z > 0.1) & (u >= border) & (u < self.W - 1 - border) & (v >= border) & (v < self.H - 1 - border)
        sel = np.nonzero(ok)[0]
        ui = np.round(u[sel]).astype(np.int64); vi = np.round(v[sel]).astype(np.int64)
        zr = z_img[vi, ui]
        # 3x3 min of ray-cast depth tolerates the +-1 px quantisation of the vertex projection
        keep = np.abs(z[sel] - zr) < vis_tol + 0.01 * z[sel]
        sel = sel[keep]
        gi = sel if idx is None else idx[sel]
        N = self.normals[gi]
        cpos = self.T_wc[i][:3, 3].astype(np.float32)
        d = cpos - self.V32[gi]
        d /= np.maximum(np.linalg.norm(d, axis=1), 1e-6)[:, None]
        cs = np.abs(np.einsum("ij,ij->i", N, d))
        g = cs >= min_cos
        return gi[g], u[sel][g], v[sel][g], z[sel][g], cs[g]


def sample_image(img_bgr, u, v):
    """Bilinear RGB (0..255 float32, RGB order) at float pixel coordinates."""
    n = len(u)
    w = 1024
    rows = -(-n // w)
    m1 = np.zeros(rows * w, np.float32); m2 = np.zeros(rows * w, np.float32)
    m1[:n] = u; m2[:n] = v
    out = cv2.remap(img_bgr, m1.reshape(rows, w), m2.reshape(rows, w), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return out.reshape(-1, 3)[:n, ::-1].astype(np.float32)


# ------------------------------------------------------------------------------------------------ shift estimation
def _grad_mag(g, blur=1.5):
    g = cv2.GaussianBlur(g.astype(np.float32), (0, 0), blur)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3); gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    return np.sqrt(gx * gx + gy * gy)


def estimate_shift(render_rgb, hit, img_bgr, tiles=(3, 3), min_cover=0.5):
    """Phase correlation of blurred gradient magnitudes.  Returns the shift (dx, dy) in px of ``img`` RELATIVE TO the render
    (positive dx: image content is displaced to +x), the correlation peak response, and the tile shifts (list of (dx,dy,resp)).
    Only the render-covered region contributes (outside is zeroed in both)."""
    g_r = cv2.cvtColor((np.clip(render_rgb, 0, 1) * 255).astype(np.uint8), cv2.COLOR_RGB2GRAY)
    g_i = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    m = cv2.erode(hit.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(np.float32)
    a = _grad_mag(g_r, 1.5) * m
    b = _grad_mag(g_i, 1.5) * m
    H, W = a.shape

    def pc(a_, b_, mm):
        if mm.mean() < min_cover or a_.std() < 1e-3 or b_.std() < 1e-3:
            return None
        win = cv2.createHanningWindow((a_.shape[1], a_.shape[0]), cv2.CV_32F)
        (dx, dy), resp = cv2.phaseCorrelate(a_, b_, win)
        return float(dx), float(dy), float(resp)
    glob = pc(a, b, m)
    tl = []
    th, tw = H // tiles[0], W // tiles[1]
    for r in range(tiles[0]):
        for c in range(tiles[1]):
            sl = (slice(r * th, (r + 1) * th), slice(c * tw, (c + 1) * tw))
            x = pc(np.ascontiguousarray(a[sl]), np.ascontiguousarray(b[sl]), m[sl])
            if x is not None:
                tl.append(x)
    return glob, tl


def photometric_error(render_rgb, hit, img_bgr, shift=(0.0, 0.0), erode=5):
    """Mean |R-I| per pixel (grey, 0..255) over covered, non-border pixels; after translating the image by -shift."""
    img = img_bgr
    if shift != (0.0, 0.0):
        M = np.float32([[1, 0, -shift[0]], [0, 1, -shift[1]]])
        img = cv2.warpAffine(img_bgr, M, (img.shape[1], img.shape[0]), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    g_r = cv2.cvtColor((np.clip(render_rgb, 0, 1) * 255).astype(np.uint8), cv2.COLOR_RGB2GRAY).astype(np.float32)
    g_i = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    m = cv2.erode(hit.astype(np.uint8), np.ones((erode, erode), np.uint8)) > 0
    if m.sum() < 1000:
        return None
    d = np.abs(g_r - g_i)[m]
    # also gradient-rich pixels only (where misalignment matters)
    ge = _grad_mag(g_i, 1.0)[m]
    rich = ge > np.percentile(ge, 75)
    br = cv2.GaussianBlur(g_r, (0, 0), 2.0); bi = cv2.GaussianBlur(g_i, (0, 0), 2.0)
    gr_ = _grad_mag(g_r, 1.0)[m]
    return {"mean": float(d.mean()), "median": float(np.median(d)), "p90": float(np.percentile(d, 90)),
            "edge_mean": float(d[rich].mean()), "pixels": int(m.sum()),
            "blur2_mean": float(np.abs(br - bi)[m].mean()),          # structure-level error (mesh colour resolution ~ 1 cm)
            "sharp_ratio": float(np.median(gr_) / max(np.median(ge), 1e-6))}   # render gradient / image gradient


# ------------------------------------------------------------------------------------------------ report
def texture_report(ph: Photo, n_frames: int = 24, seed: int = 0, vis_tol=0.02, min_cos=0.25, out_dir=None, log=print,
                   with_vertex_std=True, min_cover=0.15, example_frames=3, pick=None, min_response=0.10, max_shift=20.0) -> dict:
    """Run the photometric diagnostics over ``n_frames`` evenly spaced RGB frames."""
    from collections import defaultdict
    nF = len(ph.frames)
    if pick is None:
        pick = np.unique(np.linspace(2, nF - 3, min(n_frames, max(nF - 4, 1))).astype(int))
    pick = np.asarray(pick)
    rows = []
    nV = len(ph.V32)
    s1 = np.zeros((nV, 3), np.float32); s2 = np.zeros((nV, 3), np.float32); cnt = np.zeros(nV, np.int32)
    pe_vertex = []
    examples = []
    for n, i in enumerate(pick):
        r = ph.render(i)
        cover = float(r["hit"].mean())
        if cover < min_cover:
            continue
        img = ph.image(i)
        glob, tiles = estimate_shift(r["col"], r["hit"], img, min_cover=min_cover)
        v, w = ph.cam_velocity(i)
        zmed = float(np.median(r["z"][r["hit"]]))
        f = float(ph.K[0, 0])
        flow = np.array([-f * (v[0] / zmed + w[1]), f * (-v[1] / zmed + w[0])])
        row = {"frame": int(i), "stamp_ns": int(ph.stamps[i]), "cover": cover, "z_med": zmed,
               "flow_px_per_s": flow.tolist(), "speed_m_s": float(np.linalg.norm(v)), "rot_deg_s": float(np.degrees(np.linalg.norm(w)))}
        pe0 = photometric_error(r["col"], r["hit"], img)
        row["pe"] = pe0
        if glob is not None and not (glob[2] >= min_response and np.hypot(glob[0], glob[1]) <= max_shift):
            row["response"] = glob[2]; row["shift_rejected"] = True       # textureless view (white wall) / unreliable correlation
            glob = None
        if glob is not None:
            row["shift"] = list(glob[:2]); row["response"] = glob[2]
            row["pe_shifted"] = photometric_error(r["col"], r["hit"], img, (glob[0], glob[1]))
            tiles = [t_ for t_ in tiles if t_[2] > 0.1]
            if len(tiles) >= 4:
                T_ = np.array(tiles)[:, :2]
                row["tile_spread"] = float(np.sqrt(((T_ - np.median(T_, 0)) ** 2).sum(1)).mean())
        # vertex-level colour samples
        gi, u, vv, z, cs = ph.visible_samples(i, r["z"], vis_tol, min_cos)
        if len(gi):
            samp = sample_image(img, u, vv)
            vc = ph.C[gi] * 255.0
            if with_vertex_std:
                for d_ in range(3):
                    s1[:, d_] += np.bincount(gi, weights=samp[:, d_], minlength=nV).astype(np.float32)
                    s2[:, d_] += np.bincount(gi, weights=samp[:, d_] ** 2, minlength=nV).astype(np.float32)
                cnt[gi] += 1
            pe_vertex.append(np.abs(samp - vc).mean(1))
            row["vertex_pe_median"] = float(np.median(pe_vertex[-1]))
            d_ = samp - vc
            row["bias_grey"] = float(np.median(d_.mean(1)))                       # signed: image - mesh colour (exposure / white-balance drift)
            row["gain"] = float(np.median(samp.mean(1)) / max(np.median(vc.mean(1)), 1.0))
            row["visible_vertices"] = int(len(gi))
        rows.append(row)
        if n % max(len(pick) // 3, 1) == 0 and len(examples) < example_frames and glob is not None:
            examples.append((int(i), r["col"].copy(), r["hit"].copy(), img.copy(), glob[:2]))
        if (n + 1) % 6 == 0:
            log(f"texture: {n + 1}/{len(pick)} frames")
    rep = {"frames_used": len(rows), "frames_requested": int(len(pick)), "frames_shift_rejected": int(sum(1 for r in rows if r.get("shift_rejected"))),
           "shift_gate": {"min_response": min_response, "max_shift_px": max_shift}, "note": "self-consistency of mesh colours vs RGB frames/poses; not accuracy",
           "rows": rows}
    sh = np.array([r["shift"] for r in rows if "shift" in r])
    if len(sh):
        mag = np.linalg.norm(sh, axis=1)
        rep["shift_px"] = {"dx_median": float(np.median(sh[:, 0])), "dy_median": float(np.median(sh[:, 1])),
                           "mag_p50": float(np.percentile(mag, 50)), "mag_p90": float(np.percentile(mag, 90)), "mag_max": float(mag.max()),
                           "dx_std": float(sh[:, 0].std()), "dy_std": float(sh[:, 1].std()),
                           "note": "half-res RGB pixels (1 px = 2 full-res px); shift of RGB image relative to mesh render"}
        ts_ = [r["tile_spread"] for r in rows if "tile_spread" in r]
        if ts_:
            rep["tile_spread_px_median"] = float(np.median(ts_))
        resp = np.array([r["response"] for r in rows if "response" in r])
        rep["phase_corr_response_median"] = float(np.median(resp))
        # time-offset regression through the origin: shift = tau * flow
        fl = np.array([r["flow_px_per_s"] for r in rows if "shift" in r])
        A = fl.reshape(-1)[:, None]; y = sh.reshape(-1)
        ok = np.abs(A[:, 0]) > 5.0   # px/s: skip nearly static frames
        if ok.sum() >= 8:
            tau = float((A[ok, 0] @ y[ok]) / (A[ok, 0] @ A[ok, 0]))
            res = y[ok] - tau * A[ok, 0]
            r2 = 1 - (res ** 2).sum() / max(((y[ok] - y[ok].mean()) ** 2).sum(), 1e-9)
            # bootstrap CI
            rng = np.random.default_rng(seed); bs = []
            idx = np.nonzero(ok)[0]
            for _ in range(300):
                b = rng.choice(idx, len(idx))
                bs.append((A[b, 0] @ y[b]) / max(A[b, 0] @ A[b, 0], 1e-9))
            # offset with an intercept (a constant misalignment independent of motion)
            X = np.c_[A[ok, 0], np.ones(ok.sum())]
            coef = np.linalg.lstsq(X, y[ok], rcond=None)[0]
            rep["time_offset"] = {"slope_ms": tau * 1000, "ci95_ms": [float(np.percentile(bs, 2.5) * 1000), float(np.percentile(bs, 97.5) * 1000)],
                                  "r2": float(r2), "n": int(ok.sum() // 1), "intercept_px": float(coef[1]), "slope_with_intercept_ms": float(coef[0] * 1000),
                                  "corr": float(np.corrcoef(A[ok, 0], y[ok])[0, 1]),
                                  "note": "slope = apparent capture-time offset of the RGB image vs its stamp (positive: image is later); the corr/r2 show whether motion explains the shift"}
    pe = [r["pe"]["mean"] for r in rows if r.get("pe")]
    pes = [r["pe_shifted"]["mean"] for r in rows if r.get("pe_shifted")]
    pee = [r["pe"]["edge_mean"] for r in rows if r.get("pe")]
    peb = [r["pe"]["blur2_mean"] for r in rows if r.get("pe")]; psr = [r["pe"]["sharp_ratio"] for r in rows if r.get("pe")]
    pees = [r["pe_shifted"]["edge_mean"] for r in rows if r.get("pe_shifted")]
    if pe:
        rep["photometric_error_grey"] = {"mean_median_over_frames": float(np.median(pe)), "mean_p90": float(np.percentile(pe, 90)),
                                         "shift_compensated_median": float(np.median(pes)) if pes else None,
                                         "blur2_median": float(np.median(peb)), "sharpness_ratio_median": float(np.median(psr)),
                                         "edge_pixels_median": float(np.median(pee)), "edge_pixels_shift_compensated_median": float(np.median(pees)) if pees else None}
    bi = [r["bias_grey"] for r in rows if "bias_grey" in r]
    if bi:
        rep["exposure_drift"] = {"bias_grey_std_over_frames": float(np.std(bi)), "bias_grey_range": [float(np.min(bi)), float(np.max(bi))],
                                 "gain_std_over_frames": float(np.std([r["gain"] for r in rows if "gain" in r])),
                                 "note": "per-frame signed difference image - mesh colour at visible vertices; a large spread means auto-exposure / white balance changes between frames are baked into the colours"}
    if pe_vertex:
        a = np.concatenate(pe_vertex)
        rep["vertex_vs_image_error"] = {"samples": int(len(a)), "median": float(np.median(a)), "p90": float(np.percentile(a, 90)), "p99": float(np.percentile(a, 99))}
    if with_vertex_std:
        m = cnt >= 3
        if m.any():
            mu = s1[m] / cnt[m, None]
            var = np.maximum(s2[m] / cnt[m, None] - mu ** 2, 0).mean(1)
            sd = np.sqrt(var)
            rep["vertex_colour_std"] = {"vertices_ge3_views": int(m.sum()), "fraction_of_vertices": float(m.mean()),
                                        "median": float(np.median(sd)), "p90": float(np.percentile(sd, 90)), "p99": float(np.percentile(sd, 99)),
                                        "views_per_vertex_median": float(np.median(cnt[m]))}
            full = np.full(nV, np.nan, np.float32); full[m] = sd
            rep["_vertex_std"] = full
    if ph.C is not None:
        grey = np.all(np.abs(ph.C - 0.5) < 1e-3, axis=1)
        rep["grey_fill_vertices"] = {"count": int(grey.sum()), "fraction": float(grey.mean()),
                                     "note": "vertices with colour exactly mid-grey = P1.4 fill for vertices never seen by the RGB camera"}
    rep["_examples"] = examples
    return rep


def save_texture_figs(rep, out_dir, tag):
    """Side-by-side figures: mesh render | RGB | |diff| | edge overlay (render=red, image=green)."""
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    files = []
    for (i, col, hit, img, sh) in rep.get("_examples", []):
        r = (np.clip(col, 0, 1) * 255).astype(np.uint8)[:, :, ::-1]
        r[~hit] = (30, 30, 30)
        d = np.abs(r.astype(np.int16) - img.astype(np.int16)).astype(np.uint8)
        d[~hit] = 0
        g_r = _grad_mag(cv2.cvtColor(r, cv2.COLOR_BGR2GRAY)); g_i = _grad_mag(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        nr = np.clip(g_r / max(np.percentile(g_r[hit], 99), 1e-3), 0, 1) if hit.any() else g_r * 0
        ni = np.clip(g_i / max(np.percentile(g_i, 99), 1e-3), 0, 1)
        ov = np.zeros(img.shape, np.uint8); ov[..., 2] = (nr * 255).astype(np.uint8); ov[..., 1] = (ni * 255).astype(np.uint8)
        im = np.concatenate([r, img, np.clip(d * 3, 0, 255), ov], axis=1)
        cv2.putText(im, f"{tag} frame {i}  shift=({sh[0]:+.2f},{sh[1]:+.2f})px  render | RGB | 3x|diff| | edges R=mesh G=RGB", (8, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        f = out / f"texture_{tag}_f{i}.jpg"
        cv2.imwrite(str(f), im, [cv2.IMWRITE_JPEG_QUALITY, 85]); files.append(str(f))
    return files


# ------------------------------------------------------------------------------------------------ re-colouring
def recolor(ph: Photo, stride: int = 4, holdout: bool = True, iters: int = 2, per_frame_shift: bool = False, vis_tol=0.02, min_cos=0.3,
            sharp_weight: bool = True, huber_k: float = 1.5, exposure_comp: bool = False, log=print, progress=lambda f, m="": None, max_frames=None):
    """Re-estimate vertex colours from RGB keyframes with view weights and robust (Huber-IRLS) averaging.

    Frames used for colouring: ``frames[::stride]`` (and, with ``holdout``, frames NOT in this set remain available for an
    honest evaluation).  Weight of a sample = cos(incidence)^2 x border ramp x sharpness(frame)^1 x 1/z; pass 1 = weighted
    mean, passes 2.. = Huber re-weighting around the previous estimate (suppresses ghost/mis-registered views).  With
    ``per_frame_shift`` the 2-D shift of every colouring frame relative to the previous-pass render is estimated by phase
    correlation and applied when sampling the image (corrects frame-wise pose/time errors).
    -> colours (N,3) float32 0..1, info dict."""
    nV = len(ph.V32)
    use = np.arange(0, len(ph.frames), stride)
    if max_frames and len(use) > max_frames:
        use = use[np.linspace(0, len(use) - 1, max_frames).astype(int)]
    shifts = {int(i): (0.0, 0.0) for i in use}
    gains = {}
    sharp = {}
    if sharp_weight:
        for i in use:
            g = cv2.cvtColor(ph.image(int(i)), cv2.COLOR_BGR2GRAY)
            sharp[int(i)] = float(cv2.Laplacian(g, cv2.CV_32F).var())
        med = np.median(list(sharp.values()))
        sharp = {k: float(np.clip(v / med, 0.25, 1.5)) for k, v in sharp.items()}
    mu = None
    info = {"frames": int(len(use)), "stride": stride, "iters": iters, "per_frame_shift": per_frame_shift, "exposure_comp": exposure_comp, "_use": [int(i) for i in use]}
    for it in range(iters):
        num = np.zeros((nV, 3), np.float64); den = np.zeros(nV, np.float64)
        if it == 0:
            cnt = np.zeros(nV, np.int32)
        for n, i in enumerate(use):
            i = int(i)
            r = ph.render(i, shift=(0.0, 0.0))
            if per_frame_shift and it > 0:
                cur = ph.render(i, colours=mu / 255.0)
                glob, _ = estimate_shift(cur["col"], cur["hit"], ph.image(i), min_cover=0.15)
                if glob is not None and glob[2] > 0.05:
                    shifts[i] = (glob[0], glob[1])
            gi, u, v, z, cs = ph.visible_samples(i, r["z"], vis_tol, min_cos)
            if not len(gi):
                continue
            sx, sy = shifts[i]
            samp = sample_image(ph.image(i), u + sx, v + sy)
            if exposure_comp and it > 0:
                gain = np.median(samp, axis=0) / np.maximum(np.median(mu[gi], axis=0), 1.0)      # per-channel gain of this frame vs consensus
                gain = np.clip(gain, 0.6, 1.6)
                samp = np.clip(samp / gain, 0, 255)
                gains[i] = gain.tolist()
            w = (cs ** 2) * sharp.get(i, 1.0) / np.maximum(z, 0.3)
            bx = np.minimum(np.minimum(u, ph.W - 1 - u), np.minimum(v, ph.H - 1 - v))
            w = w * np.clip(bx / 40.0, 0.2, 1.0)
            if it > 0:
                dev = np.linalg.norm(samp - mu[gi], axis=1)
                sig = 12.0                      # grey levels; Huber scale
                w = w * np.where(dev < huber_k * sig, 1.0, huber_k * sig / np.maximum(dev, 1e-6))
            for d_ in range(3):
                num[:, d_] += np.bincount(gi, weights=w * samp[:, d_], minlength=nV)
            den += np.bincount(gi, weights=w, minlength=nV)
            if it == 0:
                cnt[gi] += 1
            if (n + 1) % 20 == 0:
                progress((it + n / len(use)) / iters, f"recolor pass {it + 1}/{iters} frame {n + 1}/{len(use)}")
        has = den > 0
        new = np.zeros((nV, 3), np.float32)
        new[has] = (num[has] / den[has, None]).astype(np.float32)
        if mu is None:
            fb = ph.C * 255.0
        else:
            fb = mu
        new[~has] = fb[~has]
        mu = new
        info[f"pass{it + 1}_vertices_updated"] = int(has.sum())
        log(f"recolor pass {it + 1}/{iters}: updated {int(has.sum())}/{nV} vertices")
    info["vertices_updated_fraction"] = float(has.mean())
    if gains:
        g = np.array(list(gains.values())); info["exposure_gain"] = {"std": float(g.std(0).mean()), "range": [float(g.min()), float(g.max())]}
    if per_frame_shift:
        sh = np.array(list(shifts.values()))
        info["estimated_shift_px"] = {"median_mag": float(np.median(np.linalg.norm(sh, axis=1))), "p90_mag": float(np.percentile(np.linalg.norm(sh, axis=1), 90))}
        info["_shifts"] = {k: list(v) for k, v in shifts.items()}
    return np.clip(mu / 255.0, 0, 1).astype(np.float32), info
