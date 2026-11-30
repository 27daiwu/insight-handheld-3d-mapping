"""P1.5 D — fiducial boards: synthetic rendering, detection (OpenCV 4.5 + 4.7 aruco APIs, checkerboard), PnP pose and the
Monte-Carlo uncertainty budget of the board-derived reference depth.

A board pose from PnP with the calibrated intrinsics and the board's KNOWN printed size gives, for every pixel, the true depth of
the board plane (ray/plane intersection) - independent of the depth sensor and of VIO.  Its uncertainty comes from
  * printed size (tolerance / measurement)           -> systematic, scales the range:  u_z/z = u_size/size
  * corner localisation (px)                          -> random per frame
  * intrinsics (f, cx, cy)                            -> systematic
  * RGB<->depth extrinsic (rgb mode only)             -> systematic
  * board flatness                                    -> systematic, tiny
``mc_budget`` propagates each source separately by Monte Carlo (so the components can be listed) and jointly.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

# ---------------------------------------------------------------------------------------------------------- aruco compat
_DICT_ALIASES = {"DICT_APRILTAG_36h11": "DICT_APRILTAG_36h11", "APRILTAG_36H11": "DICT_APRILTAG_36h11", "APRILTAG36H11": "DICT_APRILTAG_36h11"}


def dict_id(name: str) -> int:
    n = str(name).strip()
    if not n.upper().startswith("DICT_"):
        n = "DICT_" + n
    n = _DICT_ALIASES.get(n, n)
    for cand in (n, n.upper()):
        if hasattr(cv2.aruco, cand):
            return getattr(cv2.aruco, cand)
    raise ValueError(f"unknown aruco dictionary {name}")


def aruco_dictionary(name):
    i = dict_id(name) if isinstance(name, str) else name
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(i)
    return cv2.aruco.Dictionary_get(i)


def opencv_aruco_info() -> dict:
    return {"cv2": cv2.__version__, "has_aruco": hasattr(cv2, "aruco"), "new_api(ArucoDetector)": hasattr(cv2.aruco, "ArucoDetector") if hasattr(cv2, "aruco") else False,
            "has_findChessboardCornersSB": hasattr(cv2, "findChessboardCornersSB"),
            "dictionaries": sorted({n for n in dir(cv2.aruco) if n.startswith("DICT_")}) if hasattr(cv2, "aruco") else []}


def make_marker(dictionary, marker_id: int, px: int = 400) -> np.ndarray:
    """Marker image (uint8, black border included, no quiet zone), px x px."""
    d = aruco_dictionary(dictionary)
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(d, marker_id, px)
    return cv2.aruco.drawMarker(d, marker_id, px)


def detect_markers(img: np.ndarray, dictionary, subpix: bool = True) -> dict:
    """-> {id: corners (4,2) float64 in TL,TR,BR,BL order}."""
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    d = aruco_dictionary(dictionary)
    if hasattr(cv2.aruco, "ArucoDetector"):
        prm = cv2.aruco.DetectorParameters()
        prm.adaptiveThreshWinSizeMax, prm.adaptiveThreshWinSizeStep = 123, 10     # big close-up boards need wide windows
        if subpix:
            prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        c, ids, _ = cv2.aruco.ArucoDetector(d, prm).detectMarkers(g)
    else:
        prm = cv2.aruco.DetectorParameters_create()
        prm.adaptiveThreshWinSizeMax, prm.adaptiveThreshWinSizeStep = 123, 10     # big close-up boards need wide windows
        if subpix:
            prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            prm.cornerRefinementWinSize = 5
        c, ids, _ = cv2.aruco.detectMarkers(g, d, parameters=prm)
    if ids is None:
        return {}
    return {int(i): np.asarray(k, np.float64).reshape(4, 2) for i, k in zip(ids.ravel(), c)}



def refine_quad_edges(gray: np.ndarray, corners: np.ndarray, n_samples: int = 40, frac=(0.15, 0.85), min_border_px: float = 2.5) -> Optional[np.ndarray]:
    """Sub-pixel refinement of the OUTER edges of a square marker (TL,TR,BR,BL): per edge, the 50 % crossing of the quiet-zone/black-border
    transition is located along many edge-normal profiles, a robust line is fitted and neighbouring lines are intersected.
    Unlike corner detectors this has no systematic inward bias (OpenCV's subpix aruco corners were measured 0.1-0.25 px inside on synthetic
    renders) and averages over the whole edge.  Returns None when the profiles are not usable (border thinner than ``min_border_px``)."""
    g = gray.astype(np.float32)
    c = np.asarray(corners, np.float64).reshape(4, 2)
    side = np.mean([np.linalg.norm(c[(i + 1) % 4] - c[i]) for i in range(4)])
    border = side / 6.0                                   # ArUco/AprilTag marker: 1 cell of >= 6 (4x4: 6 cells) -> conservative
    border = side / 8.0 if side > 0 else 0
    if border < min_border_px:
        return None
    cen = c.mean(0)
    half = float(np.clip(0.4 * border, 1.2, 4.0))
    offs = np.linspace(-half, half, int(4 * half) * 2 + 1)
    lines = []
    for i in range(4):
        a, b = c[i], c[(i + 1) % 4]
        d = (b - a) / np.linalg.norm(b - a)
        nrm = np.array([d[1], -d[0]])
        if (nrm @ ((a + b) / 2 - cen)) < 0:
            nrm = -nrm                                    # outward normal
        pts = []
        for f in np.linspace(frac[0], frac[1], n_samples):
            p0 = a + (b - a) * f
            xs = p0[0] + nrm[0] * offs
            ys = p0[1] + nrm[1] * offs
            prof = cv2.remap(g, xs.astype(np.float32).reshape(1, -1), ys.astype(np.float32).reshape(1, -1), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).ravel()
            lo, hi = float(prof[-3:].mean()), float(prof[:3].mean())      # inside (black) at +offs end? outward = +offs -> bright outside
            lo, hi = float(prof[:3].mean()), float(prof[-3:].mean())      # offs<0: inside (dark), offs>0: outside (bright quiet zone)
            if hi - lo < 25:
                continue
            lvl = 0.5 * (lo + hi)
            k = np.nonzero((prof[:-1] - lvl) * (prof[1:] - lvl) <= 0)[0]
            if len(k) == 0:
                continue
            k = k[np.argmin(np.abs(offs[k]))]
            t = (lvl - prof[k]) / (prof[k + 1] - prof[k] + 1e-9)
            o = offs[k] + t * (offs[k + 1] - offs[k])
            pts.append(p0 + nrm * o)
        if len(pts) < 8:
            return None
        pts = np.array(pts)
        for _ in range(3):                                # robust line fit (total least squares + outlier trim)
            m = pts.mean(0)
            _, _, Vt = np.linalg.svd(pts - m)
            dd, nn = Vt[0], Vt[1]
            r = (pts - m) @ nn
            keep = np.abs(r) < max(3 * 1.4826 * np.median(np.abs(r)), 0.15)
            if keep.sum() < 8:
                return None
            pts = pts[keep]
        m = pts.mean(0)
        _, _, Vt = np.linalg.svd(pts - m)
        lines.append((m, Vt[0]))
    out = []
    for i in range(4):                                    # corner i = intersection of edge (i-1) and edge i
        (m1, d1), (m2, d2) = lines[(i - 1) % 4], lines[i]
        A = np.array([d1, -d2]).T
        if abs(np.linalg.det(A)) < 1e-6:
            return None
        s_, _ = np.linalg.solve(A, m2 - m1)
        out.append(m1 + s_ * d1)
    return np.array(out)


def detect_checkerboard(img: np.ndarray, pattern: tuple) -> Optional[np.ndarray]:
    """pattern = (cols, rows) of INNER corners.  -> (N,2) corners row-major or None."""
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if hasattr(cv2, "findChessboardCornersSB"):
        ok, c = cv2.findChessboardCornersSB(g, tuple(pattern), flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if ok:
            return c.reshape(-1, 2).astype(np.float64)
    ok, c = cv2.findChessboardCorners(g, tuple(pattern), flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    c = cv2.cornerSubPix(g, c, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    return c.reshape(-1, 2).astype(np.float64)


# ---------------------------------------------------------------------------------------------------------- board model
@dataclass
class BoardModel:
    kind: str                 # "marker" | "checker"
    size_m: float             # marker edge / checker square
    size_u_m: float = 0.0
    pattern: tuple = (0, 0)   # checker inner corners (cols, rows)
    dictionary: str = ""
    marker_id: int = -1
    flatness_u_m: float = 0.0

    def object_points(self) -> np.ndarray:
        s = self.size_m
        if self.kind == "marker":
            return np.array([[-s / 2, s / 2, 0], [s / 2, s / 2, 0], [s / 2, -s / 2, 0], [-s / 2, -s / 2, 0]], np.float64)
        c, r = self.pattern
        gx, gy = np.meshgrid(np.arange(c), np.arange(r))
        P = np.stack([gx.ravel() * s, gy.ravel() * s, np.zeros(c * r)], 1)
        return P - np.array([(c - 1) * s / 2, (r - 1) * s / 2, 0.0])

    def outline(self) -> np.ndarray:
        """Board outline polygon (4,3) in board coordinates used as the depth comparison region."""
        s = self.size_m
        if self.kind == "marker":
            return self.object_points()
        c, r = self.pattern
        hx, hy = c * s / 2, r * s / 2                       # pattern has (c+1)x(r+1) squares -> half extent (c+1)s/2
        hx, hy = (c + 1) * s / 2, (r + 1) * s / 2
        return np.array([[-hx, hy, 0], [hx, hy, 0], [hx, -hy, 0], [-hx, -hy, 0]], np.float64)

    @staticmethod
    def from_item(it) -> "BoardModel":
        p = it.params
        if str(p.get("dictionary", "")).upper() == "CHECKERBOARD" or p.get("pattern"):
            return BoardModel("checker", float(p.get("square_m", p.get("size_m"))), float(p.get("size_u_m", 0.0) or 0.0), tuple(p["pattern"]),
                              "CHECKERBOARD", -1, float(p.get("flatness_u_m", 0.0) or 0.0))
        return BoardModel("marker", float(p["size_m"]), float(p.get("size_u_m", 0.0) or 0.0), (0, 0), str(p["dictionary"]), int(p.get("marker_id", -1)),
                          float(p.get("flatness_u_m", 0.0) or 0.0))


def detect_board(img, board: BoardModel, refine: str = "edges"):
    """-> image corners matching board.object_points() or None.  refine: "edges" (own edge-fit, default, markers only) | "subpix"."""
    if board.kind == "marker":
        d = detect_markers(img, board.dictionary)
        c = d.get(board.marker_id) if board.marker_id >= 0 else next(iter(d.values()), None)
        if c is not None and refine == "edges":
            g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            r = refine_quad_edges(g, c)
            if r is not None and np.max(np.linalg.norm(r - c, axis=1)) < 2.0:
                return r
        return c
    return detect_checkerboard(img, board.pattern)


# ---------------------------------------------------------------------------------------------------------- PnP
@dataclass
class Pose:
    R: np.ndarray             # camera <- board
    t: np.ndarray
    reproj_rms_px: float
    ambiguous: bool = False
    alt_ratio: float = 0.0

    @property
    def normal(self):
        return self.R[:, 2]

    def T(self):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.R, self.t
        return T


def _rms(obj, img, K, rvec, tvec):
    pr, _ = cv2.projectPoints(obj, rvec, tvec, K, None)
    return float(np.sqrt(np.mean(np.sum((pr.reshape(-1, 2) - img) ** 2, 1))))


def solve_pose(board: BoardModel, corners: np.ndarray, K: np.ndarray, size_scale: float = 1.0) -> Optional[Pose]:
    obj = board.object_points() * size_scale
    img = np.asarray(corners, np.float64).reshape(-1, 2)
    D = np.zeros(5)
    if board.kind == "marker":
        n, rv, tv, err = cv2.solvePnPGeneric(obj, img, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if n == 0:
            return None
        errs = [_rms(obj, img, K, rv[i], tv[i]) for i in range(n)]
        o = np.argsort(errs)
        i0 = int(o[0])
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, D, rv[i0].copy(), tv[i0].copy())
        amb, ratio = False, 0.0
        if n > 1:
            ratio = errs[o[0]] / max(errs[o[1]], 1e-9)
            amb = ratio > 0.5            # both IPPE solutions explain the corners almost equally well
    else:
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, D, rvec, tvec)
        amb, ratio = False, 0.0
    R = cv2.Rodrigues(rvec)[0]
    t = tvec.reshape(3)
    return Pose(R, t, _rms(obj, img, K, rvec, tvec), amb, ratio)   # plane normal sign is irrelevant (all uses are sign invariant)


def plane_depth_map(K: np.ndarray, shape_hw, pose: Pose) -> np.ndarray:
    """z-depth (m) of the board plane at every pixel (camera frame of the pose), NaN where the ray is parallel/behind."""
    h, w = shape_hw
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1)
    n = pose.normal
    den = ray @ n
    z = (n @ pose.t) / np.where(np.abs(den) < 1e-9, np.nan, den)
    z[z <= 0] = np.nan
    return z


def outline_mask(board: BoardModel, pose: Pose, K, shape_hw, margin_px: float = 0.0) -> np.ndarray:
    pts = (pose.R @ board.outline().T).T + pose.t
    uv = (K @ pts.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    m = np.zeros(shape_hw, np.uint8)
    cv2.fillPoly(m, [np.round(uv).astype(np.int32)], 1)
    if margin_px > 0:
        k = int(round(margin_px))
        m = cv2.erode(m, np.ones((2 * k + 1, 2 * k + 1), np.uint8))
    return m.astype(bool)


# ---------------------------------------------------------------------------------------------------------- MC budget
def mc_budget(board: BoardModel, corners: np.ndarray, K_det: np.ndarray, K_dep: np.ndarray, mask_uv: np.ndarray, sigma_corner_px: float,
               f_rel_u: float = 0.002, pp_u_px: float = 0.5, corner_bias_px: float = 0.15, T_dep_from_det: Optional[np.ndarray] = None, extr_u_t_m: float = 0.002,
               extr_u_rot_deg: float = 0.2, n: int = 150, seed: int = 0) -> dict:
    """Monte-Carlo error budget of the reference depth (mean over mask pixels, depth frame).
    K_det: intrinsics of the camera that saw the board (IR-left or RGB); K_dep: intrinsics of the depth image (for the mask rays);
    T_dep_from_det: None if the board was seen in the depth (IR) frame, else the 4x4 transform detection-frame -> depth-frame.
    Returns {"base": {z_m, normal}, "components": {name: {"u_z_m":..,"u_normal_deg":..}}, "total": {...}}."""
    rng = np.random.default_rng(seed)
    corners = np.asarray(corners, np.float64).reshape(-1, 2)
    ray = np.stack([(mask_uv[:, 0] - K_dep[0, 2]) / K_dep[0, 0], (mask_uv[:, 1] - K_dep[1, 2]) / K_dep[1, 1], np.ones(len(mask_uv))], 1)
    base = solve_pose(board, corners, K_det)

    def to_dep(p: Pose, dT=None):
        R, t = p.R, p.t
        if T_dep_from_det is not None:
            T = T_dep_from_det if dT is None else dT @ T_dep_from_det
            R, t = T[:3, :3] @ R, T[:3, :3] @ t + T[:3, 3]
        return R, t

    def zmean(R, t):
        nrm = R[:, 2]
        z = (nrm @ t) / (ray @ nrm)
        return float(np.nanmean(z)), nrm

    if base is None:
        return {"ok": False}
    Rb, tb = to_dep(base)
    z0, n0 = zmean(Rb, tb)

    def run(src: str):
        zs, ang = [], []
        for _ in range(n):
            c = corners + (rng.normal(0, sigma_corner_px, corners.shape) if src in ("corner", "all") else 0)
            if src in ("corner_bias", "all") and corner_bias_px > 0 and len(c) == 4:
                cen_ = c.mean(0)                 # systematic detector bias: corners shifted along the diagonal (marker shrinks/grows)
                c = cen_ + (c - cen_) * (1 + rng.normal(0, corner_bias_px) / np.mean(np.linalg.norm(c - cen_, axis=1)))
            elif src in ("corner_bias", "all") and corner_bias_px > 0:
                cen_ = c.mean(0)
                c = cen_ + (c - cen_) * (1 + rng.normal(0, corner_bias_px) / np.mean(np.linalg.norm(c - cen_, axis=1)))
            K = K_det.copy()
            if src in ("intrinsics", "all"):
                K[0, 0] *= 1 + rng.normal(0, f_rel_u); K[1, 1] = K[0, 0]
                K[0, 2] += rng.normal(0, pp_u_px); K[1, 2] += rng.normal(0, pp_u_px)
            sc = 1 + (rng.normal(0, board.size_u_m / board.size_m) if src in ("size", "all") and board.size_m else 0)
            p = solve_pose(board, c, K, sc)
            if p is None:
                continue
            dT = None
            if T_dep_from_det is not None and src in ("extrinsic", "all"):
                dT = np.eye(4)
                dT[:3, :3] = cv2.Rodrigues(rng.normal(0, math.radians(extr_u_rot_deg), 3))[0]
                dT[:3, 3] = rng.normal(0, extr_u_t_m, 3)
            R, t = to_dep(p, dT)
            if src in ("flatness", "all") and board.flatness_u_m > 0:
                t = t + R[:, 2] * rng.normal(0, board.flatness_u_m)
            z, nn = zmean(R, t)
            zs.append(z)
            ang.append(math.degrees(math.acos(float(np.clip(abs(nn @ n0), -1, 1)))))
        zs = np.array(zs)
        return {"u_z_m": float(np.std(zs, ddof=1)) if len(zs) > 2 else float("nan"), "u_normal_deg": float(np.sqrt(np.mean(np.square(ang)))) if ang else float("nan")}

    comps = {"corner": run("corner"), "corner_bias": run("corner_bias"), "size": run("size"), "intrinsics": run("intrinsics")}
    if T_dep_from_det is not None:
        comps["extrinsic"] = run("extrinsic")
    if board.flatness_u_m > 0:
        comps["flatness"] = run("flatness")
    tot = run("all")
    return {"ok": True, "base": {"z_m": z0, "normal": n0.tolist()}, "components": comps, "total": tot,
            "assumptions": {"sigma_corner_px": sigma_corner_px, "corner_bias_px": corner_bias_px, "f_rel_u": f_rel_u, "pp_u_px": pp_u_px, "size_u_m": board.size_u_m,
                            "extr_u_t_m": extr_u_t_m if T_dep_from_det is not None else None}}


# ---------------------------------------------------------------------------------------------------------- synthetic render
def board_to_camera(distance_m: float, yaw_deg: float = 0.0, pitch_deg: float = 0.0, lateral=(0.0, 0.0)) -> tuple:
    """Pose camera<-board: board centre at (lat_x, lat_y, distance), board faces the camera rotated by yaw (about board y) / pitch (about x)."""
    ry, rx = math.radians(yaw_deg), math.radians(pitch_deg)
    Ry = np.array([[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]])
    Rx = np.array([[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]])
    R = Ry @ Rx @ np.diag([1, -1, -1.0])           # board z axis points to the camera (-z_cam) at yaw=pitch=0, board y up == image up
    t = np.array([lateral[0], lateral[1], distance_m], np.float64)
    return R, t


def render_marker_image(K: np.ndarray, size_wh: tuple, R: np.ndarray, t: np.ndarray, marker: np.ndarray, marker_m: float, quiet_m: float = 0.02,
                        bg: int = 128, ss: int = 3, noise_sigma: float = 0.0, seed: int = 0, blur: float = 0.8) -> np.ndarray:
    """Render a printed marker (+ white quiet zone) on a plane seen by camera K (WxH).  ss = supersampling factor."""
    w, h = size_wh
    mpx = marker.shape[0]
    total_m = marker_m + 2 * quiet_m
    qpx = int(round(quiet_m / marker_m * mpx))
    board = cv2.copyMakeBorder(marker, qpx, qpx, qpx, qpx, cv2.BORDER_CONSTANT, value=255)
    bpx = board.shape[0]
    # board pixel (i,j) -> board metres: x = (j+0.5-bpx/2)*total/bpx ; y = -(i+0.5-bpx/2)*total/bpx   (board y up)
    S = np.array([[total_m / bpx, 0, -total_m / 2], [0, -total_m / bpx, total_m / 2], [0, 0, 1.0]])
    Ks = K.copy() * ss
    Ks[2, 2] = 1
    Ks[0, 2] = K[0, 2] * ss + 0.5 * (ss - 1)
    Ks[1, 2] = K[1, 2] * ss + 0.5 * (ss - 1)
    H = Ks @ np.stack([R[:, 0], R[:, 1], t], 1) @ S
    img = cv2.warpPerspective(board, H, (w * ss, h * ss), flags=cv2.INTER_AREA if False else cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=bg)
    img = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA).astype(np.float32)
    if blur > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    if noise_sigma > 0:
        img += np.random.default_rng(seed).normal(0, noise_sigma, img.shape).astype(np.float32)
    return np.clip(img, 0, 255).astype(np.uint8)


def render_plane_depth(K: np.ndarray, size_wh: tuple, R: np.ndarray, t: np.ndarray) -> np.ndarray:
    """True z-depth of the board plane (metres), NaN outside (infinite plane)."""
    w, h = size_wh
    return plane_depth_map(K, (h, w), Pose(R, t, 0.0))
