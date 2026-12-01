"""P1.5 D — map-level absolute scale from fiducials visible in the data.

The marker's printed size is the truth.  Its size IN THE MAP is measured by intersecting the camera rays through the detected marker
corners (calibrated intrinsics + the trajectory pose used to build the map) with the plane that the MAP itself has at the marker
(robust plane fit of map points around the marker).  Marker edge length in map units / printed size = map scale at that place.
(The marker's own PnP pose is NOT used for the measurement, only to find the place in the map.)

Result items are ordinary ``scale_bar`` reference items carrying endpoints and their own map-side sigma, fed to ``evaluate_scale``.
"""
from __future__ import annotations

import math
from typing import Optional

import numpy as np

from . import abs_board as ab
from .abs_ref import RefItem, validate_item
from ..p14.depthq import robust_plane


def _plane_from_map(P: np.ndarray, centre: np.ndarray, normal_guess: np.ndarray, radius: float, band: float = 0.15):
    d = np.linalg.norm(P - centre, axis=1)
    Q = P[d < radius]
    if len(Q) < 50:
        return None
    sd = (Q - centre) @ normal_guess
    Q = Q[np.abs(sd) < band]
    if len(Q) < 50:
        return None
    n, dd, inl = robust_plane(Q, ransac_thresh=0.01, iters=300)
    if n @ normal_guess < 0:
        n, dd = -n, -dd
    if n @ normal_guess < math.cos(math.radians(20)):
        return None                                   # dominant map plane is not the marker plane
    r = Q[inl] @ n + dd
    return n, dd, float(1.4826 * np.median(np.abs(r))), int(inl.sum())


def fiducial_map_scale(detections: list, K: np.ndarray, map_points: np.ndarray, board: ab.BoardModel, item_id: str = "fid", grade: str = "A",
                       instrument: str = "printed board measured", size_u_m: Optional[float] = None, max_frames: int = 60, min_frames: int = 5) -> dict:
    """detections: list of {"corners": (4,2) px, "T_world_cam": 4x4} for the camera K that saw the marker (markers only).
    Returns {"ok", "items": [RefItem...], "edges_m": per-frame edge lengths, ...}."""
    if board.kind != "marker":
        return {"ok": False, "reason": "map-scale from fiducials implemented for square markers only"}
    if len(detections) < min_frames:
        return {"ok": False, "reason": f"only {len(detections)} detections (< {min_frames})"}
    sel = np.linspace(0, len(detections) - 1, min(max_frames, len(detections))).astype(int)
    # coarse location of the marker in the map: median of PnP centres / normals (world)
    cs, ns = [], []
    for i in sel:
        dtc = detections[i]
        p = ab.solve_pose(board, dtc["corners"], K)
        if p is None or p.ambiguous:
            continue
        T = dtc["T_world_cam"]
        cs.append(T[:3, :3] @ p.t + T[:3, 3])
        n = T[:3, :3] @ p.normal
        ns.append(n if n @ (T[:3, 3] - cs[-1]) > 0 else -n)
    if len(cs) < min_frames:
        return {"ok": False, "reason": "PnP failed in too many frames"}
    c0 = np.median(cs, 0)
    n0 = np.median(ns, 0)
    n0 /= np.linalg.norm(n0)
    pl = _plane_from_map(np.asarray(map_points), c0, n0, radius=1.2 * board.size_m * math.sqrt(2) + 0.1)
    if pl is None:
        return {"ok": False, "reason": "not enough map points at the marker position"}
    n, dd, sig_plane, n_in = pl
    corners_w, edge_h, edge_v = [], [], []
    for i in sel:
        dtc = detections[i]
        T = dtc["T_world_cam"]
        o = T[:3, 3]
        uv = np.asarray(dtc["corners"], np.float64)
        ray = np.stack([(uv[:, 0] - K[0, 2]) / K[0, 0], (uv[:, 1] - K[1, 2]) / K[1, 1], np.ones(4)], 1) @ T[:3, :3].T
        den = ray @ n
        if np.any(np.abs(den) < 0.05):
            continue                                              # grazing: ill-conditioned
        tt = -(o @ n + dd) / den
        if np.any(tt <= 0):
            continue
        C = o + ray * tt[:, None]
        corners_w.append(C)
        e = [np.linalg.norm(C[(k + 1) % 4] - C[k]) for k in range(4)]
        edge_h.append(0.5 * (e[0] + e[2]))                       # TL-TR and BR-BL
        edge_v.append(0.5 * (e[1] + e[3]))
    if len(corners_w) < min_frames:
        return {"ok": False, "reason": "too few valid ray/plane intersections"}
    CW = np.array(corners_w)
    Cm = np.median(CW, 0)
    eh, ev = np.array(edge_h), np.array(edge_v)
    items = []
    for name, ek, (ia, ib), (ja, jb) in (("h", eh, (0, 1), (3, 2)), ("v", ev, (1, 2), (0, 3))):
        a = 0.5 * (Cm[ia] + Cm[ja]); b = 0.5 * (Cm[ib] + Cm[jb])      # midpoints of the two parallel edges (ends)
        dmap = float(np.median(ek))
        scatter = float(1.4826 * np.median(np.abs(ek - np.median(ek))) / math.sqrt(len(ek)))
        sig_d = math.hypot(scatter, 0.5 * sig_plane)               # frame scatter (+) plane-position uncertainty (small)
        u = size_u_m if size_u_m is not None else board.size_u_m
        it = RefItem(id=f"{item_id}_{name}", type="scale_bar", value=board.size_m, u=u, grade=grade, instrument=instrument,
                     params={"a_map": (a).tolist(), "b_map": b.tolist(), "sigma_d_m": sig_d, "marker_edge_map_m": dmap, "n_frames": int(len(ek)),
                             "map_plane_noise_m": sig_plane, "origin": "fiducial_map_scale"})
        # the map-side edge is the *median edge length*; endpoints only give the direction -> force exact distance
        mid = 0.5 * (a + b); dirv = (b - a) / np.linalg.norm(b - a)
        it.params["a_map"], it.params["b_map"] = (mid - dirv * dmap / 2).tolist(), (mid + dirv * dmap / 2).tolist()
        items.append(validate_item(it))
    return {"ok": True, "items": items, "plane_noise_m": sig_plane, "plane_inliers": n_in, "n_frames": int(len(CW)),
            "edge_h_m": {"median": float(np.median(eh)), "mad": float(1.4826 * np.median(np.abs(eh - np.median(eh))))},
            "edge_v_m": {"median": float(np.median(ev)), "mad": float(1.4826 * np.median(np.abs(ev - np.median(ev))))},
            "centre_world": Cm.mean(0).tolist(),
            "note": "two items (horizontal/vertical edge) of the SAME marker are not independent evidence of isotropy over the map; they sample one place only"}
