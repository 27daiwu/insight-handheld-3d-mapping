"""P1.6 C — tiny orthographic point-cloud renderer + annotated figures for the retro measurement sheet (CPU, numpy + matplotlib Agg).

Nothing here prints a map-derived length: images carry only ids, the A/B pick markers and metric axes (VIO world coordinates).
"""
from __future__ import annotations

import math

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                      # noqa: E402
from matplotlib import font_manager                  # noqa: E402

for _f in ("Noto Sans CJK SC", "Noto Sans CJK JP", "Droid Sans Fallback", "AR PL UMing CN", "DejaVu Sans"):
    if any(_f == x.name for x in font_manager.fontManager.ttflist):
        plt.rcParams["font.sans-serif"] = [_f, "DejaVu Sans"]
        break
plt.rcParams["axes.unicode_minus"] = False

BG = np.array([238, 238, 238], np.uint8)
VIEWS = {  # right, up, towards-camera  (right x up = towards camera)
    "top": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    "side_x": ((1, 0, 0), (0, 0, 1), (0, -1, 0)),   # camera at -y, horizontal axis x
    "side_y": ((0, 1, 0), (0, 0, 1), (1, 0, 0)),    # camera at +x, horizontal axis y
}


def oblique_basis(az_deg=35.0, el_deg=40.0):
    az, el = math.radians(az_deg), math.radians(el_deg)
    c = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    r = np.cross([0, 0, 1.0], c)
    r /= np.linalg.norm(r)
    up = np.cross(c, r)
    return r, up, c


class View:
    """Orthographic view: u = p.right, v = p.up, depth = p.towards_camera."""

    def __init__(self, name="top", basis=None):
        r, up, c = basis if basis is not None else VIEWS[name]
        self.name = name
        self.r, self.up, self.c = (np.asarray(x, float) for x in (r, up, c))

    def uv(self, P):
        P = np.asarray(P, float)
        return np.stack([P @ self.r, P @ self.up], -1)

    def depth(self, P):
        return np.asarray(P, float) @ self.c


def render(P, C, view: View, extent=None, px_m=0.02, max_px=1800, splat=2):
    """Painter's-algorithm splat.  Returns (img HxWx3 uint8, extent (u0,u1,v0,v1))."""
    uv = view.uv(P)
    if extent is None:
        extent = (float(uv[:, 0].min()), float(uv[:, 0].max()), float(uv[:, 1].min()), float(uv[:, 1].max()))
    u0, u1, v0, v1 = extent
    px = max(px_m, max(u1 - u0, v1 - v0) / max_px)
    W, H = max(2, int(math.ceil((u1 - u0) / px)) + 1), max(2, int(math.ceil((v1 - v0) / px)) + 1)
    img = np.empty((H, W, 3), np.uint8)
    img[:] = BG
    if len(P) == 0:
        return img, extent
    ix = np.floor((uv[:, 0] - u0) / px).astype(np.int64)
    iy = (H - 1 - np.floor((uv[:, 1] - v0) / px)).astype(np.int64)
    ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
    ix, iy, col = ix[ok], iy[ok], np.asarray(C)[ok]
    order = np.argsort(view.depth(np.asarray(P)[ok]), kind="stable")      # far first, near painted last
    ix, iy, col = ix[order], iy[order], col[order]
    for dx in range(splat):
        for dy in range(splat):
            jx, jy = np.clip(ix + dx, 0, W - 1), np.clip(iy + dy, 0, H - 1)
            img[jy, jx] = col
    return img, (u0, u0 + W * px, v0, v0 + H * px)


def _fig(img, extent, title, figsize=(11, 7), dpi=110):
    fig, ax = plt.subplots(figsize=figsize, dpi=dpi)
    ax.imshow(img, extent=(extent[0], extent[1], extent[2], extent[3]), origin="upper", interpolation="nearest")
    ax.set_title(title, fontsize=11)
    ax.set_aspect("equal")
    ax.grid(True, color="k", alpha=0.12, lw=0.5)
    ax.tick_params(labelsize=8)
    return fig, ax


def _mark(ax, view: View, cand, show_ab=True, color_a="#d62728", color_b="#1f77b4", label=True, fs=9, lw=1.6):
    a, b = view.uv(np.array([cand["a"], cand["b"]]))
    ax.plot([a[0], b[0]], [a[1], b[1]], "--", color="#ffd400", lw=lw, zorder=5)
    ax.plot(*a, "o", mfc="none", mec=color_a, ms=8, mew=2, zorder=6)
    ax.plot(*b, "o", mfc="none", mec=color_b, ms=8, mew=2, zorder=6)
    if show_ab:
        ax.annotate("A", a, color=color_a, fontsize=fs, weight="bold", xytext=(5, 5), textcoords="offset points", zorder=7)
        ax.annotate("B", b, color=color_b, fontsize=fs, weight="bold", xytext=(5, 5), textcoords="offset points", zorder=7)
    if label:
        m = (a + b) / 2
        ax.annotate(cand["id"], m, fontsize=fs + 1, weight="bold", color="k", xytext=(0, 6), textcoords="offset points", ha="center", zorder=8,
                    bbox=dict(boxstyle="round,pad=0.15", fc="#ffffe0", ec="k", lw=0.6, alpha=0.9))


def save(fig, path, quality=84):
    fig.tight_layout()
    fig.savefig(path, pil_kwargs={"quality": quality} if str(path).lower().endswith((".jpg", ".jpeg")) else None)
    plt.close(fig)
    return path


def overview(P, C, view: View, cands, path, title, px_m=0.03, mask=None, only_types=None, extent_pad=0.3):
    Pm, Cm = (P, C) if mask is None else (P[mask], C[mask])
    img, ext = render(Pm, Cm, view, px_m=px_m)
    fig, ax = _fig(img, ext, title)
    for c in cands:
        if only_types and c["type"] not in only_types:
            continue
        _mark(ax, view, c, show_ab=False)
    return save(fig, path)


def panels(P, C, cand, specs, path, title, minimap=None, px_m=0.006, panel_in=4.6):
    """Row of zoomed panels around the candidate.  spec = {view: View, center: xyz, half: (hu,hv), slab: (axis, lo, hi)|None, title}."""
    n = len(specs)
    fig = plt.figure(figsize=(panel_in * n + (2.6 if minimap is not None else 0), 5.0), dpi=100)
    wfrac = panel_in * n / (panel_in * n + (2.6 if minimap is not None else 0))
    for k, sp in enumerate(specs):
        view = sp["view"]
        cu = view.uv(np.asarray(sp["center"])[None])[0]
        hu, hv = sp["half"]
        ext = (cu[0] - hu, cu[0] + hu, cu[1] - hv, cu[1] + hv)
        uv = view.uv(P)
        m = (uv[:, 0] >= ext[0]) & (uv[:, 0] <= ext[1]) & (uv[:, 1] >= ext[2]) & (uv[:, 1] <= ext[3])
        if sp.get("slab") is not None:
            s = P @ np.asarray(sp["slab"][0], float)
            m &= (s >= sp["slab"][1]) & (s <= sp["slab"][2])
        img, e2 = render(P[m], C[m], view, extent=ext, px_m=max(px_m, 2 * max(hu, hv) / 700), max_px=800, splat=3)
        ax = fig.add_axes([0.04 * (1 - wfrac) + k * wfrac / n + 0.01, 0.1, wfrac / n - 0.035, 0.78])
        ax.imshow(img, extent=e2, origin="upper", interpolation="nearest")
        ax.set_aspect("equal"); ax.set_title(sp.get("title", ""), fontsize=9); ax.grid(True, color="k", alpha=0.12, lw=0.5); ax.tick_params(labelsize=6)
        ax.set_xlim(ext[0], ext[1]); ax.set_ylim(ext[2], ext[3])
        if view.name == "oblique":
            ax.set_xticks([]); ax.set_yticks([])
        _mark(ax, view, cand, fs=8, lw=1.2)
    if minimap is not None:
        mimg, mext, mview = minimap
        ax2 = fig.add_axes([wfrac + 0.01, 0.25, 1 - wfrac - 0.02, 0.5])
        ax2.imshow(mimg, extent=mext, origin="upper", interpolation="nearest")
        _mark(ax2, mview, cand, show_ab=False, label=False, lw=2.5)
        ax2.set_aspect("equal"); ax2.set_title("location (top view)", fontsize=7); ax2.tick_params(labelsize=5)
    fig.suptitle(title, fontsize=10, y=0.985)
    return save_raw(fig, path)


def save_raw(fig, path, quality=84):
    fig.savefig(path, pil_kwargs={"quality": quality} if str(path).lower().endswith((".jpg", ".jpeg")) else None)
    plt.close(fig)
    return path
