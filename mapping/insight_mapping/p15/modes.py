"""Reconstruction modes = named presets of the existing parameters (served by GET /api/params/schema as `modes`).

A mode never adds hidden behaviour: `apply(params)` expands `mode` into plain parameter values (explicit user values win), so the stored
run.json/pipeline_params.json always contain the effective parameters.  The requested voxel is ALWAYS honoured (see pipeline.fusion_path).
"""
from __future__ import annotations

DEFAULT_MODE = "standard"

MODES: list[dict] = [
    {"id": "fast", "label": "快速", "summary": "20 mm 体素，只做核心重建（原始点云/网格即时可看），不做网格后处理与质量评估。用于预览/检查采集是否可用。",
     "params": {"voxel": 0.02, "fusion_mode": "auto", "mesh_post": False, "evaluate": False, "auto_post": False},
     "expected_time_hint": "约为标准模式的 1/3–1/2（融合量约 1/4）", "auto_post": False},
    {"id": "standard", "label": "标准", "summary": "10 mm 体素，融合路径自动选择（单体/分块）。核心完成后立即可看；网格后处理（清理/LOD/质量评估）可手动触发。",
     "params": {"voxel": 0.01, "fusion_mode": "auto", "mesh_post": True, "evaluate": True, "auto_post": False},
     "expected_time_hint": "核心 + 后处理；后处理不阻塞查看", "auto_post": False},
    {"id": "fine", "label": "精细", "summary": "10 mm 体素（显存预算内的最细档），核心完成后自动排队完整后处理（清理、LOD1/LOD2、地图质量评估、GLB 导出）。",
     "params": {"voxel": 0.01, "fusion_mode": "auto", "mesh_post": True, "evaluate": True, "export_glb": True, "auto_post": True},
     "expected_time_hint": "核心 + 自动后处理（后台、可取消）", "auto_post": True},
]
BY_ID = {m["id"]: m for m in MODES}


def modes() -> list[dict]:
    return [{**m, "params": dict(m["params"])} for m in MODES]


def preset(mode: str | None) -> dict:
    m = BY_ID.get(mode or DEFAULT_MODE)
    if m is None:
        raise KeyError(mode)
    return dict(m["params"])


def apply(params: dict | None) -> dict:
    """Return params with the mode's preset values filled in (explicit user values win); `mode` itself is kept."""
    p = dict(params or {})
    mode = p.get("mode") or DEFAULT_MODE
    if mode not in BY_ID:
        return p              # validate() reports the bad choice
    out = preset(mode)
    out.update({k: v for k, v in p.items() if v is not None})
    out["mode"] = mode
    return out
