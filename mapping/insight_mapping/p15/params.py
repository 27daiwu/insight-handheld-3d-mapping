"""Reconstruction parameters of the P1.5 pipeline: schema (served at /api/params/schema), defaults, server-side validation.

Every key maps to a p14 TSDFConfig / TrajConfig field or to a P1.5 stage switch.  Defaults reproduce the P1.4 `mapit` result.
"""
from __future__ import annotations

import math

G_BASIC, G_TRAJ, G_FUSION, G_TRUNC, G_MEM, G_MESH, G_OUT = "基本", "轨迹", "融合", "截断/权重", "显存/分块", "网格后处理", "输出/评估"


def _p(key, label, typ, default, group, help, advanced=False, min=None, max=None, choices=None, unit=None, step=None):
    d = {"key": key, "label": label, "type": typ, "default": default, "min": min, "max": max, "choices": choices,
         "help": help, "group": group, "advanced": advanced}
    if unit: d["unit"] = unit
    if step: d["step"] = step
    return d


SCHEMA: list[dict] = [
    _p("mode", "重建模式", "choice", "standard", G_BASIC, "fast / standard / fine = 一组参数预设（见 modes）；显式给出的参数覆盖预设。体素始终按所请求的值执行，放不下时任务明确失败而不是静默放大。", choices=["fast", "standard", "fine"]),
    _p("auto_post", "自动后处理", "bool", False, G_MESH, "核心重建完成后自动排队后处理任务（fine 预设为 true）；否则在界面手动触发。", advanced=True),
    _p("voxel", "体素大小", "float", 0.01, G_BASIC, "TSDF 体素边长。越小细节越多、显存越大；体素不会被静默放大：auto 模式放不下单体会自动改用分块（体素不变），分块也放不下则任务明确失败。", min=0.003, max=0.08, unit="m", step=0.001),
    _p("route", "轨迹路线", "choice", "fused", G_BASIC, "fused = VIO 旋转 + 视觉平移 + 回环优化（P1.4 最优）；vio = 仅使用 VIO 位姿。", choices=["fused", "vio"]),
    _p("loops", "回环闭合", "bool", True, G_BASIC, "fused 路线下启用经验证的回环约束（仅对有回环的数据有意义）。"),
    _p("frame_stride", "帧步长", "int", 1, G_BASIC, "每 N 帧深度取 1 帧参与融合；>1 更快但更稀疏。", min=1, max=20),
    _p("color", "RGB 上色", "bool", True, G_BASIC, "按标定把 RGB 投影到深度点上色（带 z-buffer 遮挡判断）。"),
    _p("fusion_mode", "融合模式", "choice", "auto", G_FUSION, "monolithic = 单个 TSDF（P1.4）；blocks = 分块 TSDF（大场景，显存受控）；auto = 显存预估不足时自动分块。",
       choices=["monolithic", "blocks", "auto"]),
    _p("depth_min", "最小深度", "float", 0.25, G_FUSION, "深度滤波下限。", min=0.05, max=2.0, unit="m", step=0.05, advanced=True),
    _p("depth_max", "最大深度", "float", 3.0, G_FUSION, "深度滤波上限（远处立体深度噪声按 z² 增长）。", min=0.5, max=20.0, unit="m", step=0.5),
    _p("min_weight", "最小累计权重", "float", 5.0, G_FUSION, "提取表面所需的体素累计权重；越大越干净、越保守。", min=0.0, max=100.0, step=0.5, advanced=True),
    _p("trunc_mode", "截断模式", "choice", "adaptive", G_TRUNC, "adaptive：随深度自适应 τ=clip(k·(a+b·z²), min, max)；fixed：全程 trunc_max。", choices=["adaptive", "fixed"], advanced=True),
    _p("trunc_min", "截断下限", "float", 0.03, G_TRUNC, "自适应截断下限。", min=0.005, max=0.5, unit="m", step=0.005, advanced=True),
    _p("trunc_max", "截断上限", "float", 0.15, G_TRUNC, "自适应截断上限 / 固定截断值。", min=0.01, max=1.0, unit="m", step=0.01, advanced=True),
    _p("trunc_k", "截断系数 k", "float", 3.0, G_TRUNC, "σ_t 的放大倍数。", min=0.5, max=10.0, step=0.1, advanced=True),
    _p("trunc_b", "截断 z² 系数 b", "float", 0.04, G_TRUNC, "σ_t(z)=a+b·z²（深度相对误差约 4 %）。", min=0.0, max=0.2, step=0.005, advanced=True),
    _p("gpu_budget_mib", "显存预算", "int", 0, G_MEM, "GPU 峰值预算（MiB，进程树 nvidia-smi 按进程显存，含 CUDA context 与缓存池——预测、预算与报告用同一定义）。0 = 自动（空闲显存 − 2 GB，上限 10000）。共享 GPU 上限 12000。", min=0, max=12000, unit="MiB", step=500),
    _p("block_size_m", "分块边长", "float", 0.0, G_MEM, "分块 TSDF 的块边长。0 = 自动。仅 fusion_mode=blocks/auto 生效。", min=0.0, max=50.0, unit="m", step=0.5, advanced=True),
    _p("mesh_post", "网格后处理", "bool", True, G_MESH, "融合后生成 mesh_clean.ply（去碎片/退化面）、mesh_lod1/2.ply 与 mesh_quality.json；原始 mesh.ply 永不修改。"),
    _p("mesh_clean_small", "去除漂浮碎片", "bool", True, G_MESH, "移除面积和范围都很小的孤立连通分量（floaters）。", advanced=True),
    _p("mesh_floater_area_m2", "碎片面积阈值", "float", 0.02, G_MESH, "面积低于该值（且范围 < 0.25 m）的孤立分量视为碎片。", min=0.0, max=10.0, unit="m²", step=0.01, advanced=True),
    _p("mesh_remove_degenerate", "去除退化/重复面", "bool", True, G_MESH, "移除重复顶点/退化三角形并焊接。", advanced=True),
    _p("mesh_fill_holes", "填补小孔洞", "bool", True, G_MESH, "填补小而平的孔洞。", advanced=True),
    _p("mesh_smooth_iterations", "平滑迭代", "int", 0, G_MESH, "Taubin 平滑迭代次数（0 = 不平滑；会轻微改变几何）。", min=0, max=50, advanced=True),
    _p("mesh_lod1_triangles", "LOD1 三角形数", "int", 2000000, G_MESH, "mesh_lod1.ply 的目标三角形数（小网格自动按比例收缩）。", min=10000, max=50000000, advanced=True),
    _p("mesh_lod2_triangles", "LOD2 三角形数", "int", 500000, G_MESH, "mesh_lod2.ply 的目标三角形数。", min=10000, max=50000000, advanced=True),
    _p("evaluate", "地图质量评估", "bool", True, G_OUT, "融合后计算表面厚度/重影/平面度等自洽指标（p14.geomq）。"),
    _p("export_glb", "导出 GLB", "bool", False, G_OUT, "在运行目录写出 map.glb（y-up，不抽稀）；控制台也可按需导出。", advanced=True),
    _p("export_viewer_html", "p14 viewer.html", "bool", False, G_OUT, "生成 P1.4 独立 viewer.html（控制台自带查看器，通常不需要）。", advanced=True),
    _p("export_figures", "p14 渲染图", "bool", False, G_OUT, "生成 P1.4 离屏渲染的 figures/*.png。", advanced=True),
]
BY_KEY = {p["key"]: p for p in SCHEMA}
DEFAULTS = {p["key"]: p["default"] for p in SCHEMA}


class ParamError(ValueError):
    def __init__(self, errors: list[dict]):
        self.errors = errors
        super().__init__("; ".join(f"{e['key']}: {e['msg']}" for e in errors))


def _coerce(p: dict, v):
    t = p["type"]
    if t == "bool":
        if isinstance(v, bool): return v
        if isinstance(v, (int, float)) and v in (0, 1): return bool(v)
        if isinstance(v, str) and v.lower() in ("true", "false", "1", "0", "on", "off"): return v.lower() in ("true", "1", "on")
        raise ValueError("expected boolean")
    if t == "int":
        if isinstance(v, bool): raise ValueError("expected integer")
        if isinstance(v, str): v = float(v)
        if isinstance(v, float) and (not math.isfinite(v) or v != int(v)): raise ValueError("expected integer")
        return int(v)
    if t == "float":
        if isinstance(v, bool): raise ValueError("expected number")
        v = float(v)
        if not math.isfinite(v): raise ValueError("expected finite number")
        return v
    if t == "choice":
        if v not in p["choices"]: raise ValueError(f"must be one of {p['choices']}")
        return v
    raise ValueError("unknown type")


def validate(params: dict | None, strict: bool = True) -> dict:
    """Return the full normalised parameter dict (defaults + mode preset filled).  Raises ParamError with all problems found."""
    params = dict(params or {}) if isinstance(params, dict) or params is None else params
    if isinstance(params, dict) and params.get("mode") in ("fast", "standard", "fine"):
        from . import modes
        params = modes.apply(params)
    errs, out = [], dict(DEFAULTS)
    if not isinstance(params, dict):
        raise ParamError([{"key": "params", "msg": "must be an object"}])
    for k, v in params.items():
        p = BY_KEY.get(k)
        if p is None:
            if strict: errs.append({"key": k, "msg": "unknown parameter"})
            continue
        if v is None:
            continue
        try:
            v = _coerce(p, v)
        except (ValueError, TypeError) as e:
            errs.append({"key": k, "msg": f"{e} (got {v!r})"}); continue
        if p["min"] is not None and v < p["min"]: errs.append({"key": k, "msg": f"must be >= {p['min']} (got {v})"}); continue
        if p["max"] is not None and v > p["max"]: errs.append({"key": k, "msg": f"must be <= {p['max']} (got {v})"}); continue
        out[k] = v
    if not errs:
        if out["depth_min"] >= out["depth_max"]:
            errs.append({"key": "depth_min", "msg": "depth_min must be smaller than depth_max"})
        if out["trunc_min"] > out["trunc_max"]:
            errs.append({"key": "trunc_min", "msg": "trunc_min must be <= trunc_max"})
        if out["trunc_max"] < 2 * out["voxel"]:
            errs.append({"key": "trunc_max", "msg": f"trunc_max ({out['trunc_max']}) should be >= 2 x voxel ({2 * out['voxel']:.3f})"})
        if 0 < out["gpu_budget_mib"] < 1000:
            errs.append({"key": "gpu_budget_mib", "msg": "gpu_budget_mib must be 0 (auto) or >= 1000"})
        if out["mesh_lod2_triangles"] > out["mesh_lod1_triangles"]:
            errs.append({"key": "mesh_lod2_triangles", "msg": "LOD2 must not have more triangles than LOD1"})
    if errs:
        raise ParamError(errs)
    return out


def schema() -> list[dict]:
    return [dict(p) for p in SCHEMA]


def schema_doc() -> dict:
    """Payload of GET /api/params/schema: {params, modes, default_mode}."""
    from . import modes
    return {"params": schema(), "modes": modes.modes(), "default_mode": modes.DEFAULT_MODE}


def tsdf_config_overrides(p: dict) -> dict:
    """Subset of params that change the fusion result (used for cache keys / reports)."""
    keys = ("voxel", "depth_min", "depth_max", "min_weight", "trunc_mode", "trunc_min", "trunc_max", "trunc_k", "trunc_b",
            "frame_stride", "color", "fusion_mode", "block_size_m", "gpu_budget_mib")
    return {k: p[k] for k in keys}
