# 重建流水线与模块（维护文档）

控制台与命令行共用同一条流水线：`insight_mapping/p15/pipeline.py`（阶段编排）→ `p14/*`（算法核心，已冻结）→ `p15/*`（分块融合、网格后处理、导出、服务）。

## 阶段

| 阶段 | 阶段名 | 模块 | 说明 |
|---|---|---|---|
| 摄取 | `ingest` | `p14/ingest.py`、`p14/bagraw.py` | 只读读取 SQLite3/MCAP，核对 `SHA256SUMS`，统计空负载/解码失败，检查标定与时间同步，提取图像/深度/IMU/VIO；结果缓存在 `<data_dir>/cache/<数据集>/`（以 `SHA256SUMS` 摘要判定命中）。 |
| 轨迹 | `trajectory` | `p14/traj.py` | VIO 旋转 + IR/深度视觉平移 + 经验证的回环，鲁棒线性最小二乘；自动检测 VIO 位置/旋转异常；白墙等无特征场景自动退回 VIO。`route=vio` 仅用 VIO。 |
| 融合 | `fusion` | `p14/tsdf.py`（单块）、`p15/blocktsdf.py`（分块）、`p15/budget.py`（显存模型） | 加权 CUDA TSDF：深度自适应截断、边缘/径向软权重、flying 像素过滤、按标定把 RGB 投影上色。`fusion_mode=auto` 按显存预算选择单块/分块，**体素永不改变**；单块 OOM 时自动改分块重试（同体素）。 |
| 资产 | `assets` | `p15/assets.py` | 为查看器生成点云/网格 LOD、LOD 显示误差估计。核心阶段到此结束，模型即可查看。 |
| 后处理（独立任务） | `mesh_post` | `p15/meshq*.py` | 清理漂浮碎片/退化面、填补小孔洞、生成 `mesh_clean.ply`、`mesh_lod1/2.ply`、`mesh_quality.json`；原始 `mesh.ply`/`map.ply` 永不修改。 |
| 评估 | `evaluate` | `p14/geomq.py`、`p14/evalq.py` | 表面厚度、重影、平面度、回环一致性等**自洽**指标（不是绝对精度）。 |

## 产物（`<data_dir>/runs/<run_id>/`）

`map.ply`、`map.pcd`（带法线的彩色表面点）、`mesh.ply`（原始高精度网格）、`trajectory.csv/.tum`、`mapping_report.json`（含 `fusion_path`：请求/决策/实际路径、实际体素、`voxel_changed`、GPU 峰值）、`run.json`、`job.log`（JSON 行）；后处理后增加 `mesh_clean.ply`、`mesh_lod1.ply`、`mesh_lod2.ply`、`mesh_quality.json`；`viewer_cache/` 为可再生缓存。

## GPU 显存口径

“GPU 峰值” = 作业进程树按进程汇总的 nvidia-smi 显存最大值（含 CUDA context 与分配器缓存池）。预测、预算、`fusion_path` 与界面统一使用该口径，自报值仅作附带字段。模型与误差表见 `docs/P15_LARGE_SCENE.md`。

## 其他模块

| 模块 | 作用 |
|---|---|
| `p15/server.py`、`jobs.py`、`monitor.py`、`logbus.py`、`runs.py`、`datasets.py`、`exports.py`、`pick.py`、`params.py`、`modes.py`、`appinfo.py`、`config.py`、`web/` | 控制台（见 `docs/P15_CONSOLE.md`） |
| `p15/absacc.py`、`abs_*.py` | 绝对尺度/深度精度评估工具（证据分级，见 `docs/P15_ABSOLUTE_ACCURACY.md`） |
| `p16/surfq.py`、`edgeq.py`、`texq.py`、`attrib.py`、`recolor.py`、`uvtex.py` | 表面噪声/边缘/纹理诊断、误差归因、重着色与小范围 UV 烘焙工具（见 `docs/P16_VISUAL_QUALITY.md`；`recolor`/`uvtex` 为可选实验工具，未纳入默认流水线） |
| `p13/fuse.py`、`metrics.py`、`viz.py` | 被 `p14` 复用的融合/度量/渲染基础函数 |
| `cli.py`、`session.py`、`run.py`、`slam/`、`rtabmap/`、`recon/`、`compare.py` | 早期通用命令行（`insight-mapping validate/run/extract/compare`，自写位姿图后端与可选 RTAB-Map 后端）。不被控制台使用，仅保留作参考与对比 |

## 命令行（不经服务器）

```bash
cd mapping
.venv/bin/python -m insight_mapping.p15.pipeline <session_dir> --out <run_dir> --work <cache_dir> --params params.json [--phase core|post|all]
.venv/bin/python -m insight_mapping.p14.mapit <session_dir> --out <out_dir> [--voxel 0.01] [--route fused|vio]    # P1.4 一键流水线
.venv/bin/python -m insight_mapping.p15.meshq postprocess <run_dir>
.venv/bin/python -m insight_mapping.p15.absacc selfcheck|retro-sheet|retro-import|evaluate-run ...
```
