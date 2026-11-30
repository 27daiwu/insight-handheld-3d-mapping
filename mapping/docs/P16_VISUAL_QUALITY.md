# P1.6 视觉质量工具（`insight_mapping/p16/`）

维护文档：工具用法、指标定义、manifest 格式、限制。不含实验结论（实验见本地报告，不入库）。

**原则**：被分析的网格（`mesh.ply`、`mesh_clean.ply`、P1.4/P1.5 产物）与原始会话只读；所有输出是附加文件，带 manifest，删除即还原。纯 CPU（numpy / scipy / cv2 / open3d 0.20，不需要 GPU / trimesh / matplotlib）。运行：`cd mapping && PYTHONPATH=$PWD .venv/bin/python -m insight_mapping.p16.<模块> -h`。

| 模块 | 作用 |
|---|---|
| `common.py` | manifest 读写/校验、网格读写、Embree 光线投射 `Scene`、`Session`（抽取缓存 + 轨迹 → RGB/深度相机位姿） |
| `surfq.py` | 表面噪声分析、可选平滑变体及其评估 |
| `edgeq.py` | 边缘/边界完整性（对原始深度跳变边的重投影） |
| `texq.py` | 顶点色纹理清晰度（渲染 vs RGB 关键帧） |
| `uvtex.py` | 小块 UV 图集 + 最佳视图烘焙 + 留出帧评估 + OBJ/MTL/PNG/GLB 导出 |

`--cache` 为 P1.4 的抽取缓存目录（如 `work/p14/<session>`，其下含 `extracted/`）；`--traj` 为 `trajectory.csv`（RGB 时间戳的 T_world_rgb，P1.4 约定，世界系 z 向上，单位 m）。

## 1. 命令

```bash
# 表面噪声（crop = xmin,ymin,xmax,ymax 仅取该水平范围，用于大场景）
python -m insight_mapping.p16.surfq analyze <mesh.ply> --cache <cache> --traj <traj.csv> --out <dir> [--frames 40] [--crop x0,y0,x1,y1]
# 平滑变体：写 <out>/mesh_smooth_<variant>.ply + .manifest.json；--eval 附评估
python -m insight_mapping.p16.surfq smooth <mesh.ply> --variant {taubin_light|bilateral_light|bilateral_strong} --out <dir> [--params '{"iters":2}'] [--eval]
# 边缘完整性
python -m insight_mapping.p16.edgeq <mesh.ply> --cache <cache> --traj <traj.csv> --out <dir> [--frames 24] [--figure 0.5]
# 纹理清晰度（顶点色网格）
python -m insight_mapping.p16.texq <mesh.ply> --cache <cache> --traj <traj.csv> --out <dir> [--frames 30] [--scale 0.5]
# UV 小块
python -m insight_mapping.p16.uvtex patch --mesh <mesh.ply> --cache <cache> --traj <traj.csv> --box x0,y0,z0,x1,y1,z1 [--plane nx,ny,nz,d,band] --out <dir> --name <n> [--params '{"mv_k":3,"beta":1.0}'] [--variants '{"label":{覆盖参数}}']
```

输出：`surfq_analysis.json`、`edgeq_analysis.json`(+`edgeq_figure.jpg`)、`texq_analysis.json`、`<name>_report.json`、`<name>.obj/.mtl/.png/.glb`、`<name>_manifest.json`、留出帧对比 jpg、图集预览。

## 2. 指标定义

### 2.1 表面噪声（surfq）
- 采样：按面积均匀采样（约 4×10⁴ 点/m²，上限 2.5 M）。平面区域 = RANSAC 平面（内点距 2 cm，法向余弦 ≥0.9，面积 ≥0.4 m²，最多 10 个）；其余为“非平面”。
- **局部平面 σ_r**：查询点半径 r（1/2/5 cm）内的采样点做 PCA 平面拟合，σ = `sqrt(λ_min)`（点到局部平面的标准差，不是整体平面残差）；邻点 <8 记 NaN。报告 median/p90/mean。σ∝r 表示低频起伏，σ≈常数表示白噪声。
- `height_spectrum`：平面区域窗口（0.6 m）的高度图带通 RMS（2–5/5–10/10–20/20–60 cm），需窗口填充 ≥0.75。
- `thickness`：沿内法向射线 12 cm 内命中另一表面的比例（薄片/双层）。
- `by_range / by_incidence / by_views`：用 `--frames` 个深度帧（深度测试 2 cm+1 %）统计每顶点平均观测距离、入射余弦、可见帧数（TSDF 权重代理）；按分箱给 σ@2cm、σ@5cm，并给 Spearman ρ。
- 平滑评估 `evaluate_smoothing`：位移 mean/p99/max、chamfer 与 H99 到原网格、面积变化、平面 σ@2cm 前后、面法线对局部 5 cm 平面偏差 p50/p90、平面-平面交线处“折边圆角”（交线到网格距离，前后）、曲率 p50/p90/p99 前后、<4 cm 背面薄层比例前后。
- 变体：`taubin_light`（λ=0.5, μ=−0.53, 3 次，均匀 Laplacian）、`bilateral_light`（2 次, 2 环, σs=12 mm, σr=4 mm）、`bilateral_strong`（3 次, σs=15 mm, σr=6 mm）；双边 = 顶点沿法向移动到邻居法向偏移的空间×值域加权均值；边界顶点固定。

### 2.2 边缘（edgeq）
对每个深度关键帧把网格投射到深度相机（同融合位姿链）并与原始 16 位深度比较。
- **跳变边**：邻像素 q 有效且更远 > `jump_abs(2 cm) + jump_rel(3 %)·z`；p 为近侧、q 为远侧。**空洞边**：有效像素邻接无效像素。
- **覆盖**：网格命中且 |z_mesh − z_raw| < `tol_abs(3 cm) + tol_rel(5 %)·z`；`coverage(d)` = 距跳变边 d px 的近/远侧像素覆盖率，基线 = d ≥ 12 px 的覆盖率，`coverage_rel_baseline` = 比值。
- **erosion px_50/px_80**：覆盖恢复到基线 50 %/80 % 的距离（px，线性插值，mm = px × z/f）。含融合的 flying-pixel 滤波（有意删除），不可分离。
- **recall/precision(r px)**：原始跳变边在 r px 内有网格跳变边（召回）/ 反之（精度）。
- **thin**：原始深度在跳变边处切开的连通域，最大内切宽 ≤12 px 视为薄物体，报告其覆盖 vs 其余。
- **uncovered**：原始有效而网格未复现的像素，按距边缘 ≤6 px（边缘相关）/ >6 px（内部）拆分。
- `mesh_where_raw_invalid_fraction`：原始无效像素处网格仍命中的比例（空洞被填充）。
- 默认深度范围 0.25–3.0 m；白墙等无跳变边场景召回/精度分母为 0，应判“不可测”。

### 2.3 纹理（texq）
- 把顶点色网格渲染到 RGB 关键帧（`--scale` 默认 0.5），在重叠且有纹理的 64 px 块上计算渲染/真图径向功率谱比（16 个频段，cycles/px）；`f50` = 比值降到 0.5 的频率；`wavelength_f50_mm` = 表面上的对应波长；对比 `image_nyquist_wavelength_mm`（2 像素足迹）与 `vertex_nyquist_wavelength_mm`（2×顶点间距）。
- `gradient_ratio_render_over_image`：<1 渲染更糊（1 cm 颜色预期），>1 渲染含更多高频（噪声/重影）。
- `frame_sharpness`：Laplacian 方差分布及与相机角速度/线速度的 Spearman（运动模糊证据）；仅用于相对比较。
- `exposure`：每帧 image/render 增益的中位数与范围（自动曝光 + 重着色平均）；`exposure_sequence`：序列中心裁剪灰度的帧间跳变。
- 无纹理表面（Laplacian 方差 ≈1）不可测。

### 2.4 UV 小块（uvtex）
- 流程：取块（box ± 平面带，最大连通域）→ 二次误差抽取到 `edge_mm`（默认 25 mm）边长 → 迭代去非流形边与顶点（Open3D 图集要求）→ `compute_uvatlas`（stretch ≤ `max_stretch`）→ 按 `texel_mm` 定图集边长（64 对齐，≤`max_atlas`）→ 视图打分（清晰度、入射角、距离、遮挡深度测试、光度一致性）→ Potts 标签（`beta`）或前 `mv_k` 视图混合 → 缝处混合 `blend_mm`、缝对曝光增益 → 填缝（gutter 膨胀）→ 导出。
- **留出评估**：候选帧中取 `holdout_blocks` 个连续块（每块 `holdout_len` 帧，隔 `holdout_gap` 帧不用于训练，训练取每 `train_stride` 帧）；报告留出相机到最近训练相机的距离/角度。对每个留出帧渲染并与 RGB 比：PSNR、SSIM、`*_gain_corrected`（整体增益）、`*_shift_compensated`（全局平移）、`grad_ratio`、`lapvar_ratio`、`edge_f1_2px` 与边缘距离、`shift_px_median`。三种方法：`uv_texture`（或 `uv`）、`vertex_p14`（P1.5 重着色，**使用全部帧，含留出帧邻近 → 对基线乐观**）、`vertex_same_views`（同训练视图集重着色，**公平基线**）。
- `pose_noise_px`：仅训练视图加随机整幅平移（合成对齐误差研究）。
- `faces_seen_fraction`：至少被一个视图看到的面比例；其余无纹理，应回退顶点色。
- GLB：y-up（(x,y,z)→(x,z,−y)），无索引角点 UV（v 翻转），内嵌 PNG。OBJ/MTL/PNG：z-up，v 向上。

## 3. manifest 格式（`p16.manifest.v1`）

```json
{"schema":"p16.manifest.v1","tool":"p16.surfq.smooth","created":"YYYY-MM-DDTHH:MM:SS",
 "base":{"file":"<绝对路径>","sha256":"…","bytes":123},
 "outputs":{"<标签>":{"file":"<绝对路径>","sha256":"…","bytes":123}},
 "params":{…},"revert":"…","info":{…}}
```
`common.write_manifest(path, base_file, outputs, params, tool, extra)` 只读取 base 并计算哈希；`common.verify_manifest(path)` 重新哈希 base 与全部输出，返回 `{"base_ok":bool,"outputs_ok":{标签:bool}}`。还原 = 删除输出文件。

## 4. 限制

- 只处理单个网格/小块；UV 不是主流水线，整房使用须分块（Open3D 图集耗时随几何复杂度非线性增长，书架 15 k 面约 23 s）。
- Open3D 图集拒绝非流形网格；`decimate_patch` 已迭代清理，若块几乎全部为非流形则失败（抛异常，不静默）。
- 评估依赖 P1.4 抽取缓存与轨迹；位姿误差（P1.5 约 0.4–0.5 px）直接影响留出指标。
- 低纹理表面（白墙、地面）上纹理/边缘指标不可测或不可信，报告应标注。
- 所有统计取决于被选帧/块，未提供置信区间；统计趋势在不同场景间并不一致，勿外推。
- 遮挡场景使用完整网格 Embree 场景，内存峰值约 1–2.5 GB（11.8 M 面）。
- 测试：`tests/test_p16_visual.py`（合成已知噪声平面、深度边、台阶保持、UV 图集/导出往返、原件哈希不变与 manifest）。
