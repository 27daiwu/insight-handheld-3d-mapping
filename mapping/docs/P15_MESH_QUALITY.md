# P1.5 网格质量：诊断、清理、减面与 LOD（`p15/meshq*`）

维护文档：每项检查的含义、阈值与参数、输出文件与 JSON 结构、扩展方法、已知局限。
入口模块 `insight_mapping/p15/meshq.py`，实现拆分在 `meshq_topo.py`（拓扑原语）、`meshq_diag.py`（诊断）、`meshq_clean.py`（清理与验证）、`meshq_dec.py`（减面/LOD）、`meshq_photo.py`（纹理一致性与重上色）、`meshq_fig.py`（图）。

**原则**：`mesh.ply` / `map.ply` 只读，永远不被修改或覆盖；所有产物都是附加文件。算法只依赖 numpy / scipy / cv2 / open3d（CPU；无需 GPU，无需 pymeshlab / trimesh）。P1.4 的 `geomq`（曲率、局部厚度）被复用于验证。

## 1. 产物与流程

`postprocess(run_dir, params, log=print, progress=lambda f, msg="": None) -> dict` 读取 `run_dir/mesh.ply`（以及可选的 `map.ply`、`trajectory.csv`、`params["cache_dir"]` 指向的抽取缓存），写入：

| 文件 | 内容 |
|---|---|
| `mesh_clean.ply` | 清理后的网格（验证全部通过）；**验证失败时是 `mesh.ply` 的逐字节副本**（`mesh_quality.json: cleanup.applied=false`） |
| `mesh_lod1.ply` / `mesh_lod2.ply` | 由 `mesh_clean` 逐级减面（lod2 由 lod1 得到，`lod_from_prev=false` 时均由 clean 得到），带颜色与法向。默认目标 2 M / 0.5 M 三角形，且不超过上一级的 `lod_max_ratio`（0.5）倍，因此小网格也会得到更粗的级别；目标接近上一级（≥95 %）时该级被跳过并在 `decisions` 里说明 |
| `mesh_clean_recolor.ply` | 可选（`recolor=true` 且有 `cache_dir`）：由 RGB 关键帧重新估计的顶点颜色，几何与 `mesh_clean.ply` 相同 |
| `mesh_quality_colour_std.ply` | 可选（`heat_ply=true`）：顶点颜色 = 逐顶点跨视角颜色标准差的热力图 |
| `figures/meshq_*.png|jpg` | 洞/漂浮物俯视图、覆盖图、洞周长直方图、纹理对比图（渲染 | RGB | 差 | 边缘叠加） |
| `mesh_quality.json` | 全部指标、参数、验证与决策（schema 见 §5） |

流程（进度 0..1 通过 `progress` 回调）：加载 → **before** 诊断 → 清理（顺序见 §3）→ 验证 → **after** 诊断 → LOD（逐级减面 + 评估）→ 纹理检查（可选重上色）→ 图 → JSON。
`postprocess` 的默认参数是安全的：任何验证失败都回退到未修改网格；LOD 指标超限只标记（`within_limits=false`，写在 `decisions`）。

CLI（工作目录 `mapping/`，`PYTHONPATH=$PWD`）：
```
python -m insight_mapping.p15.meshq analyze     mesh.ply [--map map.ply] [--traj trajectory.csv] [--cache <work 目录>] [--out figs_dir] [--no-texture]
python -m insight_mapping.p15.meshq cleanup     mesh.ply mesh_clean.ply [--params '{"hole_small_perimeter":0.08}']
python -m insight_mapping.p15.meshq decimate    mesh.ply out.ply --target 2000000 [--method auto|quadric|cluster|tiled] [--no-eval]
python -m insight_mapping.p15.meshq postprocess <run_dir> [--cache <work 目录>] [--recolor] [--params file.json]
```
Python API：`analyze(mesh_ply, map_ply, trajectory, cache_dir, out_dir, params) -> dict`，`cleanup(in, out, params) -> dict`，`decimate(in, out, target_triangles|ratio, method, params) -> dict`，`postprocess(...) -> dict`（摘要：`ok, clean_applied, triangles, files, decisions, seconds, quality_json`）。

## 2. 诊断（`analyze_arrays` / `analyze`）

| 类别 | 指标 | 含义与注意 |
|---|---|---|
| **洞** | 边界环 = 边界边的连通分量。`by_class`：`small` 周长 ≤ `hole_small_perimeter`（0.10 m）、`medium` ≤ `hole_medium_perimeter`（0.50 m）、`large` 其余 | small = 可填；large = 真正未观测区域的边界（地面/天花板/遮挡阴影/扫描边缘），**从不填**。`kind`（仅 large）：`floor-gap`/`ceiling-gap`（法向近垂直且位于 z 的 1 %/99 % 分位附近 0.4 m 内）、`scan-border`（周长 >5 m）、`occlusion-or-wall-gap`。`area_est_m2` 是 Newell 向量面积（平面多边形估计，对大的非平面边界无意义）。`fillable` = small ∧ simple ∧ 平面度 ≤ `hole_planarity_max` |
| **覆盖** | `coverage`：俯视 5 cm 栅格，足迹 = 轨迹按 3 m 膨胀 ∪ 网格闭运算 | 只是俯视占据率，不是表面覆盖率；垂直表面的缺口看洞统计 |
| **漂浮物** | 小连通分量：面积 < `floater_area`（0.02 m²）且包围盒对角线 < `floater_extent`（0.25 m）；孤立顶点（未被引用）；尖刺顶点 | 尖刺：非边界顶点到其 1 环平均位置沿法向的距离 > `spike_voxel_factor`×体素（1.5）且单侧（≥ `spike_one_sided`=90 % 的邻点在法平面同一侧）。TSDF 网格的法向偏差 p99 约 45°（1 cm 体素噪声），所以不用法向偏差判定 |
| **map.ply 漂浮点** | 半径离群（3 cm 内邻点 <4）、统计离群（kNN 均距 > μ+3σ）；若给出 `cache_dir`+轨迹：对原始深度图的**自由空间检查**（点明显在某帧测得深度之前 `z_pt < z_d − (5 cm+5 %z)` 的次数 `viol`，一致次数 `supp`；`viol≥3 且 supp=0` 记为漂浮候选） | 自洽性检查：原生深度有 3 %–6 % 的随距离偏差（P1.4 §3.1），违反率偏高是正常的，只用 `floater_fraction` 做相对比较 |
| **破损** | 非流形边（>2 面）、捏点顶点、方向不一致边（同向半边）、零面积三角形、细长三角形（半径比 q=4√3A/Σl² < `sliver_q`=0.01）、长宽比分位、重复顶点（1 µm 量化）、未引用顶点、边长分布、分量与欧拉特征/亏格估计、法向朝向最近相机的比例（200 k 面抽样）、自相交抽样（若干 0.6 m 方盒内 open3d 检测） | 亏格估计 = (2−χ−边界环数)/2，开放扫描网格上仅供参考；自相交只是抽样；法向朝向以最近轨迹点为代理 |
| **纹理（自洽性，非精度）** | 对 N 个均匀抽样 RGB 帧：把网格光线投射到 RGB 相机（半分辨率，轨迹位姿，RGB 时间戳）→ 渲染颜色 vs 图像：<br>• `photometric_error_grey`：灰度平均绝对差（以及平移补偿后、边缘像素、高斯 σ=2 的结构级误差、渲染/图像梯度比）<br>• `shift_px`：相位相关（模糊梯度幅值）得到图像相对渲染的 2-D 位移分布，`tile_spread` = 3×3 分块位移的离散度（非平移性错位）<br>• `time_offset`：位移对预测像面运动（轨迹相机速度）回归的斜率 = RGB 图像相对其时间戳的表观时间偏移（毫秒，含 bootstrap 95 % 区间、r²、相关系数）<br>• `vertex_colour_std`：逐顶点跨视角颜色标准差（灰度级）；`vertex_vs_image_error`：顶点颜色 vs 各帧图像<br>• `exposure_drift`：每帧 (图像−顶点颜色) 有符号偏差/增益的跨帧离散度（自动曝光/白平衡） | 颜色本身由这些帧平均而来，因此这些量衡量**一致性**，不是对真值的精度。位移门限：相位相关峰值 ≥0.10 且 |位移| ≤20 px，否则该帧位移记为不可测（白墙场景几乎全部被拒绝，`frames_shift_rejected`）。单个顶点颜色分辨率约 1 cm，渲染比图像模糊，所以平均误差有一个与对齐无关的底噪（看 `blur2_median` 与平移补偿前后的差） |

## 3. 清理（`meshq_clean.cleanup_arrays`）

顺序固定，每步可单独关闭，参数通过 `params["cleanup"]`（`cleanup()` CLI 为整个 `params`）：

| 步骤 | 参数（默认） | 作用 |
|---|---|---|
| dedup | `dedup`（开） | 去重复三角形与未引用顶点 |
| weld | `weld`（开）, `weld_fraction`=0.05 | 合并被短于 `weld_fraction`×体素（≈0.5 mm）的边连接的顶点（连通组合并到质心），消除零面积/细长三角形而不开洞；报告最大位移（< 容差） |
| degenerate | `degenerate`（开）, `degenerate_area`=1e-9, `remove_slivers`（关）, `sliver_q` | 去零面积面；细长面默认只统计不删（删除会开洞） |
| nonmanifold | `nonmanifold`（开） | 删除含非流形边的所有面（weld 之后以及填洞之后各一次） |
| floaters | `floaters`（开）, `floater_area`, `floater_extent`, `max_remove_fraction`=0.02 | 删除小漂浮分量，累计面积不超过总面积的 2 % |
| spikes | `spikes`（开） | 删除尖刺顶点的邻面（之后由填洞补平） |
| fill_holes | `fill_holes`（开）, `hole_small_perimeter`=0.10, `hole_planarity_max`=0.12, `hole_max_vertices`=64, `hole_dp_max_vertices`=32 | 仅填简单、近平面、周长 ≤10 cm 的洞：星形则质心扇形（新顶点颜色 = 边界颜色均值），否则耳切法，再失败则最小面积 DP 三角化（≤32 顶点）。新面的绕向与相邻面一致（边界半边反向）。大洞保持开放 |
| smooth | `smooth_iters`=0 | **默认关闭**。Taubin（λ=0.5, μ=−0.53），固定边界；开启后用验证检查曲率/厚度 |
| bleed | `bleed_iters`=0 | **默认关闭**。把黑色/正灰色（无直接颜色）顶点的颜色由邻点扩散 |

**验证**（`meshq_clean.verify`，`verify=true`）：
- 双向**精确点到曲面距离**（open3d `RaycastingScene`，各 400 k 采样点）：clean→orig 排除填洞面，orig→clean 排除被删除的面；检查 `hausdorff_p99 ≤ verify_voxel_factor(0.5)×体素`（目标：保留表面不超过 0.5 体素）。
- `geomq.curvature_stats` p99 保留率（限值 [0.95, 1.10]）与 `geomq.patch_thickness` 厚度 MAD 比（±5 %），都在**保留表面**上比较（被删漂浮物与填洞顶点除外，否则被删分量的高曲率尾巴会影响比较）。
- 面积变化 ≤ 3 %。
- 信息项：填洞面质心到保留曲面的距离、与保留曲面的法向夹角（`fill_faces`）。
任何一项失败：输出为输入的逐字节副本，`fallback=true`（`cleanup()`）/`applied=false`（`postprocess`）。

## 4. 减面与 LOD（`meshq_dec`）

方法：
- `quadric`（`auto` 默认，≤`auto_tiled_above`=30 M 三角形）：open3d 二次误差边折叠，单线程。实测：1.6 M→0.42 M 约 10 s；11.8 M→2 M 约 100 s、峰值 RSS 约 8 GB。
- `cluster`：顶点聚类（对体素大小二分求目标三角形数）；快 5–10×，但边界/细节退化明显（非流形边多、法向偏差大），仅作基线。
- `tiled`：自写分块并行变体（XY 方块 `tile`=2 m，每块独立二次折叠，`workers` 进程，`boundary_weight`=1e5 惩罚块边界折叠；`adaptive=true` 时块内三角形预算偏向曲率高的块），按精确坐标焊回。约快 3×，**但 open3d 只“惩罚”边界折叠，不冻结边界顶点，块缝处会出现裂缝**（闭合曲面上也有边界边），因此不作默认，只用于预览/超大输入。
- 颜色：把原网格每个顶点的颜色平均到最近的新顶点（面积平均，避免走样），无输入的新顶点用最近曲面点的重心插值；法向在新网格上重算。

`evaluate_decimation(V0,F0,C0,V1,F1,C1)`：对称 chamfer / Hausdorff（p99、max，精确点到曲面）、法向偏差（新面采样点 vs 原曲面最近点的面法向）、颜色误差（同一采样点两网格插值颜色的灰度差）、三角形质量（半径比分位、细长比例）、边界长度比、非流形边数、曲率保留（6 个 1 m 方盒内稠密采样的 p99 比）。
LOD 限值（`lod_limits`，写入 JSON `within_limits`）：Hausdorff p99 ≤ [0.5, 1.5] 体素，法向偏差 p50 ≤ [15°, 20°]（lod1, lod2）。法向偏差在 1 cm 体素噪声网格上本身很大（噪声被平滑掉也算“偏差”），所以只作宽松限值。

各用途推荐（见 §6 的实测值）：网页预览 `mesh_lod2`（≈0.5 M，几十 MB）；导出/展示 `mesh_lod1`（≈2 M）；测量、3D 打印、几何比较用 `mesh_clean`（几何与原始一致，亚 0.1 mm 偏差）或原始 `mesh.ply`；`mesh_clean_recolor` 只在颜色一致性更重要时用。

## 5. `mesh_quality.json`（schema_version = 1）

```
schema, run_dir, params{…}, versions
input{mesh, bytes, vertices, triangles}
before{vertices,triangles,area_m2,bbox_m, holes{loops,boundary_edges,by_class{small|medium|large:{count,total_perimeter_m,area_est_m2_sum,fillable}},
       perimeter_hist_bins_m, perimeter_hist, large_kinds, largest[…]}, coverage{coverage_fraction,footprint_m2,…},
       floaters{components,floater_components,floater_triangles,floater_area_m2,isolated_vertices,spike_vertices,spike_metrics,…},
       breakage{nonmanifold_edges,nonmanifold_vertices,orientation_flipped_edges,degenerate_zero_area,sliver_q_lt,edge_length_mm,…topology_top_components}}
after{同 before}                                  # 清理后（回退时等于 before）
cleanup{applied, fallback_reason?, info{voxel_est_m,operations{dedup,weld,degenerate,nonmanifold,floaters,spikes,fill_holes,…},removed_area_fraction},
        verification{clean_to_orig,orig_to_clean_retained,chamfer_mm,hausdorff_p99_mm,checks{<name>:{value,limit,ok}},fill_faces,ok}}
lods{lod1|lod2:{file,triangles,vertices,target,bytes,decimation{method,seconds,rss_delta_mib,…},evaluation_vs_clean{…},within_limits,limits}}
texture{frames_used,frames_shift_rejected,shift_px,tile_spread_px_median,time_offset,photometric_error_grey,vertex_vs_image_error,vertex_colour_std,exposure_drift,grey_fill_vertices}  # 或 {skipped: 原因}
recolor{info,texture_after,file}                   # 仅 recolor=true
figures[], decisions[], files{}, seconds
```
`analyze()` 另有 `holes`、`floaters`、`breakage`、`coverage`、`map_floaters`、`map_freespace`、`texture`（含 `per_frame`）、`self_intersection_sample`、`figures`。带下划线的键只在内存里使用，不写入 JSON。

## 6. 重上色（可选，`recolor=true`）

`meshq_photo.recolor`：用 `stride`（默认 4）间隔的 RGB 帧，对每个顶点做视角加权（cos²入射角 × 帧清晰度 × 1/z × 边缘斜坡）加权平均，之后 `iters-1` 轮以 Huber 权重（尺度 12 灰度级）围绕上一轮估计重加权，抑制鬼影/错配的视角；`exposure_comp=true` 估计每帧每通道增益并补偿；`per_frame_shift=true` 对每帧估计相对上一轮渲染的 2-D 位移并在采样时修正。验证应在**留出帧**上做（不参与上色的帧），`mesh_quality.json: recolor.texture_after`。几何不变；产物是 `mesh_clean_recolor.ply`。耗时随帧数线性：每帧一次光线投射（≈0.4 s）+ 全部顶点投影。

## 7. 扩展与局限

- 新增诊断：在 `meshq_diag.py` 加函数返回 dict，在 `meshq.analyze_arrays` 里挂到报告；阈值放进 `DEFAULTS` 并在 §2 登记。新增清理步骤：在 `cleanup_arrays` 中按固定顺序添加，更新 `info["operations"]`，不要破坏 `orig_face`/`fill_mask` 的追踪（验证依赖它们）。
- 纹理一致性不是精度；没有真值时无法区分“位姿一致但错”和“正确”。位移回归只能发现随运动变化的错位（时间偏移），常数几何错位会被平均掉。
- 顶点颜色分辨率约等于体素（1 cm），比 RGB（半分辨率约 4 mm/像素）模糊；要真正提升纹理清晰度需要面片纹理图集（UV），不在本模块范围。
- 填洞只做几何上“合理的最小曲面”，不做曲率连续的补全；周长 >10 cm 的洞一律保持开放，大的真实未观测区域不可补。
- `tiled` 减面有块缝裂缝（见 §4）；`quadric` 对 >30 M 三角形的网格内存/时间需要重新评估。
- 自相交与法向朝向都是抽样检查；`overlay`/图使用 CPU 光线投射，不依赖 GL。
- 测试：`tests/test_p15_meshq.py`（本地，不提交）覆盖合成网格的洞/漂浮物/尖刺/退化/非流形、减面误差界、相位相关、回退、scale_test 端到端与原件哈希不变。
