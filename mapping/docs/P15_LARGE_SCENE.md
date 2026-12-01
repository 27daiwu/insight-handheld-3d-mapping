# P1.5 大场景融合：分块 TSDF 与显存预算

模块：`insight_mapping/p15/blocktsdf.py`（融合）、`budget.py`（显存模型 / 规划）、`bt_*.py`（辅助：帧缓存 `bt_frames`、网格缝合 `bt_mesh`、流式写盘 `bt_io`、NVML 计量 `bt_gpu`、实测脚本 `bt_membench`、验证工具 `bt_validate`、合成场景 `bt_synth`）。
P1.4 的 `p14/tsdf.py` 保持不变并被直接复用（`WeightedTSDF`、`weight_map`、`trunc_map`、`depth_colour`、`fill_missing_colour`）。

## 1. 要解决的问题

P1.4 的 `fuse_session` 把整个场景放在一个 `VoxelBlockGrid` 里：显存 ≈ 哈希容量 × 12.4 KB/block（先于剪枝分配）＋ 积分临时缓冲 ＋ 提取时的子网格拷贝。room_loop（14.5×12.5×4.3 m，10 mm）峰值 17.6 GB；超过预算时 `fuse_session` 会把体素放大 1.5/2/3 倍，精度下降。

分块方案：**体素大小不变**，场景被切成互不重叠的空间单元（unit），逐个单元积分、提取、释放显存；峰值显存由预算决定，与场景大小无关。

## 2. 算法

```
SessionFrames  ──►  每帧滤波深度 + 标定颜色 + 掩码，写入磁盘缓存（memmap，只算一次）
dry_pass       ──►  对每一帧用 compute_unique_block_coordinates 精确得到它会触及的体素块；全场景去重
plan           ──►  kd 划分（或规则网格）→ units；每个 unit：core 盒、region = core ± margin、需积分的帧、容量、预测峰值
for unit in units (按首帧时间排序):
    RegionTSDF（= p14.WeightedTSDF + 区域过滤）积分 unit.frames
    prune → 提取点云 → 提取网格 → 只保留 core 拥有的部分 → 落盘（npz）→ 释放显存
流式合并 ──►  map.ply / map.pcd 分块追加；mesh：全局连通分量过滤 + 接缝顶点合并 + 跨缝法线累加 → mesh.ply
```

### 2.1 单元与体素格点

* 单位是体素块（`block_resolution`=8 体素，10 mm 体素 = 8 cm）。所有单元边界都是块坐标整数，因此每个单元的体素格点与单体网格**完全一致**。
* core = 半开块盒 `[lo, hi)`，各单元 core 互不相交且覆盖全部活动块；region = core 向外扩 `margin` 块。
* `margin = ceil((0.05 + 2·voxel) / block_m)`（至少 1 块；10 mm 体素为 1 块）。依据：marching cubes / 法线差分需要 1 个体素邻域；缺色点的最近邻填色用 5 cm 半径（`fill_missing_colour`）。体素数据本身与 margin 无关（见 2.2）。
* 划分：默认对活动块做 kd 中位数切分，直到每个 unit 的 region 块数不超过预算允许值（`cap_blocks`）；`block_size_m` 给出时先铺规则网格，再对超限的格子继续切分。空单元不会产生（只对含活动块的盒子）。

### 2.2 积分与帧调度

* `RegionTSDF` 包装 `VoxelBlockGrid`：`compute_unique_block_coordinates` 只返回 region 盒内的块，其余调用透传。p14 的积分核（投影、截断、权重、颜色）**未改动**，每个体素在同一帧序下收到与单体网格完全相同的更新。
* 一个体素是否被某帧更新只取决于该块是否在该帧的 unique 块列表中，所以不需要“截断带宽度”的 margin。
* 帧选择：dry pass 为每帧存其触及的粗格（8×8×8 块）列表，unit 的帧列表 = 粗格与 region 盒相交的帧（保守超集，多出的帧在区域内没有块，积分直接跳过）。
* 帧缓存：每帧的滤波深度（uint16 mm，无损）、颜色（uint8）、颜色掩码保存在 `cache_dir`（room_loop ≈ 3.3 GiB，8 线程约 17 s 构建）。每个 unit 从缓存读取，不再重复解码/滤波/投影颜色。
* **GEMM 对齐（重要）**：cuBLAS 对小于约 5.5×10⁴ 列的矩阵乘选用不同的 kernel，投影深度在末位上会不同。`RegionTSDF` 把每次 `integrate` 调用的块数补齐到至少 400 块（重复块；重复体素用同一旧值更新，幂等），使所有调用走同一 kernel。结果：单元内体素与单体网格逐位相同（tsdf / weight / color / cw 最大差 0）。
* 积分临时缓冲：p14 的 `integrate` 对 8.8 k 块的帧需约 2.75 GiB 临时显存。`RegionTSDF(chunk=k)` 把一帧的块按坐标排序后分成 ≤ k 块的片，对同一帧调用多次 `integrate`（每个体素仍只被更新一次），临时显存按 k 缩小。默认 k = 3000（预算 ≥ 4.5 GiB）或 1500。

### 2.3 提取与归属

* 点：region 提取 → 单元内 `fill_missing_colour` → 仅保留 `floor(p / block_m)` 落在 core 内的点。半开区间 + 位逐位相同的点坐标保证每个点只被一个单元拥有。
* 三角形：region 提取 → `remove_degenerate_triangles` / `remove_duplicated_vertices`（与 p14 `clean_mesh` 同序）→ 颜色填充 → 按**重心**归属 core。marching cubes 的三角形落在单个格点立方体内，立方体不会跨块边界，所以归属唯一。

### 2.4 接缝（`bt_mesh.stitch_meshes`）

1. 接缝顶点：落在 core 盒面上（容差 1e-3 块）的顶点。相邻单元里同一顶点按互为最近邻、距离 ≤ `tol` 匹配（`tol = max(1e-3·voxel, 4·ulp(float32, 最大坐标))`），避免把相近的不同顶点链在一起；合并后用第一个单元的坐标。
2. 连通分量：单元内用 `cluster_connected_triangles`，跨单元通过共享的接缝边合并（scipy 连通分量）。分量三角形数 < `mesh_min_triangles` 的整体删除（p14 `clean_mesh` 语义，但对全局生效）。
3. 顶点法线：按面积加权累加所有相邻三角形（接缝顶点跨单元累加），与 `compute_vertex_normals` 一致。
4. 写盘：顶点由第一个拥有它的单元写出，面使用全局索引；PLY 结构与 p14 相同（double xyz/normal + uchar rgb，`list uchar uint`）。

### 2.5 流式写盘与内存

`bt_io` 的 PLY/PCD 写入器按块追加（总数在写第一个字节前已知），与 `o3d.io.write_*` 逐字节一致（有单元测试）。主机内存的上界约为：一个单元的网格 + 接缝表（顶点数 ≈ 接缝面面积 / 体素²，很小）。

## 3. 显存模型与规划（`budget.py`）

**统一单位（P1.7）**：本节所有数字 —— 预测、`budget_mib`/`gpu_budget_mib`、`Plan.predicted_peak_mib`、`auto_budget_mib`、报告里的 `gpu_peak_mib` —— 都是同一个量：**GPU 峰值 = 作业进程（树）nvidia-smi/NVML 按进程显存 `used_memory` 随时间的最大值**，含 CUDA context 与 Open3D 缓存池（`p15/gpupeak.py`）。融合代码自己的计量（p14 每 50 帧采样；p15 `GpuMeter` 从规划之后开始）只作次要字段 `gpu_peak_self_mib`，P1.6 的“预测偏低”正是把两种口径混用造成的（见 3.4）。

实测（RTX 4090，Open3D 0.20.0 CUDA，`bt_membench` + P1.7 重拟合）：

| 项 | 值 |
|---|---|
| CUDA context（空 / 稳态） | 460 MiB / ≈ 556 MiB（跑过 cuBLAS、marching cubes 之后）；失败后释放缓存池剩 ≈ 474 MiB |
| `VoxelBlockGrid`（tsdf, weight, color×3, cw；8³） | 每个哈希槽 12 361 B + 16 MiB（容量决定，不是活动块数） |
| 哈希扩容 | 容量翻倍，峰值 ≈ 3× 旧容量；`plan` 用 dry pass 的精确块数预分配 → 不扩容 |
| 积分临时缓冲（分块） | 每帧 k 块：k≤1500 约 0.30 MiB/块（含分配器碎片），更大的片约 0.36 MiB/块 |
| 提取临时缓冲 | 网格 7.6–10 KB / 存活块；点云 ≈ 0–0.75 KB / 存活块 |
| 剪枝存活率 | 0.41–0.68（取 0.5） |
| 分配器 | Open3D 缓存分配器不自动归还；单元之间 `gc.collect()` + `release_cache()`，没有逐单元增长 |

### 3.1a 分块（单元）模型

```
peak(unit) = unit_pad · ( ctx + cap·block_bytes + max( integrate(k), keep·blocks·mesh_bytes ) )      unit_pad = 1.05
cap = 1.04·active_blocks + 2000
```

`plan()` 以 `budget_mib`（P1.7：`headroom` 默认 0，安全边际在 `unit_pad`）为目标，二分得到允许的最大 region 块数（上限 `max_region_blocks`=150 000：Open3D CUDA marching cubes 在约 5×10⁵ 块失败，p14 在 20 万块分片），再切分；`Plan.predicted_peak_mib` 还含规划阶段（`plan_phase_mib` ≈ ctx + 0.001·N MiB）。预算低于“CUDA context + 一帧积分临时缓冲”时 `Plan.warnings` 报警；体素**永远不变**（`allow_coarser_voxel` 只在报告中写出最后手段的说明，不会自动执行）。

### 3.1b 单体模型（P1.7 重新拟合）

P1.4 `fuse_session` 的积分临时缓冲被缓存池长期占用、提取时再叠加子网格，实测峰值不是单帧最大块数的函数（wall_test 与 scale_test 同一相机、同一块数却相差 2–3 倍：池的碎片取决于帧序列的块数变化），所以用**每帧平均块数 f̄**（决策 dry pass 即可得到）与场景块数 N：

```
peak(mono) = 1.10 · ( ctx + grid(1.2·N + 2000) + 0.3264·f̄ + 0.01464·N )         ctx = 556 MiB
```

系数由 12 个实测点（3 个小会话 × 多个体素 + room_loop 17.6 GB）的 **LP 包络**得到（约束：预测 ≥ 实测，目标：总过预测最小），再乘 `mono_margin=1.10`。**安全规则**：已知全部测量上 predicted ≥ measured；留一法（每次去掉一个点重新拟合）最坏欠预测 −8.0 %，1.10 的边际使所有留一预测也 ≥ 实测（`tests/test_p17_backend.py`）。

### 3.4 预测 vs 实测（per-pid GPU 峰值，MiB）

`budget.fit_report()` / `budget.MONO_MEASUREMENTS` 保存了证据表；下表为 P1.7 实测（`work/p17/reports/M/measure/*`，本地不提交），“旧”= P1.5/P1.6 模型（单体用采样的每帧最大块数）：

| 场景（体素） | 路径 | 实测 | 旧预测（误差） | 新预测（误差） |
|---|---|---|---|---|
| wall_test 20 mm | 单体 | 570 | 891 (+56 %) | 822 (+44 %) |
| wall_test 15 mm | 单体 | 666 | 1153 (+73 %) | 983 (+48 %) |
| wall_test 10 mm | 单体 | 954 | 2053 (+115 %) | 1550 (+62 %) |
| wall_test 7 mm | 单体 | 1690 | 3860 (+128 %) | 2671 (+58 %) |
| wall_test 5 mm | 单体 | 3290 | 7204 (+119 %) | 4894 (+49 %) |
| scale_test 20 mm | 单体 | 1562 | 2008 (+29 %) | 1851 (+19 %) |
| scale_test 15 mm | 单体 | 2714 | 3240 (+19 %) | 2990 (+10 %) |
| scale_test 12.5 mm | 单体 | 3482 | 4634 (+33 %) | 4246 (+22 %) |
| scale_test 10 mm | 单体 | 5562 | 2328（P1.6 报告，**−58 %**，该次 `frame_blocks_max` 缺失）/ 7278 (+31 %)（补上块数后） | 6693 (+20 %) |
| test_object_pc 15 mm | 单体 | 1402 | 1940 (+38 %) | 1589 (+13 %) |
| test_object_pc 10 mm | 单体 | 2810 | 3950 (+41 %) | 3096 (+10 %) |
| room_loop 10 mm（P1.4 单体） | 单体 | 17626 | 20108 (+14 %) | 21831 (+24 %) |

分块路径（单元模型；“旧”= 未加 `unit_pad`、含 p14 规划 pass 的 P1.6 实测）见 `work/p17/reports/M/REPORT.md` 的第二张表；room_loop 分块 per-pid 实测：旧 4940（含 p14 `plan_allocation` 决策 pass 的哈希扩容峰值，预测 3406 → **−31 %**）→ 新 3046（决策 pass 改为 HashSet 轻量 dry pass，预测 3406，+11.8 %）。

结论：P1.6 的“单体预测偏低”是 **fb_max 缺失 + 口径混用**，不是模型系数问题：补上块数后旧模型已偏保守；新模型把过预测从最高 +128 % 压到 ≤ +62 %（平面特写会话的碎片行为不同，包络模型保持保守）。仍然保守（过预测）的方向是安全的：auto 路径只会多走分块（体素不变，时间约 1.7–2.5×）。

### 3.1 用法

```python
from insight_mapping.p15 import budget, blocktsdf
from insight_mapping.p14 import tsdf

cfg = tsdf.TSDFConfig()                       # 与 P1.4 相同
# 1) 直接融合（等价于 p14 fuse_session，输出文件与报告键相同，另有 report["blocks"]）
rep = blocktsdf.fuse_session_blocks(ex, traj_csv, out_dir, cfg, block_size_m=None, budget_mib=None,
                                    cache_dir="<持久目录>", keep_cache=True)
# 2) fusion_mode=auto：单体网格是否放得下？
use_blocks, info = blocktsdf.should_use_blocks(ex, traj_csv, cfg, budget_mib, cache_dir="<同一目录>")
# 3) 只做规划
src = SessionFrames(ex, traj_csv, cfg, cache_dir=...)       # p15.bt_frames
p = budget.plan(src, cfg, budget_mib); print(p.summary())
```

命令行：`python -m insight_mapping.p15.blocktsdf <work> <trajectory.csv> <out> [--budget-mib N] [--block-size M] [--cache-dir D]`；重新标定显存模型：`flock /tmp/p15_gpu.lock python -m insight_mapping.p15.bt_membench --cache <cache> --session room_loop --out membench.json`，再用 `MemModel.from_json`。

### 3.2 参数与默认值

| 参数 | 默认 | 说明 |
|---|---|---|
| `budget_mib` | 空闲显存 − 1.5 GiB，上限 12 GiB，下限 2.5 GiB | 本进程显存峰值的预算（含 CUDA context） |
| `block_size_m` | None | None = 按预算自动 kd 划分；给定 = 规则网格单元边长（取整到块） |
| `margin` | 自动（1 块 @10 mm） | 见 2.1 |
| `headroom` | 0.05 | 规划目标 = 预算 × 0.95 |
| `max_region_blocks` | 150 000 | 单个 unit 的 region 块数上限 |
| `int_chunk_blocks` | 3000（≥4.5 GiB）/ 1500 | 积分分片；越小越省显存、积分越慢（k=3000 约 1.4×，1500 约 1.9×，750 约 2.8×，相对不分片） |
| `RegionTSDF.PAD_BLOCKS` | 400 | 每次积分调用的最小块数（GEMM 对齐） |
| `cache_dir` | `out_dir/bt_cache`（运行后删除） | 每帧滤波深度 / 颜色缓存；给持久目录可跨运行复用 |

### 3.3 如何选预算

1. 查看规划：`plan(...).summary()`（单元数、`predicted_peak_mib`、`monolithic_mib`、`frame_visits_per_frame`）。
2. 预算 ≥ 约 3.5 GiB 时单元已经接近 `max_region_blocks`，更大的预算不会再减少单元数；只有预算很小（< 2.5 GiB）才会出现很多单元、每帧被积分多次（时间 ≈ 帧访问次数 × 单帧积分成本）。
3. 与别的任务共用 GPU 时，预算 = 空闲显存 − 1.5 GiB（`auto_budget_mib`），不要超过 12 GiB。
4. 预算过小时的代价主要是时间（帧访问次数、`int_chunk_blocks` 变小），不是精度。

## 4. 输出与报告

输出：`map.ply`、`map.pcd`、`mesh.ply`、`fuse_report.json`；报告键与 `p14.tsdf.fuse_session` 相同（`config`、`voxel_used`、`alloc_plan`、`frames_*`、`points`、`mesh_*`、`active_blocks`、`pruned_blocks`、`gpu_mem_this_process_mib_peak`、`peak_rss_mib`、`timings_s`、`fps` …），另有 `blocks`：单元数、预算、预测峰值、实测峰值、单体预测、每单元记录（帧数、块数、容量、各阶段显存峰值、耗时）、网格缝合统计、帧缓存信息。`timings_s` 增加 `frame_cache_s`、`write_s`、`units_total_s`（`load_filter_s` 含帧缓存构建）。

## 5. 限制与未支持项

* 结果与单体网格统计上相同、点云与网格三角形几乎逐点相同。已知差异：接缝顶点的容差合并；p14 单体路径自身的分片提取（> 20 万块时按重心切片）在其切面处有微小伪影；room_loop 上块融合网格比单体多约 100 个三角形、约 100 条非流形边（每 10⁶ 条边约 6 条），原因未确定，不影响厚度/双层面等指标，也没有接缝裂缝（边界边数一致）。
* **未支持 / 未实现**：按深度分级的体素策略（近处 10 mm、远处更粗）；`cfg.split_half`；自动放大体素（`allow_coarser_voxel` 只在 `Plan.warnings` 里写出最后手段，不执行）；无 GPU 的 CPU 回退；磁盘流式哈希（out-of-core）。
* 世界坐标很大时（> 数百米）Open3D 的 float32 顶点坐标分辨率下降（250 m 处约 15 µm），接缝容差随之放宽；上千米的场景应先平移到场景中心附近。
* 提取要求一个 unit 的 region 块数 ≤ 约 20 万（Open3D CUDA marching cubes 限制），所以 `max_region_blocks` 不能随预算无限放大。
* 轨迹漂移/回环闭合误差是轨迹问题，不是 TSDF 问题；分块融合不改变它。
* 帧缓存约 2 MB/帧磁盘（room_loop 3.3 GiB）；dry pass 在主机保存全部活动块键（16 B/块），千万级块的场景需要数百 MB 主机内存。
* 预测峰值与实测的偏差见 §3.4（P1.7：分块 `unit_pad`=1.05 后全部已知实测 predicted ≥ measured；单体 +10 … +62 %，room_loop +24 %）；共享 GPU 上还应给其他用户留余量；换 GPU 或 Open3D 版本后需用 `bt_membench` / `work/p17/reports/M/run_measure.sh` 重新标定并更新 `MONO_MEASUREMENTS`。
* 预算低于 ≈ 1.2 GiB（CUDA context + 一帧积分临时缓冲）时无法满足，`Plan.warnings` 会报警。
