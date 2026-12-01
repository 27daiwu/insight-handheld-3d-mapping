# P1.5 绝对精度评估（absolute accuracy）— 维护文档

模块：`insight_mapping/p15/absacc.py`（CLI 与入口）、`abs_ref.py`（参考文件与校验）、`abs_scale.py`（尺度）、`abs_board.py`（标靶检测、PnP、不确定度蒙特卡洛、合成渲染）、`abs_depth.py`（深度评估、理论曲线）、`abs_fid.py`（由标靶得到地图尺度）、`abs_selfcheck.py`（自洽指标）、`abs_report.py`（报告）；P1.6 新增 `abs_sheet.py`（回溯测量表 `retro-sheet` / 导入 `retro-import` / 打印标记页 `marker-sheet`）、`abs_sheetviz.py`（表中的带编号图）、`abs_run.py`（`evaluate_run`，控制台用）。
参考文件模板：`config/p15_reference_template.yaml`（完整）、`config/p16_reference_simple.yaml` + `config/p16_record_form.csv`（简易）。采集要求按两档拆分：[索引 P15_NEXT_CAPTURE_REQUIREMENTS.md](P15_NEXT_CAPTURE_REQUIREMENTS.md) → [简易方案 P16_CAPTURE_SIMPLE.md](P16_CAPTURE_SIMPLE.md)（卷尺 + 激光 + 打印标记页，≤ 30 分钟）与 [完整计量方案 P16_CAPTURE_FULL.md](P16_CAPTURE_FULL.md)。

**现状：没有任何真实参考；三组真机数据的绝对精度全部是 NOT EVALUATED，等待下一轮真机采集（或对仍保持原样的场景做回溯实测，第 10 节）。本文件和工具里出现的所有数字都是规则、预算或合成验证，不是真机精度。**
运行环境：CPU，numpy 1.21，OpenCV 4.5.4（只有旧版 aruco API，`abs_board` 同时兼容 ≥ 4.7）。

---

## 1. 核心规则

**自洽指标永远不是绝对精度。** 回环误差、平面厚度、split-half、revisit、VIO 与视觉的尺度比、原生深度与 SGBM 的差，都只比较系统与自身（或与同一组传感器/同一份标定得到的另一个估计）。整张地图统一缩放后，这些指标几乎不变，所以它们看不到尺度误差（`abs_selfcheck.ablation_uniform_scale` 与测试 `test_ablation_*` 演示了这一点）。

没有满足条件的独立参考时，工具必须输出 **NOT EVALUATED – no independent reference**，不能输出任何"精度"数字。满足条件 = 等级 A/B 且带 1σ 不确定度。

### 证据等级

| 等级 | 含义 | 可以声称什么 |
|---|---|---|
| A | 可溯源的独立参考：激光测距仪、校准卷尺/钢尺、测量靶点、实测打印尺寸的标靶板、全站仪、外部动捕；带 1σ | 绝对精度 |
| B | 用户用卷尺实测的已知物体或建筑尺寸，1σ ≤ 1 % | 绝对精度（不确定度更大） |
| C | 传感器之间/方法之间的一致性（SGBM 对原生深度、VIO 对视觉、回环、平面厚度、理论曲线） | 只能叫"自洽"（consistency only） |
| D | 用户估计、记忆、标称值 | 拒收，不计算任何误差 |

### 自动校验与降级（`abs_ref.validate_item`）

1. 等级不是 A/B/C/D、类型未知、缺实测值：不可用。
2. **缺 1σ 不确定度或 ≤ 0：拒收。**
3. 等级 D：拒收；等级 C：不是绝对参考。
4. 仪器或备注写成估计（`about 3 m`、`约`、`大概`、`~3`、`左右`、`estimate`、`标称`、`standard door` 等）：强制降为 D。写了 A/B 但没有仪器名也降为 D。
5. 太粗：A 要求 u ≤ 0.3 %·值（或 ≤ 2 mm），否则降为 B；仪器名不是可溯源类型（激光、钢卷尺、全站仪、动捕、测量靶点、标靶板等）也降为 B；B 要求 u ≤ 1 %·值，否则降为 C（不可用）。
6. 降级和拒收的原因保留在 `problems`，报告里原样列出。
7. （P1.6 增加，只加严）条目里 `scene_unchanged` 为 否/false（场景在采集后变动过）：强制 D 级。回溯导入还要求该栏明确为“是”，否则拒收。

---

## 2. 参考文件模式

YAML 或 JSON，字段见 `config/p15_reference_template.yaml`（含逐字段注释）。要点：

- 顶层：`dataset_id`、`operator`、`instruments`（登记簿）、`camera_calibration`、`items`。
- 条目公共字段：`id`、`type`、`value`（米）、`u`（1σ，米）、`grade`、`instrument`、`by`、`when`、`notes`，类型相关字段放在条目顶层或 `params`。
- 类型：
  - `distance_points`：地图中两点的实测距离。端点用 `a`/`b`（地图坐标）或 `measurement_id`（控制台 `measurements.json` 的条目）。
  - `scale_bar`、`known_object`：同上，语义不同（比例杆、卷尺实测的物体尺寸）。
  - `plane_distance`：静止站位上激光测得的传感器到墙距离。`t0_ns`/`t1_ns`（相机时钟 header.stamp）、`sensor_offset_m` 与 `sensor_offset_u_m`（IR 左光心位于激光起算面之后多远）、`aim_deg_u`（对准误差）、`roi`。参考深度 z_ref = value + sensor_offset_m。
  - `fiducial_board`：`params.dictionary`（如 `DICT_4X4_50`，或 `CHECKERBOARD` 加 `pattern`、`square_m`）、`marker_id`、`size_m`（**实测**边长）、`size_u_m`、`flatness_u_m`。
  - `trajectory_length`：沿路径起止 `t0_ns`/`t1_ns` 的位移。比较的是**起终点位移**，不是路径长度，且不是地图量测。
  - `closed_loop_known_return`：起点终点位置相同，`value: 0`，`u` 为标记误差。**只检验漂移，对尺度没有信息。**

命令：`absacc template`（输出模板）、`absacc check-reference FILE`（校验，退出码 0 表示有可用于绝对评估的条目）。

---

## 3. 控制台测量如何接入

控制台（A1/A2）把两点测量写入 `runs/<run_id>/measurements.json`：
`[{id, a:[x,y,z], b:[x,y,z], distance_m, label, reference_m?, reference_source?, ...}]`，坐标是 VIO 世界系（z 向上，米，与 `map.ply` 相同）。

工具用 `abs_ref.items_from_measurements` 转换：只处理带 `reference_m` 的条目；`reference_source` 必须能解析出仪器、不确定度和等级，格式：

```
"<仪器>; ±<数值> <mm|cm|m>; grade=<A|B>"       例：laser Bosch GLM50; ±2 mm; grade=A
```
也可以是对象 `{instrument, u_mm | u_m | u_rel, grade}`。`null`、`estimate`、没有不确定度、没有等级的条目都被当作 D 并拒收（报告里列出原因）。条目可以与参考文件的条目合并：`absacc scale --reference ref.yaml --measurements measurements.json --map map.ply`。

P1.6 起控制台测量还带 `pick_source`（`original_mesh` / `original_points` / `lod_unrefined`）、`pick_error_bound_m`（LOD 近似点选的误差界）、`a_input`/`b_input`（原始点击）；`evaluate_run`（第 11 节）据此给点选加权。参考条目通过 `measurement_id` 或与条目 id 相同的测量标签（label）关联到控制台测量。

---

## 4. 尺度评估（`abs_scale.evaluate_scale`）

### 4.1 模型

对第 i 条基线：地图长度 d_i（两个选取点的距离），参考长度 L_i（1σ 为 u_i）。

- 比值 r_i = d_i / L_i（> 1 表示地图偏大）；对地图应乘的校正系数 s = 1/r。
- 选取不确定度：单个端点 σ_pt² = (体素/√12)² + σ_surf² + σ_click²，其中 σ_surf 是该点附近 5 cm 球内稳健平面拟合的残差（MAD），σ_click 默认取一个体素（至少 5 mm）；没有地图点时用默认 12 mm。长度的选取不确定度 σ_d = √(σ_a² + σ_b²)（各向同性，偏保守）。
- 单条相对不确定度 u_rel,i² = (u_i/L_i)² + (σ_d/d_i)²。残差：毫米 (d−L)、百分比 (r−1)、z 值 (d−L)/(L·u_rel)。
- 相对不确定度 > 5 % 的条目为无信息量，不计入 n。

### 4.2 汇总

- Huber IRLS 逆方差加权平均 r̂（c = 1.5）；统计不确定度 u_stat = (Σ 1/u_rel²)^(-1/2)。
- 条目之间不一致时按 Birge 比 √(χ²/dof)（≥ 1）放大不确定度；各条目可以带共同的系统部分 `u_sys_rel`（完全相关，线性加入）。
- 置信区间：Student-t，自由度 n−1（n = 1 时用正态），默认 95 %。
- 各向异性：按水平轴/垂直（|u_z| > 0.8）把条目分组，比较条目数最多的两组的加权尺度，|z| > 2.5 标记 suspected；只有一个方向组时写"不可评估"。
- 长度依赖：n ≥ 3 且长度比 ≥ 1.5 时拟合 d = 偏移 + 斜率·L，区分常数偏移（选点偏差）和比例误差。

### 4.3 结论等级（统计诚实性规则）

| 等级 | 条件 | 能说什么 |
|---|---|---|
| NOT_EVALUATED | 没有可用的 A/B 长度条目 | 只写 NOT EVALUATED 与缺什么 |
| INDICATIVE | 信息量足够的条目只有 1–2 条，或所有条目沿同一方向（夹角 < 30°），或只有轨迹条目 | 只给条目级比较（"条目 X 与参考相差 …"），**不给全图结论** |
| EVALUATED | ≥ 3 条有信息量的条目、≥ 2 个方向（相差 ≥ 30°） | 给出尺度误差、1σ、95 % CI，并对目标（默认 ±0.5 %）判 PASS / FAIL / INCONCLUSIVE（CI 完全在目标内为 PASS，完全在目标外为 FAIL，跨越为 INCONCLUSIVE） |

规划用的 `absacc budget` / `abs_scale.required_items` 使用同一套传播：给定目标、长度、参考不确定度、选取 σ，算出使 CI 半宽 ≤ 目标/2 所需的条数。

### 4.4 由标靶得到地图尺度（`abs_fid.fiducial_map_scale`）

标靶的打印尺寸是真值。它在地图里的尺寸这样得到：取检测到的角点像素，用标定内参和建图所用的轨迹位姿得到射线，与**地图自身**在标靶处的平面（地图点的稳健平面拟合）求交，得到角点的地图坐标，再计算边长。PnP 只用于定位，不参与量测。结果表示成 `scale_bar` 条目（水平边、垂直边各一条），端点和自带的地图侧不确定度（帧间散布 ⊕ 平面位置不确定度）由 `params.sigma_d_m` 传给 `evaluate_scale`。一块标靶只代表一个位置，所以单独使用时最多是 INDICATIVE。

---

### 4.5 地图点选噪声的实测估计（单一来源，采集文档引用此处）

P1.4 三张真实地图（10 mm 体素）上，用工具的选取模型估计：局部表面噪声 σ_surf 中位 1.3–7.0 mm（p90 4–16 mm）；与体素量化（10 mm/√12）和点击误差（一个体素）合成后，**单端点选取 σ ≈ 10–13 mm（p90 约 18 mm）**，两个端点的长度不确定度约 17 mm。这是模型估计，不是实测的点选重复性；`absacc budget --pick-mm` 的默认值 12 mm 来自这里。P1.6 的精确点选（`pick_source=original_mesh`）去掉了 LOD 显示误差，但点击误差与表面噪声仍在，所以这个数不变。

规划辅助：`absacc budget [--target-pct] [--u-ref-mm] [--pick-mm]` 给出达到目标所需的条数；`absacc budget --set 4,3,2.5,...` 给出**这一组基线长度**的期望 95 % CI 半宽（规划数，不含任何地图数据）。

---

## 5. 深度精度评估（`abs_depth` + `abs_board`）

比较量：残差 = z_原生 − z_参考（正值 = 深度偏远）。原生深度图在左 IR 相机坐标系（`depth_info` 沿用 `left_info`）。

### 5.1 标靶板模式

1. 在 IR 左图（**与深度同一坐标系，无需外参**，推荐）或 RGB 图（需 TF 外参与时间对齐）中检测标靶：ArUco/AprilTag 用 `cv2.aruco`（4.5 与 4.7+ 两种 API，自适应阈值窗口调大以适应大板），随后用**自编的外框边缘拟合**（沿四条边的法向剖面取 50 % 过渡位置，鲁棒直线拟合再求交）替代角点检测器的亚像素结果：在合成渲染上，OpenCV 的亚像素角点系统性地偏向内侧 0.1–0.25 px，边缘拟合在 ≤ 1.5 m 处偏差接近 0；板在图像里太小（外框线宽 < 2.5 px）时自动回退到角点结果，不确定度预算里保留 0.15 px 的探测器系统偏差项。棋盘格用 `findChessboardCornersSB`。
2. PnP：标靶用 `SOLVEPNP_IPPE_SQUARE`，比较两个解的重投影误差，二义性大（比值 > 0.5）的帧丢弃；其余用 LM 精化；重投影 RMS > 1 px 的帧丢弃。
3. 参考深度：标靶平面与每个像素射线求交得到 z_true(u,v)；比较区域是标靶外框投影内缩若干像素（默认约 6 % 边长，至少 3 px）。
4. RGB 模式的时间对齐：对相邻 RGB 检测的位姿做线性/slerp 插值到深度帧 stamp（前后两帧间隔 ≤ 80 ms），标靶速度 > 0.5 m/s 的帧丢弃；位姿经 `inv(T_rgb←depth)` 转到深度坐标系，外参不确定度（默认 2 mm、0.2°）进入预算。
5. 统计：每帧的偏差（均值）、RMS、MAD、有效像素比例、板面法向与深度平面拟合法向的夹角；按参考距离分档（0.3–0.5–0.75–1–1.5–2–2.5–3–4 m）、按图像半径、按入射角分表。
6. 站位：同一（距离、入射角）簇的帧归为一个站位；档位的统计不确定度用站位间散布/√站位数；只有一个站位时只能用站位内帧间散布，报告里明确写出"空间与系统性重复性没有被采样"。
7. 不确定度预算（`abs_board.mc_budget`，蒙特卡洛，分项和合成）：
   - 打印尺寸 `size_u_m`（系统项）；
   - 角点定位 σ（随机项，默认 0.25 px 标签 / 0.15 px 棋盘格）；
   - 探测器角点系统偏差（默认 0.15 px，系统项）；
   - 内参：f 相对 0.2 %、主点 0.5 px（**假设值，不是实测**，系统项）；
   - RGB↔深度外参（仅 RGB 模式）；
   - 板面平整度 `flatness_u_m`。
   总不确定度 = 站位统计项 ⊕ 参考项（随机项除以 √站位数，系统项保留）。
8. 输出：每档的偏差、1σ、95 % 区间、占 z 的百分比、RMS、MAD、各项分量、"隐含视差偏置"（偏差·f·B / z²，px），以及是否显著（|偏差| > 1.96·u_total）。

### 5.2 激光平面距离模式

对静止站位的一批深度帧，在 ROI（默认图像中央 30 %）做稳健平面拟合，在激光光斑像素（默认主点）取平面深度，与 z_ref = L + 偏置比较。预算：激光 u、偏置 u、对准误差 z·tanθ·δ（θ 为墙倾角、δ 为对准 1σ）、帧间统计项。只有一个站位，所以状态是 INDICATIVE。

### 5.3 理论曲线（等级 C）

`theory_depth_error`：σ_z = z²·σ_d/(f·B)；视差偏置 δ 导致 z·(1/(1−δ·z/(f·B)) − 1)；标定 f、B 的相对误差造成的比例项。仅为几何预期，**不是任何设备的测量**，图上标注 "THEORETICAL EXPECTATION ONLY"。

---

## 6. 自洽指标（`abs_selfcheck.selfcheck`）

读取 `mapping_report.json`（P1.4 的 `mapit` 或 P1.5 的 pipeline 输出），列出：VIO 与视觉尺度比、回环交叉验证误差、轨迹起终点距离、平面厚度（MAD/p90）、双层面比例、主平面残差、覆盖保留率、曲率；可选地重新计算原生深度与 SGBM（同一对 IR 图、同一份标定）的视差偏差。每个数字都标 `grade C (consistency only)`，并写明"整体缩放对它的影响"。用户口述作为 `--user-remark` 传入，标 D 并拒收（只在备注里给出系统自身的轨迹位移作为背景，不算误差）。

---

## 7. 报告（`absacc report`）与措辞规则

输出 `absacc_report.md/.json/.html`。章节固定：1 结论；2 证据等级表；3 绝对精度（有 A/B 参考才有数字，否则只有 **NOT EVALUATED – no independent reference** 和缺失清单；被拒收的条目和原因）；4 不确定度声明；5 自洽指标（非绝对精度）；6 理论误差预算；7 措辞规则。

措辞规则（代码强制）：

- **W1**：绝对精度章节永远存在；没有 A/B 参考就是粗体 NOT EVALUATED，绝对数字不得出现在别处。
- **W2**：自洽指标全部标 grade C。自洽章节里不得出现 accuracy / accurate / absolute error / 精度 / 绝对误差等词（除非是否定形式：not、NOT、非、无……）。`abs_report.lint_wording` 检查，违反则 `build_report` 抛出 `ValueError`。
- **W3**：绝对结论必须带样本数、等级、1σ 与 95 % CI、参考覆盖范围（长度、方向、距离）以及结论等级（INDICATIVE / EVALUATED）；INDICATIVE 只能说"条目 X 与参考相差 …"，不能说"地图 …"。
- **W4**：D 级言论只列出，标注拒收，不计算误差。

---

## 8. CLI

```
python -m insight_mapping.p15.absacc template [--out FILE]
python -m insight_mapping.p15.absacc check-reference REF.yaml [--json]
python -m insight_mapping.p15.absacc scale --reference REF.yaml [--measurements M.json] [--map map.ply] [--trajectory trajectory.csv] [--work WORK] [--voxel 0.01] [--target-pct 0.5] [--out DIR]
python -m insight_mapping.p15.absacc depth --reference REF.yaml --work WORK [--item ID] [--source ir|rgb] [--stride N] [--max-frames N] [--out DIR]
python -m insight_mapping.p15.absacc selfcheck --result-dir DIR [--work WORK] [--user-remark TEXT ...] [--compute-quality] [--out DIR]
python -m insight_mapping.p15.absacc report --dataset ID [--reference REF] [--measurements M.json] [--result-dir DIR] [--work WORK] [--map map.ply] [--trajectory traj.csv] [--user-remark TEXT ...] --out DIR [--format md,json,html]
python -m insight_mapping.p15.absacc budget [--target-pct 0.5] [--u-ref-mm 2] [--pick-mm 12] [--set 4,3,2.5,...]
python -m insight_mapping.p15.absacc retro-sheet <run_dir> [--out sheet_dir]                    # 空白回溯测量表（第 10 节）
python -m insight_mapping.p15.absacc retro-import <filled.csv|yaml> <run_dir> [--sheet DIR] [--out reference.yaml] [--link-tol 0.15]
python -m insight_mapping.p15.absacc evaluate-run <run_dir> [--reference REF] [--exclude-unrefined] [--target-pct 0.5] [--json] [--out FILE]   # 第 11 节
python -m insight_mapping.p15.absacc marker-sheet [--paper A4|A3] [--ids 0,1,2,3] --out DIR   # 可打印的 ArUco 标记页（简易方案）
```

`WORK` 是 P1.4/P1.5 的缓存目录（含 `extracted/`），在仓库根的 `mapping/` 下以 `PYTHONPATH=$PWD` 运行。缺少参考不是错误：绝对类命令打印 NOT EVALUATED，退出码 0；`check-reference` 在没有可用于绝对评估的条目时退出码为 1。

---

## 9. 已知局限

- 内参不确定度（f 0.2 %、主点 0.5 px）和探测器偏差是**假设值**；真正的内参不确定度需要标定协方差，目前没有。
- 选取噪声假设各向同性，对掠射表面偏保守；各端点之间相互独立。
- 站位少于 3 个时，档位的统计项不含空间系统性，报告会说明。
- 标靶深度比较只用 IR 左图或 RGB 图中检测到的标靶；强烈的 IR 投射图案或反光会影响深度，不影响参考。
- RGB 模式的时间补偿假设位姿在相邻 RGB 帧之间线性变化。
- 由标靶得到的地图尺度只对一个位置有效；要判断整图尺度，需要覆盖多个方向的基线（INDICATIVE → EVALUATED 的规则）。
- 轨迹长度条目比较的是位移，不是路径长度；`closed_loop_known_return` 对尺度没有信息。
- `measurements.json` 的 `reference_source` 约定需要控制台和采集端遵守，否则条目被当作 D 拒收。
- 测试在 `tests/test_p15_absacc.py`（本地，不提交）：合成标靶渲染、尺度/偏差恢复与置信区间覆盖率、参考校验的拒收、整体缩放 0.97 的对照实验（自洽指标看不见，参考检查能看见）、报告措辞规则。
- P1.6：回溯候选来自地图自己的平面/边缘拟合，端点不是“被人看见的物理点”；候选的 `sigma_d_m` 是按平面起伏估计的，不是实测。表里每个候选共享的平面（同一对墙、同一地面）不是统计独立的，所以工具每对墙只保留一个候选；不同的墙对仍可能共享系统性（比如整体尺度），这正是要测的量。
- P1.6：真实三个 run 上能找到的候选很有限（见第 10 节）：wall_test 只有一面白墙，没有可量的候选；scale_test 没有成对墙面，只有货架/桌面与高度；room_loop 有成对墙面和地面—天花板高度。候选的存在不等于参考的存在。

---

## 10. 回溯参照已有会话（retro-referencing）

**前提：场景自采集以来没有变动。** 变了就不能量；估计值不算。没有真实读数之前，一切都是 NOT EVALUATED。

流程：

1. `absacc retro-sheet <run_dir> --out <sheet_dir>`：从 `map.ply`（原始点云，不改）里找可量的候选：地面—天花板高度、桌面/台面高度、成对墙面的垂直距离（平面拟合，两面墙互相朝向、不隔墙）、墙角到墙角（平面交线，若有）、桌面/架板的长短边（最小外接矩形）、规则地砖的格线间距（若检测到周期纹理）。输出 `measurement_sheet.html`（可打印，内嵌带编号的俯视/斜视/侧视图和逐项详图）、`measurement_sheet.csv`、`candidates.json`、`README_NOT_EVALUATED.txt`、`img/`。**表里没有地图长度（HTML/CSV/JSON 都不含）**，所有“实测值/不确定度/仪器/日期/测量人”都是空白；每个候选的 A/B 坐标是 VIO 世界系（z 向上，米）里的位置提示，供在控制台找点。`candidates.json` 里的 `sigma_d_m` 是按平面起伏估计的地图侧不确定度，供导入使用，不是实测。
2. 用激光/钢卷尺量真实世界，填 `measured_value`（`unit` 指定单位，默认 mm）、**`u_1sigma_mm`（永远是毫米）**、`instrument`、`measured_date`、`measurer`、`scene_unchanged`（必须明确填“是”），可选 `reading_1..3`、`console_measurement_id`。
3. `absacc retro-import <filled.csv|yaml> <run_dir>`：按 `abs_ref.validate_item` 的规则校验（估计字样、缺 u、过粗、场景变动 → D/C 拒收；u < 0.5 mm 视为单位写错而拒收；仪器不可溯源 → B），写 `run_dir/reference.yaml`（拒收的条目也保留，带原因）。关联控制台测量：①`console_measurement_id`；②测量标签 == 条目 id；③端点邻近（候选 A/B 与测量两端点都在 15 cm 内，不分顺序）。`table_edge` 候选必须关联到控制台里用户自己点的点（边缘由人确认）；平面/高度类未关联时使用工具的候选端点（`endpoint_source=tool_candidate`，`sigma_d_m` 取平面估计，仍按同一套尺度规则评估）。
4. `absacc evaluate-run <run_dir>`：出结论（第 11 节）。

限制：控制台测量必须是 P1.6 之后在原始几何上点的（带 `pick_source`）；旧测量没有 `pick_source`，按 LOD 未知误差处理（被降权/排除）。回溯只能给 INDICATIVE/EVALUATED 的尺度结论，不能给深度精度。

---

## 11. `evaluate_run`（控制台 `GET /api/runs/<run>/accuracy` 的后端）

`absacc.evaluate_run(run_dir, references=None, *, unrefined="downweight"|"exclude", unknown_bound_m=0.03, unrefined_max_bound_m=0.05, target_pct=0.5, voxel=None, use_map=True, sessions_root=None, verify_checksum=True) -> dict`。读 `run_dir/measurements.json` 和 `run_dir/reference.yaml`（或传入的路径/字典/条目列表；都没有时回退到会话的采集端参考，见第 13 节），**评估规则不变**（`abs_scale.evaluate_scale`），只做：

| 点选来源 `pick_source` | 处理 |
|---|---|
| `original_mesh` / `original_points` | 全权重，选取噪声 = 体素/√12 ⊕ 局部表面噪声 ⊕ 点击 |
| `lod_unrefined` | 标记 `lod_unrefined`；`pick_error_bound_m` 按每个端点以 1σ 并入选取不确定度（降权）；误差界 > `unrefined_max_bound_m` 或 `unrefined="exclude"` → 排除并列出原因 |
| 缺失（旧测量） | 标记 `pick_source_unknown`，按 `unknown_bound_m` 处理（同 LOD） |

加严：EVALUATED 需要 ≥ 3 个信息量足够且**不依赖 LOD 点选**的条目，否则降为 INDICATIVE（`downgrade_note`）。

返回：`level`（NOT_EVALUATED / INDICATIVE / EVALUATED）、`grade_statement`、`statement`、`aggregate`/`verdict_vs_target`（EVALUATED 时）、`items`（逐条残差 mm/%、z、`pick_source`、`flags`、`weight_share`、`weight_class`）、`excluded`、`reference`（`check_report`，含拒收原因）、`n_used`、`n_flagged_lod`、`missing`（NOT_EVALUATED 时缺什么）。没有可用 A/B 长度参考 → `NOT EVALUATED – no independent reference`，不含任何精度数字。深度精度不在此函数内（`absacc depth`）。自洽指标不混入这里。

---

## 12. 打印标记页（`marker-sheet`）

简易方案用的 A4/A3 页：`DICT_4X4_50` 的 ArUco 标记（黑色外框名义 A4 120 mm / A3 200 mm，白边 ≥ 25 %）、一个**黑色十字靶心**（测量端点）、100 mm 校验黑杠、实测边长填写行。300 dpi PNG + 多页 PDF。名义尺寸**不是参考**：必须用钢尺量打印后的黑色外框（4 边 × 2 次）作为 `size_m`（`fiducial_board` 条目，`size_u_m` 约 0.5 mm）。


---

## 13. 与采集端 `extras/reference/reference.yaml` 的对接（P1.7.1）

采集控制台（`insight-capture reference` / 参考数据编辑器）把操作员的独立量测写到 `<会话>/extras/reference/reference.yaml`（`schema_version: 1`，旁边是 `reference.yaml.sha256`）。该文件是**录制侧**的规范格式；建图侧的 `items[]` 格式（`abs_ref`）仍是**评估侧**格式，评估规则一字未改。适配器 `insight_mapping/p15/abs_capref.py` 把前者转成 `ReferenceSet`，因此控制台里填的参考可直接用于 `absacc` / `evaluate_run`；已录制的会话没有 `extras/` 时一切照旧（空集合，NOT EVALUATED）。

### 13.1 字段映射

| 采集端 | 建图端 `RefItem` | 说明 |
|---|---|---|
| `kind: distance` / `length` | `type: distance_points` | |
| `kind: height` / `plane_distance` | `type: distance_points`，`params.candidate_type = kind` | 与回溯表一致：地面—天花板高度、面—面距离都是两个地图点之间的长度。建图侧的 `plane_distance`（传感器到平面的激光距离，用于深度精度）**不会**由采集数据生成 |
| `kind: angle` / `coordinate` / `custom`，单位 `deg`/`rad`，`value` 为列表，未知单位 | 不转换 → `meta.capture.skipped`（含 id、kind、原因） | 不能用于长度/尺度评估；**列出，不静默丢弃** |
| `value` + `unit`（mm/cm/m） | `value`（米） | |
| `uncertainty`（同单位 1σ） | `u`（米） | 缺失/≤0 → 由 `validate_item` 拒收，**不设默认值**；< 0.5 mm 仅警告（疑似单位写错） |
| `method` + 顶层 `instrument.name`；`instrument.accuracy` | `instrument`（`method (name)`）；准确度文本进 `params.instrument_accuracy_text` | |
| —（采集端没有等级） | `grade`：仪器文本为空 → D；匹配可溯源词（激光/钢卷尺/全站仪…，`TRACEABLE_WORDS`）→ 声明 A；其他已写明的仪器 → 声明 B | 随后由原有 `validate_item` 判定：估计字样（about/约/估计/目测…，查 `method`+`description`+`notes`）→ D；u 过粗 → 降 B/C；A 的 u 须 ≤ 0.3 % 或 2 mm。证据不足从不假设 A/B；未改的控制台模板示例（`example_A_B`，1000 mm）一律拒收 |
| `description` + `notes` | `notes`（外加 `[capture-v1 <id>]`） | |
| `id`、`kind`、`unit`、`value`、`uncertainty`、`points`、`markers` | `params.capture_*` | 溯源 |

### 13.2 关联（尺度评估需要地图上的两个点）

采集端 `validate()` 忽略未知键，所以在每条 measurement 上可加可选扩展键 `map:`（控制台编辑器是 YAML 文本，直接写即可）：

* `map: {measurement_id: "m3"}`：关联建图控制台里的测量 id（`measurements.json`），端点取自该测量，选取噪声与 `pick_source` 权重照常。
* `map: {a: [x,y,z], b: [x,y,z]}`：直接给 VIO 世界系（米）的两个地图点（`params.a_map/b_map`）。
* `map: {camera_displacement: true}` + `markers: [s1, s2]`：**仅当操作员明确声明**卷尺量的是相机在两次事件标记之间走过的距离时，才生成 `trajectory_length` 条目：取 `extras/markers.jsonl` 两条标记的相机 header 时间戳（优先 `vio`，其次 `rgb`/`stereo_left`/`depth`；加上标记里的 `age_ms`），在该 run 的 `trajectory.csv` 上插值位置。这是**轨迹/VIO 尺度**，不是地图表面距离（条目 notes 与报告里都有标注），且 `trajectory_length` 永远不会产生 EVALUATED 的全图结论（最多 INDICATIVE）。时间戳落在轨迹范围外 → 不关联。
* 只写了 `markers: [s1, s2]` 而没有声明：标记只给出按键时刻的相机位姿，不是被触点位置 → 不生成条目，视为**未关联**。
* 都没有：条目保留，标记 `unlinked`（`params.usable_for_scale=false`，原因 “no map link: pick the same two points in the console and link by measurement id, or add map:”）；评估时进入 `excluded`、`reference_capture.unlinked` 与 `missing`，**不计入**尺度。唯一例外是沿用原有规则：控制台测量的 label 恰好等于该条 id 时按 label 关联。

### 13.3 完整性

`reference.yaml` 按 `reference.yaml.sha256`（`sha256sum` 格式，文件字节的 SHA-256）校验，且 `session_id` 必须等于会话目录名（对 run 评估时还要等于 run 的 `dataset_id`）。校验不过或没有校验和文件 → **所有条目仍列出，但全部不可用**（D 级语义，problems 写明原因）。文件不在 `extras/reference/` 规范位置时，需要旁边有 `.sha256`，或与会话里的规范文件逐字节相同；`--no-checksum`（`verify_checksum=False`）是显式放弃校验。会话目录只读，适配器与 CLI 从不向其中写任何文件。

### 13.4 发现顺序（`evaluate_run`，`references is None`）

1. 显式 `references` 参数 / `--reference`（映射格式或采集格式，自动识别：`schema_version: 1` + `measurements`）；
2. `<run_dir>/reference.yaml`（同样两种格式均可）；
3. run 所属会话的 `<sessions_root>/<会话>/extras/reference/reference.yaml`。会话 id 取 `run.json`/`mapping_report.json` 的 `dataset_id`/`session_id`，其次 run 名前缀；`sessions_root` = kwarg `sessions_root` / `--sessions-root` > 环境变量 `MAPPING_SESSIONS_ROOT` / 控制台配置 > `~/motion_datasets/mapping/sessions`。

结果里的 `reference_source_file`、`reference_format`（`mapping` | `capture-v1`，没有参考为 `null`）、`reference_discovery` 说明用了哪一个；`reference_capture` 含 `integrity`、`skipped`、`unlinked`、`unusable`。没有可用 A/B 条目时措辞不变：NOT EVALUATED。

### 13.5 命令

```
absacc check-reference <会话>/extras/reference/reference.yaml      # 两种格式都可；会打印 skipped / unlinked / 完整性问题
absacc import-capture-reference <会话目录> [--run <run_dir>] [--out FILE] [--no-checksum] [--force]
                                                                   # 写映射格式 reference.yaml（默认 <run_dir>/reference.yaml，已存在需 --force）
                                                                   # 保留溯源：source、source_sha256、capture_ids、capture_import.{skipped,unlinked}
absacc evaluate-run <run_dir> [--reference F] [--sessions-root D] [--no-checksum]
```

### 13.6 不支持 / 限制

* `angle`、`coordinate`、`custom` 及 `deg`/`rad` 单位：只列出，不参与评估；采集端用 `coordinate` 记录的靶点坐标目前没有地图侧用途。
* 未关联的条目（见 13.2）；只有 `markers` 而无 `map:` 声明的条目。
* 传感器到平面的激光距离（深度精度）、`fiducial_board`：采集格式里没有对应字段，仍用建图格式的 `reference.yaml`。
* 等级不在采集格式内，只能由仪器文本 + u 推导；控制台不会让操作员选 A/B。
