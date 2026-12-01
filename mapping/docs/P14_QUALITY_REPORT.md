# P1.4 — 真机三维重建质量优化（Insight 9，三组专项数据）

基线冻结：`b083b94`（P1.3）。分支 `feat/mapping`，只改 `mapping/`。原始数据只读：SQLite 以 `mode=ro&immutable=1` 打开，运行前后对整个会话目录做了文件大小和 mtime 快照，三组数据都没有变化；SHA256 全部通过。
主机：RTX 4090（与其他任务共用，可用显存 14–24 GB），32 核，空闲内存约 15 GB。
**所有数据集都没有外部真值**，用户也只给出了估计值，没有实测距离。因此下文所有数字都是相对指标或自洽指标，不声称绝对精度。

机器可读结果：`work/p14/final/<session>/mapping_report.json`。`work/` 未纳入 git，位置见第 9 节。

---

## 0. 结论与最优方案

| | P1.3 基线 | **P1.4 最优方案**（`python -m insight_mapping.p14.mapit`） |
|---|---|---|
| 轨迹 | vio_100hz 插值 + 仅修正位置跳变 | 用与相机帧同时间戳的 `vio_image`（≥99.5 % 帧完全对齐）；VIO 旋转 + IR/深度视觉平移，加上经过验证的回环，做鲁棒线性最小二乘，并自动检测 VIO 的位置和旋转异常 |
| 融合 | 2 cm 点云和 2 cm TSDF，固定截断 8 cm | 自定义 CUDA TSDF，10 mm 体素；截断随距离自适应 τ=clip(0.12·z², 3 cm, 15 cm)；边缘和径向软权重；flying 像素用 mixed 保边方式剔除；min_weight=5；按标定把颜色投影到 RGB，并做 z-buffer 遮挡判断 |
| 局部表面厚度 MAD（wall / scale / room） | 13.4 / 15.6 / 16.1 mm | **2.0 / 6.2 / 5.9 mm** |
| 双层面（重影）比例 | 63 % / 58 % / 65 % | **0 % / 4.6 % / 3.9 %** |
| room_loop 回环误差（3 折交叉验证，中位数 / p90） | 2.56 / 9.49 cm | **0.84 / 1.87 cm** |
| room_loop 长程深度一致性（间隔 ≥8 s 的帧对） | 0.484 | **0.518** |
| room_loop 地板/主平面 MAD | 57 mm（同一 TSDF 下） | **32 mm** |
| 轨迹新增跳变（>2 m/s） | 0 | **0**；p99 抖动 3.0 → 2.1 mm |
| 一键耗时（scale / wall / room） | 融合 127 / 67 / 458 s | 全流程 **49 / 28 / 202 s** |

- **提升主要来自融合（C）**：表面厚度降低 2.5–6.6 倍，重影基本消失，细节没有被抹平（曲率 p99 不降反升，见 §4）。
- **轨迹优化（B/D）的收益只在有回环的数据上明显**。在 room_loop 上，回环误差、长程一致性、主平面平整度、尾段 VIO 失效修复都有改善；局部厚度与 VIO 持平。在 scale_test（直线往返）上，融合轨迹和 VIO 基本等价：特征回环误差更好，但 `revisit` 稠密指标稍差（§3.4），已如实记录。在 wall_test 上，视觉在白墙上没有特征，系统自动退回 VIO。

---

## 1. A — 数据检查与基线（`p14/ingest.py`, `p14/bagraw.py`）

### 1.1 完整性 / 存储 / 解码
| | scale_test | wall_test | room_loop |
|---|---|---|---|
| SHA256SUMS | 13/13 OK | 13/13 OK | 15/15 OK |
| 未列入 SHA 的文件 | `delivery.json`（采集端在生成 SHA256SUMS 之后才写入） | 同左 | 同左 |
| 存储 | sqlite3，1 个文件，1.05 GiB | sqlite3，1 个文件，0.96 GiB | sqlite3，3 个分片，4.11 GiB |
| 空负载 / CDR 解码失败 / 尺寸不符 / JPEG 解码失败 | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 |
| 消息数与 metadata.yaml 一致 | 是 | 是 | 是 |
| RGB / IR 左 / IR 右 / Depth | 984 / 985 / 982 / 424 | 979 / 980 / 977 / 443 | 3935 / 3933 / 3929 / 1676 |
| Depth 名义 15 Hz，缺帧（按 stamp 间隔估计） | 52（最大间隔 133 ms） | 35（100 ms） | 196（167 ms） |
| IMU / vio_100hz / vio_image | 13067 / 3270 / 980 | 13002 / 3260 / 975 | 52326 / 13076 / 3929 |

- `bagraw` 直接读取 SQLite3（只读）和 MCAP（`mcap` 库），统一用 rclpy 反序列化 CDR，不依赖 rosbag2 存储插件。
- MCAP 路径的验证：先把 scale_test 的真实负载切成 150 条/话题并重新封装为 MCAP，再 ingest，结果与 SQLite 版本逐项一致。另有单元测试（`tests/test_p14.py`）用 SQLite 和 MCAP 两种容器各构造空负载、截断的 depth、损坏的 JPEG，确认这些情况被计数而不是中断，且原始目录保持不变。

### 1.2 标定 / 时间同步
- 标定：三组数据完全相同，且整段时间内恒定。IR 544×640，f=307.385；RGB 1088×1920，f≈768.9；D=0（已校正）。基线由 P 矩阵求得 0.100122 m，TF 为 0.100122 m。RGB←Depth 外参 50.1 mm，旋转 0.15°。没有 depth CameraInfo，沿用 left_info，并已核实 depth 与 left 的 stamp 完全相等（scale / room 为 100 %，wall 为 99.8 %）。
- 时间：header.stamp 是相机开机时钟，bag 时间是主机接收时间。接收时刻减 stamp 的抖动达 2.9 s（主机侧的接收延迟和时钟空洞），所以只使用 header.stamp。
- **新发现**：`vio_image` 的 stamp 与 depth/IR 帧的 stamp 在 99.3–99.9 % 的帧上完全相等（P1.3 那段数据中只有 3 %）。`vio_100hz` 插值到图像帧后，与 `vio_image` 相差中位数 0.04–1.1 mm，但最大可达 7–42 mm。在 wall_test 的慢速横移中，100 Hz 流有明显锯齿：路径长度 5.03 m，而 vio_image 只有 2.08 m，二阶差分 p99 为 13 mm。因此 P1.4 在图像帧上改用 `vio_image`；wall_test 上轨迹 p99 粗糙度由 8.3 mm 降到 5.9 mm。
- RGB 与 depth 的时间差中位数为 4.6 / 11.6 / 8.8 ms。上色时使用 RGB 时间戳对应的位姿。
- **wall_test 的墙距实测中位数约 0.82 m**（p05 0.62 m，p95 0.92 m），不是 1.5 m。

### 1.3 P1.3 原算法基线（冻结代码 `p13.fuse` + `p13.metrics`，`p14/baseline.py`）
| | 点数 | 融合耗时 | split-half 中位数 | 平面 FWHM（饱和） | 深度重投影内点率 | 路径 | VIO 跳变 |
|---|---|---|---|---|---|---|---|
| scale_test | 0.87 M | 127 s | 1.10 cm | 0.189 m | 0.786 | 4.54 m | 0 |
| wall_test | 0.12 M | 67 s | 0.95 cm | 0.162 m | —（选不到 pair） | 2.25 m | 0 |
| room_loop | 6.46 M | 458 s | 1.31 cm | 0.189 m | 0.672 | 37.2 m | 2（130.0 s，23 cm + 4 cm） |

P1.3 的平面厚度指标仍然饱和（band ±10 cm，用 1 cm bin 统计 FWHM），所以 P1.4 改用 `geomq` 中不饱和的指标（§4.1）。

---

## 2. 指标说明（都不需要真值，都不是绝对精度）
- **thick MAD / p90**：在 20 cm 平面 patch 内做稳健平面拟合，残差按 1 mm 分辨率统计，取所有 patch 的中位数。衡量表面厚度和模糊程度。
- **bimodal**：patch 的法向残差直方图出现两个峰的比例。衡量重影和双层墙。
- **plane0 MAD**：最大平面（通常是地板）的全局残差。衡量大尺度弯曲和漂移，但 RANSAC 选中的平面会随运行变化，**数值不稳定，只作参考**。
- **retention**：原始有效深度被地图覆盖的比例。**curv p99**：3 cm 半径内表面变化的 99 分位，衡量细节是否保留，过度滤波会使它下降。
- **loop err（CV）**：经过 PnP 前后向一致性验证的回环相对位姿与轨迹预测之间的差。融合路线采用 3 折交叉验证，即每条回环由没有使用它的那次求解来预测。
- **long / local**：稠密深度重投影一致性（|dz| < max(2 cm, 2 %)）。long 指时间间隔 ≥8 s 的回访帧对，local 指 0.15–1.5 s 内的帧对。
- **revisit**：会话前 30 % 与后 70–100 % 两段子地图在重叠区内的点到点距离，tail 指最后 3.5 % 与其余部分的距离。用于检查重复墙面。

---

## 3. B — 尺度与轨迹（`p14/traj.py`, `p14/routes.py`, `p14/scale_report.py`）

### 3.1 VIO 尺度
| 数据 | 视觉（IR+深度 PnP）/ VIO 平移比（帧对，gap 5–10） | 全局最小二乘尺度 s（vis/VIO） |
|---|---|---|
| scale_test | 1.011–1.015，IQR 0.99–1.03 | 1.011 |
| room_loop | 1.000–1.008，IQR 0.98–1.03 | 1.005 |
| wall_test | 白墙无特征，无法估计 | — |

- 在有实际平移的数据上，VIO 尺度与深度尺度的一致性在 0.5–1.5 % 以内。P1.3 曾报告 0.65–0.81，那是原地旋转、平移不可观造成的假象，现已排除。
- **绝对尺度：没有实测值，不计算误差。** 用户口述"直线约 3 m"。沿主运动方向的位移：VIO 3.18 m，融合轨迹 3.20 m，RTAB-Map 3.25 m。三者与"约 3 m"大体吻合，但这不是测量。用户说"往回约 1.5 m"，而数据里最后 4 s 只回退了约 0.45 m，推测录制在回走途中就结束了（32.9 s，按时长停止）。
- 原生深度与 SGBM 的对比（用同一组标定重新计算视差）：原生视差系统性地小 0.1–0.4 px，对应深度偏大约 0.2 %（0.5 m）、1.7 %（2 m）、3.3 %（3 m）、6.5 %（5 m）。VIO（IMU 给出米制尺度）与 SGBM 的几何更一致。曾尝试按视差偏移修正深度，结果见 §8 的失败实验。

### 3.2 VIO 跳变与漂移
- scale_test、wall_test：没有位置跳变。wall_test 的 vio_100hz 有锯齿（见 §1.2）。
- **room_loop 末段（127.8–130.8 s）VIO 失效**：VIO 输出几乎静止（反复报 `TRACKING_STATIC`），视觉 PnP 却以 400+ 内点稳定地观测到相机在运动，每帧 3–6 cm。130.0 s 处还有一次 **26 cm 加 7.6° 的位姿跳变**，P1.3 只修正了其中的位置部分。在这 4 s 内，VIO 相对视觉累计约 25° 的航向误差和约 1 m 的位置误差。RTAB-Map（纯视觉）与融合轨迹的终点都回到了起点附近（距起点分别为 0.42 m 和 0.55 m），VIO 终点距起点 1.2 m，见下图中图。
- 回环残差显示，room_loop 中段 VIO 有约 3–4° 的航向漂移（90 % 时刻的校正量为 3.1°），回环处的相对位姿误差 p90 为 9.5 cm。

### 3.3 融合方法：VIO 旋转 + 视觉平移
1. 节点为全部 depth 帧。VIO 取 `vio_image`，在节点 stamp 处完全对齐；位置跳变先按 P1.3 的方法去除。
2. 视觉边：在左 IR 上做 CLAHE 后提取 ORB，3-D 点取自原生深度，深度用 3×3 中值并剔除深度不连续处的点。gap 为 1, 2, 3, 5, 8, 13, 21。先用 EPnP-RANSAC 求解，再用 LM 精化。
3. **旋转**：求一组小的世界系旋转校正 δ，做线性鲁棒最小二乘。约束包括 VIO 相对旋转（σ 0.05°/帧，用 Cauchy 加权）、视觉相对旋转（σ 0.15°）、回环（σ 1°），以及 roll/pitch 的重力先验（σ 0.5°）。VIO 的旋转异常（PnP 与 VIO 相差 >1°，且 ≥60 个内点）作为 IRLS 的初始权重先降下来。
4. **平移（VIO 旋转 + 视觉平移）**：当校正后的相对旋转与 PnP 旋转相差在 0.5° 以内时，固定该旋转，只用 PnP 内点线性求平移。否则改用完整的 PnP 平移，σ 放大 2 倍。之所以这样做，是因为在 3 m 深度处，旋转若错 7°，会被误吸收成约 37 cm 的假平移。随后对所有节点位置和全局 VIO 尺度做稀疏线性最小二乘（IRLS，Cauchy），约束为视觉边、回环边和 VIO 相邻边（σ 2 mm + 1 %）。VIO 中与视觉不一致的步（>max(1.5 cm, 30 %)）先降权。
5. 回环：在 VIO 位置 2.5 m 以内、视角相差 <45°、时间相隔 ≥8 s 的帧对中搜索候选，验证条件为 PnP 内点 ≥45、前后向一致（<5 cm、<2°），并且与 VIO 旋转相差 <12°。
6. 节点校正量 C=T_new·T_vio⁻¹ 插值到 RGB 时间戳。在 VIO 被判为异常的区间内，直接插值节点位姿，避免 VIO 异常泄漏到 RGB 帧。
7. 全部求解都是线性的：room_loop 共 1675 个节点、约 1 万条边，求解 4–5 s；轨迹阶段总计 46 s，其中包括 3 折回环交叉验证。

调试中发现并修复的问题（都留有回归测试）：IRLS 初始权重被第 0 次迭代的残差覆盖；VIO 旋转异常被固定旋转求平移吸收成 40 cm 的假跳变；vio_image 的跳变检测阈值按 100 Hz 采样间隔设置，导致 30 Hz 流上漏检。

### 3.4 路线对比（同一组评价对；room_loop 的回环来自 95 条经验证的回环）
**room_loop**
| 路线 | 路径 m | 最大步长 | >2 m/s | p99 粗糙度 | 加速度 p99 | local 一致性 | **long 一致性** | **回环误差 中位/p90**（融合为 CV） | revisit ≤1 cm | tail 中位 |
|---|---|---|---|---|---|---|---|---|---|---|
| VIO JumpFix（P1.3） | 36.95 | 3.2 cm | 0 | 3.0 mm | 5.7 | 0.544 | 0.484 | 2.56 / 9.49 cm, 0.35° | 0.103 | 43.0 mm |
| vio_image | 36.91 | 3.1 cm | 0 | 2.7 mm | 4.1 | 0.544 | 0.485 | 2.53 / 9.48 cm | 0.105 | 43.2 mm |
| RTAB-Map IR+D（自带里程计，约 40 min） | 38.45 | 3.1 cm | 0 | 4.0 mm | 8.5 | 0.551 | 0.470 | 0.94 / 7.42 cm, 0.21° | 0.204 | **35.8 mm** |
| 融合，无回环 | 37.58 | 3.1 cm | 0 | 2.1 mm | 3.5 | 0.551 | 0.490 | 1.29 / 17.6 cm | 0.130 | 40.7 mm |
| 融合，固定尺度 | 37.57 | 3.1 cm | 0 | 2.1 mm | 3.5 | 0.552 | 0.516 | 0.78 / 1.81 cm | 0.222 | 43.4 mm |
| **融合（最优）** | 37.57 | 3.1 cm | **0** | **2.1 mm** | **3.5** | **0.552** | **0.518** | **0.84 / 1.87 cm, 0.17°** | 0.208 | 43.2 mm |

**scale_test**
| 路线 | 路径 | 粗糙度 p99 | 加速度 p99 | long 一致性 | 回环误差 | revisit ≤1 cm / 中位 |
|---|---|---|---|---|---|---|
| VIO JumpFix | 4.36 | 1.9 mm | 3.58 | 0.553 | 1.41 / 2.50 cm | **0.164 / 26.1 mm** |
| RTAB-Map IR+D | 4.62 | 3.3 mm | 7.62 | **0.564** | 0.71 / 2.70 cm | 0.151 / 27.5 mm |
| 融合 | 4.42 | **1.8 mm** | **2.72** | 0.550 | **0.60 / 1.84 cm** | 0.109 / 29.8 mm |

**wall_test**：白墙上几乎没有特征（每帧 2–150 个 ORB），视觉边为 0，融合结果等同于 vio_image（粗糙度 8.3 → 5.9 mm）。

结论：
- **新跳变和抖动**：三组数据上，融合轨迹都没有 >2 m/s 的跳变，最大步长不超过 VIO，局部粗糙度和加速度 p99 都低于 VIO 和 RTAB-Map。RTAB-Map 的抖动最大，加速度 p99 是 VIO 的 1.5–2 倍。
- room_loop：融合在回环误差、长程一致性和主平面平整度上最好。尾段（VIO 失效）之所以被修正，是因为融合跟随了视觉，这一点与独立的 RTAB-Map 一致。但尾段没有同视角的回环，tail 指标上 RTAB-Map 最好，融合与 VIO 持平。
- scale_test：特征层面的回环误差融合最好，稠密的 revisit 指标却是 VIO 最好。拆解实验（§8 B4）表明，这种退化来自回环和旋转校正：往返两段从不同距离观察同一张桌子，而原生深度存在随距离增长的偏差（§3.1），所以基于深度特征的回环约束本身带有几厘米偏差。**这个问题无法在没有真值的情况下判定谁对**，因此如实列出，没有为了单个指标去调参。

![trajectories](p14_figures/trajectories.png)

---

## 4. C — 深度质量（`p14/depthq.py`, `p14/tsdf.py`, `p14/geomq.py`；子智能体完成，主智能体复核）

### 4.1 噪声分析（wall_test，墙距 0.62–0.92 m）
- 单帧对墙面做稳健平面拟合，残差 MAD 为 30–40 mm，而高频像素噪声只有约 1.3 mm（3 px 高通）。三组数据的高频噪声都可以拟合为 σ_hf ≈ 0.05 mm + 1.22 mm·z²（0.4–4 m）。
- **误差以低频为主**，并且与图像位置有关：中心约 25 mm，边缘约 37 mm。平均残差呈碗形，边缘偏近 3–10 %·z，中心偏远约 4.5 %·z，但这个固定形状只能解释约 40 % 的方差，其余是随帧变化的斑块。近距离反而更差：相邻帧差在 0.47 m 处约 108 mm，在 0.85 m 处约 26 mm。原因是白墙无纹理，立体匹配失效。
- 因此 σ(z)=a+b·z² 不适合用来加权，截断按约 4 %·z 的有效误差来设定。

![noise](p14_figures/wall_noise.jpg)

### 4.2 参数搜索（全部实验见 [p14_depth_params.md](p14_depth_params.md)）
主要结论（wall_test，使用 P1.3 轨迹）：
| 配置 | 厚度 MAD / p90 mm | 双层面 | 墙面 MAD mm | 覆盖 | split p90 mm |
|---|---|---|---|---|---|
| P1.3 map.ply | 13.4 / 20.3 | 0.63 | 69.7 | 0.97 | 15.7 |
| P1.3 同款 TSDF（v20，τ 8 cm，minW 2） | 4.7 / 9.4 | 0.12 | 37.7 | 0.858 | 26.1 |
| v10，固定 τ 15 cm | 5.0 / 9.8 | 0.017 | 47.4 | 0.928 | 19.9 |
| + 自适应 τ（k=3） | 3.4 / 7.1 | 0.000 | 22.0 | 0.886 | 20.4 |
| + 边缘 80 px 软权重 + minW 5 | 2.3 / 4.2 | 0.000 | 15.8 | 0.873 | 14.1 |
| **+ 径向权重 0.9（推荐）** | **2.0 / 3.7** | **0.000** | **14.0** | 0.862 | **11.5** |

交叉验证（参数相同、未针对场景调整）：scale_test 上厚度 MAD 从 8.4 降到 5.9 mm，双层面从 0.19 降到 0.04；room_loop（隔帧）上从 7.9 降到 5.0 mm，双层面从 0.21 降到 0.08；曲率 p99 不变（0.245 → 0.251），说明没有过度滤波。

### 4.3 体素 5 / 10 / 20 mm（推荐配置、融合轨迹、不上色）
| 数据 · 体素 | 点 | 三角形 | 厚度 MAD | p90 | 双层面 | 覆盖 | 曲率 p50 / p99 | 融合 s | GPU MiB |
|---|---|---|---|---|---|---|---|---|---|
| wall 5 mm | 199 k | 387 k | 3.1 | 5.3 | 2.0 % | 0.866 | 0.017 / 0.244 | 11.6 | 3162 |
| **wall 10 mm** | 42 k | 83 k | **2.0** | 3.6 | **0 %** | **0.869** | 0.002 / 0.117 | 7.5 | 922 |
| wall 20 mm | 10 k | 19 k | 2.0 | 3.5 | 2.5 % | 0.835 | 0.001 / 0.054 | 6.2 | 602 |
| scale 5 mm | 4141 k | 7517 k | 7.1 | 12.8 | 1.9 % | 0.797 | 0.064 / 0.260 | 49.3 | 15450 |
| **scale 10 mm** | 917 k | 1692 k | **6.2** | **11.4** | 4.6 % | **0.952** | 0.017 / 0.252 | 17.3 | 4858 |
| scale 20 mm | 198 k | 365 k | 6.8 | 12.8 | 15.1 % | 0.930 | 0.007 / 0.203 | 9.2 | 1498 |

- 5 mm：深度误差在厘米量级，远大于 5 mm，所以表面更毛糙（曲率 p50 高 4–9 倍），覆盖率下降（单个体素累积不到足够权重），显存高 3–3.5 倍。没有收益。
- 20 mm：表面被量化，双层面比例上升到 15 %，细节丢失（曲率 p99 0.25 → 0.20）。
- **10 mm 是最佳点**。room_loop 在 10 mm 下需要约 17 GB 显存。`fuse_session` 会先做一次只分配、不积分的预估，超出预算时自动把体素放大到 15 mm 或 20 mm，并写入报告（`voxel_used`）。

![wall](p14_figures/wall_depth_compare.jpg)
![xsec](p14_figures/wall_xsec.jpg)

---

## 5. D — 完整空间建图（room_loop）

| 地图（同一数据） | 点 | 厚度 MAD / p90 mm | 双层面 | 主平面 MAD | 覆盖 | 曲率 p99 |
|---|---|---|---|---|---|---|
| P1.3 基线（VIO JumpFix + P1.3 融合） | 6.46 M | 16.1 / 25.7 | 65.1 % | 70 | 0.991 | 0.292 |
| VIO JumpFix + P1.4 TSDF | 6.84 M | 5.7 / 10.5 | 3.7 % | 57 | 0.949 | 0.263 |
| RTAB-Map IR+D + P1.4 TSDF | 6.76 M | 6.0 / 11.1 | 3.5 % | 68 | 0.957 | 0.262 |
| **融合 + P1.4 TSDF（最终）** | 6.81 M | 5.9 / 10.9 | 3.9 % | **32** | 0.946 | 0.261 |

- **回环检测**：3 折交叉验证中，95 条视觉回环的预测误差由 2.56 降到 0.84 cm（中位数），p90 由 9.49 降到 1.87 cm。回环集中在 0–2 s↔8–10 s、11–13 s↔22–23 s、57–58 s↔115 s 三个区段。终点附近没有与起点视角相同的回环：起点附近帧的视角差都大于 90°。
- **累计漂移**：VIO 中段航向漂移约 3–4°；末段 VIO 失效，在 4 s 内累积 25° 航向误差和约 1 m 位置误差（§3.2）。融合轨迹的起终点距离为 0.55 m（VIO 为 1.23 m，RTAB-Map 为 0.42 m）。
- **重复墙面**：P1.4 TSDF 把双层面比例从 65 % 降到 4 % 左右，这是主要贡献。不同轨迹之间差别不大，见下面的 slab 截面图。融合轨迹把主平面（地板）MAD 从 57 降到 32 mm，并且长程一致性和 revisit ≤1 cm 比例都约提高一倍。
- **完整性**：覆盖率 0.946，范围 14.7×12.9×4.3 m。P1.3 的覆盖率 0.991 偏高，是因为它把噪声也保留了下来。
- **新的跳变和抖动**：没有（§3.4）。
- **输出**：彩色点云 6.82 M 点，彩色网格 12.25 M 三角形（`mesh.ply`）。`map.glb` 用顶点聚类（3 cm）减到 1.17 M 三角形，大小 46 MB，便于网页加载。

![room top](p14_figures/room_before_after_top.jpg)
![room slab](p14_figures/room_before_after_slab.jpg)
![room final](p14_figures/room_final_top_side.jpg)
![room views](p14_figures/room_final_views.jpg)

scale_test 和 wall_test 的前后对比：
![scale top](p14_figures/scale_before_after_top.jpg)
![scale slab](p14_figures/scale_before_after_slab.jpg)
![wall top](p14_figures/wall_before_after_top.jpg)

---

## 6. E — 产品化：一键建图（`p14/mapit.py`）
```
source mapping/scripts/env.sh; cd mapping; export PYTHONPATH=$PWD:$PYTHONPATH
.venv/bin/python -m insight_mapping.p14.mapit <采集会话目录> --out <输出目录> [--voxel 0.01] [--route fused|vio|p13] [--no-loops] [--baseline] [--work <缓存目录>]
```
流程：ingest（验证 SHA256，按 SHA256SUMS 的摘要缓存抽取结果）→ 轨迹融合 → CUDA TSDF（按当前空闲显存自动设置预算）→ 导出 → 评价。
输出：`map.pcd`、`map.ply`（彩色带法向）、`mesh.ply`（彩色，完整分辨率）、`map.glb`（y-up，超过 200 万三角形时自动减面）、`trajectory.tum`（T_world_rgbcam，VIO 世界系，z 朝上）、`trajectory.csv`、`mapping_report.json`（输入检查、轨迹、回环 CV、融合、地图质量指标、耗时、显存和内存）、`viewer.html`（单文件 WebGL 查看器，无外部依赖、可离线打开，最多 150 万点并带轨迹；左键旋转，右键或 Shift 拖动平移，滚轮缩放，+/- 调点大小，t 显示或隐藏轨迹）、`figures/top_side.png` 和 `figures/views.png`。

| 会话 | 总耗时 | ingest | 轨迹 | 融合 | 点 / 三角形 | GPU 峰值 | RSS 峰值 |
|---|---|---|---|---|---|---|---|
| scale_test | 49 s | 0.6 s（缓存命中，仍重新校验 SHA） | 12 s | 31 s | 0.92 M / 1.69 M | 5.8 GB | 1.8 GB |
| wall_test | 28 s | 0.8 s | 1.3 s | 25 s | 42 k / 83 k | 1.3 GB | 1.0 GB |
| room_loop | 202 s | 3.1 s | 46 s | 128 s | 6.82 M / 12.25 M | 17.6 GB | 7.7 GB |
首次运行 ingest 时需要抽取数据：room_loop 约 45 s，另两组约 10 s。

---

## 7. 参数对照（最终默认值）
| 模块 | 参数 | 值 | 依据 |
|---|---|---|---|
| traj | VIO 源 | vio_image（缺失时用 100 Hz 插值） | stamp 与图像帧完全对齐，无锯齿 |
| traj | 视觉边 gap | 1, 2, 3, 5, 8, 13, 21 | |
| traj | σ_vis / σ_vio / σ_loop | 6 mm + 1 % / 2 mm + 1 % / 2 cm | 视觉 σ 放大到 2–5 cm 后结果相近（§8 B4） |
| traj | σ_visrot / σ_odo_rot / roll·pitch 先验 | 0.15° / 0.05° / 0.5° | |
| traj | 固定旋转求平移的门限 | 0.5° | 否则改用完整 PnP 平移 |
| traj | 回环 | 2.5 m，45°，≥8 s，≥45 内点，前后向 <5 cm / 2°，与 VIO 旋转差 <12° | 放宽到 70–90° 无收益 |
| tsdf | 体素 / 截断 | 10 mm / clip(3·0.04·z², 0.03, 0.15) m | §4.2–4.3 |
| tsdf | 权重 | const × 边缘 80 px 斜坡（最低 0.2）× 径向高斯 0.9 | |
| tsdf | min_weight / 深度范围 / flying 剔除 | 5 / 0.25–3.0 m / mixed | |

---

## 8. 失败与否决的实验
| # | 实验 | 结果 | 结论 |
|---|---|---|---|
| B1 | 按视差偏移修正深度（δ = 0.3–1.2 px，依据 §3.1 的 SGBM 对比） | scale_test 上 local/long 略升（δ=0.4 时 +0.9 %）；room_loop 上 long 一致性单调下降（0.524 → 0.479） | 不采用：没有跨场景的一致收益 |
| B2 | 无约束 depth ICP | 未重复（P1.3 已证明无收益） | — |
| B3 | 放宽回环搜索（70–90°，3.5–4 m，最少 35 内点） | 回环由 95 条增至 104–112 条，tail 中位数 43–44 mm 不变 | 不采用 |
| B4 | 降低视觉权重（σ_vis 2–5 cm）、关闭视觉旋转、关闭回环 | scale_test 上 revisit ≤1 cm 比例：0.112 / 0.114 / 0.150 / 0.127；VIO 为 0.164 | 在 scale_test 上，回环和旋转校正略降低稠密 revisit 指标（见 §3.4） |
| B5 | 固定尺度 s=1 | 与估计尺度的结果几乎相同（room long 0.516 vs 0.518） | 保留估计（尺度会写入报告） |
| B6 | 旧版 IRLS 和固定旋转求平移 | 在 VIO 旋转异常处产生 0.4 m 的新跳变 | 已修复（§3.3），并加了单元测试 |
| C1 | 逐像素深度多项式校正 | wall 留出集 38.6 → 25.5 mm，room 11 → 24–28 mm | 场景特定的伪影，不采用 |
| C2 | 按 σ(z) 加权 | wall 上所有指标都变差 | 近距的低频误差反而更大 |
| C3 | 空间滤波（median、bilateral、IR 引导） | 与不滤波相差 ±0.2 mm 以内 | 误差以低频为主，滤波无效 |
| C4 | 时序一致性滤波 | split p90 14.1 → 9.7 mm，但像素只保留 54 %，厚度变差，慢 2–3.5 倍 | 不作为默认 |
| C5 | 硬裁边 24/64/96 px | 覆盖率降到 0.85/0.78/0.65 | 改为软权重 |
| C6 | 5 mm 体素 | 见 §4.3 | 不采用 |
| C7 | 3 cm 固定截断 | 20 mm 体素下双层面 32 % | 改为自适应截断 |
| C8 | 近距截断 0.45/0.6 m、掠射角剔除、权重上限、深度上限 1.2/2 m | 变化都在噪声范围内 | 不采用 |
| E1 | room_loop 在 10 mm 下 CUDA OOM，以及 Marching Cubes 失败（54 万个 block） | 已修复：剔除空 block、分片提取、显存预估并自动放大体素、释放缓存 | — |
| E2 | room_loop 的 GLB 达 477 MB | 用顶点聚类减面后为 46 MB | — |

---

## 9. 复现
```
source mapping/scripts/env.sh; cd mapping; export PYTHONPATH=$PWD:$PYTHONPATH
S=~/motion_datasets/mapping/sessions
# A: 检查与抽取（也可以直接用 mapit）
.venv/bin/python -m insight_mapping.p14.ingest $S/20261130_120506_room_loop work/p14/room_loop
.venv/bin/python -m insight_mapping.p14.baseline work/p14/room_loop                          # P1.3 冻结基线
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=72 .venv/bin/python scripts/p14_rtabmap_run.py $S/20261130_120506_room_loop work/p14/room_loop own rgbd_left work/p14/room_loop/rtab/odom_left
# B/D: 路线对比与地图对比
.venv/bin/python -m insight_mapping.p14.routes work/p14/room_loop p13_vio_jumpfix vio_image rtab_odom_left fused_noloop fused_fixscale fused
.venv/bin/python -m insight_mapping.p14.compare_maps work/p14/room_loop work/p14/room_loop/mapcmp p13_vio_jumpfix rtab_odom_left fused
.venv/bin/python -m insight_mapping.p14.scale_report work/p14/scale_test work/p14/wall_test work/p14/room_loop
# C: 深度研究（子智能体脚本）
.venv/bin/python scripts/p14_depth_noise.py                       # 噪声分析
for st in s1 s2 s3; do .venv/bin/python scripts/p14_depth_study.py --stage $st; done   # 参数搜索（runs.jsonl，可断点续跑）
.venv/bin/python scripts/p14_depth_report.py; .venv/bin/python scripts/p14_depth_summary.py      # 参数表、对比图、summary.json
.venv/bin/python -m insight_mapping.p14.tsdf work/p14/wall_test work/p14/wall_test/routes/fused/trajectory.csv <out>   # 单次融合
# E: 一键
.venv/bin/python -m insight_mapping.p14.mapit $S/20261130_120506_room_loop --out work/p14/final/room_loop --work work/p14/room_loop
.venv/bin/python -m pytest -q        # 54 passed（49 个原有测试 + 5 个 P1.4 测试）
```
最终交付物位于 `mapping/work/p14/final/{scale_test,wall_test,room_loop}/`。路线、地图和参数研究的中间结果分别位于 `work/p14/<session>/{routes,mapcmp,traj,rtab,runs}`、`work/p14/wall_test/depth_study/` 和 `work/p14/voxel_cmp.json`。

## 10. 局限与下一步
- 没有真值，绝对精度和绝对尺度都无法验证。建议下一轮采集时加入卷尺实测的直线段或 ArUco 板（`i9 scale-check`），并且让起点和终点使用相同视角，以便形成闭合回环。
- 原生深度存在随距离增长的偏差，以及白墙上的低频形变。根本解决需要在采集侧更换深度算法或开启投射图案，P1.4 只能在融合端做抑制。
- 融合轨迹在没有同视角回环的尾段只能依赖视觉链，仍有约 0.3 m 的残余（与 RTAB-Map 相比）。可以考虑基于外观的全局回环（如 BoW/NetVLAD）。
- 本机 RTAB-Map 跑完 room_loop 需要约 40 min（锁步回放），不适合作为默认路线。
