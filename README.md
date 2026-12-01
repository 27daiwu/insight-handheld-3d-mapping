# Insight 手持三维建图（Insight Handheld 3D Mapping）

使用 Looper Robotics **Insight 9** 双目 + 深度 + VIO 相机手持扫描，在采集端录制 ROS 2 bag，在计算端离线重建彩色点云与网格，并通过 Web 控制台查看、测距和导出。

- **采集端**（`capture/`，Ultra 7 笔记本）：预检 → 录制 → 实时监控 → 质量检测 → 交付（`manifest.json`、`quality_report.json`、`SHA256SUMS`）。
- **计算端**（`mapping/`，RTX 4090 台式机）：摄取校验 → 轨迹估计 → CUDA TSDF 融合 → 网格清理/LOD → Web 查看/测距/导出。
- 两端**只通过会话（Session）目录交互**，互不依赖对方代码，可以分别安装、启动、测试。

当前版本 **v1.0.0**（P1 封存基线）。**绝对精度尚未验证**：现有会话没有记录卷尺/激光等独立参考，模型内测距只是“模型内部距离”，不能当作绝对精度；见 [§9](#9-常见问题)与 `mapping/docs/P16_CAPTURE_SIMPLE.md`。

## 1. 核心功能

| 端 | 功能 |
|---|---|
| 采集 | 相机/话题发现（只读）、预检、一键录制（默认 305 s，可改）、rosbag2 录制（默认 SQLite3，可选 MCAP）、实时四路预览与速率/丢包统计、录制后自动交付与 SHA256 校验、异常会话标 FAILED 而不是静默完成 |
| 计算 | 只读摄取并校验会话；VIO 旋转 + 视觉平移 + 回环的轨迹；加权 CUDA TSDF（单块/分块自动选择，体素永不被静默放大）；点云与网格；网格清理与多级 LOD（原始高精度网格始终保留）；三种重建模式；原始几何精确拾取测距；ply/pcd/obj/glb/stl/tum/csv/zip 导出；任务队列、资源监控、统一日志、缓存复用 |

## 2. 架构

```
Insight 9 ──ROS 2 Humble / Fast DDS──▶ [采集端 · Ultra 7 笔记本]  capture/
                                            │ rosbag2 + manifest + quality_report + SHA256SUMS
                                            ▼
                                     会话目录 Session  （docs/DATA_CONTRACT.md v0.4；capture/DATA_CONTRACT.md 为实测证据版）
                                            │ rsync / U 盘 / NAS
                                            ▼
                                  [计算端 · RTX 4090 台式机]  mapping/
                         摄取校验 → 轨迹 → TSDF 融合 → 网格后处理 → Web 控制台
```

```
capture/    采集端（独立可运行；自带 README、使用说明、START 脚本）
mapping/    计算端（独立可运行；install.sh / start.sh / stop.sh / status.sh）
docs/       总体架构、数据协议（main 维护）、开发计划
schemas/    会话 manifest 的 JSON Schema（对应 manifest 0.3-draft）
config/     协议级话题表 insight9_topics.yaml（fw 2.1.5 实测；采集端详细版在 capture/config/）
tools/      协议工具：会话校验 validate_manifest.py、分支边界检查
tests/      协议级测试占位（各端测试代码只保留在本地，不入库）
datasets/   本地会话存放（git 忽略）
```

## 3. 硬件与环境要求

| | 采集端 | 计算端 |
|---|---|---|
| 机器 | Ultra 7 笔记本（已在 WSL2/Linux 上验证） | RTX 4090 台式机（显存 24 GB；与其他任务共享时见 §9） |
| 系统 | Ubuntu 22.04 | Ubuntu 22.04 |
| 软件 | ROS 2 Humble（`rclpy`、`rosbag2`）、系统 Python 3.10（需 `yaml`、`cv2`、`numpy`、`sqlite3`） | 系统 Python 3.10、ROS 2 Humble（读取 bag 需要 `rclpy`/`rosbag2_py`）、NVIDIA 驱动（已验证 580）、`flock` |
| Python 依赖 | 系统包 | 由 `mapping/install.sh` 安装：open3d 0.20（CUDA 版）、flask、jsonschema、mcap、mcap-ros2-support；numpy 保持 1.x（`<2`） |
| 相机 | Insight 9，固件 2.1.5，ROS 域 9，话题前缀 `/camera/camera` | — |
| 浏览器 | Chrome/Chromium（需 WebGL2 硬件加速） | 同左 |

## 4. 安装与配置

**采集端**（无需安装步骤，需要 ROS 2 Humble 已装好）：

```bash
cd capture
./start.sh --check          # 检查 ROS、依赖、端口、数据目录
```
可选环境变量：`INSIGHT_DATA_ROOT`（默认 `~/insight_data/sessions`）、`INSIGHT_PORT`（8080）、`INSIGHT_ROS_DOMAIN_ID`（9）、`INSIGHT_PYTHON`（默认系统 `/usr/bin/python3`，避免 conda 的 python3 抢在 ROS 之前）。详见 `capture/使用说明_视觉建图控制台.md`。

**计算端**：

```bash
cd mapping
./install.sh                # 首次：创建 .venv、安装依赖、检查 ROS/GPU/CUDA；可重复执行
./install.sh --check-only   # 只检查
```
配置（命令行 > 环境变量 `MAPPING_*` > `~/.config/insight-mapping/console.yaml` > `mapping/config/mapping_console.yaml`）：会话目录 `sessions_root`（默认 `~/motion_datasets/mapping/sessions`）、数据目录 `data_dir`、`host`/`port`（默认 `127.0.0.1:8765`）等；详见 `mapping/README.md`。

## 5. 数据采集与质量检测

```bash
cd capture && ./start.sh          # 打开 http://127.0.0.1:8080
```

1. 在控制台确认“相机 / ROS 话题”状态点为绿色，四路预览有画面。
2. 填写会话名称与时长，点“开始录制”；系统**自动先做预检**（失败则拒绝录制）。录制中显示时长、Bag 大小、写入速度、Recorder 心跳；刷新页面或关闭浏览器不影响录制。
3. 手持扫描建议：慢速移动、同一表面多角度多次观测、避开纯白无纹理墙面、细物体要近（目标在图像上宽度 ≥ 7 px）。
4. 录制结束自动**交付**：生成 `quality_report.json`、`SHA256SUMS`、`delivery.json`、`contract/` 快照；可开启“自动质量检测”做丢帧/间隔/时钟诊断。会话异常（Recorder 崩溃、磁盘不足、SHA256 不符、质量报告 FAIL）一律标 FAILED，原始 bag 与日志保留。
5. 命令行等价操作：`capture/insight-capture preflight|record|stop|inspect|deliver|monitor|replay|open`（见 `capture/README.md`）。

### 数据协议与会话校验

采集端与计算端只通过会话目录交互，规范见 `docs/DATA_CONTRACT.md`（v0.4，基于采集端实测）。校验一个或多个会话（只读，系统 Python 即可，不需要 `jsonschema`）：

```bash
tools/validate_manifest.py ~/motion_datasets/mapping/sessions/*/        # schema、目录布局、SHA256SUMS、话题角色、extras/
tools/validate_manifest.py --no-sha --json <会话目录>                   # 跳过校验和（快）/ 机器可读，含 mapping_ready
tools/validate_manifest.py --check-profile                              # 协议话题表与采集端配置是否漂移
```

**支持范围**：Insight 9 固件 2.1.5、话题前缀 `/camera/camera`、manifest `0.3-draft`、rosbag2 sqlite3 或 MCAP；已用 `scale_test`、`wall_test`、`room_loop`、`test_object_pc` 四组真实录制验证（均通过，无 `extras/`）。其他固件/命名空间不支持。可选的 `extras/`（事件标记、`reference/reference.yaml` 独立参考测量）由采集端控制台写入，计算端的绝对精度工具直接读取；没有 `extras/` 的旧录制仍然完全可用。

## 6. 数据传输与离线三维重建

**传输**：把采集端 `INSIGHT_DATA_ROOT` 下的整个会话目录复制到计算端的 `sessions_root`，并核对校验：

```bash
rsync -a --info=progress2 user@laptop:~/insight_data/sessions/<会话>/ ~/motion_datasets/mapping/sessions/<会话>/
cd ~/motion_datasets/mapping/sessions/<会话> && sha256sum -c SHA256SUMS --quiet     # 无输出即通过
```

**重建**：

```bash
cd mapping
./start.sh                 # 启动并打印 http://127.0.0.1:8765/
./status.sh                # 服务 / GPU / 会话 / 任务 / 缓存一览
./stop.sh                  # 停止
```
浏览器打开控制台 → 左侧选数据集 → 选模式 → **开始重建**。重建在“核心阶段”（摄取 → 轨迹 → 融合 → 查看资产）完成后**立即显示模型**；网格清理、LOD 与质量评估是独立的后处理任务，不阻塞查看。同一数据集再次重建会复用摄取与轨迹缓存。原始会话在任何阶段都不会被修改；摄取阶段校验 `SHA256SUMS`，校验失败的会话被拒绝。

## 7. 三档重建模式与参数

三种模式只是已有参数的命名预设，显式给出的参数会覆盖预设；**请求的体素永远不会被静默改变**。

| 模式 | 体素 | 后处理 | 用途 |
|---|---|---|---|
| 快速 `fast` | 20 mm | 无 | 现场确认覆盖率与可用性 |
| 标准 `standard`（默认） | 10 mm | 核心完成后手动触发 | 日常使用 |
| 精细 `fine` | 10 mm | 核心完成后自动排队完整后处理并导出 GLB | 交付 |

常用参数（网页“高级参数”，其余见 `mapping/docs/P15_CONSOLE.md`）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `voxel` | 0.01 m | TSDF 体素边长；越小越细、显存和耗时越大 |
| `fusion_mode` | `auto` | `monolithic` 单块 / `blocks` 分块（大场景，显存受控）/ `auto` 按显存预算自动选择；单块 OOM 时自动改分块重试，体素不变 |
| `route` / `loops` | `fused` / 开 | 轨迹来源：VIO 旋转 + 视觉平移 + 回环（`vio` 仅用 VIO） |
| `depth_min` / `depth_max` | 0.25 / 3.0 m | 深度滤波范围 |
| `min_weight` | 5 | 表面提取所需累计权重，越大越干净、越保守 |
| `gpu_budget_mib` | 0（自动） | GPU 峰值预算；口径为作业进程树 nvidia-smi 显存 |
| `mesh_post` 等 | 开 | 清理漂浮碎片/退化面、填补小孔洞、生成 LOD1（2 M）/LOD2（0.5 M）三角形 |

## 8. 结果查看与导出

- **查看**：轨道/平移/缩放、预设视角、点云/网格/轨迹图层切换，网格变体 `original / clean / lod1 / lod2`，按高度裁剪（隐藏天花板）、截图。运行详情显示**实际融合路径、实际体素和 GPU 峰值**。
- **测距**：选“测距”，点击模型上两点；点会被精确吸附到**原始（未抽稀）几何**再计算距离，不继承 LOD 误差。结果保存在运行目录 `measurements.json`。距离是“地图内距离”，**不代表绝对精度**。
- **导出**：网格/点云 `ply / pcd / obj / glb / stl`，轨迹 `tum / csv / json`，测量 `json / csv`，整包 `zip`。原始 ply/pcd 原样流式输出。
- 运行产物位于 `mapping/work/console/runs/<run>/`（本地保留，不入库）。

## 9. 常见问题

| 现象 | 处理 |
|---|---|
| 采集端 `start.sh` 报 `rclpy` 找不到 / `importlib` 错误 | 当前 shell 的 `python3` 是 conda/venv：脚本默认用 `/usr/bin/python3`，也可设 `INSIGHT_PYTHON`；确认 `/opt/ros/humble` 存在 |
| 采集控制台显示无相机 | 确认 ROS 域为 9、相机已联网、`ROS_LOCALHOST_ONLY=0`；先 `capture/start.sh --check`；无硬件时 `INSIGHT_MOCK=1` 可演示界面 |
| Depth 约 13.1 Hz | 已知现象（官方标称 15 Hz），显示为 WARN，不是相机故障 |
| 计算端端口 8765 被占用 | `./status.sh` 看是否是自己；`./stop.sh [--force]`，或 `./start.sh --port 8800`。3080 被其他工具占用，勿用 |
| GPU 被占用/显存不足（`gpu_oom`、`voxel_budget`） | GPU 为共享：任务在 `flock` 前排队；`auto` 会自动分块，仍失败时任务明确失败并给出建议——体素由你显式选择，不会被偷偷放大 |
| 数据集被拒绝（SHA256 不符 / `session_rejected`） | 复制不完整或文件损坏：重新复制并 `sha256sum -c`；不要手改原始数据 |
| 浏览器黑屏 / WebGL 错误 | 用 Chrome/Chromium 并开启硬件加速（`chrome://gpu`）；无 GPU 的远程桌面不可用 |
| 任务显示 `failed: interrupted` | 服务被中断/重启：直接重新提交，缓存仍在 |
| 磁盘满 | `mapping/scripts/mapping_clean.sh --list`，再加 `--apply` 删除旧运行/缓存（默认只预览；从不删除原始会话） |
| 墙面起伏、薄物体/细边缺失 | 主要来自原生立体深度：白墙 5–6 mm 起伏、宽度 < 约 7 px（≈ 23 mm × 距离[m]）的物体难以恢复；采集时靠近、多角度、避开纯白墙。这不是后处理参数能修复的 |
| 想知道绝对精度 | 目前**未评估**。按 `mapping/docs/P16_CAPTURE_SIMPLE.md`（卷尺 + 激光测距仪，约 30 分钟）补测参考；在采集端控制台录入的参考（`extras/reference/reference.yaml`）会被计算端的 `absacc` 工具直接读取；估计值不能当作真值 |

### 测试与验收操作流程（无需测试代码）

1. 采集端自检：`cd capture && ./start.sh --check`；无相机时 `INSIGHT_MOCK=1 ./start.sh --daemon`，浏览器能打开界面，再 `./start.sh --stop`。
2. 计算端自检：`cd mapping && ./install.sh --check-only`（应全部 OK）。
3. 启动并重建：`./start.sh` → 打开 URL → 选一个会话，**快速**模式重建，小场景（如 wall_test）约 30 s 内应自动显示模型；`./status.sh` 看到运行记录与 `fusion_path`（路径、实际体素、GPU 峰值）。
4. 测距：点两点，面板显示“精确（原始网格）”徽标；导出一份 `ply` 与 `zip`，确认能打开。
5. 恢复性：重建中途 `./stop.sh`，再 `./start.sh`，该运行显示 `failed: interrupted`，历史与缓存保留；重新提交应更快（日志里 `cache_hit: true`）。
6. 单元/集成测试代码只保留在本地，不随仓库发布。

## 10. 文档索引

| 主题 | 文件 |
|---|---|
| 计算端使用与运维 | `mapping/README.md`、`mapping/docs/P17_OPERATIONS.md` |
| 流水线与模块 | `mapping/docs/PIPELINE.md` |
| 控制台架构与 REST | `mapping/docs/P15_CONSOLE.md` |
| 显存模型与分块融合 | `mapping/docs/P15_LARGE_SCENE.md` |
| 网格质量 | `mapping/docs/P15_MESH_QUALITY.md`、`mapping/docs/P16_VISUAL_QUALITY.md` |
| 绝对精度与下一轮采集 | `mapping/docs/P15_ABSOLUTE_ACCURACY.md`、`P16_CAPTURE_SIMPLE.md`、`P16_CAPTURE_FULL.md` |
| 采集端使用/接口/数据规范 | `capture/使用说明_视觉建图控制台.md`、`capture/WEB_CONSOLE_API.md`、`capture/DATA_CONTRACT.md` |
| 总体架构与数据协议 | `docs/ARCHITECTURE.md`、`docs/DATA_CONTRACT.md`（v0.4）、`docs/DEVELOPMENT_PLAN.md`；`schemas/`、`config/insight9_topics.yaml`、`tools/validate_manifest.py` |

## 11. 分支与维护约定

`main` 为发布分支；`feat/capture` 只改 `capture/`，`feat/mapping` 只改 `mapping/`，公共协议与根目录文档由 `main` 维护；检查：`tools/check_boundaries.sh <capture|mapping> [base]`。仅正式业务代码、必要配置、部署脚本和长期维护文档入库；实验数据、测试代码、阶段报告、日志和重建产物只保留在本地。
