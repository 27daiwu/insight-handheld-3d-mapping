# mapping/ — 离线三维重建（分支 `feat/mapping`）

消费**采集会话（Session）**（协议 `docs/DATA_CONTRACT.md`，由 `main` 维护），产出轨迹、点云和网格，并提供 Web 控制台：导入 → 重建 → 查看 → 测距 → 导出。
不连接相机、不含采集端代码；本分支只修改 `mapping/`。当前版本见 `VERSION`（基线 **V0.1**，Git 标签 `V0.1`）。

> 一页速查：`./install.sh`（首次） → `./start.sh` → 浏览器打开 <http://127.0.0.1:8765/> → `./status.sh` → `./stop.sh`。
> 维护文档（目录、配置键、PID/状态文件、脚本行为、扩展方式）：`docs/P17_OPERATIONS.md`；控制台架构与 REST：`docs/P15_CONSOLE.md`。

## 1. 首次安装

```bash
cd mapping
./install.sh              # 创建 .venv（--system-site-packages）、安装 requirements.txt、检查 ROS 2 / GPU / CUDA，打印清单
./install.sh --check-only # 只检查，不改动任何东西
./install.sh --no-deps    # 只建 venv 和检查，不跑 pip
```

要求：Ubuntu 22.04、Python 3.10（`/usr/bin/python3`）、ROS 2 Humble（读取 bag 需要 `rclpy`/`rosbag2_py`）、NVIDIA GPU + 驱动（RTX 4090 已验证）、`flock`（util-linux）。
numpy / scipy / opencv / psutil / PyYAML 使用系统（apt）版本，pip 只装 open3d 0.20（CUDA 版）、flask、jsonschema、mcap、mcap-ros2-support，且**永远不升级 numpy 到 2.x**（见 `requirements.txt` 的 `# sys:` 标记）。
脚本可重复运行（幂等）。`MAPPING_VENV=/path ./install.sh` 使用其他 venv（之后的 `start.sh` 也要带同一变量）。
RTAB-Map 用户态覆盖层（`scripts/install_rtabmap_userspace.sh`）是**可选**的，控制台不需要。pip 联网失败时安装会明确报错并给出离线安装提示。

## 2. 日常启动

```bash
./start.sh                      # 后台启动，等 API 就绪后打印 URL、数据目录、会话目录、日志路径
./start.sh --port 8800 --open   # 换端口；有图形界面时用 xdg-open 打开浏览器
./start.sh --foreground         # 前台运行（Ctrl-C 停止），便于调试
./status.sh                     # 服务/版本/数据目录与磁盘/会话/GPU（含本服务进程树显存）/任务队列/最近运行（融合路径、GPU 峰值）/缓存/日志尾部
./status.sh --json              # 机器可读
```

无需手工激活 venv 或 ROS：脚本自己处理（`env -i HOME=$HOME PATH=/usr/bin:/bin ./start.sh` 同样可用）。已有实例时 `start.sh` 拒绝再次启动。
启动前会做环境自检（Python 依赖、ROS、GPU、`flock`、数据目录可写与磁盘余量、会话目录、端口是否空闲），失败项以 `[FAIL]` 明确列出。

**配置**（优先级：命令行 > 环境变量 `MAPPING_*` > 用户文件 > `config/mapping_console.yaml` > 内置默认）：

| 键 | 默认 | 说明 |
|---|---|---|
| `sessions_root` | `~/motion_datasets/mapping/sessions` | 采集会话目录（只读） |
| `data_dir` | `work/console` | 运行记录/缓存/日志/PID 所在（相对 `mapping/`） |
| `host` / `port` | `127.0.0.1` / `8765` | 无认证，请保持回环；3080 被其他工具占用，拒绝 |
| `gpu_lock` | `job` | `job`/`stage`/`none`，共享 GPU 的 flock 策略 |
| `gpu_budget_mib` / `log_level` | `0` / `info` | **保留键，当前服务器不读取，设置无效**（显存预算请在网页参数里设，见 `docs/P17_OPERATIONS.md` §8） |
| `keep_runs`、`cache_max_age_days` | 20 / 60 | 清理脚本的默认建议值 |

个人覆盖：复制 `config/mapping_console.example.yaml` 到 `~/.config/insight-mapping/console.yaml`（或 `MAPPING_CONFIG=/path/x.yaml`）。查看最终生效值：`.venv/bin/python -m insight_mapping.p15.config`。

## 3. 数据导入

控制台只读 `sessions_root` 下的目录；把采集端交付的会话**复制或软链**进去即可（每个会话是一个含 `manifest.json` 的目录）：

```bash
ln -s /media/usb/session_20261201_101500  ~/motion_datasets/mapping/sessions/      # 软链（不占空间）
cp -a /media/usb/session_20261201_101500  ~/motion_datasets/mapping/sessions/      # 复制
```

刷新页面（或 `./status.sh`）即可看到。会话必须已 finalize；重建的 ingest 阶段会校验 `SHA256SUMS`，**校验失败的会话被拒绝**（失败码 `session_rejected`，不会进入后续阶段）。
原始会话在任何阶段都不会被修改。校验结果和质量判定（`ok/warn/fail`）显示在数据集列表里。

## 4. 三维重建

在网页左侧选数据集 → 选模式 → 开始。三种模式只是已有参数的命名预设（`docs/P15_CONSOLE.md` §1b）：

| 模式 | 体素 | 后处理 | 用途 |
|---|---|---|---|
| 快速 `fast` | 20 mm | 无 | 现场确认覆盖率，scale 级场景约 30–60 s |
| 标准 `standard`（默认） | 10 mm | core 完成后手动点“后处理” | 日常使用 |
| 精细 `fine` | 10 mm + GLB | core 完成后自动排队后处理 | 交付 |

- **core 完成即可查看**（run 状态 `core_done`），网格清理/LOD/评估是独立的后处理任务，不阻塞查看。
- **体素永不被静默改变**：请求的体素放不下显存时，自动改走分块融合（同体素）；仍失败则任务明确失败并给出建议。
- **进度**：任务面板显示阶段进度、预计时间、GPU/内存；日志坞显示统一日志；`./status.sh` 与 `scripts/logs.sh -f` 在命令行看同样的信息。
- **缓存复用**：同一数据集再次重建会命中 ingest 与轨迹缓存（日志里 `cache_hit: true`），明显更快；清理见 §8。
- 只有一块共享 GPU：一次一个 core 任务，进程通过 `flock /tmp/p15_gpu.lock` 与同机其他 GPU 任务协作。

## 5. 测距（精确拾取）与精度声明

在查看器里选“测距”，点击模型上的两点；系统把点击位置**精确化到原始（未抽稀）网格/点**上再算距离（`pick/refine`，点在原始网格上的残差 ~1e-15 m），不继承显示 LOD 的误差。
结果保存在该 run 的 `measurements.json`，可在导出里取得。

**精度声明**：测距给出的是“模型内部”的几何距离。它**不是**经过独立参考验证的绝对精度。已有会话没有记录独立参考（卷尺/激光/标志板），因此绝对精度**未评估**；
`GET /api/runs/<run>/accuracy` 与界面中的精度等级只在存在独立参考数据时才给出定量声明。获取绝对精度需要按 `docs/P16_CAPTURE_SIMPLE.md`（卷尺+激光）或 `docs/P16_CAPTURE_FULL.md` 实测参考，再用 `absacc` 工具评估。

## 6. 导出

运行详情里的“导出”：`ply / pcd / obj / glb / stl`（网格与点云）、轨迹 `tum / csv / json`、测量 `json`、以及打包 `bundle zip`。命令行：`GET /api/runs/<run>/export?...`（见 `docs/P15_CONSOLE.md`）。
导出文件由原始高精度数据转换并缓存在 `runs/<run>/viewer_cache/exports/`。

## 7. 停止 / 重启

```bash
./stop.sh           # 优雅停止：SIGTERM 服务器 → 任务进程组终止 → 超时后 SIGKILL；清除 PID 文件；不留孤儿流水线/flock 进程
./stop.sh --force   # 几秒后直接 SIGKILL；也可用于停止“不是由 start.sh 启动”的旧控制台
./start.sh          # 再启动
```

只会操作 PID 文件记录的服务器及其子进程/进程组，从不使用 `pkill -f` 之类的宽泛匹配，不会碰其他用户/其他程序的进程。
服务器被 `kill -9` 或断电后再 `./start.sh`：未完成的任务被标记为 `failed`（`error=interrupted`，历史保留，缓存保留，重新提交会很快）。

## 8. 缓存与历史管理

- `./status.sh` 列出每个数据集缓存的大小；运行列表在网页“历史”中，也可 `DELETE /api/runs/<run>`。
- `scripts/mapping_clean.sh` 列出/删除旧运行与缓存，**默认只预览（dry-run）**，加 `--apply` 才删除；永不触碰原始会话；有运行中/排队任务的数据集受保护。

```bash
scripts/mapping_clean.sh --list                                     # 清单（每个数据集的运行与缓存大小）
scripts/mapping_clean.sh --failed --keep-last 5 --old-caches        # 预览：失败运行 + 超出最近 5 个的运行 + 久未使用的缓存
scripts/mapping_clean.sh --run 190653__v7mm --apply                 # 删除指定运行（唯一子串即可）
scripts/mapping_clean.sh --cache wall_test --apply                  # 只删某个数据集的缓存（下次重建会重新读 bag，ingest 2.6 s、轨迹 1.6 s，之后命中缓存分别降到 0.6/0.4 s）
scripts/mapping_clean.sh --caches --apply                           # 删除所有数据集缓存
```
- 日志：网页日志坞；`GET /api/logs?run=&level=&q=&since=`；命令行 `scripts/logs.sh [--run R] [--level warn] [--grep TEXT] [-n 200] [-f]`（服务器关闭时直接读磁盘上的 JSONL 日志）；`scripts/logs.sh --raw` 是服务器进程的原始 stdout/stderr。

## 9. 常见故障处理

| 现象 | 处理 |
|---|---|
| `port 8765 is busy` | `./status.sh` 看是否是自己的控制台（`./stop.sh [--force]`）；否则 `./start.sh --port 8800` 或在配置里改 `port`。3080 被其他工具占用，禁止使用。 |
| GPU 被占用 / 显存不足（失败码 `gpu_oom`、`voxel_budget`） | 共享 GPU：任务会在 `flock` 前排队（`waiting_gpu`）；`nvidia-smi` 看谁在用。放不下时系统自动分块，仍失败则降低 `gpu_budget_mib` 之外的占用或换更粗体素（体素由你显式选择，不会被静默放大）。 |
| `ROS 2 ... not importable` | 安装 `ros-humble-desktop`（apt）；`./install.sh --check-only` 复查。读 bag 必须有 `rclpy`/`rosbag2_py`。 |
| 浏览器黑屏 / WebGL 错误 | 用 Chrome/Chromium，开启硬件加速（`chrome://gpu` 看 WebGL2）；远程桌面/无 GPU 的会话会失败；点云太大时先用“快速”模式。 |
| 任务显示 `failed: interrupted` | 服务器被中断/重启（`stop.sh` 时有任务在跑、`kill -9`、断电）：直接重新提交，缓存仍在。`stop.sh` 前最好等任务结束或先在网页取消。 |
| 磁盘满 | `./status.sh` 看 `disk free`；`scripts/mapping_clean.sh --list`，再 `--failed --keep-last N --caches --apply`；room 级一次重建约 1–2 GB。 |
| 数据集被拒绝（SHA256 不符 / `session_rejected`） | 复制不完整或文件损坏：从采集端重新复制并核对 `SHA256SUMS`；不要手改原始数据来“通过”校验。 |
| `start.sh` 报某个 Python 模块缺失 | `./install.sh`；若用了 `MAPPING_VENV`，运行 start 时也要设置。 |
| 想看服务器为什么起不来 | `scripts/logs.sh --raw -n 50`，或 `work/console/run/server.out`。 |

## 10. 版本与基线

`VERSION`（0.1.x）是控制台对外报告的版本；基线 **V0.1** = Git 标签 `V0.1`（算法基线冻结：轨迹、TSDF 权重/截断、网格清理、绝对精度规则不变；请求的体素永不被重试/回退逻辑改变）。
`GET /api/app` 返回版本与能力；`./status.sh` 同样显示。

## 11. 下一步

- 与采集端 UI 对齐：设计令牌（`p15/web/theme.css` → `GET /api/ui/tokens`）与 `?embed=1` 嵌入约定，见 `docs/P15_CONSOLE.md` §13。
- 绝对精度需要**真实独立参考**才能评估（见 `docs/P15_NEXT_CAPTURE_REQUIREMENTS.md`）。
- 数据协议缺口（VIO 话题、各相机 frame id）需 `main` 补充。

---

# 附录：技术模块参考（原 README，英文）

## Environment (manual set-up, equivalent to `install.sh`) (no system packages were installed)
```
source mapping/scripts/env.sh                 # ROS 2 Humble + user-space RTAB-Map/MCAP overlay (if installed)
mapping/scripts/install_rtabmap_userspace.sh  # one-off, no root: apt-get download + dpkg-deb -x into ~/.local/opt/ros-extra
cd mapping && virtualenv --system-site-packages -p /usr/bin/python3 .venv   # python3-venv is not installed
.venv/bin/pip install open3d jsonschema pytest "numpy<2"
```
Tested: Ubuntu 22.04, Python 3.10, ROS 2 Humble, Open3D 0.20.0 (pip, CUDA build), RTX 4090, driver 580 (untouched).

## Usage
```
.venv/bin/python -m insight_mapping.cli validate  <session_dir>
.venv/bin/python -m insight_mapping.cli run       <session_dir> --out <out_dir> [--backend custom|rtabmap_vio|rtabmap_odom] [--sensor rgbd|stereo] [--tsdf-backend tensor-cuda] [--no-texture]
.venv/bin/python -m insight_mapping.cli make-fixture synthetic|tum --root <dir> --id <name> [--tum-dir ...]   # test Session + <id>_gt.npz
.venv/bin/python -m insight_mapping.cli extract   <session_dir> --out <out_dir>      # needed once before backend/compare
.venv/bin/python -m insight_mapping.cli compare   <session_dir> --work <out_dir> --out <cmp_dir> --gt <id>_gt.npz [--sensor stereo] [--analytic]
mapping/scripts/sweep_rtabmap.sh ...                                                   # parallel RTAB-Map parameter sweeps
.venv/bin/python -m insight_mapping.cli bench-gpu <session_dir> --out <out_dir> --trajectory <out_dir>/trajectory.csv
.venv/bin/python -m insight_mapping.cli verify    <out_dir>
.venv/bin/python -m pytest -q                    # all tests (~2.5 min, uses synthetic + TUM fr1/desk if present)
```
`--allow-missing imu` downgrades a missing mandatory stream (needed only for public datasets without IMU).

## Pipeline
| Stage | Module | Notes |
|---|---|---|
| Session load/validate | `session.py` | schema from `../schemas/`, requires `finalized`; logical streams (rgb/depth/left/right/vio_image/vio_100hz/imu/…) resolved from `manifest.streams` via `config/topic_map.yaml` (provisional until `main` verifies real topic names) |
| Bag parse / extract | `bagio.py`, `extract.py` | MCAP or SQLite3; original ROS header stamps kept in every CSV/file name; depth → uint16 mm |
| Quality report | `quality.py` | rates, gaps, drops, header-vs-bag time, image↔VIO / RGB↔Depth / L↔R sync, VIO jumps, intrinsics sanity, TF connectivity, stereo baseline (P vs TF), **RGB/Depth alignment verdict** |
| Frame validation | `slam/frames.py` | tests 4 hypotheses of VIO pose / extrinsic direction against vision (PnP); a mismatch aborts the run |
| VIO → camera trajectory | `slam/vio.py` | `T_odom_cam = T_odom_body @ T_body_cam`; `vio_image` paired within 5 ms, else `vio_100hz` interpolation, never extrapolated |
| Loop closure + pose graph | `slam/pipeline.py`, `slam/vo.py`, `slam/posegraph.py` | VIO-seeded keyframe graph, ORB + depth-PnP verified loops, robust SE(3) graph optimisation (in-repo back-end) |
| RTAB-Map back-end | `rtabmap/backend.py`, `backends.py` | real `rtabmap_slam`/`rtabmap_odom` nodes, lock-step replay; `rtabmap_vio` (external VIO odometry) and `rtabmap_odom` (own rgbd/stereo odometry) |
| Comparison | `compare.py` | 3-way back-end evaluation: ATE/RPE, map accuracy/completeness vs GT-pose map, wall time, RSS |
| Calibration/config | `calib.py`, `calibfiles.py`, `config/topic_map.yaml` | fisheye/plumb_bob rectification, `calibration/` folder fallback, per-run topic/extrinsic/depth-scale overrides |
| Texture / GLB | `recon/texture.py` | view atlas, `mesh_textured.obj` (+mtl/png), `mesh.glb` (z-up → y-up) |
| Reconstruction | `recon/fusion.py` | Open3D `VoxelBlockGrid` TSDF (CPU or CUDA), mesh, view-weighted vertex colours, coloured point cloud |
| GPU evaluation | `recon/bench.py` | measured CPU vs CUDA, GPU memory, equivalence of meshes |

### RGB/Depth rule
RGB and Depth are never assumed aligned. Geometry is integrated from depth in the **depth camera frame**
(`T_world_depth = T_world_rgb(t_depth) @ T_rgb_depth`, TF extrinsic, pose interpolated to the depth stamp);
colour is attached afterwards by projecting into the RGB image through the calibration with a z-buffer visibility test.
If alignment cannot be proven *and* there is no TF between the frames, the run refuses.

## Output (per reconstruction)
`trajectory.csv` (`stamp_ns,tx,ty,tz,qx,qy,qz,qw`, `T_odom_rgbcam`, optical frame), `map.ply`, `map.pcd`, `mesh.ply`, `mesh.obj`,
`reconstruction_report.json` (time, points, faces, RSS, GPU memory, drift/ATE/RPE if ground truth, loop closures, anomalies,
data-quality summary, output verification). GLB later. Intermediate: `extracted/`, `slam/`, `quality_report.json`.
`mesh.ply/obj` carry per-vertex colours; `mesh_textured.obj` / `mesh.glb` use a view atlas (≤24 RGB views as atlas tiles; triangles seen by no view get a neutral tile).
Proposed protocol additions for `main`: `docs/PROTOCOL_PROPOSAL.md`. Measured back-end comparison: `docs/COMPARISON.md`.

## Insight 9 stereo-first phase 1 (`insight_mapping.i9`)
Real-topic MCAP import, stereo/CameraInfo/calibration verification, stereo VO, dense map and quality report straight from a bag:
`python -m insight_mapping.i9 {scan,check,run,scale-check}`. See `docs/I9_STEREO_PHASE1.md` (needs `pip install mcap mcap-ros2-support`).

## P1.3 — real Insight 9 data (`insight_mapping.p13`)
First reconstruction from a real capture dataset (capture-side manifest 0.3-draft, sqlite3, `/camera/camera/*`): see `docs/P13_REAL_DATA_REPORT.md`.
```
.venv/bin/python -c "from insight_mapping.p13.adapt import make_session_view as m; m('<capture dataset>', 'work/p13/sessions')"   # verifies SHA256SUMS, raw data untouched
# extract with config/topic_map_insight9_fw215.yaml, then:
.venv/bin/python -m insight_mapping.p13.route vio_jumpfix        # VIO + RGB-D fusion -> map.pcd/ply, mesh.ply, trajectory.tum, route_report.json
.venv/bin/python scripts/p13_rtabmap_run.py <name> <vio|own> <rgbd|rgbd_left|stereo> <out_dir> [rgb_scale=0.4]   # RTAB-Map routes
.venv/bin/python -m insight_mapping.p13.route rtab:<name>:opt    # fuse an RTAB-Map trajectory + metrics
```
Sensor mode `rgbd_left` = left IR + native depth (pixel-aligned); `rgb_scale` down-scales the 1088x1920 RGB fed to RTAB-Map. No absolute accuracy is claimed (no scale reference in the dataset).

## P1.4 — reconstruction quality optimisation (`insight_mapping.p14`)
One-click reconstruction of any capture session (SQLite3 or MCAP, read-only): see `docs/P14_QUALITY_REPORT.md`.
```
.venv/bin/python -m insight_mapping.p14.mapit <capture session dir> --out <out_dir> [--voxel 0.01] [--route fused|vio|p13] [--baseline]
# -> map.pcd map.ply mesh.ply map.glb trajectory.tum trajectory.csv mapping_report.json viewer.html figures/
```
| Module | Role |
|---|---|
| `p14/bagraw.py`, `p14/ingest.py` | raw SQLite3/MCAP reader, SHA256, empty/decode-failure accounting, calibration/sync checks, extraction |
| `p14/traj.py` | VIO rotation + IR/depth visual translation + verified loop closures, robust (VIO glitch detection), loop CV |
| `p14/depthq.py`, `p14/tsdf.py`, `p14/geomq.py` | depth noise analysis / filters, weighted CUDA TSDF (adaptive truncation), non-saturating map metrics |
| `p14/routes.py`, `p14/compare_maps.py`, `p14/evalq.py`, `p14/scale_report.py` | route and map comparisons (GT-free metrics) |
| `p14/baseline.py` | frozen P1.3 algorithm on any session; `p14/viewer.py` offline WebGL viewer |

## P1.5 — compute-side productisation (`insight_mapping.p15`)
```
scripts/p15_console.sh [--port 8765] [--sessions-root ~/motion_datasets/mapping/sessions] [--data-dir work/console]   # Web 3-D reconstruction console (127.0.0.1)
.venv/bin/python -m insight_mapping.p15.pipeline <session> --out <run_dir> --work <cache_dir> --params p.json         # same pipeline without the server
.venv/bin/python -m insight_mapping.p15.meshq {analyze,cleanup,decimate,postprocess} ...                              # mesh diagnostics / clean-up / LODs
.venv/bin/python -m insight_mapping.p15.absacc {template,check-reference,scale,depth,report,selfcheck} ...            # absolute scale / depth evaluation
```
| Topic | Module | Doc |
|---|---|---|
| Console (Flask backend, jobs, resource monitor, unified log, REST/SSE, static WebGL2 UI in `p15/web/`) | `p15/server.py jobs.py monitor.py logbus.py assets.py exports.py pipeline.py params.py web/` | `docs/P15_CONSOLE.md` |
| Mesh quality (holes, floaters, breakage, texture check, clean-up, decimation; originals never modified) | `p15/meshq*.py` | `docs/P15_MESH_QUALITY.md` |
| Block-wise TSDF with GPU budget (same voxel size, bounded VRAM) | `p15/blocktsdf.py budget.py bt_*.py` | `docs/P15_LARGE_SCENE.md` |
| Absolute scale / depth accuracy tooling (evidence grades; self-consistency is never reported as accuracy) | `p15/absacc.py abs_*.py`, `config/p15_reference_template.yaml` | `docs/P15_ABSOLUTE_ACCURACY.md`, `docs/P15_NEXT_CAPTURE_REQUIREMENTS.md` |

Absolute accuracy of the existing sessions is **not evaluated** (no independent reference was recorded); see the next-capture requirements.

## P1.6 — product experience and absolute-accuracy preparation
- Console: three modes (快速 / 标准 / 精细), model shown as soon as the core phase is done, post-processing as an independent job, honest `fusion_path` (requested vs actual voxel, path, measured GPU peak; the voxel is never silently coarsened), exact picking on the original geometry (`/pick/refine`, `/pick/ray`) — see `docs/P15_CONSOLE.md`.
- Visual-quality tooling (`insight_mapping/p16/`: surface noise, edge completeness, texture sharpness, small-scale UV patches; outputs are additional files with a sha256 manifest) — see `docs/P16_VISUAL_QUALITY.md`.
- Absolute accuracy: `absacc retro-sheet / retro-import / evaluate-run / marker-sheet`; capture plans split into `docs/P16_CAPTURE_SIMPLE.md` (tape + laser) and `docs/P16_CAPTURE_FULL.md` (full metrology), index in `docs/P15_NEXT_CAPTURE_REQUIREMENTS.md`. Absolute accuracy of the existing sessions remains **NOT EVALUATED** until real references exist.
