# mapping/ — 计算端：离线三维重建与 Web 控制台

消费采集端交付的**会话（Session）**，产出轨迹、点云和网格，并提供 Web 控制台：导入 → 重建 → 查看 → 测距 → 导出。
不连接相机、不含采集端代码。项目总览见仓库根目录 `README.md`；当前版本见 `VERSION`（正式基线 **v1.0.0**）。

> 一页速查：`./install.sh`（首次） → `./start.sh` → 浏览器打开 <http://127.0.0.1:8765/> → `./status.sh` → `./stop.sh`。
> 维护文档：`docs/P17_OPERATIONS.md`（目录、配置键、脚本行为）、`docs/P15_CONSOLE.md`（控制台架构与 REST）、`docs/PIPELINE.md`（流水线与模块）。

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
采集控制台录入的参考（`<会话>/extras/reference/reference.yaml`）会被 `absacc` / `evaluate_run` 直接识别（找不到 `<run>/reference.yaml` 时回退到会话的参考；`absacc import-capture-reference`），需在条目里用 `map:` 关联到建图控制台的测量 id，见 `docs/P15_ABSOLUTE_ACCURACY.md` 第 13 节。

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

## 10. 版本

`VERSION`（1.0.0）是控制台对外报告的版本，对应 Git 标签 `v1.0.0`。算法基线冻结：轨迹、TSDF 权重/截断、网格清理、绝对精度规则不变；请求的体素永不被重试/回退逻辑改变。
`GET /api/app` 返回版本与能力；`./status.sh` 同样显示。

## 11. 已知限制

- **绝对精度未评估**：现有会话没有独立参考；见 §5 与 `docs/P16_CAPTURE_SIMPLE.md`。
- 薄物体（图像上宽度 ≲ 7 px，约 23 mm × 距离[m]）、细边缘和无纹理白墙的平整度受原生立体深度限制，不是后处理能修复的。
- 与采集端 UI 对齐：设计令牌（`p15/web/theme.css` → `GET /api/ui/tokens`）与 `?embed=1` 嵌入约定见 `docs/P15_CONSOLE.md`。
- 数据协议缺口（VIO 话题、各相机 frame id）需在 `main` 的协议文档中补充；见根目录 `docs/DATA_CONTRACT.md` 顶部说明。
