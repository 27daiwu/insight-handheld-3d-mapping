# P1.7 运维与维护文档（启动器 / 配置 / 状态文件 / 脚本）

面向维护者。用户向的步骤见 `mapping/README.md`；控制台内部架构与 REST 见 `docs/P15_CONSOLE.md`。

## 1. 文件布局

```
mapping/
  install.sh start.sh stop.sh status.sh      统一入口（均为 bash 薄封装 → scripts/mapping_ops.py）
  requirements.txt                           直接依赖（见 §6）
  VERSION                                    控制台版本（0.1.x；/api/app 与 status.sh 读取）
  config/mapping_console.yaml                仓库默认配置（提交）
  config/mapping_console.example.yaml        个人覆盖示例
  scripts/_common.sh                         被 source：MAPPING_DIR / VENV / PY / need_venv / ros_env
  scripts/mapping_ops.py                     所有逻辑：start stop status check logs clean reqs
  scripts/logs.sh  scripts/mapping_clean.sh  日志查询 / 清理（dry-run 默认）的封装
  scripts/env.sh                             ROS 2 Humble（+可选用户态覆盖层）环境（原有，被复用）
  scripts/p15_console.sh                     原有的低层启动器（前台，无 PID 管理），仍可用
  insight_mapping/p15/config.py              配置加载（脚本与 Python 共用）
<data_dir>/                                  默认 mapping/work/console（已被 .gitignore 的 work/ 覆盖）
  run/console.pid                            服务器 PID（start.sh 写，stop.sh 删）
  run/console.json                           元数据：pid、url、port、data_dir、版本、启动时间、命令行、配置文件
  run/server.out[.1]                         服务器进程 stdout/stderr（Flask 访问日志、异常栈）；>20 MB 时轮转一份
  server.log                                 结构化应用日志（JSONL，logbus）
  runs/<run_id>/ cache/<dataset>/ imported/  见 P15_CONSOLE.md §3
```

## 2. 配置

加载顺序（后者覆盖前者）：内置默认 → `config/mapping_console.yaml` → 用户文件（`$MAPPING_CONFIG`，缺省 `~/.config/insight-mapping/console.yaml`，后者可不存在，前者指定了就必须存在）→ 环境变量 `MAPPING_<KEY>` → 命令行（`start.sh/stop.sh/status.sh --port/--host/--data-dir/--sessions-root/--gpu-lock`）。
未知键、非法值（端口范围、枚举）→ 退出码 2 并指出来源文件；端口 3080 被拒绝。文件/环境变量中的相对路径相对 `mapping/`，命令行中的相对路径相对当前目录。
YAML 优先用 PyYAML，缺失时用内置的最小解析器（顶层 `key: value` + 一层嵌套映射）。

| 键 | 默认 | 作用 | 如何传给服务器 |
|---|---|---|---|
| `sessions_root` | `~/motion_datasets/mapping/sessions` | 原始会话（只读） | `--sessions-root` |
| `data_dir` | `work/console` | 全部可写数据 | `--data-dir` |
| `host`、`port` | `127.0.0.1`、`8765` | 监听地址（非回环会警告：无认证） | `--host/--port` |
| `gpu_lock` | `job` | `job`/`stage`/`none` | `--gpu-lock` |
| `gpu_budget_mib` | `0` | 保留键 | 环境变量 `MAPPING_GPU_BUDGET_MIB`（**服务器未消费，无效**，见 §8） |
| `log_level` | `info` | 保留键 | 环境变量 `MAPPING_LOG_LEVEL`（**服务器未消费，无效**） |
| `keep_runs` | `20` | `mapping_clean.sh --keep-last`（不带数字）的默认 N | 仅脚本 |
| `cache_max_age_days` | `60` | `--old-caches`（不带数字）的默认天数 | 仅脚本 |
| `start_timeout_s` / `stop_timeout_s` | 40 / 20 | 等待就绪 / 优雅停止秒数 | 仅脚本 |
| `extra_results` | `{}` | `名称: 路径` → `--extra-results` | `--extra-results` |

调试：`.venv/bin/python -m insight_mapping.p15.config [--json|--shell]` 显示最终值及来源。

## 3. 脚本行为

### install.sh
基础解释器：`$MAPPING_PYTHON`，否则 `/usr/bin/python3.10`、`/usr/bin/python3`（避免 PATH 里的 conda python 3.14）。venv：`virtualenv --system-site-packages`（PATH 或 `~/.local/bin`），否则 `python3 -m venv --system-site-packages`（需要 python3-venv）。
依赖：`scripts/mapping_ops.py reqs` 先过滤 `requirements.txt` 中标 `# sys:<module>` 且系统已提供的行（apt 的 numpy/scipy/opencv/psutil/yaml 不会被 pip 副本遮蔽），再 `pip install -r`；安装后断言 numpy 为 1.x。最后 `check --deep`：逐个子进程真实导入、ROS 2（经 `scripts/env.sh` 导入 `rclpy rosbag2_py sensor_msgs`）、`nvidia-smi`、open3d CUDA、`flock`、Chrome（可选）。退出码：0 全部通过，2 检查失败/环境缺失，3 pip 失败。

### start.sh
`need_venv` → source `env.sh` → `mapping_ops.py start`：检测已有实例（见 §4）→ 环境自检（含端口是否可绑定）→ `Popen(start_new_session=True)` 启动 `python -u -m insight_mapping.p15.server <args>`（stdout/stderr → `run/server.out`）→ 写 PID/元数据 → 轮询 `/api/app`，不存在则 `/api/datasets` 直到 200（默认 40 s）→ 打印 URL/路径。退出码：0 成功；2 配置/自检失败；3 已在运行；5 进程启动即退出（打印日志尾）；6 超时未就绪（进程保留，需手动 `stop.sh`）。`--foreground`：写 PID 后 `exec` 服务器（Ctrl-C 停止；PID 文件在服务器退出后变为陈旧，下次启动自动清理）。`--open`：有 `DISPLAY/WAYLAND_DISPLAY` 且有 `xdg-open` 时打开浏览器。

### stop.sh
1. 找实例（§4）。无 PID 文件但端口上是本模块的服务器 → 需要 `--force` 才会停（退出码 4）。
2. 记录服务器的全部后代进程及其进程组（任务子进程在自己的 session/进程组里：`flock → pipeline`）。
3. `SIGTERM` 服务器（服务器 atexit 终止任务进程组并把运行标记为 `failed: interrupted`）；最多等 `stop_timeout_s`（`--force`：3 s），超时 `SIGKILL`。
4. 对记录的后代：先 `SIGTERM` 其进程组，4 s 后仍活的 `SIGKILL`（逐个核对 PID + 创建时间，防 PID 复用）。
5. 删除 PID 文件，等端口释放，打印核对结果；全部干净退出码 0，否则 1。
**不使用任何命令行模式匹配杀进程**；只处理“PID 文件里的那个服务器 + 它的后代”。服务器被 `kill -9` 后遗留的孤儿任务不由 stop.sh 处理，而是由下一次服务器启动时 `RunStore.mark_interrupted/_kill_orphan` 按 `run.json` 里记录的 pid 清理。

### status.sh
`status.sh [--json] [--fast] [--lines N]`：服务（up/down、pid、是否受管、运行时长、URL、API 是否应答）、版本（`/api/app` → `VERSION` → 包版本）、数据目录与磁盘余量、会话目录与数据集（质量、SHA256、有无缓存、运行数，服务器运行时来自 `/api/datasets`，否则只统计目录）、GPU（`nvidia-smi` 名称/显存/利用率 + 我们进程树的 per-pid 显存）、任务队列（运行时来自 `/api/jobs`：running/queued/failed 计数；否则读 `run.json`）、缓存大小（`du`，`--fast` 跳过）、`run/server.out` 去掉 200/404 访问日志后的尾部。同时列出最近 N（`--runs`，默认 5）个运行：状态、模式、融合路径徽标（`fusion_path.badge`）与统一口径的 GPU 峰值，以及 `/api/app` 的名称/版本/api_version/基线/能力数。退出码：0 服务在运行，1 未运行。

### scripts/logs.sh
`--run R`（可用唯一子串）、`--level debug|info|warn|error`、`--grep 文本`、`-n N`、`-f` 跟随。服务器运行 → `/api/logs`（含 `since` 增量）；否则读 `server.log` / `runs/<run>/job.log`；`--disk` 强制读文件；`--raw` 读服务器 stdout/stderr 文件（`-f` 用 `tail -F`）。

### scripts/mapping_clean.sh
默认只预览。选择器（可组合，取并集）：`--failed`（failed/cancelled 运行）、`--older-than DAYS`、`--keep-last [N]`（每个数据集只保留最新 N 个运行）、`--run ID`（可重复，子串）、`--caches`（全部数据集缓存）、`--cache DATASET`（某个数据集的缓存，子串，可重复）、`--orphan-caches`（sessions_root 中已不存在的会话缓存）、`--old-caches [DAYS]`（目录及其运行都超过 N 天未动）、`--old-logs`（轮转的 console 日志）。`--list` 打印清单。保护：`running/queued` 的运行不会被选中；有活动运行的数据集的缓存不会被选中；所有路径必须解析到 `data_dir` 之内；`data_dir` 与 `sessions_root` 重叠则拒绝运行；永不删除原始会话。服务器运行时运行目录通过 `DELETE /api/runs/<id>` 删除（保持内存状态一致），否则直接 `rmtree`。缓存删除后只是下次重建重新 ingest/轨迹，结果不受影响。

## 4. 实例识别（“同一个控制台”）

1. PID 文件里的 pid 存活且命令行含 `insight_mapping.p15.server` → 受管实例。
2. 否则 `net_connections` 找到监听配置端口的进程，若命令行含该模块 → 未受管实例（旧方式启动，如 `scripts/p15_console.sh`）。
3. 端口被其他程序占用 → `start.sh` 的自检报 `port N is busy (held by pid …)` 并退出 2；**绝不动它**。
PID 文件陈旧（进程不存在或不是服务器）时自动忽略/清除。同一 `data_dir` 的 PID 文件天然防止同配置多实例；不同端口 + 不同 `data_dir` 可并行（测试用）。

## 5. 缓存 / 历史 / 重启行为（已端到端验证，见验收报告）

- 缓存键：`cache/<dataset>/ingest.digest`（SHA256SUMS 摘要）与 `traj_<hash>`（摘要 + TrajConfig）；同数据集同参数再次重建 ingest/trajectory 阶段 `cache_hit: true`。
- 历史：`runs/<id>/run.json` 持久化；服务器重启后列表完整。
- 重启：`queued/running` → `failed`，`error=interrupted`，`failure.code=interrupted`，附“重新提交”的建议；孤儿任务进程（按 run.json pid，且命令行含 `insight_mapping.p15.pipeline`/`p15_gpu.lock`）被终止。

## 6. requirements.txt 约定

- 一行一个**直接**依赖；传递依赖由 pip 解析（open3d 0.20 拖入 dash/plotly/ipywidgets 等，约 1.2 GB venv，主要是 open3d 400 MB wheel）。
- venv 内安装的包用 `==` 固定（open3d、flask、jsonschema、mcap、mcap-ros2-support）；系统提供的包用范围并带 `# sys:<module>` 标记。
- numpy 必须 `<2`；升级任一固定版本前先跑 `tests/test_p15_backend.py tests/test_p16_backend.py`。
- 未列入：matplotlib / Pillow（仅离线图表工具，系统已有）、pytest（测试）、ROS 2（apt）、RTAB-Map（可选覆盖层）。

## 7. 故障排查（维护视角）

| 现象 | 查看 |
|---|---|
| `start.sh` 退出码 5/6 | `run/server.out` 末尾（导入错误、端口竞态、数据目录权限） |
| 状态显示 DOWN 但端口被占 | `ss -ltnp | grep :PORT`；若是本服务器的旧实例：`./stop.sh --force` |
| 停止后仍有 `flock`/`pipeline` 进程 | `ps -eo pid,ppid,pgid,cmd --forest`；命令行含本 `data_dir/runs/…` 的才是我们的；`kill -TERM -<pgid>`；之后 `./start.sh` 会处理 run.json 状态 |
| 浏览器连接被拒 | host 是否为回环；`status.sh` 的 `api` 是否 ok |
| 配置不生效 | `python -m insight_mapping.p15.config` 看值的来源（命令行 > env > 用户文件 > 仓库文件） |
| `install.sh` 退出 3 | pip 网络失败；可离线：`pip download -r requirements.txt -d wheels/` 后 `pip install --no-index --find-links wheels -r requirements.txt` |

## 8. 扩展与已知限制

- **优雅停止时有任务在运行**：服务器会把该运行标成 `failed`/`error=interrupted`，但（`jobs.shutdown` 路径）不写 `failure` 对象（无 `code/suggestion`）；下次启动的 `mark_interrupted` 只处理仍是 queued/running 的运行，所以这条记录不会补上建议文字。功能无影响，网页仍显示 failed:interrupted。建议停止前先等任务结束/取消。`kill -9` 的情形则有完整的 `failure`（code=interrupted + 建议）。
- 验收中观测到：服务器被 `kill -9` 后流水线子进程随管道关闭自行退出（无孤儿）；若将来出现孤儿，下一次启动按 run.json 里的 pid 清理。

- 新增配置键：在 `p15/config.py` 的 `DEFAULTS`/`_coerce` 登记 → 在 `mapping_console.yaml` 写默认 → 需要传给服务器的在 `server_args()`（CLI 参数）或 `server_env()`（环境变量）里加。
- `gpu_budget_mib`、`log_level` 是**保留键**（示例配置中已注释掉），目前只以环境变量 `MAPPING_GPU_BUDGET_MIB` / `MAPPING_LOG_LEVEL` 传出；服务器（`server.py`/`jobs.py`，P1.7 中归 M）读取它们之前这两个键不起作用（任务里的显存预算仍由网页参数 `gpu_budget_mib` 决定）。
- 新增子命令：在 `scripts/mapping_ops.py` 加 `cmd_xxx` 与 `add_parser`，再写一行 bash 封装（`scripts/_common.sh` + `exec "$PY" "$OPS" xxx "$@"`）。
- 服务器是 Flask 开发服务器（线程），仅限本机使用；不要暴露到网络。
- `status.sh` 的缓存大小用 `du`，room 级缓存较多文件时需数秒（`--fast` 跳过）。
