# P1.5 三维重建控制台（计算端产品化）

Web 控制台 = Flask 服务 + 任务管理 + 资源监控 + 统一日志 + 资产/导出生成 + 分阶段重建流水线。前端（`insight_mapping/p15/web/`）是无构建步骤的纯静态 JS/CSS，自带 WebGL2 渲染，不依赖 CDN。
本文是维护文档：架构、启动、目录模型、REST/SSE 参考、参数表、数据格式、排错。

## 1. 架构

```
浏览器 (p15/web) ──HTTP/SSE──► p15.server (Flask, threaded)
                                 ├─ runs.py      运行登记（原生 run + 只读导入 run）、run.json、测量
                                 ├─ datasets.py  原始 session 列表/详情（只读）
                                 ├─ assets.py    P15 二进制容器、点/网格 LOD、轨迹 JSON、layers 清单（懒生成 + 锁）
                                 ├─ plyio.py     二进制 PLY memmap 读取 / PLY·PCD 写出
                                 ├─ exports.py   ply/pcd/obj/glb/stl、tum/csv/json、bundle zip
                                 ├─ logbus.py    统一日志（序号、级别、JSONL 持久化、SSE 扇出、查询）
                                 ├─ monitor.py   1 Hz 资源采样（psutil + nvidia-smi）、历史环形缓冲
                                 ├─ params.py    参数 schema / 服务器端校验
                                 └─ jobs.py      任务队列 + 子进程管理
                                          │ subprocess（独立进程组，flock /tmp/p15_gpu.lock）
                                          ▼
                              p15.pipeline（CLI，可脱离服务器单独运行）
                              ingest → trajectory → fusion → mesh_post → assets → evaluate
                              调用 p14.ingest / p14.traj / p14.tsdf(或 p15.blocktsdf) / p15.meshq / p14.geomq
```

要点：

- `p14/` 与所有历史文件被冻结，流水线只做包装：与 `p14.mapit.run` 调用相同的函数、相同的配置，因此相同参数得到相同的点数/三角形数（浮点原子累加会使文件字节和指标末位有 1e-9 量级差异）。
- 任务 = 一个子进程；服务器重启不会丢失状态：`run.json` 持久化，重启时 `queued/running` 的运行被标记为 `failed`，`error="interrupted"`，遗留子进程会被终止。
- GPU 队列：进程内单队列（一次一个 GPU 任务），并且子进程命令被 `flock /tmp/p15_gpu.lock` 包裹，以便与同机其他使用 flock 的进程协作；在拿到锁之前任务显示 `queued`，`waiting_gpu=true`。
- 原始 session 严格只读：流水线只读取 session 目录（p14.ingest 自带 raw_untouched 校验），服务器不会写入 `--sessions-root`。

## 2. 启动

```bash
cd mapping
scripts/p15_console.sh                       # 等价于下面的命令（会先 source ROS 环境：bag 读取需要 rclpy）
.venv/bin/python -m insight_mapping.p15.server \
    [--host 127.0.0.1] [--port 8765] \
    [--sessions-root ~/motion_datasets/mapping/sessions] \
    [--data-dir mapping/work/console] \
    [--extra-results NAME=PATH ...] \
    [--gpu-lock job|stage|none]
```

| 选项 | 默认 | 说明 |
|---|---|---|
| `--host` | `127.0.0.1` | 仅本机访问。绑定回环地址时会校验 `Host` 头（防 DNS rebinding）；非 GET 请求校验 `Origin`（防跨站请求）。 |
| `--port` | `8765` | 3080 属于其他工具，拒绝使用。 |
| `--sessions-root` | `~/motion_datasets/mapping/sessions` | 含 `session_*/manifest.json` 的目录，只读。 |
| `--data-dir` | `mapping/work/console` | 缓存、运行、导入 run 的派生数据、`server.log`。 |
| `--extra-results NAME=PATH` | — | 把已有结果目录（如 `work/p14/final/scale_test`）登记为只读 run `NAME`，可重复。 |
| `--gpu-lock` | `job` | `job`：整个流水线子进程包在 `flock /tmp/p15_gpu.lock` 内；`stage`：仅融合阶段在流水线内部持锁（CPU 阶段不阻塞他人）；`none`：不加锁（仅测试）。 |

SIGTERM/SIGINT 时服务器会终止运行中的任务进程组。后台运行请使用受管后台进程（不要用 `pkill -f` 匹配命令行）。

### 无服务器直接运行流水线

```bash
.venv/bin/python -m insight_mapping.p15.pipeline <session_dir> --out <run_dir> --work <cache_dir> --params params.json [--gpu-lock stage]
```

任何使用 GPU 的命令都应通过 `flock /tmp/p15_gpu.lock <command>` 运行。

## 3. 目录模型（data-dir）

```
<data-dir>/cache/<dataset_id>/       该数据集所有 run 共享：ingest 缓存（extracted/、ingest_report.json、ingest.digest）
                                     + traj_<hash>/（融合轨迹缓存，键 = SHA256SUMS 摘要 + TrajConfig）
<data-dir>/runs/<run_id>/            run_id = <dataset_id>__<YYYYmmdd_HHMMSS>[__tag]
    run.json                         {run_id, dataset_id, params, state, created, started, finished, job_id, stages, progress, error, summary, versions, resources}
    pipeline_params.json             校验后的完整参数
    job.log                          统一日志（JSON lines）
    map.ply map.pcd mesh.ply         融合原始输出（高精度，融合后不再修改）
    mesh_clean.ply mesh_lod1.ply mesh_lod2.ply mesh_quality.json   网格后处理产物（总是附加文件）
    trajectory.csv trajectory.tum mapping_report.json fuse_report.json
    viewer_cache/                    二进制图层缓存 + exports/ 转换缓存
    measurements.json                测量记录
<data-dir>/imported/<name>/          用 --extra-results 登记的只读结果目录的派生数据（viewer_cache、measurements.json）——绝不写入原目录
<data-dir>/server.log                全局服务器日志（JSON lines）
```

坐标系：VIO 世界系，z 向上，单位米（与 `map.ply` 相同）。查看器可以仅为显示而旋转；存储、导出（默认）、测量都在 VIO 世界系。

流水线重跑时，ingest/轨迹缓存按数据集共享：只改融合参数的重跑跳过 ingest 提取和轨迹优化（只做 SHA256 复核），耗时 = 融合 + 后续阶段。

## 4. REST 参考

除特别说明外返回 JSON；错误为 HTTP 4xx/5xx + `{"error": "..."}`。id 仅允许 `[A-Za-z0-9._-]`（不以 `.`/`-` 开头）。

| 方法 路径 | 说明 |
|---|---|
| `GET /api/datasets` | `[{id, path, size_bytes, storage, duration_s, quality: ok\|warn\|fail\|unknown, sha256_ok, has_cache, status, start_utc, runs}]` |
| `GET /api/datasets/<id>` | 上述字段 + `manifest` 摘要、`topics`（role/name/type/count/hz）、`quality_report` 摘要、`ingest`（缓存的 ingest 判定） |
| `GET /api/params/schema` | 参数 schema（见 §6） |
| `POST /api/jobs` `{dataset, params?, tag?}` | 校验并排队，201 `{job_id, run_id}`；参数错误 400 `{error, errors:[{key,msg}]}` |
| `GET /api/jobs`、`GET /api/jobs/<id>` | job：`{job_id, run_id, dataset, state: queued\|running\|done\|failed\|cancelled, stage, stages:[{name,state,progress,elapsed_s,msg,metrics?}], progress, eta_s, created, started, finished, error, waiting_gpu, queue_pos, summary}`；详情含 `params` |
| `POST /api/jobs/<id>/cancel` | 结束整个进程组（SIGTERM，4 s 后 SIGKILL）；排队中的任务直接取消 |
| `GET /api/logs?run=<id\|*>&since=<seq>&level=&q=&limit=` | `{next, items:[{seq,t,level,src,stage,msg,run}]}`；`level` 为最低级别（`WARN` 返回 WARN+ERROR）；`q` 为大小写不敏感子串 |
| `GET /api/events` | SSE：`log`（日志项）、`job`（job 对象变化）、`resources`（1 Hz 样本）、`run`（run 列表变化 `{run_id,state}`/`{run_id,deleted}`）；连接时先推送当前 job 与资源快照，5 s 心跳注释 |
| `GET /api/resources` | `{t, cpu_pct, cpu_cores, ram_used_mib, ram_total_mib, gpu:{name,util_pct,mem_used_mib,mem_total_mib,temp_c,power_w}\|null, disk_free_gib, job_rss_mib, job_gpu_mib, job_peak_rss_mib, job_peak_gpu_mib, history[120]}` |
| `GET /api/runs` | `[{run_id, dataset_id, created, state, points, triangles, voxel_m, layers, has_mesh_clean, imported, tag, job_id, error}]` |
| `GET /api/runs/<run>` | run.json + `summary` + `mapping_report`（摘要）+ `mesh_quality` + `layer_manifest` + `imported` |
| `GET /api/runs/<run>/layers` | `{bbox, layers:[{id, variants:[{id, points\|triangles, bytes, lod_of?, note}], ...}]}` |
| `GET /api/runs/<run>/layer/points?lod=0\|1\|2` | P15 容器（§7）。lod0 ≤ 1 M 点，lod1 ≤ 4 M，lod2 = 全部点 |
| `GET /api/runs/<run>/layer/mesh?variant=original\|clean\|lod1\|lod2&lod=0\|1\|2\|full[&raw=1]` | P15 容器。`lod` 仅用于显示抽稀（顶点聚类缓存）：lod0 ≤ 1 M 三角形，lod1 ≤ 3 M，lod2/full = 全部三角形（量化）。`raw=1` 直接流式返回该变体的 PLY 原文件（精确数据） |
| `GET /api/runs/<run>/layer/trajectory` | `{stamps_s, positions, quats[x,y,z,w], length_m, n, frame}`（RGB 相机位姿 T_world_rgb） |
| `GET/POST /api/runs/<run>/measurements`、`PATCH/DELETE …/<id>` | 测量 CRUD。POST `{a,b,label?,layer?}`，距离由服务器计算；PATCH `{label?, reference_m?, reference_source?}`，设置参考后返回 `error_m`、`scale_ratio` |
| `GET /api/runs/<run>/export?layer=&variant=&format=[&frame=world\|yup]` | 下载（`Content-Disposition`）。见 §8 |
| `GET /api/runs/<run>/files/<name>` | 白名单原始产物：`map.ply map.pcd mesh.ply mesh_clean.ply mesh_lodN.ply trajectory.csv/.tum mapping_report.json fuse_report.json mesh_quality.json map.glb viewer.html run.json job.log figures/*.png` |
| `DELETE /api/runs/<run>` | 删除运行目录（不触及原始 session 与缓存）；有活动任务 409；导入的只读 run 403 |
| `GET /`、`GET /static/<path>` | UI（`/` → `web/index.html`） |

### 异步构建（202）

点/网格 LOD 容器首次请求时懒生成（持锁、去重、最多 2 个并行）。生成超过约 1.5 s 时返回 **HTTP 202**
`{"state":"building","progress":0.4,"msg":"..."}`（含 `Retry-After: 1`），前端轮询同一 URL 直到 200。流水线 `assets` 阶段会预生成点 LOD0/1/2 与（clean，否则 original）网格 LOD0/1，因此新 run 通常直接 200。

### 缓存头

图层容器带 `ETag`/`Last-Modified`，`Cache-Control: no-cache`（每次条件请求校验，304 无传输）并支持 `Range`。缓存文件名含源文件哈希（名称+大小+mtime），源文件变化自动失效。

## 5. 日志与事件

- 每条日志 `{seq,t,level,src,stage,msg,run}`：`level` ∈ DEBUG/INFO/WARN/ERROR；`src` ∈ `server | pipeline | stage:<name> | gpu | monitor`。
- 持久化：每个 run 的 `job.log`（JSONL：`t,level,src,stage,msg`）+ 全局 `server.log`（多一个 `run` 字段）。
- 流水线 stdout/stderr 逐行捕获；`@@EVENT {json}` 行被解析为阶段事件（`start|progress|done|skipped|failed`），不进日志正文；`OOM`/`CUDA error` 之类行被归为 `gpu` 源的 ERROR。
- GPU 预警：启动前空闲显存小于请求预算时 WARN，由 p14 的自动体素放大处理；监控线程在全卡占用超过 20 GB 时 WARN。
- 进度：融合阶段通过对每帧 `WeightedTSDF.integrate` 的计数得到真实进度（`frame n/N`）；其他阶段为阶段级进度。总进度 = 阶段权重加权；权重与 ETA 优先取同一数据集上一次成功运行的各阶段耗时，没有历史时用默认权重（融合占 50 %）。

## 6. 参数

`GET /api/params/schema` 是唯一权威来源（UI 据此渲染表单；`advanced=true` 默认折叠）。服务器端按 schema 校验类型/范围/选项，并检查交叉约束（`depth_min < depth_max`、`trunc_min ≤ trunc_max`、`trunc_max ≥ 2·voxel`、LOD2 ≤ LOD1、`gpu_budget_mib` 为 0 或 ≥ 1000），未知参数被拒绝。默认值复现 P1.4 `mapit` 的结果。

| 键 | 默认 | 范围/选项 | 说明 |
|---|---|---|---|
| `voxel` | 0.01 | 0.003–0.08 m | TSDF 体素边长；超出显存预算时 p14 自动放大 |
| `route` | fused | fused \| vio | 轨迹：VIO 旋转 + 视觉平移 + 回环优化 / 仅 VIO |
| `loops` | true | | fused 路线下启用回环 |
| `frame_stride` | 1 | 1–20 | 每 N 帧取 1 帧融合 |
| `color` | true | | RGB 上色（z-buffer 遮挡判断） |
| `fusion_mode` | monolithic | monolithic \| blocks \| auto | 单体 TSDF / 分块 TSDF（`p15.blocktsdf.fuse_session_blocks`）/ auto：先用 p14 的 dry pass（`plan_allocation`）估算体素块数，再用 `p15.budget` 内存模型预测单体峰值，超过预算才分块。模块缺失时回退单体并告警 |
| `depth_min` / `depth_max` | 0.25 / 3.0 m | | 深度滤波范围 |
| `min_weight` | 5 | 0–100 | 表面提取最小累计权重 |
| `trunc_mode` | adaptive | adaptive \| fixed | 截断模式 |
| `trunc_min/max/k/b` | 0.03 / 0.15 / 3.0 / 0.04 | | τ = clip(k·(a + b·z²), min, max)（fixed：τ = trunc_max） |
| `gpu_budget_mib` | 0（自动） | 0 或 1000–12000 | 体素数据显存预算；自动 = 空闲显存 − 3.5 GB，上限 10000（进程峰值约 +2 GB，保持在 12 GB 规则内） |
| `block_size_m` | 0（自动） | 0–50 m | 分块边长（仅 blocks/auto） |
| `mesh_post` | true | | 网格后处理（meshq）：`mesh_clean.ply`、`mesh_lod1/2.ply`、`mesh_quality.json` |
| `mesh_clean_small`、`mesh_floater_area_m2`、`mesh_remove_degenerate`、`mesh_fill_holes`、`mesh_smooth_iterations` | true、0.02、true、true、0 | | 清理选项，映射到 `meshq.postprocess` 的 `cleanup` |
| `mesh_lod1_triangles` / `mesh_lod2_triangles` | 2 000 000 / 500 000 | | 抽稀目标（小网格自动按比例收缩） |
| `evaluate` | true | | 融合后地图自洽指标（`p14.geomq.evaluate_map`） |
| `export_glb` | false | | 在 run 目录写 `map.glb`（y-up，不抽稀） |
| `export_viewer_html` / `export_figures` | false | | p14 独立 `viewer.html` / 离屏渲染图（控制台自带查看器，通常不需要） |

## 7. 二进制容器格式（`application/octet-stream`）

```
uint32 LE header_len | header_len 字节 UTF-8 JSON（末尾空格填充到 4 字节对齐）| blobs
```

header：

```json
{"kind":"points|mesh","version":1,"count":N,"tri_count":T,"bbox":[[xmin,ymin,zmin],[xmax,ymax,zmax]],
 "blobs":{"pos":{"dtype":"uint16","shape":[N,3],"offset":0,"length":6N,"quant":"bbox"},
          "col":{"dtype":"uint8","shape":[N,3],"offset":..,"length":..},
          "nrm":{"dtype":"int8","shape":[N,3],"scale":127,...},      // 仅 mesh
          "idx":{"dtype":"uint32","shape":[T,3],...}},                // 仅 mesh
 "lod":0,"source_count":N0,"frame":"world","decimation":"random-uniform|vertex-clustering|none"}
```

- `offset` 相对 blob 区起点（= `4 + header_len`），每个 blob 4 字节对齐，小端。
- 反量化：`p = bbox_min + q/65535 · (bbox_max − bbox_min)`；bbox 取原始图层（所有 LOD 共用）。退化轴（extent = 0）用 q=0。
- 颜色为 sRGB uint8；无颜色的源用灰色填充。法线 `n = int8/127`（点云不含 `nrm`）。
- 点 LOD 为固定种子的随机均匀子采样（LOD 嵌套、确定性）；网格 LOD 为顶点聚类（位置/颜色取聚类均值，法线重新计算）。原始 `mesh.ply` 永不被修改。
- Python 解码参考：`insight_mapping.p15.assets.parse_container()`。

## 8. 导出

`GET /api/runs/<run>/export?layer=<points|mesh|trajectory|report|measurements|bundle>&variant=<original|clean|lodN>&format=<…>&frame=<world|yup>`

| layer | format | 说明 |
|---|---|---|
| points | ply, pcd | variant=original（或 lod2）且 frame=world 时流式返回**未修改的原文件**；lod0/lod1 或 frame=yup 为转换文件（float32 + uchar 颜色） |
| points | obj, glb | glb 为 POINTS 模式（y-up，COLOR_0）；obj 为 `v x y z r g b` |
| mesh | ply | world：原文件；yup：转换 |
| mesh | obj, glb, stl | 转换结果缓存于 `viewer_cache/exports/`。**GLB 不做任何静默抽稀**（要小文件请用 `variant=lod1/lod2`，即 meshq 生成的 `mesh_lodN.ply`） |
| trajectory | tum, csv, json | tum：`t tx ty tz qx qy qz qw` |
| report | json | `mapping_report.json` |
| measurements | csv, json | csv 为 UTF-8 BOM（Excel 友好） |
| bundle | zip | README + run.json + 报告 + 轨迹 + map.ply + mesh（original 与 clean）+ 测量；ply 不压缩 |

默认坐标系：glb 为 y-up（`(x,y,z) → (x,z,−y)`，glTF 约定），其他为 VIO 世界系 z 向上；`frame=` 可覆盖。

## 9. 资源监控

`monitor.py` 单个常驻线程每秒采样一次：`psutil`（CPU、内存）、`nvidia-smi --query-gpu`（利用率、显存、温度、功耗），有任务时再加 `--query-compute-apps=pid,used_memory` 以得到任务进程树的 GPU 显存；任务进程树 RSS 用 `psutil` 汇总。没有 `nvidia-smi` 时 `gpu=null`。历史缓冲 120 点。任务结束时的峰值写入 `run.json.resources`。WSL2 下 `compute-apps` 常常列不出 pid，此时 `job_gpu_mib` 为 null（整卡数据仍可用）。

## 10. 安全与健壮性

- 默认只绑定 `127.0.0.1`；`Host` 头校验、非 GET 请求 `Origin` 校验；请求体 ≤ 2 MiB。
- 所有 id 经白名单正则；`/files` 只接受已知文件名/`figures/*.png`，解析后必须位于 run 目录内；静态文件用 `send_from_directory`。
- 子进程以参数列表启动（无 shell）；标签 `tag` 限 `[A-Za-z0-9._-]{1,40}`。
- 大文件流式传输，支持 `Range`/`If-None-Match`。
- 导入的只读 run 永不写入：派生数据全部落在 `data-dir/imported/<name>/`。

## 11. 排错

| 现象 | 原因/处理 |
|---|---|
| 任务一直 `queued` 且 `waiting_gpu=true` | 另一个进程持有 `/tmp/p15_gpu.lock`（`ps aux \| grep flock`）。等待或取消。 |
| `ModuleNotFoundError: rclpy`（ingest 阶段） | 需要 ROS 2 环境：用 `scripts/p15_console.sh` 启动（它 source `scripts/env.sh`），或手动 source 后再启动服务器。 |
| 融合阶段显存不足 / `CUDA error` | 日志里 `gpu` 源 ERROR。降低 `gpu_budget_mib`、增大 `voxel`、或用 `fusion_mode=blocks`；共享 GPU 上其他用户占用会让自动预算变小（体素会被自动放大，`voxel_used` 反映真实值）。 |
| 融合比 P1.4 慢很多 | GPU 被其他进程占用（`/api/resources` 的 `gpu.util_pct`）。 |
| 层数据一直返回 202 | 网格 LOD 构建中（大网格几十秒）；看 `/api/logs?run=*` 或服务器 stdout。失败时返回 500 `{error}`，5 s 后可重试。 |
| 服务器重启后任务显示 `failed: interrupted` | 预期行为：任务的子进程在重启时被终止，需重新提交。缓存保留，重跑会很快。 |
| `403 cross-origin request refused` / `forbidden host header` | 用 `http://127.0.0.1:<port>` 访问；经反向代理访问时需透传 `Host` 并确保 `Origin` 一致。 |
| `mesh_clean.ply` 与 `mesh.ply 完全相同` | meshq 校验未通过时会保留未修改副本（见 `mesh_quality.json` 的 `decisions`）。 |
| 导入 run 的删除返回 403 | 只读导入结果不可删除，去掉对应 `--extra-results` 即可。 |

## 12. 测试

`tests/test_p15_backend.py`（本地，不提交）：合成 run 目录 + 假流水线覆盖参数校验、容器往返、路径穿越/跨站、测量 CRUD、各导出格式、任务生命周期/排队/取消/重启、日志总线；`-m slow` 的真实测试经 GPU flock 在 scale_test 上跑完整流水线并与 P1.4 `fuse_report.json` 对比。

```bash
.venv/bin/python -m pytest tests/test_p15_backend.py -m "not slow" -q
.venv/bin/python -m pytest tests/test_p15_backend.py -m slow -q     # 真实数据，较慢
```
