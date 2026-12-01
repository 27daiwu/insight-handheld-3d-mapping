# P1.5/P1.6 三维重建控制台（计算端产品化）

Web 控制台 = Flask 服务 + 任务管理 + 资源监控 + 统一日志 + 资产/导出生成 + 分阶段重建流水线。前端（`insight_mapping/p15/web/`）是无构建步骤的纯静态 JS/CSS，自带 WebGL2 渲染，不依赖 CDN。
本文是维护文档：架构、启动、目录模型、重建模式与 core/post 流程、诚实融合路径、精确拾取、REST/SSE 参考、参数表、数据格式、排错。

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
                                 ├─ params.py    参数 schema / 服务器端校验；modes.py 三种重建模式（参数预设）
                                 ├─ pick.py      原始几何精确拾取（RaycastingScene / KD 树，懒建、LRU 缓存）
                                 └─ jobs.py      任务队列 + 子进程管理
                                          │ subprocess（独立进程组，flock /tmp/p15_gpu.lock）
                                          ▼
                              p15.pipeline（CLI，可脱离服务器单独运行）
                              core: ingest → trajectory → fusion → assets（原始 LOD，立即可看）
                              post: mesh_post → assets → evaluate（独立任务，不阻塞查看）
                              调用 p14.ingest / p14.traj / p14.tsdf(或 p15.blocktsdf) / p15.meshq / p14.geomq
```

要点：

- `p14/` 与所有历史文件被冻结，流水线只做包装：与 `p14.mapit.run` 调用相同的函数、相同的配置，因此相同参数得到相同的点数/三角形数（浮点原子累加会使文件字节和指标末位有 1e-9 量级差异）。
- 任务 = 一个子进程；服务器重启不会丢失状态：`run.json` 持久化，重启时 `queued/running` 的运行被标记为 `failed`，`error="interrupted"`，遗留子进程会被终止。
- GPU 队列：进程内单队列（一次一个 core 任务），并且子进程命令被 `flock /tmp/p15_gpu.lock` 包裹，以便与同机其他使用 flock 的进程协作；在拿到锁之前任务显示 `queued`，`waiting_gpu=true`。post 任务（CPU：meshq / geomq）走独立 worker，**不拿 GPU 锁**，与 core 任务并行，永远不阻塞查看。
- 原始 session 严格只读：流水线只读取 session 目录（p14.ingest 自带 raw_untouched 校验），服务器不会写入 `--sessions-root`。

## 1b. 重建模式、core/post 流程、诚实融合路径（P1.6）

### 模式（`params.mode`）

模式只是一组**已有参数的命名预设**，由 `GET /api/params/schema` 的 `modes` 提供（`{id,label,summary,params,expected_time_hint,auto_post}`）；`POST /api/jobs` 时先展开预设，再用显式给出的参数覆盖，`run.json` 与 `pipeline_params.json` 中保存的永远是展开后的完整参数。

| 模式 | 预设 | 后处理 |
|---|---|---|
| `fast` | voxel 20 mm、`fusion_mode=auto`、`mesh_post=false`、`evaluate=false` | 无（core 完成即 run 状态 `done`；仍可手动触发） |
| `standard`（默认） | voxel 10 mm、`fusion_mode=auto` | core 完成后 `core_done`，后处理按钮手动触发 |
| `fine` | voxel 10 mm（见下）、`fusion_mode=auto`、`export_glb=true`、`auto_post=true` | core 完成后自动排队 post 任务 |

`fine` 的体素：取 10 mm。规划器（budget.plan + dry pass）与实测表明：更细体素在分块路径下**可放进显存**——scale_test 7 mm：2 个单元，预测 2.7 GB、实测 2.6 GB，核心 51 s（10 mm 单体 33 s）；5 mm：4 个单元，预测 3.0 GB、实测 3.1 GB，核心 92 s，但产出 4.1 M 点 / 7.5 M 三角形（10 mm 的 4.5 倍）。每帧被积分 2–4 次，体素减半时间约 ×2.8，产物体积 ×4；room_loop（12 M 三角形 @10 mm）在 5 mm 将超过 50 M 三角形，查看器与导出都无法承受，因此 fine 预设不自动取更细体素。需要时用户显式给 `voxel`（0.003–0.08），仍受“诚实体素”规则约束。

`GET /api/params/schema` 返回对象 `{params:[…], modes:[…], default_mode}`（旧列表格式：`?format=list`）。

### core / post 拆分

- **core**（子进程 `pipeline --phase core`）：ingest、trajectory、fusion、assets（原始 mesh/points 的 LOD 容器）、轻量报告 `mapping_report.json`。完成后 `run.json.state = core_done`（无后处理需求时 `done`），job `viewable=true`，SSE `run` 事件 `{run_id,state,viewable,post_state}`。查看器只靠原始变体即可工作。
- **post**（子进程 `pipeline --phase post`，job `kind:"post"`）：mesh_post（clean/LOD1/LOD2/质量）、assets（重建含 clean 的缓存 + 可选 GLB/viewer）、evaluate（地图自洽指标）。`POST /api/runs/<run>/postprocess {options?}` 排队（201 `{job_id,run_id}`；core 未完成或已有活动任务 409；options 仅允许 `mesh_*`、`evaluate`、`export_*`）。fine 模式在 core 完成时自动排队；手动触发默认 `mesh_post=true, evaluate=true`。取消用同一个 `POST /api/jobs/<id>/cancel`；失败/取消会删除该任务创建的半成品，run 保持 core 状态且可查看。服务器重启时未完成的 post 标记 `failed: interrupted`，run 仍可查看。
- run 状态：`queued|running|core_done|done|failed|cancelled`；`core_done` 与 `done` 都是可查看。run.json 的 `post` 记录最近的 post 任务 `{job_id,state,stages,…}`。
- job 对象新增 `kind: recon|post`、`phase: core|post`、`viewable`、`mode`、`post:{state:none|queued|running|done|failed|cancelled, job_id}`（recon 任务上）、`parent_job`（post 任务上）、`failure`。
- `mapping_report.json.phases_done` 记录已完成的阶段组。

### 诚实的融合路径（体素永不被静默改变）

- 控制台的所有融合都设置 `p14 TSDFConfig.auto_voxel=False`：p14 的“放不下就把体素放大 1.5/2/3 倍”被禁用。用户请求的体素**总是**被执行；放不下则任务**明确失败**（`failure.code="voxel_budget"`，附建议：提高 `gpu_budget_mib`、改用分块、选更大体素），不会降级产出别的分辨率。融合结束后还有一次自检：`voxel_used != requested` 直接报错。
- `fusion_mode=auto`：先做一次轻量 dry pass（`pipeline._decision_counts`：每 2 帧的体素块并集 ×1.10 与每帧平均/最大块数，约 1–4 s，GPU 峰值≈CUDA context）得到场景块数 N 与每帧平均块数 f̄，用 `p15.budget` 单体模型预测**单体 GPU 峰值**；≤ 预算走单体，否则分块。分块前先用 `budget.plan` 规划并校验（`plan.fits`），不满足即 `voxel_budget` 失败，**不会先融合再发现放不下**。`monolithic` 预测峰值超预算同样失败；`blocks` 强制分块。
- **统一 GPU 峰值定义（P1.7，`p15/gpupeak.py`）**：`GPU 峰值 = 作业进程树各进程 nvidia-smi/NVML 按进程显存（used_memory，含 CUDA context 与 Open3D 缓存池）之和随时间的最大值`。预测值（`budget.MemModel`）、预算（`gpu_budget_mib`、`auto_budget_mib`、`plan.fits`）、报告（`fusion_path.actual.gpu_peak_mib`、`attempts[].gpu_peak_mib`）和 UI 徽标全部使用这一个定义；融合代码自带的计量（p14 每 50 帧一次、p15 `GpuMeter` 从规划之后开始）只作为**次要字段** `gpu_peak_self_mib`，不参与预算/预测比较。默认预算 = 空闲显存 − 2000 MiB，上限 10000 MiB（共享 GPU 规则 12 GB）。
- **auto 模式 OOM 自动重试（P1.7）**：CUDA OOM（异常文本或其 `__cause__` 链匹配 `out of memory | cudaErrorMemoryAllocation | CUDA_ERROR_OUT_OF_MEMORY | failed to allocate | bad_alloc | cudaMalloc … failed | Cannot allocate memory | MemoryError`；其他 CUDA 错误不重试）后，**仅 `fusion_mode=auto`**：① 单体失败 → 同体素分块（预算不变）；② 仍失败 → 分块预算 ×0.6（下限 1800 MiB）；最多 2 次重试，**体素从不改变**。每次尝试写入 `fusion_path.attempts[]`；全部失败 → `failure.code="gpu_oom"` 与建议。`monolithic`/`blocks` 显式模式不重试。每次失败后 `_free_gpu()` 释放缓存池并清除 CUDA 粘滞错误（实测：真实 cudaMalloc OOM 之后下一次 Open3D kernel 会再抛一次 `out of memory`/`cudaErrorInvalidDevice`）。进程被 OOM 直接杀死（SIGABRT/`std::bad_alloc` 终止）的情况不在进程内重试，仍由失败分类给出 `gpu_oom`（已知限制）。测试钩子：环境变量 `INSIGHT_FUSION_FAULT=oom:1[,2|all][;after=N]`（假 OOM）/ `oom_real:…`（真实 128 GiB cudaMalloc 失败），在第 k 次尝试的第 N 帧积分时触发，仅用于测试。
- `mapping_report.json` 的 `fusion_path`（同时出现在 `GET /api/runs/<run>` 的 `mapping_report` 与 `fusion_path`）：

```json
{"requested": {"mode": "auto", "voxel_m": 0.01, "budget_mib": 10000},
 "decision":  {"path": "monolithic|blocks", "reason": "...", "predicted_peak_mib": 6692.8, "budget_mib": 10000,
               "monolithic_predicted_mib": 6692.8, "units": null, "total_blocks": 66195, "frame_blocks_max": 11856,
               "frame_blocks_mean": 10966.0, "decision_pass_s": 1.0, "retried": true},
 "attempts":  [{"attempt": 1, "path": "monolithic", "budget_mib": 12000.0, "outcome": "oom", "reason": "RuntimeError: CUDA error: out of memory ...",
                "gpu_peak_mib": 3866.0, "predicted_peak_mib": 6692.8, "seconds": 2.97, "gpu_held_after_release_mib": 474.0},
               {"attempt": 2, "path": "blocks", "budget_mib": 12000.0, "outcome": "ok", "reason": null, "gpu_peak_mib": 2212.0,
                "predicted_peak_mib": 2407.1, "seconds": 22.36, "units": 1, "total_blocks": 58606}],
 "actual":    {"path": "blocks", "voxel_m": 0.01, "voxel_changed": false, "gpu_peak_mib": 2212.0, "gpu_peak_stage_mib": 3904.0, "retries": 1,
               "gpu_peak_source": "pipeline max over time of nvidia-smi/NVML per-pid used_memory summed over the job process tree (includes CUDA context + allocator pool) …",
               "gpu_phase_peaks_mib": {"decision": 460.0, "attempt1": 3904.0, "attempt2": 3866.0},
               "gpu_peak_self_mib": 2189.0, "host_peak_rss_mib": 1720.3, "frames": 421, "points": 916411, "triangles": 1693356, "seconds": 26.6},
 "gpu_peak_definition": "max over time of nvidia-smi per-pid used_memory summed over the job process tree (includes CUDA context + allocator pool)"}
```

  `attempts[].outcome ∈ ok | oom | not_fit | failed`；`decision` 永远记录**第一次**选择（重试后 `retried: true`），实际路径看 `actual.path`。`actual.gpu_peak_mib` = 产出结果的那条路径（含决策 pass）的峰值；跨所有尝试的整段峰值在 `actual.gpu_peak_stage_mib`。控制台还会每 0.5 s 对 job 进程树采样（同一定义）并取较大者（`gpu_peak_job_mib`/`gpu_peak_pipeline_mib` 保留两个来源；发生重试时作业级峰值属于失败的尝试，不覆盖，见 `gpu_peak_stage_job_mib`）；该主机不报告 per-pid 显存时回退为整卡“峰值 − 任务开始时已用”（`…whole-GPU delta…`，含其他用户的变化）。run 列表/详情的徽标 `fusion_path.badge`，如 `blocks · 10 mm · 3.4 GB`。
- 预测与实测（P1.7 重新拟合，表见 `docs/P15_LARGE_SCENE.md` §3.4）：单体 `peak = 1.10·(ctx + grid(1.2N+2000) + 0.3264·f̄ + 0.01464·N)`；分块单元 `peak = 1.05·(ctx + grid + max(积分临时, 提取临时))`。安全规则：已知全部测量上 预测 ≥ 实测（单体另含留一法）。

### 失败对象与日志

job（及 run.json）的 `failure`：`{stage, message, last_lines[≤12], suggestion, code}`，`code ∈ voxel_budget | gpu_oom | session_rejected | interrupted | other`；`error` 仍是一行字符串。服务器重启后可从 `run.json` 恢复。日志项始终带 `run`；失败时日志里额外有一条 `failure in stage … [code]: suggestion`。

### 精确拾取（`p15/pick.py`）

测量不继承显示 LOD 的误差：拾取总是在**原始** `mesh.ply`（无网格时 `map.ply` 点）上做。

- `POST /api/runs/<run>/pick/refine` `{"points":[[x,y,z]…≤16], "radius_m":0.05(≤0.5), "source":"mesh|points|auto"}` → `{"results":[{input, point, normal, dist_to_input_m, nearest_dist_m, source:"original_mesh|original_points", triangle, snap:"surface|none", radius_used_m}], "geometry":{file,triangles,exact:true}, "scene":{build_s, mem_mib, cached, query_s, rss_delta_mib}}`。`snap:"none"`（半径内无表面）时 `point=input`、`dist_to_input_m=null`。
- `POST /api/runs/<run>/pick/ray` `{"origin","dir","source":"mesh"}` → `{hit, point, normal, t, triangle, source, geometry, scene}`。
- `GET /api/runs/<run>/pick/status`：已缓存的场景。
- 场景（Open3D `RaycastingScene`，CPU/Embree；点则 `cKDTree`）**懒建一次**，内存 LRU 缓存 2 个；首次构建超过 ~1.5 s 返回 **202** `{state:"building", progress, msg, retry_after_s}`（带 `Retry-After`），重复同一请求直到 200。构建前按 150 B/三角形估算内存，空闲内存不足返回 507。删除 run 时清缓存。
- 精度：BVH 是 float32，只用来选三角形；返回点用原始 float64 顶点在该三角形上精确计算，故点在原始网格上的残差 ~1e-15 m；距离与暴力求解的差 < 2e-8 m（仅在两个三角形距离相差 < ~1e-6 m 的平局时可能选到邻近三角形）。
- 测量对象（`measurements.json`、GET/POST/PATCH）新增字段：`a_input`/`b_input`（原始点击）、`a`/`b`（精确化后的点，距离由它们计算）、`pick_source`（`original_mesh|original_points|lod_unrefined`）、`pick_error_bound_m`（仅未精确化时，由客户端给出的 LOD 显示误差上界）、`a_pick`/`b_pick`（`{source,triangle,snap,dist_to_input_m,radius_used_m}`）、失败时 `refine_error`。`POST measurements` 默认 `refine:true`（服务器精确化，最长等待 20 s 场景构建）；`refine:false` 保留原始点击并标记 `lod_unrefined`；`PATCH {refine:true}` 由 `a_input/b_input` 重新精确化。CSV/JSON 导出包含这些列。
- **LOD 显示误差（P1.7 措辞更正）**：`assets` 阶段（及对旧/导入 run 的后台懒计算）为每个已存在的 LOD 容器计算并缓存在 `viewer_cache/lod_bounds.json`。统计量是 **2 万个随机样本上的最大距离 + 16 位量化半步**——是最大值的**抽样估计**，**不是保证的数学上界**（再抽一个样本超过它的概率 ≈ 1/(n+1)，局部极小的最坏点可能漏掉）；p99 另给出。网格 LOD = LOD 表面样本到**原始网格**的距离；点 LOD = 原始点样本到最近显示点的距离（子采样间距）；全部点都显示时只剩量化误差（`bound_kind: exact_points_quant_only`）；原始变体为 0（`exact`）。字段：`display_error_bound_m`（沿用旧名 = 抽样最大值 + 量化，UI 已读取）、`display_error_max_m`（同值，明确名称）、`display_error_p99_m`（p99 + 量化）、`bound_kind`（`sampled_max_plus_quant|exact_points_quant_only|exact`）、`bound_samples`；`GET …/layers`：点变体为标量，网格变体为 `{lod: 值}`，层级另有 `bound_note`（完整定义，英文）。尚未算出时为 null/空，随后自动补齐。未精确化的测量（`refine:false` 或精确化失败）的 `pick_error_bound_m`：客户端传入值优先，否则服务器按 `variant`/`lod`（默认 LOD0）从缓存取该抽样最大值；同时写入 `pick_error_kind: "lod_display_sampled_max"` 与 `pick_error_note`；精确拾取（`original_*`）不继承该误差（二者为 null）。CSV 导出末尾新增列 `pick_error_kind`。
- 其他：`GET /api/runs/<run>/accuracy` 返回稳定形状（见 §4 表）：评估器缺失/出错也是 HTTP 200 + `level:"NOT_EVALUATED"` + `warnings`，不再 501/500。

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
| `GET /api/params/schema` | `{params, modes, default_mode}`（见 §1b、§6；`?format=list` 为旧列表） |
| `POST /api/jobs` `{dataset, params?, tag?}` | 校验并排队，201 `{job_id, run_id}`；参数错误 400 `{error, errors:[{key,msg}]}` |
| `GET /api/jobs`、`GET /api/jobs/<id>` | job：`{job_id, run_id, dataset, kind, phase, viewable, mode, post, failure, state: queued\|running\|done\|failed\|cancelled, stage, stages:[{name,state,progress,elapsed_s,msg,metrics?}], progress, eta_s, created, started, finished, error, waiting_gpu, queue_pos, summary}`；详情含 `params` |
| `POST /api/runs/<run>/postprocess` `{options?}` | 排队后处理任务（见 §1b），201 `{job_id,run_id}` |
| `POST /api/runs/<run>/pick/refine`、`pick/ray`、`GET …/pick/status` | 原始几何精确拾取（见 §1b） |
| `GET /api/runs/<run>/accuracy` | `absacc.evaluate_run` 的稳定封装：**总是** `{level, statement, grade_text, evidence, n_items, items[], warnings[]}`（+ `evaluate_run` 的全部原字段，向后兼容 `level/grade/statement/n_reference_items`）；无参考 = `level:"NOT_EVALUATED"`；评估器出错/缺失也返回该形状（`warnings` 含原因，`error` 字段），HTTP 200 |
| `GET /api/app` | `{name, version, baseline, api_version, capabilities[], paths:{data_dir, sessions_root}, ui:{tokens_url, contract_version, embed}, gpu_peak_definition}`（见 §13） |
| `GET /api/ui/tokens` | `web/theme.css` `:root` 自定义属性的 JSON：`{contract_version, sha256, color_scheme, count, tokens{--name: value}, groups{}, css}`（见 §13） |
| `POST /api/jobs/<id>/cancel` | 结束整个进程组（SIGTERM，4 s 后 SIGKILL）；排队中的任务直接取消 |
| `GET /api/logs?run=<id\|*>&since=<seq>&level=&q=&limit=` | `{next, items:[{seq,t,level,src,stage,msg,run}]}`；`level` 为最低级别（`WARN` 返回 WARN+ERROR）；`q` 为大小写不敏感子串 |
| `GET /api/events` | SSE：`log`（日志项）、`job`（job 对象变化）、`resources`（1 Hz 样本）、`run`（run 列表变化 `{run_id,state}`/`{run_id,deleted}`）；连接时先推送当前 job 与资源快照，5 s 心跳注释 |
| `GET /api/resources` | `{t, cpu_pct, cpu_cores, ram_used_mib, ram_total_mib, gpu:{name,util_pct,mem_used_mib,mem_total_mib,temp_c,power_w}\|null, disk_free_gib, job_rss_mib, job_gpu_mib, job_peak_rss_mib, job_peak_gpu_mib, history[120]}` |
| `GET /api/runs` | `[{run_id, dataset_id, created, state(含 core_done), viewable, mode, post_state, post_job_id, fusion_path:{path,voxel_m,gpu_peak_mib,badge}, points, triangles, voxel_m, layers, has_mesh_clean, imported, tag, job_id, error}]` |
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
- GPU 预警：启动前空闲显存小于请求预算时 WARN（不会再自动放大体素，放不下时任务失败）；监控线程在全卡占用超过 20 GB 时 WARN。
- 进度：融合阶段通过对每帧 `WeightedTSDF.integrate` 的计数得到真实进度（`frame n/N`）；其他阶段为阶段级进度。总进度 = 阶段权重加权；权重与 ETA 优先取同一数据集上一次成功运行的各阶段耗时，没有历史时用默认权重（融合占 50 %）。

## 6. 参数

`GET /api/params/schema` 是唯一权威来源（UI 据此渲染表单；`advanced=true` 默认折叠）。服务器端按 schema 校验类型/范围/选项，并检查交叉约束（`depth_min < depth_max`、`trunc_min ≤ trunc_max`、`trunc_max ≥ 2·voxel`、LOD2 ≤ LOD1、`gpu_budget_mib` 为 0 或 ≥ 1000），未知参数被拒绝。默认值复现 P1.4 `mapit` 的结果。

| 键 | 默认 | 范围/选项 | 说明 |
|---|---|---|---|
| `mode` | standard | fast \| standard \| fine | 参数预设，见 §1b |
| `auto_post` | false | | core 完成后自动排队后处理（fine 预设为 true） |
| `voxel` | 0.01 | 0.003–0.08 m | TSDF 体素边长；**不会被静默放大**，放不下则任务失败（§1b） |
| `route` | fused | fused \| vio | 轨迹：VIO 旋转 + 视觉平移 + 回环优化 / 仅 VIO |
| `loops` | true | | fused 路线下启用回环 |
| `frame_stride` | 1 | 1–20 | 每 N 帧取 1 帧融合 |
| `color` | true | | RGB 上色（z-buffer 遮挡判断） |
| `fusion_mode` | auto | monolithic \| blocks \| auto | 单体 TSDF / 分块 TSDF（`p15.blocktsdf`）/ auto：先用 p14 的 dry pass 估算体素块数与单帧最大块数，再用 `p15.budget` 内存模型预测单体峰值，超过预算才分块（分块计划同样校验是否放得下） |
| `depth_min` / `depth_max` | 0.25 / 3.0 m | | 深度滤波范围 |
| `min_weight` | 5 | 0–100 | 表面提取最小累计权重 |
| `trunc_mode` | adaptive | adaptive \| fixed | 截断模式 |
| `trunc_min/max/k/b` | 0.03 / 0.15 / 3.0 / 0.04 | | τ = clip(k·(a + b·z²), min, max)（fixed：τ = trunc_max） |
| `gpu_budget_mib` | 0（自动） | 0 或 1000–12000 | 体素数据显存预算；自动 = 空闲显存 − 3.5 GB，上限 10000（进程峰值约 +2 GB，保持在 12 GB 规则内）；预算放不下所请求的体素时任务失败 |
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
| 融合阶段显存不足 / `CUDA error: out of memory` | 日志里 `gpu` 源 ERROR。`fusion_mode=auto` 会自动改用分块并缩小预算重试（最多 2 次，见 `fusion_path.attempts`，体素不变）；仍失败 → `failure.code=gpu_oom`。显式 `monolithic`/`blocks` 不重试：降低 `gpu_budget_mib`、改用 `auto`、结束占用 GPU 的其他进程。体素不会被自动放大：预测放不下时以 `voxel_budget` 失败，失败对象里有建议。 |
| 融合比 P1.4 慢很多 | GPU 被其他进程占用（`/api/resources` 的 `gpu.util_pct`）。 |
| 层数据一直返回 202 | 网格 LOD 构建中（大网格几十秒）；看 `/api/logs?run=*` 或服务器 stdout。失败时返回 500 `{error}`，5 s 后可重试。 |
| 服务器重启后任务显示 `failed: interrupted` | 预期行为：任务的子进程在重启时被终止，需重新提交。缓存保留，重跑会很快。 |
| `403 cross-origin request refused` / `forbidden host header` | 用 `http://127.0.0.1:<port>` 访问；经反向代理访问时需透传 `Host` 并确保 `Origin` 一致。 |
| `mesh_clean.ply` 与 `mesh.ply 完全相同` | meshq 校验未通过时会保留未修改副本（见 `mesh_quality.json` 的 `decisions`）。 |
| 导入 run 的删除返回 403 | 只读导入结果不可删除，去掉对应 `--extra-results` 即可。 |

## 12. 测试

`tests/test_p15_backend.py`、`tests/test_p16_backend.py`、`tests/test_p17_backend.py`（本地，不提交；P1.7：统一 GPU 峰值/模型覆盖已知全部实测（含留一法）、OOM 检测与 auto 重试（桩）、故障注入钩子、LOD 误差措辞字段、accuracy 稳定形状、`/api/app`、`/api/ui/tokens`、embed；`slow` = 真实 wall_test 故障注入重试）；p16 覆盖模式预设、core/post 状态机、post 取消、失败对象、精确拾取（合成平面/盒子与真实 scale_test 网格）、测量字段、诚实体素/fusion_path）：合成 run 目录 + 假流水线覆盖参数校验、容器往返、路径穿越/跨站、测量 CRUD、各导出格式、任务生命周期/排队/取消/重启、日志总线；`-m slow` 的真实测试经 GPU flock 在 scale_test 上跑完整流水线并与 P1.4 `fuse_report.json` 对比。

```bash
.venv/bin/python -m pytest tests/test_p15_backend.py -m "not slow" -q
.venv/bin/python -m pytest tests/test_p15_backend.py -m slow -q     # 真实数据，较慢
.venv/bin/python -m pytest tests/test_p16_backend.py -m "not slow" -q
.venv/bin/python -m pytest tests/test_p16_backend.py -m slow -q     # 真实 GPU（经 flock）
```

## 13. 与采集端 UI 对齐（设计令牌）

控制台前端的所有颜色/间距/字号都来自 `insight_mapping/p15/web/theme.css` 的 CSS 变量（深色主题，`:root`）；采集端 UI 只需复制这一份变量即可获得一致观感（采集端目录不由本分支修改）。当前令牌：

| 类别 | 令牌 |
|---|---|
| 背景/面 | `--bg #0b0f16`、`--surface #121923`、`--surface-2 #1a2330`、`--surface-3 #232f40`、`--panel-bg rgba(18,25,35,.90)` |
| 边框 | `--border #263243`（1 px 细线）、`--border-strong #3a4a60`（控件轮廓） |
| 文字 | `--text #e6ecf4`、`--text-dim #a6b3c4`、`--text-mute #74829a` |
| 强调 | `--accent #45b3ff`、`--accent-strong #2a8fe0`、`--accent-fg #04121f`、`--accent-bg` |
| 状态色 | `--c-ok #3ddc97`、`--c-warn #f5b942`、`--c-err #ff6b6b`、`--c-info #5aa9ff`；底色 `--ok-bg/--warn-bg/--err-bg/--info-bg/--mute-bg`；提示文字 `--text-on-warn/-info/-err` |
| 交互标记 | `--c-select #ffd84a`、`--c-measure #2fd3ff`、`--c-approx #ff9f43`（近似/LOD 未精确化） |
| 间距/圆角 | `--sp-1..5 = 4/8/12/16/24 px`、`--r-sm/md/lg = 4/6/10 px` |
| 字体/字号 | `--font-ui`（system-ui + 中文回退）、`--font-mono`、`--fs-xs..xl = 11/12/13/15/18 px` |
| 效果 | `--shadow-1/2`、`--blur`、`--t-fast 120ms`、`--t-med 220ms` |

令牌以 `theme.css` 为准（本表只是快照，变更时同步）。

### 13.1 程序化接口（P1.7）

* `GET /api/app` → `{name:"insight-mapping-console", version, baseline:"v1.0.0", api_version:"1.7", capabilities[], paths:{data_dir, sessions_root}, ui:{tokens_url:"/api/ui/tokens", contract_version:"1.0", embed:{query:"embed=1", …}}, gpu_peak_definition}`。`version` 来自 `mapping/VERSION`（`0.1.x`，基线标签 V0.1；发布时改这一个文件）。采集端用它做版本/路径/能力探测（`capabilities` 只增不减）。
* `GET /api/ui/tokens` → 从 `web/theme.css` 的 `:root` 解析出的设计令牌 JSON：`tokens`（`{"--accent": "#45b3ff", …}`，当前 49 个）、`groups`（surface/text/accent/state/domain/spacing/radius/type/elevation/motion）、`css`（可直接注入 `<style>` 的 `:root{…}`）、`sha256`（前 16 位，用于缓存失效）、`contract_version`（令牌改名/删除时递增；新增不递增）。采集端不必复制 CSS：启动时取一次并注入即可。
* **嵌入约定**：控制台读取查询参数 `?embed=1`：隐藏顶栏（`<html class="embed">`，`#topbar{display:none}`，左右面板上移到 8 px），其余功能不变；采集端用 `<iframe src="http://127.0.0.1:8765/?embed=1">` 内嵌。实现仅在 `web/index.html`（一段内联脚本 + 一条样式），不影响 JS 代码。
