# 视觉建图控制台（宸镜 Insight Capture Console）— HTTP API (v1.0)

Base: `http://127.0.0.1:8080` (loopback only). All JSON, UTF-8. `GET` needs only a loopback `Host` header.
`POST` additionally needs header `X-Monitor-Token: <token>` (the token is injected into the page as `__TOKEN__`) and a
loopback `Origin` (if present). The browser never sends shell commands; the backend runs a fixed whitelist of
`insight-capture` sub-commands with validated arguments.

Errors: `{"error": "<message>", "code": "<machine_code>"}` with HTTP 400 (bad input), 404 (unknown session),
409 (busy / state conflict), 500 (bug). Never HTTP 200 for a refused action.

## Console state machine (`state`)

`IDLE | PREFLIGHT | RECORDING | FINALIZING | COMPLETE | FAILED` — derived from real processes, `session.json`,
`manifest.json`, `delivery.json` and job records on disk — never from browser state.

| state | meaning |
|---|---|
| IDLE | nothing running, last session (if any) not failed |
| PREFLIGHT | a preflight job or the start phase of a `record` job (preflight + supervisor launch) is running |
| RECORDING | a supervisor is alive and the session status is `recording` |
| FINALIZING | recorder stopped; manifest/quality_report/SHA256SUMS are being generated (`delivery.json` running or not yet written) |
| COMPLETE | last session: recording complete **and** delivery complete **and** SHA256 verified at delivery |
| FAILED | last session ended abnormally (recorder crash, supervisor lost, low disk …), delivery failed, SHA mismatch or metadata missing. **Never promoted to COMPLETE automatically.** |

Per-session `state` uses the same vocabulary (`RECORDING|FINALIZING|COMPLETE|FAILED`).

## GET /api/console/state  (poll every 1 s)

```jsonc
{
  "now": "2026-11-27T08:00:00.000+00:00",
  "version": "1.0",
  "state": "IDLE",
  "state_detail": "空闲",                       // short Chinese sentence
  "job": null,                                  // running job (see Job) or null
  "device": {
    "camera": {"status": "connected|waiting_for_data|degraded|disconnected", "connected": true, "prefix": "/camera/camera",
               "topics_ok": 12, "topics_total": 12, "detail": "…"},
    "ros": {"domain_id": "9", "localhost_only": "0", "monitor_ok": true, "monitor_errors": []},
    "firmware": "2.1.5", "firmware_source": "camera_api|preflight|manifest|null",
    "disk": {"path": "/home/…", "free_gb": 954.5, "total_gb": 1000.0, "min_free_gb": 20.0, "level": "ok|warn|low"},
    "topics": [   // one row per monitored topic (existing monitor snapshot + level/note)
      {"role": "imu", "topic": "/camera/camera/imu", "nominal_hz": 400, "delivered_hz": 400.0, "recv_rate_hz": 437.0,
       "count": 123, "age_s": 0.01, "status": "ok|slow|stale|no_data",
       "level": "ok|warn|fail", "note": null}      // depth ≈13.1 Hz → level "warn", note "已知现象 …"
    ]
  },
  "preview": {"enabled": true, "hz": 10.0, "depth_mode": "gray"},
  "recording": null | {                           // only while a supervisor is alive/finalizing
    "session_id": "…", "path": "…", "name": "…", "status": "recording|finalizing",
    "elapsed_s": 12.0, "duration_target_s": 305, "bag_bytes": 123456, "write_bytes_per_s": 3.7e7,
    "heartbeat_age_s": 0.8, "heartbeat_ok": true, "supervisor_alive": true, "recorder_alive": true,
    "free_gb": 954.1, "events": [{"t": "…", "level": "info|warn|error", "msg": "…"}]
  },
  "session": <SessionSummary> | null,            // focus session: the active one, else the latest
  "last_preflight": null | {"at": "…", "result": "PASS|WARN|FAIL|ERROR", "exit_code": 1,
                            "checks": [{"level": "WARN", "id": "rate_depth", "title": "…", "detail": "…"}],
                            "counts": {"PASS": 20, "WARN": 3, "FAIL": 0}},
  "defaults": {"name": "ws", "duration_s": 305, "advanced": {"probe_seconds": 5, "include_extra": true,
               "expect": {"imu": 400, "rgb": 30, "stereo_left": 30, "stereo_right": 30, "depth": 15, "vio": 100,
                          "rgb_info": 30, "stereo_left_info": 30, "stereo_right_info": 30}}}
}
```

**相机状态（V1.1，话题发现 ≠ 连接）**：`waiting_for_data` = 已发现发布者但尚未收到任何*有效*消息（显示“已发现相机，等待数据”，`connected=false`）；
`connected` = 所有已发布话题均有有效且新鲜的数据（图像须能解码；IMU/VIO 独立检查新鲜度；CameraInfo / tf_static 只需收到过一次，不要求持续发布）；
`degraded` = 有数据但部分话题缺失/超时/只有无效消息（`camera.problems[{role,why}]`）；`disconnected` = 无发布者，或曾有数据后全部静默（DDS 残留的幽灵发布者不算连接）。
空消息、截断、解码失败的样本只计入 `topics[].invalid`，不更新最后有效接收时间（monotonic）。话题 `status` 新增 `invalid`。

## GET /api/console/sessions  (poll every 5 s) → `{"sessions": [SessionSummary…]}` newest first (max 200)

### SessionSummary
```jsonc
{
  "id": "20261127_153301_real_ws", "path": "/…", "name": "real_ws",
  "started_utc": "2026-11-27T07:33:01.637+00:00",
  "state": "RECORDING|FINALIZING|COMPLETE|FAILED",
  "record_status": "recording|finalizing|complete|stopped_abnormal|interrupted|recovered|finalize_failed|unknown",
  "stop_reason": "recorder_exited_rc-6" | null,
  "duration_s": 305.1 | null,           // recorded span (manifest) or elapsed (live)
  "bag_bytes": 11300000000,
  "total_bytes": 11300000000,           // whole session directory
  "quality": "pass|warn|fail|none",     // quality_report.json status
  "delivery": "complete|running|failed|missing|none",
  "sha": "ok|failed|unverified|none",   // ok = verified at delivery or by a later verify job
  "failure_reasons": ["Recorder 异常退出 (rc -6 / SIGABRT)", "metadata.yaml 缺失", …],   // Chinese, empty for healthy
  "actions": {"deliver": false, "verify": true, "inspect": true, "repair": false, "open": true}
}
```

## GET /api/console/session/<id>  → session detail
```jsonc
{
  "summary": <SessionSummary>,
  "panel": {                             // pre-digested "数据交付与质量检查"; render as is
    "delivery": {"level": "PASS|WARN|FAIL|NA", "text": "交付完成 @ …"},
    "totals": {"messages": 45937, "data_bytes": 1.1e10, "bag_bytes": 1.1e10},
    "checks": [                          // each is expandable; `details` is a list of {k, v} strings
      {"id": "sha256", "title": "SHA256 校验", "level": "PASS|WARN|FAIL|NA", "summary": "13 个文件全部匹配", "details": [{"k": "…", "v": "…"}]},
      {"id": "bag_readable", …}, {"id": "topic_completeness", …}, {"id": "rates_loss", …},
      {"id": "time_sync", …}, {"id": "stereo_baseline", …}, {"id": "calibration", …}
    ],
    "streams": [{"role": "imu", "topic": "…", "count": 1, "nominal_hz": 400, "delivered_hz": 399.9, "loss_pct": 0.0, "level": "PASS|WARN|FAIL"}],
    "findings": [{"level": "WARN|FAIL", "id": "loss_depth", "msg": "…"}]    // quality_report findings + console-added reasons
  },
  "events": [{"t","level","msg"}],       // supervisor events (session.json)
  "files": [{"name": "recorder.log", "size": 2745}],
  "logs": ["recorder", "supervisor", "deliver"],     // names usable with …/log
  "inspect": null | {"job_id": "…", "at": "…", "result": "PASS|WARN|FAIL|ERROR", "checks": [{"level","id","title","detail"}], "diagnostics_path": "…"},
  "recovery": {"repair_available": true, "repair_confirm_phrase": "REPAIR <id>", "preserved_db3": ["bag_0.db3"],
               "notes": ["原始 DB3 已保留…", "…"]}
}
```

## GET /api/console/session/<id>/log?name=recorder|supervisor|deliver&tail=300 → `text/plain` (last N lines; 404 if absent)

## Jobs
Long operations run as detached background jobs. `Job`:
```jsonc
{"id": "j20261127T080000-ab12", "kind": "preflight|record|stop|deliver|verify|inspect|repair|open",
 "session": "…"|null, "status": "running|ok|warn|fail|error|timeout", "rc": 1|null,
 "started": "…", "ended": "…"|null, "cmd_label": "insight-capture preflight --json", "output_tail": "…", "result": {…}|null}
```
`GET /api/console/jobs` → `{"jobs":[Job…]}` (latest 30); `GET /api/console/jobs/<id>` → Job (full `output_tail` ≤ 20 kB).
Exit-code mapping for `preflight`/`inspect`: 0→`ok`(PASS), **1→`warn`(WARN, not a failure)**, 2→`fail`, others→`error`.

## POST endpoints (JSON body, all return `{"ok": true, "job": Job}` unless noted)

| path | body | notes |
|---|---|---|
| `/api/console/preflight` | `{"full": false}` | `insight-capture preflight --json --clock-seconds 0` (`full`: 35 s clock-step check). 409 while recording/another job. |
| `/api/console/record` | `{"name": "ws", "duration_s": 305, "advanced": {"probe_seconds": 5, "include_extra": true, "expect": {"imu": 400, …}}}` | name `[A-Za-z0-9_.-]{1,40}`, duration 5…14400. Takes a process-wide + file lock; 409 `already_recording`/`busy`/`low_disk`. |
| `/api/console/stop` | `{}` | `insight-capture stop <active session>`; 409 `not_recording`. |
| `/api/console/deliver` | `{"session": "<id>"}` | retry delivery (`deliver`); only for `record_status` complete/recovered. |
| `/api/console/verify` | `{"session": "<id>"}` | `deliver --verify --json`. |
| `/api/console/inspect` | `{"session": "<id>"}` | `inspect --json --diagnose-out <console dir>`: never writes into the session dir. |
| `/api/console/repair` | `{"session": "<id>", "confirm": "REPAIR <id>"}` | `inspect --repair`; **writes** (metadata.yaml / manifest). Refused unless `confirm` equals the phrase exactly. |
| `/api/console/open` | `{"session": "<id>"}` | `insight-capture open` (explorer.exe / xdg-open). Returns `{"ok":true,"opened":"<path>"}` or `{"ok":false,"path":"…","error":"…"}` with the path to show. |

Existing endpoints reused unchanged: `GET /api/frame/{rgb|stereo_left|stereo_right|depth}` (JPEG, headers
`X-Frame-Age-S`, `X-Preview-Info`), `POST /api/preview {"enabled": bool, "depth_mode": "gray|turbo", "hz": n}`,
`GET /api/health`. Pausing the preview never stops statistics or recording.


---
## 补充（UI 精简后新增 / 变更的接口）

| 接口 | 说明 |
|---|---|
| `GET /api/console/log?after=<seq>&limit=N` | 统一日志（唯一的运行信息出口）。`{"events":[{"seq","t","level":"INFO\|WARN\|ERROR","src","msg","session?"}],"last_seq"}`。事件由后端 watcher 线程根据真实状态生成（进程、session.json、delivery.json、job 记录、相机/话题状态），写入 `<数据根>/.console/events.jsonl`（追加、5 MB 轮转），**没有浏览器也会记录，重启不丢**。`limit` 非数字 → 400 `bad_request`。 |
| `GET /api/console/log/full` | 同一份日志的纯文本全量（最近 2.5 MB）。浏览器「清空显示」只清前端，不影响它。 |
| `GET /api/console/token` | 返回当前 POST 令牌（同源 JS 才能读到；Host/Origin 仍受限）。令牌持久化在 `<数据根>/.console/token`（0600），**Web 服务重启后旧页面仍可操作**；页面遇到 403 `forbidden` 会重新取令牌并重试一次。 |
| `POST /api/console/settings {"auto_quality": bool}` | 「自动质量检测」开关，持久化于 `<数据根>/.console/settings.json`，`state.settings.auto_quality`（默认 true）。ON：后端 watcher 在**本控制台见过其录制**的会话到达终态（COMPLETE / FAILED 且有 DB3）后自动启动 `inspect --diagnose-out <独立目录>`；OFF：跳过并记一条日志。录制、停止、保存、交付（`deliver`）与 SHA256 校验始终由 supervisor/后端自动执行，不受开关影响。 |
| `POST /api/console/ack` | 确认并隐藏「录制未能启动」的提示（可选）。 |
| `state.device.camera.discovery` | `{found, prefix, core_ok, core_total, core_state, missing[], note}`：**ROS 话题发现**独立于相机连接状态与 Web 后端状态。UI 三态：后端（浏览器能否访问 /api/console/state）/ 相机（话题数据）/ ROS 话题发现。后端失联时相机与 ROS 显示「未知」，不会被误报为相机断连。 |
| `/api/frame/<role>` | 占位 JPEG 且 `X-Preview: none` 表示「后端正常但没有帧」（UI 会据 state 说明原因：未发现话题 / 话题无数据 / 等待首帧）；HTTP 非 200 或网络错误才是「图像获取失败」。 |

主界面不再有历史录制 / 交付 / 质量报告大面板：这些信息进入日志窗口；「历史录制」和「录制详情」以弹窗提供（含重试交付、校验 SHA256、质量检测、查看日志、打开目录、人工恢复——人工恢复需手输 `REPAIR <session>` 确认短语）。底层 REST 能力一个都没有删。

## 新增 stop_reason / 会话字段（recorder 加固，见 reports/6_sigabrt_investigation.md）
`recorder_crash_sqlite`（SIGABRT + SqliteException）、`recorder_abort`、`recorder_segv`、`recorder_exited_rc<N>`；`session.json` 增加 `phase`(starting→running)、`failure{kind,rc,summary,elapsed_s,early,core_pattern,rosbag2,rmw,ros_domain_id}`、`recorder_stderr_tail[]`；`manifest.json.recorder_failure`。启动 3 s 内 Recorder 死亡时 `insight-capture record` 以 **rc 2** 返回并打印原因与日志尾部（不再「先报成功」）。


## 相机恢复时间线（V1.1）
`device.recovery = {open, current, history[≤5]}`；每个 episode：`{id, generation, stages:[{stage, t_s, dt_s, detail}], total_s}`，阶段依次为
`net_up`（网络接口恢复）→ `participant_ready`（DDS 参与者重建）→ `ros_discovery` → `first_valid` → `core_recovered` → `preview_recovered`，时间全部来自 monotonic 时钟。
`device.net = {interfaces, participant_interfaces, net_restarts}`：在 DDS 参与者创建**之后**才出现（或换了 ifindex/IP）的网卡，Fast DDS 看不到，监控进程会在 ≤0.25 s 内检测到并重建参与者
（相机正在出数据时不重建；容器/VPN 类接口忽略；冷却 3 s）。日志窗口逐阶段输出「相机恢复进度：…（+x s）」及「相机恢复完成」汇总。预览帧超过 2 s 不再提供（不会用旧画面冒充实时）。

## 数据导出（V1.2）
仅限状态为 COMPLETE 且已交付的录制（`session.actions.export == true`）。导出在独立后台进程中执行（`insight-capture export`，nice/ionice 低优先级），不阻塞 Web 服务；export 不计入「互斥任务」，既不阻止录制，也不受 Recorder 影响。
* `POST /api/console/export {session, mode: "full"|"report"}` → `{ok, job}`；失败码：`not_complete` / `bad_mode` / `busy`（已有导出在运行）/ `low_disk`（剩余空间不足，导出后须保留 ≥5 GB）
* `GET /api/console/exports?session=<id>` → `{exports:[{export_id, mode, phase: preparing|packing|finalizing|done|failed|cancelled, bytes_done, bytes_total, current, elapsed_s, error, file, size, sha256, sha256_file}]}`
* `POST /api/console/export/cancel {export_id}`：终止导出进程，仅清理 `.part` 临时文件
* `GET /api/console/export/download?name=<zip|zip.sha256>`：流式下载（1 MiB 分块），文件名严格白名单
* 输出目录 `<root>/.console/exports/`（不在会话目录内）；文件名 `<session>_<mode>_<UTC时间>_<4位随机>.zip` + `.zip.sha256`，重复导出不会覆盖。
* 包结构：`full` = 原始会话目录树（`bag/` 含 metadata.yaml、SHA256SUMS 及其列出的全部文件、delivery.json、contract/）+ `README.md`、`quality_report.html`、`export_manifest.json`、`SHA256SUMS.export`；
  `report` = `quality_report.html/json`、`manifest.json`（已脱敏）、`export_manifest.json`、`DATA_CONTRACT.md`、话题配置、`README.md`、`SHA256SUMS`。ZIP 为无压缩 ZIP64。

## P1.6 配套：事件标记 / 参考数据 / extras（V1.2）
* **录制时长 0 = 手动停止**（`POST /api/console/record {duration_s: 0}`；不传 `--duration`，由「停止录制」结束；磁盘下限保护照常生效）。
* `POST /api/console/marker {label?}`（仅 RECORDING）→ `extras/markers.jsonl` 追加一行：`seq, label, host_wall_ns, host_mono_ns, elapsed_s, camera{role:{stamp_ns(相机原始 header 时间戳，未改动), age_ms}}, vio_state`。界面：录制中出现「事件标记 (M)」按钮，快捷键 M。
* `GET /api/console/session/<id>/reference` / `POST /api/console/reference {session, text}`：`extras/reference/reference.yaml`（+ `.sha256`，覆盖时旧版进 `history/`）；格式见 `insight_capture/reference.py`；CLI：`insight-capture reference <session> --template | --set FILE | --show | --verify`。录制进行中不可保存。
* `extras/`：录制期间/之后追加的数据，**不在交付的 SHA256SUMS 内**，自带 `extras/SHA256SUMS`（`insight-capture extras <session> --verify`）。内容：`markers.jsonl`、`vio_status.jsonl`（每次变化 + 每 5 s，含主机时钟与 IMU header 时间戳）、`camera_status.jsonl`（supervisor 每 60 s 读相机只读 API：温度、HDR、深度模式、时间同步、相机-主机时钟差；**曝光：该固件的只读 API 无此项，如实标记 available=false**）、`reference/`、`derived/calibration.json`（CameraInfo K/D/R/P + /tf_static 全部边）、`derived/vio_status.json`（VIO 状态时间线）。
* `device.vio = {state, count, since_s, last_msg_age_s, changes}`：VIO 状态字符串原样（TRACKING / TRACKING_STATIC 视为正常，其他状态记录 WARN，含义未经厂商确认）。vio_status 不计入相机话题数 / 连接判定。
* 深度与左 IR 的关系：`config/depth_frame_relation.json` + DATA_CONTRACT `DEV-DEPTH-FRAME`；可复测：`python3 tools/depth_ir_relation.py <会话目录>`。
* 共享样式：`/insight-ui.css`（设计令牌 + 组件），示例页 `/insight-ui.demo.html`。
