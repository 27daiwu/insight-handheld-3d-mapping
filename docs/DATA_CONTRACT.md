# 数据协议 — Session（会话）

**协议版本 0.4**（由 `main` 维护；以采集端实测的 `capture/DATA_CONTRACT.md` v0.4 为基础）。manifest `schema_version`：**`0.3-draft`**（采集端 `insight-capture 0.1.x` 写出）；参考数据 `reference.yaml`：`schema_version: 1`。
机器可读定义：`schemas/session_manifest.schema.json`（manifest）、`config/insight9_topics.yaml`（话题角色/名称/类型）；校验工具：`tools/validate_manifest.py`。

本文件是**规范性摘要**：规定生产者（采集端）必须写什么、消费者（计算端）可以依赖什么。逐字段的实测证据、官方文档对照、状态标记 `[V]/[O]/[?]` 和未决问题在 `capture/DATA_CONTRACT.md`（长文，随每个会话以 `contract/` 快照保存）。两者冲突时以实测证据为准，并在 `main` 上修订本文件。

## 1. 支持范围（实际）

- 设备：Insight 9，固件 **2.1.5**，ROS 2 Humble，ROS 域 9，话题前缀 `/camera/camera`。其他固件/命名空间（如指南 v1.2.0 的 `/insight/*`）**不支持**。
- 已用以下录制验证（`tools/validate_manifest.py` 全部通过，计算端已重建前三组）：`20261130_120231_scale_test`、`20261130_120351_wall_test`、`20261130_120506_room_loop`，另有 `20261130_175502_test_object_pc`（4 s 短录制，仅协议校验）。
- 存储：rosbag2 **sqlite3（默认，所有已交付会话）** 或 **MCAP（可选）**，读取端两者都必须支持。
- 绝对精度、深度单位、VIO/IMU 语义**未验证**（见 §9）。

## 2. 会话目录

`<YYYYmmdd_HHMMSS>_<name>/`（目录名 = `manifest.session_id`；不再使用旧草案的 `session_*` 前缀与 `logs/`、`calibration/`）。

| 文件 | 内容 | 生产者 / 时机 | 必需 |
|---|---|---|---|
| `bag/` | rosbag2：`metadata.yaml` + `bag_N.db3` 或 `bag_N.mcap`，按 2 GiB 分片；原始时间戳不改 | 录制 | ✔ |
| `manifest.json` | 会话描述（§3），开始时写、结束时定稿 | 录制 | ✔ |
| `plan.json`、`preflight.json`、`session.json` | 录制计划 / 预检报告 / 运行状态与心跳 | 录制 | 信息 |
| `recorder.log`、`supervisor.out`、`deliver.out`、`qos_overrides.yaml` | 日志与 QoS 覆盖 | 录制 | 信息 |
| `contract/` | 录制时使用的 `DATA_CONTRACT.md` 与话题配置快照，SHA-256 记在 `manifest.contract_snapshot` | 录制开始 | ✔ |
| `quality_report.json` | 自动质量检查：可读性、完整性、各话题交付速率/丢失、同步、标定、发现项；`status` ∈ `pass|warn|fail` | 交付 | ✔ |
| `SHA256SUMS` | `sha256sum -c` 格式，覆盖会话内除 `SHA256SUMS`、`delivery.json`、`ACTIVE` 外的全部文件 | 交付 | ✔ |
| `delivery.json` | `{status: running|complete|failed, started, ended, quality, sha256sums_files, verify_ok, findings}` | 交付 | ✔ |
| `diagnostics.json` | 连续性诊断（`inspect` 按需写） | 按需 | — |
| `extras/` | 录制期间/之后追加的数据（§7），**不在**交付的 `SHA256SUMS` 内，自带 `extras/SHA256SUMS` | 采集端控制台 | — |

会话目录一经交付，原始文件永不修改；计算端对会话目录**只读**。

## 3. manifest.json（`schema_version: 0.3-draft`）

必需字段（`schemas/session_manifest.schema.json`）：`schema_version`、`session_id`、`status`、`tool{name,version}`、`camera{model,firmware,prefix}`、`time{start_utc,start_wall_ns}`、`topics[]`、`bag{dir,storage,files[]}`。其余字段为可选，**未知字段一律允许并被忽略**（采集端只做增量扩展）。

| 字段 | 说明 |
|---|---|
| `status` | `recording`（进行中）、`complete`、`stopped_abnormal`、`finalize_failed`、`recovered`（经 `inspect --repair` 定稿）。**消费者只接受 `complete`**；`recovered` 仅在人工复核后使用 |
| `stop_reason` | 如 `duration_reached`、用户停止、异常原因 |
| `camera` | 型号、固件（读自相机 Web API，仅 GET）、话题前缀、API 快照（HDR、深度开关、时间同步状态等） |
| `time` | `start_wall_ns`（主机 CLOCK_REALTIME）、`duration_s`、首/末消息接收时间；注释：bag 时间 = 主机接收时间，`header.stamp` = 相机时钟 |
| `topics[]` | 每条录制话题：`role`、`name`、`type`、`required`、`frame_id`、`count`、`reference_hz`、`measured_mean_rate_hz`（**交付速率**）、`measured_stamp_rate_hz`（中位周期速率，**不得用于判断速率或丢失**）、`stamp_first/last_ns`、`recv_first/last_ns`、`est_missing_msgs`、`bytes`、`offered_qos` |
| `bag` | `storage`（`sqlite3`/`mcap`）、`files[{name,size}]`、`size_bytes`、`metadata_present`、`recorder_rc` |
| `depth` | `enabled`（相机侧深度是否开启）。深度可关闭，故 `required=false` |
| `host`、`tool`、`disk`、`preflight`、`events`、`contract_snapshot` | 环境、工具版本（含 git）、磁盘、预检告警、事件日志、合同快照哈希 |

## 4. 话题与角色

`config/insight9_topics.yaml` 是协议级话题表。必需角色：`rgb`（JPEG `CompressedImage`，1088×1920，30 Hz）、`stereo_left`/`stereo_right`（`mono8`，544×640，30 Hz）、`imu`（400 Hz）、`vio`（`vio_100hz` `PoseStamped`，frame `world`，100 Hz）、三个 `*_info`（`CameraInfo`）、`/tf_static`。可选：`depth`（`mono16`，544×640，标称 15 Hz，实际约 13.1 Hz）。附加（`role: extra`）：`vio_image`（30 Hz，与相机帧同时间戳，**重建首选 VIO 来源**）、`vio_image_cov`、`vio_status`（1 Hz，锁存）。

- 无 `depth_info`：深度配准到**左红外相机**（`DEV-DEPTH-FRAME`），消费者使用 `stereo_left_info`。
- 不发布 `/tf` 和 `/static_tf`；`world`（VIO）与相机 TF 树无连接。
- 校验：`tools/validate_manifest.py` 检查必需角色是否录到消息、名称与类型是否与话题表一致；`--check-profile` 检查本表与 `capture/config/topics_v2.1.5.yaml` 是否漂移。

## 5. 时间规则（最重要）

1. `header.stamp` = **相机开机时钟**（秒，单调，无墙钟意义）；所有设备话题同一时钟，左右目戳逐位相同，深度戳等于左目戳。
2. bag 消息时间 = **主机接收时刻的墙钟**，WSL2 上可能阶跃，只用于诊断。
3. 连续性、丢失、同步一律用 `header.stamp`，**不得**用 bag 接收时间计算丢失。
4. 相机时钟与主机时钟之间没有可用对齐（相机时间同步无观测效果）；需要时用 `extras/markers.jsonl`（§7）把操作员事件同时绑定两个时钟。
5. 速率与丢失定义：交付速率 = (n−1)/(末戳−首戳)；计数丢失 = 1 − n/期望，期望 = 跨度×标称+1（戳空间）。

## 6. 质量与完整性规则

- 不完整会话（必需话题缺失/为空、清单与 bag 计数不符、bag 不可读、SHA256 不符、`delivery.json` 非 `complete`）**必须被消费者拒绝或明确警告**；计算端的摄取阶段会校验 `SHA256SUMS`，不符则拒绝。
- 已知的、不视为故障的偏差：深度交付速率约 13.1 Hz（标称 15 Hz，`DEV-DEPTH-RATE`），在质量报告里为 `warn`。
- 对 `quality_report.status = warn` 的会话，消费者可以处理，但应显示发现项。

## 7. extras/（可选，采集端 V1.2 起）

`extras/` 保存录制期间或之后追加的数据，使用自己的 `extras/SHA256SUMS`（每次变更原子重写，`insight-capture extras <session> --verify` 校验），**不影响**交付的 `SHA256SUMS`。内容：

| 文件 | 内容 |
|---|---|
| `markers.jsonl` | 事件标记（追加写）：`seq`、`label`、`host_wall_ns`、`host_mono_ns`、`elapsed_s`、`camera.<role>.stamp_ns`（相机原始戳）、`vio_state` |
| `reference/reference.yaml` + `reference.yaml.sha256` | **独立参考测量**（§8）；覆盖时旧版进 `reference/history/` |
| `camera_status.jsonl`、`vio_status.jsonl`、`derived/calibration.json`、`derived/vio_status.json` | 相机状态/VIO 状态时间线、派生标定与 VIO 摘要 |

之前录制的会话（含上述四组）**没有** `extras/`：这是合法的，意味着没有事件标记、没有参考测量；消费者必须把“无 extras”当作正常情况。

## 8. 参考测量 `extras/reference/reference.yaml`（`schema_version: 1`）

采集端写（控制台参考编辑器 / `insight_capture/reference.py`），计算端读（绝对精度工具）。

```yaml
schema_version: 1
session_id: 20261201_101500_room       # 必须等于目录名
instrument: {name: "Bosch GLM 50-27 CG laser distance meter", accuracy: "±1.5 mm"}   # 可选，影响证据等级
measurements:
  - id: wall_A_B                        # 唯一
    kind: distance                      # distance | length | height | plane_distance | coordinate | angle | custom
    value: 3041.2                       # 数字（coordinate 为 [x,y,z]）
    unit: mm                            # mm | cm | m | deg | rad
    uncertainty: 2.0                    # 1σ，同单位；缺省则该项不能作为绝对参考
    method: "laser, perpendicular to wall"
    description: "wall A to wall B"
    markers: [3, 4]                     # 可选：markers.jsonl 的 seq
    points: ["A", "B"]                  # 可选：自由命名
    map: {measurement_id: "m3"}         # 可选扩展（计算端）：与控制台测量 id 对应；或 {a: [x,y,z], b: [x,y,z]}（VIO 世界系，米）
    notes: ""
```

- 采集端的 `validate()` 只检查上面列出的键，**忽略未知键**，所以计算端的扩展键 `map:` 可以共存。`map:` 取值：`{measurement_id: "<控制台测量 id>"}`、`{a: [x,y,z], b: [x,y,z]}`（VIO 世界系，米），或对 `markers: [s1, s2]` 显式声明 `{camera_displacement: true}`（比较两次事件时相机位置之间的位移，即轨迹尺度，**不是**表面距离，最多得到 INDICATIVE）。
- 计算端映射：`distance`/`length`/`height`/`plane_distance` → 两点长度项（`plane_distance` 按“两平面间距”理解，不是传感器到平面）；`angle`/`coordinate`/`custom` 与 `deg`/`rad` 单位只列出、不参与长度评估；没有 `map:` 链接的项（仅有 `markers`/`points` 或什么都没有）标为 *unlinked*，只记录、**不计入**尺度评估；缺 `uncertainty`、含估计措辞（“约/大概/about”）的项被拒绝（等级 D）。
- 完整性：`reference.yaml` 必须与 `reference.yaml.sha256` 一致、`session_id` 必须等于会话目录名，否则整份参考不可用（逐项列出但标不可用）。
- 计算端查找顺序：显式参数 > 运行目录的 `reference.yaml`（计算端格式或本格式）> 会话的 `extras/reference/reference.yaml`；计算端**不写**会话目录，导入结果（`absacc import-capture-reference`）写入运行目录。**估计值（“约 3 m”）永远不是参考**；没有可用的 A/B 级项时，结论是 `NOT EVALUATED`。细则见 `mapping/docs/P15_ABSOLUTE_ACCURACY.md` §13。

## 9. 未验证 / 已知偏差（不要在其上构建）

深度单位（指南称 mm，仅自洽）、深度无效值约定、IMU 轴向与陀螺单位、VIO 位姿定义（`T_world_imu`？尺度、重力对齐）、相机时间同步机制、`/tf_static` 外参数值的正确性、`image_raw` 话题用途。详见 `capture/DATA_CONTRACT.md` §6、§8、§9。绝对精度需要 §8 的独立参考。

## 10. 版本与变更控制

- 协议变更只经 `main`：同时修改本文件、`schemas/`、`config/insight9_topics.yaml`，并同步 `capture/DATA_CONTRACT.md`（实测证据版）与相应校验。语义化版本：补丁 = 澄清，次版本 = 向后兼容的字段增加，主版本 = 破坏性变更。
- manifest `schema_version` 由采集端写出；新增已知版本时更新 `tools/validate_manifest.py` 的 `KNOWN_SCHEMA_VERSIONS`。
- 采集端与计算端只通过本协议交互；任何一端都不得依赖对方的私有格式。
- 校验：`tools/validate_manifest.py <会话目录…>`（无需 `jsonschema`，已安装则优先使用；只读；`--json` 输出含 `mapping_ready`）。
