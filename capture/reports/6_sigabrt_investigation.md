# 6. rosbag2 recorder SIGABRT（SQLite 1299）调查报告

- 事件 session：`~/insight_data/real_acceptance/20261127_153301_real_ws`（只读，未修改、未执行 `inspect --repair`；db3 复制到 `/tmp/sigabrt_lab/incident_bag_0.db3` 并以 `mode=ro` 打开）
- 调查环境：WSL2 / Ubuntu 22.04 / ROS 2 Humble / rosbag2 0.15.16 / rmw_fastrtps_cpp；所有实验在 `ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1`（`reports/sigabrt/env.sh` 对 domain 9 直接拒绝），真机未触碰。
- 脚本与日志全部在 `capture/reports/sigabrt/`；临时数据在 `/tmp/sigabrt_lab/`。

## 0. 结论（一句话）

**机制已证明，相机侧触发条件未证明。**
rosbag2 recorder 在 SQLite 写线程里收到一条 `serialized_data->buffer == NULL`（长度 0）的消息 → `sqlite3_bind_blob(NULL,…)` 绑定为 SQL NULL → 违反 `data BLOB NOT NULL`（1299）→ `SqliteException` 在 cache-consumer 线程中未被捕获 → `std::terminate` → SIGABRT（rc −6）。我在沙盒里用「注入一条 NULL/0 长度样本」得到与现场**逐字相同**的日志、rc=−6 与"只有开头若干行"的残缺 db3。
但**到底是什么消息/什么 DDS 行为让一条 NULL 缓冲区进入 recorder，本次没有复现出来**（见 §4、§5）。不要把它写成"相机发了坏包"。

## 1. 时间线（来自 session 目录日志）

| 时刻 (UTC, 2026‑11‑27) | 事件 | 来源 |
|---|---|---|
| 07:33:01.532 | session 创建，manifest `recording` | manifest.json `time.start_utc` |
| 07:33:01.637 | supervisor 启动 `ros2 bag record -s sqlite3 -b 2147483648 --max-cache-size 268435456 --include-unpublished-topics <13 topics>` | recorder.log / session.json events |
| 07:33:02.106 (epoch 1795764782.106) | rosbag2 启动，打开 bag_0.db3（READ_WRITE） | recorder.log |
| …782.113–.129 | 订阅 13 个 topic，打印 `Recording...` / `All requested topics are subscribed` (.1292) | recorder.log |
| …782.1297 | db3 中第一条消息（vio_status）接收时间 | db3 `messages.timestamp` |
| …782.1446 | db3 中**最后一条**（第 28 条，imu）接收时间 | db3 |
| ≈…782.15 | `terminate called … SqliteException … SQLite error (1299)` → SIGABRT。距 `Recording...` 约 15–20 ms | recorder.log；manifest `time.duration_s=0.015` |
| 07:33:02.645 | supervisor 第 1 次（也是唯一一次）心跳：bag 40960 B，elapsed 1.0 s | session.json |
| 07:33:03.661 | supervisor 发现 rc=−6，写 `stop_reason=recorder_exited_rc-6`，`stopped_abnormal`，清 active marker | session.json |

用户感知延迟：recorder 在 ~0.02 s 死亡，supervisor 的轮询周期 1 s，`record` 命令等到 `status=="recording"` 就已经返回成功（见 §6），所以**用户几乎肯定先看到"录制已开始"**，失败只出现在 session.json。

## 2. 证据表

| # | 事实 | 来源 | 如何验证 | 状态 |
|---|---|---|---|---|
| 1 | 日志含 `SqliteException … SQLite error (1299): constraint failed`，随后被信号终止 rc=−6 | `recorder.log`、`session.json` | 直接读取 | 已证明 |
| 2 | bag_0.db3 恰有 28 行，仅小 topic（vio_status 1、camera_info(infra2) 5、imu 10、vio_100hz 11、tf_static 1），无 image/depth 行，无 metadata.yaml | db3 副本 | sqlite `mode=ro` 查询；`integrity_check=ok` | 已证明 |
| 3 | `messages.data BLOB NOT NULL` | db3 schema | `select sql from sqlite_master` | 已证明 |
| 4 | 1299 = SQLITE_CONSTRAINT_NOTNULL（= 19 | (5<<8)） | SQLite 文档 | 核对 | 已证明 |
| 5 | `SqliteStatementWrapper::bind(shared_ptr<rcutils_uint8_array_t>)` 把 `value->buffer`/`buffer_length` 直接传给 `sqlite3_bind_blob(…, SQLITE_STATIC)`，NULL 指针 ⇒ SQL NULL | rosbag2 0.15.16 源码（`/tmp/sigabrt_lab/src/sqlite_statement_wrapper.cpp`），且 `humble` 分支 / `rolling` 仍是同样代码 | 读源码 + 实验 #10 | 已证明 |
| 6 | 已装版本 0.15.16；上游 0.15.17 changelog 对该路径**无修复**；上游 issue ros2/rosbag2#1971 同样症状，开放、无复现、`more-information-needed`（作者要求 core dump，拿到一份 aarch64 core 但维护者无法解析） | GitHub API | web fetch | 已证明（issue 状态以 2026‑05 为准） |
| 7 | 前两次真机录制（相同命令）成功：257 317 / 241 442 条消息，rc=0，`complete` | `~/insight_data/real/*/manifest.json` | 读取 | 已证明 |
| 8 | 无 core 文件：`core_pattern=|/wsl-capture-crash %t %E %p %s`（该程序缺失），`ulimit -c = 0` | `/proc/sys/kernel/core_pattern`，`ulimit -c` | 实测 | 已证明 |
| 9 | 事发 session 的 camera_info 三个 topic 有 `pub_count=2`（其余 1），相机 `dds_type=cyclonedds` 而主机是 FastDDS；`insight_monitor`/`insight_full` 等多个节点同时在线 | plan.json、preflight.json | 读取 | 事实已证明；与崩溃的关系**未知** |
| 10 | **注入实验**：`LD_PRELOAD` 拦截 `rcl_take_serialized_message`，把第 29 个成功样本改成 `buffer=NULL,cap=0,len=0`（正是 rmw_fastrtps 在"空 DDS 样本 + 新建 `SerializedMessage(0)`"时会交给 rclcpp 的状态；`SerializedMessage(0)` 的 buffer 实测为 NULL）。生产命令 + sim_fw215 背景负载 ⇒ 日志逐字相同、rc −6、db3 仅有 28 行（本次 24–28 行，随写批次而异）、无 metadata.yaml | `sigabrt/inject_null_take.c`、`repro.sh inject`、`/tmp/sigabrt_lab/inject_repro/` | 实跑 ×3 | 机制已证明 |
| 11 | **纯 sink 最小复现**：`rosbag2_py.SequentialWriter.write(topic, b"", t)` 一条空 bytes ⇒ 同样 terminate、rc −6，db3 仅含此前的行。说明**任何**写入层面的零长度负载都会杀死进程，不需要 DDS | `sigabrt/min_sink_repro.py` | 实跑 | 已证明 |
| 12 | 端到端：用真正的 supervisor（`insight-capture record`）+ 注入，得到 `recorder_exited_rc-6`、`stopped_abnormal`、manifest `recorder_rc=-6`，与事发 session 字段一致 | `/tmp/sigabrt_lab/data/*_inj` | 实跑 | 已证明 |

> 更正任务书里的一处细节：rosbag2 0.15.16 源码里默认（preset `none`）写入配置是 `optimized_writing_pragmas`（头文件里为 `journal_mode=MEMORY; synchronous=OFF`），与任务书说的 `journal_mode=OFF` 不完全一致（我没有在运行中的连接上 `PRAGMA journal_mode` 查询去核实实际值）；`--storage-preset-profile resilient` 是 `WAL + synchronous=NORMAL`。"崩溃前已提交批次的行保留、出错那一批未提交的行丢失"与实验观察一致（注入实验 24 或 28 行），但我没有逐页验证事务边界，所以 28 这个数字本身只能说"与批边界吻合"。

## 3. 根因链与置信度

```
[A] 某条样本在 recorder 回调里 serialized_message 为 buffer==NULL / length==0       ← 触发（未知来源）  置信度：A 的存在 高（推断：NOT NULL 约束只能由此触发）；A 的来源 无
 → [B] Writer::write(shared_ptr<SerializedMessage>) 直接 release_rcl_serialized_message()，不检查长度   已证明（读源码+实验）
 → [C] cache 线程 SqliteStorage::write(vector) → bind_blob(NULL) = SQL NULL → 1299                    已证明（实验 10/11）
 → [D] SqliteException 在 cache-consumer std::thread 内无 try/catch → std::terminate → SIGABRT          已证明（实验 10/11；上游源码无 catch）
 → [E] 进程退出 rc=-6；metadata.yaml 未写；supervisor 只看到 recorder_exited_rc-6                        已证明（实验 12）
```

关于 [A]，可能性（**全部未证实**，按我的主观排序，仅供下一步取证）：
1. FastDDS 在接收端交给 rcl 一条"有效但 payload 为空"的样本（例如 Cyclone 发端 → FastDDS 收端的 CDR/分片/类型兼容边界情况；事发时主机侧同时有 monitor、probe 等多个 reader 与相机刚完成匹配，是首次 4–15 ms 内的"启动期"）。相机确为 CycloneDDS，主机为 FastDDS，两个前序成功录制也是同样组合 → 它是**间歇性**问题，与上游 #1971"同命令多次成功，偶发崩溃，且多在启动或几十秒内"相符。
2. rmw_fastrtps 在 `take` 路径上缓冲复用/`getBufferSize()==0` 的偶发。
3. 相机重启 / 发布者刚好断开重连（`pub_count=2` 的 camera_info 暗示曾有两个发布者，可能是相机上有第二个发布节点或残留）。

## 4. 我试过什么、没有复现的部分（诚实记录）

| 尝试 | 结果 |
|---|---|
| rclcpp `GenericPublisher` 发布 0 长度 `SerializedMessage(0)`、buffer=NULL、仅 4 字节头、3 字节垃圾、64 MiB 大包（`rawpub`，`lab_run.sh`） | **空/NULL 样本根本不会到达订阅端**（`rawsub` 无输出，recorder 记 0 行，rc=0）；4 字节、3 字节、64 MiB 样本都被正常录下（4 B / 4 B / 67 108 864 B）。即 FastDDS 同厂商路径下无法制造该条件 |
| 生产命令 + sim_fw215（`--small`）起停 ×12 次（`stress_start.sh`） | 12/12 正常，无崩溃 → 单靠启动竞争在 sim 上无法触发（sim 为 FastDDS→FastDDS） |
| transient_local 回放（vio_status、tf_static 均为 transient_local，sim 已包含） | 正常 |
| 跨厂商：`cyclonedds` Python 0.10.2 纯 DDS 发布者 emulate 相机（`cyclone_pub.py`）→ FastDDS recorder | imu(400 Hz)/vio(100 Hz)/transient_local String 能被正常录制，无崩溃；**但 Image/CompressedImage（我手写的 IDL）在 FastDDS 端没有被匹配/接收**（≤4 KB 不通，12 KB 以上 rawsub 能收到，递增到 348 KB 时 recorder 里仍没有图像行），原因没查清，所以"Cyclone→Fast 大消息分片"这个假设**没有被真正测试**。`rmw_cyclonedds_cpp` 未安装（`dpkg`/`ls /opt/ros/humble/share` 无），无法做 RMW 层的跨厂商 |
| 不同 cache、不同选项下"注入"后的结果 | 见 §5（那只说明注入后的存活性，不能说明触发条件） |

**因此：不能声称"相机发了坏包"；也不能排除 FastDDS 自身、主机 I/O 抖动、WSL2 网络等因素。** 下一步需要（a）在真机上带 core 或 `gdb`/`LD_PRELOAD` 日志再抓一次；或（b）部署下面的"零长度样本日志钩子"。

## 5. 缓解方案实验（注入第 29 个 NULL 样本后的结果，`matrix.sh`）

| 选项 | 结果 | 结论 |
|---|---|---|
| 默认（生产命令） | rc −6，1299，24 行 | 基线 |
| `--storage-preset-profile resilient`（WAL+NORMAL） | rc −6，28 行 | **不能避免崩溃**，只让已提交行更稳 |
| `--max-cache-size 0`（直接写） / 1 MB / 64 KB | 全部 rc −6 | 缓存大小与此无关（异常抛在 cache 线程或调用线程都会 terminate） |
| `--snapshot-mode` | rc 0，但 0 行 | 不是修复：快照模式只有调服务才落盘 |
| `--compression-mode file` | rc −6 | 无效 |
| `--compression-mode message` | rc **−11（SIGSEGV）** | 更糟：另一条代码路径对 NULL 缓冲区直接解引用 |
| `-s mcap` | 参数被拒（rc 2）：仅有 `sqlite3`/`my_test_plugin`；`rosbag2_storage_mcap` 未安装 | 要用 MCAP 须 `sudo apt install ros-humble-rosbag2-storage-mcap`（本次没有 sudo，未装；MCAP 对 0 长度 payload 是否同样崩溃**未测**） |
| Python 的 `rosbag2_py.Recorder().record()` 包 `try/except` | **捕不到**：仍然 `terminate`，rc 134 | 因为异常在 C++ 线程里 |
| Python（rclpy raw 订阅 + `rosbag2_py.SequentialWriter`）自写 recorder | 向 writer 写入 `b""` 同样 terminate（实验 11）。**意外发现**：rclpy 的 executor `_take_subscription` 之后 `if msg:` 会把空 bytes 当作"无消息"丢弃，所以同样注入下 `poc_py_recorder.py` 两种模式（过滤/不过滤）都存活（rc 0，分别写 4544 / 2580 行，库中无空行）——即 rclpy 路径天然免疫这类样本（只证明了该注入点，不等于证明了真实触发免疫） | 技术上可行但要自维护一个 recorder（QoS 覆盖、topic 发现、分裂、metadata 都要重写），风险大 |
| watchdog 重启到 `bag_part2`（`watchdog_poc.sh`） | 可行：part1 1.3 s 崩溃（28 行），part2 正常录 6252 行；**两段之间数据空洞 2.65 s**，且破坏 "单 bag" 契约 | 不推荐 |

SIGINT/SIGTERM 行为（实测）：`ros2 bag record` 是 python 解释器进程本身（`/usr/bin/python3 /opt/ros/humble/bin/ros2 …`，没有子进程，`rosbag2_py` 在同一进程的线程里跑 C++ recorder），所以 supervisor 对 `child.pid` 发 SIGINT 直接作用于 recorder，rc=0 且写出 metadata.yaml；SIGTERM 也是 rc=0、metadata 完整；SIGKILL 则 rc=137、无 metadata。`ros2 bag record` 崩溃时返回码**确定**为 −6（Popen 视角；shell 为 134），注入实验的所有 sqlite3 写路径（默认/resilient/各 cache 大小/file 压缩）以及 supervisor 端到端共 ≥8 次均为 −6（compression=message 变为 −11）；另有 1 次手工 timeout 包装为 134。

## 6. supervisor / recorder 生命周期的批评（`recorder.py`，未修改）

1. **启动判定过早**：`start()` 只等 `session.json.status=="recording"`，而 supervisor 一创建 Popen 就写该状态，并不等 recorder 打出 `Recording...`。所以 recorder 20 ms 后死亡，`record` 仍返回 0 并打印 "recording started"。（实测 `record` rc=0 然后 session 为 stopped_abnormal。）
2. **早期失败无区分**：<10 s 内死亡与 5 分钟后死亡被同样对待；没有 `early_failure` 标记，Web 无法给出"启动即崩溃，请重试"。
3. **stderr 只混在 recorder.log**，没有尾部摘录进 `session.json`/`manifest.json`；控制台只能显示 `recorder_exited_rc-6`（`describe_stop_reason` 能翻成 "SIGABRT"，但看不到 `SqliteException`）。
4. **无分类**：`rc −6 + SqliteException` 与随便一个 −6 同名。
5. **无 core/backtrace**：`ulimit -c 0` 且 core_pattern 管道指向不存在的程序。supervisor 可在 `preexec_fn` 里提升 `RLIMIT_CORE`，但在本机因 `wsl-capture-crash` 缺失仍无效——这个要用户在 WSL 里设置 `kernel.core_pattern=/tmp/core.%e.%p`（需 sudo）才有用。
6. **supervisor 被 SIGKILL 时 recorder 变孤儿**：没有 PDEATHSIG。已验证 patch 用 `prctl(PR_SET_PDEATHSIG, SIGINT)` 后，supervisor `kill -9` 时 recorder 会收 SIGINT 并干净关闭（metadata.yaml 写出）。这个改变了原先"孤儿继续录"的语义，需要你确认（原集成测试 `test_crash_then_inspect_repair_replay` 同时 SIGKILL 两者，不受影响）。
7. **用户请求停止期间 recorder 崩溃被当成 `completed`**：`rc≠0` 但 `flag.stop` 为真时 reason 仍是 `completed`/`user_stop` → `status=complete` 并触发自动交付，会把残缺 bag 当成完整。patch 里修正。
8. **失败后无出口**：没有 `FAILED` 说明/建议；`active_marker` 的清理是对的（实测已删除），`stop` 对已结束 session 也正确返回。
9. **manifest finalize 在异常退出时是诚实的**（实测：`status=stopped_abnormal`、`metadata_present=false`、`recorder_rc=-6`、topic 计数来自 db3），这点不用改。

## 7. 方案取舍与推荐

| 方案 | 优点 | 缺点 | 建议 |
|---|---|---|---|
| (a) fail-fast + 明确 FAILED 原因 + 保留 db3 + 早期失败检测 | 改动小、不破坏单 bag 契约、不丢证据 | 不能让这条录制继续 | **推荐（立即做）** |
| (b) 自动重启到新 bag（bag_part2） | 数据可能继续 | 破坏单 bag 契约、段间空洞（实测 2.65 s）、要重做 manifest/时间对齐 | 不推荐；可做成"用户一键重新开始新 session" |
| (c) 起录前把关 | 降低概率 | 没有已知可检测的前兆 | 仅保留已有 preflight；可加 `--probe` 期间检查每个 topic 样本长度>0 |
| (d) 分类 `recorder_crash_sqlite` | Web 能给出具体提示 | 无 | 推荐，已含在 patch |
| (e) 换 MCAP | 上游推荐的更抗崩溃方案 | 需安装插件、改变 DATA_CONTRACT 的 sqlite3 约定、对空 payload 的行为未测 | 作为后续评估，不是现在的修复 |
| (f) 自写 Python recorder 过滤空样本 | 能消除这一类崩溃 | 重写 recorder 的大量功能，吞吐风险（4 路图像 + 30 Hz） | 不推荐 |
| (g) 升级 rosbag2 0.15.17 | 版本更新 | changelog 无关键修复 | 不会解决 |
| (h) 向上游补充信息 | 打破"无复现"僵局 | 需要 core 或最小用例 | 可贴 §2 #11 的 5 行最小用例：写入空 bytes 就 terminate（这是 rosbag2 缺陷：应跳过/报错而不是 abort）|

**推荐修复**：采纳 `proposed_recorder_hardening.patch`（见 §8），然后让用户在遇到 `recorder_crash_sqlite` 时一键"重新开始新录制"；并在 WSL 里配置 `core_pattern` 以便下一次留下 core。**根因（相机侧触发）仍要靠下一次复现时的 core 或 `LD_PRELOAD` 日志确认**。

## 8. 补丁（`reports/sigabrt/proposed_recorder_hardening.patch`，未应用到工作树）

`git apply --check` 通过（对当前工作树 = HEAD 的 recorder.py）。内容：
- `classify_exit()`：`rc==-6 && 'SqliteException' in stderr` → `stop_reason=recorder_crash_sqlite`；其他 SIGABRT → `recorder_abort`，SIGSEGV → `recorder_segv`；
- 异常退出时把 recorder.log 最后 30 行写入 `session.json.recorder_stderr_tail`，并写 `session.json.failure`（kind、rc、summary、elapsed_s、`early`(<10 s)、core_pattern、rosbag2 版本、RMW、domain）及 manifest `recorder_failure`；
- `session.json.phase`: `starting` → `running`（见到 `Recording...` 且存活 ≥3 s 才置 running）；`record` 命令据此判定成功，否则打印 ERROR + 摘要 + stderr 尾 + "session 已保留（db3 未删除）"并返回 2；
- 启动期轮询由 1 s 改为 0.25 s；
- `preexec_fn`：`RLIMIT_CORE=hard`、`PR_SET_PDEATHSIG=SIGINT`；
- 用户请求停止期间 recorder rc≠0 不再记为 complete/不触发自动交付；
- 其余行为（SIGINT 停止、duration、low_disk、finalize、交付）保持不变。

验证（均在沙盒，patch 应用在 `/tmp/sigabrt_lab/captree` 副本）：
- 注入 NULL 样本 → `stop_reason=recorder_crash_sqlite`，`failure.early=true`，stderr tail 正确，`record` 返回 2 并打印原因；
- 正常录制 → `complete / duration_reached / rc 0 / phase running`；
- supervisor `kill -9` → recorder 收 SIGINT 并写 metadata.yaml；
- `tests/test_integration.py` 在补丁副本上 5 passed（139.85 s，随机隔离 domain 120–200）。
- **未运行**完整测试套件（121 个），且 `console/sessions.py::describe_stop_reason` 目前对 `recorder_crash_sqlite` 会原样显示 key，需要在 console 里加映射（该目录当前是未跟踪文件，我没有改）。

## 9. Web 控制台应如何呈现

- 状态 chip：`录制失败`（红），而不是 `stopped_abnormal`。副标题（`stop_reason` 映射）：`recorder_crash_sqlite` → "录制进程崩溃（rosbag2 SQLite 写入错误，SIGABRT）"。
- 若 `failure.early == true`：显示 "启动后 {elapsed_s}s 内崩溃——通常重试即可（此前两次相同配置成功）"，主按钮 **重新开始录制**（新 session，不改旧的）。
- 折叠面板"诊断详情"：rc、`failure.summary`、`recorder_stderr_tail`（最后 30 行）、rosbag2/RMW/domain、core_pattern 是否可用、日志路径。
- 明确说明："已保留 N 条消息的部分 db3（无 metadata.yaml），**不是完整数据**，不要交付；可用 `inspect --repair` 仅为取证。"
- 对于 `record` 返回前的状态（`phase=starting`）显示 "正在启动…"，不要在 `Recording...` 之前显示"录制中"。
- 不要写"相机发送了坏数据"；写"原因未确定（rosbag2 已知偶发问题，上游 #1971）"。
- 建议在连续两次 `recorder_crash_sqlite` 后提示"请联系维护者并附带 session 目录"。

## 10. 还不知道的

1. 哪个 topic、哪个样本（第 29 条）是空的；是 DDS 层的空样本、rmw_fastrtps 的 take 异常，还是主机/WSL2 瞬时问题。
2. 为什么前两次 + 之前所有测试都没出现（概率、与"相机刚启动/重连"的关系）。
3. 0.15.17 或 MCAP 对该情形是否更好（未测，MCAP 未安装）。
4. 批写入事务的页级细节（24 vs 28 行）只做了现象观察。
5. 事发时 camera_info `pub_count=2` 是否意味着有第二个发布者以及它是否相关。
6. Cyclone→FastDDS 大图分片路径没有被我的 emulator 覆盖到。

## 11. 复现步骤

```bash
cd ~/insight-handheld-3d-mapping/capture/reports/sigabrt
bash repro.sh sink      # 纯 sink：一条空 payload → terminate，rc -6
bash repro.sh inject    # 生产命令 + sim_fw215 + LD_PRELOAD 注入第 29 个 NULL 样本（domain 77）
bash repro.sh matrix    # 上述 + 选项矩阵（resilient/cache/compression/snapshot/mcap）
bash repro.sh all
# 单项
./stress_start.sh 12 4          # 起停压力（需先起 sim_fw215，domain 77）
./watchdog_poc.sh               # bag_part2 重启 PoC
```

## 12. 文件清单（均在 `capture/reports/sigabrt/` 下，除本报告）

`env.sh`（强制 domain 77）、`repro.sh`、`min_sink_repro.py`、`inject_null_take.c`、`matrix.sh`、`lab_run.sh`、`stress_start.sh`、`watchdog_poc.sh`、`poc_py_recorder.py`、`cyclone_pub.py`、`rawpub/`（`rawpub.cpp`/`rawsub.cpp`/CMakeLists）、`proposed_recorder_hardening.patch`。

## 13. 主智能体复核与实际修复状态（2026-11-27 晚）

**已应用到工作树**：`proposed_recorder_hardening.patch` 已 `git apply`（`insight_capture/recorder.py`），Console 的 `describe_stop_reason` 已补充 `recorder_crash_sqlite / recorder_abort / recorder_segv` 映射与「启动期失败」原因。**这是"失败可见 + 证据保留 + 不把残缺 bag 当完整"的加固，不是对根因的修复**：rosbag2 对空负载的 abort 无法在我们这一层避免（§5 全部无效），相机/DDS 侧的触发条件仍未证明（§10）。

**复核结论**
* 机制链 [B]→[E] 已由 Agent A 复现并经我核对原始日志/db3（28 行、无 metadata、`bind_blob` 源码）：成立。触发源 [A] 未证明——本报告不把它归咎于相机。
* 额外发现（与本次崩溃无关，但同属"录制可靠性"）：在模拟器里，`ros2 bag record` 偶发（约 1/3~1/2 的短录制）在新进程订阅时还看不到发布者端点，按默认 RELIABLE/VOLATILE 订阅，随后日志出现 `offering incompatible QoS. No messages will be sent to it`，导致 **BEST_EFFORT 的 IMU 整段 0 条**（见 session `20261127_164504_ui40`：imu=0，其它话题正常；`/tf_static` 也曾因此 0 条）。真机两次成功录制未遇到，但同一竞态在真机上同样可能发生（IMU 在真机上也是 BEST_EFFORT keep-1）。
* **已修复**：`record` 把预检时观察到的发布者 QoS 写入 `plan.json.topics[].offered_qos`，supervisor 生成 `<session>/qos_overrides.yaml`（仅对 best_effort / transient_local 的话题固定 reliability/durability，history=keep_last）并以 `--qos-profile-overrides-path` 传给 recorder。验证：修复前模拟器 3 次中 1 次 imu=0；修复后 4/4 次 imu 3500–3900 条、tf_static=1、日志无 `incompatible`。（样本小，4 次为"未再出现"，不是统计证明。）
* 同一次验证中，故意写错的 override（缺 history/depth）使 recorder 0.3 s 退出：加固后的 `record` 立即返回 rc 2，session 记为 `stopped_abnormal` + `EARLY FAILURE after 0.3s`，说明早期失败检测在实际生效。

**仍需用户做的**：① WSL 里设置 `sudo sysctl -w kernel.core_pattern=/tmp/core.%e.%p`（当前 `|/wsl-capture-crash` 不存在，下次崩溃仍不会有 core）；② 下一次真机验收前先 `./start.sh` 并在 Web 里用预检；若再次出现 `recorder_crash_sqlite`，保留整个 session 目录与 core 提供给维护者/上游 issue #1971。
