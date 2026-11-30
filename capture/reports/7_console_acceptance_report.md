# 视觉建图控制台 V1.0 验收报告（模拟验收，未做新的真机录制）

日期：2026-11-27。范围：仅 `capture/`，未改 `mapping/`、历史数据、冻结成果。

## 测试结果
全量 `pytest tests`：**264 passed, 0 failed**（417 s）。其中原有 M1/M2 等 121 个测试全部通过；新增 143 个：
`test_console_sessions` 18、`test_console_api` 102（无 ROS）、`test_console_e2e` 11（模拟器 + 真实控制台 + 真实 Recorder）、`test_console_start_sh` 12。
（中途一次回归曾有 1 个 `test_integration` 因模拟器偶发漏发导致预检 FAIL 而失败，最终全量复跑通过，属偶发。）

## 任务书第七节逐项
| # | 验收项 | 结果 | 依据 |
|---|---|---|---|
| 1 | `./start.sh` 一键启动 | 通过 | test_console_start_sh（daemon/前台/重复启动/端口占用 rc4/--stop/崩溃自动重启/信号退出） |
| 2 | 浏览器访问四路图像与状态 | 通过 | e2e (a) 四路 JPEG；Edge 1920×1080 截图 `reports/console_ui/` |
| 3 | 预检区分 PASS/WARN/FAIL | 通过 | e2e (b)；rc1=WARN 不是失败；Depth 13.1 Hz 显示 WARN+说明 |
| 4 | 模拟录制开始/停止 | 通过 | e2e (c)(g) |
| 5 | 刷新浏览器不影响录制 | 通过 | 状态全由后端/磁盘推导；e2e 新客户端读同一状态 |
| 6 | 重启 Web 服务不影响录制 | 通过 | e2e (d)：同一 supervisor/recorder pid，bag 增长间隔 <5 s |
| 7 | 自动交付与手动重试 | 通过 | e2e (e)(f) |
| 8 | SHA256 校验 | 通过 | e2e (e)：`sha256sum -c` 与 verify 作业 |
| 9 | 历史会话可读取 | 通过 | API 测试；只读历史根 |
| 10 | Recorder 异常退出显示 FAILED | 通过 | e2e (h) SIGKILL recorder → FAILED，不交付 |
| 11 | 异常会话可进入人工恢复 | 通过 | `repair_available` + 确认短语；DB3 哈希不变 |
| 12 | inspect 不破坏交付清单 | 通过 | e2e (e)：自动 inspect 前后会话目录 stat+hash 一致 |
| 13 | 原有 M1/M2 测试 | 通过 | 121/121 |

## 已知限制 / 未解决
1. SIGABRT 的相机/DDS 侧触发条件**未证明**；已加固为快速失败 + 分类 + 保留证据，未消除根因（`6_sigabrt_investigation.md`）。
2. WSL `kernel.core_pattern` 仍指向不存在的程序，需 sudo 设置后才有 core。
3. QoS 固定修复在模拟器上 4/4 次 IMU 有数据，样本小；真机未验证。
4. 全部验收基于模拟器/Mock，真机尚无有效完整数据集。
5. 界面截图使用 Mock 画面；Edge 无头截图，未做多浏览器测试。
6. supervisor 被 SIGKILL 时 Recorder 现在会收到 SIGINT 并干净收尾（PDEATHSIG），改变了原先「孤儿继续录」的行为。
