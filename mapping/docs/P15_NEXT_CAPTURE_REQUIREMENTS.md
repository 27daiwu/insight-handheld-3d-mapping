# 下一轮真机采集要求（索引）

本文件只做导航，**不含数字**：数字各有唯一来源，避免重复。

**现状：现有三组真机数据（scale_test / wall_test / room_loop）没有任何独立的、带不确定度的外部参考，绝对精度（尺度、深度）全部是 NOT EVALUATED。请等待下一轮真机采集，按下面任一档方案带着真实仪器读数去采；估计值（“大约 3 米”、步测、标称尺寸）一律不算参考。**

| 方案 | 文档 | 器材 / 用时 | 能得到的声明 |
|---|---|---|---|
| **简易方案** | [P16_CAPTURE_SIMPLE.md](P16_CAPTURE_SIMPLE.md) | 卷尺 + 激光测距仪 + 打印的 A4/A3 标记页，≤ 30 分钟 | 地图**尺度**的 INDICATIVE 或 EVALUATED（置信区间宽度取决于条数与长度，文档里按工具预算给出）；不含深度精度 |
| **完整计量方案** | [P16_CAPTURE_FULL.md](P16_CAPTURE_FULL.md) | 标靶板、比例杆、激光墙距梯子、静止站位、重复会话 | 尺度（可证明 ±0.5 %）、深度偏差随距离、已知路径长度、会话间重复性；含验收门槛与对采集端/`main` 的请求清单 |
| 已有会话的回溯实测 | [P15_ABSOLUTE_ACCURACY.md](P15_ABSOLUTE_ACCURACY.md) 第 10 节（`absacc retro-sheet` / `retro-import`） | 场景必须保持原样；卷尺 + 激光 | 与简易方案相同（只有尺度） |

共同规则与工具：

- 证据等级 A–D、自动降级与拒收、尺度评估、`evaluate_run`、CLI：[P15_ABSOLUTE_ACCURACY.md](P15_ABSOLUTE_ACCURACY.md)。
- 参考文件模板：`config/p15_reference_template.yaml`（完整）、`config/p16_reference_simple.yaml` 与 `config/p16_record_form.csv`（简易）。
- 对采集端（`feat/capture`）和 `main` 的请求（事件标记、把 `reference.yaml` 纳入会话、元数据补全、协议字段等）是一份清单，放在 [P16_CAPTURE_FULL.md](P16_CAPTURE_FULL.md) 第 7 节；简易方案只增加其中引用的一条。
