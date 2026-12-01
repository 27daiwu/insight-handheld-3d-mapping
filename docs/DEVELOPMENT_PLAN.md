# 开发计划与状态

## P1 — 手持三维建图（已完成，基线 v1.0.0）

| 里程碑 | 状态 |
|---|---|
| M1 采集端从真实 Insight 9 产出完整会话（录制、监控、交付、质量报告） | 完成（`capture/`） |
| M2 计算端读取会话并离线重建 | 完成（`mapping/`，自写 VIO + RGB-D 融合流水线；RTAB-Map 后端可选） |
| M3 端到端：手持扫描 → 点云/网格 → 查看/测距/导出 | 完成（Web 控制台） |
| M4 nvblox GPU 融合 | 未做（由自研分块 CUDA TSDF 替代；P2 再评估） |

## P1.7.1 — 协议统一（完成）

- 根目录协议以采集端实测 v0.4 为基础重写：`docs/DATA_CONTRACT.md`、`schemas/session_manifest.schema.json`（对应 manifest `0.3-draft`）、`config/insight9_topics.yaml`（fw 2.1.5 实测话题表）。
- `tools/validate_manifest.py` 校验整个会话（schema、布局、SHA256SUMS、话题角色、`extras/`），只读；四组真实录制全部通过。
- `extras/reference/reference.yaml`（采集端写）与计算端绝对精度工具的参考数据导入接口统一（协议 §8，`mapping/docs/P15_ABSOLUTE_ACCURACY.md`）。

## 遗留（不在 P1 范围）

- 绝对精度未验证：需要独立实测参考（`mapping/docs/P16_CAPTURE_SIMPLE.md` / `P16_CAPTURE_FULL.md`）。
- 协议中标 `[?]` 的项（深度单位、IMU 轴向、VIO 位姿语义、相机时间同步）需要厂商信息或实验。
- 两端 UI 设计令牌对齐、薄物体/边缘由原生深度决定的限制、非流形边等见 `mapping/README.md` §11。

## 规则

- 协议变更只经 `main`；合并前需通过 `tools/check_boundaries.sh`。
- 只提交正式业务代码、必要配置、部署脚本与长期维护文档。
