# 开发计划与状态

## P1 — 手持三维建图（已完成，基线 v1.0.0）

| 里程碑 | 状态 |
|---|---|
| M1 采集端从真实 Insight 9 产出完整会话（录制、监控、交付、质量报告） | 完成（`capture/`） |
| M2 计算端读取会话并离线重建 | 完成（`mapping/`，自写 VIO + RGB-D 融合流水线；RTAB-Map 后端可选） |
| M3 端到端：手持扫描 → 点云/网格 → 查看/测距/导出 | 完成（Web 控制台） |
| M4 nvblox GPU 融合 | 未做（由自研分块 CUDA TSDF 替代；P2 再评估） |

## 遗留（不在 P1 范围）

- 绝对精度未验证：需要独立实测参考（`mapping/docs/P16_CAPTURE_SIMPLE.md` / `P16_CAPTURE_FULL.md`）。
- 数据协议（`docs/DATA_CONTRACT.md`、`schemas/`、`config/insight9_topics.yaml`）仍是 Phase 0 草案，与采集端实测的 `capture/DATA_CONTRACT.md`（v0.4）和实际 manifest（0.3-draft）不一致，需要在 `main` 上统一。
- 两端 UI 设计令牌对齐、薄物体/边缘由原生深度决定的限制、非流形边等见 `mapping/README.md` §11。

## 规则

- 协议变更只经 `main`；合并前需通过 `tools/check_boundaries.sh`。
- 只提交正式业务代码、必要配置、部署脚本与长期维护文档。
