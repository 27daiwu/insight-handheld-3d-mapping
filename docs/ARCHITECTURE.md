# Architecture

## Overview

```
 Insight 9 ──ROS 2 Humble / Fast DDS──▶ [Capture · Ultra 7 laptop]
                                            │ rosbag2 (MCAP | SQLite3)
                                            ▼
                                   Session directory  (DATA_CONTRACT.md)
                                            │ copy / sync
                                            ▼
                                  [Mapping · RTX 4090 desktop]
                           摄取校验 → 轨迹 → CUDA TSDF 融合 → 网格后处理 → Web 控制台
```

The **Session** is the only interface between the two halves. Capture produces
Sessions; mapping consumes them. Neither reads the other's code or private formats.

## Components

### Capture (`capture/`, Ultra 7 laptop)
- Subscribes to Insight 9 ROS topics (see `config/insight9_topics.yaml`; fw 2.1.5, prefix `/camera/camera`).
- Records rosbag2 with original ROS timestamps untouched.
- Collects environment facts (firmware, ROS, DDS, camera config) and
  writes `manifest.json`, `quality_report.json`, `SHA256SUMS`, `delivery.json`, `contract/` snapshot (and optional `extras/`).
- Computes quality stats (drops, duration, integrity) and finalises the manifest.
- Must stay lightweight: no SLAM/reconstruction on the laptop.

### Mapping (`mapping/`, RTX 4090 desktop)
- Validates a Session before processing (SHA256SUMS, completeness; `tools/validate_manifest.py` for the protocol check).
- Reads the bag directly (SQLite3/MCAP), estimates the trajectory from the camera's VIO rotation + visual translation + loop closures,
  fuses depth with a weighted CUDA TSDF (monolithic or block-wise) and exports point cloud / mesh (see `mapping/docs/PIPELINE.md`).
- Serves a local web console (jobs, 3-D viewer, measurement, export).
- Writes outputs outside the Session's `bag/` (never mutate raw data).

### Protocol (main)
- `docs/DATA_CONTRACT.md`, `schemas/session_manifest.schema.json`, `config/insight9_topics.yaml`; `tools/validate_manifest.py` validates a Session (read-only).
- `tools/` validation utilities and `tests/` contract tests.

## Principles
1. Raw data is immutable; original ROS timestamps preserved.
2. One data format, owned by main.
3. Record what was *actually* observed (resolution, rate, encoding), not what was configured.
4. Capture and mapping are independently buildable and testable using Sessions as fixtures.

## Open items

- 数据协议以 `docs/DATA_CONTRACT.md`（v0.4，基于采集端实测）为准；未验证项（深度单位、IMU 轴向、VIO 位姿语义、相机时间同步）见其 §9。
- 绝对精度需要独立实测参考：采集端写 `extras/reference/reference.yaml`，计算端读取并评估（协议 §8）。
- 会话在两台机器之间的传输目前是 rsync / U 盘 / NAS 复制，随后用 `SHA256SUMS` 校验。
- 采集端与计算端 UI 的设计令牌对齐（计算端已提供 `/api/ui/tokens` 与 `?embed=1`）。
