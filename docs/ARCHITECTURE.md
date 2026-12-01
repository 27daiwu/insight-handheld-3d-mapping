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
- Subscribes to Insight 9 ROS topics (see `config/insight9_topics.yaml`).
- Records rosbag2 with original ROS timestamps untouched.
- Collects environment facts (firmware, ROS, DDS, camera config) and
  writes `manifest.json`, `logs/`, `calibration/`.
- Computes quality stats (drops, duration, integrity) and finalises the manifest.
- Must stay lightweight: no SLAM/reconstruction on the laptop.

### Mapping (`mapping/`, RTX 4090 desktop)
- Validates a Session against the schema before processing.
- Reads the bag directly (SQLite3/MCAP), estimates the trajectory from the camera's VIO rotation + visual translation + loop closures,
  fuses depth with a weighted CUDA TSDF (monolithic or block-wise) and exports point cloud / mesh (see `mapping/docs/PIPELINE.md`).
- Serves a local web console (jobs, 3-D viewer, measurement, export).
- Writes outputs outside the Session's `bag/` (never mutate raw data).

### Protocol (main)
- `docs/DATA_CONTRACT.md`, `schemas/session_manifest.schema.json`, `config/insight9_topics.yaml`.
- `tools/` validation utilities and `tests/` contract tests.

## Principles
1. Raw data is immutable; original ROS timestamps preserved.
2. One data format, owned by main.
3. Record what was *actually* observed (resolution, rate, encoding), not what was configured.
4. Capture and mapping are independently buildable and testable using Sessions as fixtures.

## Open items (to be resolved during development, not in Phase 0)
- Exact Insight 9 topic names, QoS, frame ids: confirmed by capture-side on real hardware,
  then proposed to main for `config/insight9_topics.yaml`.
- Transport of Sessions between machines (rsync/NAS/USB).
- Whether VIO output is used as RTAB-Map odometry or only as a reference.
