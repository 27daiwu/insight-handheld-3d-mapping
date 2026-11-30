# mapping/ — offline reconstruction (branch `feat/mapping`)

Consumes **Sessions** (`docs/DATA_CONTRACT.md`, owned by `main`) and produces a trajectory, point cloud and mesh.
No camera connection, no capture-side code. Only `mapping/` is modified on this branch.

## Environment (no system packages were installed)
```
source mapping/scripts/env.sh                 # ROS 2 Humble + user-space RTAB-Map/MCAP overlay (if installed)
mapping/scripts/install_rtabmap_userspace.sh  # one-off, no root: apt-get download + dpkg-deb -x into ~/.local/opt/ros-extra
cd mapping && virtualenv --system-site-packages -p /usr/bin/python3 .venv   # python3-venv is not installed
.venv/bin/pip install open3d jsonschema pytest "numpy<2"
```
Tested: Ubuntu 22.04, Python 3.10, ROS 2 Humble, Open3D 0.20.0 (pip, CUDA build), RTX 4090, driver 580 (untouched).

## Usage
```
.venv/bin/python -m insight_mapping.cli validate  <session_dir>
.venv/bin/python -m insight_mapping.cli run       <session_dir> --out <out_dir> [--backend custom|rtabmap_vio|rtabmap_odom] [--sensor rgbd|stereo] [--tsdf-backend tensor-cuda] [--no-texture]
.venv/bin/python -m insight_mapping.cli make-fixture synthetic|tum --root <dir> --id <name> [--tum-dir ...]   # test Session + <id>_gt.npz
.venv/bin/python -m insight_mapping.cli extract   <session_dir> --out <out_dir>      # needed once before backend/compare
.venv/bin/python -m insight_mapping.cli compare   <session_dir> --work <out_dir> --out <cmp_dir> --gt <id>_gt.npz [--sensor stereo] [--analytic]
mapping/scripts/sweep_rtabmap.sh ...                                                   # parallel RTAB-Map parameter sweeps
.venv/bin/python -m insight_mapping.cli bench-gpu <session_dir> --out <out_dir> --trajectory <out_dir>/trajectory.csv
.venv/bin/python -m insight_mapping.cli verify    <out_dir>
.venv/bin/python -m pytest -q                    # all tests (~2.5 min, uses synthetic + TUM fr1/desk if present)
```
`--allow-missing imu` downgrades a missing mandatory stream (needed only for public datasets without IMU).

## Pipeline
| Stage | Module | Notes |
|---|---|---|
| Session load/validate | `session.py` | schema from `../schemas/`, requires `finalized`; logical streams (rgb/depth/left/right/vio_image/vio_100hz/imu/…) resolved from `manifest.streams` via `config/topic_map.yaml` (provisional until `main` verifies real topic names) |
| Bag parse / extract | `bagio.py`, `extract.py` | MCAP or SQLite3; original ROS header stamps kept in every CSV/file name; depth → uint16 mm |
| Quality report | `quality.py` | rates, gaps, drops, header-vs-bag time, image↔VIO / RGB↔Depth / L↔R sync, VIO jumps, intrinsics sanity, TF connectivity, stereo baseline (P vs TF), **RGB/Depth alignment verdict** |
| Frame validation | `slam/frames.py` | tests 4 hypotheses of VIO pose / extrinsic direction against vision (PnP); a mismatch aborts the run |
| VIO → camera trajectory | `slam/vio.py` | `T_odom_cam = T_odom_body @ T_body_cam`; `vio_image` paired within 5 ms, else `vio_100hz` interpolation, never extrapolated |
| Loop closure + pose graph | `slam/pipeline.py`, `slam/vo.py`, `slam/posegraph.py` | VIO-seeded keyframe graph, ORB + depth-PnP verified loops, robust SE(3) graph optimisation (in-repo back-end) |
| RTAB-Map back-end | `rtabmap/backend.py`, `backends.py` | real `rtabmap_slam`/`rtabmap_odom` nodes, lock-step replay; `rtabmap_vio` (external VIO odometry) and `rtabmap_odom` (own rgbd/stereo odometry) |
| Comparison | `compare.py` | 3-way back-end evaluation: ATE/RPE, map accuracy/completeness vs GT-pose map, wall time, RSS |
| Calibration/config | `calib.py`, `calibfiles.py`, `config/topic_map.yaml` | fisheye/plumb_bob rectification, `calibration/` folder fallback, per-run topic/extrinsic/depth-scale overrides |
| Texture / GLB | `recon/texture.py` | view atlas, `mesh_textured.obj` (+mtl/png), `mesh.glb` (z-up → y-up) |
| Reconstruction | `recon/fusion.py` | Open3D `VoxelBlockGrid` TSDF (CPU or CUDA), mesh, view-weighted vertex colours, coloured point cloud |
| GPU evaluation | `recon/bench.py` | measured CPU vs CUDA, GPU memory, equivalence of meshes |

### RGB/Depth rule
RGB and Depth are never assumed aligned. Geometry is integrated from depth in the **depth camera frame**
(`T_world_depth = T_world_rgb(t_depth) @ T_rgb_depth`, TF extrinsic, pose interpolated to the depth stamp);
colour is attached afterwards by projecting into the RGB image through the calibration with a z-buffer visibility test.
If alignment cannot be proven *and* there is no TF between the frames, the run refuses.

## Output (per reconstruction)
`trajectory.csv` (`stamp_ns,tx,ty,tz,qx,qy,qz,qw`, `T_odom_rgbcam`, optical frame), `map.ply`, `map.pcd`, `mesh.ply`, `mesh.obj`,
`reconstruction_report.json` (time, points, faces, RSS, GPU memory, drift/ATE/RPE if ground truth, loop closures, anomalies,
data-quality summary, output verification). GLB later. Intermediate: `extracted/`, `slam/`, `quality_report.json`.
`mesh.ply/obj` carry per-vertex colours; `mesh_textured.obj` / `mesh.glb` use a view atlas (≤24 RGB views as atlas tiles; triangles seen by no view get a neutral tile).
Proposed protocol additions for `main`: `docs/PROTOCOL_PROPOSAL.md`. Measured back-end comparison: `docs/COMPARISON.md`.

## Insight 9 stereo-first phase 1 (`insight_mapping.i9`)
Real-topic MCAP import, stereo/CameraInfo/calibration verification, stereo VO, dense map and quality report straight from a bag:
`python -m insight_mapping.i9 {scan,check,run,scale-check}`. See `docs/I9_STEREO_PHASE1.md` (needs `pip install mcap mcap-ros2-support`).

## P1.3 — real Insight 9 data (`insight_mapping.p13`)
First reconstruction from a real capture dataset (capture-side manifest 0.3-draft, sqlite3, `/camera/camera/*`): see `docs/P13_REAL_DATA_REPORT.md`.
```
.venv/bin/python -c "from insight_mapping.p13.adapt import make_session_view as m; m('<capture dataset>', 'work/p13/sessions')"   # verifies SHA256SUMS, raw data untouched
# extract with config/topic_map_insight9_fw215.yaml, then:
.venv/bin/python -m insight_mapping.p13.route vio_jumpfix        # VIO + RGB-D fusion -> map.pcd/ply, mesh.ply, trajectory.tum, route_report.json
.venv/bin/python scripts/p13_rtabmap_run.py <name> <vio|own> <rgbd|rgbd_left|stereo> <out_dir> [rgb_scale=0.4]   # RTAB-Map routes
.venv/bin/python -m insight_mapping.p13.route rtab:<name>:opt    # fuse an RTAB-Map trajectory + metrics
```
Sensor mode `rgbd_left` = left IR + native depth (pixel-aligned); `rgb_scale` down-scales the 1088x1920 RGB fed to RTAB-Map. No absolute accuracy is claimed (no scale reference in the dataset).

## P1.4 — reconstruction quality optimisation (`insight_mapping.p14`)
One-click reconstruction of any capture session (SQLite3 or MCAP, read-only): see `docs/P14_QUALITY_REPORT.md`.
```
.venv/bin/python -m insight_mapping.p14.mapit <capture session dir> --out <out_dir> [--voxel 0.01] [--route fused|vio|p13] [--baseline]
# -> map.pcd map.ply mesh.ply map.glb trajectory.tum trajectory.csv mapping_report.json viewer.html figures/
```
| Module | Role |
|---|---|
| `p14/bagraw.py`, `p14/ingest.py` | raw SQLite3/MCAP reader, SHA256, empty/decode-failure accounting, calibration/sync checks, extraction |
| `p14/traj.py` | VIO rotation + IR/depth visual translation + verified loop closures, robust (VIO glitch detection), loop CV |
| `p14/depthq.py`, `p14/tsdf.py`, `p14/geomq.py` | depth noise analysis / filters, weighted CUDA TSDF (adaptive truncation), non-saturating map metrics |
| `p14/routes.py`, `p14/compare_maps.py`, `p14/evalq.py`, `p14/scale_report.py` | route and map comparisons (GT-free metrics) |
| `p14/baseline.py` | frozen P1.3 algorithm on any session; `p14/viewer.py` offline WebGL viewer |

## P1.5 — compute-side productisation (`insight_mapping.p15`)
```
scripts/p15_console.sh [--port 8765] [--sessions-root ~/motion_datasets/mapping/sessions] [--data-dir work/console]   # Web 3-D reconstruction console (127.0.0.1)
.venv/bin/python -m insight_mapping.p15.pipeline <session> --out <run_dir> --work <cache_dir> --params p.json         # same pipeline without the server
.venv/bin/python -m insight_mapping.p15.meshq {analyze,cleanup,decimate,postprocess} ...                              # mesh diagnostics / clean-up / LODs
.venv/bin/python -m insight_mapping.p15.absacc {template,check-reference,scale,depth,report,selfcheck} ...            # absolute scale / depth evaluation
```
| Topic | Module | Doc |
|---|---|---|
| Console (Flask backend, jobs, resource monitor, unified log, REST/SSE, static WebGL2 UI in `p15/web/`) | `p15/server.py jobs.py monitor.py logbus.py assets.py exports.py pipeline.py params.py web/` | `docs/P15_CONSOLE.md` |
| Mesh quality (holes, floaters, breakage, texture check, clean-up, decimation; originals never modified) | `p15/meshq*.py` | `docs/P15_MESH_QUALITY.md` |
| Block-wise TSDF with GPU budget (same voxel size, bounded VRAM) | `p15/blocktsdf.py budget.py bt_*.py` | `docs/P15_LARGE_SCENE.md` |
| Absolute scale / depth accuracy tooling (evidence grades; self-consistency is never reported as accuracy) | `p15/absacc.py abs_*.py`, `config/p15_reference_template.yaml` | `docs/P15_ABSOLUTE_ACCURACY.md`, `docs/P15_NEXT_CAPTURE_REQUIREMENTS.md` |

Absolute accuracy of the existing sessions is **not evaluated** (no independent reference was recorded); see the next-capture requirements.

## P1.6 — product experience and absolute-accuracy preparation
- Console: three modes (快速 / 标准 / 精细), model shown as soon as the core phase is done, post-processing as an independent job, honest `fusion_path` (requested vs actual voxel, path, measured GPU peak; the voxel is never silently coarsened), exact picking on the original geometry (`/pick/refine`, `/pick/ray`) — see `docs/P15_CONSOLE.md`.
- Visual-quality tooling (`insight_mapping/p16/`: surface noise, edge completeness, texture sharpness, small-scale UV patches; outputs are additional files with a sha256 manifest) — see `docs/P16_VISUAL_QUALITY.md`.
- Absolute accuracy: `absacc retro-sheet / retro-import / evaluate-run / marker-sheet`; capture plans split into `docs/P16_CAPTURE_SIMPLE.md` (tape + laser) and `docs/P16_CAPTURE_FULL.md` (full metrology), index in `docs/P15_NEXT_CAPTURE_REQUIREMENTS.md`. Absolute accuracy of the existing sessions remains **NOT EVALUATED** until real references exist.
