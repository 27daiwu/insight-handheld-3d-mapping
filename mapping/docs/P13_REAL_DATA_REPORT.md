# P1.3 — First 3D reconstruction from real Insight 9 data

Dataset: `/home/unitree/motion_datasets/mapping/20261130_090923_test` (capture quality WARN, SHA256 OK — re-verified before and after the runs; raw data was only read, never written). Insight 9 fw 2.1.5, 21.3 s, 634 RGB / 632+633 IR / 276 depth / 8399 IMU / 2105 VIO@100 Hz messages.
Branch `feat/mapping`, only `mapping/` was changed. Host: RTX 4090 (TSDF on CUDA), 32 cores.
Everything below is **relative consistency** between independent sensors/routes. **No external scale reference exists, so no absolute accuracy is claimed.**

Machine-readable twin: `work/p13/final/mapping_report.json` (not committed, see "Where things are").

## 1. What the real data looks like (input checks) — `frames_check.py`, `scale_evidence.py`
| Item | Finding (measured on this clip) |
|---|---|
| Calibration | CameraInfo `plumb_bob`, D=0 (rectified). IR 544x640 f=307.385; RGB **1088x1920** f≈768.9 (RGB is more zoomed horizontally, wider vertically than IR). Baseline 0.10012 m: P[0,3]/fx and TF agree. |
| Depth frame | `camera_camera_depth`, TF identity to `camera_camera_left`; **no depth CameraInfo** → left IR intrinsics are inferred (flagged in `extract_summary.json`). Depth stamps are bit-identical to left IR stamps. |
| Depth unit / validity | mono16, **millimetres**: depth / own SGBM (same CameraInfo baseline) median ratio **1.023** (11 frames, 5 % IQR spread) → consistent with mm *and* with the CameraInfo geometry (this does not prove the calibration itself). 65535 is a saturation sentinel → treated as invalid. ~99.9 % of pixels are valid (dense/filled depth), noise grows with range (σz ∝ z²: baseline 0.1 m) → fusion uses 0.3–3 m. |
| Depth rate | 276 frames = 13.0 Hz, irregular (2/3/4 IR-frame gaps, 13 % loss vs 15 Hz). Handled by iterating over depth frames and attaching the nearest RGB (≤ 20 ms) for colour. |
| RGB↔Depth registration | NOT pixel-aligned (size, K, 50.1 mm baseline). Depth is integrated in its own frame and coloured by projecting through the TF extrinsic + z-buffer. Edge-NCC of RGB gradients warped by depth vs IR: TF **0.56**, without translation 0.40, identity 0.41, ±10 mm tx 0.52/0.54 → TF extrinsic is right to ≲ 1 cm; residual image shift ≈ 3 RGB px (≈ 1.2 IR px). |
| Time stamps | `header.stamp` = camera boot clock; bag time = host receive time (not used). VIO↔camera time offset: rotation residual has its minimum at 0 ms (0.11° vs 0.27° at ±10 ms); a depth-consistency self-calibration found 1.6 ms (negligible, gain 0.5 %). `vio_image` (30 Hz) stamps rarely coincide with RGB/depth stamps (only 22 of 634 within 5 ms) → `vio_100hz` interpolation is used (never extrapolated). |
| VIO frames | `world`, **z up**: IMU specific force in the VIO world averages (−0.01, −0.15, 9.81) m/s² → |g| = 9.81 (accel in m/s²), world is gravity-aligned within 0.9°. Body↔camera rotation from vision hand-eye: 0.65° from identity; from gyro: 0.85° from the vision result; rate ratio VIO/gyro 0.996 → the VIO body frame equals the optical camera/IMU frame (TF identity), pose = `T_world_body` (the 4-hypothesis test in `slam/frames.py` confirms the expected direction; "pose inverted" is 13° / 7 cm worse). |
| **VIO defects** | **Two position jumps**: 12.5 cm in one 10 ms step at t = 16.66 s and 5.9 cm at t = 18.35 s (speeds 12.5 / 5.9 m/s; vision sees ~2 cm motion). Orientation is continuous. Fix = subtract the excess step from later samples (`remove_vio_jumps`); this lowers max trajectory step 11.7 → 2.7 cm and slightly improves depth reprojection consistency (0.628 → 0.630). |
| Scale | **Unresolved.** Visual/VIO translation slope (depth-PnP, VIO as regressor): 0.65 (3-frame gaps) … 0.81 [0.70, 0.96] (15-frame gaps) → VIO translation looks 0–35 % larger than the depth-based one. The IMU velocity integral is inconclusive (windows 0.0–0.5, noise). The depth-consistency scan over VIO scale s∈[0.5,1.25] is flat with a weak optimum at 1.0–1.1; whole-route metrics at s = 0.8/0.9/1.0/1.1 are identical within noise. Reason: the clip is a hand-held *pan from one spot* (path 2.6 m but VIO x/y extent < 0.6 m, angular rate median 26°/s, peaks > 300°/s) — translation is almost unobservable against 3 m depth. A slow walk-through is needed to pin scale. VIO scale was left at 1.0. |

## 2. Pipeline (all new code in `insight_mapping/p13/`, small edits elsewhere listed in §6)
1. `adapt.py` — capture-side manifest (0.3-draft) → mapping Session view (schema 1.0.0-draft) with a symlink to the raw bag (SHA256 verified first). `config/topic_map_insight9_fw215.yaml` maps the real topics, VIO child frame `camera_camera_imu`.
2. Existing `extract` (now handles `PoseStamped` VIO, depth sentinel, inferred depth_info) → PNG/CSV.
3. `frames_check.py` / `scale_evidence.py` / `handeye_opt.py` — checks of §1.
4. Trajectory routes: VIO raw / jump-fixed (`fuse.py`), depth-ICP refinement (`refine.py`), RTAB-Map external VIO and own RGB-D odometry (existing back-end; new sensor mode `rgbd_left` = left IR + native depth, RGB down-scaled ×0.4 to match depth).
5. `fuse.py` — depth-driven fusion: clean depth (0.3–3 m, flying-pixel filter), CUDA TSDF → `mesh.ply`, coloured voxel point cloud (2 cm) → `map.ply/pcd`, colours via calibration + z-buffer.
6. `metrics.py`, `route.py`, `finalize.py`, `viz.py` — metrics, per-route process (clean RSS), figures (software renderer: Open3D off-screen is black on this host), interactive Plotly HTML.

## 3. Route comparison (same data, same fusion, same metrics; wall times on this machine)
| Route | Traj. stage [s] | Fusion [s] | RSS fusion / RTAB-Map [MiB] | Points | Path [m] | Max step [cm] | Jumps >3 m/s | Accel p99 [m/s²] | Split-half median / p90 [cm] | Within 2 cm | Depth-reproj inliers | Loops |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| VIO raw | 0.06 | 37 | 1570 / – | 1.25 M | 2.71 | 11.7 | 1 | 26 | 1.39 / 4.03 | 0.706 | 0.628 | – |
| **VIO jump-fixed (primary)** | 0.05 | 37 | 1530 / – | 1.24 M | 2.56 | 2.7 | 0 | 20 | 1.38 / 4.02 | 0.707 | 0.630 | – |
| VIO jump-fixed + depth ICP | 14 | 39 | 1550 / – | 1.22 M | **7.33** | 6.8 | 0 | 42 | 1.38 / 3.64 | 0.723 | 0.626 | – |
| RTAB-Map ext. VIO (RGB+D) | 276 | 38 | 1535 / 962 | 1.29 M | 2.80 | 11.7 | 1 | 26 | 1.36 / 3.94 | 0.717 | 0.623 | 98 |
| RTAB-Map ext. VIO (IR+D) | 268 | 37 | 1540 / 994 | 1.23 M | 2.71 | 10.8 | 1 | 26 | 1.37 / 4.07 | 0.709 | 0.631 | 120 |
| RTAB-Map own odom (RGB+D) | 193 | 34 | 1426 / 952 | 1.02 M | 4.12 | 14.6 | 4 | 118 | 1.35 / 3.30 | 0.765 | 0.611 | 129 |
| RTAB-Map own odom (IR+D) | 179 | 34 | 1442 / 1019 | 1.06 M | 2.94 | 6.7 | 0 | 35 | 1.27 / 3.14 | 0.787 | **0.660** | 162 |
| RTAB-Map own odom F2F (IR+D) | 147 | 33 | 1380 / 1034 | 1.06 M | 2.90 | 12.0 | 1 | 22 | **1.24** / 3.11 | **0.788** | 0.659 | 162 |

* *Split-half* = cloud-to-cloud distance between the sub-maps of even and odd depth frames (overlap ≤ 15 cm) — a ghosting/pose-jitter proxy; sensor noise is common to all rows. *Depth-reproj inliers* = fraction of depth pixels reprojected into another depth frame (≥ 12 cm or ≥ 8° apart, pairs fixed from the raw VIO) that agree within max(3 cm, 3 %). Both are **self-consistency** numbers, not accuracy. Routes that track *on the depth* (own odometry, ICP) are favoured by construction.
* Plane-thickness (RANSAC planes, FWHM of the signed-distance histogram) saturates at the ±10 cm band for **every** route (0.18–0.20 m): at 3 m range depth noise alone (single frame: 3 cm; 3 frames: 9 cm; 30 frames: 18 cm FWHM) swamps the route differences. Reported in the JSON but not used for ranking.
* GPU: TSDF + fusion peaks ~4 GB on the 4090 (nvidia-smi total 12 GB, of which ~7.8 GB belong to other processes). RTAB-Map runs on CPU (≈ 1 GB RSS) in lock-step replay, so its time is replay-dominated.
* Own odometry on **RGB+D** drifts (z goes to −0.4 m while VIO/IR routes stay at 0.2–0.4 m, 4 speed jumps): the depth had to be forward-warped into the 1088x1920 RGB camera. The **IR+D** variant (natively aligned) tracks without jumps and is the best on both consistency metrics; its keyframe correction to the pre-optimisation odometry is up to 17 cm.
* Depth ICP on top of VIO did **not** help (path length 2.6 → 7.3 m = jitter; consistency unchanged) — the depth is not geometrically precise enough for frame-to-model ICP at this noise level; kept as a documented negative result.
* Trajectory continuity: VIO has no gaps (max 33 ms) but the two jumps; RTAB-Map with external VIO keeps those jumps (the graph optimiser does not repair them); the jump-fixed VIO is the smoothest option. Local roughness (5-point deviation) p99 ≤ 1.5 cm for VIO.

### Reading the result
* Differences between routes are **small** (split-half median 1.24–1.39 cm). The map is dominated by depth noise and the rotation-only motion, not by the trajectory source.
* Honest ranking: *geometric self-consistency*: own odometry on IR+D > VIO routes; *continuity / gravity alignment / reliability*: jump-fixed VIO is best and is the **primary** baseline (as requested: VIO + RGB-D fusion first). RTAB-Map with external VIO adds 98–120 loop closures in a 21 s pan from one spot (many are "local/global" revisits of the same view) and did not improve the map.
* Absolute pose frame of own-odometry routes is anchored to the VIO world by the first frame.

## 4. Visual results (`docs/p13_figures/`, full set in `work/p13/final/figures/`)
![primary top/side](p13_figures/vio_jumpfix_top_side.jpg)
![primary views](p13_figures/vio_jumpfix_views.jpg)
![own odometry IR+D](p13_figures/rtab_odom_left_opt_top_side.jpg)
![trajectories](p13_figures/trajectories_compare.jpg)
![route comparison](p13_figures/route_comparison.jpg)
![registration check](p13_figures/registration_check.jpg)

Interactive point cloud + trajectory: `work/p13/final/map_trajectory_vio_jumpfix.html` (Plotly, open in a browser).
The maps are recognisable (office, ceiling beams, desk, monitors) but fuzzy: ~1.2 M points at 2 cm voxels, far surfaces (2–3 m) are noisy, large dark holes are unobserved areas.

## 5. Problems found and fixed during the run
| Problem | Fix |
|---|---|
| `register_depth_to_rgb` filled holes with FLT_MAX (cv2.erode border) → garbage/overflowing depth sent to RTAB-Map | mask values ≥ 1e6 (`slam/vo.py`) |
| Frame validation falsely reported MISMATCH (hypotheses with tiny extrinsic indistinguishable; static pairs) | pick moving pairs, require the expected convention to be *clearly* worse (`slam/frames.py`) |
| Real VIO is `PoseStamped` without child frame; depth_info missing; depth 65535 sentinel | `bagio.pose_to_row`, config child frame, inferred depth_info, sentinel → 0 |
| VIO position jumps (2) | detection + removal (`p13/fuse.py`) |
| Depth 13 Hz irregular vs RGB 30 Hz; RGB not aligned, 1088x1920 | depth-driven fusion, RGB scaled ×0.5 for colour, ×0.4 for RTAB-Map; `rgbd_left` sensor mode |
| Depth range noise | far limit 3 m (5 m gave visibly fuzzier maps) |

## 6. Limitations / next steps
* One 21 s clip, one scene, no motion capture/tape-measure/ArUco reference → **no absolute accuracy, scale unverified** (VIO vs depth-based translation disagree by up to ~20–35 %, not resolvable on this clip). Next recording: slow walk with a known-size marker (`i9 scale-check`) or a measured baseline length, and ≥ 2 m of translation.
* The VIO jump removal assumes the pre-jump pose is right; the opposite choice is as plausible without ground truth (only the continuous version is consistent with vision locally).
* Plane-thickness metric saturates; a fixture with a flat wall at 1–1.5 m would give a better ghosting figure.
* Not done: combining VIO rotation with depth-odometry translation, IMU fusion, texture/GLB for the real map (existing `recon/texture.py` untouched), nvblox.
* The requested sub-agent models (DeepSeek V4.1 Flash / Kimi K3.1 Pro) are not available in this harness (only a Claude provider is registered); the work was done directly without sub-agents.
* Changes outside `p13/`: `bagio.py` (PoseStamped, depth sentinel), `extract.py` (VIO child frame, depth_info inference), `slam/frames.py`, `slam/vo.py` (bug fixes above), `rtabmap/backend.py` (`rgbd_left`, `rgb_scale`, RGB-frame output transform). Existing tests are re-run (see commit message).

## 7. Reproduce
```
source mapping/scripts/env.sh; cd mapping; export PYTHONPATH=$PWD:$PYTHONPATH
.venv/bin/python -c "from insight_mapping.p13.adapt import make_session_view as m; m('<raw>', 'work/p13/sessions')"
# extract (insight_mapping.extract.extract with config/topic_map_insight9_fw215.yaml) -> work/p13/base
.venv/bin/python scripts/p13_rtabmap_run.py odom_left own rgbd_left work/p13/rtab/odom_left   # needs ROS_DOMAIN_ID/ROS_LOCALHOST_ONLY of your choice
.venv/bin/python -m insight_mapping.p13.route vio_jumpfix       # or rtab:odom_left:opt, vio_jumpfix_icp, ...
```

## Where things are (not committed: `work/` is git-ignored, ~1.2 GB)
`mapping/work/p13/final/`: `map.pcd`, `map.ply`, `mesh.ply`, `trajectory.tum` (+`.csv`), `mapping_report.json`, `rtabmap_vio_external_vio.db`, `rtabmap_own_rgbd_odometry.db`, `figures/`, `map_trajectory_vio_jumpfix.html`, `route_table.json`.
Per route: `work/p13/runs/<route>/` (map, mesh, trajectory, `route_report.json`), RTAB-Map runs in `work/p13/rtab/<run>/` (db, launch log, report).
