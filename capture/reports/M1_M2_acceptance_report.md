# M1 / M2 acceptance report — capture workbench (2026-11-27)

**All measurements below are SIMULATOR runs** (`sim/sim_fw215.py`: fw 2.1.5 measured topic names, sizes, rates, QoS; full-size images, ~38 MB/s on disk) on an isolated, localhost-only ROS domain. **The real camera was not connected today** (no 169.254.10.x interface, camera API unreachable, no VID_3652 device in Windows). So: the software is verified, **nothing here is camera acceptance**, and the real-camera 5-minute run is still to do (command at the end). Platform: WSL2, 22 cores.

## What was built
| piece | where |
|---|---|
| Monitor (separate process, ROS 2 read-only raw subscriptions, stdlib HTTP server, offline dashboard) | `insight_capture/monitor/`, `insight-capture monitor` |
| Delivery (contract snapshot, `quality_report.json`, `SHA256SUMS`, verify, open folder) | `insight_capture/dataset.py`, `insight-capture deliver / open` |
| Recorder hooks (additive, failure-tolerant): contract snapshot at start; detached delivery process after a *complete* recording | `recorder.py` (+25 lines) |
| fw 2.1.5-layout simulator, harnesses | `sim/sim_fw215.py`, `tools/acceptance_ab.py`, `tools/kill_experiment.py` |
| Contract | `DATA_CONTRACT.md` §2 (deliverables), manifest `schema_version 0.3-draft` |

**Premise correction — MCAP:** the recorder writes **rosbag2 sqlite3 (`.db3`)**; there is no MCAP plugin in this ROS install and there never was one in the project. I did not introduce a new storage format ("do not rewrite the stable recorder"). "Original MCAP" therefore means the original rosbag2 files; they are never modified (tested by hash). If MCAP is a requirement, that is a separate decision (needs `ros-humble-rosbag2-storage-mcap`, installing it needs your approval).

## M1 — live monitor
| requirement | result | evidence |
|---|---|---|
| 1 Recorder not rewritten | **PASS** | recorder package does not import the monitor (test); recorder.py changed only by the two hooks |
| 2 Separate read-only ROS 2 process | **PASS** | raw subscriptions only; never publishes/calls services (`/api/health: readonly_ros`); per-publisher QoS matched (latched `/tf_static` needs TRANSIENT_LOCAL — found and fixed) |
| 3 Topics from `topics_v2.1.5.yaml`, no unverified aliases | **PASS** | existing `discover()`; nominal rates from the contract `spec`, `None` where unknown (no assumption) |
| 4 Four previews (left/right mono8, RGB JPEG, Depth gray/turbo) | **PASS (simulated frames)** | `reports/m_acceptance/dashboard_recording_sim.png`; mono8→JPEG, RGB passed through **without decoding**, Depth p1–p99 relative scale, states "unit unverified [?]", no pixel treated as invalid; unknown encodings give an error placeholder, never a guess |
| 5 Dashboard on 127.0.0.1:8080 | **PASS** | binds loopback only (refuses others without `--allow-remote`); POST needs per-process token + same-origin, `Host` header checked (DNS-rebinding) — all tested |
| 6 Per-stream rate / count / interval / jitter / last rx | **PASS** | delivered Hz (header stamps, DATA_CONTRACT §5.1) and recv Hz; count; recv-interval p50/max; header-stamp jitter; last receive time + age. Rates use the **monotonic** clock (immune to WSL2 wall-clock steps). Integration: monitor Hz within 5 % of simulator rates for imu/vio/stereo/rgb/info |
| 7 Recording duration, file size, write speed, free disk | **PASS** | from `session.json` + file sizes + `shutil.disk_usage`, read-only; write speed shows 37.8 MB/s vs 38.1 MB/s from the manifest |
| 8 Independent pause of preview | **PASS** | `POST /api/preview {enabled:false}`: frames stop, statistics and recording continue (tested) |
| Bounded queues, newest frame wins, preview down-sampled | **PASS** | `LatestSlot` (size 1, counts overwritten frames), ≤ 10 fps per stream (adjustable), ring buffer of 6000 samples per topic (memory bounded, tested); statistics see every message |
| Stats from existing code | **PASS** | `stats.analyze`, `discovery`, `bagdb`, `diagnostics` reused |
| Monitor errors cannot affect recording | **PASS** (process level) | see "isolation" below |

## M2 — dataset delivery
| requirement | result | evidence |
|---|---|---|
| 1 manifest.json automatic | **PASS** | already present; now also `contract_snapshot` + `schema_version 0.3-draft` |
| 2 quality_report.json automatic | **PASS** | written by a detached process after a complete recording (`delivery.json` status); 5-min run: delivered in 22 s |
| 3 SHA256SUMS | **PASS** | 17 files; verified with `deliver --verify` (10 s) **and** the independent `sha256sum -c` (17 OK, 30 s on 10.8 GiB); tampering and missing files detected (tested) |
| 4 Raw recording untouched | **PASS** | hash of `bag_0.db3` identical before/after delivery (test); delivery only reads |
| 5 Save DATA_CONTRACT.md + topics_v2.1.5.yaml used | **PASS** | `contract/` taken at record start, byte-identical to the sources (test), SHA-256 in the manifest; sessions without snapshot get one at delivery and say so |
| 6 Topic completeness, calibration, readability | **PASS** | sqlite read of every message, `ros2 bag info`, required roles with ≥ 1 message, manifest count == bag count, CameraInfo K / principal point / size == image (JPEG size from SOF header) / frame_id, stereo baseline `P[0,3]` vs `/tf_static` within 1 mm. Failure cases tested: missing topic, K=0, baseline mismatch, corrupt bag, incomplete session |
| 7 Open dataset folder | **PASS (command built; GUI not clicked)** | `insight-capture open --print-only` → `explorer.exe \\wsl.localhost\...`; dashboard button uses the current session only (client path ignored, tested) |
| Nothing interpreted that is [?] | **PASS** | report lists `unverified_semantics` (depth unit, VIO pose, IMU axes, …) instead of using them |

## Acceptance criteria
1. **Four previews live — PASS (simulated)**; real frames not yet seen (screenshot above is the simulator's noise/gradient images).
2. **Rates correct — PASS (simulated)**: monitor vs known simulator rates within 5 % (integration test), 0.0–0.3 % in the harness table below.
3. **Recording quality with/without preview — PASS on A/B, with one caveat** (next section).
4. **Browser closed / Monitor killed → recorder continues — PASS**, with a measured side-effect (next section).
5. **≥ 5-minute continuous recording — PASS (simulated)**: 305 s, 6 files, 10.8 GiB, `complete/duration_reached`, 211 500 messages.
6. **Re-read + manifest + SHA256 — PASS**: `bagdb.scan` 0 errors, manifest counts == bag counts for all topics, `ros2 bag info` reads 304.95 s, SHA256SUMS 17/17.
7. **Tests — PASS**: **121 passed, run twice (212 s, 213 s)**; the previous 84 are unchanged. New: `test_monitor.py` 23, `test_dataset.py` 10, `test_integration_monitor.py` 2 (real processes, `kill -9` of the monitor mid-recording), +2 contract tests, +0 changes to older tests.

## Performance overhead (simulator, full-size streams ≈ 38 MB/s)
A/B, 4 recordings × 120 s (`base, monitor, base, monitor`; monitor = browser stand-in polling 4 previews at 5 Hz + stats at 1 Hz):
| | recorder only | recorder + monitor + browser |
|---|---|---|
| count loss imu / vio / images / depth | 0.031, 0.052 / 0 / 0 / 0 % | 0.042, 0.017 / 0 / 0 / 0 % |
| recorder CPU (process tree) | 21.1, 18.5 % of a core | 20.1, 19.4 % |
| bag write speed | 38.1 MB/s | 38.1 MB/s |
| quality_report status | pass, pass | pass, pass |
| **monitor** CPU / RSS | – | **≈ 40 % of one core / 107 MB** (browser polling: 2 950 requests per 120 s, 274 MB, p50 5 ms, p99 23–27 ms, 0 errors) |
Monitor alone without a browser: 31 % of a core / 93 MB; `--light` (no image/depth subscriptions): 19 % / 86 MB. **No measurable difference in recording quality between the A and B runs** (differences are within the run-to-run noise of the simulator: IMU 0.02–0.05 %). The monitor's CPU is mostly Python callbacks for ~600 messages/s plus stats; it runs at `nice 10`.

## Isolation: the full picture (not just "it survived")
`tools/kill_experiment.py`, one run each, 80 s recordings, extra reader started at +12 s, signalled at +35 s. IMU count loss % (gap events) per window:
| victim | before | reader running (23 s) | 0–25 s after signal | later |
|---|---|---|---|---|
| none | 0.001 (0) | 0.065 (2) | 0.03 (1) | 0.108 (1) |
| monitor, SIGTERM | 0 (0) | 0.272 (14) | **0.0 (0)** | 0 (0) |
| monitor, SIGKILL | 0.021 (1) | 0.467 (17) | **0.627 (20)** | 0 (0) |
| bare rclpy reader (no monitor code), SIGKILL | 0 (0) | 0.326 (8) | **0.64 (13)** | 0 (0) |
| monitor, SIGKILL, UDP-only DDS | 0 (0) | 0.13 (10) | 0.22 (14) | 0 (0) |
Images, depth, VIO were unaffected except VIO ≤ 0.13 % and single gaps ≤ 65 ms. **Reading:** the recorder never stopped, never lost a stream, finished `complete`; in the 5-minute run (monitor killed at 202 s and restarted at 222 s) all topics were recorded. But **an additional ROS reader on the IMU topic (BEST_EFFORT) is associated with a small IMU loss in the simulator (0.1–0.6 %, short 10–25 ms gaps), and after a hard kill of a reader it persists for ~25 s (stale-reader window); a clean SIGTERM leaves none.** A bare reader without any monitor code behaves the same, so this is DDS fan-out/matching behaviour of the simulator's publisher, not monitor logic. It does **not** appear in the 120 s A/B runs (0.017–0.052 %), so it seems tied to reader start/kill events; with n=1 per cell I cannot separate noise from effect, and I did not test the real camera (whose publisher is a separate machine, so the effect may differ). Mitigations implemented: monitor exits cleanly on SIGTERM/SIGHUP/SIGINT; `--light` avoids subscribing to the heavy image streams. **Not** mitigated: hard-killing the monitor.
5-minute long run (`long` scenario: browser closed 90–150 s, monitor SIGKILL at 202 s, restart at 222 s): overall IMU loss **0.325 %**, VIO 0.111 %, stereo 0.044 %, RGB 0.011 %, depth 0 %, quality `warn` (loss_imu, loss_vio). The 70 IMU gaps are concentrated at 180–240 s of bag time (58 of 70): a first burst around 195 s (~25 gaps of 4–25 ms) that starts several seconds **before** the monitor kill (harness 202 s ≈ bag 203 s; harness and bag clocks are aligned only to about ±2 s), then scattered gaps up to ~25 s after the kill and a short burst around the restart (harness 222 s). I can attribute neither the first burst nor the others to the kill with certainty; the largest gaps are 95 ms (IMU) and 124 ms (VIO). Because IMU loss in that run is higher than every A/B run, **"no visible degradation" is established for steady-state monitoring, not for monitor kill/restart events.**

## Remaining problems
1. **No real-camera run today.** Real preview of left/right/RGB/depth, real rates and the real 5-minute acceptance are still open (camera was not connected). Run when connected: `ROS_DOMAIN_ID=9 ./insight-capture monitor` in one terminal, `./insight-capture record --duration 305 --name real_ws` in another, then `./insight-capture deliver --verify`; or the full harness: `python3 tools/acceptance_ab.py --duration 305 --out ~/insight_data/acc_real long`.
2. **Reader-kill side effect on IMU (above)** — unexplained in detail; to settle it needs ≥ 5 repeats per cell and a run on the real camera link.
3. **Depth (known, unchanged):** real camera delivers ≈ 13.1 Hz vs 15 Hz nominal and the unit is unverified; the quality report annotates the Depth shortfall (DEV-DEPTH-RATE) and the dashboard shows the relative scale only. The simulator publishes exactly 15 Hz and says nothing about this.
4. **Storage is sqlite3, not MCAP** (premise correction above). sqlite3 is what the recorder, `bagdb`, `inspect`, `replay` and every earlier acceptance run use.
5. Delivery of a 11 GB session takes ~22 s for the report and ~10–30 s for hashing; it runs detached after the recorder exits, so a new recording started immediately may overlap with hashing (CPU/disk contention) — not measured.
6. Dashboard "Open dataset folder" was verified to build the correct `explorer.exe` command, not clicked in a GUI session. The dashboard was rendered in headless Edge only; no other browser tested.
7. `inspect --repair` rewrites `manifest.json`: after a repair run `deliver` again (documented in DATA_CONTRACT §2).
8. Camera clock is boot-relative and camera time-sync has no effect (earlier findings): the dashboard shows header-stamp-derived rates only, never host↔camera offsets.
