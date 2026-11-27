# 3. Capture tool test report — 2026-11-26

## Automated: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest capture/tests` → **51 passed, run twice (135 s each) — updated 2026-11-26 19:00**
The original **26 tests are unchanged and pass**; 25 added (16 earlier today + 9 this round: camera API ×3, profile governance ×4, stats ×2). (Tests run on synthetic data / the simulator on an isolated random ROS domain; they are **software tests, not camera acceptance**.)
| file | tests | covers |
|---|---|---|
| test_discovery.py | 8 → 12 | any prefix, foreign device rejected, depth on/off, raw/compressed, extras, **vendor-doc layout (docs ≠ device, labelled)**, **real fw2.1.5 topic list** (prefers `*_rect_raw`, /tf optional) |
| test_stats.py | 7 | drops, non-monotonic, duplicates, clock offset, rate vs reference |
| test_inspect_offline.py | 6 | manifest finalise, crash detection, count mismatch, missing required topic |
| test_diagnostics.py (new) | 13 | gap/loss vs median **and vs reference rate**, uniformly slow stream, single-topic vs systemic holes, periodic hole (34.5 s pattern), **host-clock-step ⇒ "recv-only, data not lost"**, real loss still FAIL, un-stamped /tf, tiny gaps not chained into fake holes (regression from a real-data bug), L/R & RGB sync skew, bag-level inspect |
| test_integration.py | 5 | no-camera refusal, record→stop→inspect→replay (message count checked), depth only when publishing, SIGKILL→inspect→repair→replay, low-disk refusal |

New tool features: `diagnostics.py` (continuity, interval p50/p99/max, jitter, loss vs median and vs reference, systemic multi-topic holes with periodicity, recv-only vs stamp-gap classification, pair skew), `inspect` writes `diagnostics.json`, `preflight --clock-seconds` host-clock check, discovery rank (`*rect*` first) + sibling-prefix/any_prefix roles, `sim --stamp-clock monotonic`.
Test-hardening found while working: DDS discovery on a fresh domain lags on this WSL2 host (preflight re-poll 4×3 s; tests start the daemon first). One test failed 3× before that fix (order-dependent), 0× after.

> Superseded for acceptance by `P1_acceptance_report.md` (two real 5-min runs, clock artefacts vs sensor loss separated).

## Real-device results (WSL2, Insight 9 fw 2.1.5, domain 9; NOT simulator)
| item | result |
|---|---|
| Preflight (36 s probe) | camera found, core topics PASS, depth publishing, **WARN host wall clock stepped 2×**, WARN TF `world` frame unattached, WARN depth rate |
| Real recording | 340.6 s, 12 topics, 12 GB, 6 bag files, finalised `complete/duration_reached`, manifest firmware 2.1.5, depth enabled=true |
| Rates (header stamps) | RGB 30.019, stereo 30.000/30.000 (skew 0 ms), IMU 400.0, VIO 100.0, depth 15.0 Hz; CameraInfo 30 Hz |
| Loss (header stamps) | RGB/stereo/info **0**; IMU 0.12 %; VIO 0.29 %; **Depth 12.65 %** |
| Systemic receive-time holes | 9, **all recv-only; 0 data-loss events** (cause: host clock steps, report 2) |
| Replay (isolated domain 112, 4×, offset 10 s, imu+stereo+depth+vio) | exit 0; stamp rates reproduced exactly |
| Timestamps | monotonic, no duplicates/zeros; **camera stamps boot-relative (~1339 s), camera wall clock ~457 days off, time-sync disabled** |

## Acceptance matrix P1-C (honest)
| criterion | status |
|---|---|
| camera connected | **YES** (WSL2; native Ubuntu not tried) |
| core topics publish | **YES** (rgb is JPEG only; `/tf` absent, `/tf_static` present) |
| frequency matches config | **YES** (all header-stamp rates = nominal) |
| ≥ 5 min recording | **YES** (340 s real) |
| rosbag2 replays | **YES** (partial-topic replay verified; counts/rates match) |
| manifest complete | **YES** for recorded fields; firmware is user-supplied (no ROS API) |
| no obvious timestamp anomaly | **PARTIAL**: header stamps clean; receive-time anomalies explained (host clock) but unfixed |
| no unexplained data loss | **NO**: Depth 12.65 %, IMU 0.12 %, VIO 0.29 % unexplained |
| native Ubuntu run | **NOT DONE** |
Simulator results are not used in this matrix.

---
## Update 2026-11-27 (DATA_CONTRACT v0.3) — **84 passed, run twice (137 s / 138 s)**
The original 26 tests are unchanged and pass; 58 added in total (51 at the previous update + 33 now).
| new this round | tests | what it locks |
|---|---|---|
| `test_contract_consistency.py` | 31 | contract tables == YAML `spec:` (generated blocks up to date); promotion rule (document claims never V/O); official columns == archived guides v1.2.0/v1.2.1 byte-for-byte topic/type/res/enc/rate/unit and the guides' own disagreements; measured columns re-derived from the raw recordings A/B (rate within 0.0015 Hz, loss within 0.0015 %, frame_id, nominal); topic list (18 topics, no `/insight/*`, no `/static_tf`, no `/tf`); resolutions vs message facts, JPEG SOF decode and camera API (guides print H x W); Depth / VIO / static-TF differences present and not softened; verified roles need V topic/type/rate; discovery resolves every measured topic from the real topic list; v1.2.0 names are a *documented limitation*; README/YAML do not carry the old gap-based VIO number; raw evidence + SHA-256 of archived guides preserved |
| `test_stats.py` +1 | | delivered rate catches omitted frames that the median-period rate hides (depth case); `rate_text` |
| `test_diagnostics.py` +1 | | jittery stamps with correct count are labelled jitter, not loss |
Tool fixes found while unifying definitions (all tested): `judge()` low-rate check now uses the delivered mean rate (previously Depth at 13.1 Hz printed "14.999 Hz (ref 15.0)" and never triggered it); `inspect`/`preflight` print the delivered rate; a stream whose count is nominal but whose gap estimate is not is reported as jitter.
Test-environment fix: integration tests failed 2/2 full-suite runs once the camera's USB-NCM interface was gone (DDS discovery over the Wi-Fi mirror lagged). They now run with `ROS_LOCALHOST_ONLY=1`, which is also safer (no test traffic on the lab LAN), and stop their per-domain `ros2 daemon` at teardown (two stale daemons from earlier runs were found and stopped). Passing alone 3/3 beforehand showed this was an environment/ordering effect, not a code defect; I did not claim a root cause for the earlier discovery lag.
No test talks to a camera (`INSIGHT_CAMERA_API=off`); no camera was connected during this task.

---
## Update 2026-11-27 (monitor + delivery) — **121 passed, run twice (212 s / 213 s)**
Previous 84 unchanged. New: `test_monitor.py` (live statistics incl. monotonic-clock immunity and bounded memory, latest-frame slot, preview rendering with no depth-unit assumption, read-only recorder view, HTTP server security: token/Origin/Host checks, pause independence, open-folder restricted to the current session, light mode, isolation by construction), `test_dataset.py` (SHA256SUMS incl. `sha256sum -c`, tamper/missing detection, raw bag hash unchanged, contract snapshot byte-identical, missing topic / K=0 / baseline mismatch / corrupt bag / incomplete session, late snapshot declared), `test_integration_monitor.py` (real processes: monitor rates vs simulator, 4 previews, `kill -9` of the monitor mid-recording, automatic delivery, `sha256sum -c`; `stop` triggers delivery), +2 contract tests (sqlite3-not-MCAP stated, deliverables documented).
Defect found by the new tests: `CameraInfo.k` is a numpy array, so my `is False` checks never fired and a bad calibration would have passed silently (also numpy floats were written to JSON as strings) — fixed with native `bool`/`float`, covered by `test_bad_calibration_fails`.
SIMULATED integration data only; see `M1_M2_acceptance_report.md` for overhead and isolation measurements.
