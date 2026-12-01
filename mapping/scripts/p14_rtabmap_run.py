#!/usr/bin/env python
"""P1.4: run one RTAB-Map route on an ingested session (work/p14/<name>).
usage: p14_rtabmap_run.py <raw_session_dir> <work_dir> <odom:vio|own> <sensor> <out_dir> [key=val ...]
Needs `source scripts/env.sh`; use a private ROS_DOMAIN_ID + ROS_LOCALHOST_ONLY=1 per concurrent run."""
import json, sys, time
from pathlib import Path
from insight_mapping import backends
from insight_mapping.p13.adapt import make_session_view

raw, work, odom, sensor, out = sys.argv[1:6]
ov = {}
for kv in sys.argv[6:]:
    k, v = kv.split("=", 1); ov[k] = v
view = make_session_view(raw, Path(work) / "session_view", check_sha=False)
t = time.time()
rep = backends.run_backend("rtabmap_vio" if odom == "vio" else "rtabmap_odom", str(view), work, out, sensor=sensor,
                           topic_map="config/topic_map_insight9_fw215.yaml", rtabmap_overrides=ov)
print(json.dumps({k: rep.get(k) for k in ("backend", "frames_fed", "feed", "db", "keyframes", "own_odometry", "wall_s",
                                          "peak_rss_children_mib", "max_keyframe_correction_m")}, indent=1, default=float))
