#!/usr/bin/env python
"""P1.3: run one RTAB-Map route on an extracted real session.  usage: p13_rtabmap_run.py <name> <odom:vio|own> <sensor> <out_dir> [key=val ...]"""
import json, sys, time, resource
from pathlib import Path
from insight_mapping import backends

name, odom, sensor, out = sys.argv[1:5]
ov = {"sensor": sensor}
for kv in sys.argv[5:]:
    k, v = kv.split("=", 1); ov[k] = v
sess = "work/p13/sessions/session_20261130_090923_test"
t = time.time()
rep = backends.run_backend("rtabmap_vio" if odom == "vio" else "rtabmap_odom", sess, "work/p13/base", out, sensor=sensor,
                           topic_map="config/topic_map_insight9_fw215.yaml",
                           rtabmap_overrides={k: v for k, v in ov.items() if k != "sensor"})
print(json.dumps({k: rep.get(k) for k in ("backend", "frames_fed", "feed", "db", "keyframes", "own_odometry", "wall_s", "peak_rss_children_mib", "max_keyframe_correction_m")}, indent=1, default=float))
