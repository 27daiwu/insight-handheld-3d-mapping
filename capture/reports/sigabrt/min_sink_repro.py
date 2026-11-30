#!/usr/bin/env python3
"""Minimal sink-side reproduction (no DDS, no camera): rosbag2_py.SequentialWriter + sqlite3 + ONE empty payload.
Expected: 'terminate called after throwing ... SqliteException ... SQLite error (1299): constraint failed', rc -6,
and a partial db3 whose rows are only those before the bad one. Run: python3 min_sink_repro.py [OUT_DIR]"""
import os, subprocess, sys, shutil, sqlite3, glob
out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/sigabrt_lab/min_sink"
if "--child" in sys.argv:
    import rosbag2_py
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="sqlite3", max_cache_size=1000000), rosbag2_py.ConverterOptions("", ""))
    w.create_topic(rosbag2_py.TopicMetadata(name="/x", type="std_msgs/msg/String", serialization_format="cdr"))
    for i in range(1, 29): w.write("/x", b"\x00\x01\x00\x00\x02\x00\x00\x00a\x00", i)    # 28 good rows
    w.write("/x", b"", 29)                                                                 # the 29th: empty -> buffer==NULL
    del w; sys.exit(0)
if os.environ.get("ROS_DOMAIN_ID") == "9": sys.exit("refusing domain 9")
shutil.rmtree(out, ignore_errors=True)
p = subprocess.run([sys.executable, __file__, out + "/b", "--child"], capture_output=True, text=True)
print("rc =", p.returncode); print(p.stderr.strip().splitlines()[-2:] if p.stderr else "")
for f in glob.glob(out + "/b/*.db3"):
    print(os.path.basename(f), "rows:", sqlite3.connect(f"file:{f}?mode=ro", uri=True).execute("select count(*) from messages").fetchone()[0])
