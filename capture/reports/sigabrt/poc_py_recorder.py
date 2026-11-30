#!/usr/bin/env python3
"""PoC (sandbox): python recorder on rosbag2_py.SequentialWriter + rclpy raw subscriptions.
Shows (1) a pure-python wrapper that FILTERS zero-length samples survives the same fault, (2) writing them unfiltered still aborts.
  poc_py_recorder.py OUT_DIR SECONDS [--no-filter] [--rosbag2-recorder]
--rosbag2-recorder: use rosbag2_py.Recorder (the real C++ recorder) inside a python try/except -> can the exception be caught?"""
import sys, time, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
import rosbag2_py
out, secs = sys.argv[1], float(sys.argv[2]); nofilter = '--no-filter' in sys.argv
TOPICS = sys.argv[sys.argv.index('--topics') + 1].split() if '--topics' in sys.argv else []
if '--rosbag2-recorder' in sys.argv:
    so = rosbag2_py.StorageOptions(uri=out, storage_id='sqlite3', max_bagfile_size=2147483648, max_cache_size=268435456)
    ro = rosbag2_py.RecordOptions(); ro.topics = TOPICS; ro.include_unpublished_topics = True; ro.rmw_serialization_format = 'cdr'; ro.all = False
    import threading
    threading.Timer(secs, rosbag2_py.Recorder.cancel).start()
    try:
        rosbag2_py.Recorder().record(so, ro)
        print('record() returned normally')
    except BaseException as e:
        print('python caught:', repr(e))
    sys.exit(0)
rclpy.init(); n = rclpy.create_node('poc_rec')
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=out, storage_id='sqlite3', max_cache_size=268435456), rosbag2_py.ConverterOptions('', ''))
time.sleep(1.5)
types = dict((k, v[0]) for k, v in n.get_topic_names_and_types())
skipped = {}; wrote = 0; subs = []
def mk(t):
    def cb(data):
        global wrote
        if len(data) == 0 and not nofilter:
            skipped[t] = skipped.get(t, 0) + 1; return
        w.write(t, data, time.time_ns()); wrote += 1
    return cb
for t in TOPICS:
    if t not in types: continue
    w.create_topic(rosbag2_py.TopicMetadata(name=t, type=types[t], serialization_format='cdr'))
    q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT if t.endswith('/imu') else ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL if t in ('/tf_static', '/camera/camera/vio_status') else DurabilityPolicy.VOLATILE)
    from rosidl_runtime_py.utilities import get_message
    subs.append(n.create_subscription(get_message(types[t]), t, mk(t), q, raw=True))
end = time.time() + secs
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
print(f'wrote={wrote} skipped_zero_len={skipped}')
del w
