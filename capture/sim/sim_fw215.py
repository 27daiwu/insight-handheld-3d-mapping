#!/usr/bin/env python3
"""Simulated Insight 9 with the fw 2.1.5 MEASURED topic layout (names, types, sizes, rates, QoS, boot-relative stamps).
For load/integration tests of the monitor and the delivery. NOT a driver and NOT evidence about the camera.
One OS process per stream group (like separate threads on the camera) so the Python GIL does not cap the rates.

  ROS_DOMAIN_ID=N ROS_LOCALHOST_ONLY=1 python3 sim/sim_fw215.py [--no-depth] [--depth-hz 15] [--small]
"""
import argparse
import multiprocessing as mp
import signal
import time

import cv2
import numpy as np

P = "/camera/camera"


def stamp():
    from builtin_interfaces.msg import Time
    ns = time.monotonic_ns()                       # boot-relative like the camera
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def run_group(name, a):
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import TransformStamped
    rclpy.init()
    n = rclpy.create_node("sim_" + name)
    rel = lambda d: QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=d, reliability=ReliabilityPolicy.RELIABLE)
    be1 = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    k = 0.25 if a.small else 1.0
    sw, sh = int(544 * k) // 2 * 2, int(640 * k) // 2 * 2
    rng = np.random.default_rng(1)

    def ci(frame, w, h, fx, p3=0.0):
        m = CameraInfo(); m.header.frame_id = frame; m.width, m.height = w, h; m.distortion_model = "plumb_bob"; m.d = [0.0] * 5
        m.k = [fx, 0.0, w / 2, 0.0, fx, h / 2, 0.0, 0.0, 1.0]; m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        m.p = [fx, 0.0, w / 2, p3, 0.0, fx, h / 2, 0.0, 0.0, 0.0, 1.0, 0.0]; return m
    timers = []
    if name == "stereo":
        pubs = []
        for side, frame in (("infra1", "camera_camera_left"), ("infra2", "camera_camera_right")):
            msg = Image(); msg.header.frame_id = frame; msg.height, msg.width, msg.encoding, msg.step = sh, sw, "mono8", sw
            msg.data = rng.integers(0, 255, sw * sh, dtype=np.uint8).tobytes()
            info = ci(frame, sw, sh, 307.385 * k, -30.776 * k if side == "infra2" else 0.0)
            pubs.append((n.create_publisher(Image, f"{P}/{side}/image_rect_raw", rel(5)), msg, n.create_publisher(CameraInfo, f"{P}/{side}/camera_info", rel(5)), info))
        vi = n.create_publisher(PoseStamped, f"{P}/vio_image", rel(10)); vic = n.create_publisher(PoseWithCovarianceStamped, f"{P}/vio_image_cov", rel(10))
        pm, pc = PoseStamped(), PoseWithCovarianceStamped(); pm.header.frame_id = pc.header.frame_id = "world"; pm.pose.orientation.w = pc.pose.pose.orientation.w = 1.0

        def cb():
            t = stamp()
            for pub, msg, ipub, info in pubs:
                msg.header.stamp = info.header.stamp = t; pub.publish(msg); ipub.publish(info)
            pm.header.stamp = pc.header.stamp = t; vi.publish(pm); vic.publish(pc)
        timers.append(n.create_timer(1 / 30, cb))
    elif name == "rgb":
        w, h = int(1088 * k) // 2 * 2, int(1920 * k) // 2 * 2
        img = (rng.integers(0, 255, (h // 32, w // 32, 3), dtype=np.uint8)); img = cv2.resize(img, (w, h), interpolation=cv2.INTER_LINEAR)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85]); assert ok
        msg = CompressedImage(); msg.header.frame_id = "camera_camera_rgb"; msg.format = "jpeg"; msg.data = jpg.tobytes()
        pub = n.create_publisher(CompressedImage, f"{P}/color/image_rect_raw/compressed", rel(5)); ipub = n.create_publisher(CameraInfo, f"{P}/color/camera_info", rel(5))
        info = ci("camera_camera_rgb", w, h, 768.863 * k)

        def cb():
            msg.header.stamp = info.header.stamp = stamp(); pub.publish(msg); ipub.publish(info)
        timers.append(n.create_timer(1 / 30, cb))
    elif name == "depth":
        msg = Image(); msg.header.frame_id = "camera_camera_depth"; msg.height, msg.width, msg.encoding, msg.step = sh, sw, "mono16", sw * 2
        yy, xx = np.mgrid[0:sh, 0:sw]; msg.data = (400 + 3 * yy + 2 * xx).astype("<u2").tobytes()
        pub = n.create_publisher(Image, f"{P}/depth/image_rect_raw", rel(10))

        def cb():
            msg.header.stamp = stamp(); pub.publish(msg)
        timers.append(n.create_timer(1 / a.depth_hz, cb))
    elif name == "imu":
        pub = n.create_publisher(Imu, f"{P}/imu", be1); msg = Imu(); msg.header.frame_id = "camera_camera_imu_optical"; msg.orientation.w = 1.0

        def cb():
            msg.header.stamp = stamp(); pub.publish(msg)
        timers.append(n.create_timer(1 / 400, cb))
    elif name == "vio":
        pub = n.create_publisher(PoseStamped, f"{P}/vio_100hz", rel(10)); msg = PoseStamped(); msg.header.frame_id = "world"; msg.pose.orientation.w = 1.0
        st = n.create_publisher(String, f"{P}/vio_status", QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        s = String(); s.data = "TRACKING_STATIC"

        def cb():
            msg.header.stamp = stamp(); pub.publish(msg)
        timers.append(n.create_timer(1 / 100, cb)); timers.append(n.create_timer(1.0, lambda: st.publish(s)))
    elif name == "tf":
        pub = n.create_publisher(TFMessage, "/tf_static", QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        def tr(p, c, x=0.0):
            t = TransformStamped(); t.header.frame_id, t.child_frame_id = p, c; t.transform.translation.x = x; t.transform.rotation.w = 1.0; return t
        pub.publish(TFMessage(transforms=[tr("camera_camera_left", "camera_camera_right", 0.10012), tr("camera_camera_left", "camera_camera_rgb", 0.05014),
                                          tr("camera_camera_left", "camera_camera_depth"), tr("camera_camera_left", "camera_camera_imu_optical"), tr("camera_camera_imu", "camera_camera_left", -0.03898)]))
    stop = {"v": False}
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__("v", True)); signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("v", True))
    while not stop["v"]:
        rclpy.spin_once(n, timeout_sec=0.2)
    rclpy.try_shutdown()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-depth", action="store_true"); ap.add_argument("--depth-hz", type=float, default=15.0)
    ap.add_argument("--groups", default="stereo,rgb,imu,vio,tf,depth", help="comma list (debug)")
    ap.add_argument("--small", action="store_true", help="quarter-size images (cheap CI runs)")
    a = ap.parse_args()
    groups = [g for g in a.groups.split(",") if not (a.no_depth and g == "depth")]
    ps = [mp.Process(target=run_group, args=(g, a), daemon=True) for g in groups]
    for p in ps: p.start()
    signal.signal(signal.SIGTERM, lambda *_: [p.terminate() for p in ps]); signal.signal(signal.SIGINT, lambda *_: [p.terminate() for p in ps])
    for p in ps: p.join()
