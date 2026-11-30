#!/usr/bin/env python3
"""Sandbox: pure-python CycloneDDS (0.10.2) publisher emulating the camera's vendor (Cyclone) toward a FastDDS recorder.
Publishes ROS-wire-compatible sensor_msgs/Image (infra-like 544x640 mono8 30 Hz), CompressedImage 150 KB 30 Hz,
Imu 400 Hz, PoseStamped 100 Hz, plus TRANSIENT_LOCAL String. Domain from ROS_DOMAIN_ID (refuses 9). usage: cyclone_pub.py SECONDS"""
import os, sys, time, threading
from dataclasses import dataclass
from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.pub import DataWriter
from cyclonedds.qos import Qos, Policy
from cyclonedds.idl import IdlStruct
from cyclonedds.idl.types import sequence, array, uint8, int32, uint32, float64
dom = int(os.environ['ROS_DOMAIN_ID']); assert dom != 9
@dataclass
class Time(IdlStruct, typename="builtin_interfaces::msg::dds_::Time_"):
    sec: int32; nanosec: uint32
@dataclass
class Header(IdlStruct, typename="std_msgs::msg::dds_::Header_"):
    stamp: Time; frame_id: str
@dataclass
class Image(IdlStruct, typename="sensor_msgs::msg::dds_::Image_"):
    header: Header; height: uint32; width: uint32; encoding: str; is_bigendian: uint8; step: uint32; data: sequence[uint8]
@dataclass
class CompressedImage(IdlStruct, typename="sensor_msgs::msg::dds_::CompressedImage_"):
    header: Header; format: str; data: sequence[uint8]
@dataclass
class Quaternion(IdlStruct, typename="geometry_msgs::msg::dds_::Quaternion_"):
    x: float64; y: float64; z: float64; w: float64
@dataclass
class Point(IdlStruct, typename="geometry_msgs::msg::dds_::Point_"):
    x: float64; y: float64; z: float64
@dataclass
class Pose(IdlStruct, typename="geometry_msgs::msg::dds_::Pose_"):
    position: Point; orientation: Quaternion
@dataclass
class PoseStamped(IdlStruct, typename="geometry_msgs::msg::dds_::PoseStamped_"):
    header: Header; pose: Pose
@dataclass
class Vector3(IdlStruct, typename="geometry_msgs::msg::dds_::Vector3_"):
    x: float64; y: float64; z: float64
@dataclass
class Imu(IdlStruct, typename="sensor_msgs::msg::dds_::Imu_"):
    header: Header; orientation: Quaternion; orientation_covariance: array[float64, 9]
    angular_velocity: Vector3; angular_velocity_covariance: array[float64, 9]
    linear_acceleration: Vector3; linear_acceleration_covariance: array[float64, 9]
@dataclass
class String(IdlStruct, typename="std_msgs::msg::dds_::String_"):
    data: str
dp = DomainParticipant(dom)
rel = Qos(Policy.Reliability.Reliable(0), Policy.History.KeepLast(5))
be = Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(1))
tl = Qos(Policy.Reliability.Reliable(0), Policy.Durability.TransientLocal, Policy.History.KeepLast(1))
P = "rt/camera/camera/"
w = lambda t, typ, q: DataWriter(dp, Topic(dp, t, typ), qos=q)
w_i1 = w(P+"infra1/image_rect_raw", Image, rel); w_i2 = w(P+"infra2/image_rect_raw", Image, rel)
w_c = w(P+"color/image_rect_raw/compressed", CompressedImage, rel)
w_imu = w(P+"imu", Imu, be); w_vio = w(P+"vio_100hz", PoseStamped, rel); w_st = w(P+"vio_status", String, tl)
w_st.write(String("TRACKING_STATIC"))
def hdr(f):
    ns = time.monotonic_ns(); return Header(Time(ns // 10**9, ns % 10**9), f)
IMG = int(os.environ.get("CYC_IMG", 544*640)); img = bytes(IMG); jpg = bytes(int(os.environ.get("CYC_JPG", 150000)))
end = time.time() + float(sys.argv[1]); stop = False
def loop(hz, fn):
    nxt = time.monotonic()
    while time.time() < end:
        try: fn()
        except Exception as e: print('writer error', repr(e)[:200], file=sys.stderr, flush=True); return
        nxt += 1 / hz; d = nxt - time.monotonic()
        if d > 0: time.sleep(d)
zq = Quaternion(0, 0, 0, 1); z9 = [0.0] * 9; v0 = Vector3(0, 0, 0)
th = [threading.Thread(target=loop, args=a, daemon=True) for a in (
    (30, lambda: (w_i1.write(Image(hdr("l"), 640, 544, "mono8", 0, 544, img)), w_i2.write(Image(hdr("r"), 640, 544, "mono8", 0, 544, img)))),
    (30, lambda: w_c.write(CompressedImage(hdr("c"), "jpeg", jpg))),
    (400, lambda: w_imu.write(Imu(hdr("i"), zq, z9, v0, z9, v0, z9))),
    (100, lambda: w_vio.write(PoseStamped(hdr("w"), Pose(Point(0, 0, 0), zq)))))]
[t.start() for t in th]; [t.join() for t in th]
