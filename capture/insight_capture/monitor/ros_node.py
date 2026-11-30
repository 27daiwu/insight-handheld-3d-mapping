"""Read-only ROS 2 side of the monitor. Subscribes only (raw serialized), never publishes, never calls services.

Topic selection = existing profile (config/topics_v2.1.5.yaml) + existing discovery(); no hard-coded names, no unverified aliases.
QoS follows the publisher where it matters (IMU is BEST_EFFORT keep-1 on the camera: we subscribe BEST_EFFORT); a RELIABLE subscriber is
used for RELIABLE publishers. The monitor's subscriber queues are small; the recorder's own subscriptions are independent processes."""
from __future__ import annotations

import threading
import time

from ..config import load_profile
from ..discovery import TopicInfo, discover
from ..stats import has_header, parse_header_stamp
from .live_stats import LatestSlot, TopicLive

PREVIEW_ROLES = ("stereo_left", "stereo_right", "rgb", "depth")


def _qos_for(offered: tuple[str | None, str | None] | None):
    """Match the publisher (reliability, durability): a latched /tf_static needs TRANSIENT_LOCAL to be received at all."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    rel, dur = offered or (None, None)
    be = rel == "best_effort"
    latched = dur == "transient_local"
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=3 if not be else 10,
                      reliability=ReliabilityPolicy.BEST_EFFORT if be else ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if (latched and not be) else DurabilityPolicy.VOLATILE)


class MonitorNode:
    def __init__(self, profile_path=None, prefix=None, image_mode="raw", preview_hz: float = 10.0, window_s: float = 10.0, light: bool = False):
        self.profile = load_profile(profile_path)
        self.prefix, self.image_mode, self.window_s = prefix, image_mode, window_s
        self.preview_hz = preview_hz
        self.light = light                   # no image/depth subscriptions at all: minimal extra traffic on the camera link
        self.preview_enabled = True
        self.depth_mode = "gray"
        self.live: dict[str, TopicLive] = {}
        self.slots: dict[str, LatestSlot] = {}               # role -> latest raw message (bounded size 1)
        self.roles: dict[str, dict] = {}                     # role -> {topic,type}
        self.discovery: dict = {}
        self._last_preview_ns: dict[str, int] = {}
        self._subs: dict[str, object] = {}
        self._errors: list[str] = []
        self._expected_roles: set = set()
        self._lock = threading.Lock()
        self.stop = False

    # -- lifecycle ------------------------------------------------------------------
    def start(self):
        import rclpy
        import rclpy.context
        from rclpy.executors import SingleThreadedExecutor
        self.ctx = rclpy.context.Context()
        rclpy.init(context=self.ctx)
        self.node = rclpy.create_node("insight_monitor", context=self.ctx, enable_rosout=False, start_parameter_services=False)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True, name="ros-spin")
        self.thread.start()
        threading.Thread(target=self._discover_loop, daemon=True, name="discover").start()

    def shutdown(self):
        self.stop = True
        try:
            self.ex.shutdown(); self.node.destroy_node(); self.ctx.try_shutdown()
        except Exception:
            pass

    def _spin(self):
        while not self.stop:
            try:
                self.ex.spin_once(timeout_sec=0.1)
            except Exception as e:                           # a ROS hiccup must not kill the monitor process
                self._err(f"spin: {e!r}"); time.sleep(0.5)

    def _err(self, m):
        with self._lock:
            self._errors = (self._errors + [f"{time.strftime('%H:%M:%S')} {m}"])[-10:]

    # -- discovery (re-polled: the camera may appear later) ---------------------------
    def _discover_loop(self):
        while not self.stop:
            try:
                self._discover_once()
            except Exception as e:
                self._err(f"discover: {e!r}")
            # Fast re-poll while anything the profile expects is still unsubscribed: DDS endpoint discovery lags topic discovery
            # (a topic can be in the graph with pub_count 0 for seconds) and the camera may still be booting. Once complete: relax.
            for _ in range(10 if self._missing() else 100):
                if self.stop:
                    return
                time.sleep(0.1)

    def _missing(self) -> bool:
        want = self._expected_roles
        return not want or any(r not in self.roles for r in want)

    def _graph(self):
        infos, pubq = [], {}
        for name, types in self.node.get_topic_names_and_types():
            pubs = self.node.get_publishers_info_by_topic(name)
            for t in types:
                infos.append(TopicInfo(name, t, len(pubs)))
            if pubs:
                q = pubs[0].qos_profile
                pubq[name] = (q.reliability.name.lower(), q.durability.name.lower())
        return infos, pubq

    def _discover_once(self):
        infos, pubq = self._graph()
        d = discover(infos, self.profile, self.prefix)
        self._expected_roles = {r for r, ms in d.chosen(self.image_mode).items() if ms and self.wants(r, d.depth_publishing)} if d.found else set()
        self.discovery = {"found": d.found, "prefix": d.prefix, "missing_required": d.missing_required, "notes": d.notes,
                          "depth_publishing": d.depth_publishing}
        if not d.found:
            return
        nominal = {r: None for r in self.profile["roles"]}
        for role, ms in d.chosen(self.image_mode).items():
            for m in ms:
                if not self.wants(role, d.depth_publishing):
                    continue
                if m.topic in self.live:
                    continue
                if not m.pub_count and role not in ("tf_static",):
                    continue
                nom = self._nominal(role)
                self.live[m.topic] = TopicLive(m.topic, role, m.type, nom, self.window_s)
                self.roles.setdefault(role, {"topic": m.topic, "type": m.type})
                if role in PREVIEW_ROLES:
                    self.slots[role] = LatestSlot()
                self._subscribe(m.topic, m.type, role, pubq.get(m.topic))

    def wants(self, role: str, depth_publishing: bool = True) -> bool:
        if role == "depth" and not depth_publishing:
            return False
        return not (self.light and role in PREVIEW_ROLES)

    def _nominal(self, role: str):
        spec = (self.profile.get("spec") or {}).get("roles", {}).get(role) or {}
        m = spec.get("measured") or {}
        return m.get("nominal_hz")           # measured-and-documented in spec (e.g. imu 400); None when unknown -> no assumption

    def _subscribe(self, topic, typ, role, rel):
        from rosidl_runtime_py.utilities import get_message
        live, slot = self.live[topic], self.slots.get(role)
        header = has_header(typ)

        def cb(data, live=live, slot=slot, header=header, role=role, typ=typ):
            try:
                mono, wall = time.monotonic_ns(), time.time_ns()
                stamp = parse_header_stamp(data) if header else None
                live.push(mono, stamp, len(data), wall)
                if slot is not None and self.preview_enabled:
                    last = self._last_preview_ns.get(role, 0)
                    if mono - last >= int(1e9 / self.preview_hz):          # preview down-sampling only; stats above saw every message
                        self._last_preview_ns[role] = mono
                        slot.put(data, wall, stamp)
            except Exception as e:
                self._err(f"cb {topic}: {e!r}")

        self._subs[topic] = self.node.create_subscription(get_message(typ), topic, cb, _qos_for(rel), raw=True)

    # -- API for the HTTP layer --------------------------------------------------------
    def snapshot(self) -> dict:
        now_m, now_w = time.monotonic_ns(), time.time_ns()
        topics = [t.snapshot(now_m, now_w) for t in self.live.values()]
        order = ["stereo_left", "stereo_right", "rgb", "depth", "imu", "vio", "rgb_info", "stereo_left_info", "stereo_right_info", "tf_static"]
        topics.sort(key=lambda s: (order.index(s["role"]) if s["role"] in order else 99, s["topic"]))
        return {"t_wall_ns": now_w, "discovery": self.discovery, "topics": topics, "preview": {"enabled": self.preview_enabled, "hz": self.preview_hz,
                "depth_mode": self.depth_mode, "dropped": {r: s.dropped for r, s in self.slots.items()}}, "errors": list(self._errors)}
