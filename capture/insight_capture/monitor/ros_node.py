"""Read-only ROS 2 side of the monitor. Subscribes only (raw serialized), never publishes, never calls services.

Topic selection = existing profile (config/topics_v2.1.5.yaml) + existing discovery(); no hard-coded names, no unverified aliases.

HOT-PLUG (the camera may be absent at start, unplugged and plugged back at any time; the console is never restarted):
  * a reconcile loop scans the ROS graph every `poll_s` (0.5 s while the camera is absent/incomplete): topic names + per-topic PUBLISHER
    endpoints (gid, reliability, durability). Only topics that currently have a publisher count as "seen" (a topic that only has OUR
    subscriber keeps existing in the graph with 0 publishers - that is not a camera).
  * subscriptions are a function of that scan: created when a topic gets a publisher, re-created when the publisher QoS family changes
    (BEST_EFFORT <-> RELIABLE <-> TRANSIENT_LOCAL), re-created for a new camera session (new writer on a topic that had one: power-cycle inside
    the DDS lease window), destroyed together with live stats / preview slot / role entry once the publishers have been gone for GONE_AFTER_S.
  * QoS is derived from ALL current publishers of a topic (a dead writer that is still listed during its lease cannot pin the QoS).
    An incompatible-QoS event or a topic with publishers but no data for NO_DATA_REBUILD_S falls back to BEST_EFFORT/VOLATILE, which is compatible with everything.
  * `generation` increments on every camera (re)appearance. snapshot()['camera'] / ['graph'] tell 'camera absent' from 'ROS graph scan dead'.
  * watchdog: when the ros2 daemon (`ros2 topic list`) sees camera topics with publishers but this process' own DDS participant does not
    for BLIND_AFTER_S, the participant is re-created (new rclpy Context). The daemon is only ever READ, never required or started here.
Memory is bounded: one TopicLive (deque maxlen) + one slot per live topic/role; everything of a vanished topic is dropped."""
from __future__ import annotations

import argparse
import collections
import contextlib
import fcntl
import os
import socket
import struct
import threading
import time
from dataclasses import dataclass, field

from ..config import load_profile
from ..discovery import TopicInfo, discover
from ..stats import has_header, parse_header_stamp
from .live_stats import LatestSlot, TopicLive
from .validate import validate

PREVIEW_ROLES = ("stereo_left", "stereo_right", "rgb", "depth")
POLL_S = 1.0               # graph reconcile period while everything expected is subscribed
FAST_POLL_S = 0.5          # ... while the camera is absent / incomplete / still connecting (cheap: a scan costs ~1-5 ms)
GONE_AFTER_S = 2.0         # a topic without any publisher for this long is dropped (subscription, stats, slot, role)
SILENT_S = 2.5             # no message on any camera topic for this long => camera.state 'silent' (power pulled, DDS lease not yet expired)
NO_DATA_REBUILD_S = 3.0    # publisher present but nothing received for this long => re-create that subscription with the safest QoS
BLIND_AFTER_S = 6.0        # ros2 daemon sees the camera, our participant does not, for this long => re-create the participant
RESTART_COOLDOWN_S = 30.0
REBUILD_GUARD_S = 3.0      # new writers appearing on the other topics of the same camera right after a rebuild are the same re-plug
LATCHED_ROLES = {"tf_static"}
STATIC_ROLES = {"tf_static", "rgb_info", "stereo_left_info", "stereo_right_info", "depth_info", "vio_status"}   # one valid message is enough; never prove liveness
SLOT_MAX_AGE_S = 2.0       # preview frame older than this is not served (never show a frozen / cached picture of an unplugged camera)
NET_LIVE_AGE_S = 0.5              # a dynamic topic with a message this young proves the camera is reachable over the interfaces the participant already has
NET_RESTART_COOLDOWN_S = 3.0      # a NIC that appeared after our DDS participant was created needs a NEW participant (Fast DDS binds interfaces at creation)
NET_IGNORE = ("lo", "docker", "br-", "virbr", "veth", "cni", "flannel", "lxc", "tun", "tap", "wg")   # container / VPN churn must never restart the participant


@contextlib.contextmanager
def _peer_profile():
    """OPT-IN (INSIGHT_CAMERA_PEER=<camera ip>, e.g. 169.254.10.1): create THIS participant with the camera as a Fast DDS initial unicast peer, so
    discovery does not wait for multicast announcements (the console's own participant only; the env var is restored right after creation, recorder /
    job subprocesses never see it). Ignored when FASTRTPS_DEFAULT_PROFILES_FILE is already set."""
    ip = (os.environ.get("INSIGHT_CAMERA_PEER") or "").strip()
    if not ip or os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
        yield
        return
    import tempfile
    f = tempfile.NamedTemporaryFile("w", suffix=".xml", prefix="insight_peer_", delete=False)
    f.write('<?xml version="1.0" encoding="UTF-8"?><profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
            '<participant profile_name="insight_peer" is_default_profile="true"><rtps><builtin><initialPeersList><locator><udpv4>'
            f'<address>{ip}</address></udpv4></locator></initialPeersList></builtin></rtps></participant></profiles>')
    f.close()
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = f.name
    try:
        yield
    finally:
        os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
        try:
            os.unlink(f.name)
        except OSError:
            pass


def net_state() -> dict[str, tuple[int, str]]:
    """{ifname: (ifindex, ipv4)} of every UP+RUNNING non-loopback interface that has an IPv4 address (pure ioctl, no subprocess, ~0.1 ms)."""
    out: dict[str, tuple[int, str]] = {}
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for idx, name in socket.if_nameindex():
            if name == "lo" or name.startswith(NET_IGNORE):
                continue
            try:
                ifr = struct.pack("256s", name.encode()[:15])
                flags = struct.unpack("H", fcntl.ioctl(s, 0x8913, ifr)[16:18])[0]        # SIOCGIFFLAGS
                ip = socket.inet_ntoa(fcntl.ioctl(s, 0x8915, ifr)[20:24])               # SIOCGIFADDR
            except OSError:
                continue
            if flags & 0x1 and flags & 0x40:                                            # IFF_UP and IFF_RUNNING
                out[name] = (idx, ip)
    finally:
        s.close()
    return out


@dataclass(frozen=True)
class Pub:
    gid: str = ""
    reliability: str = "reliable"
    durability: str = "volatile"


@dataclass
class GTopic:
    name: str
    types: list
    pubs: list = field(default_factory=list)       # list[Pub]


class GraphList(list):
    """list[GTopic] that also remembers how many topics the whole graph has (n_seen)."""
    n_seen: int = 0


def _qos_key(pubs) -> tuple[str, str]:
    """Subscriber QoS family that is compatible with ALL listed publishers: any BEST_EFFORT writer => BEST_EFFORT reader;
    TRANSIENT_LOCAL only when every writer is RELIABLE+TRANSIENT_LOCAL (so a latched /tf_static sample is received on late join)."""
    if not pubs:
        return ("reliable", "volatile")
    be = any(p.reliability == "best_effort" for p in pubs)
    latched = (not be) and all(p.durability == "transient_local" for p in pubs)
    return ("best_effort" if be else "reliable", "transient_local" if latched else "volatile")


def _qos_for(offered: tuple[str | None, str | None] | None):
    """(reliability, durability) names -> rclpy QoSProfile. Kept for callers that pass the offered QoS of a single publisher."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    rel, dur = offered or (None, None)
    be = rel == "best_effort"
    latched = dur == "transient_local"
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=3 if not be else 10,
                      reliability=ReliabilityPolicy.BEST_EFFORT if be else ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if (latched and not be) else DurabilityPolicy.VOLATILE)


class MonitorNode:
    def __init__(self, profile_path=None, prefix=None, image_mode="raw", preview_hz: float = 10.0, window_s: float = 10.0, light: bool = False,
                 poll_s: float = POLL_S):
        self.profile = load_profile(profile_path)
        self.prefix, self.image_mode, self.window_s = prefix, image_mode, window_s
        self.preview_hz = preview_hz
        self.poll_s = poll_s
        self.light = light                   # no image/depth subscriptions at all: minimal extra traffic on the camera link
        self.preview_enabled = True
        self.depth_mode = "gray"
        self.live: dict[str, TopicLive] = {}
        self.slots: dict[str, LatestSlot] = {}               # role -> latest raw message (bounded size 1)
        self.roles: dict[str, dict] = {}                     # role -> {topic,type}
        self.discovery: dict = {}
        self._last_preview_ns: dict[str, int] = {}
        self._subs: dict[str, object] = {}                   # topic -> rclpy subscription (at most ONE per topic)
        self._meta: dict[str, dict] = {}                     # topic -> {qkey, type, role, created, gids}
        self._pubcount: dict[str, int] = {}                  # topic -> publishers in the last scan
        self._seq_floor: dict[str, int] = {}                 # role -> last slot seq (a re-created slot continues the numbering)
        self._errors: list[str] = []
        self._hp_log: collections.deque = collections.deque(maxlen=30)   # hot-plug events (bounded): appear / resubscribe / participant restart
        self._expected_roles: set = set()
        self._lock = threading.Lock()                        # _errors
        self._state = threading.RLock()                      # live / roles / slots / _subs / _meta
        self._types = self._wanted_types()
        self._incompat: dict = {}                            # topic -> QoS family that was reported incompatible (falls back to BEST_EFFORT while it is still the derived one)
        self.stop = False
        # hot-plug state
        self.generation = 0
        self._camera_gone = True                             # True until the first camera appears; set again after GONE_AFTER_S without publishers
        self._absent_since: float | None = None
        self._cam_state = "absent"
        self._cam_since = time.monotonic()
        self._last_scan_mono: float | None = None
        self._scan = {"scan_ms": None, "topics_seen": 0, "scans": 0, "scan_errors": 0, "ros_ok": False}
        self._restarts = 0
        self._rebuild_guard = 0.0
        self._now = time.monotonic()
        self._last_restart = -1e9
        self._blind_since: float | None = None
        self._daemon_seen = None
        self._daemon_checked = 0.0
        # NIC / recovery tracking (USB-NCM adapters appear AFTER the participant exists; Fast DDS only binds the interfaces present at creation)
        self._net_known: dict[str, tuple[int, str]] = {}      # interfaces the CURRENT participant was created with
        self._net_cur: dict[str, tuple[int, str]] = {}
        self._net_restarts = 0
        self._last_net_restart = -1e9
        self._rec: dict | None = None                         # open recovery episode {t0, stages:{name:{t,detail}}}
        self._rec_hist: collections.deque = collections.deque(maxlen=5)
        self.vio: dict = {"state": None, "since_mono": None, "last_msg_mono": None, "count": 0, "changes": collections.deque(maxlen=30)}
        self._paused = threading.Event()
        self._parked = threading.Event()
        self._threads: list[threading.Thread] = []
        self.node = self.ex = self.ctx = None

    # -- lifecycle ------------------------------------------------------------------
    def _make_ros(self):
        import rclpy
        import rclpy.context
        from rclpy.executors import SingleThreadedExecutor
        self.ctx = rclpy.context.Context()
        with _peer_profile():
            rclpy.init(context=self.ctx)
            self.node = rclpy.create_node("insight_monitor", context=self.ctx, enable_rosout=False, start_parameter_services=False)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self._net_known = dict(net_state())
        self._net_cur = dict(self._net_known)

    def start(self):
        self._make_ros()
        self._scan["ros_ok"] = True
        self.thread = threading.Thread(target=self._spin, daemon=True, name="ros-spin")
        self.thread.start()
        self._dthread = threading.Thread(target=self._discover_loop, daemon=True, name="discover")
        self._dthread.start()

    def shutdown(self):
        self.stop = True
        for t in (getattr(self, "_dthread", None), getattr(self, "thread", None)):
            if t is not None and t is not threading.current_thread():
                t.join(2.0)
        try:
            with self._state:
                self._drop_all()
            if self.ex is not None:
                self.ex.shutdown()
            if self.node is not None:
                self.node.destroy_node()
            if self.ctx is not None:
                self.ctx.try_shutdown()
        except Exception:
            pass

    def _spin(self):
        while not self.stop:
            if self._paused.is_set():                        # participant is being re-created
                self._parked.set()
                time.sleep(0.02)
                continue
            self._parked.clear()
            try:
                self.ex.spin_once(timeout_sec=0.1)
            except Exception as e:                           # a ROS hiccup must not kill the monitor process
                if self._paused.is_set() or self.stop:
                    continue
                self._err(f"spin: {e!r}"); time.sleep(0.5)

    def _hp(self, m):
        self._hp_log.append({"t_wall_ns": time.time_ns(), "msg": m})

    def _err(self, m):
        with self._lock:
            self._errors = (self._errors + [f"{time.strftime('%H:%M:%S')} {m}"])[-10:]

    # -- discovery (re-polled: the camera may appear / disappear / come back at any time) ------------------
    def _discover_loop(self):
        while not self.stop:
            try:
                self._net_tick()
                self._probe_reachable()
                self._discover_once()
            except Exception as e:
                self._scan["scan_errors"] += 1
                self._err(f"discover: {e!r}")
            end = time.monotonic() + (FAST_POLL_S if self._needs_fast_poll() else self.poll_s)
            k = 0
            while not self.stop and time.monotonic() < end:
                time.sleep(0.05)
                k += 1
                if k % 5 == 0:                                   # NIC changes are checked every 0.25 s (cheap ioctl), independent of the scan period
                    try:
                        if self._net_tick():
                            break                                # participant re-created: scan at once
                    except Exception as e:
                        self._err(f"net: {e!r}")

    # -- network interface watch ---------------------------------------------------------------
    def _net_tick(self, cur: dict | None = None, now: float | None = None) -> bool:
        """A NIC that appeared (or came back) after this participant was created is invisible to it (Fast DDS enumerates interfaces once):
        the camera on that NIC is never discovered until the console is restarted. -> re-create the participant at once (it is the same
        thing as restarting the console, without restarting it), but never while the camera is delivering fresh data. True if re-created."""
        cur = net_state() if cur is None else cur
        now = time.monotonic() if now is None else now
        self._net_cur = cur
        for n in [n for n, v in self._net_known.items() if cur.get(n) != v]:
            if n not in cur:
                self._hp(f"network interface {n} is down / gone")
            self._net_known.pop(n)                                # when it returns it is new to the participant
        new = {n: v for n, v in cur.items() if n not in self._net_known}
        if not new:
            return False
        desc = ", ".join(f"{n} {v[1]}" for n, v in sorted(new.items()))
        if self._rec is not None and "first_valid" not in self._rec["stages"]:
            self._rec = None                                      # an episode that never got data is superseded by this NIC event
        self._rec_mark("net_up", now, f"新网络接口 {desc}")
        if self.stop or self.node is None:
            return False
        if self._fresh_topics(max_age_s=NET_LIVE_AGE_S) > 0:
            self._net_known.update(new)                           # data is arriving RIGHT NOW (the camera is not on the lost NIC): an unrelated NIC, leave the participant alone
            self._rec = None
            self._hp(f"new network interface {desc} ignored (camera delivering data)")
            return False
        if now - self._last_net_restart < NET_RESTART_COOLDOWN_S:
            return False
        self._hp(f"network interface {desc} appeared after the DDS participant was created: re-creating the participant")
        self._last_net_restart = now
        t = time.monotonic()
        self._restart_ros()
        self._net_restarts += 1
        self._rec_mark("participant_ready", time.monotonic(), f"DDS 参与者已重建（{(time.monotonic() - t) * 1e3:.0f} ms）")
        return True

    def _probe_reachable(self):
        """While a recovery episode waits for ROS topics: is the camera itself reachable (TCP connect to its web port, read-only, 0.8 s timeout)?
        Separates 'camera still booting / link not usable' from 'link fine, DDS discovery slow'. Off when INSIGHT_CAMERA_API=off."""
        import os
        from urllib.parse import urlparse
        rec = self._rec
        if rec is None or "camera_reachable" in rec["stages"] or "ros_discovery" in rec["stages"] or os.environ.get("INSIGHT_CAMERA_API") == "off":
            return
        if getattr(self, "_probe_busy", False) or time.monotonic() - getattr(self, "_probe_last", 0.0) < 2.0:
            return
        self._probe_busy, self._probe_last = True, time.monotonic()

        def run():
            try:
                from ..camera_api import DEFAULT_BASE
                u = urlparse(os.environ.get("INSIGHT_CAMERA_API") or DEFAULT_BASE)
                host, port = u.hostname, u.port or 80
                with socket.create_connection((host, port), 0.8):
                    pass
                self._rec_mark("camera_reachable", time.monotonic(), f"相机 {host}:{port} 网络可达，等待其 ROS 话题发布")
            except OSError:
                pass
            finally:
                self._probe_busy = False
        threading.Thread(target=run, daemon=True, name="cam-probe").start()

    def _vio_msg(self, data: bytes, mono_ns: int, wall_ns: int):
        """std_msgs/String CDR: 4 header bytes, uint32 length (incl. NUL), text. The vendor never documented the state vocabulary: kept verbatim."""
        try:
            n = int.from_bytes(data[4:8], "little" if data[1] & 1 else "big")
            text = data[8:8 + n - 1].decode("utf-8", "replace").strip()
        except Exception:
            return
        if not text:
            return
        v = self.vio
        v["last_msg_mono"], v["count"] = mono_ns, v["count"] + 1
        if text != v["state"]:
            v["changes"].append({"state": text, "wall_ns": wall_ns, "mono_ns": mono_ns, "prev": v["state"]})
            v["state"], v["since_mono"] = text, mono_ns

    # -- recovery timeline (network -> discovery -> first frame -> core topics -> preview) ----------------
    def _rec_mark(self, stage: str, now: float | None = None, detail: str = ""):
        now = time.monotonic() if now is None else now
        if self._rec is None:
            if stage not in ("net_up", "ros_discovery"):
                return                                            # episodes start with a NIC event or the camera being (re)discovered
            self._rec = {"t0": now, "stages": {}, "generation": self.generation}
        st = self._rec["stages"]
        if stage in st:
            return
        st[stage] = {"t": now, "detail": detail}
        self._hp(f"recovery {stage} +{now - self._rec['t0']:.2f}s {detail}")
        if stage == "preview_recovered":
            self._rec_hist.append(self._rec_public(self._rec))
            self._rec = None

    @staticmethod
    def _rec_public(rec: dict, now: float | None = None) -> dict:
        t0, prev, out = rec["t0"], rec["t0"], []
        for name, v in sorted(rec["stages"].items(), key=lambda kv: kv[1]["t"]):
            out.append({"stage": name, "t_s": round(v["t"] - t0, 2), "dt_s": round(v["t"] - prev, 2), "detail": v["detail"]})
            prev = v["t"]
        pub = {"id": int(t0 * 1000), "generation": rec.get("generation"), "stages": out, "total_s": out[-1]["t_s"] if out else 0.0}
        if now is not None:
            pub["age_s"] = round(now - t0, 2)
        return pub

    def _core_roles(self) -> set:
        return {r for r, v in (self.profile.get("roles") or {}).items() if v.get("required")}

    def _rec_eval(self, now: float):
        """core_recovered: every required role has a valid, fresh message (static topics: one valid message); preview_recovered: every published
        preview role holds a frame younger than SLOT_MAX_AGE_S. Evaluated at read time on the monotonic clock - no stored state can fake it."""
        rec = self._rec
        if rec is None or "first_valid" not in rec["stages"]:
            return
        now_ns = time.monotonic_ns()
        with self._state:
            lives = list(self.live.values())
            slots = dict(self.slots)
        by = {t.role: t for t in lives}
        if "core_recovered" not in rec["stages"]:
            core = self._core_roles()
            ok = bool(core) and all(r in by and by[r].last_mono_ns is not None and (by[r].static or (now_ns - by[r].last_mono_ns) / 1e9 < 1.5) for r in core)
            if ok:
                self._rec_mark("core_recovered", now, f"{len(core)} 个核心话题均有新鲜有效数据")
        if "core_recovered" in rec["stages"] and "preview_recovered" not in rec["stages"]:
            want = [r for r in PREVIEW_ROLES if r in self.roles]
            if want and all(r in slots and slots[r].fresh() for r in want) and not self.light:
                self._rec_mark("preview_recovered", now, "、".join(want) + " 预览帧已更新")

    def _needs_fast_poll(self) -> bool:
        return self._cam_state != "live" or self._missing()

    def _missing(self) -> bool:
        want = self._expected_roles
        return not want or any(r not in self.roles for r in want)

    def _wanted_types(self) -> set:
        ts = set()
        for spec in self.profile["roles"].values():
            ts.update(spec["types"])
        for g in (self.profile.get("global_topics") or {}).values():
            ts.add(g["type"])
        ts.add("std_msgs/msg/String")                                # <prefix>/vio_status (optional extra: VIO state text)
        return ts

    def _graph(self) -> GraphList:
        """Own participant's graph: every topic of a profile-relevant type with its CURRENT publisher endpoints. Cheap (no I/O)."""
        out = GraphList()
        names = self.node.get_topic_names_and_types()
        out.n_seen = len(names)
        for name, types in names:
            ts = [t for t in types if t in self._types]
            if not ts:
                continue
            try:
                infos = self.node.get_publishers_info_by_topic(name)
            except Exception:
                infos = []
            pubs = []
            for p in infos:
                q = p.qos_profile
                try:
                    gid = bytes(p.endpoint_gid).hex()
                except Exception:
                    gid = f"{p.node_namespace}/{p.node_name}"
                pubs.append(Pub(gid, q.reliability.name.lower(), q.durability.name.lower()))
            out.append(GTopic(name, ts, pubs))
        return out

    def _daemon_topics(self):
        """`ros2 topic list` view (ros2 daemon). Read-only cross-check; None when the daemon is not reachable. Never starts the daemon."""
        from ros2cli.node.daemon import DaemonNode
        with DaemonNode(argparse.Namespace()) as d:
            if not d.connected:
                return None
            out = []
            for name, types in d.get_topic_names_and_types():
                ts = [t for t in types if t in self._types]
                if ts:
                    out.append(GTopic(name, ts, [Pub("daemon")] * int(d.count_publishers(name))))
            return out

    def _daemon_probe(self):
        res: list = []

        def run():
            try:
                res.append(self._daemon_topics())
            except Exception:
                res.append(None)
        th = threading.Thread(target=run, daemon=True, name="daemon-probe")
        th.start()
        th.join(2.0)                                         # a hung daemon must never stall the reconcile loop
        return res[0] if res else None

    def _discover_once(self, now: float | None = None):
        t0 = time.perf_counter()
        now = time.monotonic() if now is None else now
        graph = self._graph()
        self._scan.update(scan_ms=round((time.perf_counter() - t0) * 1e3, 2), topics_seen=getattr(graph, "n_seen", len(graph)),
                          ros_ok=True)
        self._scan["scans"] += 1
        self._last_scan_mono = time.monotonic()
        self._reconcile(graph, now)

    def _reconcile(self, graph, now: float):
        self._now = now
        pubs_of = {g.name: g.pubs for g in graph}
        infos = [TopicInfo(g.name, t, len(g.pubs)) for g in graph for t in g.types if g.pubs]       # only topics somebody publishes
        d = discover(infos, self.profile, self.prefix)
        sel: dict[str, tuple[str, str]] = {}                 # topic -> (role, type) that should be subscribed right now
        if d.found:
            for role, ms in d.chosen(self.image_mode).items():
                if not self.wants(role, d.depth_publishing):
                    continue
                for m in ms:
                    sel[m.topic] = (role, m.type)
        if d.found and not self.light:
            for m in d.extras:                                   # optional VIO state topic (std_msgs/String): shown / logged, never part of the connection verdict
                if m.topic.endswith("/vio_status") and m.type == "std_msgs/msg/String":
                    sel[m.topic] = ("vio_status", m.type)
        self._expected_roles = {r for r in {rt[0] for rt in sel.values()}}
        self._pubcount = {t: len(pubs_of.get(t, [])) for t in {*sel, *self._subs}}
        self.discovery = {"found": d.found, "prefix": d.prefix, "missing_required": d.missing_required, "notes": d.notes,
                          "depth_publishing": d.depth_publishing}
        with self._state:
            if sel:
                self._absent_since = None
                if self._rec is not None:
                    self._rec_mark("ros_discovery", now, "ROS 已发现相机话题")      # also when the topics never left the graph (ghost writers) but this participant is new
                if self._camera_gone:
                    self._camera_gone = False
                    self.generation += 1
                    self._on_appear(now, "camera appeared")
            elif self._absent_since is None:
                self._absent_since = now
            restarted = False
            for topic, (role, typ) in sel.items():
                cur = self._meta.get(topic)
                pubs = pubs_of.get(topic, [])
                gids = {p.gid for p in pubs}
                qkey = _qos_key(pubs)
                if topic in self._incompat:
                    if self._incompat[topic] == qkey:                                  # the derived family was reported incompatible: safest QoS
                        qkey = ("best_effort", "volatile")
                    else:                                                               # publishers changed since: the flag is stale
                        del self._incompat[topic]
                if cur is not None:
                    new_writer = bool(cur["gids"]) and bool(gids - cur["gids"])     # a new writer next to / instead of a known one: camera session restarted
                    if new_writer and now >= self._rebuild_guard:                      # (first scan of an appearing topic has no known gids: not a restart)
                        restarted = True
                    if cur["qkey"] != qkey or cur["type"] != typ or cur["role"] != role:
                        self._hp(f"resubscribe {topic}: {cur['qkey']} -> {qkey}")
                        self._unsubscribe(topic, keep_live=False)
                        cur = None
                    else:
                        cur["gids"] = gids
                if cur is None:
                    self._subscribe(topic, typ, role, qkey, gids)
            if restarted:                                                              # restart inside the DDS lease window: start a clean session
                self.generation += 1
                self._rebuild_guard = now + REBUILD_GUARD_S
                self._on_appear(now, "camera session restarted (new writer next to / instead of a known one)")
                for topic in [t for t in self._subs if t in sel]:
                    role, typ = sel[topic]
                    self._unsubscribe(topic, keep_live=False)
                    self._subscribe(topic, typ, role, _qos_key(pubs_of.get(topic, [])), {p.gid for p in pubs_of.get(topic, [])})
            # no data although a publisher is listed (e.g. QoS silently mismatched, writer reset): rebuild with the safest QoS
            for topic, meta in list(self._meta.items()):
                lv = self.live.get(topic)
                if topic not in sel or lv is None or meta["role"] in LATCHED_ROLES:
                    continue
                if meta["role"] in STATIC_ROLES and lv.count > 0:
                    continue                      # CameraInfo that has delivered once need not keep publishing: silence is not a QoS problem
                if lv.count != meta["count"]:
                    meta["count"], meta["progress"] = lv.count, now
                elif lv.count == 0 and not lv.invalid and now - meta["progress"] > NO_DATA_REBUILD_S and self._pubcount.get(topic) and meta["qkey"] != ("best_effort", "volatile"):    # already safest: nothing to try
                    self._hp(f"no data from {topic} for {NO_DATA_REBUILD_S:.1f} s with a publisher present: re-subscribing (BEST_EFFORT)")
                    self._incompat[topic] = meta["qkey"]
                    role, typ = sel[topic]
                    self._unsubscribe(topic, keep_live=False)
                    self._subscribe(topic, typ, role, ("best_effort", "volatile"), {p.gid for p in pubs_of.get(topic, [])})
            # vanished topics: publishers gone for GONE_AFTER_S -> drop everything of it
            for topic in list(self._subs):
                if topic in sel:
                    self._meta[topic]["gone_since"] = None
                    continue
                gs = self._meta[topic].get("gone_since")
                if gs is None:
                    self._meta[topic]["gone_since"] = gs = now
                if now - gs >= GONE_AFTER_S:
                    self._unsubscribe(topic, keep_live=False, drop_role=True)
                    self._incompat.pop(topic, None)
            if not sel and self._absent_since is not None and now - self._absent_since >= GONE_AFTER_S:
                self._camera_gone = True
                self._drop_all()
            self._update_camera_state(now)
        self._watchdog(graph, now)

    def _on_appear(self, now: float, why: str):
        self._cam_since = now
        self._rec_mark("ros_discovery", now, "ROS 已发现相机话题")
        self._hp(f"{why} -> generation {self.generation}")

    # -- subscriptions ---------------------------------------------------------------------
    def wants(self, role: str, depth_publishing: bool = True) -> bool:
        if role == "depth" and not depth_publishing:
            return False
        return not (self.light and role in PREVIEW_ROLES)

    def _nominal(self, role: str):
        spec = (self.profile.get("spec") or {}).get("roles", {}).get(role) or {}
        m = spec.get("measured") or {}
        return m.get("nominal_hz")           # measured-and-documented in spec (e.g. imu 400); None when unknown -> no assumption

    def _subscribe(self, topic, typ, role, qkey, gids=frozenset()):
        """Create ONE subscription + fresh live stats (+ slot for preview roles). Called with self._state held."""
        assert topic not in self._subs, f"duplicate subscription to {topic}"
        live = TopicLive(topic, role, typ, self._nominal(role), self.window_s, static=role in STATIC_ROLES)
        self.live[topic] = live
        self.roles.setdefault(role, {"topic": topic, "type": typ})
        slot = None
        if role in PREVIEW_ROLES:
            slot = self.slots.get(role)
            if slot is None:
                slot = self.slots[role] = LatestSlot(self._seq_floor.get(role, 0), SLOT_MAX_AGE_S)
        header = has_header(typ)

        def cb(data, live=live, slot=slot, header=header, role=role, typ=typ):
            try:
                mono, wall = time.monotonic_ns(), time.time_ns()
                ok, why = validate(typ, data)
                if not ok:                                                        # empty / truncated / undecodable: not data, never previewed
                    live.push_invalid(mono, why)
                    return
                stamp = parse_header_stamp(data) if header else None
                live.push(mono, stamp, len(data), wall)
                if role == "vio_status":
                    self._vio_msg(data, mono, wall)
                if self._rec is not None and "first_valid" not in self._rec["stages"] and not live.static:
                    self._rec_mark("first_valid", time.monotonic(), f"{role} 收到首个有效消息")
                if slot is not None and self.preview_enabled:
                    last = self._last_preview_ns.get(role, 0)
                    if mono - last >= int(1e9 / self.preview_hz):          # preview down-sampling only; stats above saw every message
                        self._last_preview_ns[role] = mono
                        slot.put(data, wall, stamp)
            except Exception as e:
                self._err(f"cb {topic}: {e!r}")

        self._subs[topic] = self._create_sub(typ, topic, cb, qkey)
        self._meta[topic] = {"qkey": qkey, "type": typ, "role": role, "count": 0, "progress": self._now, "gids": set(gids), "gone_since": None}

    def _create_sub(self, typ, topic, cb, qkey):
        from rosidl_runtime_py.utilities import get_message
        from rclpy.qos_event import SubscriptionEventCallbacks
        ev = SubscriptionEventCallbacks(incompatible_qos=lambda _e, t=topic, k=qkey: self._incompat.__setitem__(t, k))
        return self.node.create_subscription(get_message(typ), topic, cb, _qos_for(qkey), raw=True, event_callbacks=ev)

    def _destroy_sub(self, sub):
        self.node.destroy_subscription(sub)

    def _unsubscribe(self, topic, keep_live=False, drop_role=False):
        """Destroy the subscription (and with drop_role: live stats, preview slot, role entry) of one topic."""
        sub = self._subs.pop(topic, None)
        meta = self._meta.pop(topic, None)
        if sub is not None:
            try:
                self._destroy_sub(sub)
            except Exception as e:
                self._err(f"destroy_subscription {topic}: {e!r}")
        if not keep_live:
            self.live.pop(topic, None)
        if drop_role and meta:
            role = meta["role"]
            self._pubcount.pop(topic, None)
            others = [t for t, m in self._meta.items() if m["role"] == role]
            if others:
                self.roles[role] = {"topic": others[0], "type": self._meta[others[0]]["type"]}
            else:
                slot = self.slots.pop(role, None)
                if slot is not None:
                    self._seq_floor[role] = slot.seq
                self.roles.pop(role, None)                  # after the slot: HTTP readers look up slots first
                self._last_preview_ns.pop(role, None)

    def _drop_all(self):
        self.vio.update(state=None, since_mono=None, last_msg_mono=None)
        for topic in list(self._subs):
            self._unsubscribe(topic, drop_role=True)
        self.live.clear(); self.roles.clear(); self._pubcount.clear()
        for r, s in list(self.slots.items()):
            self._seq_floor[r] = s.seq
        self.slots.clear(); self._last_preview_ns.clear(); self._incompat.clear()

    # -- camera state / watchdog -----------------------------------------------------------------
    def _fresh_topics(self, now_m_ns: int | None = None, max_age_s: float = SILENT_S) -> int:
        now_m_ns = now_m_ns or time.monotonic_ns()
        n = 0
        for t in list(self.live.values()):
            lm = t.last_mono_ns
            if t.role not in STATIC_ROLES and lm is not None and (now_m_ns - lm) / 1e9 < max_age_s:
                n += 1
        return n

    def _update_camera_state(self, now: float):
        if self._rec is not None:
            if now - self._rec["t0"] > 180:
                self._rec = None                                    # never completed: do not keep a stale episode around
            else:
                self._rec_eval(now)
        if not self._subs:
            st = "absent"
        elif self._fresh_topics() > 0:
            st = "live"
        elif any(m for m in self.live.values() if m.count > 0 and not m.static):
            st = "silent"            # was delivering, nothing for SILENT_S while publishers are still listed (cable pulled / power lost)
        else:
            st = "connecting"
        if st != self._cam_state:
            self._cam_state, self._cam_since = st, now

    def _watchdog(self, graph, now: float):
        """Own participant sees no camera although the ros2 daemon does -> our participant is blind: re-create it."""
        if self._subs or self.stop:
            self._blind_since = None
            return
        if now - self._daemon_checked < 2.0:
            return
        self._daemon_checked = now
        dg = self._daemon_probe()
        self._daemon_seen = None if dg is None else sum(1 for g in dg if g.pubs)
        if not dg:
            self._blind_since = None
            return
        d = discover([TopicInfo(g.name, t, len(g.pubs)) for g in dg for t in g.types if g.pubs], self.profile, self.prefix)
        if not d.found:
            self._blind_since = None
            return
        if self._blind_since is None:
            self._blind_since = now
        if now - self._blind_since >= BLIND_AFTER_S and now - self._last_restart >= RESTART_COOLDOWN_S:
            self._hp("ros2 daemon sees the camera but this monitor's DDS participant does not: re-creating the participant")
            self._restart_ros()
            self._last_restart, self._blind_since = time.monotonic(), None

    def _restart_ros(self):
        """New rclpy Context + node + executor (the equivalent of restarting the console, without restarting it)."""
        self._parked.clear()
        self._paused.set()
        self._parked.wait(2.0)
        try:
            with self._state:
                self._drop_all()
            try:
                self.ex.shutdown(); self.node.destroy_node(); self.ctx.try_shutdown()
            except Exception as e:
                self._err(f"participant teardown: {e!r}")
            self._make_ros()
            self._restarts += 1
        finally:
            self._paused.clear()

    def last_stamps(self) -> dict:
        """Newest valid message per dynamic role: camera header stamp (device clock, untouched) + how long ago it was received (monotonic)."""
        now = time.monotonic_ns()
        out = {}
        for t in list(self.live.values()):
            if t.static or t.last_stamp_ns is None or t.last_mono_ns is None:
                continue
            out[t.role] = {"topic": t.name, "stamp_ns": t.last_stamp_ns, "age_ms": round((now - t.last_mono_ns) / 1e6, 1)}
        return out

    def _vio_public(self, now_m_ns: int) -> dict:
        v = self.vio
        return {"state": v["state"], "count": v["count"], "since_s": None if v["since_mono"] is None else round((now_m_ns - v["since_mono"]) / 1e9, 1),
                "last_msg_age_s": None if v["last_msg_mono"] is None else round((now_m_ns - v["last_msg_mono"]) / 1e9, 1), "changes": list(v["changes"])[-10:]}

    # -- API for the HTTP layer --------------------------------------------------------
    def snapshot(self) -> dict:
        now_m, now_w = time.monotonic_ns(), time.time_ns()
        with self._state:
            lives = list(self.live.values())
            meta = {k: dict(v) for k, v in self._meta.items()}
            pubc = dict(self._pubcount)
            dropped = {r: s.dropped for r, s in self.slots.items()}
            slots = dict(self.slots)
        topics = []
        for t in lives:
            s = t.snapshot(now_m, now_w)
            s["publishers"] = pubc.get(t.name, 0)
            m = meta.get(t.name)
            s["latched"] = t.role in LATCHED_ROLES or bool(m and m["qkey"][1] == "transient_local")
            s["qos"] = "/".join(m["qkey"]) if m else None
            s["generation"] = self.generation
            topics.append(s)
        silent = self._cam_state in ("silent", "absent")
        for s in topics:                                     # static topics (tf_static, CameraInfo) keep their last sample: they must not make an unplugged camera look alive
            if silent and s["static"] and s["status"] == "ok":
                s["status"], s["status_note"] = "stale", "camera silent: static topic cannot prove liveness"
        order = ["stereo_left", "stereo_right", "rgb", "depth", "imu", "vio", "rgb_info", "stereo_left_info", "stereo_right_info", "tf_static"]
        topics.sort(key=lambda s: (order.index(s["role"]) if s["role"] in order else 99, s["topic"]))
        now = time.monotonic()
        self._update_camera_state(now)                       # data freshness is judged at read time, not at the last scan
        lsa = None if self._last_scan_mono is None else round(now - self._last_scan_mono, 2)
        graph = {"last_scan_age_s": lsa, "scan_ms": self._scan["scan_ms"], "topics_seen": self._scan["topics_seen"], "scans": self._scan["scans"],
                 "scan_errors": self._scan["scan_errors"], "participant_restarts": self._restarts, "poll_s": self.poll_s,
                 "ros_ok": bool(self._scan["ros_ok"] and lsa is not None and lsa < 5.0 and not self.stop), "daemon_topics_with_publishers": self._daemon_seen,
                 "blind_s": None if self._blind_since is None else round(now - self._blind_since, 1)}
        camera = {"state": self._cam_state, "since_s": round(now - self._cam_since, 1), "generation": self.generation,
                  "publishers": sum(pubc.get(t["topic"], 0) for t in topics), "fresh_topics": self._fresh_topics(now_m)}
        rec = self._rec
        recovery = {"open": rec is not None, "current": self._rec_public(rec, now) if rec else None, "history": list(self._rec_hist)}
        graph["net"] = {"interfaces": {n: v[1] for n, v in self._net_cur.items()}, "participant_interfaces": {n: v[1] for n, v in self._net_known.items()},
                        "net_restarts": self._net_restarts}
        return {"t_wall_ns": now_w, "discovery": self.discovery, "topics": topics, "generation": self.generation, "graph": graph, "camera": camera,
                "recovery": recovery, "vio": self._vio_public(now_m),
                "preview": {"enabled": self.preview_enabled, "hz": self.preview_hz, "depth_mode": self.depth_mode, "dropped": dropped,
                            "fresh": None if self.light else {r: sl.fresh() for r, sl in slots.items()}},
                "errors": list(self._errors),
                "hotplug_log": list(self._hp_log)}
