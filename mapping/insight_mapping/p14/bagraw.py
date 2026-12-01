"""Read-only raw rosbag2 access for SQLite3 (.db3) and MCAP (.mcap) without the rosbag2 storage plugins.

* SQLite3 is opened with `mode=ro&immutable=1` (no -wal/-shm side files, never written).
* MCAP is read with the `mcap` python package (raw channel/schema records, CDR payloads).
Payloads are CDR; they are deserialised with rclpy (ROS 2 Humble message classes), which works for both containers.
"""
from __future__ import annotations

import sqlite3
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Iterator, Optional

import yaml


@dataclass
class Raw:
    topic: str
    msg_type: str
    bag_ns: int
    data: bytes
    file: str


def bag_files(bag_dir: Path):
    bag_dir = Path(bag_dir)
    meta = {}
    if (bag_dir / "metadata.yaml").exists():
        meta = yaml.safe_load((bag_dir / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    rel = meta.get("relative_file_paths") or []
    files = [bag_dir / r for r in rel if (bag_dir / r).exists()]
    if not files:
        files = sorted(list(bag_dir.glob("*.mcap")) + list(bag_dir.glob("*.db3")))
    storage = meta.get("storage_identifier") or ("mcap" if files and files[0].suffix == ".mcap" else "sqlite3")
    return storage, files, meta


def _iter_sqlite(f: Path, topics: Optional[set]):
    con = sqlite3.connect(f"file:{f}?mode=ro&immutable=1", uri=True)
    try:
        tmap = {i: (n, t) for i, n, t in con.execute("select id,name,type from topics")}
        ids = [i for i, (n, _) in tmap.items() if topics is None or n in topics]
        if not ids:
            return
        q = f"select topic_id,timestamp,data from messages where topic_id in ({','.join(map(str, ids))}) order by timestamp"
        for tid, ts, data in con.execute(q):
            n, t = tmap[tid]
            yield Raw(n, t, int(ts), bytes(data) if data is not None else b"", f.name)
    finally:
        con.close()


def _iter_mcap(f: Path, topics: Optional[set]):
    from mcap.reader import make_reader
    with open(f, "rb") as fh:
        r = make_reader(fh)
        for schema, ch, msg in r.iter_messages(topics=list(topics) if topics else None, log_time_order=True):
            yield Raw(ch.topic, schema.name if schema else "", int(msg.log_time), bytes(msg.data), f.name)


def iter_raw(bag_dir, topics: Optional[Iterable[str]] = None) -> Iterator[Raw]:
    storage, files, _ = bag_files(bag_dir)
    tp = set(topics) if topics is not None else None
    for f in files:
        it = _iter_mcap(f, tp) if f.suffix == ".mcap" else _iter_sqlite(f, tp)
        yield from it


def topic_table(bag_dir) -> dict:
    """{topic: {type, count}} from the containers themselves (not metadata.yaml)."""
    storage, files, _ = bag_files(bag_dir)
    out = {}
    for f in files:
        if f.suffix == ".mcap":
            from mcap.reader import make_reader
            with open(f, "rb") as fh:
                s = make_reader(fh).get_summary()
                if s is None:
                    continue
                for cid, ch in s.channels.items():
                    sc = s.schemas.get(ch.schema_id)
                    e = out.setdefault(ch.topic, {"type": sc.name if sc else "", "count": 0})
                    e["count"] += (s.statistics.channel_message_counts.get(cid, 0) if s.statistics else 0)
        else:
            con = sqlite3.connect(f"file:{f}?mode=ro&immutable=1", uri=True)
            try:
                for n, t, c in con.execute("select t.name,t.type,count(m.id) from topics t left join messages m on m.topic_id=t.id group by t.id"):
                    e = out.setdefault(n, {"type": t, "count": 0}); e["count"] += int(c)
            finally:
                con.close()
    return out


_CLS = {}


def deserialize(raw: Raw):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    t = raw.msg_type
    if t not in _CLS:
        _CLS[t] = get_message(t)
    return deserialize_message(raw.data, _CLS[t])


def write_mcap_copy(bag_dir, out_file, topics=None, max_per_topic=None):
    """Re-container a (slice of a) bag into MCAP (ros2 profile) — used to test the MCAP path on real payloads."""
    from mcap.writer import Writer
    import collections
    from rosidl_runtime_py.utilities import get_message  # noqa  (ensures ROS env)
    cnt = collections.Counter()
    with open(out_file, "wb") as fh:
        w = Writer(fh); w.start(profile="ros2", library="insight_mapping.p14")
        sch, chs = {}, {}
        for r in iter_raw(bag_dir, topics):
            if max_per_topic and cnt[r.topic] >= max_per_topic:
                continue
            if r.msg_type not in sch:
                sch[r.msg_type] = w.register_schema(name=r.msg_type, encoding="ros2msg", data=b"")
            if r.topic not in chs:
                chs[r.topic] = w.register_channel(topic=r.topic, message_encoding="cdr", schema_id=sch[r.msg_type])
            w.add_message(channel_id=chs[r.topic], log_time=r.bag_ns, publish_time=r.bag_ns, data=r.data, sequence=cnt[r.topic])
            cnt[r.topic] += 1
        w.finish()
    return dict(cnt)
