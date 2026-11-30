"""Storage-agnostic *reader* for rosbag2 bag files: sqlite3 (``*.db3``, the historic format) and MCAP (``*.mcap``).

Design goals
* works WITHOUT ROS and without ``metadata.yaml`` (crashed / kill -9'ed recordings must stay inspectable);
* the sqlite3 queries stay exactly those that bagdb.py always used (see ``_SqliteFile``); bagdb only dispatches on suffix;
* MCAP is parsed by a small pure-python sequential record scanner (MCAP spec 0.x: https://mcap.dev/spec). It does NOT need the
  summary/footer, so a file that was SIGKILLed mid-write is read up to the last complete record/chunk (``truncated=True``).
  Supported chunk compression: none, lz4 (``lz4.frame``, python3-lz4), zstd (only if the ``zstandard`` module is importable;
  otherwise ``BagFormatError``). The recommended recording config is *no compression*.

Public API (all take a ``pathlib.Path`` to ONE storage file):
    storage_files(bag)                -> [Path]  *.db3 and *.mcap in split order
    open_file(path)                   -> reader with .topics(), .iter_messages(head=None), .first_message(topic), .truncated
Message tuple: (topic_name, receive_time_ns, payload_bytes_or_head)  -- ``head`` limits the bytes kept (like SQL substr(data,1,N));
sqlite returns the true ``length(data)`` as 4th element, MCAP the true payload length too.
"""
from __future__ import annotations

import mmap
import sqlite3
import struct
from pathlib import Path
from typing import Iterator

SUFFIXES = (".db3", ".mcap")
MAGIC = b"\x89MCAP0\r\n"


class BagFormatError(Exception):
    pass


def _idx(p: Path) -> int:
    try:
        return int(p.stem.rsplit("_", 1)[1])
    except (IndexError, ValueError):
        return 0


def storage_files(bag: Path) -> list[Path]:
    """All rosbag2 storage files of a bag directory, in split order (bag_0, bag_1, ...)."""
    return sorted([p for p in bag.glob("*") if p.suffix in SUFFIXES], key=lambda p: (_idx(p), p.name))


def open_file(path: Path):
    if path.suffix == ".mcap":
        return McapFile(path)
    return SqliteFile(path)


# ----------------------------------------------------------------------------------------------- sqlite3
class SqliteFile:
    """Thin wrapper; queries are the ones bagdb.py has always used."""
    kind = "sqlite3"
    truncated = False

    def __init__(self, path: Path):
        self.path = path

    def _con(self) -> sqlite3.Connection:
        return sqlite3.connect(f"file:{self.path}?mode=ro", uri=True, timeout=5)

    def topics(self) -> dict[str, dict]:
        out: dict[str, dict] = {}
        con = self._con()
        try:
            cols = [r[1] for r in con.execute("PRAGMA table_info(topics)")]
            q = "name, type, serialization_format" + (", offered_qos_profiles" if "offered_qos_profiles" in cols else "")
            for r in con.execute(f"SELECT {q} FROM topics"):
                out.setdefault(r[0], {"type": r[1], "serialization_format": r[2], "qos": r[3] if len(r) > 3 else ""})
        finally:
            con.close()
        return out

    def iter_messages(self, head: int | None = None) -> Iterator[tuple[str, int, bytes, int]]:
        con = self._con()
        try:
            names = {r[0]: r[1] for r in con.execute("SELECT id, name FROM topics")}
            col = f"substr(data,1,{int(head)})" if head else "data"
            for tid, ts, data, ln in con.execute(f"SELECT topic_id, timestamp, {col}, length(data) FROM messages ORDER BY id"):
                n = names.get(tid)
                if n is not None:
                    yield n, ts, data, ln or 0
        finally:
            con.close()

    def first_message(self, topic: str) -> bytes | None:
        con = self._con()
        try:
            r = con.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name=? "
                            "ORDER BY m.id LIMIT 1", (topic,)).fetchone()
        finally:
            con.close()
        return bytes(r[0]) if r else None

    def messages_of(self, topic_names, limit: int | None = None) -> Iterator[bytes]:
        con = self._con()
        try:
            ids = [r[0] for r in con.execute("SELECT id FROM topics WHERE name IN (%s)" % ",".join("?" * len(topic_names)),
                                             tuple(topic_names))]
            for tid in ids:
                for (data,) in con.execute("SELECT data FROM messages WHERE topic_id=?" + (f" LIMIT {int(limit)}" if limit else ""), (tid,)):
                    yield bytes(data)
        finally:
            con.close()


# ----------------------------------------------------------------------------------------------- MCAP
def _decompress(name: str, raw: bytes, usize: int) -> bytes:
    if name in ("", "none"):
        return raw
    if name == "lz4":
        import lz4.frame
        return lz4.frame.decompress(raw)
    if name == "zstd":
        try:
            import zstandard
        except ImportError as e:                      # pragma: no cover - environment dependent
            raise BagFormatError("zstd-compressed MCAP chunk but the 'zstandard' module is not installed "
                                 "(record with compression None, or use rosbag2_py)") from e
        return zstandard.ZstdDecompressor().decompress(raw, max_output_size=usize)
    raise BagFormatError(f"unknown MCAP chunk compression {name!r}")


class McapFile:
    """Sequential, summary-less MCAP reader (tolerates a missing footer / truncated tail)."""
    kind = "mcap"

    def __init__(self, path: Path):
        self.path = path
        self.truncated = False
        self._topics: dict[str, dict] | None = None

    # -- record iteration -----------------------------------------------------------------------
    def _records(self, buf, start: int, end: int):
        """yield (opcode, body_memoryview) for every COMPLETE record in buf[start:end]; sets self.truncated on a cut record."""
        pos = start
        while pos < end:
            if end - pos < 9:
                self.truncated = True
                return
            op = buf[pos]
            (ln,) = struct.unpack_from("<Q", buf, pos + 1)
            if pos + 9 + ln > end:
                self.truncated = True
                return
            yield op, memoryview(buf)[pos + 9: pos + 9 + ln]
            pos += 9 + ln

    @staticmethod
    def _str(b, pos):
        (n,) = struct.unpack_from("<I", b, pos)
        return bytes(b[pos + 4: pos + 4 + n]).decode("utf-8", "replace"), pos + 4 + n

    def _walk(self):
        """yield ('schema'|'channel'|'message', fields) in file order, descending into chunks."""
        self.truncated = False
        with open(self.path, "rb") as f:
            size = self.path.stat().st_size
            if size < len(MAGIC) or f.read(len(MAGIC)) != MAGIC:
                raise BagFormatError(f"{self.path.name}: not an MCAP file (bad magic)")
            if size == len(MAGIC):
                return
            mm = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
            try:
                yield from self._walk_buf(mm, len(MAGIC), size, top=True)
            finally:
                try:
                    mm.close()
                except BufferError:                            # a consumer still holds a view; the GC releases the map
                    pass

    def _walk_buf(self, buf, start, end, top):
        for op, body in self._records(buf, start, end):
            if op == 0x03:                                     # Schema
                (sid,) = struct.unpack_from("<H", body, 0)
                name, p = self._str(body, 2)
                enc, p = self._str(body, p)
                yield "schema", (sid, name, enc)
            elif op == 0x04:                                   # Channel
                cid, sid = struct.unpack_from("<HH", body, 0)
                topic, p = self._str(body, 4)
                menc, p = self._str(body, p)
                (mlen,) = struct.unpack_from("<I", body, p); p += 4
                meta, q = {}, p
                while q < p + mlen:
                    k, q = self._str(body, q); v, q = self._str(body, q); meta[k] = v
                yield "channel", (cid, sid, topic, menc, meta)
            elif op == 0x05:                                   # Message (top-level, unchunked)
                cid, seq, log_t, pub_t = struct.unpack_from("<HIQQ", body, 0)
                yield "message", (cid, log_t, body[22:])
            elif op == 0x06 and top:                           # Chunk
                _t0, _t1, usize, _crc = struct.unpack_from("<QQQI", body, 0)
                comp, p = self._str(body, 28)
                (rlen,) = struct.unpack_from("<Q", body, p); p += 8
                raw = bytes(body[p: p + rlen])
                try:
                    data = _decompress(comp, raw, usize)
                except BagFormatError:
                    raise
                except Exception:                              # corrupt / cut chunk: stop here, keep what we have
                    self.truncated = True
                    return
                yield from self._walk_buf(data, 0, len(data), top=False)
            elif op == 0x0F and top:                           # DataEnd: summary section follows, not needed
                return

    # -- public API --------------------------------------------------------------------------------
    def _scan_meta(self):
        schemas, chans = {}, {}
        for kind, v in self._walk():
            if kind == "schema":
                schemas[v[0]] = v
            elif kind == "channel":
                chans[v[0]] = v
        return schemas, chans

    def topics(self) -> dict[str, dict]:
        out: dict[str, dict] = {}
        schemas, chans = self._scan_meta()
        for cid, sid, topic, menc, meta in chans.values():
            sch = schemas.get(sid)
            out.setdefault(topic, {"type": sch[1] if sch else "", "serialization_format": menc,
                                   "qos": meta.get("offered_qos_profiles", "")})
        return out

    def iter_messages(self, head: int | None = None) -> Iterator[tuple[str, int, bytes, int]]:
        names: dict[int, str] = {}
        for kind, v in self._walk():
            if kind == "channel":
                names[v[0]] = v[2]
            elif kind == "message":
                n = names.get(v[0])
                if n is not None:
                    d = v[2]
                    yield n, v[1], (bytes(d[:head]) if head else bytes(d)), len(d)

    def first_message(self, topic: str) -> bytes | None:
        for n, _ts, data, _ln in self.iter_messages():
            if n == topic:
                return data
        return None

    def messages_of(self, topic_names, limit: int | None = None) -> Iterator[bytes]:
        seen: dict[str, int] = {}
        for n, _ts, data, _ln in self.iter_messages():
            if n in topic_names and (limit is None or seen.get(n, 0) < limit):
                seen[n] = seen.get(n, 0) + 1
                yield data
