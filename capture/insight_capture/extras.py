"""<session>/extras/ : supplementary data added by the console / the operator DURING or AFTER a recording (event markers, VIO state log, reference measurements,
derived calibration). It lives outside the delivered SHA256SUMS (which is generated once, right after the recording ends) and has its OWN checksum list
`extras/SHA256SUMS`, rewritten atomically after every change and verified by `insight-capture extras --verify`. Original recording files are never touched."""
from __future__ import annotations

import fcntl
import hashlib
import os
from pathlib import Path

EXTRAS = "extras"
SUMS = "SHA256SUMS"


def dir_of(sdir: Path, create: bool = False) -> Path:
    d = Path(sdir) / EXTRAS
    if create:
        d.mkdir(exist_ok=True)
    return d


def _files(d: Path) -> list[Path]:
    return [p for p in sorted(d.rglob("*")) if p.is_file() and not p.is_symlink() and p.name not in (SUMS, ".lock") and not p.name.endswith(".tmp")]


def _sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


class lock:
    def __init__(self, sdir: Path):
        self.path = dir_of(sdir, True) / ".lock"

    def __enter__(self):
        self.fd = os.open(self.path, os.O_CREAT | os.O_RDWR, 0o644)
        fcntl.flock(self.fd, fcntl.LOCK_EX)
        return self

    def __exit__(self, *a):
        fcntl.flock(self.fd, fcntl.LOCK_UN)
        os.close(self.fd)


def refresh_sums(sdir: Path) -> int:
    d = dir_of(sdir, True)
    lines = [f"{_sha(p)}  {p.relative_to(d).as_posix()}" for p in _files(d)]
    tmp = d / (SUMS + ".tmp")
    tmp.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
    os.replace(tmp, d / SUMS)
    return len(lines)


def append_line(sdir: Path, name: str, line: str, refresh: bool = True) -> None:
    with lock(sdir):
        p = dir_of(sdir, True) / name
        p.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(p, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
        try:
            os.write(fd, line.encode() if line.endswith("\n") else (line + "\n").encode())
            os.fsync(fd)
        finally:
            os.close(fd)
        if refresh:
            refresh_sums(sdir)


def write_file(sdir: Path, name: str, data: bytes) -> None:
    with lock(sdir):
        p = dir_of(sdir, True) / name
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_name(p.name + ".tmp")
        tmp.write_bytes(data)
        os.replace(tmp, p)
        refresh_sums(sdir)


def verify(sdir: Path) -> dict:
    d = dir_of(sdir)
    f = d / SUMS
    if not d.is_dir():
        return {"present": False}
    if not f.is_file():
        return {"present": True, "ok": False, "error": "extras/SHA256SUMS missing", "checked": 0, "mismatch": [], "missing": [], "unlisted": []}
    listed, mismatch, missing = {}, [], []
    for line in f.read_text(encoding="utf-8").splitlines():
        if line.strip():
            h, rel = line.split("  ", 1)
            listed[rel] = h
            p = d / rel
            if not p.is_file():
                missing.append(rel)
            elif _sha(p) != h:
                mismatch.append(rel)
    unlisted = [p.relative_to(d).as_posix() for p in _files(d) if p.relative_to(d).as_posix() not in listed]
    return {"present": True, "ok": not mismatch and not missing and not unlisted, "checked": len(listed), "mismatch": mismatch, "missing": missing, "unlisted": unlisted}
