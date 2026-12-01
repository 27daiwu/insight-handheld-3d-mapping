"""Session discovery and state derivation. READ-ONLY: every value is recomputed from session.json / manifest.json / delivery.json /
quality_report.json / SHA256SUMS and the process table. Nothing is written into a session directory here."""
from __future__ import annotations

import os
import re
import signal
import time
from datetime import datetime, timezone
from pathlib import Path

from ..session import BAG, MANIFEST, PLAN, STATE, bag_size, pid_alive, read_json

DELIVERY, QUALITY, SUMS = "delivery.json", "quality_report.json", "SHA256SUMS"
CONSOLE_DIR = ".console"
SID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.\-]{0,127}$")
FAIL_RECORD = ("stopped_abnormal", "finalize_failed", "interrupted", "recovered")
DELIVERY_GRACE_S = 180          # supervisor starts the detached delivery right after exit: allow this long before calling it missing
DELIVERY_STALL_S = 3600
LOGS = {"recorder": "recorder.log", "supervisor": "supervisor.out", "deliver": "deliver.out"}


def parse_utc(s: str | None) -> float | None:
    try:
        return datetime.fromisoformat(s).timestamp() if s else None
    except (TypeError, ValueError):
        return None


# ------------------------------------------------------------------ process table
def proc_cmdline(pid: int | None) -> str:
    if not pid:
        return ""
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
    except OSError:
        return ""


def supervisor_alive(sdir: Path, st: dict) -> bool:
    """pid alive AND (when the cmdline is readable) really our `_supervise <this dir>` (pid reuse safe)."""
    pid = st.get("supervisor_pid")
    if not pid_alive(pid):
        return False
    cl = proc_cmdline(pid)
    return (not cl) or ("_supervise" in cl and str(sdir) in cl) or ("insight_capture" in cl and "record" in cl)


def find_processes(*needles: str) -> list[int]:
    """pids whose cmdline contains every needle (used to re-discover supervisors / delivery processes after a console restart)."""
    out = []
    me = os.getpid()
    for p in Path("/proc").iterdir():
        if not p.name.isdigit() or int(p.name) == me:
            continue
        cl = proc_cmdline(int(p.name))
        if cl and all(n in cl for n in needles):
            out.append(int(p.name))
    return out


# ------------------------------------------------------------------ roots / listing
class Roots:
    """Primary root (read-write: sessions created here) + optional read-only history roots."""

    def __init__(self, primary: Path, history: list[Path] | None = None):
        self.primary = Path(primary)
        self.history = [Path(h) for h in (history or []) if Path(h).resolve() != self.primary.resolve()]

    def dirs(self) -> list[tuple[Path, bool]]:
        out, seen = [], set()
        for r, ro in [(self.primary, False)] + [(h, True) for h in self.history]:
            try:
                for d in sorted(r.iterdir()):
                    if d.is_dir() and not d.is_symlink() and not d.name.startswith(".") and ((d / STATE).exists() or (d / MANIFEST).exists() or (d / PLAN).exists()):
                        key = d.resolve()
                        if key not in seen:
                            seen.add(key)
                            out.append((d, ro))
            except OSError:
                continue
        return out

    def find(self, sid: str) -> tuple[Path, bool] | None:
        if not SID_RE.match(sid or ""):
            return None
        for r, ro in [(self.primary, False)] + [(h, True) for h in self.history]:
            d = r / sid
            if d.is_dir() and not d.is_symlink() and d.resolve().parent == r.resolve():
                return d, ro
        return None


# ------------------------------------------------------------------ small caches (mtime-keyed)
_cache: dict = {}


def cached_json(p: Path):
    try:
        s = p.stat()
    except OSError:
        return None
    key = (str(p), s.st_mtime_ns, s.st_size)
    hit = _cache.get(str(p))
    if hit and hit[0] == key:
        return hit[1]
    v = read_json(p, None)
    _cache[str(p)] = (key, v)
    if len(_cache) > 2000:
        _cache.clear()
    return v


def console_dir(primary: Path) -> Path:
    return Path(primary) / CONSOLE_DIR


def verify_cache(primary: Path, sid: str) -> dict | None:
    return read_json(console_dir(primary) / "verify" / f"{sid}.json", None)


def inspect_cache(primary: Path, sid: str) -> dict | None:
    return read_json(console_dir(primary) / "inspect" / f"{sid}.json", None)


# ------------------------------------------------------------------ reason texts
def describe_stop_reason(reason: str | None, rc=None) -> str | None:
    if not reason:
        return None
    m = re.match(r"recorder_exited_rc(-?\d+)", reason)
    if m:
        n = int(m.group(1))
        if n < 0:
            try:
                return f"Recorder 异常退出 (rc {n} / {signal.Signals(-n).name})"
            except ValueError:
                return f"Recorder 被信号 {-n} 终止 (rc {n})"
        return f"Recorder 异常退出 (rc {n})"
    if reason == "recorder_crash_sqlite":
        return "Recorder 崩溃 (SIGABRT)：rosbag2 sqlite 写线程收到空负载消息，未捕获 SqliteException（rosbag2 0.15.x 已知缺陷，见 6_sigabrt_investigation.md）"
    if reason == "recorder_abort":
        return "Recorder 崩溃 (SIGABRT)：未捕获的 C++ 异常/断言，见 recorder.log"
    if reason == "recorder_segv":
        return "Recorder 崩溃 (SIGSEGV)"
    return {"low_disk": "磁盘空间不足，录制被中止", "signal": "Supervisor 收到异常信号而终止",
            "user_stop": "用户停止", "duration_reached": "达到设定时长"}.get(reason.split("+")[0], reason) + (
        "（Recorder 未响应 SIGINT，被强制终止）" if reason.endswith("+killed") else "")


def _recorded_roles(man: dict) -> dict[str, int]:
    return {t.get("role"): int(t.get("count") or 0) for t in (man.get("topics") or []) if t.get("role")}


# ------------------------------------------------------------------ summary
def summarize(sdir: Path, read_only: bool = False, primary: Path | None = None, now: float | None = None) -> dict:
    now = now or time.time()
    st = cached_json(sdir / STATE) or {}
    man = cached_json(sdir / MANIFEST) or {}
    plan = cached_json(sdir / PLAN) or {}
    deliv = cached_json(sdir / DELIVERY)
    qual = cached_json(sdir / QUALITY)
    bag = sdir / BAG
    name = sdir.name.split("_", 2)[2] if sdir.name.count("_") >= 2 else sdir.name
    sup_alive = supervisor_alive(sdir, st) if st else False
    raw = st.get("status") or man.get("status") or "unknown"
    reasons: list[str] = []

    # ---- record status (what the recorder side says, corrected by the process table)
    young_new = False                      # session.json not written yet but plan/manifest are fresh: `record` is still starting up (not a failure)
    if not st:
        for nm in (PLAN, MANIFEST):
            try:
                if now - (sdir / nm).stat().st_mtime < 120:
                    young_new = True
            except OSError:
                pass
    if young_new and raw in ("unknown", "recording", "starting", "recording_manifest"):
        rec = "starting"
    elif raw in ("recording", "starting", "finalizing"):
        young = False
        try:
            young = now - (sdir / STATE).stat().st_mtime < 120
        except OSError:
            pass
        rec = raw if (sup_alive or (raw == "starting" and not st.get("supervisor_pid") and young)) else "interrupted"
    elif raw == "recording_manifest":
        rec = "unknown"
    else:
        rec = raw
    if rec == "interrupted":
        reasons.append("Supervisor 失联：进程已不存在，会话未正常结束（崩溃 / 被杀 / 断电）")
    if rec in ("stopped_abnormal", "finalize_failed"):
        reasons.append(describe_stop_reason(st.get("stop_reason") or man.get("stop_reason")) or "录制异常结束")
        fl = st.get("failure") or {}
        if fl.get("early"):
            reasons.append(f"启动期失败：Recorder 在 {fl.get('elapsed_s')} s 内退出")
        if rec == "finalize_failed":
            reasons.append("manifest 收尾失败")
    if rec == "recovered":
        reasons.append("会话经 inspect --repair 人工恢复（原录制未正常结束）")
    ended = rec not in ("recording", "starting", "finalizing")
    has_db3 = bag.is_dir() and any(bag.glob("*.db3"))
    meta_missing = ended and has_db3 and not (bag / "metadata.yaml").exists()
    if meta_missing:
        reasons.append("Bag metadata.yaml 缺失（Bag 未正常关闭；DB3 数据仍可读取）")
    if ended and rec != "unknown" and not has_db3:
        reasons.append("没有 DB3 数据文件")
    if rec in FAIL_RECORD and man.get("topics"):
        rc = _recorded_roles(man)
        empty = [r for r in ("rgb", "stereo_left", "stereo_right", "depth", "imu", "vio") if r in rc and rc[r] == 0]
        if empty:
            reasons.append("无数据话题: " + ", ".join(empty))

    # ---- delivery
    deliv_state = "none"
    ended_ts = parse_utc(st.get("ended_utc") or (man.get("time") or {}).get("end_utc"))
    if deliv:
        ds = deliv.get("status")
        if ds == "running":
            started = parse_utc(deliv.get("started"))
            alive = bool(find_processes("_deliver", str(sdir))) or bool(find_processes("deliver", sdir.name))
            deliv_state = "failed" if (not alive and started and now - started > 120) or (started and now - started > DELIVERY_STALL_S) else "running"
            if deliv_state == "failed":
                reasons.append("交付进程中断或超时（delivery.json 停留在 running）")
        else:
            deliv_state = ds if ds in ("complete", "failed") else "failed"
        if deliv_state == "failed" and ds != "running":
            reasons.append("交付失败" + (f": {deliv.get('error')}" if deliv.get("error") else ("：SHA256 校验未通过" if deliv.get("verify_ok") is False else "")))
    elif rec in ("complete", "recovered"):
        deliv_state = "pending" if (ended_ts and now - ended_ts < DELIVERY_GRACE_S) else "missing"
        if deliv_state == "missing" and rec == "complete":
            reasons.append("交付文件 delivery.json 未生成（交付进程未启动或已失败），可手动重试交付")

    # ---- sha
    has_sums = (sdir / SUMS).exists()
    sha = "none"
    vc = verify_cache(primary, sdir.name) if primary else None
    sums_mtime = (sdir / SUMS).stat().st_mtime if has_sums else 0
    if has_sums:
        sha = "unverified"
        if deliv and deliv.get("verify_ok") is True and deliv.get("status") == "complete":
            sha = "ok"
        elif deliv and deliv.get("verify_ok") is False:
            sha = "failed"
    if vc and has_sums and vc.get("sums_mtime") == sums_mtime and vc.get("at_ts", 0) >= (parse_utc((deliv or {}).get("ended")) or 0):
        sha = "ok" if vc.get("ok") else "failed"
        if not vc.get("ok"):
            reasons.append("SHA256 校验失败: " + ", ".join((vc.get("mismatch") or []) + ["缺失 " + x for x in (vc.get("missing") or [])])[:300])

    quality = (qual or {}).get("status") or "none"
    if quality == "fail":
        ids = [f["id"] for f in (qual.get("findings") or []) if f.get("level") == "FAIL"][:6]
        reasons.append("质量检查 FAIL: " + ", ".join(ids))

    # ---- console state
    if rec in ("recording", "starting"):
        state = "RECORDING"
    elif rec == "finalizing":
        state = "FINALIZING"
    elif rec in FAIL_RECORD or meta_missing and rec != "complete":
        state = "FAILED"
    elif rec == "unknown":
        state = "FAILED"
        reasons.append("没有会话状态文件")
    elif deliv_state in ("pending", "running"):
        state = "FINALIZING"
    elif deliv_state in ("failed", "missing") or sha == "failed" or quality == "fail" or meta_missing:
        state = "FAILED"
    elif deliv_state == "complete":
        state = "COMPLETE"
    else:
        state = "FAILED"
    if state == "FAILED" and not reasons:
        reasons.append("未知原因")

    dur = (man.get("time") or {}).get("duration_s")
    if dur is None and st.get("elapsed_s") is not None:
        dur = st.get("elapsed_s")
    started_utc = st.get("started_utc") or (man.get("time") or {}).get("start_utc")
    total_bytes = bag_size(bag)
    try:                                   # cheap: top level + contract/ (the bag directory is summed above)
        for p in list(sdir.iterdir()) + list((sdir / "contract").glob("*")):
            if p.is_file():
                total_bytes += p.stat().st_size
    except OSError:
        pass
    sess_ro = read_only
    can_write = not sess_ro and state != "RECORDING"
    return {
        "id": sdir.name, "path": str(sdir), "name": name, "started_utc": started_utc, "state": state, "record_status": rec,
        "stop_reason": st.get("stop_reason") or man.get("stop_reason"), "duration_s": dur, "bag_bytes": bag_size(bag), "total_bytes": total_bytes,
        "quality": quality, "delivery": deliv_state, "sha": sha, "failure_reasons": reasons if state == "FAILED" else [],
        "read_only": sess_ro, "duration_target_s": plan.get("duration_s"),
        "ended_utc": st.get("ended_utc") or (man.get("time") or {}).get("end_utc"), "last_seen_utc": st.get("heartbeat_utc") or started_utc,
        "actions": {
            "deliver": can_write and rec in ("complete", "recovered") and deliv_state in ("failed", "missing", "complete", "none"),
            "verify": not sess_ro and state != "RECORDING" and has_sums,
            "inspect": state != "RECORDING" and has_db3,
            "repair": can_write and rec in ("stopped_abnormal", "finalize_failed", "interrupted") and has_db3 and not has_sums,
            "export": state == "COMPLETE" and deliv_state == "complete" and has_sums and has_db3 and not meta_missing,
            "open": True,
        },
        "_internal": {"meta_missing": meta_missing, "has_db3": has_db3, "supervisor_alive": sup_alive, "has_sums": has_sums},
    }


def public(s: dict) -> dict:
    return {k: v for k, v in s.items() if not k.startswith("_")}


def list_sessions(roots: Roots, limit: int = 200) -> list[dict]:
    rows = [summarize(d, ro, roots.primary) for d, ro in roots.dirs()]
    rows.sort(key=lambda s: (s.get("started_utc") or "", s["id"]), reverse=True)
    return [public(r) for r in rows[:limit]]


def focus_session(roots: Roots) -> dict | None:
    """The session the header state machine follows: an alive one, else the newest."""
    best, best_key = None, None
    for d, ro in roots.dirs():
        if ro:                                        # history roots never drive the live state machine
            continue
        s = summarize(d, ro, roots.primary)
        key = (s["state"] in ("RECORDING", "FINALIZING"), s.get("started_utc") or "", s["id"])
        if best_key is None or key > best_key:
            best, best_key = s, key
    return best
