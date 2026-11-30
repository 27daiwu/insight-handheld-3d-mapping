"""Unified event log + background watcher.

The browser shows ONE log window; every line in it is produced here, from real state (processes, session.json, delivery.json, job records),
so the log is complete even when no browser is open and survives console restarts (<root>/.console/events.jsonl, append-only, rotated).
The watcher also performs the "auto quality inspection" after a recording that this console saw running (persisted markers)."""
from __future__ import annotations

import json
import os
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

from ..session import read_json, utc_now, write_json
from .sessions import CONSOLE_DIR, focus_session, summarize

MAX_BYTES = 5_000_000


class EventLog:
    def __init__(self, root: Path):
        self.dir = Path(root) / CONSOLE_DIR
        self.dir.mkdir(parents=True, exist_ok=True)
        self.path = self.dir / "events.jsonl"
        self._lock = threading.Lock()
        self.seq = self._last_seq()

    def _last_seq(self) -> int:
        try:
            with open(self.path, "rb") as f:
                f.seek(0, 2)
                f.seek(max(0, f.tell() - 8192))
                lines = f.read().decode("utf-8", "replace").splitlines()
            for line in reversed(lines):
                try:
                    return int(json.loads(line)["seq"])
                except (ValueError, KeyError):
                    continue
        except OSError:
            pass
        return 0

    def add(self, level: str, src: str, msg: str, session: str | None = None) -> dict:
        level = level.upper()
        with self._lock:
            self.seq += 1
            ev = {"seq": self.seq, "t": utc_now(), "level": level if level in ("INFO", "WARN", "ERROR") else "INFO", "src": src, "msg": str(msg)[:2000]}
            if session:
                ev["session"] = session
            try:
                if self.path.exists() and self.path.stat().st_size > MAX_BYTES:
                    os.replace(self.path, self.dir / "events.1.jsonl")
                with open(self.path, "a", encoding="utf-8") as f:
                    f.write(json.dumps(ev, ensure_ascii=False) + "\n")
            except OSError:
                pass
        return ev

    def read(self, since: int = 0, limit: int = 100, tail: bool = True) -> list[dict]:
        out: list[dict] = []
        try:
            with open(self.path, "rb") as f:
                size = f.seek(0, 2)
                f.seek(max(0, size - 2_500_000))
                data = f.read().decode("utf-8", "replace").splitlines()
        except OSError:
            return out
        for line in data:
            try:
                ev = json.loads(line)
            except ValueError:
                continue
            if ev.get("seq", 0) > since:
                out.append(ev)
        return out[-limit:] if tail else out[:limit]


def fmt_dur(s) -> str:
    s = int(max(0, s or 0))
    return f"{s // 60:02d}:{s % 60:02d}"


class Watcher(threading.Thread):
    """1 Hz tick; compares the previous observation with the current one and logs transitions."""

    def __init__(self, svc):
        super().__init__(daemon=True, name="console-watcher")
        self.svc, self.log = svc, svc.events
        self.stop_ev = threading.Event()
        self.prev: dict = {}
        self.seen_jobs: dict[str, str] = {}
        self.seen_sup_events: set = set()
        self.last_progress = 0.0
        self.auto_dir = svc.root / CONSOLE_DIR / "auto"
        self.auto_dir.mkdir(parents=True, exist_ok=True)

    def run(self):
        first = True
        while not self.stop_ev.wait(1.0):
            try:
                self.tick(first)
            except Exception as e:                                # the watcher must never die
                self.log.add("WARN", "console", f"watcher 异常: {e!r}")
            first = False

    # ---------------------------------------------------------------------------------------------
    def tick(self, first: bool):
        svc, log, prev = self.svc, self.log, self.prev
        now = time.monotonic()
        # ---- camera / ROS
        snap = svc.node.snapshot()
        dev = svc.device(snap, None)
        cam = dev["camera"]["status"]
        if prev.get("cam") != cam and not (first and cam == "connected"):
            lvl = {"connected": "INFO", "degraded": "WARN", "disconnected": "ERROR"}[cam]
            log.add(lvl, "device", f"相机状态: {cam} — {dev['camera']['detail']}" + (f"（{dev['camera']['topics_ok']}/{dev['camera']['topics_total']} 话题）" if dev["camera"]["topics_total"] else ""))
        elif first:
            log.add("INFO", "device", f"相机状态: {cam}（{dev['camera']['topics_ok']}/{dev['camera']['topics_total']} 话题），ROS_DOMAIN_ID={dev['ros']['domain_id']}，磁盘剩余 {dev['disk'].get('free_gb', '?')} GB")
        prev["cam"] = cam
        bad = sorted(t["role"] for t in dev["topics"] if t["level"] == "fail")
        if bad != prev.get("bad_topics") and not (first and not bad):
            if bad:
                log.add("WARN", "device", "话题无数据/超时: " + ", ".join(bad))
            elif prev.get("bad_topics"):
                log.add("INFO", "device", "话题全部恢复")
        prev["bad_topics"] = bad
        dl = dev["disk"].get("level")
        if dl != prev.get("disk") and dl in ("warn", "low"):
            log.add("ERROR" if dl == "low" else "WARN", "device", f"磁盘剩余 {dev['disk']['free_gb']} GB（{'低于安全下限' if dl == 'low' else '偏低'}）")
        prev["disk"] = dl
        errs = dev["ros"].get("monitor_errors") or []
        if errs and errs[-1] != prev.get("mon_err"):
            log.add("WARN", "device", "监控: " + errs[-1])
            prev["mon_err"] = errs[-1]

        # ---- jobs
        for j in svc.jobs.list(30):
            key = j["status"]
            if self.seen_jobs.get(j["id"]) == key:
                continue
            was = self.seen_jobs.get(j["id"])
            self.seen_jobs[j["id"]] = key
            if first and key != "running":
                continue                                           # old finished jobs from before this console started
            if key == "running":
                if was is None:
                    log.add("INFO", "job", f"开始: {j['cmd_label']}", j.get("session"))
            else:
                self.job_done(j)

        # ---- sessions
        sess = focus_session(svc.roots)
        sid = sess["id"] if sess else None
        if sess:
            self.session_tick(sess, first, now)
        prev["sid"] = sid
        self.auto_quality_tick(first)

    # ---------------------------------------------------------------------------------------------
    def job_done(self, j: dict):
        log, kind, sid = self.log, j["kind"], j.get("session")
        res = j.get("result") or {}
        name = {"preflight": "预检", "record": "启动录制", "stop": "停止录制", "deliver": "数据交付", "verify": "SHA256 校验", "inspect": "质量检测",
                "repair": "人工恢复"}.get(kind, kind)
        tail = [l for l in (j.get("output_tail") or "").strip().splitlines() if l.strip()]
        if kind in ("preflight", "record"):
            lines = self._preflight_lines(j)
            summ = next((l for l in reversed(tail) if l.startswith("summary:")), None)
            if lines or summ:
                log.add("INFO", "preflight", "预检: " + (summ or "").replace("summary: ", ""), sid)
            for lvl, txt in lines:
                log.add("WARN" if lvl == "WARN" else "ERROR", "preflight", txt, sid)
        if j["status"] == "ok":
            extra = ""
            if kind == "verify":
                v = res.get("sha256") or {}
                extra = f"：{v.get('checked')} 个文件全部匹配"
                if v.get("unlisted"):
                    log.add("WARN", "job", f"SHA256 清单外的文件: {', '.join(v['unlisted'])}", sid)
            log.add("INFO", "job", f"{name} 完成{extra}（{j.get('duration_s')} s）", sid)
        elif j["status"] == "warn":
            log.add("WARN", "job", f"{name} 结果 WARN（退出码 {j.get('rc')}）——不是失败", sid)
        else:
            why = ""
            if kind == "record":
                why = next((l for l in reversed(tail) if "REFUSING" in l or "ERROR" in l), tail[-1] if tail else "")
            elif kind == "verify":
                v = res.get("sha256") or {}
                why = f"不一致 {v.get('mismatch')} 缺失 {v.get('missing')}"
            else:
                why = tail[-1] if tail else ""
            log.add("ERROR", "job", f"{name} {'超时' if j['status'] == 'timeout' else '失败'}（rc {j.get('rc')}）: {why[:300]}", sid)
            if len(tail) > 1 and kind not in ("preflight", "record", "inspect", "repair"):
                log.add("ERROR", "job", "输出摘要: " + " | ".join(tail[-4:])[:600], sid)
        if kind in ("inspect", "repair"):
            checks = res.get("checks") or []
            nw = [c for c in checks if c["level"] in ("WARN", "FAIL")]
            log.add("WARN" if nw else "INFO", "quality", f"质量检测（inspect）完成: {len(checks)} 项，{sum(1 for c in nw if c['level'] == 'FAIL')} FAIL / {sum(1 for c in nw if c['level'] == 'WARN')} WARN"
                    "（输出在控制台独立目录，未修改会话目录）", sid)
            for c in nw:
                log.add("ERROR" if c["level"] == "FAIL" else "WARN", "quality", f"{c['level']} {c['title']}" + (f" — {c['detail'].splitlines()[0]}" if c.get("detail") else ""), sid)
        if kind == "stop" and j["status"] != "ok":
            log.add("WARN", "job", "停止命令返回非 0：录制可能以异常状态结束，请查看会话状态", sid)

    def _preflight_lines(self, j: dict) -> list[tuple[str, str]]:
        res = j.get("result") or {}
        out = []
        if res.get("checks"):
            for c in res["checks"]:
                if c["level"] in ("WARN", "FAIL"):
                    out.append((c["level"], f"预检 {c['level']}: {c['title']}" + (f"（{c['detail'].splitlines()[0]}）" if c.get("detail") else "")))
            return out
        text = (j.get("output_tail") or "").splitlines()                                  # record: human-readable report
        for i, l in enumerate(text):
            if l.startswith("[WARN]") or l.startswith("[FAIL]"):
                lvl = "WARN" if l.startswith("[WARN]") else "FAIL"
                det = text[i + 1].strip() if i + 1 < len(text) and text[i + 1].startswith("         ") else ""
                out.append((lvl, f"预检 {lvl}: {l[7:].strip()}" + (f"（{det[:120]}）" if det else "")))
        return out

    # ---------------------------------------------------------------------------------------------
    def session_tick(self, s: dict, first: bool, now: float):
        svc, log, prev = self.svc, self.log, self.prev
        sid, state = s["id"], s["state"]
        key = (sid, state, s["delivery"], s["sha"], s["quality"])
        pk = prev.get("sess")
        if pk != key:
            if first:
                log.add("ERROR" if state == "FAILED" else "INFO", "session", f"当前会话 {sid}: {state}" + ("（控制台已接管显示，录制不受影响）" if state == "RECORDING" else ""), sid)
                if state == "FAILED":
                    for r in s["failure_reasons"]:
                        log.add("ERROR", "session", "失败原因: " + r, sid)
            else:
                if pk is None or pk[0] != sid:
                    log.add("INFO", "session", f"会话 {sid} 已创建", sid)
                if pk and pk[0] == sid and pk[1] != state:
                    self.state_msg(s)
                if pk and pk[0] == sid and pk[2] != s["delivery"]:
                    self.delivery_msg(s)
                if pk and pk[0] == sid and pk[3] != s["sha"] and s["sha"] != "none":
                    log.add("INFO" if s["sha"] == "ok" else "ERROR", "delivery", f"SHA256 校验: {s['sha']}", sid)
                if pk and pk[0] == sid and pk[4] != s["quality"] and s["quality"] != "none":
                    self.quality_msg(s)
            prev["sess"] = key
        # supervisor events (dedup)
        d = Path(s["path"])
        st = read_json(d / "session.json", {}) or {}
        for ev in (st.get("events") or []):
            k = (sid, ev.get("t"), ev.get("msg"))
            if k in self.seen_sup_events:
                continue
            self.seen_sup_events.add(k)
            if first and not s["state"] in ("RECORDING",):
                continue
            msg = ev.get("msg", "")
            if msg.startswith("started: "):
                msg = "Recorder 已启动: ros2 bag record -s sqlite3 …（" + str(len(msg)) + " 字符命令，见 recorder.log）"
            log.add({"warn": "WARN", "error": "ERROR"}.get(ev.get("level"), "INFO"), "recorder", msg, sid)
        # recording progress every 10 s
        if state == "RECORDING":
            if now - self.last_progress >= 10:
                self.last_progress = now
                rec = svc.recording(s) or {}
                hb = rec.get("heartbeat_age_s")
                spd = rec.get("write_bytes_per_s")
                tgt = rec.get("duration_target_s")
                log.add("WARN" if (hb is not None and hb > 5) else "INFO", "recorder",
                        f"录制中 {fmt_dur(rec.get('elapsed_s'))}" + (f" / {fmt_dur(tgt)}" if tgt else "") + f"  Bag {(rec.get('bag_bytes') or 0) / 1e9:.2f} GB"
                        + (f"  写入 {spd / 1e6:.1f} MB/s" if spd else "") + (f"  心跳 {hb:.1f}s" if hb is not None else "") + ("  ⚠ 心跳超时" if hb is not None and hb > 5 else ""), sid)
            hb = (svc.recording(s) or {}).get("heartbeat_ok")
            if prev.get("hb_ok") is True and hb is False:
                log.add("ERROR", "recorder", "Recorder 心跳超过 5 s 未更新（supervisor 可能卡住或失联）", sid)
            prev["hb_ok"] = hb
        else:
            prev["hb_ok"] = None
        # auto-quality marker
        if state in ("RECORDING", "FINALIZING") and not s.get("read_only"):
            (self.auto_dir / sid).touch()

    def state_msg(self, s):
        log, st = self.log, s["state"]
        sid = s["id"]
        if st == "RECORDING":
            log.add("INFO", "session", "录制开始", sid)
        elif st == "FINALIZING":
            log.add("INFO", "session", "录制结束，正在收尾并生成交付文件（manifest / quality_report / SHA256SUMS）…", sid)
        elif st == "COMPLETE":
            log.add("INFO", "session", f"会话完成并已交付（质量 {s['quality'].upper()}，SHA256 {s['sha']}）", sid)
        elif st == "FAILED":
            for r in s["failure_reasons"]:
                log.add("ERROR", "session", "失败: " + r, sid)
            log.add("ERROR", "session", "会话 FAILED。原始 DB3 与日志已保留；可在「历史会话」中查看日志 / 人工恢复。", sid)

    def delivery_msg(self, s):
        sid, ds = s["id"], s["delivery"]
        if ds == "running":
            self.log.add("INFO", "delivery", "交付进行中…（生成 quality_report.json 与 SHA256SUMS）", sid)
        elif ds == "complete":
            self.log.add("INFO", "delivery", "交付完成：quality_report.json / SHA256SUMS / delivery.json 已生成", sid)
        elif ds in ("failed", "missing"):
            self.log.add("ERROR", "delivery", "交付失败，可在「历史会话」中重试交付", sid)

    def quality_msg(self, s):
        q = read_json(Path(s["path"]) / "quality_report.json", {}) or {}
        fl = q.get("findings") or []
        self.log.add({"pass": "INFO", "warn": "WARN", "fail": "ERROR"}.get(s["quality"], "INFO"), "quality",
                     f"质量报告: {s['quality'].upper()}（{len(fl)} 项发现）", s["id"])
        for f in fl[:12]:
            self.log.add("ERROR" if f["level"] == "FAIL" else "WARN", "quality", f"{f['level']} {f['id']}: {f['msg']}", s["id"])
        if len(fl) > 12:
            self.log.add("WARN", "quality", f"……另有 {len(fl) - 12} 项发现，见 quality_report.json", s["id"])

    # ---------------------------------------------------------------------------------------------
    def auto_quality_tick(self, first: bool):
        """Run `inspect` (independent --diagnose-out) once for a session this console saw recording, after it reached a terminal state."""
        svc = self.svc
        for mk in list(self.auto_dir.iterdir()):
            found = svc.roots.find(mk.name)
            if not found:
                mk.unlink(missing_ok=True)
                continue
            s = summarize(found[0], found[1], svc.root)
            if s["state"] in ("RECORDING", "FINALIZING"):
                continue
            if not svc.settings()["auto_quality"]:
                self.log.add("INFO", "quality", "自动质量检测已关闭：跳过主动质量诊断（录制、交付、SHA256 不受影响）", s["id"])
                mk.unlink(missing_ok=True)
                continue
            if not s["_internal"]["has_db3"]:
                self.log.add("WARN", "quality", "没有 DB3 数据，跳过质量检测", s["id"])
                mk.unlink(missing_ok=True)
                continue
            try:
                svc.inspect({"session": s["id"]})
                self.log.add("INFO", "quality", "自动质量检测已启动（inspect，独立输出目录，不修改会话目录）", s["id"])
                mk.unlink(missing_ok=True)
            except Exception as e:                      # busy / recording elsewhere: retry next tick
                if getattr(e, "code", "") not in ("busy", "recording_in_progress"):
                    self.log.add("ERROR", "quality", f"自动质量检测无法启动: {e}", s["id"])
                    mk.unlink(missing_ok=True)
