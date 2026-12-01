"""Console service: aggregates device/recorder/session state for the API and runs whitelisted jobs."""
from __future__ import annotations

import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
from datetime import datetime
from pathlib import Path

from .. import camera_api, sysinfo
from ..config import load_profile
from ..monitor.recorder_view import RecorderView
from ..session import BAG, LOG, STATE, active_session, pid_alive, read_json, utc_now, write_json
from . import CONSOLE_VERSION
from .jobs import DEFAULTS, PKG_PARENT, JobError, JobStore, cli_argv, validate_record
from .events import EventLog, Watcher
from ..monitor import camstate
from .panel import build_panel, recovery_info
from .sessions import (parse_utc, LOGS, SID_RE, Roots, console_dir, find_processes, focus_session, inspect_cache, list_sessions, proc_cmdline, public,
                       summarize)

def utc_iso(ts: float) -> str:
    from datetime import datetime, timezone
    return datetime.fromtimestamp(ts, timezone.utc).isoformat(timespec="milliseconds")


def dev_cam_waiting(snap: dict) -> bool:
    return not (snap.get("discovery") or {}).get("found") or not snap.get("topics")


DEPTH_NOTE = "已知现象 DEV-DEPTH-RATE：相机侧 Depth 实际约 13.1 Hz（标称 15 Hz），不是相机故障"


class ConsoleService:
    def __init__(self, node, roots: Roots, profile_path=None):
        self.node, self.roots = node, roots
        self.root = roots.primary
        self.jobs = JobStore(self.root)
        self.view = RecorderView(self.root)
        self.profile = load_profile(profile_path)
        self.min_free = float((self.profile.get("thresholds") or {}).get("min_free_gb", 5.0))
        self._fw: dict = {"t": 0, "v": None}
        self._lock = threading.Lock()
        self.started = time.time()          # console start: only sessions that ended after this are "current" news; older ones are history
        (self.root / ".console").mkdir(parents=True, exist_ok=True)
        self.events = EventLog(self.root)
        self.watcher = None

    def start_watcher(self):
        self.events.add("INFO", "console", f"控制台启动 pid {os.getpid()}，数据根 {self.root}，ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}")
        self.watcher = Watcher(self)
        self.watcher.start()

    def stop_watcher(self):
        if self.watcher:
            self.watcher.stop_ev.set()
        self.events.add("INFO", "console", "控制台退出（录制进程独立运行，不受影响）")

    # -- settings (console-private, persisted) -----------------------------------------------------
    def settings(self) -> dict:
        s = read_json(console_dir(self.root) / "settings.json", {}) or {}
        return {"auto_quality": bool(s.get("auto_quality", True))}

    def set_settings(self, body: dict) -> dict:
        cur = self.settings()
        if "auto_quality" in body:
            if not isinstance(body["auto_quality"], bool):
                raise JobError("auto_quality 必须是 true/false", "bad_request")
            cur["auto_quality"] = body["auto_quality"]
            self.events.add("INFO", "quality", "自动质量检测 " + ("已开启：录制结束后自动执行额外的质量诊断（inspect）" if cur["auto_quality"] else "已关闭：跳过额外主动诊断（交付所需的基础质量报告与 SHA256 校验照常生成）"))
        write_json(console_dir(self.root) / "settings.json", cur)
        return cur

    # -- firmware (camera web API: read-only GET, cached, never blocks the poll) -----------------
    def _firmware(self, sess: dict | None) -> tuple[str | None, str | None]:
        if os.environ.get("INSIGHT_CAMERA_API") != "off" and time.time() - self._fw["t"] > 60 and not self._fw.get("busy"):
            self._fw["busy"] = True

            def work():
                try:
                    s = camera_api.snapshot(os.environ.get("INSIGHT_CAMERA_API") or camera_api.DEFAULT_BASE, 1.5)
                    self._fw["v"] = (s or {}).get("summary", {}).get("firmware") if s else None
                finally:
                    self._fw.update(t=time.time(), busy=False)
            threading.Thread(target=work, daemon=True, name="fw").start()
        if self._fw.get("v"):
            return self._fw["v"], "camera_api"
        lp = read_json(console_dir(self.root) / "last_preflight.json", {}) or {}
        for c in lp.get("checks", []):
            if c.get("id") == "firmware":
                return c.get("title", "").split()[1] if c.get("title", "").startswith("Firmware") else None, "preflight"
        fw = ((read_json(Path(sess["path"]) / "manifest.json", {}) or {}).get("camera") or {}).get("firmware") if sess else None
        return fw, "manifest" if fw else None

    # -- device ------------------------------------------------------------------------------
    def device(self, snap: dict, sess: dict | None) -> dict:
        vio = snap.get("vio") or {}
        topics = []
        for t in snap["topics"]:
            if t["role"] == "vio_status":                          # shown separately (dev["vio"]); not part of the 10 camera topics / connection verdict
                continue
            lvl, note = {"ok": "ok", "slow": "warn", "stale": "fail", "no_data": "fail", "invalid": "fail"}.get(t["status"], "warn"), None
            if t["role"] == "depth" and t["status"] == "slow":
                hz = t.get("delivered_hz") or 0
                note = DEPTH_NOTE if 12.0 <= hz <= 14.6 else "Depth 频率低于标称，请结合预检/相机状态判断"
            if t["role"] == "depth" and t["status"] in ("stale", "no_data", "invalid"):
                lvl, note = "warn", "Depth 无有效图像：相机可能未启用深度流（已发布但没有数据）"
            if t["status"] == "invalid":
                note = f"只收到无效消息（{t.get('invalid_reason')}），不计为数据"
            topics.append({"role": t["role"], "topic": t["topic"], "nominal_hz": t.get("nominal_hz"), "delivered_hz": t.get("delivered_hz"),
                           "recv_rate_hz": t.get("recv_rate_hz"), "count": t["count"], "age_s": t.get("age_s"), "status": t["status"], "level": lvl, "note": note,
                           "stamp_jitter_ms": t.get("stamp_jitter_ms"), "static": bool(t.get("static")), "invalid": t.get("invalid", 0)})
        disc = snap.get("discovery") or {}
        core = [r for r, v in (self.profile.get("roles") or {}).items() if v.get("required")]
        camsnap = snap.get("camera") or {}
        cur_rec = ((snap.get("recovery") or {}).get("current")) or {}
        ev = camstate.evaluate(topics, disc, camsnap.get("state"), core, camsnap.get("since_s"),
                               rec_stages=[x["stage"] for x in cur_rec.get("stages", [])], rec_age_s=cur_rec.get("age_s"), preview=snap.get("preview"))
        if ev["phase"] in ("waiting", "starting"):                      # still starting up: "no data yet" is expected, not a fault (no red rows)
            for t in topics:
                if t["status"] == "no_data" and t["level"] == "fail":
                    t["level"] = "warn"
        cam = {"status": ev["status"], "connected": ev["connected"], "detail": ev["detail"], "phase": ev["phase"], "stage": ev["stage"], "stage_text": ev["stage_text"],
               "core_ok": ev["core_ok"], "core_total": ev["core_total"],
               "problems": [{"role": r, "why": w} for r, w in ev["problems"]]}
        by_role = {t["role"]: t for t in topics}
        core_ok = sum(1 for r in core if by_role.get(r) and by_role[r]["status"] in camstate.OK_STATUS)
        core_state = "ok" if core and core_ok == len(core) else ("fail" if core_ok == 0 else "warn")
        cam["discovery"] = {"found": bool(disc.get("found")), "prefix": disc.get("prefix"), "core_ok": core_ok, "core_total": len(core), "core_state": core_state,
                            "missing": [r for r in core if r not in by_role or by_role[r]["level"] == "fail"],
                            "note": ("ROS 话题发现正常" if disc.get("found") else "未发现相机话题：检查相机电源/网线、ROS_DOMAIN_ID、ROS_LOCALHOST_ONLY")}
        cam["generation"] = snap.get("generation")
        cam.update(prefix=disc.get("prefix"), topics_ok=sum(1 for t in topics if t["status"] in camstate.OK_STATUS), topics_total=len(topics),
                   missing_required=disc.get("missing_required") or [])
        try:
            d = sysinfo.disk_info(self.root)
            lvl = "low" if d["free_gb"] < self.min_free else ("warn" if d["free_gb"] < max(20.0, 2 * self.min_free) else "ok")
            disk = {"path": d["path"], "free_gb": d["free_gb"], "total_gb": d["total_gb"], "min_free_gb": self.min_free, "level": lvl}
        except Exception as e:
            disk = {"error": str(e), "level": "warn"}
        fw, src = self._firmware(sess)
        errs = snap.get("errors") or []
        return {"camera": cam, "ros": {"domain_id": os.environ.get("ROS_DOMAIN_ID", "0"), "localhost_only": os.environ.get("ROS_LOCALHOST_ONLY", "unset"),
                                       "rmw": os.environ.get("RMW_IMPLEMENTATION") or "rmw_fastrtps_cpp (default)", "monitor_ok": not any("ROS unavailable" in e for e in errs),
                                       "monitor_errors": errs[-3:]},
                "firmware": fw, "firmware_source": src, "disk": disk, "topics": topics,
                "recovery": snap.get("recovery"), "net": (snap.get("graph") or {}).get("net"), "vio": vio or None}

    # -- recording block -----------------------------------------------------------------------
    def recording(self, sess: dict | None) -> dict | None:
        if not sess or sess["state"] not in ("RECORDING", "FINALIZING"):
            return None
        d = Path(sess["path"])
        st = read_json(d / STATE, {}) or {}
        plan = read_json(d / "plan.json", {}) or {}
        v = (self.view.status().get("session") or {}) if sess["state"] == "RECORDING" else {}
        if v.get("id") != sess["id"]:
            v = {}
        hb = v.get("heartbeat_age_s")
        child = st.get("child_pid")
        return {"session_id": sess["id"], "path": sess["path"], "name": sess["name"], "status": "recording" if sess["state"] == "RECORDING" else "finalizing",
                "elapsed_s": st.get("elapsed_s"), "duration_target_s": plan.get("duration_s"), "bag_bytes": sess["bag_bytes"],
                "write_bytes_per_s": v.get("write_bytes_per_s"), "heartbeat_age_s": hb, "heartbeat_ok": hb is not None and hb < 5.0,
                "supervisor_alive": sess["_internal"]["supervisor_alive"], "recorder_alive": bool(child and pid_alive(child)),
                "free_gb": st.get("free_gb"), "events": (st.get("events") or [])[-8:]}

    # -- state machine --------------------------------------------------------------------------
    def acked(self) -> set:
        return set((read_json(console_dir(self.root) / "ack.json", {}) or {}).get("sessions", []))

    def is_current(self, sess: dict | None) -> bool:
        """Is this session news for the operator (as opposed to history)? Live sessions always; finished ones only if they ended while this
        console was running (or a supervisor vanished within the last 10 min) and were not acknowledged. A console restart therefore
        never re-announces an old FAILED session."""
        if not sess:
            return False
        if sess["state"] in ("RECORDING", "FINALIZING"):
            return True
        if sess["id"] in self.acked() or sess.get("read_only"):
            return False
        end = parse_utc(sess.get("ended_utc"))
        if end is not None:
            return end >= self.started - 1
        seen = parse_utc(sess.get("last_seen_utc"))
        return sess.get("record_status") == "interrupted" and seen is not None and time.time() - seen < 600

    def state(self) -> dict:
        snap = self.node.snapshot()
        sess = focus_session(self.roots)
        running = [j for j in self.jobs.running() if j["kind"] not in ("open", "export")]
        job = self.jobs.public(running[0]) if running else None
        recording = self.recording(sess)
        detail, state = "空闲", "IDLE"
        if running and running[0]["kind"] in ("preflight", "record") and not recording:
            state, detail = "PREFLIGHT", "预检中…" if running[0]["kind"] == "preflight" else "启动录制：预检并拉起 Recorder…"
        elif sess and sess["state"] == "RECORDING":
            state = "RECORDING"
            rec = recording or {}
            detail = "录制中" + ("" if rec.get("heartbeat_ok", True) else "（Recorder 心跳异常！）")
        elif sess and sess["state"] == "FINALIZING":
            state, detail = "FINALIZING", "录制已结束，正在生成交付文件 / 校验…" if sess["record_status"] == "complete" else "Recorder 正在收尾…"
        else:
            lf = self._launch_failure(sess)
            cur = self.is_current(sess)
            if lf:
                state, detail = "FAILED", lf
            elif cur and sess["state"] == "FAILED":
                state, detail = "FAILED", "；".join(sess["failure_reasons"][:2])
            elif cur and sess["state"] == "COMPLETE":
                state, detail = "COMPLETE", f"会话 {sess['id']} 已完成并交付"
            elif dev_cam_waiting(snap):
                detail = "空闲 · 等待相机连接"
        dev = self.device(snap, sess)
        return {"now": utc_now(), "version": CONSOLE_VERSION, "state": state, "state_detail": detail, "job": job, "device": dev,
                "preview": snap.get("preview"), "recording": recording, "session": public(sess) if sess else None, "session_current": self.is_current(sess),
                "last_preflight": read_json(console_dir(self.root) / "last_preflight.json", None),
                "launch_failure": self._launch_failure(sess), "defaults": DEFAULTS, "settings": self.settings(), "root": str(self.root),
                "history_roots": [str(h) for h in self.roots.history], "pid": os.getpid()}

    def _launch_failure(self, sess) -> str | None:
        """A `record` job that failed before any session existed (preflight refused / camera missing) stays visible until acknowledged or superseded."""
        ack = (read_json(console_dir(self.root) / "ack.json", {}) or {}).get("job_id", "")
        for j in self.jobs.list(10):
            if j["kind"] != "record":
                continue
            if j["status"] == "running":
                return None
            if j["status"] == "ok" or j["id"] <= ack:
                return None
            if (j.get("started") or "") < utc_iso(self.started):
                return None                                           # failed before this console started: history
            if sess and (sess.get("started_utc") or "") > (j.get("started") or ""):
                return None
            tail = (j.get("output_tail") or "").strip().splitlines()
            why = next((l for l in reversed(tail) if "REFUSING" in l or "ERROR" in l or "refus" in l.lower()), tail[-1] if tail else f"rc {j.get('rc')}")
            return f"录制未能启动: {why.strip()[:200]}"
        return None

    # -- sessions ---------------------------------------------------------------------------------
    def sessions(self) -> list[dict]:
        return list_sessions(self.roots)

    def session_detail(self, sid: str) -> dict:
        found = self.roots.find(sid)
        if not found:
            raise JobError("会话不存在", "not_found", 404)
        sdir, ro = found
        summ = summarize(sdir, ro, self.root)
        st = read_json(sdir / STATE, {}) or {}
        files = []
        for p in sorted(sdir.iterdir()):
            if p.is_file():
                files.append({"name": p.name, "size": p.stat().st_size})
        from .. import extras, markers, reference
        ref = reference.read(sdir)
        ex = {"markers": len(markers.read(sdir)), "reference": {"present": bool(ref.get("present")), "ok": ref.get("ok"), "sha256": ref.get("sha256")},
              "checksums": extras.verify(sdir), "files": sorted(p.relative_to(extras.dir_of(sdir)).as_posix() for p in extras.dir_of(sdir).rglob("*") if p.is_file() and p.name not in (".lock",) and not p.name.endswith(".tmp"))
              if extras.dir_of(sdir).is_dir() else []}
        return {"summary": public(summ), "panel": build_panel(summ, sdir, self.root), "events": st.get("events", []), "files": files, "extras": ex,
                "logs": [k for k, f in LOGS.items() if (sdir / f).exists()], "inspect": inspect_cache(self.root, sid), "recovery": recovery_info(summ, sdir)}

    def log_text(self, sid: str, name: str, tail: int) -> str:
        found = self.roots.find(sid)
        if not found or name not in LOGS:
            raise JobError("日志不存在", "not_found", 404)
        p = found[0] / LOGS[name]
        if not p.is_file():
            raise JobError("日志不存在", "not_found", 404)
        tail = max(1, min(int(tail), 5000))
        with open(p, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 400_000))
            data = f.read().decode("utf-8", errors="replace")
        return "\n".join(data.splitlines()[-tail:]) + "\n"

    # -- event markers / reference measurements (P1.6) -------------------------------------------------
    def marker(self, body: dict) -> dict:
        from .. import markers
        sess = focus_session(self.roots)
        if not sess or sess["state"] != "RECORDING" or sess.get("read_only"):
            raise JobError("当前没有进行中的录制，无法添加事件标记", "not_recording", 409)
        sdir = Path(sess["path"])
        snap = self.node.snapshot()
        cam = getattr(self.node, "last_stamps", lambda: {})()
        vio = (snap.get("vio") or {}).get("state")
        el = (read_json(sdir / STATE, {}) or {}).get("elapsed_s")
        rec = markers.add(sdir, (body or {}).get("label"), cam, vio, el)
        ref = cam.get("imu") or next(iter(cam.values()), None)
        self.events.add("INFO", "marker", f"事件标记 #{rec['seq']}「{rec['label']}」" + (f"（录制 {el:.1f} s，相机时间戳 {ref['stamp_ns']} ns）" if ref and el is not None else ""), sess["id"])
        return {"ok": True, "marker": {k: rec[k] for k in ("seq", "label", "host_wall_ns", "elapsed_s", "camera", "vio_state")}}

    def reference_get(self, sid: str) -> dict:
        from .. import markers, reference
        found = self.roots.find(sid)
        if not found:
            raise JobError("会话不存在", "not_found", 404)
        sdir = found[0]
        r = reference.read(sdir)
        seqs = [m["seq"] for m in markers.read(sdir)]
        return {"session": sid, "present": bool(r.get("present")), "text": r.get("text") or reference.template(sid, seqs), "is_template": not r.get("present"), "sha256": r.get("sha256"),
                "ok": r.get("ok"), "errors": r.get("errors", []), "markers": seqs, "read_only": bool(found[1])}

    def reference_save(self, body: dict) -> dict:
        from .. import reference
        sid, sdir, s = self._require_session(body, write=True)
        if s["state"] == "RECORDING":
            raise JobError("录制进行中，录制结束后再录入参考数据", "recording_in_progress", 409)
        text = str((body or {}).get("text") or "")
        errs, warns, _ = reference.validate(text, sid)
        if errs:
            raise JobError("；".join(errs), "invalid_reference", 400)
        r = reference.save(sdir, text)
        self.events.add("INFO", "reference", f"参考数据已保存（SHA256 {r['sha256'][:12]}…）" + (f"，{len(r['warnings'])} 条建议" if r["warnings"] else ""), sid)
        return {"ok": True, **r}

    # -- actions ------------------------------------------------------------------------------------
    def _require_session(self, body: dict, write: bool = False):
        sid = str((body or {}).get("session") or "")
        found = self.roots.find(sid)
        if not found:
            raise JobError("会话不存在", "not_found", 404)
        sdir, ro = found
        if write and ro:
            raise JobError("该会话在只读历史目录中，不允许写操作", "read_only", 409)
        return sid, sdir, summarize(sdir, ro, self.root)

    def preflight(self, body: dict) -> dict:
        full = bool((body or {}).get("full"))
        return self.jobs.public(self.jobs.launch("preflight", argv_kw={"full": full}, timeout_s=150 if full else 90,
                                                  label="insight-capture preflight --json" + (" (含 35 s 时钟检查)" if full else "")))

    def record(self, body: dict) -> dict:
        p = validate_record(body or {})
        free = sysinfo.disk_info(self.root)["free_gb"]
        if free < self.min_free * 2:
            raise JobError(f"磁盘剩余 {free:.1f} GB，低于安全下限 {self.min_free * 2:.0f} GB，拒绝开始录制", "low_disk", 409)
        self.ack({})                                              # a new recording supersedes the previous result
        j = self.jobs.launch("record", argv_kw={"params": p}, params=p, timeout_s=180, label=f"insight-capture record --name {p['name']}" + (f" --duration {p['duration_s']:g}" if p["duration_s"] > 0 else "（手动停止）"))
        return self.jobs.public(j)

    def stop(self, body: dict) -> dict:
        a = active_session(self.root)
        if not a:
            sup = find_processes("_supervise", str(self.root))
            if not sup:
                raise JobError("当前没有进行中的录制", "not_recording", 409)
            raise JobError("检测到 supervisor 进程但会话状态不是 recording（可能正在收尾）", "not_recording", 409)
        return self.jobs.public(self.jobs.launch("stop", session=a.name, session_path=str(a), timeout_s=150, exclusive=False,
                                                  label=f"insight-capture stop {a.name}"))

    def deliver(self, body: dict) -> dict:
        sid, sdir, s = self._require_session(body, write=True)
        if s["record_status"] not in ("complete", "recovered"):
            if not (body or {}).get("confirm_partial"):
                raise JobError("该会话录制未正常结束；如确需生成 quality_report/SHA256SUMS，请带 confirm_partial=true（仅新增文件，不改动 DB3）", "needs_confirm", 409)
        if s["delivery"] == "running":
            raise JobError("交付正在进行", "busy", 409)
        return self.jobs.public(self.jobs.launch("deliver", session=sid, session_path=str(sdir), label=f"insight-capture deliver {sid}"))

    def verify(self, body: dict) -> dict:
        sid, sdir, s = self._require_session(body)
        if not s["_internal"]["has_sums"]:
            raise JobError("该会话没有 SHA256SUMS", "no_sums", 409)
        return self.jobs.public(self.jobs.launch("verify", session=sid, session_path=str(sdir), label=f"insight-capture deliver {sid} --verify"))

    def inspect(self, body: dict) -> dict:
        sid, sdir, s = self._require_session(body)
        return self.jobs.public(self.jobs.launch("inspect", session=sid, session_path=str(sdir), label=f"insight-capture inspect {sid} --diagnose-out <独立目录>"))

    def repair(self, body: dict) -> dict:
        sid, sdir, s = self._require_session(body, write=True)
        phrase = f"REPAIR {sid}"
        if (body or {}).get("confirm") != phrase:
            raise JobError(f"人工恢复是写操作，需要输入确认短语: {phrase}", "needs_confirm", 409)
        if not s["actions"]["repair"]:
            raise JobError("该会话当前不允许恢复（仅限异常结束且尚未交付的会话）", "not_allowed", 409)
        return self.jobs.public(self.jobs.launch("repair", session=sid, session_path=str(sdir), label=f"insight-capture inspect {sid} --repair"))

    # -- export (V1.2): background ZIP64 packages in <root>/.console/exports --------------------------------
    EXPORT_FILE_RE = re.compile(r"^[A-Za-z0-9_.\-]{1,160}\.zip(\.sha256)?$")

    @property
    def export_dir(self) -> Path:
        return console_dir(self.root) / "exports"

    def export_start(self, body: dict) -> dict:
        from .. import export_pkg
        sid, sdir, s = self._require_session(body)
        mode = str((body or {}).get("mode") or "")
        if mode not in export_pkg.MODES:
            raise JobError("导出模式必须是 full（完整数据包）或 report（质量报告包）", "bad_mode")
        if s["state"] != "COMPLETE" or not s["actions"].get("export"):
            raise JobError("仅允许导出状态为「完成」且已交付的录制", "not_complete", 409)
        if any(j["kind"] == "export" for j in self.jobs.running()):
            raise JobError("已有导出任务正在运行，请等待完成或先取消", "busy", 409)
        try:
            est = export_pkg.estimate(sdir, mode)
            export_pkg.check_space(self.export_dir, est["bytes"])
        except export_pkg.ExportError as e:
            raise JobError(str(e), e.code, 409)
        eid = "e" + datetime.now().strftime("%Y%m%dT%H%M%S") + "-" + uuid.uuid4().hex[:4]
        j = self.jobs.launch("export", session=sid, session_path=str(sdir), argv_kw={"mode": mode, "out_dir": str(self.export_dir), "export_id": eid}, exclusive=False,
                             params={"export_id": eid, "mode": mode, "bytes": est["bytes"]}, label=f"insight-capture export {sid} --mode {mode}")
        self.events.add("INFO", "export", f"开始导出{export_pkg.MODE_ZH[mode]}：{s['name']}（约 {est['bytes'] / 1e9:.2f} GB）", sid)
        return self.jobs.public(j)

    def exports(self, session: str | None = None) -> list[dict]:
        """Running / finished / failed exports (newest first): progress files of the export processes + the files on disk."""
        d, out, seen = self.export_dir, [], set()
        running = {(j.get("params") or {}).get("export_id"): j for j in self.jobs.list(60) if j["kind"] == "export"}
        pdir = d / ".progress"
        for pf in sorted(pdir.glob("*.json"), reverse=True)[:60] if pdir.exists() else []:
            p = read_json(pf, None) or {}
            eid = p.get("export_id")
            if not eid or (session and p.get("session") != session):
                continue
            job = running.get(eid)
            phase = p.get("phase")
            if phase in ("preparing", "packing", "finalizing") and (job is None or job.get("status") != "running"):
                phase = "failed"; p["error"] = p.get("error") or "导出进程已退出，未完成"
            seen.add(p.get("file"))
            f = d / p["file"] if p.get("file") else None
            done = phase == "done" and f is not None and f.is_file()
            out.append({"export_id": eid, "job": (job or {}).get("id"), "session": p.get("session"), "mode": p.get("mode"), "phase": phase if not (phase == "done" and not done) else "failed",
                        "bytes_done": p.get("bytes_done", 0), "bytes_total": p.get("bytes_total", 0), "current": p.get("current"), "elapsed_s": p.get("elapsed_s"), "error": p.get("error"),
                        "file": p.get("file") if done else None, "size": f.stat().st_size if done else None, "sha256": p.get("sha256") if done else None,
                        "sha256_file": p.get("sha256_file") if done else None, "started_utc": p.get("started_utc"), "rss_peak_mb": p.get("rss_peak_mb")})
        return out

    def export_cancel(self, body: dict) -> dict:
        eid = str((body or {}).get("export_id") or "")
        for j in self.jobs.list(60):
            if j["kind"] == "export" and (j.get("params") or {}).get("export_id") == eid and j.get("status") == "running":
                pid = j.get("child_pid")
                if pid and pid_alive(int(pid)) and "export" in proc_cmdline(int(pid)):
                    os.kill(int(pid), signal.SIGTERM)                  # the export process removes its .part file itself; the session is never touched
                    self.events.add("INFO", "export", "已请求取消导出（仅清理临时文件，原始数据不受影响）", j.get("session"))
                    return {"ok": True}
        raise JobError("没有找到正在运行的该导出任务", "not_found", 404)

    def export_file(self, name: str) -> Path | None:
        if not self.EXPORT_FILE_RE.match(name or ""):
            return None
        p = self.export_dir / name
        return p if p.is_file() and not p.is_symlink() else None

    def open_dir(self, body: dict) -> dict:
        sid, sdir, _ = self._require_session(body)
        argv = [sys.executable, "-m", "insight_capture", *cli_argv(self.root, "open", session_path=str(sdir))]
        env = {**os.environ, "PYTHONPATH": str(PKG_PARENT) + os.pathsep + os.environ.get("PYTHONPATH", "")}
        try:
            r = subprocess.run(argv, cwd=str(PKG_PARENT), env=env, capture_output=True, text=True, timeout=20, stdin=subprocess.DEVNULL)
        except subprocess.TimeoutExpired:
            return {"ok": False, "path": str(sdir), "error": "打开目录超时"}
        if r.returncode != 0:
            return {"ok": False, "path": str(sdir), "error": (r.stderr or r.stdout).strip()[-200:] or f"rc {r.returncode}"}
        return {"ok": True, "opened": str(sdir)}

    def ack(self, body: dict) -> dict:
        """Dismiss the current FAILED/COMPLETE news (header returns to IDLE). History stays untouched."""
        cur = read_json(console_dir(self.root) / "ack.json", {}) or {}
        sessions = list(cur.get("sessions", []))
        sid = (body or {}).get("session")
        if not sid:
            sess = focus_session(self.roots)
            sid = sess["id"] if sess and sess["state"] not in ("RECORDING", "FINALIZING") else None
        if sid and sid not in sessions:
            sessions.append(sid)
        js = [j for j in self.jobs.list(10) if j["kind"] == "record"]
        write_json(console_dir(self.root) / "ack.json", {"job_id": js[0]["id"] if js else cur.get("job_id", ""), "sessions": sessions[-100:], "at": utc_now()})
        return {"ok": True}
