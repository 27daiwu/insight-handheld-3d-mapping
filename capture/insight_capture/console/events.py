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
from . import zh
from .sessions import CONSOLE_DIR, focus_session, summarize

MAX_BYTES = 5_000_000


_KEY_INFO = ("相机已连接", "相机已重新连接", "等待相机连接", "Recorder 已启动", "录制已结束", "会话完成", "数据交付完成", "控制台启动", "控制台退出", "录制请求已受理",
             "预检通过", "预检未通过", "录制未启动", "事件标记", "VIO 状态", "参考数据", "开始导出", "导出完成", "导出失败", "导出已取消")


def is_detail(level: str, src: str, msg: str) -> bool:
    """Log lines the window hides by default ("展开详情" shows them): recovery stage lines, per-topic / per-role diagnostics, periodic progress, job plumbing.
    ERRORs are never detail. Key events (console start/exit, camera connect / loss / recovered, recording start / end, delivery done, quality WARN) stay visible."""
    if level == "ERROR":
        return False
    if msg.startswith(("恢复阶段", "恢复完成汇总", "话题无数据/超时", "磁盘空间已恢复")):
        return True
    if level == "WARN":
        return src == "preflight" and not msg.startswith("预检")
    if src == "console" or msg.startswith(_KEY_INFO):
        return False
    return True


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
            if is_detail(ev["level"], src, ev["msg"]):
                ev["detail"] = True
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


def _json_err(j: dict) -> str:
    """`error` text printed by a failed `export` process (json on its stdout)."""
    out = (j.get("output_tail") or "")
    i, k = out.find("{"), out.rfind("}")
    try:
        return str(json.loads(out[i:k + 1]).get("error") or "")
    except ValueError:
        return ""


def fmt_dur(s) -> str:
    s = int(max(0, s or 0))
    return f"{s // 60:02d}:{s % 60:02d}"


JOB_ZH = {"preflight": "预检", "record": "启动录制", "stop": "停止录制", "deliver": "数据交付", "verify": "SHA256 校验", "inspect": "质量诊断", "repair": "人工恢复", "open": "打开目录", "export": "数据导出"}


class Watcher(threading.Thread):
    """1 Hz tick; compares the previous observation with the current one and logs *transitions only* (one line per fault, one on recovery).
    History is never replayed: a console restart does not re-announce old sessions."""

    def __init__(self, svc):
        super().__init__(daemon=True, name="console-watcher")
        self.svc, self.log = svc, svc.events
        self.stop_ev = threading.Event()
        self.prev: dict = {}
        self.seen_jobs: dict[str, str] = {}
        self.seen_sup_events: set = set()
        self.last_progress = 0.0
        self.hb_bad_since = None
        self.seen_known: set = set()          # known benign preflight hints: printed once per console process
        self.seen_quality: set = set()
        self.cam_candidate = (None, 0)        # (status, consecutive ticks) debounce
        self.cam_ever_connected = False
        self.auto_dir = svc.root / CONSOLE_DIR / "auto"
        self.auto_dir.mkdir(parents=True, exist_ok=True)

    def run(self):
        first = True
        while not self.stop_ev.wait(1.0):
            try:
                self.tick(first)
            except Exception as e:                                # the watcher must never die
                self.log.add("WARN", "console", f"后台监视线程异常（已继续运行）: {e!r}")
            first = False

    # ---------------------------------------------------------------------------------------------
    def tick(self, first: bool):
        svc, log, prev = self.svc, self.log, self.prev
        now = time.monotonic()
        sess = focus_session(svc.roots)
        recording_now = bool(sess and sess["state"] == "RECORDING")
        snap = svc.node.snapshot()
        dev = svc.device(snap, None)
        self.device_tick(dev, first, recording_now)

        for j in svc.jobs.list(30):
            key = j["status"]
            if self.seen_jobs.get(j["id"]) == key:
                continue
            was = self.seen_jobs.get(j["id"])
            self.seen_jobs[j["id"]] = key
            if first and key != "running":
                continue                                           # finished before this console started: history, not news
            if key == "running":
                if was is None and j["kind"] in ("record", "preflight", "deliver", "verify", "inspect", "repair"):
                    log.add("INFO", "job", {"record": "录制请求已受理：先预检再拉起 Recorder…", "preflight": "预检开始…"}.get(j["kind"], f"{JOB_ZH[j['kind']]}开始…"), j.get("session"))
            else:
                self.job_done(j)

        if sess:
            self.session_tick(sess, first, now)
            self.vio_tick(sess, snap, now)
        else:
            prev["sess"] = None
        self.auto_quality_tick(first)

    # ---------------------------------------------------------------------------------------------
    def device_tick(self, dev: dict, first: bool, recording: bool):
        """Camera lines. Discovery is NOT a connection: 'connected' is only logged once valid data flows (status connected/degraded);
        'waiting_for_data' (publishers discovered, no valid message yet) is INFO and is never reported as connected."""
        log, prev = self.log, self.prev
        cam = dev["camera"]
        status = cam["status"]
        n_ok, n_all = cam["topics_ok"], cam["topics_total"]
        bad = sorted(p["role"] for p in cam.get("problems", []))
        now = time.monotonic()
        if first:
            txt = {"connected": f"相机已连接（{n_ok}/{n_all} 个话题已收到有效数据）",
                   "degraded": f"相机部分话题异常（{n_ok}/{n_all} 个话题有有效数据）：" + "、".join(bad),
                   "waiting_for_data": cam.get("stage_text") or "已发现相机话题，等待数据"}.get(status, "等待相机连接（尚未发现相机话题）")
            log.add("INFO", "device", txt + f"；ROS_DOMAIN_ID={dev['ros']['domain_id']}；磁盘剩余 {dev['disk'].get('free_gb', '?')} GB")
            prev["cam"] = status
            self.cam_ever_connected = status in ("connected", "degraded")
            prev["bad_topics"] = bad
            prev["wait_since"] = now if status == "waiting_for_data" else None
        else:
            c, k = self.cam_candidate
            self.cam_candidate = (status, k + 1 if c == status else 1)
            if self.cam_candidate[1] >= 2 and status != prev.get("cam"):            # 2 ticks stable: no spam while the link flaps (the header state itself is not debounced)
                old = prev.get("cam")
                if status == "disconnected":
                    if old in ("connected", "degraded", "waiting_for_data") and (self.cam_ever_connected or old != "waiting_for_data"):
                        log.add("ERROR" if recording else "WARN", "device",
                                ("录制中相机连接中断！" if recording else "相机连接中断：话题消失或不再有数据") + "（拔出 / 断电 / 网络中断）；重新连接后会自动恢复，无需重启控制台")
                    else:
                        log.add("INFO", "device", "等待相机连接（尚未发现相机话题）")
                elif status == "waiting_for_data":
                    log.add("INFO", "device", cam.get("stage_text") or "已发现相机话题，等待数据")
                    prev["wait_since"] = now
                elif status == "connected" and old in ("disconnected", "waiting_for_data", None) and old != "degraded":
                    back = old == "disconnected" and self.cam_ever_connected
                    log.add("INFO", "device", ("相机已重新连接，数据与预览已恢复" if back else "相机已连接，数据流正常") + f"（{n_ok}/{n_all} 个话题已收到有效数据）")
                    self.cam_ever_connected = True
                elif status == "connected":
                    log.add("INFO", "device", "相机话题已全部恢复")
                    self.cam_ever_connected = True
                elif status == "degraded":
                    self.cam_ever_connected = True
                prev["cam"] = status
                if status != "waiting_for_data":
                    prev["wait_since"] = None
                    prev["wait_warned"] = False
            stg = cam.get("stage")
            prev["stage"] = stg
            limit = 45 if stg in ("net", "dds") else 15
            if status == "waiting_for_data" and stg in ("net", "dds", "discovered") and prev.get("wait_since") and now - prev["wait_since"] > limit and not prev.get("wait_warned"):
                prev["wait_warned"] = True
                log.add("WARN", "device", ("网络已恢复，但超过 45 s 仍未发现相机话题：相机可能仍在启动，或 DDS 发现受阻（检查相机电源 / ROS_DOMAIN_ID）" if stg in ("net", "dds") else
                                           "已发现相机话题，但超过 15 s 仍未收到有效数据：请检查相机是否正常出流 / 网络 / QoS"))
            if status == "degraded" and bad != prev.get("bad_topics"):
                log.add("WARN", "device", "话题无数据/超时: " + "、".join(bad))
            prev["bad_topics"] = bad
        self.recovery_tick(dev, status, first)
        dl = dev["disk"].get("level")
        if dl != prev.get("disk") and dl in ("warn", "low"):
            log.add("ERROR" if dl == "low" else "WARN", "device", f"磁盘剩余 {dev['disk']['free_gb']} GB（{'低于安全下限' if dl == 'low' else '偏低'}）")
        elif dl == "ok" and prev.get("disk") in ("warn", "low"):
            log.add("INFO", "device", f"磁盘空间已恢复：剩余 {dev['disk']['free_gb']} GB")
        prev["disk"] = dl
        errs = dev["ros"].get("monitor_errors") or []
        if errs and errs[-1] != prev.get("mon_err"):
            log.add("WARN", "device", "ROS 监控异常: " + errs[-1])
            prev["mon_err"] = errs[-1]

    STAGE_ZH = {"net_up": "已发现网络接口", "participant_ready": "DDS 已重建", "camera_reachable": "相机网络可达", "ros_discovery": "已发现相机话题",
                "first_valid": "已收到首个有效消息", "core_recovered": "核心话题恢复", "preview_recovered": "四路预览恢复"}

    def recovery_tick(self, dev: dict, status: str, first: bool):
        """One INFO line per recovery stage (network -> ROS discovery -> first valid message -> core topics -> preview -> console state), with the
        time since the first stage; the last line is the summary. Episodes come from the monitor node (monotonic clock), never from the browser."""
        rec = dev.get("recovery") or {}
        eps = ([rec["current"]] if rec.get("current") else []) + list(reversed(rec.get("history") or []))
        done = self.prev.setdefault("rec_logged", set())
        for ep in reversed(eps):
            for st in ep["stages"]:
                k = (ep["id"], st["stage"])
                if k in done:
                    continue
                done.add(k)
                if first:
                    continue                                       # history of a previous console run is not news
                self.log.add("INFO", "device", f"恢复阶段：{self.STAGE_ZH.get(st['stage'], st['stage'])}（+{st['t_s']:.1f} s，距上一阶段 {st['dt_s']:.1f} s）"
                             + (f"：{st['detail']}" if st["detail"] else ""))
            names = {x["stage"] for x in ep["stages"]}
            if "preview_recovered" in names and status == "connected" and (ep["id"], "ui") not in done:
                done.add((ep["id"], "ui"))
                if not first:
                    self.log.add("INFO", "device", f"恢复完成汇总：总耗时 {ep['total_s']:.1f} s，各阶段耗时（"
                                 + "；".join(f"{self.STAGE_ZH.get(x['stage'], x['stage'])} +{x['dt_s']:.1f}s" for x in ep["stages"]) + "）")
        if len(done) > 200:
            done.clear()

    # ---------------------------------------------------------------------------------------------
    def _session_for_job(self, j: dict):
        """newest session created by this record job (started after the job)."""
        best = None
        for d, ro in self.svc.roots.dirs():
            if ro:
                continue
            s = summarize(d, ro, self.svc.root)
            if (s.get("started_utc") or "") >= (j.get("started") or "") and (best is None or s["started_utc"] > best["started_utc"]):
                best = s
        return best

    def job_done(self, j: dict):
        log, kind, sid = self.log, j["kind"], j.get("session")
        res = j.get("result") or {}
        name = JOB_ZH.get(kind, kind)
        tail = [l for l in (j.get("output_tail") or "").strip().splitlines() if l.strip()]
        if kind in ("preflight", "record"):
            checks = res.get("checks") or []
            if kind == "record":
                s = self._session_for_job(j)
                sid = s["id"] if s else None
                if s:
                    checks = (read_json(Path(s["path"]) / "preflight.json", {}) or {}).get("checks") or checks
            if not checks:
                checks = zh.parse_preflight_text(j.get("output_tail") or "")
            if checks:
                for lvl, txt in zh.preflight_lines(checks, None, self.seen_known):
                    log.add(lvl, "preflight", txt, sid)
        if kind == "record":
            s = self._session_for_job(j)
            if j["status"] == "ok":
                return                                              # session_tick announces the running recorder
            if s:
                return                                              # recorder died after the session was created: session_tick reports ONE failure line
            why = "预检未通过，未创建会话" if any("REFUSING" in l and "preflight FAIL" in l for l in tail) else (
                "未发现相机或必需话题，未创建会话" if any("camera/required topics missing" in l for l in tail) else "未创建会话")
            log.add("ERROR", "job", f"录制未启动：{why}（{'超时' if j['status'] == 'timeout' else '退出码 ' + str(j.get('rc'))}）", None)
            return
        if kind == "preflight":
            return
        if kind == "export":
            mz = {"full": "完整数据包", "report": "质量报告包"}.get(res.get("mode") or (j.get("params") or {}).get("mode"), "数据包")
            if j["status"] == "ok":
                log.add("INFO", "export", f"导出完成：{mz}（{(res.get('bytes') or 0) / 1e9:.2f} GB，{res.get('elapsed_s')} s，ZIP SHA256 {str(res.get('sha256'))[:12]}…），可在「历史录制 → 导出」下载", sid)
            elif j["status"] == "cancelled":
                log.add("INFO", "export", f"导出已取消：{mz}（临时文件已清理，原始数据未改动）", sid)
            else:
                err = _json_err(j)
                log.add("ERROR", "export", f"导出失败：{mz}" + (f"：{err}" if err else f"（退出码 {j.get('rc')}）") + "；原始数据未改动", sid)
            return
        if j["status"] == "ok":
            extra = ""
            if kind == "verify":
                v = res.get("sha256") or {}
                extra = f"：{v.get('checked')} 个文件全部匹配"
                if v.get("unlisted"):
                    log.add("WARN", "job", f"SHA256 清单外的文件: {', '.join(v['unlisted'])}", sid)
            if kind in ("inspect", "repair"):
                return                                              # reported by the quality summary below
            log.add("INFO", "job", f"{name}完成{extra}（{j.get('duration_s')} s）", sid)
        elif j["status"] == "warn" and kind not in ("inspect", "repair"):
            log.add("WARN", "job", f"{name}结果为警告（退出码 {j.get('rc')}），不是失败", sid)
        elif kind not in ("inspect", "repair") or j["status"] in ("timeout", "error"):
            if kind == "verify":
                v = res.get("sha256") or {}
                why = f"不一致 {v.get('mismatch') or '无'}，缺失 {v.get('missing') or '无'}"
            else:
                why = ""
            log.add("ERROR", "job", f"{name}{'超时' if j['status'] == 'timeout' else '失败'}（退出码 {j.get('rc')}）" + (f"：{why}" if why else "，输出摘要见会话日志"), sid)
        if kind == "stop" and j["status"] != "ok":
            log.add("WARN", "job", "停止命令返回非 0：录制可能以异常状态结束，请查看会话状态", sid)
        if kind in ("inspect", "repair") and res.get("checks") is not None:
            for lvl, txt in zh.inspect_lines(res.get("checks") or [], set()):
                log.add(lvl, "quality", txt, sid)

    # ---------------------------------------------------------------------------------------------
    def session_tick(self, s: dict, first: bool, now: float):
        svc, log, prev = self.svc, self.log, self.prev
        sid, state = s["id"], s["state"]
        key = (sid, state, s["delivery"], s["sha"], s["quality"])
        pk = prev.get("sess")
        live = state in ("RECORDING", "FINALIZING")
        if pk != key:
            if first:
                if live:
                    log.add("INFO", "session", f"检测到进行中的录制 {sid}（{'录制中' if state == 'RECORDING' else '收尾中'}）：控制台已接管显示，录制不受影响", sid)
                elif svc.is_current(s) and state == "FAILED":
                    log.add("WARN", "session", f"会话 {sid} 在控制台停止期间异常结束：{'；'.join(s['failure_reasons'][:2])}", sid)
                # history: silent
            else:
                same = pk and pk[0] == sid
                if not same:
                    log.add("INFO", "session", f"会话 {sid} 已创建", sid)
                if (not same) or pk[1] != state:
                    self.state_msg(s)
                if same and pk[2] != s["delivery"]:
                    self.delivery_msg(s)
                if same and pk[3] != s["sha"] and s["sha"] != "none":
                    # "unverified" = SHA256SUMS exists but is not verified yet (transient while delivery runs): informational, never an error
                    log.add({"ok": "INFO", "failed": "ERROR"}.get(s["sha"], "INFO"), "delivery",
                            {"ok": "SHA256 校验通过", "failed": "SHA256 校验失败：文件与清单不一致"}.get(s["sha"], "SHA256 清单已生成，尚待校验"), sid)
                if same and pk[4] != s["quality"] and s["quality"] != "none":
                    self.quality_msg(s)
            prev["sess"] = key
        # supervisor events: informational ones are covered by the state lines; keep warnings, drop error events duplicated by the failure line
        d = Path(s["path"])
        st = read_json(d / "session.json", {}) or {}
        for ev in (st.get("events") or []):
            k = (sid, ev.get("t"), ev.get("msg"))
            if k in self.seen_sup_events:
                continue
            self.seen_sup_events.add(k)
            if first and not live:
                continue
            msg, lvl = ev.get("msg", ""), ev.get("level")
            if lvl == "warn":
                zhm = ("磁盘剩余空间接近下限" if "approaching minimum" in msg else "Bag 已 15 s 没有增长（发布者停滞？）" if "has not grown" in msg else
                       "Bag 增长已恢复" if "resumed" in msg else None)
                log.add("WARN", "recorder", zhm or "Recorder 警告（详见 recorder.log）", sid)
            elif lvl == "error" and ("low disk" in msg or "free disk" in msg):
                log.add("ERROR", "recorder", "磁盘空间低于下限，录制被中止", sid)
        if state == "RECORDING":
            rec = svc.recording(s) or {}
            hb = rec.get("heartbeat_age_s")
            if now - self.last_progress >= 10:
                self.last_progress = now
                spd, tgt = rec.get("write_bytes_per_s"), rec.get("duration_target_s")
                log.add("WARN" if (hb is not None and hb > 5) else "INFO", "recorder",
                        f"录制中 {fmt_dur(rec.get('elapsed_s'))}" + (f" / {fmt_dur(tgt)}" if tgt else "") + f"  Bag {(rec.get('bag_bytes') or 0) / 1e9:.2f} GB"
                        + (f"  写入 {spd / 1e6:.1f} MB/s" if spd else "") + (f"  心跳 {hb:.1f} s" if hb is not None else ""), sid)
            ok = rec.get("heartbeat_ok")
            # A stale heartbeat is only a fault while the recorder is meant to be running: when the duration is reached or a stop is in
            # flight the supervisor waits for the recorder to flush after SIGINT and stops refreshing it (healthy, can take tens of seconds).
            tgt, el = rec.get("duration_target_s"), rec.get("elapsed_s")
            winding = bool(tgt and el is not None and el >= tgt - 3) or any(j.get("kind") == "stop" for j in svc.jobs.running())
            if ok is False and not winding:
                self.hb_bad_since = self.hb_bad_since or now
                if now - self.hb_bad_since >= 8 and not prev.get("hb_reported"):
                    prev["hb_reported"] = True
                    log.add("ERROR", "recorder", "Recorder 心跳超过 5 s 未更新（supervisor 可能卡住或失联）", sid)
            elif ok is True:
                self.hb_bad_since = None
                if prev.get("hb_reported"):
                    prev["hb_reported"] = False
                    log.add("INFO", "recorder", "Recorder 心跳已恢复", sid)
            elif winding:
                self.hb_bad_since = None
            prev["hb_ok"] = ok
        else:
            prev["hb_ok"] = None
            prev["hb_reported"] = False
            self.hb_bad_since = None
        if live and not s.get("read_only"):
            (self.auto_dir / sid).touch()

    def vio_tick(self, s: dict, snap: dict, now: float):
        """While RECORDING: the VIO state (vendor string, uninterpreted) is logged on every change and sampled every 5 s into extras/vio_status.jsonl with the
        host clock and the newest IMU header stamp. TRACKING / TRACKING_STATIC = fine; any other state is reported once as a WARN (meaning not documented by the vendor)."""
        vio = snap.get("vio") or {}
        prev = self.prev
        if s["state"] != "RECORDING" or s.get("read_only") or not vio.get("state"):
            prev["vio_sid"] = None if s["state"] != "RECORDING" else prev.get("vio_sid")
            return
        state, sid = vio["state"], s["id"]
        if prev.get("vio_sid") != sid:
            prev.update(vio_sid=sid, vio_state=None, vio_last=0.0)
        changed = state != prev.get("vio_state")
        if changed or now - prev.get("vio_last", 0.0) >= 5.0:
            imu = next((t for t in snap.get("topics", []) if t["role"] == "imu"), {})
            from .. import extras
            try:
                extras.append_line(Path(s["path"]), "vio_status.jsonl", json.dumps({"host_wall_ns": time.time_ns(), "host_mono_ns": time.monotonic_ns(), "state": state, "changed": changed,
                                                                                    "state_age_s": vio.get("since_s"), "last_msg_age_s": vio.get("last_msg_age_s"),
                                                                                    "camera_stamp_ns_imu": imu.get("last_stamp_ns")}, ensure_ascii=False))
            except OSError:
                pass
            prev["vio_last"] = now
        if changed:
            old = prev.get("vio_state")
            prev["vio_state"] = state
            ok = state.upper() in ("TRACKING", "TRACKING_STATIC")             # the only two states ever observed on fw 2.1.5 (DATA_CONTRACT); anything else is reported
            if old is None:
                self.log.add("INFO", "vio", f"VIO 状态：{state}（录制期间持续记录）", sid)
            elif ok:
                self.log.add("INFO", "vio", f"VIO 状态：{old} → {state}", sid)
            else:
                self.log.add("WARN", "vio", f"VIO 状态异常：{old} → {state}（可能丢失跟踪；该状态含义未经厂商确认）", sid)

    def state_msg(self, s):
        log, st, sid = self.log, s["state"], s["id"]
        if st == "RECORDING":
            log.add("INFO", "recorder", "Recorder 已启动，录制开始", sid)
        elif st == "FINALIZING":
            log.add("INFO", "session", "录制已结束，正在生成交付文件（质量报告 / SHA256 清单）…", sid)
        elif st == "COMPLETE":
            log.add("INFO", "session", f"会话完成并已交付（质量 {s['quality'].upper()}，SHA256 {'通过' if s['sha'] == 'ok' else s['sha']}）", sid)
        elif st == "FAILED":
            rs = s["failure_reasons"]
            core = [r for r in rs if not r.startswith("无数据话题") and "metadata.yaml" not in r][:2] or rs[:2]
            log.add("ERROR", "session", "录制失败：" + "；".join(core) + "。原始 DB3 与日志已保留，可在「录制详情」查看日志 / 人工恢复", sid)

    def delivery_msg(self, s):
        sid, ds = s["id"], s["delivery"]
        if ds == "running":
            self.log.add("INFO", "delivery", "数据交付进行中…（生成 quality_report.json 与 SHA256SUMS）", sid)
        elif ds == "complete":
            self.log.add("INFO", "delivery", "数据交付完成（基础质量报告、SHA256 清单已生成并校验）", sid)
        elif ds in ("failed", "missing"):
            self.log.add("ERROR", "delivery", "数据交付失败：可在「录制详情」中重试交付", sid)

    def quality_msg(self, s):
        q = read_json(Path(s["path"]) / "quality_report.json", {}) or {}
        for lvl, txt in zh.quality_lines(q.get("findings") or [], s["quality"], self.seen_quality):
            self.log.add(lvl, "quality", txt, s["id"])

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
                self.log.add("INFO", "quality", "自动质量检测已关闭：跳过额外主动诊断（基础质量报告与 SHA256 校验照常生成）", s["id"])
                mk.unlink(missing_ok=True)
                continue
            if not s["_internal"]["has_db3"]:
                self.log.add("WARN", "quality", "没有 DB3 数据，跳过质量诊断", s["id"])
                mk.unlink(missing_ok=True)
                continue
            try:
                svc.inspect({"session": s["id"]})
                self.log.add("INFO", "quality", "自动质量诊断已启动（独立输出目录，不修改会话目录）", s["id"])
                mk.unlink(missing_ok=True)
            except Exception as e:                      # busy / recording elsewhere: retry next tick
                if getattr(e, "code", "") not in ("busy", "recording_in_progress"):
                    self.log.add("ERROR", "quality", f"自动质量诊断无法启动: {e}", s["id"])
                    mk.unlink(missing_ok=True)
