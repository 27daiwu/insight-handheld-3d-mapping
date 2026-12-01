"""Dataset export (V1.2): turn ONE delivered (COMPLETE) session into a portable ZIP64 package. Read-only on the session.

Two modes
  full    the whole delivered session tree (original rosbag2 directory `bag/` incl. metadata.yaml, quality_report.json, the ORIGINAL SHA256SUMS and every
          file it lists, contract snapshot) + README.md, quality_report.html, export_manifest.json, SHA256SUMS.export.
          Unzipped, `sha256sum -c SHA256SUMS` passes and `ros2 bag info|play <dir>/bag` works. Stored (no compression): JPEG/PNG/db3 do not compress.
  report  small package without the bag: quality_report.html (offline, no JS, no network), quality_report.json (verbatim), manifest.json (sanitised),
          export_manifest.json, DATA_CONTRACT.md + topics snapshot, README.md and its own SHA256SUMS.

Streaming: files are read in 1 MiB chunks and written to an UNSEEKABLE sink that hashes the finished ZIP on the fly (data descriptors, ZIP64) - memory use
is independent of the bag size; the ZIP's SHA256 is known without a second pass. The ZIP is written to `<name>.part` and renamed when complete;
a failure / cancel removes the part file and never touches the session. Every original file is hashed while it is copied and compared with the session's
SHA256SUMS: a package with a corrupt file is never produced."""
from __future__ import annotations

import hashlib
import html
import json
import os
import shutil
import signal
import time
import uuid
import zipfile
from datetime import datetime, timezone
from pathlib import Path

from .session import read_json

EXPORT_VERSION = "1"
CHUNK = 1 << 20
MIN_FREE_AFTER = 5 * 1024**3          # never fill the disk below the recorder's own safety margin
SUMS, QUALITY, MANIFEST, DELIVERY, BAG, CONTRACT = "SHA256SUMS", "quality_report.json", "manifest.json", "delivery.json", "bag", "contract"
MODES = ("full", "report")
MODE_ZH = {"full": "完整数据包", "report": "质量报告包"}


class ExportError(Exception):
    def __init__(self, message: str, code: str = "export_failed"):
        super().__init__(message)
        self.code = code


class Cancelled(Exception):
    pass


def _utc() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


# ---------------------------------------------------------------------------------------------- planning / checks
def read_sums(sdir: Path) -> dict[str, str]:
    f = sdir / SUMS
    if not f.is_file():
        raise ExportError("会话没有 SHA256SUMS，不能导出（请先完成交付）", "no_sums")
    out = {}
    for line in f.read_text(encoding="utf-8").splitlines():
        if line.strip():
            digest, rel = line.split("  ", 1)
            out[rel] = digest
    return out


def check_exportable(sdir: Path) -> dict:
    """Raises ExportError unless the session is a finished, delivered recording. Returns {quality, manifest, delivery, sums}."""
    man, q, dlv = read_json(sdir / MANIFEST, None), read_json(sdir / QUALITY, None), read_json(sdir / DELIVERY, None)
    if not man or man.get("status") != "complete":
        raise ExportError("仅允许导出状态为「完成」的录制", "not_complete")
    if not q or not dlv or dlv.get("status") != "complete":
        raise ExportError("该录制尚未完成交付（缺少 quality_report.json / delivery.json）", "not_delivered")
    if not (sdir / BAG).is_dir():
        raise ExportError("录制目录中没有 bag/", "no_bag")
    sums = read_sums(sdir)
    ex = sdir / "extras" / SUMS
    if ex.is_file():                                          # extras/ (markers, VIO log, reference, calibration ...) has its own checksum list: carried and verified too
        for line in ex.read_text(encoding="utf-8").splitlines():
            if line.strip():
                digest, rel = line.split("  ", 1)
                sums["extras/" + rel] = digest
    return {"manifest": man, "quality": q, "delivery": dlv, "sums": sums}


def plan_files(sdir: Path, sums: dict[str, str]) -> list[tuple[str, int]]:
    """[(relative posix path, bytes)] of the originals a FULL package carries: everything SHA256SUMS lists + SHA256SUMS + delivery.json."""
    rels = list(sums) + [SUMS] + ([DELIVERY] if (sdir / DELIVERY).is_file() and DELIVERY not in sums else []) + (["extras/" + SUMS] if (sdir / "extras" / SUMS).is_file() else [])
    out = []
    for rel in dict.fromkeys(rels):
        p = sdir / rel
        if rel.startswith("/") or ".." in Path(rel).parts or not p.is_file() or p.is_symlink():
            raise ExportError(f"清单中的文件不可用: {rel}", "bad_file")
        out.append((rel, p.stat().st_size))
    # small files first, the bag last, bag files in split order (bag_0, bag_1, ...)
    out.sort(key=lambda x: (x[0].startswith(BAG + "/") and not x[0].endswith(".yaml"), x[0]))
    return out


def estimate(sdir: Path, mode: str) -> dict:
    info = check_exportable(sdir)
    if mode == "full":
        files = plan_files(sdir, info["sums"])
        total = sum(s for _, s in files) + 400_000
    else:
        total = sum((sdir / r).stat().st_size for r in (QUALITY, MANIFEST) if (sdir / r).is_file()) + 600_000
        files = []
    return {"bytes": total, "files": len(files)}


def check_space(out_dir: Path, need: int) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    free = shutil.disk_usage(out_dir).free
    if free < need * 1.01 + (64 << 20) + MIN_FREE_AFTER:
        raise ExportError(f"磁盘空间不足：导出需要约 {need / 1e9:.2f} GB，当前剩余 {free / 1e9:.2f} GB（导出后须保留至少 {MIN_FREE_AFTER / 1e9:.0f} GB 给录制）", "low_disk")


# ---------------------------------------------------------------------------------------------- zip plumbing
class _HashSink:
    """Unseekable file-like object: hashes and counts every byte written (so zipfile uses ZIP64 data descriptors and we get the ZIP's SHA256 for free).
    Every 128 MiB the written data is forced to disk and dropped from the page cache: a 5 GB export must not fill the host's cache / the cgroup, and the
    disk is written in steady bursts instead of one huge flush that a running Recorder would feel."""
    SYNC_EVERY = 128 << 20

    def __init__(self, f):
        self.f, self.h, self.pos, self._synced = f, hashlib.sha256(), 0, 0

    def write(self, b):
        self.h.update(b)
        self.f.write(b)
        self.pos += len(b)
        if self.pos - self._synced >= self.SYNC_EVERY:
            self.drop_cache()
        return len(b)

    def drop_cache(self):
        try:
            self.f.flush()
            os.fdatasync(self.f.fileno())
            os.posix_fadvise(self.f.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
        except (AttributeError, OSError, ValueError):
            pass
        self._synced = self.pos

    def tell(self):
        return self.pos

    def flush(self):
        self.f.flush()


class Progress:
    def __init__(self, path: Path | None, base: dict):
        self.path, self.base, self.t_last, self.done, self.total = path, dict(base), 0.0, 0, 0
        self.t0 = time.monotonic()

    def update(self, force: bool = False, **kw):
        self.base.update(kw)
        now = time.monotonic()
        if not self.path or (not force and now - self.t_last < 0.5):
            return
        self.t_last = now
        self.base.update(bytes_done=self.done, bytes_total=self.total, elapsed_s=round(now - self.t0, 1), updated_utc=_utc(), rss_peak_mb=_rss_peak_mb())
        tmp = self.path.with_suffix(".tmp")
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_text(json.dumps(self.base, ensure_ascii=False))
            os.replace(tmp, self.path)
        except OSError:
            pass


def _rss_peak_mb() -> float | None:
    try:
        for line in Path("/proc/self/status").read_text().splitlines():
            if line.startswith("VmHWM:"):
                return round(int(line.split()[1]) / 1024, 1)
    except (OSError, ValueError):
        pass
    return None


def _zinfo(arc: str, mtime: float, size: int) -> zipfile.ZipInfo:
    t = time.localtime(max(mtime, 315532800))
    zi = zipfile.ZipInfo(arc, date_time=t[:6])
    zi.compress_type = zipfile.ZIP_STORED
    zi.external_attr = 0o644 << 16
    zi.file_size = size
    return zi


def _add_file(zf: zipfile.ZipFile, src: Path, arc: str, prog: Progress, cancel, expect_sha: str | None = None) -> tuple[str, int]:
    st = src.stat()
    h, n = hashlib.sha256(), 0
    big = st.st_size >= zipfile.ZIP64_LIMIT - (1 << 20)
    with open(src, "rb") as f, zf.open(_zinfo(arc, st.st_mtime, st.st_size), "w", force_zip64=big) as dst:
        try:
            os.posix_fadvise(f.fileno(), 0, 0, os.POSIX_FADV_SEQUENTIAL)
        except (AttributeError, OSError):
            pass
        while True:
            if cancel():
                raise Cancelled()
            b = f.read(CHUNK)
            if not b:
                break
            h.update(b)
            dst.write(b)
            n += len(b)
            prog.done += len(b)
            prog.update(current=arc)
            if n % (64 * CHUNK) == 0:                                    # keep the page cache from filling with the bag we just streamed
                try:
                    os.posix_fadvise(f.fileno(), 0, n, os.POSIX_FADV_DONTNEED)
                except (AttributeError, OSError):
                    pass
    if n != st.st_size:
        raise ExportError(f"{arc} 在导出过程中大小发生变化（{st.st_size} → {n}）", "changed_during_export")
    digest = h.hexdigest()
    if expect_sha and digest != expect_sha:
        raise ExportError(f"{arc} 的 SHA256 与交付清单不一致（原始数据可能已损坏），已中止导出", "sha_mismatch")
    return digest, n


def _add_bytes(zf: zipfile.ZipFile, arc: str, data: bytes, prog: Progress) -> str:
    zf.writestr(_zinfo(arc, time.time(), len(data)), data)
    prog.done += len(data)
    return hashlib.sha256(data).hexdigest()


# ---------------------------------------------------------------------------------------------- content: manifest / readme / html
def sanitize_manifest(man: dict) -> dict:
    """Session manifest without host names, absolute paths, preflight dump and event log (for the report package)."""
    m = {k: man[k] for k in ("schema_version", "session_id", "status", "stop_reason", "depth", "time") if k in man}
    m["tool"] = {k: (man.get("tool") or {}).get(k) for k in ("name", "version")}
    ros = ((man.get("host") or {}).get("ros") or {})
    m["host"] = {"os": (man.get("host") or {}).get("os"), "ros_distro": ros.get("distro"), "ros_domain_id": ros.get("domain_id"), "rmw": ros.get("rmw_effective")}
    cam = dict(man.get("camera") or {})
    m["camera"] = cam
    m["topics"] = man.get("topics", [])
    b = dict(man.get("bag") or {})
    m["bag"] = {k: b.get(k) for k in ("dir", "storage", "compression", "files", "size_bytes", "metadata_present", "recorder_rc")}
    cs = (man.get("contract_snapshot") or {}).get("files") or {}
    m["contract_snapshot"] = {"dir": CONTRACT, "files": {k: {"sha256": v.get("sha256"), "bytes": v.get("bytes")} for k, v in cs.items()}}
    m["sanitized"] = True
    m["sanitized_note"] = "Derived from the session manifest.json: host name, absolute paths, preflight dump and event log removed. Values are unchanged."
    return m


def summary_fields(info: dict, sums_state: dict) -> dict:
    man, q = info["manifest"], info["quality"]
    t, cam, bag = man.get("time") or {}, man.get("camera") or {}, man.get("bag") or {}
    streams = {k: v for k, v in (q.get("streams") or {}).items()} if isinstance(q.get("streams"), dict) else {}
    topics = []
    for tp in man.get("topics", []):
        s = streams.get(tp.get("role")) or {}
        topics.append({"role": tp.get("role"), "topic": tp.get("name"), "type": tp.get("type"), "count": tp.get("count"), "nominal_hz": tp.get("reference_hz"),
                       "delivered_hz": s.get("delivered_hz", tp.get("measured_stamp_rate_hz")), "count_loss_pct": s.get("count_loss_pct"),
                       "est_missing_msgs": tp.get("est_missing_msgs"), "bytes": tp.get("bytes")})
    return {"session_id": man.get("session_id"), "recording_start": t.get("start_utc"), "recording_end": t.get("end_utc"), "duration_s": t.get("duration_s"),
            "firmware_version": cam.get("firmware"), "topic_profile": cam.get("profile"), "ros_domain_id": (((man.get("host") or {}).get("ros") or {}).get("domain_id")),
            "storage": bag.get("storage"), "topics": topics, "bag_size_bytes": bag.get("size_bytes"),
            "message_count": (q.get("readability") or {}).get("total_messages"), "quality_status": q.get("status"), "checksum_status": sums_state}


def build_export_manifest(mode: str, info: dict, sums_state: dict, included: list[dict], skipped: list[str]) -> dict:
    return {"export_version": EXPORT_VERSION, "mode": mode, "created_utc": _utc(), "tool": "insight-capture export", **summary_fields(info, sums_state),
            "included_files": included, "not_included": skipped,
            "note": "No absolute paths, user names or credentials are recorded here. Files copied from the session are byte-identical to the originals."}


def readme_text(mode: str, man_s: dict) -> str:
    sid, st = man_s["session_id"], man_s["quality_status"]
    head = f"# {sid} — {MODE_ZH[mode]}\n\n录制 {man_s['recording_start']} → {man_s['recording_end']}（{man_s['duration_s']} s），固件 {man_s['firmware_version']}，质量结论 **{str(st).upper()}**。\n\n"
    if mode == "full":
        return head + f"""## 内容（目录结构与原始会话一致）
- `bag/`：原始 rosbag2（{man_s['storage']}，含 `metadata.yaml`），未做任何修改或重新压缩
- `quality_report.json` / `quality_report.html`：质量报告（HTML 完全离线，直接用浏览器打开）
- `SHA256SUMS`：交付时生成的原始校验清单（覆盖 bag 与全部会话文件）
- `manifest.json`、`plan.json`、`session.json`、`recorder.log` 等：原始会话文件
- `extras/`（如有）：事件标记 `markers.jsonl`、`camera_status.jsonl`、`vio_status.jsonl`、`reference/reference.yaml`、`derived/calibration.json` 等补充数据，自带 `extras/SHA256SUMS`
- `contract/`：录制时使用的 DATA_CONTRACT.md 与话题配置快照
- `export_manifest.json`、`SHA256SUMS.export`、`README.md`、`quality_report.html`：导出时新增的文件

## 校验与使用
```bash
unzip {sid}_full.zip && cd {sid}
sha256sum -c SHA256SUMS            # 原始数据：应全部 OK
(cd extras && sha256sum -c SHA256SUMS)   # 若存在 extras/：事件标记、VIO 状态、参考数据、标定
sha256sum -c SHA256SUMS.export     # 导出新增文件
ros2 bag info bag
ros2 bag play bag                  # 需 ROS 2 Humble{'；MCAP 存储另需 rosbag2_storage_mcap' if man_s.get('storage') == 'mcap' else ''}
```
ZIP 本身的 SHA256 见同名 `.zip.sha256`（`sha256sum -c <name>.zip.sha256`）。ZIP 为无压缩 ZIP64，请使用支持 ZIP64 的解压工具（Linux `unzip`/`7z`，Windows 资源管理器、7-Zip）。

注意：原始 `manifest.json` / `session.json` 等文件按原样保留（含录制主机上的路径信息），以保证 SHA256SUMS 校验通过；导出新增文件不含绝对路径。
"""
    return head + f"""## 内容
- `quality_report.html`：离线质量报告（无需网络 / ROS 2 / 控制台，浏览器直接打开）
- `quality_report.json`：原始质量报告（逐字节一致）
- `manifest.json`：会话 manifest（已移除主机名、绝对路径、预检与事件日志，其余字段不变）
- `export_manifest.json`：本次导出的摘要
- `DATA_CONTRACT.md`、`topics_*.yaml`：录制时的数据契约与话题配置快照
- `SHA256SUMS`：本包内文件的校验清单（`sha256sum -c SHA256SUMS`）

本包**不含** rosbag2 数据。原始数据校验结论为交付时记录的结果（{man_s['checksum_status'].get('text')}），本包未重新计算 Bag 的哈希。
"""


# ---- offline HTML (no JS, no external resources) ---------------------------------------------------------------------------
_CSS = """body{margin:0;background:#0e1319;color:#d6dde8;font:14px/1.6 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1180px;margin:0 auto;padding:24px 20px 60px}
h1{font-size:22px;margin:0 0 4px;color:#eef3fa}h2{font-size:16px;margin:28px 0 8px;color:#eef3fa;border-bottom:1px solid #27313f;padding-bottom:4px}
.sub{color:#8896aa;font-size:12px}.badge{display:inline-block;padding:2px 12px;border-radius:999px;font-weight:700;letter-spacing:.5px;border:1px solid}
.PASS{background:rgba(63,191,127,.15);color:#6fdca4;border-color:#26704a}.WARN{background:rgba(232,166,58,.15);color:#f3bf63;border-color:#7a5a1d}.FAIL{background:rgba(236,91,100,.16);color:#ff8d95;border-color:#8c2f37}
.UNKNOWN{background:rgba(118,131,154,.16);color:#aab6c8;border-color:#3a475b}
table{border-collapse:collapse;width:100%;background:#151b24;border:1px solid #27313f;border-radius:6px}th,td{padding:6px 10px;border-bottom:1px solid #27313f;text-align:left;vertical-align:top}
th{color:#8896aa;font-size:12px;font-weight:600;background:#1b2330}td.r,th.r{text-align:right;font-variant-numeric:tabular-nums}.mono{font-family:Consolas,"DejaVu Sans Mono",monospace;font-size:12px;overflow-wrap:anywhere}
.kv{display:grid;grid-template-columns:200px 1fr;gap:4px 14px;background:#151b24;border:1px solid #27313f;border-radius:6px;padding:10px 14px}.kv>span:nth-child(odd){color:#8896aa}
.note{background:#1b2330;border-left:3px solid #e8a63a;padding:8px 12px;margin:8px 0;border-radius:0 6px 6px 0}.ok{color:#6fdca4}.bad{color:#ff8d95}.warn{color:#f3bf63}
ul{margin:6px 0;padding-left:20px}small{color:#8896aa}@media print{body{background:#fff;color:#000}}"""


def _e(v) -> str:
    return html.escape("—" if v is None else str(v))


def _f(v, nd=1) -> str:
    return "—" if v is None else (f"{v:.{nd}f}" if isinstance(v, (int, float)) else html.escape(str(v)))


def _bytes(n) -> str:
    if not isinstance(n, (int, float)):
        return "—"
    for u in ("B", "KB", "MB", "GB", "TB"):
        if abs(n) < 1000 or u == "TB":
            return f"{n:.0f} {u}" if u == "B" else f"{n:.2f} {u}"
        n /= 1000.0


def build_html(info: dict, sums_state: dict, mode: str) -> str:
    """Standalone HTML strictly from quality_report.json / manifest.json / delivery.json - nothing is computed or invented here."""
    q, man = info["quality"], info["manifest"]
    s = summary_fields(info, sums_state)
    status = str(q.get("status") or "unknown").upper()
    cls = status if status in ("PASS", "WARN", "FAIL") else "UNKNOWN"
    rows = []
    for tp in s["topics"]:
        loss = tp["count_loss_pct"]
        lc = "" if loss is None else (" warn" if loss and loss > 0.5 else "")
        rows.append(f"<tr><td>{_e(tp['role'])}</td><td class=mono>{_e(tp['topic'])}<br><small>{_e(tp['type'])}</small></td><td class=r>{_e(tp['count'])}</td><td class=r>{_f(tp['nominal_hz'], 0)}</td>"
                    f"<td class=r>{_f(tp['delivered_hz'], 2)}</td><td class='r{lc}'>{_f(loss, 2)}</td><td class=r>{_e(tp['est_missing_msgs'])}</td><td class=r>{_bytes(tp['bytes'])}</td></tr>")
    finds = q.get("findings") or []
    fl = "".join(f"<li><span class='badge {('FAIL' if f.get('level') == 'FAIL' else 'WARN')}'>{_e(f.get('level'))}</span> <span class=mono>{_e(f.get('id'))}</span><br>{_e(f.get('msg'))}</li>" for f in finds) or "<li class=ok>无警告 / 失败项</li>"
    depth = next((t for t in s["topics"] if t["role"] == "depth"), None)
    dnote = ""
    if depth and depth["delivered_hz"] is not None:
        known = any(f.get("id") == "loss_depth" and "known camera-side" in (f.get("msg") or "") for f in finds)
        dnote = (f"<div class=note><b>Depth 实际频率</b>：{_f(depth['delivered_hz'], 2)} Hz（名义 {_f(depth['nominal_hz'], 0)} Hz，计数丢失 {_f(depth['count_loss_pct'], 2)}%）。"
                 + ("质量报告将其标注为<b>已知相机侧现象</b>（DATA_CONTRACT DEV-DEPTH-RATE，非采集故障）。" if known else "") + "</div>")
    sync = q.get("sync") or {}
    sync_rows = "".join(f"<tr><td class=mono>{_e(k)}</td><td class=r>{_e(v.get('matched'))}</td><td class=r>{_e(v.get('unmatched'))}</td><td class=r>{_f(v.get('match_ratio'), 3)}</td><td class=r>{_f(v.get('max_abs_ms'), 3)}</td></tr>" for k, v in sync.items())
    cal = ((q.get("calibration") or {}).get("cameras") or {})
    cal_rows = "".join(f"<tr><td>{_e(k)}</td><td>{_e(v.get('width'))}×{_e(v.get('height'))}</td><td>{_e(v.get('distortion_model'))}</td><td class=r>{_f(v.get('fx'), 2)}</td><td class=r>{_f(v.get('fy'), 2)}</td></tr>" for k, v in cal.items())
    unv = "".join(f"<li class=mono>{_e(u.get('item'))}{(' — ' + _e(u.get('title'))) if u.get('title') else ''}</li>" for u in (q.get("unverified_semantics") or []))
    notes = "".join(f"<li>{_e(n)}</li>" for n in (q.get("notes") or []))
    cs = sums_state
    cs_cls = {"ok": "ok", "failed": "bad"}.get(cs.get("status"), "warn")
    rd = q.get("readability") or {}
    return f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>质量报告 · {_e(s['session_id'])}</title><style>{_CSS}</style></head><body><main>
<h1>质量报告 <span class="badge {cls}">{status}</span></h1>
<div class=sub>{_e(s['session_id'])} · {MODE_ZH[mode]} · 导出于 {_utc()} · 完全离线页面，数据来自 quality_report.json / manifest.json</div>
<h2>1. 采集基本信息</h2>
<div class=kv><span>会话</span><span class=mono>{_e(s['session_id'])}</span><span>录制开始</span><span>{_e(s['recording_start'])}</span><span>录制结束</span><span>{_e(s['recording_end'])}</span>
<span>时长</span><span>{_f(s['duration_s'], 1)} s</span><span>相机固件</span><span>{_e(s['firmware_version'])}</span><span>话题配置</span><span>{_e(s['topic_profile'])}（profile_verified={_e((q.get('device') or {}).get('profile_verified'))}）</span>
<span>ROS_DOMAIN_ID</span><span>{_e(s['ros_domain_id'])}</span><span>存储格式</span><span>{_e(s['storage'])}</span><span>Bag 大小</span><span>{_bytes(s['bag_size_bytes'])}</span>
<span>消息总数</span><span>{_e(s['message_count'])}</span><span>Bag 可读性</span><span>{_e(len(rd.get('db_files') or []))} 个存储文件；metadata.yaml {'存在' if rd.get('metadata_present') else '缺失'}；sqlite 错误 {len(rd.get('sqlite_errors') or [])}</span>
<span>停止原因</span><span>{_e(man.get('stop_reason'))}</span></div>
<h2>2. 质量结论与 SHA256</h2>
<div class=kv><span>质量结论</span><span><span class="badge {cls}">{status}</span></span><span>SHA256 校验</span><span class={cs_cls}>{_e(cs.get('text'))}</span></div>
<h2>3. 各话题消息数量 / 频率 / 丢帧率</h2>
<table><thead><tr><th>角色</th><th>话题</th><th class=r>消息数</th><th class=r>名义 Hz</th><th class=r>实际 Hz</th><th class=r>计数丢失 %</th><th class=r>估计缺失</th><th class=r>数据量</th></tr></thead><tbody>{''.join(rows)}</tbody></table>
<small>实际 Hz 与丢失率按 header 时间戳统计（DATA_CONTRACT RULE 1），不使用主机接收时间。</small>
{dnote}
<h2>4. 警告与失败原因（{len(finds)}）</h2><ul>{fl}</ul>
<h2>5. 双路时间配对</h2>{('<table><thead><tr><th>配对</th><th class=r>匹配</th><th class=r>未匹配</th><th class=r>匹配率</th><th class=r>最大偏差 ms</th></tr></thead><tbody>' + sync_rows + '</tbody></table>') if sync_rows else '<small>无数据</small>'}
<h2>6. 标定（CameraInfo）</h2>{('<table><thead><tr><th>相机</th><th>尺寸</th><th>畸变模型</th><th class=r>fx</th><th class=r>fy</th></tr></thead><tbody>' + cal_rows + '</tbody></table>') if cal_rows else '<small>无数据</small>'}
<h2>7. 尚未验证的语义</h2><ul>{unv or '<li>无</li>'}</ul>
<h2>8. 说明</h2><ul>{notes}</ul>
<div class=sub style="margin-top:30px">tool: {_e((q.get('tool') or {}).get('name'))} {_e((q.get('tool') or {}).get('version'))} · quality_report schema {_e(q.get('schema'))} · generated {_e(q.get('generated_utc'))}</div>
</main></body></html>
"""


# ---------------------------------------------------------------------------------------------- the export itself
def export_session(sdir: Path, mode: str, out_dir: Path, export_id: str, progress_file: Path | None = None, cancel=lambda: False) -> dict:
    if mode not in MODES:
        raise ExportError("未知导出模式", "bad_mode")
    sdir, out_dir = Path(sdir).resolve(), Path(out_dir)
    sid = sdir.name
    prog = Progress(progress_file, {"export_id": export_id, "session": sid, "mode": mode, "phase": "preparing", "started_utc": _utc()})
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    zip_name = f"{sid}_{mode}_{stamp}_{uuid.uuid4().hex[:4]}.zip"
    part, final = out_dir / (zip_name + ".part"), out_dir / zip_name
    try:
        info = check_exportable(sdir)
        est = estimate(sdir, mode)
        prog.total = est["bytes"]
        check_space(out_dir, est["bytes"])
        prog.update(True, phase="packing", file=zip_name)
        top = f"{sid}/" if mode == "full" else f"{sid}_report/"
        included: list[dict] = []
        skipped = sorted(p.relative_to(sdir).as_posix() for p in sdir.rglob("*") if p.is_file() and p.relative_to(sdir).as_posix() not in
                         {r for r, _ in plan_files(sdir, info["sums"])}) if mode == "full" else [BAG + "/ (not part of the report package)"]
        with open(part, "xb") as raw:
            sink = _HashSink(raw)
            with zipfile.ZipFile(sink, "w", zipfile.ZIP_STORED, allowZip64=True) as zf:
                if mode == "full":
                    verified = 0
                    for rel, _size in plan_files(sdir, info["sums"]):
                        digest, n = _add_file(zf, sdir / rel, top + rel, prog, cancel, info["sums"].get(rel))
                        included.append({"path": rel, "bytes": n, "sha256": digest, "origin": "session"})
                        verified += 1 if rel in info["sums"] else 0
                    sums_state = {"status": "ok", "verified_at_export": True, "files_verified": verified, "text": f"导出时已逐文件核对 SHA256SUMS：{verified} 个文件全部一致"}
                    gen: list[tuple[str, bytes]] = []
                    man_s = summary_fields(info, sums_state)
                    gen.append(("README.md", readme_text(mode, man_s).encode()))
                    gen.append(("quality_report.html", build_html(info, sums_state, mode).encode()))
                else:
                    dlv = info["delivery"]
                    ok = dlv.get("verify_ok")
                    sums_state = {"status": "ok" if ok else "failed" if ok is False else "unknown", "verified_at_export": False,
                                  "files_verified": dlv.get("sha256sums_files"),
                                  "text": ("交付时校验通过" if ok else "交付时校验失败" if ok is False else "无校验记录") + f"（{dlv.get('sha256sums_files')} 个文件，交付时间 {dlv.get('ended')}）；本包未包含 Bag，未重新计算"}
                    man_s = summary_fields(info, sums_state)
                    gen = [("README.md", readme_text(mode, man_s).encode()), ("quality_report.html", build_html(info, sums_state, mode).encode()),
                           (QUALITY, (sdir / QUALITY).read_bytes()), (MANIFEST, json.dumps(sanitize_manifest(info["manifest"]), ensure_ascii=False, indent=1).encode())]
                    for f in sorted((sdir / CONTRACT).glob("*")):
                        if f.is_file():
                            gen.append((f.name, f.read_bytes()))
                prog.update(True, phase="finalizing")
                gen_hashes = {}
                for name, data in gen:
                    gen_hashes[name] = _add_bytes(zf, top + name, data, prog)
                    included.append({"path": name, "bytes": len(data), "sha256": gen_hashes[name], "origin": "export"})
                em = build_export_manifest(mode, info, sums_state, included, skipped)
                em_bytes = json.dumps(em, ensure_ascii=False, indent=1).encode()
                gen_hashes["export_manifest.json"] = _add_bytes(zf, top + "export_manifest.json", em_bytes, prog)
                sums_name = "SHA256SUMS.export" if mode == "full" else SUMS
                lines = "".join(f"{h}  {n}\n" for n, h in gen_hashes.items())
                _add_bytes(zf, top + sums_name, lines.encode(), prog)
            sink.drop_cache()
            os.fsync(raw.fileno())
            zip_sha, zip_size = sink.h.hexdigest(), sink.pos
        os.replace(part, final)
        (out_dir / (zip_name + ".sha256")).write_text(f"{zip_sha}  {zip_name}\n")
        res = {"export_id": export_id, "session": sid, "mode": mode, "file": zip_name, "sha256_file": zip_name + ".sha256", "bytes": zip_size, "sha256": zip_sha,
               "files": len(included) + 2, "checksum": sums_state, "quality": man_s["quality_status"], "elapsed_s": round(time.monotonic() - prog.t0, 1),
               "rss_peak_mb": _rss_peak_mb()}
        prog.done = prog.total = zip_size
        prog.update(True, phase="done", **{k: res[k] for k in ("file", "sha256_file", "bytes", "sha256", "files")})
        return res
    except Cancelled:
        _rm(part)
        prog.update(True, phase="cancelled")
        raise
    except BaseException as e:
        _rm(part)
        prog.update(True, phase="failed", error=str(e), code=getattr(e, "code", "export_failed"))
        raise


def _rm(p: Path) -> None:
    try:
        p.unlink()
    except OSError:
        pass


def run_cli(session_dir: Path, mode: str, out_dir: Path, export_id: str, as_json: bool = True) -> int:
    """CLI body: SIGTERM = cancel (cleans the part file, exit 130)."""
    flag = {"stop": False}
    signal.signal(signal.SIGTERM, lambda *_: flag.__setitem__("stop", True))
    try:
        os.nice(10)                                       # never compete with a running Recorder for CPU / IO
    except OSError:
        pass
    try:
        import subprocess
        subprocess.run(["ionice", "-c3", "-p", str(os.getpid())], capture_output=True, timeout=3)
    except Exception:
        pass
    pf = out_dir / ".progress" / f"{export_id}.json"
    pf.parent.mkdir(parents=True, exist_ok=True)
    try:
        r = export_session(session_dir, mode, out_dir, export_id, pf, lambda: flag["stop"])
    except Cancelled:
        print(json.dumps({"export_id": export_id, "cancelled": True}))
        return 130
    except ExportError as e:
        print(json.dumps({"export_id": export_id, "error": str(e), "code": e.code}, ensure_ascii=False))
        return 2
    print(json.dumps(r, ensure_ascii=False, indent=1) if as_json else f"{r['file']} {r['bytes']} bytes sha256={r['sha256']}")
    return 0
