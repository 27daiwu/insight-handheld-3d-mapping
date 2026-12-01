"""Digest of a session for the "数据交付与质量检查" panel. Pure function of files on disk (read-only)."""
from __future__ import annotations

from pathlib import Path

from ..session import BAG, MANIFEST, read_json
from .sessions import DELIVERY, QUALITY, SUMS, cached_json, inspect_cache, verify_cache

LV = {"PASS": 0, "NA": 0, "WARN": 1, "FAIL": 2}


def _worst(levels):
    w = max((LV[l] for l in levels), default=0)
    return {0: "PASS", 1: "WARN", 2: "FAIL"}[w]


def _kv(**kw):
    return [{"k": k, "v": "—" if v is None else str(v)} for k, v in kw.items()]


def build_panel(summ: dict, sdir: Path, primary: Path) -> dict:
    q = cached_json(sdir / QUALITY)
    man = cached_json(sdir / MANIFEST) or {}
    deliv = cached_json(sdir / DELIVERY)
    internal = summ.get("_internal", {})
    findings = [dict(f) for f in (q or {}).get("findings", [])]
    checks: list[dict] = []
    ids = lambda *prefix: [f for f in findings if f["id"].startswith(prefix)]

    # ---- delivery
    ds = summ["delivery"]
    if ds == "complete":
        dl = {"level": "WARN" if summ["quality"] == "warn" else ("FAIL" if summ["quality"] == "fail" else "PASS"),
              "text": f"交付完成 @ {(deliv or {}).get('ended', '')[:19]}（质量 {summ['quality'].upper()}，{(deliv or {}).get('sha256sums_files', '?')} 个文件入清单）"}
    elif ds in ("running", "pending"):
        dl = {"level": "NA", "text": "交付进行中…" if ds == "running" else "等待交付进程启动…"}
    elif ds == "failed":
        dl = {"level": "FAIL", "text": "交付失败" + (f": {deliv.get('error')}" if deliv and deliv.get("error") else "") + "，可手动重试"}
    elif ds == "missing":
        dl = {"level": "FAIL", "text": "交付未生成（delivery.json 缺失），可手动重试"}
    else:
        dl = {"level": "NA", "text": "该会话未进入交付流程（录制未正常结束）"}

    # ---- sha256
    vc = verify_cache(primary, summ["id"])
    sha_d = []
    if summ["sha"] == "none":
        checks.append({"id": "sha256", "title": "SHA256 校验", "level": "NA", "summary": "尚未生成 SHA256SUMS", "details": []})
    else:
        lvl = {"ok": "PASS", "failed": "FAIL", "unverified": "WARN"}[summ["sha"]]
        sha_d = _kv(清单文件=SUMS, 交付时校验=("通过" if deliv and deliv.get("verify_ok") else "未通过/未知") if deliv else "—",
                    最近手动校验=(f"{vc['at'][:19]} {'OK' if vc.get('ok') else 'FAILED'}" if vc else "无"))
        if vc:
            sha_d += _kv(已核对文件数=vc.get("checked"), 不一致=", ".join(vc.get("mismatch") or []) or "无",
                         缺失=", ".join(vc.get("missing") or []) or "无", 清单外文件=", ".join(vc.get("unlisted") or []) or "无")
        checks.append({"id": "sha256", "title": "SHA256 校验", "level": lvl,
                       "summary": {"ok": "全部匹配", "failed": "校验失败", "unverified": "尚未校验（点击「校验 SHA256」）"}[summ["sha"]], "details": sha_d})

    # ---- bag readability
    rd = (q or {}).get("readability")
    bagdir = sdir / BAG
    if rd:
        lvl = "FAIL" if rd.get("sqlite_errors") or (rd.get("ros2_bag_info_rc") not in (0, None)) else ("WARN" if not rd.get("metadata_present") else "PASS")
        checks.append({"id": "bag_readable", "title": "Bag 可读性", "level": lvl,
                       "summary": f"{len(rd.get('db_files', []))} 个 DB3，{rd.get('total_messages', 0)} 条消息，metadata.yaml {'存在' if rd.get('metadata_present') else '缺失'}",
                       "details": _kv(DB3=", ".join(rd.get("db_files", [])), metadata_yaml=rd.get("metadata_present"), sqlite_errors="; ".join(rd.get("sqlite_errors", [])) or "无",
                                      ros2_bag_info_rc=rd.get("ros2_bag_info_rc"))})
    else:
        dbs = sorted(p.name for p in bagdir.glob("*.db3")) if bagdir.is_dir() else []
        meta = (bagdir / "metadata.yaml").exists()
        checks.append({"id": "bag_readable", "title": "Bag 可读性", "level": "FAIL" if not dbs else ("WARN" if not meta else "NA"),
                       "summary": ("没有 DB3 文件" if not dbs else f"{len(dbs)} 个 DB3；metadata.yaml {'存在' if meta else '缺失'}；无质量报告，未做内容扫描"),
                       "details": _kv(DB3=", ".join(dbs) or "无", metadata_yaml=meta, 提示="使用「质量检查」(inspect) 可只读扫描 DB3（输出到独立目录）")})

    # ---- completeness
    comp = (q or {}).get("completeness")
    total_msgs = (rd or {}).get("total_messages")
    if comp:
        roles = comp.get("roles", {})
        miss = comp.get("missing_required", [])
        empty_opt = [r for r, v in roles.items() if not v.get("ok") and not v.get("required")]
        lvl = "FAIL" if miss else ("WARN" if empty_opt or ids("depth_not_recorded") else "PASS")
        checks.append({"id": "topic_completeness", "title": "话题完整性", "level": lvl,
                       "summary": f"{sum(1 for v in roles.values() if v.get('ok'))}/{len(roles)} 个话题有数据" + (f"；必需话题缺失: {', '.join(miss)}" if miss else ""),
                       "details": [{"k": r, "v": f"{v['count_bag']} 条 {'(必需)' if v.get('required') else ''}{'' if v.get('ok') else ' ← 无数据'}"} for r, v in roles.items()]
                       + _kv(depth=str(comp.get("depth")))})
    elif man.get("topics"):
        rows = [(t.get("name") if t.get("role") == "extra" else t.get("role"), int(t.get("count") or 0), t.get("required")) for t in man["topics"]]
        miss = [r for r, c, req in rows if req and c == 0]
        checks.append({"id": "topic_completeness", "title": "话题完整性", "level": "FAIL" if miss else "NA",
                       "summary": (f"必需话题无数据: {', '.join(miss)}" if miss else "无质量报告"),
                       "details": [{"k": r, "v": f"{c} 条{' (必需)' if req else ''}"} for r, c, req in rows]})
    else:
        checks.append({"id": "topic_completeness", "title": "话题完整性", "level": "NA", "summary": "无 manifest / 质量报告", "details": []})

    # ---- rates / loss
    streams = []
    for role, s in ((q or {}).get("streams") or {}).items():
        lv = "PASS"
        f = [x for x in findings if x["id"] in (f"loss_{role}", f"jitter_{role}", f"nonmono_{role}")]
        if f:
            lv = "WARN"
        streams.append({"role": role, "topic": s["topic"], "count": s["count"], "nominal_hz": s.get("nominal_hz"), "delivered_hz": s.get("delivered_hz"),
                        "loss_pct": s.get("count_loss_pct"), "gap_events": s.get("gap_events"), "jitter_ms": s.get("stamp_jitter_ms"), "level": lv,
                        "note": ("已知现象 DEV-DEPTH-RATE：相机侧实际 ≈13.1 Hz" if role == "depth" and lv == "WARN" else None)})
    if streams:
        warn = [s["role"] for s in streams if s["level"] != "PASS"]
        checks.append({"id": "rates_loss", "title": "各话题频率与丢失率", "level": "WARN" if warn else "PASS",
                       "summary": (f"{len(warn)} 个话题有丢失/抖动警告: {', '.join(warn)}" if warn else f"{len(streams)} 个话题均在容限内"),
                       "details": [{"k": s["role"], "v": f"{s['delivered_hz']} Hz / 标称 {s['nominal_hz']}，丢失 {s['loss_pct']}%，间隙事件 {s['gap_events']}"
                                    + (f"（{s['note']}）" if s.get("note") else "")} for s in streams]})
    else:
        checks.append({"id": "rates_loss", "title": "各话题频率与丢失率", "level": "NA", "summary": "无质量报告", "details": []})

    # ---- time sync
    if q:
        sync = q.get("sync") or {}
        sh = q.get("systemic_holes") or {}
        lv = "FAIL" if sh.get("data_loss_events") else ("WARN" if (ids("sync_pair", "host_clock_holes")) else "PASS")
        checks.append({"id": "time_sync", "title": "时间同步", "level": lv,
                       "summary": ("; ".join(f"{k.split('/')[-1]}: 匹配率 {v['match_ratio'] * 100:.2f}%" for k, v in sync.items() if v.get("matched") is not None)[:200] or "无配对数据"),
                       "details": [{"k": k, "v": f"匹配 {v.get('matched')}，未匹配 {v.get('unmatched')}，平均偏差 {v.get('mean_ms')} ms，最大 {v.get('max_abs_ms')} ms"} for k, v in sync.items()]
                       + _kv(多话题同时空洞=sh.get("systemic_events"), 仅接收时间空洞_宿主机时钟=sh.get("recv_only_events"), 真实数据丢失空洞=sh.get("data_loss_events"))})
    else:
        checks.append({"id": "time_sync", "title": "时间同步", "level": "NA", "summary": "无质量报告", "details": []})

    # ---- stereo baseline + calibration
    cal = (q or {}).get("calibration") or {}
    sb = cal.get("stereo_baseline")
    if sb:
        lv = "PASS" if sb.get("consistent_within_1mm") else ("FAIL" if sb.get("consistent_within_1mm") is False else "WARN")
        checks.append({"id": "stereo_baseline", "title": "Stereo baseline", "level": lv,
                       "summary": f"CameraInfo {sb.get('from_camera_info_m')} m / 静态 TF {sb.get('from_tf_static_m')} m",
                       "details": _kv(from_camera_info_m=sb.get("from_camera_info_m"), from_tf_static_m=sb.get("from_tf_static_m"), consistent_within_1mm=sb.get("consistent_within_1mm"))})
    else:
        checks.append({"id": "stereo_baseline", "title": "Stereo baseline", "level": "NA", "summary": "无数据" if not q else "无法计算（缺 CameraInfo/TF）", "details": []})
    cams = cal.get("cameras") or {}
    if cams:
        bad = [f"{r}.{k}" for r, c in cams.items() for k, v in (c.get("checks") or {}).items() if v is False]
        checks.append({"id": "calibration", "title": "Calibration 检查", "level": "FAIL" if bad else "PASS",
                       "summary": (f"失败项: {', '.join(bad)}" if bad else f"{len(cams)} 路 CameraInfo 通过"),
                       "details": [{"k": r, "v": f"{c['width']}x{c['height']} fx={c['fx']:.2f} frame={c['frame_id']} " + " ".join(f"{k}={'✓' if v else ('✗' if v is False else '?')}" for k, v in c['checks'].items())} for r, c in cams.items()]})
    else:
        checks.append({"id": "calibration", "title": "Calibration 检查", "level": "NA" if not q else "FAIL", "summary": "无数据" if not q else "没有记录到 CameraInfo", "details": []})

    # reasons that are not in quality findings
    for r in summ.get("failure_reasons", []):
        findings.append({"level": "FAIL", "id": "console_reason", "msg": r})
    total_bytes = sum(int(s.get("bytes") or 0) for s in ((q or {}).get("streams") or {}).values()) or summ["bag_bytes"]
    return {"delivery": dl, "totals": {"messages": total_msgs, "data_bytes": total_bytes, "bag_bytes": summ["bag_bytes"], "session_bytes": summ["total_bytes"]},
            "checks": checks, "streams": streams, "findings": findings, "overall": _worst(c["level"] for c in checks)}


def recovery_info(summ: dict, sdir: Path) -> dict:
    bag = sdir / BAG
    dbs = sorted(p.name for p in bag.glob("*.db3")) if bag.is_dir() else []
    sid = summ["id"]
    notes = ["原始 DB3 与日志永远保留，控制台不会删除或移动它们。", "「质量检查」只读扫描，结果写入控制台独立目录，不修改会话目录。"]
    if summ["actions"]["repair"]:
        notes += ["「人工恢复」执行 `insight-capture inspect --repair`：用 `ros2 bag reindex` 在 bag/ 下生成 metadata.yaml（DB3 不变）；会话处于「interrupted」时还会改写 manifest.json 为 recovered。",
                  "这是写操作：恢复后会话目录内容会变化，请确认已备份重要数据。"]
    elif summ["state"] == "FAILED" and summ.get("read_only"):
        notes.append("该会话位于只读历史目录，控制台不提供写操作（恢复/重新交付）。")
    return {"repair_available": bool(summ["actions"]["repair"]), "repair_confirm_phrase": f"REPAIR {sid}", "preserved_db3": dbs, "notes": notes}
