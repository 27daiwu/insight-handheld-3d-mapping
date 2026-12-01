"""Chinese, condensed rendering of preflight/inspect check lists for the unified log (pure functions, no I/O).

Rules: a summary line + one line per *actionable* WARN/FAIL; known/benign hints are folded into a single INFO line that is
printed once per console process; nothing English from the CLI reaches the log (unknown ids get a generic Chinese line)."""
from __future__ import annotations

import re

# benign / known hints: id -> short Chinese label.  (Depth rate is only "known" while it is in the documented 12–14.6 Hz band.)
KNOWN = {
    "usb": "WSL2 无 USB 直通（相机经网络接入，属正常）",
    "profile_unverified": "话题配置尚未在原生 Ubuntu 上完整验证（不影响采集）",
    "clock_domain": "设备时间戳为相机开机相对时钟（非主机时钟，已知，使用 header 时间戳判断丢帧）",
    "tf": "TF 中 world 与相机坐标系未连通（已知）",
    "host_clock": "主机时钟存在跳变（WSL2 已知现象，数据不丢）",
    "ros2_daemon": None,
}
_HZ = re.compile(r"([\d.]+) Hz delivered|, ([\d.]+) Hz")


def _hz(title: str) -> float | None:
    m = _HZ.search(title or "")
    if not m:
        return None
    try:
        return float(m.group(1) or m.group(2))
    except ValueError:
        return None


def _role(cid: str) -> str:
    for p in ("rate_", "topic_", "missing_", "caminfo_"):
        if cid.startswith(p):
            return cid[len(p):]
    return cid


def translate(c: dict) -> tuple[str, str | None, bool]:
    """-> (level, chinese text or None to drop, known_benign)."""
    lvl, cid, title, detail = c.get("level"), c.get("id", ""), c.get("title", ""), (c.get("detail") or "")
    if cid in KNOWN and KNOWN[cid]:
        return lvl, KNOWN[cid], True
    if cid == "rate_depth" and lvl == "WARN":
        hz = _hz(title)
        if hz is not None and 12.0 <= hz <= 14.6:
            return lvl, f"Depth 实际约 {hz:.1f} Hz（标称 15 Hz，已知相机侧现象，非故障）", True
    if cid.startswith("rate_"):
        r = _role(cid)
        if "no messages" in title:
            return lvl, f"{r} 在探测窗口内没有收到数据", False
        hz = _hz(title)
        return lvl, f"{r} 频率异常" + (f"：送达 {hz:.1f} Hz" if hz else "") + ("，存在丢帧/间隔空洞" if "gap" in detail else ""), False
    if cid.startswith("missing_"):
        return lvl, f"缺少必需角色 {_role(cid)}", False
    if cid.startswith("topic_") and lvl == "FAIL":
        return lvl, f"话题 {_role(cid)} 没有发布者", False
    if cid.startswith("caminfo_") and lvl == "WARN":
        return lvl, f"CameraInfo {_role(cid)} 校验有问题", False
    return_map = {
        "camera_found": "未发现相机话题（相机未连接 / ROS_DOMAIN_ID 不一致 / 网络不通）",
        "disk": "磁盘剩余空间不足（低于安全下限）",
        "disk_budget": "磁盘预算不足（按当前数据率剩余空间偏小）",
        "ros_distro": "ROS 版本不是 Humble",
        "rmw": "RMW 不是 Fast DDS（项目基线）",
        "rosbag2": "rosbag2 或其 sqlite3/mcap 存储插件不可用",
        "rclpy": "无法启动 rclpy",
        "domain_mismatch": "相机发布的 ROS_DOMAIN_ID 与当前 shell 不一致",
        "firmware_mismatch": "命令行指定的固件版本与相机 API 报告的不一致",
        "depth": "Depth 流未启用或没有发布者（将不录制 Depth）",
        "os": "操作系统不是 Ubuntu 22.04",
    }
    if cid == "firmware":
        if "unknown" in title:
            return lvl, "固件版本未知（相机 Web API 不可达，将按基线 2.1.5 配置记录）", False
        return lvl, "固件版本与基线配置不同，话题配置可能不匹配", False
    if cid in return_map:
        return lvl, return_map[cid], False
    if lvl in ("WARN", "FAIL"):
        return lvl, f"预检项 {cid} 报告 {lvl}（详见会话目录 preflight.json）", False
    return lvl, None, False


def preflight_lines(checks: list[dict], counts: dict | None = None, seen_known: set | None = None) -> list[tuple[str, str]]:
    """Condensed log lines for one preflight: summary, actionable issues, one folded 'known' line (only the first time)."""
    seen_known = seen_known if seen_known is not None else set()
    n = {"PASS": 0, "INFO": 0, "WARN": 0, "FAIL": 0}
    for c in checks:
        n[c["level"]] = n.get(c["level"], 0) + 1
    actionable, known = [], []
    for c in checks:
        if c["level"] not in ("WARN", "FAIL"):
            continue
        lvl, txt, benign = translate(c)
        if not txt:
            continue
        (known if benign else actionable).append((lvl, txt, c["id"]))
    nf = sum(1 for x in actionable if x[0] == "FAIL")
    nw = len(actionable) - nf
    verdict = "未通过" if nf else ("通过（有提示）" if (nw or known) else "通过")
    out = [("ERROR" if nf else ("WARN" if nw else "INFO"),
            f"预检{verdict}：{n['PASS']} 项正常" + (f"，{nf} 项失败" if nf else "") + (f"，{nw} 项需关注" if nw else "") + (f"，{len(known)} 项已知提示" if known else ""))]
    for lvl, txt, _ in actionable:
        out.append(("ERROR" if lvl == "FAIL" else "WARN", txt))
    fresh = [k for k in known if k[2] not in seen_known]
    if fresh:
        out.append(("INFO", "已知提示（本次运行只显示一次）：" + "；".join(k[1] for k in fresh)))
        seen_known.update(k[2] for k in fresh)
    return out


def parse_preflight_text(text: str) -> list[dict]:
    """Rebuild a checks list from the human-readable report that `record` prints ([ OK ]/[WARN]/[FAIL] + indented detail).
    ids are recovered from the title patterns; used only when the session's preflight.json does not exist (preflight refused)."""
    out, cur = [], None
    for line in text.splitlines():
        m = re.match(r"^\[(\s*OK\s*|WARN|FAIL|INFO)\]\s+(.*)$", line)
        if m:
            lv = {"OK": "PASS"}.get(m.group(1).strip(), m.group(1).strip())
            title = m.group(2)
            cur = {"level": lv, "id": _guess_id(title), "title": title, "detail": ""}
            out.append(cur)
        elif cur is not None and line.startswith("         "):
            cur["detail"] += line.strip() + "\n"
    return out


def _guess_id(title: str) -> str:
    t = title
    if t.startswith("USB:"):
        return "usb"
    if t.startswith("Topic profile"):          # "Topic profile is not verified…" / "Topic profile insight9-v2.1.5 is not fully verified…"
        return "profile_unverified"
    if t.startswith("Device header stamps"):
        return "clock_domain"
    if t.startswith("TF:") or t.startswith("No TF"):
        return "tf"
    if t.startswith("Firmware"):
        return "firmware"
    if t.startswith("Depth"):
        return "depth"
    if t.startswith("No Insight camera"):
        return "camera_found"
    if t.startswith("Disk free"):
        return "disk"
    if t.startswith("Data rate"):
        return "disk_budget"
    if t.startswith("Host wall clock") or t.startswith("Host clock"):
        return "host_clock"
    m = re.match(r"^([a-z_]+): (no messages|\d+ msgs)", t)
    if m:
        return "rate_" + m.group(1)
    m = re.match(r"^Required role '(\w+)'", t)
    if m:
        return "missing_" + m.group(1)
    return "other"


# ---------------------------------------------------------------------------------------------- quality report / inspect
_PCT = re.compile(r"([\d.]+)%")


def _tail_topic(msg: str) -> str:
    m = re.match(r"^(\S+?):", msg or "")
    return m.group(1).rsplit("/", 2)[-2] + "/" + m.group(1).rsplit("/", 1)[-1] if m and "/" in m.group(1) else (m.group(1) if m else "")


def finding_zh(f: dict) -> tuple[str, str, bool]:
    """quality_report finding -> (level, chinese, benign)."""
    lvl, i, msg = f.get("level", "WARN"), f.get("id", ""), f.get("msg", "")
    pct = _PCT.search(msg)
    if i.startswith("missing_"):
        return lvl, f"必需话题 {i[8:]} 没有数据", False
    if i == "loss_depth":
        return lvl, f"Depth 丢失约 {pct.group(1) if pct else '?'}%（已知相机侧现象 DEV-DEPTH-RATE，非故障）", True
    if i.startswith("loss_"):
        r = i[5:] if i != "loss_extra" else _tail_topic(msg)
        return lvl, f"{r} 丢失 {pct.group(1) if pct else '?'}%（相对标称频率）", False
    if i.startswith("jitter_"):
        return lvl, "JITTER:" + (i[7:] if i != "jitter_extra" else _tail_topic(msg)), True
    if i.startswith("nonmono_"):
        return lvl, f"{i[8:]} 的 header 时间戳非单调", False
    return {
        "systemic_loss": (lvl, "多个话题同时出现数据空洞，数据真实丢失", False),
        "host_clock_holes": (lvl, "主机时钟跳变造成接收时间空洞（header 连续，数据未丢）", True),
        "sync_pair": (lvl, "双路时间配对匹配率偏低", False),
        "depth_not_recorded": (lvl, "Depth 未录制（相机未启用深度流）", False),
        "bag_unreadable": (lvl, "Bag 无法读取", False),
        "metadata_missing": (lvl, "Bag 缺少 metadata.yaml（未正常关闭）", False),
        "session_not_complete": (lvl, "会话未正常结束", False),
        "ros2_bag_info": (lvl, "ros2 bag info 执行失败", False),
        "contract_snapshot_late": (lvl, "数据契约快照在交付时才生成（非录制开始时）", True),
        "baseline_mismatch": (lvl, "双目基线与 TF 不一致", False),
        "baseline_no_tf": (lvl, "缺少双目之间的静态 TF，无法交叉校验基线", False),
        "calibration_missing": (lvl, "没有记录到 CameraInfo（标定缺失）", False),
    }.get(i, (lvl, f"质量项 {i}: 见 quality_report.json", False))


def quality_lines(findings: list[dict], status: str, seen: set | None = None) -> list[tuple[str, str]]:
    seen = seen if seen is not None else set()
    act, known, jit = [], [], []
    for f in findings:
        lvl, t, benign = finding_zh(f)
        if t.startswith("JITTER:"):
            jit.append(t[7:]); continue
        (known if benign else act).append((lvl, t))
    nf = sum(1 for l, _ in act if l == "FAIL")
    lines = [("ERROR" if status == "fail" else ("WARN" if status == "warn" and (act or jit) else "INFO"),
              f"质量报告：{ {'pass': '通过', 'warn': '有警告', 'fail': '未通过'}.get(status, status) }"
              + (f"（{nf} 项失败，{len(act) - nf} 项警告）" if act else "") + ("" if act or not (known or jit) else "，仅有已知/轻微提示"))]
    for lvl, t in act:
        if t not in seen:
            seen.add(t); lines.append(("ERROR" if lvl == "FAIL" else "WARN", t))
    if jit:
        t = f"{len(jit)} 个话题时间间隔不规则但计数完整（{', '.join(jit[:4])}{'…' if len(jit) > 4 else ''}）"
        if t not in seen:
            seen.add(t); lines.append(("INFO", t))
    for lvl, t in known:
        if t not in seen:
            seen.add(t); lines.append(("INFO", t))
    return lines


def inspect_lines(checks: list[dict], seen: set | None = None) -> list[tuple[str, str]]:
    seen = seen if seen is not None else set()
    n = {"WARN": 0, "FAIL": 0}
    known = 0
    items: list[tuple[str, str]] = []
    for c in checks:
        lvl, cid, title = c.get("level"), c.get("id", ""), c.get("title", "")
        if lvl not in ("WARN", "FAIL"):
            continue
        benign = False
        if cid.startswith("data_"):
            r = cid[5:]
            if "NO data" in title:
                t = f"{r} 在 Bag 中没有数据"
            elif r == "depth" and (_hz(title) or 0) and 12.0 <= _hz(title) <= 14.6:
                t = f"Depth 丢失约 {100 * (1 - _hz(title) / 15.0):.1f}%（已知相机侧现象 DEV-DEPTH-RATE，非故障）"
                benign = True
            else:
                t = f"{r} 频率/丢帧警告"
        elif cid == "diag":
            m = re.search(r"loss ([\d.]+)%", title)
            t = ("时间连续性：存在丢失 " + m.group(1) + "%（见 diagnostics.json）") if m else (
                "主机时钟跳变造成接收时间空洞（数据未丢）" if "RECEIVE-TIME" in title else "时间连续性/同步诊断有提示（见 diagnostics.json）")
        elif cid in KNOWN and KNOWN[cid]:
            t = KNOWN[cid]
            benign = True
        else:
            t = {"metadata": "Bag 缺少 metadata.yaml", "manifest_fw": "manifest 缺少固件版本", "depth": "Depth 未录制", "state": "会话状态不是 complete",
                 "ros2_bag_info": "ros2 bag info 失败", "db_errors": "读取 Bag 时出现 sqlite 错误", "bag": "没有找到 DB3 数据文件",
                 "unplanned": "Bag 中存在计划外话题", "alignment": "核心话题起止时间相差较大"}.get(cid, f"检查项 {cid} 有提示")
        if benign:
            known += 1                      # known camera-side phenomena are INFO only (never raise WARN/ERROR)
        else:
            n[lvl] += 1
        if t not in seen:
            seen.add(t); items.append(("INFO" if benign else ("ERROR" if lvl == "FAIL" else "WARN"), t))
    out = [("ERROR" if n["FAIL"] else ("WARN" if n["WARN"] else "INFO"),
            f"质量诊断完成：共 {len(checks)} 项" + (f"，{n['FAIL']} 项失败" if n["FAIL"] else "") + (f"，{n['WARN']} 项警告" if n["WARN"] else "")
            + (f"，{known} 项已知提示" if known else "")
            + "（独立输出目录，未修改会话目录）")]
    return out + items
