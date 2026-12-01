"""Camera connection verdict = TOPIC DISCOVERY and REAL DATA are judged separately (pure function, no ROS, unit-testable).

status (what the console shows):
  disconnected      no camera topic with a publisher (waiting for / lost the camera), or it was delivering and went silent
                    (cable pulled / power lost; ghost DDS publishers may stay listed for the lease time)
  waiting_for_data  publishers discovered, but no VALID message has arrived on any dynamic topic yet  ("已发现相机，等待数据")
  degraded          data flows, but some expected topic has none / is stale / only delivers invalid (empty, undecodable) messages
  connected         every expected topic has valid, fresh data: all published image roles carry valid frames, imu/vio are fresh,
                    CameraInfo / tf_static (static) have been received at least once (they are NOT required to keep publishing)
Freshness is judged by the node on the monotonic clock (TopicLive.age_s / status); an empty or undecodable message is never data."""
from __future__ import annotations

IMAGE_ROLES = ("rgb", "stereo_left", "stereo_right", "depth")
OPTIONAL_ROLES = ("vio_status",)            # shown / logged, never part of the connection verdict
OK_STATUS = ("ok", "slow")                     # 'slow' = valid data below nominal rate: still data (the rate is a WARN, not a connection fault)
WHY = {"no_data": "尚无有效数据", "invalid": "只收到无效消息", "stale": "数据超时"}


GRACE_S = 3.0          # a stream that has never delivered yet is "still starting" for this long after the camera went live
RECOVER_S = 45.0       # while a recovery episode is younger than this, topics that have not delivered YET are "recovering", not "degraded"
PREVIEW_GRACE_S = 8.0  # core topics are fine but a preview slot is still empty: tolerated (waiting for the next preview sample) for this long

# stage -> user-facing text (the console shows exactly these words)
STAGE_TEXT = {"absent": "等待相机连接", "net": "已发现网络接口，等待相机话题", "dds": "DDS 已重建，等待相机话题", "discovered": "已发现相机话题，等待数据",
              "first_data": "已收到数据，等待核心话题", "recovering": "恢复中（{core_ok}/{core_total}）", "previews": "核心话题已恢复，等待四路预览",
              "connected": "相机已连接", "degraded": "部分话题异常", "lost": "相机连接中断"}


def _res(status, stage, phase, connected, detail, problems=(), core=(0, 0)):
    return {"status": status, "stage": stage, "stage_text": STAGE_TEXT[stage].format(core_ok=core[0], core_total=core[1]), "phase": phase, "connected": connected,
            "detail": detail, "problems": list(problems), "core_ok": core[0], "core_total": core[1]}


def evaluate(topics: list[dict], discovery: dict, node_state: str | None, required_roles: list[str], since_s: float | None = None,
             rec_stages: list[str] | None = None, rec_age_s: float | None = None, preview: dict | None = None) -> dict:
    """Stages (in order): absent -> net -> dds -> discovered -> first_data -> recovering(x/N) -> previews -> connected.
    `connected` needs fresh VALID data on every expected topic AND (when the preview is on) a fresh frame in every published preview role.
    rec_stages / rec_age_s: the monitor's open recovery episode; preview: {"enabled": bool, "fresh": {role: bool}} from the monitor."""
    by = {t["role"]: t for t in topics}
    core = [r for r in required_roles if r]
    core_ok = sum(1 for r in core if r in by and by[r]["status"] in OK_STATUS)
    cn = (core_ok, len(core))
    rs = set(rec_stages or [])
    if not discovery.get("found") or not topics or node_state == "absent":
        if "participant_ready" in rs:
            return _res("waiting_for_data", "dds", "absent", False, "网络接口已恢复，DDS 参与者已重建，等待 ROS 发现相机话题", core=cn)
        if "net_up" in rs:
            return _res("waiting_for_data", "net", "absent", False, "已发现新的网络接口，等待 ROS 发现相机话题", core=cn)
        return _res("disconnected", "absent", "absent", False, "未发现相机话题（相机未连接 / ROS_DOMAIN_ID 不一致 / 网络不通）", core=cn)
    dynamic = [t for t in topics if not t.get("static")]
    ever = any((t.get("count") or 0) > 0 for t in dynamic)
    n_inv = sum(t.get("invalid") or 0 for t in topics)
    if node_state == "silent" or (ever and not any(t["status"] in OK_STATUS for t in dynamic)):
        return _res("disconnected", "lost", "silent", False, "相机无数据输出（拔出 / 断电 / 网络中断）；重新连接后自动恢复", core=cn)
    if not ever:
        return _res("waiting_for_data", "discovered", "waiting", False,
                    f"已发现相机话题（{len(topics)} 个），尚未收到有效数据" + (f"；已丢弃 {n_inv} 条无效消息" if n_inv else ""), core=cn)
    expected = list(dict.fromkeys(core + [t["role"] for t in topics if t["role"] not in OPTIONAL_ROLES]))
    problems = []
    for r in expected:
        t = by.get(r)
        if t is None:
            problems.append((r, "话题未发布"))
        elif t["status"] not in OK_STATUS:
            problems.append((r, WHY.get(t["status"], t["status"])))
    pending_only = all(w in (WHY["no_data"], "话题未发布") for _, w in problems)
    starting = (since_s is not None and since_s < GRACE_S) or (rec_age_s is not None and rec_age_s < RECOVER_S)
    if problems and pending_only and starting:
        miss = "、".join(r for r, _ in problems)
        if core_ok == 0:
            return _res("waiting_for_data", "first_data", "starting", False, "已收到首个有效消息，等待核心话题: " + miss, problems, cn)
        return _res("waiting_for_data", "recovering", "starting", False, f"核心话题恢复中（{core_ok}/{len(core)}），等待: " + miss, problems, cn)
    if problems:
        return _res("degraded", "degraded", "partial", True, "部分话题异常: " + "、".join(f"{r}（{w}）" for r, w in problems), problems, cn)
    if preview and preview.get("enabled") and preview.get("fresh") is not None:
        pend = [r for r in IMAGE_ROLES if r in by and not preview["fresh"].get(r)]
        if pend:
            if since_s is not None and since_s < PREVIEW_GRACE_S or (rec_age_s is not None and rec_age_s < PREVIEW_GRACE_S):
                return _res("waiting_for_data", "previews", "previews", False, "核心话题已恢复，等待预览帧: " + "、".join(pend), [(r, "预览帧未更新") for r in pend], cn)
            return _res("degraded", "degraded", "partial", True, "预览帧未更新: " + "、".join(pend), [(r, "预览帧未更新") for r in pend], cn)
    return _res("connected", "connected", "live", True, "所有话题均收到有效数据，四路预览已恢复", core=cn)
