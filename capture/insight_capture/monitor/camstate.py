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
OK_STATUS = ("ok", "slow")                     # 'slow' = valid data below nominal rate: still data (the rate is a WARN, not a connection fault)
WHY = {"no_data": "尚无有效数据", "invalid": "只收到无效消息", "stale": "数据超时"}


GRACE_S = 3.0          # a stream that has never delivered yet is "still starting" for this long after the camera went live


def evaluate(topics: list[dict], discovery: dict, node_state: str | None, required_roles: list[str], since_s: float | None = None) -> dict:
    by = {t["role"]: t for t in topics}
    if not discovery.get("found") or not topics or node_state == "absent":
        return {"status": "disconnected", "connected": False, "phase": "absent", "problems": [],
                "detail": "未发现相机话题（相机未连接 / ROS_DOMAIN_ID 不一致 / 网络不通）"}
    dynamic = [t for t in topics if not t.get("static")]
    ever = any((t.get("count") or 0) > 0 for t in dynamic)
    n_inv = sum(t.get("invalid") or 0 for t in topics)
    if node_state == "silent" or (ever and not any(t["status"] in OK_STATUS for t in dynamic)):
        return {"status": "disconnected", "connected": False, "phase": "silent", "problems": [],
                "detail": "相机无数据输出（拔出 / 断电 / 网络中断）；重新连接后自动恢复"}
    if not ever:
        return {"status": "waiting_for_data", "connected": False, "phase": "waiting", "problems": [],
                "detail": f"已发现相机，等待数据（已发现 {len(topics)} 个话题，尚未收到有效数据）" + (f"；已丢弃 {n_inv} 条无效消息" if n_inv else "")}
    expected = list(dict.fromkeys([r for r in required_roles if r] + [t["role"] for t in topics]))
    problems = []
    for r in expected:
        t = by.get(r)
        if t is None:
            problems.append((r, "话题未发布"))
        elif t["status"] not in OK_STATUS:
            problems.append((r, WHY.get(t["status"], t["status"])))
    if problems and since_s is not None and since_s < GRACE_S and all(w == WHY["no_data"] or w == "话题未发布" for _, w in problems):
        return {"status": "waiting_for_data", "connected": False, "phase": "starting", "problems": problems,
                "detail": "已收到部分数据，等待其余话题: " + "、".join(r for r, _ in problems)}
    if problems:
        return {"status": "degraded", "connected": True, "phase": "partial", "problems": problems,
                "detail": "部分话题异常: " + "、".join(f"{r}（{w}）" for r, w in problems)}
    return {"status": "connected", "connected": True, "phase": "live", "problems": [], "detail": "所有话题均收到有效数据"}
