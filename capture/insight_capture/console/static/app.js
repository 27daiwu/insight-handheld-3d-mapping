/* 视觉建图控制台 — vanilla JS, no framework/CDN. All state comes from /api/console/*; localStorage keeps UI prefs only.
 * All API text is inserted with textContent (h() helper) — never innerHTML. All messages go to ONE log window. */
"use strict";
(function () {
  let TOKEN = (document.querySelector('meta[name="monitor-token"]') || {}).content || "";
  const PREF_KEY = "insight.console.prefs.v2";
  const NAME_RE = /^[A-Za-z0-9_.-]{1,40}$/;
  const ROLES = [["rgb", "RGB"], ["stereo_left", "Stereo Left"], ["stereo_right", "Stereo Right"], ["depth", "Depth"]];
  const STATE_CN = { COMPLETE: "完成", FAILED: "失败", RECORDING: "录制中", FINALIZING: "收尾中" };
  const LOG_MAX = 100;

  /* ------------------------------------------------------------ helpers */
  const $ = (s, r) => (r || document).querySelector(s);
  function h(tag, attrs, ...kids) {
    const e = document.createElement(tag);
    if (attrs) for (const [k, v] of Object.entries(attrs)) {
      if (v == null || v === false) continue;
      if (k === "class") e.className = v;
      else if (k === "text") e.textContent = v;
      else if (k.startsWith("on") && typeof v === "function") e.addEventListener(k.slice(2), v);
      else if (v === true) e.setAttribute(k, "");
      else e.setAttribute(k, String(v));
    }
    for (const c of kids.flat(Infinity)) { if (c == null || c === false) continue; e.append(c.nodeType ? c : document.createTextNode(String(c))); }
    return e;
  }
  const num = (x) => typeof x === "number" && isFinite(x);
  const fnum = (x, d = 1) => (num(x) ? x.toFixed(d) : "–");
  const p2 = (n) => String(n).padStart(2, "0");
  function fbytes(b) { if (!num(b)) return "–"; if (b >= 1e9) return (b / 1e9).toFixed(2) + " GB"; if (b >= 1e6) return (b / 1e6).toFixed(1) + " MB"; if (b >= 1e3) return (b / 1e3).toFixed(0) + " KB"; return b + " B"; }
  function fdur(s) { if (!num(s)) return "–"; s = Math.max(0, Math.round(s)); const hh = Math.floor(s / 3600), mm = Math.floor((s % 3600) / 60); return (hh ? hh + ":" : "") + p2(mm) + ":" + p2(s % 60); }
  const dateOf = (iso) => { const d = new Date(iso); return isNaN(d) ? null : d; };
  const fclock = (d) => `${p2(d.getHours())}:${p2(d.getMinutes())}:${p2(d.getSeconds())}`;
  function ftime(iso) { const d = dateOf(iso); return d ? `${p2(d.getMonth() + 1)}-${p2(d.getDate())} ${fclock(d)}` : "–"; }
  const sig = (o) => JSON.stringify(o);
  const tagCls = { ok: "t-ok", warn: "t-warn", fail: "t-fail", info: "t-info", mute: "t-mute", rec: "t-rec" };
  function lv(l) {
    switch (String(l || "").toLowerCase()) {
      case "pass": case "ok": case "complete": case "connected": return "ok";
      case "warn": case "slow": case "degraded": case "waiting_for_data": case "invalid": case "unverified": return "warn";
      case "fail": case "error": case "stale": case "no_data": case "low": case "failed": case "disconnected": case "missing": return "fail";
      case "info": case "running": return "info";
      default: return "mute";
    }
  }
  const chip = (level, text, title) => h("span", { class: "tag " + tagCls[lv(level)], title: title || null }, text);

  let prefs = {};
  try { prefs = JSON.parse(localStorage.getItem(PREF_KEY) || "{}") || {}; } catch (e) { prefs = {}; }
  const savePrefs = () => { try { localStorage.setItem(PREF_KEY, JSON.stringify(prefs)); } catch (e) { /* ignore */ } };

  /* ------------------------------------------------------------ unified log window */
  const logBody = $("#logBody");
  let logSeq = 0, logLines = 0, logFilter = "ALL";
  const LVL = { INFO: 0, WARN: 1, ERROR: 2 };
  const logDetail = $("#logDetail");
  logDetail.checked = !!prefs.logDetail;
  function applyLogVis(line) {
    line.hidden = (line.dataset.detail === "1" && !logDetail.checked) || (logFilter !== "ALL" && LVL[line.dataset.lv] < LVL[logFilter]);
  }
  function logCounts() {
    const all = logBody.querySelectorAll(".ll"); let hid = 0;
    for (const l of all) if (l.dataset.detail === "1" && !logDetail.checked) hid++;
    $("#logCount").textContent = `最近 ${all.length - hid} 条` + (hid ? `（另有 ${hid} 条详情已折叠）` : "");
  }
  // detail: true = hidden by default (recovery stage lines, per-topic diagnostics, progress); consecutive identical lines are merged into one with "×N"
  function logLine(level, src, msg, t, local, detail) {
    level = LVL[level] != null ? level : "INFO";
    const last = logBody.lastElementChild;
    if (last && last.classList.contains("ll") && last.dataset.key === level + "|" + src + "|" + msg) {
      const n = (parseInt(last.dataset.n || "1", 10) || 1) + 1; last.dataset.n = n;
      let c = last.querySelector(".rep"); if (!c) { c = h("span", { class: "rep" }); last.querySelector(".m").append(c); }
      c.textContent = ` ×${n}`; return;
    }
    const d = t ? dateOf(t) : new Date();
    const line = h("div", { class: `ll ${level}${local ? " ui" : ""}`, "data-lv": level, "data-key": level + "|" + src + "|" + msg, "data-detail": detail ? "1" : "0" },
      h("span", { class: "t num" }, d ? `${d.getFullYear()}-${p2(d.getMonth() + 1)}-${p2(d.getDate())} ${fclock(d)}` : "–"),
      h("span", { class: "lv" }, level), h("span", { class: "src" }, src || ""), h("span", { class: "m" }, msg));
    applyLogVis(line);
    const stick = $("#logAuto").checked;
    const empty = logBody.querySelector(".empty"); if (empty) empty.remove();
    logBody.append(line); logLines++;
    while (logBody.children.length > LOG_MAX * 2) { logBody.firstChild.remove(); }
    if (stick) logBody.scrollTop = logBody.scrollHeight;
    logCounts();
  }
  logDetail.addEventListener("change", () => { prefs.logDetail = logDetail.checked; savePrefs(); for (const l of logBody.querySelectorAll(".ll")) applyLogVis(l); logCounts(); if (logDetail.checked || $("#logAuto").checked) logBody.scrollTop = logBody.scrollHeight; });
  const ulog = (level, msg) => logLine(level, "ui", msg, null, true, level === "INFO");       // browser-side event (never replaces server log)
  const onceMsg = new Map();
  function ulogOnce(key, level, msg) { if (onceMsg.get(key) === msg) return; onceMsg.set(key, msg); ulog(level, msg); }
  $("#logFilter").addEventListener("change", (e) => { logFilter = e.target.value; for (const l of logBody.querySelectorAll(".ll")) applyLogVis(l); logCounts(); });
  $("#bLogClear").addEventListener("click", () => { logBody.replaceChildren(h("div", { class: "empty" }, "显示已清空（磁盘上的日志未受影响；点「完整日志」可重新查看）")); $("#logCount").textContent = ""; });
  $("#bLogFull").addEventListener("click", openFullLog);
  async function pollLog() {
    try {
      const first = logSeq === 0;
      const r = await api(`/api/console/log?after=${logSeq}&limit=${first ? LOG_MAX : 300}`, { timeout: 4000 });
      if (r.ok && r.data) {
        if (r.data.last_seq < logSeq) { logSeq = 0; }                       // log was rotated / reset
        for (const e of r.data.events || []) { logLine(e.level, e.src, e.msg, e.t, false, !!e.detail); logSeq = Math.max(logSeq, e.seq); }
        logSeq = Math.max(logSeq, r.data.last_seq || 0);
      }
    } catch (e) { /* backend-lost is reported by the state loop */ }
    setTimeout(pollLog, 1000);
  }

  /* ------------------------------------------------------------ http */
  async function api(path, opt) {
    opt = opt || {};
    const ctl = new AbortController();
    const to = setTimeout(() => ctl.abort(), opt.timeout || 5000);
    try {
      for (let attempt = 0; attempt < 2; attempt++) {
        const o = { method: opt.method || "GET", cache: "no-store", signal: ctl.signal, headers: {} };
        if (o.method === "POST") { o.headers["Content-Type"] = "application/json"; o.headers["X-Monitor-Token"] = TOKEN; o.body = JSON.stringify(opt.body || {}); }
        const r = await fetch(path, o);
        let data = null;
        if (opt.text) data = await r.text(); else { try { data = await r.json(); } catch (e) { data = null; } }
        if (r.status === 403 && o.method === "POST" && attempt === 0 && data && data.code === "forbidden") {      // token rotated (console restarted with a fresh token)
          try { const t = await (await fetch("/api/console/token", { cache: "no-store" })).json(); if (t.token && t.token !== TOKEN) { TOKEN = t.token; continue; } } catch (e) { /* fall through */ }
        }
        return { ok: r.ok, status: r.status, data };
      }
    } finally { clearTimeout(to); }
  }
  const netMsg = (e) => (e && e.name === "AbortError" ? "请求超时（后端无响应）" : (e && /Failed to fetch|NetworkError|Load failed/i.test(e.message || "")) ? "无法连接到服务（服务未运行 / 已重启 / 端口被占用 / 网络中断）" : (e && e.message) || "网络错误");
  function errText(r) {
    const d = r && r.data, msg = (d && typeof d === "object" && d.error) || (r && `HTTP ${r.status}`) || "未知错误", code = d && typeof d === "object" && d.code;
    return String(msg) + (code ? ` (${code})` : "");
  }

  /* ------------------------------------------------------------ globals */
  let S = null, SESS = [], backendOk = null, inflight = 0, previewOn = null, previewHz = 5, lastBackendErr = "";
  const watched = new Set();

  /* ------------------------------------------------------------ header */
  const tick = () => { const d = new Date(); $("#clock").textContent = `${d.getFullYear()}-${p2(d.getMonth() + 1)}-${p2(d.getDate())} ${fclock(d)}`; };
  setInterval(tick, 1000); tick();
  // camera stage (monitor/camstate.py): 8 steps shown as text + a small stepper
  const STAGES = ["absent", "net", "dds", "discovered", "first_data", "recovering", "previews", "connected"];
  const STAGE_LV = { absent: "fail", net: "info", dds: "info", discovered: "warn", first_data: "warn", recovering: "warn", previews: "warn", connected: "ok", degraded: "warn", lost: "fail" };
  const stageLevel = (cam) => STAGE_LV[cam.stage] || ({ connected: "ok", degraded: "warn", waiting_for_data: "warn", disconnected: "fail" }[cam.status] || "");
  const stageShort = (cam) => ({ absent: "等待连接", net: "等待话题", dds: "等待话题", discovered: "已发现话题", first_data: "恢复中", previews: "恢复中", connected: "已连接", degraded: "部分异常", lost: "已中断" }[cam.stage]
    || (cam.stage === "recovering" ? `恢复中 ${cam.core_ok}/${cam.core_total}` : cam.stage_text || "–"));
  const stageLong = (cam) => ({ absent: "等待相机连接", net: "等待相机话题", dds: "等待相机话题", discovered: "已发现话题", first_data: "恢复中", previews: "恢复中", connected: "相机已连接", degraded: "部分异常", lost: "连接中断" }[cam.stage]
    || (cam.stage === "recovering" ? `恢复中 ${cam.core_ok}/${cam.core_total}` : cam.stage_text || "–"));
  function setPill(id, cls, text, title) { const e = $(id); e.className = "pill " + (cls ? "s-" + cls : ""); $("b", e).textContent = text; if (title != null) e.title = title; }
  function setBackend(ok, why) {
    if (backendOk !== ok) {
      if (ok && backendOk === false) ulog("INFO", "Web 后端已恢复连接");
      if (!ok) ulog("ERROR", `Web 后端失联: ${why}。录制进程独立运行，不受影响；页面会自动重连。`);
      backendOk = ok;
    }
    setPill("#pillBackend", ok ? "ok" : "fail", ok ? "已连接" : "失联", ok ? "Web 后端正常" : why);
    const b = $("#banner");
    b.hidden = ok;
    if (!ok) {
      b.textContent = `Web 后端失联（${why}）——相机状态与话题数据暂不可知；录制进程独立运行，不受影响。正在自动重连…`;
      setPill("#pillCamera", "", "未知", "后端失联，无法判断");
      setPill("#pillRos", "", "未知", "后端失联，无法判断");
    }
    updateButtons();
  }

  /* ------------------------------------------------------------ state loop */
  let stateBusy = false;
  async function fetchState() {
    if (stateBusy) return true;
    stateBusy = true;
    try {
      let r;
      try { r = await api("/api/console/state", { timeout: 4000 }); } catch (e) { lastBackendErr = netMsg(e); setBackend(false, lastBackendErr); return false; }
      if (!r.ok || !r.data) { setBackend(false, errText(r)); return false; }
      setBackend(true);
      S = r.data; renderState(); return true;
    } finally { stateBusy = false; }
  }
  const stateTick = loop(1000, 5000, fetchState);
  const kick = () => { fetchState(); setTimeout(fetchState, 400); setTimeout(fetchState, 1200); };      // state changes show up immediately after an action
  const sessTick = loop(5000, 15000, async () => {
    const r = await api("/api/console/sessions");
    if (!r.ok || !r.data) return false;
    SESS = r.data.sessions || []; return true;
  });
  function loop(base, max, fn) {
    let fails = 0;
    const run = async () => { let ok = false; try { ok = (await fn()) !== false; } catch (e) { ok = false; } fails = ok ? 0 : fails + 1; setTimeout(run, ok ? base : Math.min(max, base * Math.pow(2, Math.min(fails, 5)))); };
    return run;
  }

  function renderState() {
    const d = S, dev = d.device || {}, cam = dev.camera || {}, disc = cam.discovery || {};
    // state tag
    const st = d.state || "IDLE";
    const tg = $("#stTag"); tg.textContent = st;
    tg.className = "tag " + ({ IDLE: "t-mute", PREFLIGHT: "t-info", RECORDING: "t-rec", FINALIZING: "t-warn", COMPLETE: "t-ok", FAILED: "t-fail" }[st] || "t-mute");
    $("#stDetail").textContent = d.state_detail || ""; $("#stDetail").title = d.state_detail || "";
    // three independent statuses
    setPill("#pillCamera", stageLevel(cam), (d.state === "RECORDING" && cam.stage === "connected") ? "录制中" : stageShort(cam), (cam.stage_text || "") + (cam.detail ? " — " + cam.detail : ""));
    setPill("#pillRos", disc.found ? (disc.core_state === "ok" ? "ok" : disc.core_state) : "fail", disc.found ? `${disc.core_ok}/${disc.core_total}` : "未发现", disc.note || "");
    if (d.preview) { previewOn = !!d.preview.enabled; previewHz = Math.max(0.5, d.preview.hz || 5); $("#bPause").textContent = previewOn ? "暂停预览" : "继续预览"; $("#bDepth").textContent = "Depth: " + (d.preview.depth_mode || "gray"); }
    renderDevice(dev); renderRecording(d); renderQuality(d); renderSession(d); updateButtons();
  }

  function kvRow(label, value, level, title) {
    return [h("dt", null, label), h("dd", { title: title || null }, h("i", { class: "dot", style: level ? `background:var(--${{ ok: "ok", warn: "warn", fail: "fail", info: "info" }[level] || "na"})` : "" }), h("span", { class: "v num" }, value))];
  }
  function renderDevice(dev) {
    const cam = dev.camera || {}, disc = cam.discovery || {}, dk = dev.disk || {}, ros = dev.ros || {};
    const rows = [];
    rows.push(...kvRow("相机连接", stageLong(cam), stageLevel(cam), (cam.stage_text || "") + (cam.detail ? "\n" + cam.detail : "")));
    if (cam.stage && !["connected", "absent", "degraded", "lost"].includes(cam.stage)) {
      const at = Math.max(0, STAGES.indexOf(cam.stage));
      rows.push(h("div", { class: "stepper", title: cam.stage_text || "" }, STAGES.map((k, i) => h("i", { class: i < at ? "done" : i === at ? "cur" : "" }))));
    }
    rows.push(...kvRow("话题发现", disc.found ? (disc.prefix || "已发现") : "未发现", disc.found ? "ok" : "fail", disc.note));
    rows.push(...kvRow("核心数据", disc.core_total ? `${disc.core_ok} / ${disc.core_total}` : "–", disc.core_total ? disc.core_state : "fail", disc.missing && disc.missing.length && disc.core_ok < disc.core_total ? `缺少或无数据: ${disc.missing.join(", ")}` : "核心话题均有新鲜有效数据"));
    rows.push(...kvRow("ROS Domain", `${ros.domain_id ?? "–"}`, ros.monitor_ok === false ? "fail" : null, `localhost_only=${ros.localhost_only ?? "–"}；${ros.rmw || ""}`));
    rows.push(...kvRow("固件版本", dev.firmware ? dev.firmware : "未知", dev.firmware ? null : "warn", dev.firmware_source ? "来源: " + dev.firmware_source : "相机 Web API 不可达且无历史记录"));
    rows.push(...kvRow("磁盘剩余", dk.free_gb != null ? `${fnum(dk.free_gb, 1)} GB` : "–", { ok: "ok", warn: "warn", low: "fail" }[dk.level], dk.path ? `${dk.path}（安全下限 ${dk.min_free_gb} GB）` : ""));
    if (dev.vio && dev.vio.state) rows.push(...kvRow("VIO", dev.vio.state, /^TRACKING(_STATIC)?$/i.test(dev.vio.state) ? "ok" : "warn", `厂商状态字符串（未解释）；已持续 ${dev.vio.since_s ?? "–"} s；消息 ${dev.vio.count} 条`).map((n) => { n.classList.add("opt"); return n; }));
    const dp = (dev.topics || []).find((t) => t.role === "depth");
    if (dp && dp.delivered_hz != null) rows.push(...kvRow("Depth", `${fnum(dp.delivered_hz, 1)} / ${fnum(dp.nominal_hz, 0)} Hz`, dp.level === "ok" ? null : "warn", dp.note || dp.topic).map((n) => { n.classList.add("opt"); return n; }));
    const sg = sig(rows.map((n) => n.textContent + (n.className || "") + (n.firstChild && n.firstChild.className || "")));
    const dl = $("#devList");
    if (dl.dataset.sig !== sg) { dl.dataset.sig = sg; dl.replaceChildren(...rows); }
  }
  // second level: per-topic status, recovery stages, ROS / network info
  function openDeviceDetail() {
    const dev = (S && S.device) || {}, cam = dev.camera || {}, net = dev.net || {}, rec = dev.recovery || {}, ros = dev.ros || {};
    const stTxt = { ok: "正常", slow: "频率偏低", stale: "数据中断", no_data: "无数据", invalid: "只有无效消息" };
    const body = h("div", null);
    body.append(h("div", { class: "sub" }, "相机状态"),
      h("div", { class: "dk" }, ...[["阶段", cam.stage_text || "–"], ["说明", cam.detail || "–"], ["核心数据", `${cam.core_ok ?? "–"} / ${cam.core_total ?? "–"}`], ["话题前缀", (cam.discovery || {}).prefix || "未发现"],
        ["ROS Domain", `${ros.domain_id ?? "–"}（localhost_only=${ros.localhost_only ?? "–"}，${ros.rmw || ""}）`], ["本机网卡", Object.entries(net.interfaces || {}).map(([k, v]) => `${k} ${v}`).join("，") || "–"],
        ["DDS 参与者已知网卡", Object.entries(net.participant_interfaces || {}).map(([k, v]) => `${k} ${v}`).join("，") || "–"], ["因网卡变化重建次数", String(net.net_restarts ?? 0)]].flatMap(([k, v]) => [h("span", null, k), h("span", { class: "num" }, v)])));
    const ts = dev.topics || [];
    body.append(h("div", { class: "sub" }, `逐话题状态（${ts.length}）`),
      ts.length ? h("table", null, h("thead", null, h("tr", null, ["角色", "话题", "状态", "频率 Hz（送达/名义）", "距上条 s", "消息数", "无效"].map((t, i) => h("th", { class: i > 2 ? "r" : "" }, t)))),
        h("tbody", null, ts.map((t) => h("tr", { title: t.note || "" }, h("td", null, t.role), h("td", { class: "mono" }, t.topic),
          h("td", null, chip(t.level, (stTxt[t.status] || t.status) + (t.static ? "（静态）" : ""))),
          h("td", { class: "r num" }, t.delivered_hz != null ? `${fnum(t.delivered_hz, 1)} / ${fnum(t.nominal_hz, 0)}` : "–"), h("td", { class: "r num" }, t.age_s != null ? fnum(t.age_s, 1) : "–"),
          h("td", { class: "r num" }, String(t.count ?? 0)), h("td", { class: "r num" }, String(t.invalid || 0)))))) : h("div", { class: "aux" }, "尚未发现相机话题"));
    const eps = ([rec.current].filter(Boolean)).concat((rec.history || []).slice().reverse());
    const names = { net_up: "已发现网络接口", participant_ready: "DDS 已重建", camera_reachable: "相机网络可达", ros_discovery: "已发现相机话题", first_valid: "已收到首个有效消息", core_recovered: "核心话题恢复", preview_recovered: "四路预览恢复" };
    body.append(h("div", { class: "sub" }, "最近恢复过程（各阶段耗时）"));
    if (!eps.length) body.append(h("div", { class: "aux" }, "本次运行尚无恢复记录"));
    for (const ep of eps) body.append(h("div", { class: "dk" }, ...ep.stages.flatMap((x) => [h("span", null, `+${x.t_s.toFixed(1)} s`), h("span", null, `${names[x.stage] || x.stage}（距上一阶段 ${x.dt_s.toFixed(1)} s）${x.detail ? " · " + x.detail : ""}`)]),
      h("span", null, ep.age_s != null ? "进行中" : "合计"), h("span", { class: "num" }, ep.age_s != null ? `${ep.age_s.toFixed(1)} s` : `${ep.total_s.toFixed(1)} s`)));
    if ((ros.monitor_errors || []).length) body.append(h("div", { class: "sub" }, "监控诊断"), h("pre", null, ros.monitor_errors.join("\n")));
    openModal("设备状态详情", body);
  }
  $("#bDevDetail").addEventListener("click", openDeviceDetail);

  /* ------------------------------------------------------------ recording control */
  const inName = $("#inName"), inDur = $("#inDur");
  inName.value = prefs.name || ""; inDur.value = prefs.dur || "";
  let defaultsApplied = false;
  function validate() {
    const name = inName.value.trim() || (S && S.defaults ? S.defaults.name : "ws"), dur = Number(inDur.value);
    let msg = "";
    if (!NAME_RE.test(name)) msg = "名称只能含字母数字 _ . -，1–40 位";
    else if (!((dur >= 5 && dur <= 14400) || dur === 0) || !isFinite(dur)) msg = "时长为 0（手动停止）或 5–14400 秒";
    inName.classList.toggle("bad", !NAME_RE.test(name)); inDur.classList.toggle("bad", !((dur >= 5 && dur <= 14400) || dur === 0));
    const hint = $("#formHint"); hint.textContent = msg; hint.classList.toggle("bad", !!msg);
    return msg ? null : { name, duration_s: dur };
  }
  for (const el of [inName, inDur]) el.addEventListener("input", () => { prefs.name = inName.value; prefs.dur = inDur.value; savePrefs(); validate(); updateButtons(); });
  function busy() { return inflight > 0 || (S && S.job != null); }
  function updateButtons() {
    const st = S && S.state, ok = backendOk === true && !!S;
    const canStart = ok && ["IDLE", "COMPLETE", "FAILED"].includes(st) && !busy() && !!validate();
    $("#bStart").disabled = !canStart;
    $("#bStop").disabled = !(ok && st === "RECORDING" && inflight === 0 && !(S.job && S.job.kind === "stop"));
    inName.disabled = inDur.disabled = !(ok && ["IDLE", "COMPLETE", "FAILED"].includes(st));
    $("#bStart").title = !ok ? "后端未连接" : (canStart ? "" : (st === "RECORDING" ? "正在录制" : busy() ? "有任务正在执行" : "当前状态不可开始"));
    $("#swQuality").disabled = !ok;
  }
  async function post(path, body, label) {
    inflight++; updateButtons();
    try {
      const r = await api(path, { method: "POST", body, timeout: 20000 });
      if (!r.ok) { ulog("ERROR", `${label} 被拒绝: ${errText(r)}`); return null; }
      kick();
      return r.data || {};
    } catch (e) { ulog("ERROR", `${label} 请求失败: ${netMsg(e)}`); return null; }
    finally { inflight--; updateButtons(); }
  }
  $("#bStart").addEventListener("click", async () => {
    const v = validate(); if (!v || $("#bStart").disabled) return;
    ulog("INFO", `请求开始录制: ${v.name}，${v.duration_s ? v.duration_s + " s" : "手动停止"}（将先执行预检）`);
    const d = await post("/api/console/record", v, "开始录制");
  });
  // event marker: binds "now" to the host clock AND the camera's raw header stamps (server side); one click, no dialog
  async function mark() {
    if (!(S && S.state === "RECORDING") || $("#bMark").disabled) return;
    $("#bMark").disabled = true;
    const r = await api("/api/console/marker", { method: "POST", body: {}, timeout: 8000 });
    if (!r.ok) ulog("ERROR", "事件标记失败: " + errText(r));
    kick(); setTimeout(() => { $("#bMark").disabled = false; }, 400);
  }
  $("#bMark").addEventListener("click", mark);
  document.addEventListener("keydown", (e) => { if ((e.key === "m" || e.key === "M") && !e.ctrlKey && !e.metaKey && !e.altKey && !/^(INPUT|TEXTAREA|SELECT)$/.test((document.activeElement || {}).tagName || "")) mark(); });
  $("#bStop").addEventListener("click", async () => {
    if (!window.confirm("确定停止当前录制？数据将被保存并进入交付流程。")) return;
    ulog("INFO", "请求停止录制");
    await post("/api/console/stop", {}, "停止录制");
  });
  function renderRecording(d) {
    const r = d.recording, box = $("#liveBox");
    if (!r) { box.hidden = true; return; }
    box.hidden = false;
    const tgt = r.duration_target_s, el = r.elapsed_s, pct = tgt && num(el) ? Math.min(100, (el / tgt) * 100) : 0;
    $("#liveBar").style.width = pct + "%";
    const hbBad = !r.heartbeat_ok, alive = r.supervisor_alive && r.recorder_alive;
    const t = $("#liveTxt");
    $("#bMark").hidden = r.status !== "recording";
    t.replaceChildren(
      h("div", null, `${r.status === "finalizing" ? "收尾中" : "录制中"} ${fdur(el)}${tgt ? " / " + fdur(tgt) : "（手动停止）"} · ${fbytes(r.bag_bytes)}${r.write_bytes_per_s ? " · " + (r.write_bytes_per_s / 1e6).toFixed(1) + " MB/s" : ""}`),
      h("div", { class: hbBad || !alive ? "bad" : "" }, `心跳 ${fnum(r.heartbeat_age_s, 1)} s · Supervisor ${r.supervisor_alive ? "在线" : "离线"} · Recorder ${r.recorder_alive ? "在线" : "离线"}`));
  }

  /* ------------------------------------------------------------ quality switch + session summary */
  function renderQuality(d) {
    const on = !!(d.settings && d.settings.auto_quality), sw = $("#swQuality");
    sw.setAttribute("aria-checked", String(on)); $("b", sw).textContent = on ? "ON" : "OFF";
  }
  $("#swQuality").addEventListener("click", async () => {
    const on = $("#swQuality").getAttribute("aria-checked") === "true";
    const d = await post("/api/console/settings", { auto_quality: !on }, "切换自动质量检测");
    if (d && S) { S.settings = d; renderQuality(S); }
  });
  function renderSession(d) {
    const s = d.session, box = $("#sessBox");
    const nodes = [];
    const cur = !!d.session_current;
    nodes.push(h("div", { class: "subhead" }, h("b", null, cur ? "当前录制" : "历史录制")));
    if (!s) nodes.push(h("div", { class: "aux" }, "暂无会话"));
    else {
      const stLv = cur ? ({ COMPLETE: "ok", FAILED: "fail", RECORDING: "rec", FINALIZING: "warn" }[s.state] || "mute") : "mute";
      nodes.push(h("div", { class: "row head" }, h("span", { class: "nm", title: s.id }, s.name || s.id), h("span", { class: "tag " + tagCls[stLv], title: (s.failure_reasons || []).join("；") }, (cur ? "" : "历史 · ") + (STATE_CN[s.state] || s.state))));
      nodes.push(h("div", { class: "row chips" },
        chip(s.delivery === "complete" ? "ok" : s.delivery === "running" || s.delivery === "pending" ? "info" : s.delivery === "none" ? "mute" : "fail", "交付 " + ({ complete: "完成", running: "进行中", pending: "等待", failed: "失败", missing: "缺失", none: "—" }[s.delivery] || s.delivery)),
        chip({ ok: "ok", failed: "fail", unverified: "warn", none: "mute" }[s.sha], "SHA256 " + ({ ok: "OK", failed: "FAIL", unverified: "未校验", none: "—" }[s.sha] || s.sha)),
        chip({ pass: "ok", warn: "warn", fail: "fail", none: "mute" }[s.quality], "质量 " + (s.quality === "none" ? "—" : s.quality.toUpperCase()))));
      if (s.state === "FAILED" && s.failure_reasons && s.failure_reasons.length) nodes.push(h("div", { class: "why" }, s.failure_reasons.slice(0, 3).join("；")));
    }
    const needAck = cur && s && (s.state === "FAILED" || s.state === "COMPLETE");
    nodes.push(h("div", { class: "acts" }, h("button", { type: "button", class: "btn", onclick: () => openHistory() }, "历史录制"),
      needAck ? h("button", { type: "button", class: "btn", title: "清除顶栏的失败/完成提示（不删除任何数据）", onclick: async () => { await post("/api/console/ack", { session: s.id }, "清除提示"); } }, "清除提示") : null,
      s ? h("button", { type: "button", class: "btn", onclick: () => openSession(s.id) }, "录制详情") : null));
    const sg = sig([s, cur, nodes.length]);
    if (box.dataset.sig !== sg) { box.dataset.sig = sg; box.replaceChildren(...nodes); }
  }

  /* ------------------------------------------------------------ images */
  const imgs = new Map();
  // Boxes follow the REAL stream orientation (width/height from each frame). The camera publishes portrait frames
  // (RGB 1088x1920, stereo/depth 544x640; vendor docs say landscape) — a fixed landscape box would letter-box them.
  const DEFAULT_ASPECT = { rgb: 1088 / 1920, stereo_left: 544 / 640, stereo_right: 544 / 640, depth: 544 / 640 };
    // >=1300 px: 1x4 row - every card has the pictures' own aspect ratio and the SAME height (whole picture, no stretching, no cropping, no letter-boxing);
  // the row is centred in the free area. <1300 px: 2x2 with equal cards (pure CSS). The log is a short full-width strip at the bottom in both layouts.
  const wideMq = window.matchMedia("(min-width:1300px)");
  const HEAD = 32, GAP = 10;
  function layoutImages() {
    const g = $("#imgs"), order = ROLES.map(([r]) => imgs.get(r));
    if (!order.every(Boolean)) return;
    if (!wideMq.matches) {
      g.style.gridTemplateColumns = g.style.gridTemplateRows = ""; g.dataset.layout = "grid";
      order.forEach((v) => { v.cell.style.width = v.cell.style.height = v.cell.style.gridRow = v.cell.style.gridColumn = ""; }); return;
    }
    const W = g.clientWidth, H = g.clientHeight, a = order.map((v) => v.aspect), sum = a.reduce((x, y) => x + y, 0);
    if (W < 100 || H < 100) return;
    const hh = Math.floor(Math.max(100, Math.min((W - 3 * GAP) / sum, H - HEAD)));
    g.dataset.layout = "row"; g.style.gridTemplateRows = hh + HEAD + "px";
    g.style.gridTemplateColumns = a.map((x) => Math.floor(x * hh) + "px").join(" ");
    order.forEach((v, i) => { v.cell.style.width = Math.floor(a[i] * hh) + "px"; v.cell.style.height = hh + HEAD + "px"; v.cell.style.gridRow = 1; v.cell.style.gridColumn = i + 1; });
  }
  if (window.ResizeObserver) new ResizeObserver(() => layoutImages()).observe($("#imgs"));
  // display strategy: contain (whole picture, default) or cover (fill the card, edges may be cropped); global button + double-click on one card
  prefs.fit = prefs.fit === "cover" ? "cover" : "contain"; prefs.fitRole = prefs.fitRole || {};
  const fitOf = (role) => prefs.fitRole[role] || prefs.fit;
  function applyFit() {
    for (const [role, v] of imgs) { v.wrap.dataset.fit = fitOf(role); v.cell.title = "双击切换：完整 / 铺满"; }
    $("#bFit").textContent = "画面：" + (prefs.fit === "cover" ? "铺满" : "完整");
  }
  $("#bFit").addEventListener("click", () => { prefs.fit = prefs.fit === "cover" ? "contain" : "cover"; prefs.fitRole = {}; savePrefs(); applyFit(); });
  function setAspect(role, w, h) {
    const v = imgs.get(role); if (!(w > 0 && h > 0)) return;
    const a = w / h; if (Math.abs(a - v.aspect) / v.aspect > 0.01) { v.aspect = a; layoutImages(); }
  }
  window.addEventListener("resize", () => layoutImages());
  wideMq.addEventListener("change", () => layoutImages());
  (function build() {
    const g = $("#imgs");
    for (const [role, label] of ROLES) {
      const img = h("img", { alt: label + " 实时预览", draggable: "false" });
      const ovT = h("b"), ovI = h("span", { class: "ovinfo", hidden: true }, "ⓘ");
      const ov = h("div", { class: "overlay" }, h("div", null, ovT), ovI);
      const cap = h("span", { class: "cap" }, "");
      const wrap = h("div", { class: "imgwrap empty" }, img, ov);
      g.append(h("div", { class: "cell" }, h("div", { class: "cellhead" }, h("b", null, label), cap), wrap));
      const cell = g.lastChild;
      imgs.set(role, { img, cap, wrap, ov, ovT, ovI, cell, has: false, lastMsg: "", aspect: DEFAULT_ASPECT[role] });
      frameLoop(role);
      cell.addEventListener("dblclick", () => { prefs.fitRole[role] = fitOf(role) === "cover" ? "contain" : "cover"; savePrefs(); applyFit(); });
    }
    layoutImages(); applyFit();
  })();
  // Overlay on a preview = ONE short phrase. Explanations (causes, ROS topic paths, advice) live in the tooltip (ⓘ), the device details and the log.
  function overlay(role, kind, title, detail, sub) {
    const v = imgs.get(role), tip = [detail, sub].filter(Boolean).join("\n");
    v.ov.className = "overlay " + kind; v.ovT.textContent = title;
    v.ovI.hidden = !tip; v.ovI.title = tip; v.ov.title = tip;
    v.wrap.classList.toggle("empty", !v.has); v.wrap.classList.toggle("dim", v.has);
  }
  function clearOverlay(role) { const v = imgs.get(role); v.wrap.classList.remove("empty", "dim"); }
  // why is there no frame? — short phrase for the card + longer text for the tooltip
  function whyNoFrame(role) {
    if (backendOk === false) return ["err", "Web 后端失联", `无法连接 ${location.origin}：${lastBackendErr || "请求失败"}。页面会自动重连；录制进程不受影响。`];
    const dev = S && S.device;
    if (!dev) return ["mute", "等待后端状态", ""];
    const cam = dev.camera || {}, disc = cam.discovery || {};
    if (!disc.found) {
      const waiting = ["net", "dds"].includes(cam.stage);
      return [waiting || cam.stage === "absent" ? "mute" : "err", waiting ? "等待相机话题" : (cam.stage === "absent" ? "等待相机连接" : "未发现相机话题"), (disc.note || "") + `（ROS_DOMAIN_ID=${dev.ros && dev.ros.domain_id}）。这不是 Web 后端故障：后端正常，但看不到相机发布的话题。`];
    }
    const t = (dev.topics || []).find((x) => x.role === role);
    if (!t) return ["warn", "话题未发现", `${role} 话题不在当前 ROS 图中`];
    if (t.status === "invalid") return ["warn", "图像数据无效", `${t.topic}：${t.invalid || 0} 条消息为空/解码失败（${t.note || "不计为数据"}）`];
    if (t.status === "no_data" && cam.status === "waiting_for_data") return ["mute", cam.stage === "recovering" || cam.stage === "first_data" ? "恢复中" : "已发现话题，等待数据", `${t.topic}：话题已出现，尚未收到有效消息`];
    if (t.status === "no_data" || t.status === "stale") {
      const tip = `${t.topic}：${t.status === "stale" ? "数据已中断" + (t.age_s != null ? ` ${fnum(t.age_s, 1)} s` : "") : "从未收到消息"}${role === "depth" ? "（相机可能未启用深度流）" : ""}` + (t.note ? "\n" + t.note : "");
      return ["warn", role === "depth" && t.status === "no_data" ? "Depth 暂无数据" : "图像流中断", tip];
    }
    return ["mute", "等待第一帧", t.topic];
  }
  function frameLoop(role) {
    const v = imgs.get(role); let fails = 0;
    const go = async () => {
      if (previewOn === null && backendOk !== false) { setTimeout(go, 300); return; }
      if (previewOn === false && backendOk !== false) { v.cap.className = "cap"; v.cap.textContent = "预览已暂停"; overlay(role, "mute", "预览已暂停", "仅暂停图像拉取；统计与录制继续运行"); setTimeout(go, 400); return; }
      const t0 = performance.now(); let wait;
      const ctl = new AbortController(), to = setTimeout(() => ctl.abort(), 5000);
      try {
        const r = await fetch(`/api/frame/${role}?_=${Date.now()}`, { cache: "no-store", signal: ctl.signal });
        if (!r.ok) {
          let body = ""; try { const j = await r.json(); body = j.error || ""; } catch (e) { /* ignore */ }
          throw Object.assign(new Error(`后端返回 HTTP ${r.status}${body ? "：" + body : ""}`), { http: true });
        }
        const pv = r.headers.get("X-Preview"), infoH = r.headers.get("X-Preview-Info"), age = parseFloat(r.headers.get("X-Frame-Age-S"));
        if (pv === "none" || pv === "error") {            // placeholder JPEG = backend alive but no usable frame
          const w = whyNoFrame(role); v.cap.className = "cap stale"; v.cap.textContent = pv === "error" ? "渲染错误" : "无帧";
          overlay(role, w[0], w[1], w[2], w[3]); fails = 0; wait = 300;
        } else if (pv === "paused") { overlay(role, "mute", "预览已暂停", ""); wait = 800; }
        else {
          const blob = await r.blob(); const u = URL.createObjectURL(blob), old = v.img.src; v.img.src = u; if (old && old.startsWith("blob:")) URL.revokeObjectURL(old);
          v.has = true; clearOverlay(role);
          let i = {}; try { i = JSON.parse(infoH || "{}"); } catch (e) { i = {}; }
          v.cap.className = isFinite(age) && age > 1.5 ? "cap stale" : "cap";
          setAspect(role, i.width, i.height);
          v.cap.textContent = `${i.width || "?"}×${i.height || "?"} · ${isFinite(age) ? Math.round(age * 1000) : "–"} ms`;
          v.cap.title = role === "depth" && i.range_raw_counts ? `本帧原始计数范围 ${i.range_raw_counts[0]}…${i.range_raw_counts[1]}（相对值，单位未验证）` : "";
          if (onceMsg.get("img_" + role)) { ulog("INFO", `${role} 图像请求已恢复`); onceMsg.delete("img_" + role); }
          fails = 0; wait = Math.max(30, 1000 / previewHz - (performance.now() - t0));
        }
      } catch (e) {
        fails++;
        const reason = e.http ? e.message : (backendOk === false ? `Web 后端失联（${netMsg(e)}）` : `请求失败：${netMsg(e)}`);
        v.cap.className = "cap err"; v.cap.textContent = "获取失败";
        const w = backendOk === false ? whyNoFrame(role) : ["err", "图像获取失败", reason];
        overlay(role, w[0], w[1], w[2], w[3]);
        if (backendOk !== false) ulogOnce("img_" + role, "ERROR", `${role} 图像获取失败: ${reason}`);
        wait = Math.min(5000, 500 * Math.pow(2, Math.min(fails, 4)));
      } finally { clearTimeout(to); }
      setTimeout(go, wait);
    };
    go();
  }
  async function postPreview(body) {
    try {
      const r = await api("/api/preview", { method: "POST", body });
      if (!r.ok) { ulog("ERROR", "预览设置失败: " + errText(r)); return; }
      if (r.data) { previewOn = !!r.data.enabled; $("#bPause").textContent = previewOn ? "暂停预览" : "继续预览"; if (r.data.depth_mode) $("#bDepth").textContent = "Depth: " + r.data.depth_mode; if (S) S.preview = Object.assign({}, S.preview, r.data); }
      ulog("INFO", body.enabled === false ? "预览已暂停（统计与录制不受影响）" : body.enabled ? "预览已恢复" : `Depth 显示模式: ${body.depth_mode}`);
    } catch (e) { ulog("ERROR", "预览设置失败: " + netMsg(e)); }
  }
  $("#bPause").addEventListener("click", () => postPreview({ enabled: !previewOn }));
  $("#bDepth").addEventListener("click", () => postPreview({ depth_mode: S && S.preview && S.preview.depth_mode === "turbo" ? "gray" : "turbo" }));

  /* ------------------------------------------------------------ modals */
  let modalReturn = null;
  function openModal(title, bodyNode, foot, small) {
    closeModal();
    const m = $("#modal"); modalReturn = document.activeElement;
    const box = h("div", { class: "mbox" + (small ? " sm" : ""), role: "dialog", "aria-modal": "true", "aria-label": title },
      h("h3", null, title, h("span", { class: "grow" }), h("button", { type: "button", class: "btn sm", onclick: closeModal }, "关闭 (Esc)")),
      h("div", { class: "mb" }, bodyNode), foot && foot.length ? h("div", { class: "mf" }, foot) : null);
    m.replaceChildren(box); m.hidden = false; m.onclick = (e) => { if (e.target === m) closeModal(); };
    return box;
  }
  function closeModal() { const m = $("#modal"); if (m.hidden) return; m.hidden = true; m.replaceChildren(); if (modalReturn && modalReturn.focus) try { modalReturn.focus(); } catch (e) { /* ignore */ } }
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") closeModal(); });

  async function openFullLog() {
    const pre = h("pre", null, "载入中…");
    openModal("完整日志（控制台事件，磁盘文件 <数据根>/.console/events.jsonl）", pre);
    try { const r = await api("/api/console/log/full", { text: true, timeout: 15000 }); pre.textContent = r.ok ? (r.data || "(空)") : "读取失败: " + errText(r); pre.scrollTop = pre.scrollHeight; }
    catch (e) { pre.className = "err"; pre.textContent = "读取失败: " + netMsg(e); }
  }
  function openLogs(id, names) {
    names = names && names.length ? names : ["recorder", "supervisor", "deliver"];
    const selName = h("select", { "aria-label": "日志类型" }, names.map((n) => h("option", { value: n }, n + " 日志")));
    const selTail = h("select", { "aria-label": "行数" }, [300, 1000, 3000].map((n) => h("option", { value: n }, "最近 " + n + " 行")));
    const pre = h("pre", { tabindex: "0" }, "载入中…"); let seq = 0;
    const load = async () => {
      const my = ++seq; pre.className = ""; pre.textContent = "载入中…";
      try {
        const r = await api(`/api/console/session/${encodeURIComponent(id)}/log?name=${encodeURIComponent(selName.value)}&tail=${selTail.value}`, { text: true, timeout: 10000 });
        if (my !== seq) return;
        if (!r.ok) { let e = `HTTP ${r.status}`; try { e = errText({ status: r.status, data: JSON.parse(r.data) }); } catch (x) { /* plain */ } pre.className = "err"; pre.textContent = `无法读取 ${selName.value} 日志: ${e}`; return; }
        pre.textContent = r.data || "(空)"; pre.scrollTop = pre.scrollHeight;
      } catch (e) { if (my === seq) { pre.className = "err"; pre.textContent = "请求失败: " + netMsg(e); } }
    };
    selName.addEventListener("change", load); selTail.addEventListener("change", load);
    openModal("会话日志 · " + id, h("div", null, h("div", { class: "tools" }, selName, selTail, h("button", { type: "button", class: "btn sm", onclick: load }, "刷新")), pre));
    load();
  }

  function openHistory() {
    const tb = h("tbody");
    const fill = () => {
      tb.replaceChildren(...(SESS.length ? SESS.map((s) => {
        const reasons = s.failure_reasons || [];
        const stLv = { COMPLETE: "ok", FAILED: "fail", RECORDING: "rec", FINALIZING: "warn" }[s.state] || "mute";
        return h("tr", { class: "row", onclick: () => openSession(s.id) },
          h("td", { class: "num" }, ftime(s.started_utc)),
          h("td", null, s.name || s.id, s.read_only ? h("span", { class: "aux" }, "  只读") : null, reasons.length ? h("small", null, reasons.join("；")) : null),
          h("td", { class: "r num" }, fdur(s.duration_s)), h("td", { class: "r num" }, fbytes(s.total_bytes ?? s.bag_bytes)),
          h("td", null, h("span", { class: "tag " + tagCls[stLv], title: `${s.record_status}${s.stop_reason ? " · " + s.stop_reason : ""}` }, STATE_CN[s.state] || s.state)),
          h("td", null, chip({ pass: "ok", warn: "warn", fail: "fail", none: "mute" }[s.quality], s.quality === "none" ? "—" : s.quality.toUpperCase())),
          h("td", null, chip({ complete: "ok", running: "info", pending: "info", failed: "fail", missing: "fail", none: "mute" }[s.delivery], { complete: "已交付", running: "交付中", pending: "等待", failed: "失败", missing: "缺失", none: "—" }[s.delivery] || s.delivery)),
          h("td", null, h("div", { class: "acts" },
            h("button", { type: "button", class: "btn sm", onclick: (e) => { e.stopPropagation(); openLogs(s.id); } }, "日志"),
            h("button", { type: "button", class: "btn sm", onclick: (e) => { e.stopPropagation(); openSession(s.id); } }, "报告"),
            h("button", { type: "button", class: "btn sm", onclick: (e) => { e.stopPropagation(); openDir(s.id); } }, "打开目录"),
            s.actions && s.actions.export ? h("button", { type: "button", class: "btn sm", title: "导出完整数据包（ZIP64，含原始 Bag）或质量报告包", onclick: (e) => { e.stopPropagation(); openExport(s); } }, "导出") : null)));
    }) : [h("tr", null, h("td", { colspan: 8, class: "aux" }, "暂无会话")) ]));
    };
    fill();
    openModal(`历史录制（${SESS.length}）`, h("table", null, h("thead", null, h("tr", null, ["采集时间", "会话名称", "录制时长", "数据大小", "录制状态", "质量", "交付", "操作"].map((t, i) => h("th", { class: i === 2 || i === 3 ? "r" : "" }, t)))), tb));
  }
  // ------------------------------------------------------------ export (V1.2): background ZIP64 job, progress, download
  const EXP_PHASE = { preparing: "准备中", packing: "打包中", finalizing: "收尾中", done: "已完成", failed: "失败", cancelled: "已取消" };
  function openExport(s) {
    const list = h("div", { class: "explist" }), msg = h("div", { class: "aux" }, "");
    let timer = null, alive = true;
    const start = async (mode) => {
      msg.textContent = "正在创建导出任务…";
      const r = await api("/api/console/export", { method: "POST", body: { session: s.id, mode }, timeout: 15000 });
      msg.textContent = r.ok ? "" : "无法开始导出：" + errText(r);
      if (r.ok) ulog("INFO", `开始导出${mode === "full" ? "完整数据包" : "质量报告包"}: ${s.name || s.id}`);
      refresh();
    };
    const cancel = async (eid) => { const r = await api("/api/console/export/cancel", { method: "POST", body: { export_id: eid } }); if (!r.ok) msg.textContent = "取消失败：" + errText(r); refresh(); };
    const card = (mode, title, sub, size) => h("div", { class: "expopt" }, h("b", null, title), h("div", { class: "aux" }, sub), h("div", { class: "aux num" }, size),
      h("button", { type: "button", class: "btn" + (mode === "full" ? " primary" : ""), onclick: () => start(mode) }, "开始导出"));
    async function refresh() {
      if (!alive || $("#modal").hidden) { alive = false; clearInterval(timer); return; }
      const r = await api(`/api/console/exports?session=${encodeURIComponent(s.id)}`, { timeout: 4000 });
      if (!r.ok || !r.data) return;
      const rows = (r.data.exports || []).map((e) => {
        const run = ["preparing", "packing", "finalizing"].includes(e.phase), pct = e.bytes_total ? Math.min(100, Math.round(100 * e.bytes_done / e.bytes_total)) : 0;
        const dl = (n) => `/api/console/export/download?name=${encodeURIComponent(n)}`;
        return h("div", { class: "exprow" },
          h("div", { class: "exphead" }, h("b", null, e.mode === "full" ? "完整数据包" : "质量报告包"), h("span", { class: "tag " + tagCls[{ done: "ok", failed: "fail", cancelled: "mute" }[e.phase] || "info"] }, EXP_PHASE[e.phase] || e.phase),
            h("span", { class: "grow" }), h("span", { class: "aux num" }, run ? `${fbytes(e.bytes_done)} / ${fbytes(e.bytes_total)} · ${e.elapsed_s ?? 0}s` : e.size ? fbytes(e.size) : "")),
          run ? h("div", { class: "bar" }, h("i", { style: `width:${pct}%` })) : null,
          run ? h("div", { class: "aux ell" }, (EXP_PHASE[e.phase] || "") + (e.current ? " · " + e.current : "")) : null,
          e.phase === "failed" ? h("div", { class: "errbox" }, e.error || "导出失败") : null,
          e.phase === "done" ? h("div", { class: "expdl" }, h("a", { class: "btn primary", href: dl(e.file), download: e.file }, "下载 ZIP"), h("a", { class: "btn", href: dl(e.sha256_file), download: e.sha256_file }, "SHA256 文件"),
            h("span", { class: "aux mono", title: e.sha256 }, "SHA256 " + String(e.sha256 || "").slice(0, 16) + "…")) : null,
          run ? h("div", { class: "expdl" }, h("button", { type: "button", class: "btn", onclick: () => cancel(e.export_id) }, "取消导出"), h("span", { class: "aux" }, "取消只清理临时文件，原始数据不受影响")) : null);
      });
      list.replaceChildren(...(rows.length ? rows : [h("div", { class: "aux" }, "尚无导出记录")]));
    }
    const body = h("div", null, h("div", { class: "expopts" },
      card("full", "完整数据包", "原始 rosbag2（含 metadata.yaml）+ 质量报告 + 原始 SHA256SUMS + 数据契约 + 话题配置 + 离线 HTML；无压缩 ZIP64，解压后可直接校验与播放。", `约 ${fbytes(s.total_bytes ?? s.bag_bytes)}`),
      card("report", "质量报告", "不含 Bag 的小型包：离线 quality_report.html、quality_report.json、manifest、数据契约、话题配置、README、SHA256SUMS。", "< 1 MB")), msg, h("div", { class: "sub" }, "导出记录"), list);
    openModal(`导出 · ${s.name || s.id}`, body, [h("button", { type: "button", class: "btn", onclick: () => { alive = false; clearInterval(timer); openHistory(); } }, "返回历史录制")]);
    refresh(); timer = setInterval(refresh, 1000);
  }
  // ------------------------------------------------------------ reference.yaml (independent measurements for absolute-accuracy validation)
  async function openReference(sm) {
    const ta = h("textarea", { class: "refta", spellcheck: "false", rows: 18, "aria-label": "reference.yaml" }), st = h("div", { class: "aux" }, "载入中…"), msg = h("div", { class: "errbox", hidden: true });
    const body = h("div", null, h("div", { class: "aux" }, "独立实测数据（卷尺 / 激光 / 全站仪等）。保存时校验格式，并记录 SHA256；原录制数据与交付清单不受影响。事件标记编号见 markers。"), ta, msg, st);
    let loaded = null;
    const showSt = (g) => { st.className = "aux"; st.textContent = g.present ? `已保存 · SHA256 ${String(g.sha256).slice(0, 16)}… · ${g.ok ? "校验通过" : "校验失败：" + (g.errors || []).join("；")}` : "尚未录入（当前为模板，修改后保存）"; if (g.present && !g.ok) st.className = "aux bad"; };
    const load = async () => { const r = await api(`/api/console/session/${encodeURIComponent(sm.id)}/reference`); if (r.ok) { loaded = r.data; ta.value = loaded.text; showSt(loaded); ta.readOnly = !!loaded.read_only; } else st.textContent = "读取失败：" + errText(r); };
    const save = h("button", { type: "button", class: "btn primary", onclick: async () => {
      msg.hidden = true; const r = await api("/api/console/reference", { method: "POST", body: { session: sm.id, text: ta.value }, timeout: 10000 });
      if (!r.ok) { msg.hidden = false; msg.textContent = errText(r); return; }
      ulog("INFO", `参考数据已保存（SHA256 ${r.data.sha256.slice(0, 12)}…）`); await load(); if (r.data.warnings && r.data.warnings.length) { msg.hidden = false; msg.className = "errbox warnbox"; msg.textContent = "已保存。建议：" + r.data.warnings.join("；"); }
    } }, "保存");
    openModal(`参考数据 · ${sm.name || sm.id}`, body, [h("button", { type: "button", class: "btn", onclick: () => { ta.value = loaded ? loaded.text : ta.value; } }, "还原"), save]);
    load();
  }
  async function openDir(id) {
    try {
      const r = await api("/api/console/open", { method: "POST", body: { session: id } });
      if (!r.ok) { ulog("ERROR", "打开目录被拒绝: " + errText(r)); return; }
      const d = r.data || {};
      if (d.ok) ulog("INFO", "已打开目录: " + d.opened);
      else ulog("WARN", `无法自动打开目录${d.error ? "（" + d.error + "）" : ""}，路径: ${d.path || "(后端未返回)"}`);
    } catch (e) { ulog("ERROR", "打开目录请求失败: " + netMsg(e)); }
  }

  /* ---- session detail (delivery / quality checks / manual actions) */
  let detTimer = null;
  async function openSession(id) {
    const body = h("div", null, "载入中…");
    const bar = h("div", { class: "tools" });
    const box = openModal("录制详情 · " + id, h("div", null, bar, body));
    const load = async () => {
      try {
        const r = await api("/api/console/session/" + encodeURIComponent(id), { timeout: 8000 });
        if (!r.ok) { body.replaceChildren(h("div", { class: "errbox" }, "无法读取会话: " + errText(r))); return; }
        renderDetail(id, r.data, bar, body);
      } catch (e) { body.replaceChildren(h("div", { class: "errbox" }, "请求失败: " + netMsg(e))); }
    };
    await load();
    clearInterval(detTimer); detTimer = setInterval(() => { if ($("#modal").hidden || !$("#modal").contains(box)) { clearInterval(detTimer); return; } load(); }, 3000);
  }
  async function sessionAction(id, kind, label, extra) {
    if (S && S.job) { ulog("WARN", `${label} 未执行：另一任务正在运行 (${S.job.kind})`); return; }
    ulog("INFO", `请求${label}: ${id}`);
    const d = await post("/api/console/" + kind, Object.assign({ session: id }, extra || {}), label);
    return d;
  }
  function renderDetail(id, D, bar, body) {
    const sg = sig(D); if (body.dataset.sig === sg) return; body.dataset.sig = sg;
    const sm = D.summary, p = D.panel || {}, a = sm.actions || {}, dl = p.delivery || {}, tt = p.totals || {};
    const busyNow = !!(S && S.job);
    bar.replaceChildren(
      h("button", { type: "button", class: "btn", disabled: !a.deliver || busyNow, onclick: () => sessionAction(id, "deliver", "重试交付") }, "重试交付"),
      h("button", { type: "button", class: "btn", disabled: !a.verify || busyNow, onclick: () => sessionAction(id, "verify", "SHA256 校验") }, "校验 SHA256"),
      h("button", { type: "button", class: "btn", disabled: !a.inspect || busyNow, title: "inspect 使用独立输出目录，不修改交付目录", onclick: () => sessionAction(id, "inspect", "质量检测") }, "质量检测"),
      h("button", { type: "button", class: "btn", onclick: () => openLogs(id, D.logs) }, "查看日志"),
      h("button", { type: "button", class: "btn", onclick: () => openDir(id) }, "打开目录"),
      a.export ? h("button", { type: "button", class: "btn", onclick: () => openExport(sm) }, "导出…") : null,
      h("button", { type: "button", class: "btn", title: "录入独立实测参考数据（reference.yaml，带 SHA256）", onclick: () => openReference(sm) }, "参考数据"),
      D.recovery && D.recovery.repair_available ? h("button", { type: "button", class: "btn danger", style: "flex:none", onclick: () => openRepair(id, D.recovery) }, "人工恢复") : null,
      h("span", { class: "aux" }, "质量检测输出到控制台独立目录，不修改会话目录；结果写入底部日志。"));
    const parts = [];
    parts.push(h("div", { class: "tools" }, chip(dl.level, "交付 " + String(dl.level || "?").toUpperCase()), h("span", null, dl.text || ""),
      h("span", { class: "grow" }), h("span", { class: "tag " + tagCls[{ COMPLETE: "ok", FAILED: "fail", RECORDING: "rec", FINALIZING: "warn" }[sm.state] || "mute"] }, STATE_CN[sm.state] || sm.state),
      h("span", { class: "aux mono" }, `${sm.record_status || ""}${sm.stop_reason ? " · " + sm.stop_reason : ""}`)));
    parts.push(h("div", { class: "totals num" }, h("span", null, "消息数 ", h("b", null, num(tt.messages) ? tt.messages.toLocaleString("en-US") : "–")), h("span", null, "数据大小 ", h("b", null, fbytes(tt.data_bytes))),
      h("span", null, "Bag ", h("b", null, fbytes(tt.bag_bytes))), h("span", null, "时长 ", h("b", null, fdur(sm.duration_s)))));
    const finds = p.findings || [];
    parts.push(h("div", { class: "sub" }, `WARN / FAIL 原因 (${finds.length})`));
    parts.push(finds.length ? h("ul", { class: "list" }, finds.map((f) => h("li", null, chip(f.level, String(f.level).toUpperCase()), h("span", null, f.msg, f.id ? h("small", { class: "mono" }, f.id) : null)))) : h("div", { class: "aux" }, "无"));
    parts.push(h("div", { class: "sub" }, "检查项（点击展开详情）"));
    parts.push(...(p.checks || []).map((c) => {
      const d = h("details", { class: "chk-d" });
      d.append(h("summary", null, chip(c.level, String(c.level).toUpperCase()), h("b", null, c.title), h("span", { class: "sumtxt", title: c.summary || "" }, c.summary || "")));
      d.append(h("div", { class: "dk" }, (c.details || []).flatMap((kv) => [h("span", null, kv.k), h("span", { class: "num" }, kv.v)])));
      return d;
    }));
    const streams = p.streams || [];
    if (streams.length) {
      parts.push(h("div", { class: "sub" }, "数据流（频率 / 丢失率）"));
      parts.push(h("table", null, h("thead", null, h("tr", null, ["角色", "消息数", "送达/名义 Hz", "丢失 %", "状态"].map((t, i) => h("th", { class: i && i < 4 ? "r" : "" }, t)))),
        h("tbody", null, streams.map((s) => h("tr", { title: s.topic || "" }, h("td", null, s.role, s.note ? h("small", null, s.note) : null), h("td", { class: "r num" }, num(s.count) ? s.count.toLocaleString("en-US") : "–"),
          h("td", { class: "r num" }, `${fnum(s.delivered_hz, 1)} / ${fnum(s.nominal_hz, 0)}`), h("td", { class: "r num" }, fnum(s.loss_pct, 2)), h("td", null, chip(s.level, String(s.level).toUpperCase())))))));
    }
    const ins = D.inspect;
    if (ins) parts.push(h("div", { class: "sub" }, `最近一次质量检测: ${ins.result} @ ${ftime(ins.at)}`), h("div", { class: "aux mono" }, ins.diagnostics_path || ""));
    body.replaceChildren(...parts);
  }
  function openRepair(id, rec) {
    const phrase = rec.repair_confirm_phrase || "";
    const inp = h("input", { type: "text", spellcheck: "false", autocomplete: "off", "aria-label": "确认短语", placeholder: "输入上方短语" });
    const go = h("button", { type: "button", class: "btn danger", style: "flex:none", disabled: true }, "执行人工恢复");
    inp.addEventListener("input", () => { go.disabled = !(phrase && inp.value === phrase); });
    go.addEventListener("click", async () => {
      if (inp.value !== phrase) return; go.disabled = true;
      const d = await sessionAction(id, "repair", "人工恢复", { confirm: inp.value });
      if (d) closeModal(); else go.disabled = false;
    });
    openModal("人工恢复 · " + id, h("div", null,
      h("p", null, "此操作会", h("b", null, "写入"), " metadata.yaml / manifest 等恢复文件。原始 DB3 数据文件", h("b", null, "不会被修改或删除"), "。"),
      (rec.preserved_db3 || []).length ? h("p", null, "保留的原始 DB3：", h("span", { class: "mono" }, rec.preserved_db3.join(", "))) : null,
      (rec.notes || []).length ? h("ul", null, rec.notes.map((n) => h("li", null, n))) : null,
      h("p", null, "请手动输入下面的确认短语（需完全一致）才能启用按钮："), h("p", null, h("code", { class: "phrase" }, phrase)), inp),
      [h("button", { type: "button", class: "btn", onclick: closeModal }, "取消"), go], true);
    inp.focus();
  }

  /* ------------------------------------------------------------ start */
  (async function init() {
    try { const t = await (await fetch("/api/console/token", { cache: "no-store" })).json(); if (t.token) TOKEN = t.token; } catch (e) { /* keep meta token */ }
    logBody.replaceChildren(h("div", { class: "empty" }, "正在读取日志…"));
    stateTick(); sessTick(); pollLog();
    const w = setInterval(() => { if (S && S.defaults && !defaultsApplied) { defaultsApplied = true; if (!inName.value) inName.placeholder = S.defaults.name; if (!inDur.value) inDur.value = S.defaults.duration_s; validate(); updateButtons(); clearInterval(w); } }, 200);
  })();
})();
