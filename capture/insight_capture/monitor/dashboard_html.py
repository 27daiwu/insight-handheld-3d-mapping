"""Single-page dashboard (no external assets, no CDN, works offline)."""

TOKEN = ""

_PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><title>Insight 9 monitor</title>
<style>
body{font:13px/1.35 system-ui,sans-serif;background:#14171c;color:#d8dde6;margin:0;padding:10px}
h1{font-size:16px;margin:0 0 6px} .row{display:flex;gap:10px;flex-wrap:wrap}
.card{background:#1d222a;border:1px solid #2c333f;border-radius:6px;padding:8px}
.pane{width:310px} .pane img{width:100%;background:#000;display:block;min-height:120px;object-fit:contain;max-height:300px}
.pane .cap{font-size:11px;color:#9aa4b2;margin-top:3px;min-height:28px}
table{border-collapse:collapse;width:100%} th,td{padding:2px 6px;text-align:right;border-bottom:1px solid #2c333f;white-space:nowrap}
th:nth-child(-n+2),td:nth-child(-n+2){text-align:left} th{color:#9aa4b2;font-weight:600}
.ok{color:#5fd38d}.slow{color:#f0b64a}.stale,.no_data{color:#ef6b6b}.mut{color:#9aa4b2}
button{background:#2a3340;color:#d8dde6;border:1px solid #3a4556;border-radius:4px;padding:4px 10px;cursor:pointer}
button:hover{background:#344052} .warn{color:#f0b64a} .big{font-size:15px;font-weight:600}
</style></head><body>
<h1>Insight 9 capture monitor <span class="mut" id="sub"></span></h1>
<div class="row" id="panes"></div>
<div class="row" style="margin-top:10px">
 <div class="card" style="min-width:330px" id="rec"></div>
 <div class="card" id="ctl">
   <button id="bpause">Pause preview</button> <button id="bmode">Depth: gray</button>
   <button id="bopen">Open dataset folder</button><div class="mut" id="msg" style="margin-top:4px"></div>
   <div class="mut" style="margin-top:6px;max-width:300px">Preview is display-only and down-sampled; the recording is a separate process and always stores every message. Pausing or closing this page does not affect it.</div>
 </div>
</div>
<div class="card" style="margin-top:10px"><table id="tbl"></table></div>
<div class="mut" id="foot" style="margin-top:8px"></div>
<script>
const TOKEN="__TOKEN__"; const ROLES=[["stereo_left","Left (mono8)"],["stereo_right","Right (mono8)"],["rgb","RGB (JPEG)"],["depth","Depth (mono16)"]];
let paused=false, dmode="gray", hz=5;
const $=id=>document.getElementById(id);
$("panes").innerHTML=ROLES.map(([r,t])=>`<div class="card pane"><div>${t}</div><img id="img_${r}" alt=""><div class="cap" id="cap_${r}"></div></div>`).join("");
function loop(role){const img=$("img_"+role);
  const next=()=>setTimeout(go,1000/hz);
  function go(){ if(paused){setTimeout(go,500);return;}
    fetch(`/api/frame/${role}?_=${Date.now()}`,{cache:"no-store"}).then(async r=>{
      const info=r.headers.get("X-Preview-Info"), age=r.headers.get("X-Frame-Age-S"), pv=r.headers.get("X-Preview");
      const b=await r.blob(); const u=URL.createObjectURL(b); const old=img.src; img.src=u; if(old.startsWith("blob:"))URL.revokeObjectURL(old);
      let c=""; if(pv)c=pv; else{ try{const i=JSON.parse(info); c=`${i.kind} ${i.width||""}x${i.height||""} · age ${(+age).toFixed(2)}s`; if(i.range_raw_counts)c+=`<br>relative scale p1–p99 = ${i.range_raw_counts[0]}…${i.range_raw_counts[1]} raw counts (unit unverified [?])`;}catch(e){c="age "+age}}
      $("cap_"+role).innerHTML=c; next(); }).catch(()=>setTimeout(go,1000));}
  go();}
ROLES.forEach(([r])=>loop(r));
const f=(x,d=1)=>x==null?"–":(+x).toFixed(d);
async function poll(){
 try{const s=await (await fetch("/api/stats",{cache:"no-store"})).json();
  const d=s.discovery||{}; $("sub").textContent=d.found?`prefix ${d.prefix}`:"camera topics not found yet";
  hz=Math.max(0.5,s.preview.hz||5); paused=!s.preview.enabled; $("bpause").textContent=paused?"Resume preview":"Pause preview";
  dmode=s.preview.depth_mode; $("bmode").textContent="Depth: "+dmode;
  const h=`<tr><th>role</th><th>topic</th><th>nominal Hz</th><th>delivered Hz</th><th>recv Hz</th><th>count</th><th>recv interval ms p50/max</th><th>stamp jitter ms</th><th>stamp max gap ms</th><th>last rx (age s)</th><th>status</th></tr>`;
  $("tbl").innerHTML=h+s.topics.map(t=>{const ri=t.recv_interval_ms||{};return `<tr><td>${t.role}</td><td>${t.topic.replace(/^\/camera\/camera/,"…")}</td><td>${f(t.nominal_hz,0)}</td><td>${f(t.delivered_hz,2)}</td><td>${f(t.recv_rate_hz,2)}</td><td>${t.count}</td><td>${f(ri.p50)}/${f(ri.max)}</td><td>${f(t.stamp_jitter_ms,2)}</td><td>${f(t.stamp_max_gap_ms)}</td><td>${t.last_wall_ns?new Date(t.last_wall_ns/1e6).toLocaleTimeString():"–"} (${f(t.age_s,1)})</td><td class="${t.status}">${t.status}</td></tr>`}).join("");
  const r=s.recorder, se=r.session; let html="<div class='big'>Recorder</div>";
  if(!se) html+="<div class='mut'>no session found</div>"; else{
   const el=se.elapsed_s==null?"–":new Date(se.elapsed_s*1000).toISOString().substr(11,8);
   html+=`<div>${r.active?"<span class='ok'>● RECORDING</span>":"idle (last session)"} · <b>${se.id}</b></div>
   <div>state: ${se.state||"–"} ${se.stop_reason?("("+se.stop_reason+")"):""}</div>
   <div>duration: <b>${el}</b> · bag size: <b>${f(se.bag_bytes/1e9,3)} GB</b> · write: <b>${se.write_bytes_per_s==null?"–":f(se.write_bytes_per_s/1e6,1)} MB/s</b></div>
   <div>heartbeat age: ${f(se.heartbeat_age_s,1)} s · firmware ${se.firmware||"–"} · depth ${se.depth_enabled}</div>
   <div>delivery: ${se.delivery?se.delivery.status:"–"}</div>`;}
  const dk=r.disk||{}; html+=`<div>disk free: <b class="${(dk.free_gb||0)<20?"warn":""}">${f(dk.free_gb,1)} GB</b> <span class="mut">(${dk.path||""})</span></div>`;
  $("rec").innerHTML=html;
  $("foot").innerHTML=(s.errors&&s.errors.length?`<span class="warn">monitor messages: ${s.errors.join(" | ")}</span><br>`:"")+"delivered Hz = mean rate from header stamps (DATA_CONTRACT §5.1); rates use the monitor's monotonic clock over the last 10 s. Depth unit and VIO pose semantics are unverified ([?]) and not interpreted here.";
 }catch(e){ $("sub").textContent="monitor API unreachable"; }
 setTimeout(poll,1000);}
poll();
async function post(p,b){const r=await fetch(p,{method:"POST",headers:{"Content-Type":"application/json","X-Monitor-Token":TOKEN},body:JSON.stringify(b)});return r.json();}
$("bpause").onclick=()=>post("/api/preview",{enabled:paused});
$("bmode").onclick=()=>post("/api/preview",{depth_mode:dmode=="gray"?"turbo":"gray"});
$("bopen").onclick=async()=>{const j=await post("/api/open_dataset",{});$("msg").textContent=j.opened?("opened "+j.opened):("cannot open: "+(j.error||"")+" "+(j.path||""));};
</script></body></html>"""


def render(token: str) -> str:
    return _PAGE.replace("__TOKEN__", token)
