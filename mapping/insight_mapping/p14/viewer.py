"""Self-contained interactive 3-D viewer (single HTML file, raw WebGL, no external scripts / no network).

Point cloud (quantised int16 positions + uint8 colours, base64-embedded) + trajectory polyline.
Controls: left-drag orbit, right-drag / shift-drag pan, wheel zoom, +/- point size, 't' toggle trajectory, 'r' reset.
"""
from __future__ import annotations

import base64
import json
from pathlib import Path

import numpy as np

_HTML = r"""<!doctype html><html><head><meta charset="utf-8"><title>__TITLE__</title>
<style>html,body{margin:0;height:100%;background:#181818;overflow:hidden;font:13px sans-serif;color:#ddd}
#c{width:100%;height:100%;display:block}#hud{position:absolute;left:10px;top:8px;background:#0008;padding:6px 9px;border-radius:4px;max-width:46em}</style></head>
<body><canvas id="c"></canvas><div id="hud"><b>__TITLE__</b><br>__INFO__<br>
<span style="color:#aaa">drag: orbit · right/shift-drag: pan · wheel: zoom · +/-: point size · t: trajectory · r: reset</span></div>
<script>
const D=__DATA__;
function b64(s,T){const b=atob(s),u=new Uint8Array(b.length);for(let i=0;i<b.length;i++)u[i]=b.charCodeAt(i);return new T(u.buffer)}
const P=b64(D.pos,Int16Array),C=b64(D.col,Uint8Array),TR=b64(D.traj,Float32Array);const N=P.length/3;
const cv=document.getElementById('c'),gl=cv.getContext('webgl',{antialias:true});
function sh(t,s){const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);return o}
function prog(vs,fs){const p=gl.createProgram();gl.attachShader(p,sh(gl.VERTEX_SHADER,vs));gl.attachShader(p,sh(gl.FRAGMENT_SHADER,fs));gl.linkProgram(p);return p}
const pp=prog(`attribute vec3 p;attribute vec3 c;uniform mat4 M;uniform vec3 s,o;uniform float ps;varying vec3 vc;
void main(){vec3 w=p*s+o;gl_Position=M*vec4(w,1.);gl_PointSize=ps;vc=c;}`,`precision mediump float;varying vec3 vc;void main(){gl_FragColor=vec4(vc,1.);}`);
const lp=prog(`attribute vec3 p;uniform mat4 M;void main(){gl_Position=M*vec4(p,1.);}`,`precision mediump float;uniform vec3 k;void main(){gl_FragColor=vec4(k,1.);}`);
function buf(a){const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,a,gl.STATIC_DRAW);return b}
const bp=buf(P),bc=buf(C),bt=buf(TR);
let yaw=-0.8,pitch=0.6,dist=D.radius*2.2,tgt=D.center.slice(),ps=2,showT=true;
function mul(a,b){const r=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;for(let k=0;k<4;k++)s+=a[k*4+j]*b[i*4+k];r[i*4+j]=s}return r}
function view(){const ex=tgt[0]+dist*Math.cos(pitch)*Math.cos(yaw),ey=tgt[1]+dist*Math.cos(pitch)*Math.sin(yaw),ez=tgt[2]+dist*Math.sin(pitch);
 let f=[tgt[0]-ex,tgt[1]-ey,tgt[2]-ez];let l=Math.hypot(...f);f=f.map(x=>x/l);let u=[0,0,1];
 let s=[f[1]*u[2]-f[2]*u[1],f[2]*u[0]-f[0]*u[2],f[0]*u[1]-f[1]*u[0]];l=Math.hypot(...s);s=s.map(x=>x/l);
 u=[s[1]*f[2]-s[2]*f[1],s[2]*f[0]-s[0]*f[2],s[0]*f[1]-s[1]*f[0]];
 return {m:new Float32Array([s[0],u[0],-f[0],0,s[1],u[1],-f[1],0,s[2],u[2],-f[2],0,-(s[0]*ex+s[1]*ey+s[2]*ez),-(u[0]*ex+u[1]*ey+u[2]*ez),(f[0]*ex+f[1]*ey+f[2]*ez),1]),s,u}}
function persp(){const a=cv.width/cv.height,n=dist*0.01,fr=dist*20,t=1/Math.tan(0.5);return new Float32Array([t/a,0,0,0,0,t,0,0,0,0,(fr+n)/(n-fr),-1,0,0,2*fr*n/(n-fr),0])}
function draw(){cv.width=innerWidth*devicePixelRatio;cv.height=innerHeight*devicePixelRatio;gl.viewport(0,0,cv.width,cv.height);
 gl.clearColor(.094,.094,.094,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.enable(gl.DEPTH_TEST);
 const M=mul(persp(),view().m);
 gl.useProgram(pp);gl.uniformMatrix4fv(gl.getUniformLocation(pp,'M'),false,M);gl.uniform3fv(gl.getUniformLocation(pp,'s'),D.scale);
 gl.uniform3fv(gl.getUniformLocation(pp,'o'),D.offset);gl.uniform1f(gl.getUniformLocation(pp,'ps'),ps*devicePixelRatio);
 let a=gl.getAttribLocation(pp,'p');gl.bindBuffer(gl.ARRAY_BUFFER,bp);gl.enableVertexAttribArray(a);gl.vertexAttribPointer(a,3,gl.SHORT,false,0,0);
 let b=gl.getAttribLocation(pp,'c');gl.bindBuffer(gl.ARRAY_BUFFER,bc);gl.enableVertexAttribArray(b);gl.vertexAttribPointer(b,3,gl.UNSIGNED_BYTE,true,0,0);
 gl.drawArrays(gl.POINTS,0,N);gl.disableVertexAttribArray(b);
 if(showT&&TR.length){gl.useProgram(lp);gl.uniformMatrix4fv(gl.getUniformLocation(lp,'M'),false,M);gl.uniform3fv(gl.getUniformLocation(lp,'k'),[1,.85,0]);
  let q=gl.getAttribLocation(lp,'p');gl.bindBuffer(gl.ARRAY_BUFFER,bt);gl.enableVertexAttribArray(q);gl.vertexAttribPointer(q,3,gl.FLOAT,false,0,0);
  gl.disable(gl.DEPTH_TEST);gl.drawArrays(gl.LINE_STRIP,0,TR.length/3);}}
let drag=null;cv.oncontextmenu=e=>e.preventDefault();
cv.onmousedown=e=>{drag={x:e.clientX,y:e.clientY,pan:e.button==2||e.shiftKey}};onmouseup=()=>drag=null;
onmousemove=e=>{if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;
 if(drag.pan){const v=view(),k=dist*0.0015;for(let i=0;i<3;i++)tgt[i]+=-v.s[i]*dx*k+v.u[i]*dy*k}else{yaw-=dx*0.006;pitch=Math.max(-1.55,Math.min(1.55,pitch+dy*0.006))}draw()};
cv.onwheel=e=>{e.preventDefault();dist*=Math.exp(e.deltaY*0.001);draw()};
onkeydown=e=>{if(e.key=='+'||e.key=='=')ps=Math.min(ps+1,12);if(e.key=='-')ps=Math.max(ps-1,1);if(e.key=='t')showT=!showT;
 if(e.key=='r'){yaw=-0.8;pitch=0.6;dist=D.radius*2.2;tgt=D.center.slice()}draw()};onresize=draw;draw();
</script></body></html>"""


def write_viewer(html_path, points, colors, traj_xyz=None, title="map", info="", max_points=1_500_000, seed=0):
    P = np.asarray(points, np.float64); C = np.asarray(colors, np.float64)
    if len(P) > max_points:
        i = np.random.default_rng(seed).choice(len(P), max_points, replace=False); P, C = P[i], C[i]
    lo, hi = P.min(0), P.max(0)
    scale = np.maximum(hi - lo, 1e-6) / 65000.0; off = (lo + hi) / 2
    q = np.round((P - off) / scale).astype(np.int16)
    c = np.clip(np.round(C * 255), 0, 255).astype(np.uint8)
    tr = np.asarray(traj_xyz if traj_xyz is not None else np.zeros((0, 3)), np.float32)
    if len(tr) > 20000:
        tr = tr[:: int(np.ceil(len(tr) / 20000))]
    lo5, hi95 = np.percentile(P, 2, axis=0), np.percentile(P, 98, axis=0)
    data = {"pos": base64.b64encode(q.tobytes()).decode(), "col": base64.b64encode(c.tobytes()).decode(),
            "traj": base64.b64encode(tr.tobytes()).decode(), "scale": scale.tolist(), "offset": off.tolist(),
            "center": ((lo5 + hi95) / 2).tolist(), "radius": float(np.linalg.norm(hi95 - lo5) / 2)}
    html = _HTML.replace("__DATA__", json.dumps(data)).replace("__TITLE__", title).replace("__INFO__", info)
    Path(html_path).write_text(html)
    return {"points": int(len(P)), "bytes": len(html)}
