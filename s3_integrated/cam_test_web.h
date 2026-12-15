#pragma once
// Camera-only test recorder (bench / static measurements). Included after cube_auto_web.h.
//   GET /cam               : Camera Test Recorder page (no drive / gripper controls at all)
//   GET /cam/log?since=SEQ : every camera frame with sequence > SEQ from the 32-frame ring
//                            (all valid boxes + strongest raw box + perf), so a 4 Hz poll
//                            still records every frame and reports real camera drops only.
// Min score / Center X are changed from the page via the existing POST /auto/cfg.
// Each request counts as one Top Hat packet: bench only (TEST_WITHOUT_TOPHAT=1), close before SP checkoff.

static const char CAM_PAGE[] PROGMEM = R"CAMHTML(<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Camera Test Recorder</title>
<style>
  body{font:15px system-ui,sans-serif;max-width:1100px;margin:12px auto;padding:10px;background:#0e151f;color:#eef4fa}
  h1{font-size:1.25rem;margin:0 0 6px} h2{font-size:1rem;margin:0 0 8px;color:#8bd7ff}
  .row{display:flex;flex-wrap:wrap;gap:12px;align-items:flex-start;margin-top:10px}
  .card{background:#182230;border:1px solid #2b3b50;border-radius:10px;padding:12px}
  button,a,select,input{font:inherit;margin:3px;padding:8px 11px;border-radius:8px;border:1px solid #3c4f66;background:#1f2c3d;color:#eef4fa}
  button{cursor:pointer} input{width:80px;background:#0f1620;font-family:monospace}
  input#lbl{width:150px}
  button.go{background:#1b7f4b;border-color:#28a865;font-weight:650}
  button.go.on{background:#7a5a12;border-color:#d8a52a}
  button.cap{background:#2d4ea3;border-color:#537be3;font-weight:650}
  button.rec.on{background:#c9382b;border-color:#ff6b5e}
  a{display:inline-block;text-decoration:none;color:#8bd7ff}
  canvas{background:#090d14;border:1px solid #3c4f66;border-radius:8px;display:block}
  .meta{font:12.5px monospace;color:#a8bfd6;margin-top:6px;line-height:1.5;white-space:pre}
  .warn{font-size:13px;color:#ffd078;margin:4px 0}
  table{border-collapse:collapse;font:12px monospace;width:100%}
  th,td{padding:4px 6px;border-bottom:1px solid #263447;text-align:right;white-space:nowrap}
  th{color:#8bd7ff;position:sticky;top:0;background:#182230}
  td.l,th.l{text-align:left}
  td.bad{color:#ff8a80} td.good{color:#7ee2a8}
  #prog{font:13px monospace;color:#ffd078;margin-left:6px}
  label{font-size:12.5px;color:#b8c7d9}
</style>
<h1>📷 Camera Test Recorder</h1>
<div>
  <a href="/s3/auto">← /auto</a> <a href="/s3/log">/log</a>
  <button id="liveBtn" class="go" onclick="toggleLive()">▶ Live</button>
  <select id="hz" onchange="if(live){toggleLive();toggleLive();}">
    <option value="250">poll 4 Hz</option><option value="150">poll 6.7 Hz</option>
    <option value="500">poll 2 Hz</option><option value="1000">poll 1 Hz</option></select>
  <button id="recBtn" class="rec" onclick="toggleRec()">● Free Record</button>
  <button onclick="dlFramesCSV()">⬇ Frames CSV</button>
  <button onclick="dlPointsCSV()">⬇ Points CSV</button>
  <button onclick="dlJSON()">⬇ JSON</button>
  <button onclick="copySummary()">📋 Copy Summary</button>
  <button onclick="clearAll()">Clear All</button>
</div>
<p class="warn">Bench only: every poll is a WiFi packet (Top Hat). Close this page before SP checkoff. Data is kept in this browser (localStorage) until Clear All.</p>

<div class="row">
  <div class="card">
    <canvas id="cv" width="360" height="360"></canvas>
    <div id="meta" class="meta">Press ▶ Live to start polling /cam/log</div>
  </div>
  <div class="card" style="flex:1;min-width:380px">
    <h2>Test point capture</h2>
    <div>
      <label>Label <input id="lbl" placeholder="e.g. center"></label>
      <label>Dist cm <input id="dcm" type="number" step="1"></label>
      <label>Lateral cm <input id="lcm" type="number" step="1" value="0"></label>
      <label>Frames <input id="nf" type="number" value="30" min="1"></label>
      <label>Dist step <input id="dstep" type="number" step="1" value="0" title="added to Dist after each capture"></label>
    </div>
    <div>
      <button class="cap" onclick="startCapture()">⦿ Capture Point (Enter)</button>
      <button onclick="cancelCapture()">Cancel</button>
      <span id="prog"></span>
    </div>
    <h2 style="margin-top:12px">Camera settings (POST /auto/cfg, 1 packet)</h2>
    <div>
      <label>Min score <input id="msc" type="number" min="10" max="99"></label>
      <label>Center X <input id="mcx" type="number"></label>
      <button onclick="applyCfg()">Apply</button>
      <span id="cfgMsg" class="meta"></span>
    </div>
    <div id="sess" class="meta"></div>
  </div>
</div>

<div class="card" style="margin-top:12px">
  <h2>Captured points (stats over frames; x/y/w/h use the highest-score valid box per frame)</h2>
  <div style="max-height:420px;overflow:auto">
  <table>
    <thead><tr><th>#</th><th class="l">Label</th><th>d</th><th>lat</th><th>N</th><th>det%</th><th>raw%</th><th>multi</th>
      <th>x̄±sd</th><th>dx</th><th>ȳ±sd</th><th>w%±sd</th><th>h%±sd</th><th>score x̄ [min–max]</th><th>rawSc</th>
      <th>R-edge</th><th>inf ms</th><th>fps</th><th>lost</th><th></th></tr></thead>
    <tbody id="ptBody"></tbody>
  </table>
  </div>
</div>

<script>
const $=id=>document.getElementById(id);
const cv=$('cv'),ctx=cv.getContext('2d'),CW=360;
const KEY='camtest_v1',MAX_FRAMES=15000,SAVE_FRAMES=6000;
let live=false,timer=null,inFlight=false,lastSeq=0,cfg=null,stage=0,dev='',lastT=0;
let frames=[],points=[],trail=[],rec=false,cap=null,lastFrame=null;
let st={polls:0,got:0,gap:0,err:0,reset:0,maxR:0,maxB:0};

function decode(f){
  const boxes=f.b.map(a=>({x:a[0],y:a[1],w:a[2],h:a[3],sc:a[4]}));
  let p=null; for(const q of boxes) if(!p||q.sc>p.sc) p=q;
  return {seq:f.s,at:f.a,ok:f.ok,per:f.p,pre:f.pre,inf:f.inf,post:f.post,n:f.n,raw:f.r,
          best:{x:f.bst[0],y:f.bst[1],w:f.bst[2],h:f.bst[3],sc:f.bst[4],cls:f.bst[5]},boxes,p};
}
function curTag(){return {label:$('lbl').value.trim(),d:$('dcm').value,lat:$('lcm').value};}

async function poll(){
  if(inFlight) return; inFlight=true; st.polls++;
  try{
    const r=await fetch('/s3/cam/log?since='+lastSeq,{cache:'no-store'});
    const j=await r.json();
    if(!cfg||cfg.sc!==j.cfg.sc||cfg.cx!==j.cfg.cx){ if(document.activeElement!==$('msc')) $('msc').value=j.cfg.sc; if(document.activeElement!==$('mcx')) $('mcx').value=j.cfg.cx; }
    cfg=j.cfg; stage=j.stage; dev=j.dev; lastT=j.t;
    if(j.last<lastSeq){lastSeq=0;st.reset++;}
    const tag=curTag(),pc=Date.now();
    for(const raw of j.f){
      if(raw.s<=lastSeq) continue;
      if(lastSeq && raw.s>lastSeq+1) st.gap+=raw.s-lastSeq-1;
      lastSeq=raw.s;
      ingest(Object.assign(decode(raw),{pc,cx:cfg.cx,msc:cfg.sc,imgW:cfg.w,imgH:cfg.h},cap?{label:cap.label,d:cap.d,lat:cap.lat}:tag));
    }
    draw();
  }catch(e){st.err++; $('meta').textContent='Poll error ('+st.err+') — check Team19-TopHat WiFi / S3 power';}
  finally{inFlight=false;}
}

function ingest(f){
  lastFrame=f; st.got++;
  const cand=[...f.boxes]; if(f.raw>0) cand.push(f.best);
  for(const b of cand){st.maxR=Math.max(st.maxR,b.x+b.w/2); st.maxB=Math.max(st.maxB,b.y+b.h/2);}
  if(f.p){trail.push({x:f.p.x,y:f.p.y}); if(trail.length>40) trail.shift();}
  if(rec||cap){frames.push(f); if(frames.length>MAX_FRAMES) frames.shift();}
  if(cap){
    cap.got.push(f);
    $('prog').textContent=`Capturing "${cap.label}" ${cap.got.length}/${cap.need}`;
    if(cap.got.length>=cap.need) finishCapture();
  }
}

function draw(){
  if(!cfg) return;
  const W=cfg.w||240,H=cfg.h||240,S=CW/W,CH=Math.round(H*S);
  if(cv.height!==CH) cv.height=CH;
  ctx.clearRect(0,0,CW,CH);
  ctx.lineWidth=1; ctx.setLineDash([]); ctx.strokeStyle='#1c2a3a'; ctx.fillStyle='#4b6280'; ctx.font='10px monospace';
  for(let g=0;g<=W;g+=40){ctx.beginPath();ctx.moveTo(g*S,0);ctx.lineTo(g*S,CH);ctx.stroke();ctx.fillText(g,g*S+2,CH-3);}
  for(let g=40;g<H;g+=40){ctx.beginPath();ctx.moveTo(0,g*S);ctx.lineTo(CW,g*S);ctx.stroke();ctx.fillText(g,2,g*S-2);}
  const cx=cfg.cx*S,at=(cfg.atol||0)*S;
  ctx.fillStyle='rgba(38,166,91,0.12)'; ctx.fillRect(cx-at,0,at*2,CH);
  ctx.strokeStyle='#34d399'; ctx.beginPath(); ctx.moveTo(cx,0); ctx.lineTo(cx,CH); ctx.stroke();
  const gw=W*cfg.fw/100*S,gh=H*cfg.fh/100*S;
  ctx.strokeStyle='#5b73d6'; ctx.setLineDash([3,5]); ctx.strokeRect(cx-gw/2,CH/2-gh/2,gw,gh); ctx.setLineDash([]);
  ctx.fillStyle='#5b73d6'; ctx.fillText(`grab ${cfg.fw}%x${cfg.fh}%`,cx-gw/2+3,CH/2-gh/2+11);
  trail.forEach((p,i)=>{ctx.fillStyle=`rgba(96,200,255,${(i+1)/trail.length*0.7})`;ctx.beginPath();ctx.arc(p.x*S,p.y*S,2.2,0,6.29);ctx.fill();});
  const f=lastFrame;
  if(f){
    if(f.raw>0){
      const b=f.best, same=f.p&&b.x===f.p.x&&b.y===f.p.y&&b.w===f.p.w;
      if(!same){ctx.strokeStyle='#f59e0b';ctx.lineWidth=1.5;ctx.setLineDash([5,4]);
        ctx.strokeRect((b.x-b.w/2)*S,(b.y-b.h/2)*S,b.w*S,b.h*S);ctx.setLineDash([]);
        ctx.fillStyle='#f59e0b';ctx.font='11px monospace';ctx.fillText(`raw c${b.cls} s${b.sc}`,(b.x-b.w/2)*S+2,(b.y+b.h/2)*S-3);}
    }
    for(const b of f.boxes){
      const prim=b===f.p;
      ctx.strokeStyle=prim?'#22d3ee':'#ef4444'; ctx.lineWidth=prim?3:1.5;
      ctx.strokeRect((b.x-b.w/2)*S,(b.y-b.h/2)*S,b.w*S,b.h*S);
      ctx.fillStyle=ctx.strokeStyle; ctx.beginPath(); ctx.arc(b.x*S,b.y*S,3.5,0,6.29); ctx.fill();
      ctx.font='12px monospace'; ctx.fillStyle='#fff';
      ctx.fillText(`s${b.sc} ${Math.round(b.w*100/W)}%x${Math.round(b.h*100/H)}%`,Math.max(2,(b.x-b.w/2)*S),Math.max(12,(b.y-b.h/2)*S-4));
    }
    const age=lastT-f.at;
    if(!f.ok||age>1500){ctx.fillStyle='#ff6b5e';ctx.font='bold 15px monospace';
      ctx.fillText(!f.ok?'CAMERA INVOKE FAILED':`STALE ${age} ms`,10,22);}
  }
  const p=f&&f.p;
  $('meta').textContent=
    `stage=${stage}${stage===5?' OK':' (5=OK)'} dev="${dev}" img=${W}x${H}\n`+
    (f?`seq=${f.seq} age=${lastT-f.at}ms fps=${f.per?(1000/f.per).toFixed(1):'-'} perf=${f.pre}/${f.inf}/${f.post}ms\n`+
       `valid=${f.n} raw=${f.raw}`+(f.raw?` best raw: c${f.best.cls} s${f.best.sc} (${f.best.x},${f.best.y} ${f.best.w}x${f.best.h})`:'')+'\n'+
       (p?`primary: x=${p.x} (dx=${p.x-cfg.cx}) y=${p.y} w=${p.w}(${Math.round(p.w*100/W)}%) h=${p.h}(${Math.round(p.h*100/H)}%) s=${p.sc}`:'primary: none'):'no frame yet')+'\n'+
    `polls=${st.polls} frames=${st.got} camGaps=${st.gap} errors=${st.err} resets=${st.reset}\n`+
    `max right edge=${st.maxR.toFixed(0)} max bottom edge=${st.maxB.toFixed(0)}  (≈192 → 192 model?)`;
  $('sess').textContent=`Recorded frames: ${frames.length}${rec?' (FREE RECORD ON)':''} | points: ${points.length}`;
}

function toggleLive(){
  live=!live; $('liveBtn').classList.toggle('on',live); $('liveBtn').textContent=live?'⏸ Pause':'▶ Live';
  if(timer){clearInterval(timer);timer=null;}
  if(live){timer=setInterval(poll,Number($('hz').value)); poll();}
}
function toggleRec(){
  rec=!rec; $('recBtn').classList.toggle('on',rec); $('recBtn').textContent=rec?'⏹ Stop Record':'● Free Record';
  if(rec&&!live) toggleLive();
  if(!rec) save(); draw();
}
function startCapture(){
  if(cap) return;
  const t=curTag(),need=Math.max(1,parseInt($('nf').value)||30);
  if(!t.label&&t.d==='') {alert('Set a Label or Dist first');return;}
  cap=Object.assign(t,{need,got:[]});
  $('prog').textContent=`Capturing "${cap.label}" 0/${need}`;
  if(!live) toggleLive();
}
function cancelCapture(){cap=null;$('prog').textContent='cancelled';}

function agg(a){
  if(!a.length) return null;
  const n=a.length,m=a.reduce((s,v)=>s+v,0)/n;
  return {m,sd:Math.sqrt(a.reduce((s,v)=>s+(v-m)*(v-m),0)/n),min:Math.min(...a),max:Math.max(...a)};
}
function summarize(c){
  const fs=c.got,N=fs.length,W=fs[0].imgW||240,H=fs[0].imgH||240;
  const det=fs.filter(f=>f.n>0),okf=fs.filter(f=>f.ok),rawd=fs.filter(f=>f.raw>0),P=det.map(f=>f.p);
  const per=okf.filter(f=>f.per>0).map(f=>1000/f.per);
  return {label:c.label,d:c.d,lat:c.lat,N,time:new Date().toISOString(),
    seq0:fs[0].seq,seq1:fs[N-1].seq,lost:(fs[N-1].seq-fs[0].seq+1)-N,okPct:okf.length*100/N,
    detPct:det.length*100/N,rawPct:rawd.length*100/N,multi:fs.filter(f=>f.n>1).length,
    x:agg(P.map(p=>p.x)),y:agg(P.map(p=>p.y)),w:agg(P.map(p=>p.w)),h:agg(P.map(p=>p.h)),
    wp:agg(P.map(p=>p.w*100/W)),hp:agg(P.map(p=>p.h*100/H)),sc:agg(P.map(p=>p.sc)),
    rawSc:agg(rawd.map(f=>f.best.sc)),edgeR:P.length?Math.max(...P.map(p=>p.x+p.w/2)):null,
    inf:agg(okf.map(f=>f.inf)),fps:agg(per),cx:fs[N-1].cx,msc:fs[N-1].msc,imgW:W,imgH:H};
}
function finishCapture(){
  const s=summarize(cap); points.push(s); cap=null;
  $('prog').textContent=`done: "${s.label}" det ${s.detPct.toFixed(0)}%`;
  const step=parseFloat($('dstep').value)||0;
  if(step&&$('dcm').value!=='') $('dcm').value=(parseFloat($('dcm').value)+step);
  renderPoints(); save();
}

const f1=v=>v==null?'-':v.toFixed(1),f0=v=>v==null?'-':v.toFixed(0);
const ms=a=>a?`${f1(a.m)}±${f1(a.sd)}`:'-';
function renderPoints(){
  $('ptBody').innerHTML=points.map((s,i)=>`<tr><td>${i+1}</td><td class="l">${esc(s.label)}</td><td>${esc(s.d)}</td><td>${esc(s.lat)}</td><td>${s.N}</td>`+
    `<td class="${s.detPct>=90?'good':s.detPct<50?'bad':''}">${f0(s.detPct)}</td><td>${f0(s.rawPct)}</td><td>${s.multi}</td>`+
    `<td>${ms(s.x)}</td><td>${s.x?f1(s.x.m-s.cx):'-'}</td><td>${ms(s.y)}</td><td>${ms(s.wp)}</td><td>${ms(s.hp)}</td>`+
    `<td>${s.sc?`${f1(s.sc.m)} [${s.sc.min}–${s.sc.max}]`:'-'}</td><td>${s.rawSc?f1(s.rawSc.m):'-'}</td><td>${f0(s.edgeR)}</td>`+
    `<td>${s.inf?f0(s.inf.m):'-'}</td><td>${s.fps?f1(s.fps.m):'-'}</td><td class="${s.lost?'bad':''}">${s.lost}</td>`+
    `<td><button style="padding:2px 7px" onclick="delPoint(${i})">✕</button></td></tr>`).join('');
}
function esc(v){return String(v??'').replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));}
function delPoint(i){if(confirm('Delete point '+(i+1)+'?')){points.splice(i,1);renderPoints();save();}}

async function applyCfg(){
  const p=new URLSearchParams({sc:$('msc').value,cx:$('mcx').value});
  try{await fetch('/s3/auto/cfg',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:p.toString()});
    $('cfgMsg').textContent=`applied sc=${p.get('sc')} cx=${p.get('cx')}`; cfg=null; poll();}
  catch(e){$('cfgMsg').textContent='apply failed';}
}

function save(){
  try{localStorage.setItem(KEY,JSON.stringify({points,frames:frames.slice(-SAVE_FRAMES)}));}
  catch(e){console.warn('save failed',e);}
}
function load(){
  try{const j=JSON.parse(localStorage.getItem(KEY)||'null'); if(j){points=j.points||[];frames=j.frames||[];}}catch(e){}
  renderPoints();
}
function clearAll(){
  if(!confirm('Delete all recorded frames and points from this browser?')) return;
  frames=[];points=[];trail=[];st={polls:0,got:0,gap:0,err:0,reset:0,maxR:0,maxB:0};
  localStorage.removeItem(KEY); renderPoints(); draw();
}

function tsName(p,ext){return p+'_'+new Date().toISOString().replace(/[:.]/g,'-').slice(0,19)+'.'+ext;}
function dl(txt,mime,name){const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([txt],{type:mime}));a.download=name;a.click();}
const q=v=>{const s=String(v??'');return /[",\n]/.test(s)?'"'+s.replace(/"/g,'""')+'"':s;};
function dlFramesCSV(){
  if(!frames.length){alert('No frames recorded (use Capture Point or Free Record)');return;}
  const hdr='pc_iso,label,d_cm,lat_cm,seq,at_ms,ok,period_ms,fps,pre_ms,inf_ms,post_ms,n_valid,n_raw,'+
    'p_x,p_y,p_w,p_h,p_wp,p_hp,p_sc,p_dx,best_x,best_y,best_w,best_h,best_sc,best_cls,cx,min_sc,img_w,img_h,all_valid_boxes';
  const rows=frames.map(f=>{const p=f.p,W=f.imgW||240,H=f.imgH||240;return [new Date(f.pc).toISOString(),q(f.label),f.d,f.lat,f.seq,f.at,f.ok,f.per,
    f.per?(1000/f.per).toFixed(2):'',f.pre,f.inf,f.post,f.n,f.raw,
    p?p.x:'',p?p.y:'',p?p.w:'',p?p.h:'',p?(p.w*100/W).toFixed(1):'',p?(p.h*100/H).toFixed(1):'',p?p.sc:'',p?p.x-f.cx:'',
    f.raw?f.best.x:'',f.raw?f.best.y:'',f.raw?f.best.w:'',f.raw?f.best.h:'',f.raw?f.best.sc:'',f.raw?f.best.cls:'',
    f.cx,f.msc,W,H,q(f.boxes.map(b=>`${b.x} ${b.y} ${b.w} ${b.h} ${b.sc}`).join('|'))].join(',');});
  dl(hdr+'\n'+rows.join('\n'),'text/csv',tsName('camframes','csv'));
}
function pointRow(s){
  const a=(o,k)=>o?o[k].toFixed(2):'';
  return [q(s.label),s.d,s.lat,s.N,s.time,s.seq0,s.seq1,s.lost,s.okPct.toFixed(1),s.detPct.toFixed(1),s.rawPct.toFixed(1),s.multi,
    a(s.x,'m'),a(s.x,'sd'),s.x?(s.x.m-s.cx).toFixed(2):'',a(s.y,'m'),a(s.y,'sd'),a(s.w,'m'),a(s.w,'sd'),a(s.h,'m'),a(s.h,'sd'),
    a(s.wp,'m'),a(s.wp,'sd'),a(s.hp,'m'),a(s.hp,'sd'),a(s.sc,'m'),s.sc?s.sc.min:'',s.sc?s.sc.max:'',a(s.rawSc,'m'),
    s.edgeR??'',a(s.inf,'m'),a(s.fps,'m'),s.cx,s.msc,s.imgW,s.imgH].join(',');
}
function dlPointsCSV(){
  if(!points.length){alert('No captured points yet');return;}
  const hdr='label,d_cm,lat_cm,N,time,seq0,seq1,lost,ok_pct,det_pct,raw_pct,multi_frames,x_mean,x_sd,dx_mean,y_mean,y_sd,'+
    'w_mean,w_sd,h_mean,h_sd,wp_mean,wp_sd,hp_mean,hp_sd,score_mean,score_min,score_max,rawscore_mean,right_edge_max,inf_ms,fps,cx,min_sc,img_w,img_h';
  dl(hdr+'\n'+points.map(pointRow).join('\n'),'text/csv',tsName('campoints','csv'));
}
function dlJSON(){
  if(!points.length&&!frames.length){alert('Nothing recorded yet');return;}
  dl(JSON.stringify({exported:new Date().toISOString(),dev,cfg,session:st,points,frames}),'application/json',tsName('camtest','json'));
}
async function copySummary(){
  if(!points.length){alert('No captured points yet');return;}
  let out=`Camera test summary (${points.length} points) dev="${dev}" cfg=${JSON.stringify(cfg)}\n`+
    `max right edge seen=${st.maxR.toFixed(0)} max bottom edge=${st.maxB.toFixed(0)}\n`+
    `label | d_cm | lat_cm | N | det% | raw% | x̄±sd (dx) | ȳ±sd | w%±sd | h%±sd | score x̄[min-max] | rawSc | R-edge | inf ms | fps | lost\n`;
  for(const s of points) out+=`${s.label} | ${s.d} | ${s.lat} | ${s.N} | ${f0(s.detPct)} | ${f0(s.rawPct)} | ${ms(s.x)} (${s.x?f1(s.x.m-s.cx):'-'}) | ${ms(s.y)} | ${ms(s.wp)} | ${ms(s.hp)} | `+
    `${s.sc?`${f1(s.sc.m)}[${s.sc.min}-${s.sc.max}]`:'-'} | ${s.rawSc?f1(s.rawSc.m):'-'} | ${f0(s.edgeR)} | ${s.inf?f0(s.inf.m):'-'} | ${s.fps?f1(s.fps.m):'-'} | ${s.lost}\n`;
  try{await navigator.clipboard.writeText(out);alert('Summary copied');}
  catch(e){dl(out,'text/plain',tsName('camsummary','txt'));}
}
['lbl','dcm','lcm','nf'].forEach(id=>$(id).addEventListener('keydown',e=>{if(e.key==='Enter')startCapture();}));
setInterval(()=>{if(rec)save();},10000);
load();
</script></html>)CAMHTML";

static void camJsonSafe(char *dst, size_t n, const char *src) {
  size_t i = 0;
  for (; src && src[i] && i + 1 < n; ++i) {
    const char c = src[i];
    dst[i] = (c == '"' || c == '\\' || (uint8_t)c < 0x20) ? '_' : c;
  }
  dst[i] = 0;
}

static void handleCamLog() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  const uint32_t since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
  static CubeFrame frames[CUBE_RING_LEN];
  uint32_t latest = 0;
  const uint8_t n = readCubeFramesSince(since, frames, CUBE_RING_LEN, latest);
  const CubeAutoConfig cfg = readCubeConfig();
  char dev[sizeof(cameraDevName)];
  camJsonSafe(dev, sizeof(dev), cameraDevName);

  String s;
  s.reserve(260 + (size_t)n * 220);
  char buf[200];
  snprintf(buf, sizeof(buf),
           "{\"t\":%lu,\"stage\":%d,\"dev\":\"%s\",\"last\":%lu,"
           "\"cfg\":{\"w\":%d,\"h\":%d,\"cx\":%d,\"atol\":%d,\"sc\":%d,\"fw\":%d,\"fh\":%d},\"f\":[",
           (unsigned long)millis(), cameraStage.load(), dev, (unsigned long)latest,
           cfg.imageW, cfg.imageH, cfg.centerX, cfg.alignTol, cfg.minScore, cfg.fillWidthPct, cfg.fillHeightPct);
  s += buf;
  for (uint8_t i = 0; i < n; ++i) {
    const CubeFrame &f = frames[i];
    const CubeBox &r = f.bestRaw;
    snprintf(buf, sizeof(buf),
             "%s{\"s\":%lu,\"a\":%lu,\"ok\":%d,\"p\":%u,\"pre\":%u,\"inf\":%u,\"post\":%u,\"n\":%u,\"r\":%u,"
             "\"bst\":[%d,%d,%d,%d,%d,%d],\"b\":[",
             i ? "," : "", (unsigned long)f.sequence, (unsigned long)f.at, f.ok ? 1 : 0,
             (unsigned)f.periodMs, (unsigned)f.preMs, (unsigned)f.infMs, (unsigned)f.postMs,
             (unsigned)f.count, (unsigned)f.rawTotal, r.x, r.y, r.w, r.h, r.score, r.target);
    s += buf;
    for (uint8_t k = 0; k < f.count && k < 8; ++k) {
      const CubeBox &b = f.boxes[k];
      snprintf(buf, sizeof(buf), "%s[%d,%d,%d,%d,%d]", k ? "," : "", b.x, b.y, b.w, b.h, b.score);
      s += buf;
    }
    s += "]}";
  }
  s += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

static void handleCamPage() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", FPSTR(CAM_PAGE));
}
