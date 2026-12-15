#pragma once
// Included after server and motionAllowed() in s3_integrated.ino.
// Provides:
//   - GET  /auto        : Control + Runtime Vision Tuning UI
//   - GET  /auto/status : Plain-text status snapshot (1 SP)
//   - POST /auto/cmd    : start / stop
//   - POST /auto/cfg    : runtime parameter tuning (no reflash)
//   - GET  /log         : Live 240x240 Box Visualizer + Data Recorder (CSV / JSON / Claude Summary export!)
//   - GET  /auto/log    : Compact JSON telemetry frame polled by /log

static const char AUTO_PAGE[] PROGMEM = R"AUTOHTML(<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Integrated v1.2 — Front Creep &amp; Recorder</title>
<style>
  body{font:16px system-ui,sans-serif;max-width:740px;margin:18px auto;padding:14px;background:#101822;color:#eef4fa}
  h1{font-size:1.35rem;margin:0 0 8px} h2{font-size:1.08rem;margin:16px 0 8px;color:#8bd7ff}
  button,a{font:inherit;margin:4px;padding:10px 14px;border-radius:9px;border:1px solid #3c4f66;background:#1f2c3d;color:#eef4fa;cursor:pointer}
  button.primary{background:#1b7f4b;border-color:#28a865;font-weight:650}
  button#stop{background:#dc303d;border-color:#f25c66;color:#fff;font-weight:650}
  a{display:inline-block;text-decoration:none;color:#8bd7ff}
  a.rec{background:#2a3560;border-color:#5b73d6;color:#dbe4ff;font-weight:650}
  pre{white-space:pre-wrap;background:#1c2635;padding:13px;border-radius:10px;border:1px solid #2e3e54;font-size:13.5px;line-height:1.45}
  .warn{color:#ffd078;margin:6px 0}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(148px,1fr));gap:8px;background:#1a2330;padding:12px;border-radius:10px;border:1px solid #2e3e54}
  .grid label{display:flex;flex-direction:column;font-size:13px;color:#b8c7d9}
  .grid input,.grid select{margin-top:4px;padding:7px;border-radius:6px;border:1px solid #41556e;background:#0f1620;color:#fff;font:15px monospace}
</style>
<h1>Integrated v1.2 — Front-Creep Pickup (No Blind Scan)</h1>
<div>
  <a href="/s3">← Manual Controls</a>
  <a class="rec" href="/s3/log">📊 Open Live Visualizer &amp; Data Recorder (/log)</a>
  <a class="rec" href="/s3/cam">📷 Camera Test Recorder (/cam)</a>
</div>
<p class="warn">%BANNER%</p>
<div>
  <button class="primary" onclick="cmd('start')">Start Auto Pickup</button>
  <button id="stop" onclick="cmd('stop')">STOP</button>
  <button onclick="refresh()">Refresh Status (1 SP)</button>
</div>
<pre id="status">Loading...</pre>

<h2>Runtime Vision Tuning (1 click = 1 SP, no reflash needed)</h2>
<div class="grid">
  <label>Scan Mode
    <select id="scan"><option value="0" %SCAN0%>0: Front-Only Creep</option><option value="1" %SCAN1%>1: Rotate Scan</option></select>
  </label>
  <label>Center X (px)<input id="cx" type="number" value="%CX%"></label>
  <label>Straight Tol (±px)<input id="atol" type="number" value="%ATOL%"></label>
  <label>Pivot Tol (±px)<input id="ptol" type="number" value="%PTOL%"></label>
  <label>Grab Fill Width (%)<input id="fw" type="number" value="%FW%"></label>
  <label>Grab Fill Height (%)<input id="fh" type="number" value="%FH%"></label>
  <label>Min Bottom Y (0-240)<input id="bot" type="number" value="%BOT%"></label>
  <label>Ignore Above Y (center, 0=off)<input id="topy" type="number" value="%TOPY%"></label>
  <label>Lost→Grab frames (0=off)<input id="lgf" type="number" value="%LGF%"></label>
  <label>Min Score (0-100)<input id="sc" type="number" value="%SC%"></label>
  <label>Far Creep Spd<input id="fspd" type="number" value="%FSPD%"></label>
  <label>Near Creep Spd<input id="nspd" type="number" value="%NSPD%"></label>
  <label>Pivot / Scan Spd<input id="sspd" type="number" value="%SSPD%"></label>
  <label>Turn Sign (1 / -1)<input id="ts" type="number" value="%TS%"></label>
  <label>Final Push max (ms)<input id="fp" type="number" value="%FP%"></label>
  <label>Push until covered (1/0)<input id="puc" type="number" value="%PUC%"></label>
  <label>White-out → extra forward (mm)<input id="cxm" type="number" value="%CXM%"></label>
</div>
<div style="margin-top:8px">
  <button onclick="saveCfg()">Apply Tuning Parameters</button>
</div>
<script>
const out=document.getElementById('status');
async function refresh(){
  try{const r=await fetch('/s3/auto/status',{cache:'no-store'});out.textContent=await r.text();}
  catch(e){out.textContent='Connection lost.';}
}
async function cmd(c){
  try{const r=await fetch('/s3/auto/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'c='+encodeURIComponent(c)});out.textContent=await r.text();}
  catch(e){out.textContent='Command failed.';}
}
async function saveCfg(){
  const p=new URLSearchParams({
    scan:document.getElementById('scan').value,cx:document.getElementById('cx').value,
    atol:document.getElementById('atol').value,ptol:document.getElementById('ptol').value,
    fw:document.getElementById('fw').value,fh:document.getElementById('fh').value,
    bot:document.getElementById('bot').value,topy:document.getElementById('topy').value,lgf:document.getElementById('lgf').value,sc:document.getElementById('sc').value,sspd:document.getElementById('sspd').value,
    fspd:document.getElementById('fspd').value,nspd:document.getElementById('nspd').value,
    ts:document.getElementById('ts').value,fp:document.getElementById('fp').value,puc:document.getElementById('puc').value,cxm:document.getElementById('cxm').value
  });
  try{const r=await fetch('/s3/auto/cfg',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:p.toString()});out.textContent=await r.text();}
  catch(e){out.textContent='Failed to apply config.';}
}
refresh();
</script></html>)AUTOHTML";

static const char LOG_PAGE[] PROGMEM = R"LOGHTML(<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>AutoCube Live Visualizer &amp; Data Recorder</title>
<style>
  body{font:15px system-ui,sans-serif;max-width:980px;margin:14px auto;padding:12px;background:#0e151f;color:#eef4fa}
  h1{font-size:1.3rem;margin:0 0 8px}
  .row{display:flex;flex-wrap:wrap;gap:14px;align-items:flex-start}
  .card{background:#182230;border:1px solid #2b3b50;border-radius:10px;padding:12px}
  button,a,select{font:inherit;margin:3px;padding:9px 13px;border-radius:8px;border:1px solid #3c4f66;background:#1f2c3d;color:#eef4fa;cursor:pointer}
  button.go{background:#1b7f4b;border-color:#28a865;font-weight:650}
  button.stop{background:#dc303d;border-color:#f25c66;font-weight:650}
  button.rec{background:#2d4ea3;border-color:#537be3;font-weight:650}
  button.rec.on{background:#c9382b;border-color:#ff6b5e}
  a{display:inline-block;text-decoration:none;color:#8bd7ff}
  canvas{background:#090d14;border:1px solid #3c4f66;border-radius:8px;display:block}
  table{width:100%;border-collapse:collapse;font:12.5px monospace;margin-top:8px}
  th,td{padding:4px 6px;border-bottom:1px solid #263447;text-align:right}
  th:first-child,td:first-child,th:nth-child(2),td:nth-child(2){text-align:left}
  .meta{font:13px monospace;color:#a8bfd6;margin-top:6px;line-height:1.5}
</style>
<h1>📊 AutoCube Live Visualizer &amp; Data Recorder</h1>
<div>
  <a href="/s3/auto">← Back to /auto Tuning</a>
  <button class="go" onclick="cmd('start')">▶ Start Auto Pickup</button>
  <button class="stop" onclick="cmd('stop')">■ STOP</button>
  <button id="recBtn" class="rec" onclick="toggleRec()">● Start Recording</button>
  <select id="hz"><option value="200">5 Hz (200ms)</option><option value="120">8 Hz (120ms)</option><option value="500">2 Hz (500ms)</option></select>
  <button onclick="dlCSV()">⬇ Export CSV</button>
  <button onclick="dlJSON()">⬇ Export JSON</button>
  <button onclick="copySummary()">📋 Copy Summary for AI</button>
  <button onclick="clearLog()">Clear</button>
</div>
<p style="font-size:13px;color:#ffd078;margin:6px 0">Note: Recording polls /auto/log continuously — great for bench testing (TEST_WITHOUT_TOPHAT=1), turn OFF before SP checkoff!</p>

<div class="row">
  <div class="card">
    <canvas id="cv" width="288" height="288"></canvas>
    <div id="liveMeta" class="meta">Waiting for first sample...</div>
  </div>
  <div class="card" style="flex:1;min-width:340px">
    <div id="statBar" class="meta">Samples: 0 | State: — | Note: —</div>
    <div style="max-height:310px;overflow:auto">
      <table>
        <thead><tr><th>t(s)</th><th>State</th><th>x,y</th><th>w×h(%)</th><th>sc</th><th>L,R</th><th>ToF</th><th>Grip</th></tr></thead>
        <tbody id="tbody"></tbody>
      </table>
    </div>
  </div>
</div>

<script>
const cv=document.getElementById('cv'),ctx=cv.getContext('2d');
const tbody=document.getElementById('tbody'),statBar=document.getElementById('statBar'),liveMeta=document.getElementById('liveMeta');
const recBtn=document.getElementById('recBtn');
let records=[],timer=null,t0=0,recording=false,inFlight=false;

function draw(d){
  const S=288/Math.max(1,d.cfg.w);
  ctx.clearRect(0,0,288,288);
  // Straight corridor & pivot corridor
  const cx=d.cfg.cx*S, at=d.cfg.atol*S, pt=(d.cfg.ptol||58)*S;
  ctx.fillStyle='rgba(38,166,91,0.14)'; ctx.fillRect(cx-at,0,at*2,288);
  ctx.strokeStyle='#3a506b'; ctx.setLineDash([4,4]);
  ctx.beginPath(); ctx.moveTo(cx-pt,0); ctx.lineTo(cx-pt,288); ctx.moveTo(cx+pt,0); ctx.lineTo(cx+pt,288); ctx.stroke();
  ctx.strokeStyle='#34d399'; ctx.setLineDash([]);
  ctx.beginPath(); ctx.moveTo(cx,0); ctx.lineTo(cx,288); ctx.stroke();
  // Raw box (gray) if different
  if(d.cam.raw>0 && d.cam.n===0){
    const b=d.cam; ctx.strokeStyle='#f59e0b'; ctx.lineWidth=2;
    ctx.strokeRect((b.rx-b.rw/2)*S,(b.ry-b.rh/2)*S,b.rw*S,b.rh*S);
  }
  // Valid active cube box (red/lime)
  if(d.cam.n>0){
    const b=d.cam;
    const hit=(b.wp>=d.cfg.fw && b.hp>=d.cfg.fh);
    ctx.strokeStyle=hit?'#22c55e':'#ef4444'; ctx.lineWidth=3;
    ctx.strokeRect((b.x-b.w/2)*S,(b.y-b.h/2)*S,b.w*S,b.h*S);
    ctx.fillStyle=ctx.strokeStyle; ctx.beginPath(); ctx.arc(b.x*S,b.y*S,4,0,6.28); ctx.fill();
    ctx.fillStyle='#fff'; ctx.font='12px monospace';
    ctx.fillText(`cube:${b.sc} (${b.wp}%x${b.hp}%)`,Math.max(4,(b.x-b.w/2)*S),Math.max(14,(b.y-b.h/2)*S-4));
  }
  liveMeta.textContent=`Cam: ${d.cam.ok?'OK':'ERR'} ${d.cam.fps}fps (${d.cam.inf}ms) | age ${d.cam.age}ms\n`+
    `Box: x=${d.cam.x} y=${d.cam.y} w=${d.cam.w}(${d.cam.wp}%) h=${d.cam.h}(${d.cam.hp}%) sc=${d.cam.sc}\n`+
    `Drive: ${d.drv.st} cmd=(${d.drv.cmdL},${d.drv.cmdR}) stop=${d.drv.stop} ToF=${d.drv.tof}mm\n`+
    `Grip: ${d.grip.st} J=${d.grip.j} L=${d.grip.l} | Vive: ${d.vive.ok?'OK':'--'} (${d.vive.x},${d.vive.y})`;
}

async function pollOnce(){
  if(inFlight) return;
  inFlight=true;
  try{
    const r=await fetch('/s3/auto/log',{cache:'no-store'});
    const d=await r.json();
    draw(d);
    if(!t0) t0=d.t;
    d.rel_s=+((d.t-t0)/1000).toFixed(2);
    if(recording){
      records.push(d);
      if(records.length>3000) records.shift();
      const tr=document.createElement('tr');
      tr.innerHTML=`<td>${d.rel_s.toFixed(2)}</td><td>${d.st}</td><td>${d.cam.x},${d.cam.y}</td>`+
        `<td>${d.cam.wp}x${d.cam.hp}%</td><td>${d.cam.sc}</td><td>${d.drv.cmdL},${d.drv.cmdR}</td><td>${d.drv.tof}</td><td>${d.grip.st}</td>`;
      tbody.insertBefore(tr,tbody.firstChild);
      while(tbody.rows.length>60) tbody.deleteRow(tbody.rows.length-1);
    }
    statBar.textContent=`Samples: ${records.length} | State: ${d.st} | ${d.note}`;
  }catch(e){statBar.textContent='Poll error (check Team19-TopHat WiFi)';}
  finally{inFlight=false;}
}

function toggleRec(){
  recording=!recording;
  recBtn.classList.toggle('on',recording);
  recBtn.textContent=recording?'⏹ Stop Recording':'● Start Recording';
  if(recording){
    if(!records.length) t0=0;
    if(timer) clearInterval(timer);
    timer=setInterval(pollOnce,Number(document.getElementById('hz').value));
    pollOnce();
  }else if(timer){clearInterval(timer);timer=null;}
}

async function cmd(c){
  if(c==='start' && !recording) toggleRec();
  await fetch('/s3/auto/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'c='+c});
  pollOnce();
}

function clearLog(){records=[];t0=0;tbody.innerHTML='';statBar.textContent='Cleared (0 samples)';}

function tsName(ext){const d=new Date();return 'autocube_'+d.toISOString().replace(/[:.]/g,'-').slice(0,19)+'.'+ext;}
function dlBlob(txt,mime,name){const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([txt],{type:mime}));a.download=name;a.click();}

function dlCSV(){
  if(!records.length){alert('No samples recorded yet');return;}
  const hdr='rel_s,ms,state,note,cam_ok,cam_age,fps,n,raw,x,y,w,h,wp,hp,score,cmdL,cmdR,drv_st,ackSt,stopped,tofMm,grip_st,jaw,lift,vive_ok,vx,vy';
  const rows=records.map(d=>[d.rel_s,d.t,d.st,'"'+String(d.note).replace(/"/g,'')+'"',d.cam.ok,d.cam.age,d.cam.fps,d.cam.n,d.cam.raw,
    d.cam.x,d.cam.y,d.cam.w,d.cam.h,d.cam.wp,d.cam.hp,d.cam.sc,d.drv.cmdL,d.drv.cmdR,d.drv.st,d.drv.ackSt,d.drv.stop,d.drv.tof,
    d.grip.st,d.grip.j,d.grip.l,d.vive.ok,d.vive.x,d.vive.y].join(','));
  dlBlob(hdr+'\n'+rows.join('\n'),'text/csv',tsName('csv'));
}

function dlJSON(){
  if(!records.length){alert('No samples recorded yet');return;}
  dlBlob(JSON.stringify(records,null,2),'application/json',tsName('json'));
}

async function copySummary(){
  if(!records.length){alert('No samples recorded yet');return;}
  const last=records[records.length-1];
  let out=`AutoCube Run Summary (${records.length} samples, ${last.rel_s}s)\nConfig: ${JSON.stringify(last.cfg)}\nState transitions & key frames:\n`;
  let prev='';
  for(let i=0;i<records.length;i++){
    const d=records[i];
    if(d.st!==prev || i===0 || i===records.length-1 || i%5===0){
      out+=`t=${d.rel_s}s ${d.st} | box=(${d.cam.x},${d.cam.y} ${d.cam.wp}%x${d.cam.hp}% sc=${d.cam.sc} n=${d.cam.n}) | cmd=(${d.drv.cmdL},${d.drv.cmdR}) stop=${d.drv.stop} tof=${d.drv.tof}mm | grip=${d.grip.st} | ${d.note}\n`;
      prev=d.st;
    }
  }
  await navigator.clipboard.writeText(out);
  alert('Copied summary to clipboard! Paste directly to Claude / Antigravity.');
}
pollOnce();
</script></html>)LOGHTML";

static void sendAutoStatus() {
  const auto f   = readCubeFrame();
  const auto d   = driveLinkStatus();
  const auto g   = gripperGetStatus();
  const auto cfg = readCubeConfig();
  const auto v   = readVive();
  const uint32_t age = f.at ? (millis() - f.at) : 999999UL;
  const float fps = f.periodMs > 0 ? (1000.0f / f.periodMs) : 0.0f;

  String s = "State: "; s += cubeAutoName(); s += "\nNote:  "; s += caNote;
  s += "\nMode:  "; s += cfg.scanMode ? "1 (Rotate Scan)" : "0 (Front-Only Creep, NO blind spin)";
  s += "\n--- Camera (I2C1 0x62) ---";
  s += "\nStage: "; s += String(cameraStage.load());
  s += " (5=OK) | Frame age: "; s += String(age); s += " ms | ~"; s += String(fps, 1);
  s += " FPS | NPU perf: "; s += String(f.preMs); s += "/"; s += String(f.infMs); s += "/"; s += String(f.postMs); s += " ms";
  s += "\nValid cubes (class=0, score>="; s += cfg.minScore; s += "): "; s += String(f.count);
  s += "  (raw boxes total: "; s += String(f.rawTotal); s += ")";
  if (f.count) {
    const auto &b = f.boxes[0];
    int wp = cfg.imageW > 0 ? (b.w * 100 / cfg.imageW) : 0;
    int hp = cfg.imageH > 0 ? (b.h * 100 / cfg.imageH) : 0;
    int botY = min(cfg.imageH, b.y + (b.h + 1) / 2);
    s += "\nActive cube[0]: x="; s += b.x; s += " y="; s += b.y;
    s += " w="; s += b.w; s += " ("; s += wp; s += "%) h="; s += b.h; s += " ("; s += hp;
    s += "%) botY="; s += botY; s += " score="; s += b.score;
  } else if (f.rawTotal) {
    const auto &b = f.bestRaw;
    s += "\nBest unfiltered box: class="; s += b.target; s += " score="; s += b.score;
    s += " x="; s += b.x; s += " y="; s += b.y; s += " w="; s += b.w; s += " h="; s += b.h;
  }
  s += "\n--- Config ---";
  s += "\nCenterX: "; s += cfg.centerX; s += " (straight +-"; s += cfg.alignTol; s += ", pivot +-"; s += cfg.pivotTol; s += ")";
  s += "\nGrab gate (pure vision): W>="; s += cfg.fillWidthPct; s += "%, H>="; s += cfg.fillHeightPct;
  s += "%, botY>="; s += cfg.minBottomY;
  s += "\nFinal push: "; s += cfg.pushUntilCovered ? "until camera covered (" + String(cfg.coverFrames) + " empty frames), max " : "fixed ";
  s += cfg.finalPushMs; s += " ms | white-out -> +"; s += cfg.coverExtraMm; s += " mm (~"; s += cubeCoverExtraMs(cfg);
  s += " ms at "; s += cfg.nearSpeed; s += " counts/s)";
  s += "\nLast grab trigger: "; s += caGrabWhy;
  s += "\nLost->grab: "; s += cfg.lostGrabFrames > 0 ? String(cfg.lostGrabFrames) + " empty frames within " + String(cfg.lostGrabWindowMs) + " ms of a box W>=" + String(cfg.lostGrabWidthPct) + "% & |dx|<=" + String(max(cfg.pivotTol, cubeGrabCenterTol(cfg))) + (cfg.lostGrabBotY > 0 ? " & botY>=" + String(cfg.lostGrabBotY) : String("")) : String("OFF");
  s += " | near now: "; s += caNearLast ? "yes" : "no"; s += ", misses: "; s += caMiss;
  s += "\nIgnore boxes with center y < "; s += cfg.topIgnoreY; s += cfg.topIgnoreY > 0 ? " (top-of-frame false hits)" : " (OFF)";
  s += "\n--- Drive & Front ToF & Gripper ---";
  s += "\nDrive link: "; s += (d.alive && d.heard) ? "OK" : "MISSING";
  s += " ("; s += driveStateName(d.state); s += ") | Wheel cmd: L="; s += caLeft; s += " R="; s += caRight;
  s += "\nFront-right ToF (via AK): ";
  if (cubeDriveAck.frontMm == 0) s += "N/A";
  else if (cubeDriveAck.frontMm >= 9999) s += "OPEN / NO_ECHO";
  else { s += String(cubeDriveAck.frontMm); s += " mm"; }
  s += "\nGripper: "; s += g.state; s += g.pcaOK ? " (PCA 0x40 OK)" : " (PCA MISSING!)";
  s += " | Lift D/U="; s += g.liftDownUs; s += "/"; s += g.liftUpUs;
  s += " Jaw O/C="; s += g.jawOpenUs; s += "/"; s += g.jawCloseUs;
  s += "\n--- Single Vive (Right GPIO12, 50Hz) ---";
  s += "\nSignal: "; s += v.rok ? "RECEIVING" : "NO SIGNAL";
  s += " | Clean=("; s += v.rx; s += ","; s += v.ry; s += ") Fixed="; s += String(v.swapsFixed);

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain; charset=utf-8", s);
}

static void handleAutoLogJson() {
  const auto f   = readCubeFrame();
  const auto d   = driveLinkStatus();
  const auto g   = gripperGetStatus();
  const auto cfg = readCubeConfig();
  const auto v   = readVive();
  const uint32_t age = f.at ? (millis() - f.at) : 999999UL;
  const float fps = f.periodMs > 0 ? (1000.0f / f.periodMs) : 0.0f;
  const CubeBox b = f.count ? (caTracking ? caBox : f.boxes[0]) : CubeBox{};
  const int wp = (f.count && cfg.imageW > 0) ? (b.w * 100 / cfg.imageW) : 0;
  const int hp = (f.count && cfg.imageH > 0) ? (b.h * 100 / cfg.imageH) : 0;

  char json[900];
  snprintf(json, sizeof(json),
           "{\"t\":%lu,\"st\":\"%s\",\"note\":\"%s\","
           "\"cam\":{\"ok\":%d,\"seq\":%lu,\"age\":%lu,\"fps\":%.1f,\"inf\":%u,\"n\":%u,\"raw\":%u,"
           "\"x\":%d,\"y\":%d,\"w\":%d,\"h\":%d,\"sc\":%d,\"wp\":%d,\"hp\":%d,"
           "\"rx\":%d,\"ry\":%d,\"rw\":%d,\"rh\":%d,\"rsc\":%d,\"rcls\":%d},"
           "\"drv\":{\"ok\":%d,\"heard\":%d,\"st\":\"%s\",\"cmdL\":%d,\"cmdR\":%d,\"ackSt\":%u,\"stop\":%d,\"tof\":%u},"
           "\"grip\":{\"st\":\"%s\",\"j\":%d,\"l\":%d},"
           "\"vive\":{\"ok\":%d,\"x\":%u,\"y\":%u,\"rx\":%u,\"ry\":%u,\"fix\":%lu},"
           "\"cfg\":{\"w\":%d,\"cx\":%d,\"atol\":%d,\"ptol\":%d,\"fw\":%d,\"fh\":%d,\"fp\":%d,\"ts\":%d,\"sc\":%d,\"scan\":%d}}",
           (unsigned long)millis(), cubeAutoName(), caNote,
           f.ok ? 1 : 0, (unsigned long)f.sequence, (unsigned long)age, fps, (unsigned)f.infMs,
           (unsigned)f.count, (unsigned)f.rawTotal,
           b.x, b.y, b.w, b.h, b.score, wp, hp,
           f.bestRaw.x, f.bestRaw.y, f.bestRaw.w, f.bestRaw.h, f.bestRaw.score, f.bestRaw.target,
           d.alive ? 1 : 0, d.heard ? 1 : 0, driveStateName(d.state), caLeft, caRight,
           (unsigned)cubeDriveAck.status, cubeDriveAck.stopped ? 1 : 0, (unsigned)cubeDriveAck.frontMm,
           g.state, g.jawNow, g.liftNow,
           v.rok ? 1 : 0, (unsigned)v.rx, (unsigned)v.ry, (unsigned)v.rawRx, (unsigned)v.rawRy, (unsigned long)v.swapsFixed,
           cfg.imageW, cfg.centerX, cfg.alignTol, cfg.pivotTol, cfg.fillWidthPct, cfg.fillHeightPct,
           cfg.finalPushMs, cfg.turnSign, cfg.minScore, cfg.scanMode);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

static void handleLogPage() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", FPSTR(LOG_PAGE));
}

static void handleAutoPage() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  const CubeAutoConfig cfg = readCubeConfig();
  String page = FPSTR(AUTO_PAGE);
  page.replace("%BANNER%", TEST_WITHOUT_TOPHAT ? "BENCH MODE (TEST_WITHOUT_TOPHAT=1): Top Hat bypassed. Set to 0 before checkoff!" : "Top Hat permission enforced.");
  page.replace("%SCAN0%", cfg.scanMode == 0 ? "selected" : "");
  page.replace("%SCAN1%", cfg.scanMode != 0 ? "selected" : "");
  page.replace("%CX%",   String(cfg.centerX));
  page.replace("%ATOL%", String(cfg.alignTol));
  page.replace("%PTOL%", String(cfg.pivotTol));
  page.replace("%FW%",   String(cfg.fillWidthPct));
  page.replace("%FH%",   String(cfg.fillHeightPct));
  page.replace("%BOT%",  String(cfg.minBottomY));
  page.replace("%TOPY%", String(cfg.topIgnoreY));
  page.replace("%LGF%",  String(cfg.lostGrabFrames));
  page.replace("%SC%",   String(cfg.minScore));
  page.replace("%SSPD%", String(cfg.scanSpeed));
  page.replace("%FSPD%", String(cfg.forwardSpeed));
  page.replace("%NSPD%", String(cfg.nearSpeed));
  page.replace("%TS%",   String(cfg.turnSign));
  page.replace("%FP%",   String(cfg.finalPushMs));
  page.replace("%PUC%",  String(cfg.pushUntilCovered));
  page.replace("%CXM%",  String(cfg.coverExtraMm));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", page);
}

static void handleAutoStatus() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  sendAutoStatus();
}

static void handleAutoCommand() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  String c = server.arg("c");
  if (c != "start" && c != "stop") { server.send(400, "text/plain", "Unknown command"); return; }
  cubeAutoCommand(c, motionAllowed());
  sendAutoStatus();
}

static void handleAutoConfig() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  CubeAutoConfig c = readCubeConfig();
  if (server.hasArg("scan")) c.scanMode     = (server.arg("scan").toInt() != 0) ? 1 : 0;
  if (server.hasArg("cx"))   c.centerX      = constrain(server.arg("cx").toInt(), 20, 300);
  if (server.hasArg("atol")) c.alignTol     = constrain(server.arg("atol").toInt(), 4, 80);
  if (server.hasArg("ptol")) c.pivotTol     = constrain(server.arg("ptol").toInt(), c.alignTol + 6, 120);
  if (server.hasArg("fw"))   c.fillWidthPct = constrain(server.arg("fw").toInt(), 15, 98);
  if (server.hasArg("fh"))   c.fillHeightPct= constrain(server.arg("fh").toInt(), 15, 98);
  if (server.hasArg("bot"))  c.minBottomY   = constrain(server.arg("bot").toInt(), 0, 240);
  if (server.hasArg("topy")) c.topIgnoreY   = constrain(server.arg("topy").toInt(), 0, 200);
  if (server.hasArg("lgf"))  c.lostGrabFrames = constrain(server.arg("lgf").toInt(), 0, 10);
  if (server.hasArg("sc"))   c.minScore     = constrain(server.arg("sc").toInt(), 10, 99);
  if (server.hasArg("sspd")) { int sp = constrain(server.arg("sspd").toInt(), 40, 260); c.scanSpeed = sp; c.alignSpeed = sp; }
  if (server.hasArg("fspd")) c.forwardSpeed = constrain(server.arg("fspd").toInt(), 50, 280);
  if (server.hasArg("nspd")) c.nearSpeed    = constrain(server.arg("nspd").toInt(), 40, 220);
  if (server.hasArg("ts"))   c.turnSign     = (server.arg("ts").toInt() < 0) ? -1 : 1;
  if (server.hasArg("fp"))   c.finalPushMs  = constrain(server.arg("fp").toInt(), 0, 4000);
  if (server.hasArg("puc"))  c.pushUntilCovered = server.arg("puc").toInt() != 0 ? 1 : 0;
  if (server.hasArg("cxm"))  c.coverExtraMm = constrain(server.arg("cxm").toInt(), 0, 80);
  if (server.hasArg("tg"))   c.tofGrabMm    = constrain(server.arg("tg").toInt(), 0, 300);
  writeCubeConfig(c);
  Serial.printf("[AutoCube] Web config: scan=%d cx=%d tol=%d/%d fill=%d%%x%d%% botY>=%d topIgnoreY=%d score=%d push=%dms spd=%d/%d/%d ts=%d\n",
                c.scanMode, c.centerX, c.alignTol, c.pivotTol, c.fillWidthPct, c.fillHeightPct, c.minBottomY, c.topIgnoreY,
                c.minScore, c.finalPushMs, c.scanSpeed, c.forwardSpeed, c.nearSpeed, c.turnSign);
  sendAutoStatus();
}
