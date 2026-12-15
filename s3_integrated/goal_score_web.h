#pragma once
// goal_score_web.h — /s3/goal page for goal_score.h. Included after server and motionAllowed() in s3_integrated.ino.
//   GET /s3/goal         page (map of the goals + last path, buttons, teach, settings)
//   GET /s3/goal/status  JSON snapshot (1 request = 1 Top Hat packet: the page does NOT poll unless you tick "live")
//   GET /s3/goal/cmd     c = start | chain | stop | teach | forget | defaults | hstart | hchain | hforget ;
//                        g = a | b | n (nearest, low goal only) ; k = pose | e1 | e2 | hfoot | htop | hrel   ([HIGH 12-08] h* = ramp-top bin)
//   GET /s3/goal/cfg     settings (saved in NVS "goalnav")
//   GET /s3/goal/csv     last run, at most ~250 rows (the full log: serial "glog")

static const char GOAL_PAGE[] PROGMEM = R"GOALHTML(<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Goals (Vive)</title>
<style>
 body{font:15px system-ui,sans-serif;max-width:860px;margin:14px auto;padding:10px;background:#101822;color:#eef4fa}
 h1{font-size:1.3rem;margin:0 0 6px} h2{font-size:1.05rem;margin:14px 0 6px;color:#8bd7ff}
 button,a{font:inherit;margin:3px;padding:9px 13px;border-radius:9px;border:1px solid #3c4f66;background:#1f2c3d;color:#eef4fa;cursor:pointer}
 a{display:inline-block;text-decoration:none;color:#8bd7ff}
 button.go{background:#1b7f4b;border-color:#28a865;font-weight:650} button.stop{background:#dc303d;border-color:#f25c66;font-weight:700}
 pre{white-space:pre-wrap;background:#1c2635;padding:10px;border-radius:10px;border:1px solid #2e3e54;font-size:13px;line-height:1.4;margin:6px 0}
 canvas{width:100%;background:#0b121b;border:1px solid #2e3e54;border-radius:10px}
 .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:7px;background:#1a2330;padding:10px;border-radius:10px;border:1px solid #2e3e54}
 .grid label{display:flex;flex-direction:column;font-size:12.5px;color:#b8c7d9}
 .grid input{margin-top:3px;padding:6px;border-radius:6px;border:1px solid #41556e;background:#0f1620;color:#fff;font:14px monospace}
 .note{color:#ffd078;font-size:13px} button.big2{font-size:1.1rem;padding:12px 18px} .big{font-size:1.1rem;font-weight:650}
</style>
<h1>Low goal A · Vive waypoint route</h1>
<p class="note">Automatic low scoring always targets A. White-line endpoints: (1731,3636.5) to (1852,3198); stop within the 6 cm waypoint region to adjust. Final release midpoint: (1824.5,3644.5), heading about -179.3 degrees. Final axle tolerance: +/-10 cm on each X/Y axis; stop, align, then open the jaw. Route: waypoint 1 (4978,4198), waypoint 2 (3011,4150), white-line adjustment area, then approach and align at the release position. The first three points use the Vive points controller. No legacy detour, retreat or replanning. B and high-goal settings are unchanged.</p>
<div><a href="/s3">&larr; Manual</a><a href="/s3/auto">Cube auto</a><a href="/s3/goal/csv">Last run CSV</a><a href="/s3/hpatrol" style="background:#6b3fa0;color:#fff">High goal &rarr;</a></div>
<p class="note">Each button / refresh = 1 HTTP request (Top Hat packet). "Live" polls once per second.</p>
<div>
 <button class="go big2" onclick="cmd('start','n')">Score A</button><button class="go big2" onclick="cmd('chain','n')">Grab + Score A</button><br>
 <button class="go" onclick="cmd('start','a')">Score A</button><button class="go" onclick="cmd('start','b')">Score B</button>
 <button class="go" onclick="cmd('chain','a')">Grab + Score A</button><button class="go" onclick="cmd('chain','b')">Grab + Score B</button>
 <button class="stop" onclick="cmd('stop')">STOP</button>
 <button onclick="refresh()">Refresh</button><label><input type="checkbox" id="live" onchange="live()"> Live</label>
</div>
<div id="head" class="big">-</div>
<div id="near" class="note"></div>
<canvas id="map" width="820" height="430"></canvas>
<pre id="st">Loading...</pre>
<h2>Legacy teaching / B goal settings</h2><p class="note">The new A route uses the white-line and release coordinates listed above. Legacy A teaching below does not change this route.</p>
<p class="note">Release pose: robot facing the wall, cube held and lifted, cube in the middle of the opening. Edges: hold the RIGHT Vive on the goal-mouth edge.</p>
<div>
 <button onclick="cmd('teach','a','pose')">Teach release pose A</button><button onclick="cmd('teach','b','pose')">Teach release pose B</button>
 <button onclick="cmd('forget','a')">Forget pose A</button><button onclick="cmd('forget','b')">Forget pose B</button><br>
 <button onclick="cmd('teach','a','e1')">Edge A1</button><button onclick="cmd('teach','a','e2')">Edge A2</button>
 <button onclick="cmd('teach','b','e1')">Edge B1</button><button onclick="cmd('teach','b','e2')">Edge B2</button>
</div>
<h2>High goal</h2>
<p><a href="/s3/hpatrol" style="display:inline-block;padding:.8rem 1.4rem;border-radius:.6rem;background:#6b3fa0;color:#fff;font-weight:700;font-size:1.1rem;text-decoration:none">Open the high goal page (wall patrol + Vive release) &rarr;</a></p>
<pre id="hi" style="display:none">-</pre>
<h2>Settings (saved on the S3)</h2>
<div class="grid" id="cfg"></div>
<div><button onclick="save()">Save settings</button><button onclick="if(confirm('Reset all goal settings to the 12-07 defaults?'))cmd('defaults')">Defaults</button></div>
<script>
const F=[['ts','Turn sign (1/-1)'],['doff','Dual heading offset (deg)'],['swap','Swap L/R Vive pins (1/0)'],['merge','Safe corridor merge (1/0)'],['upm','Vive units per mm'],
['sr','Sensor right of centre (mm)'],['sf','Sensor ahead of centre (mm)'],['cube','Centre to cube (mm)'],['appr','Approach point (mm)'],
['rel','Release dist, untaught (mm)'],['trim','Lateral trim, untaught (mm)'],['tof','ToF stop, untaught (mm, 0 off)'],
['ltol','Cube lateral tol (mm)'],['htol','Heading tol (deg)'],['retry','Max retries'],['any','Release anyway (1/0)'],
['back','Back off after release (mm)'],['cru','Cruise (cps)'],['turn','Turn (cps)'],['apc','Approach (cps)'],['minc','Min wheel (cps)'],
['a1x','A edge1 x'],['a1y','A edge1 y'],['a2x','A edge2 x'],['a2y','A edge2 y'],['b1x','B edge1 x'],['b1y','B edge1 y'],['b2x','B edge2 x'],['b2y','B edge2 y']];
const G=document.getElementById('cfg');
G.innerHTML=F.map(f=>`<label>${f[1]}<input id="f_${f[0]}" type="number" step="any"></label>`).join('');
let S=null,timer=null,fillCfg=true;
async function get(u){const r=await fetch(u,{cache:'no-store'});const t=await r.text();try{return JSON.parse(t)}catch(e){document.getElementById('st').textContent=t;return null}}
function show(j){if(!j)return;S=j;
 document.getElementById('hi').textContent=j.hi.map((h,i)=>`high ${i?'B':'A'}: foot ${h.fok?'('+h.f+')':'not taught'} | top ${h.tok?'('+h.t+')':'not taught'} | release ${h.rok?'('+h.r+') ToF '+(h.tof||'none'):'not taught'} | ${h.plan}`).join('\n');
 document.getElementById('head').textContent=`${j.mode} | ${j.note}`;
 document.getElementById('near').textContent=j.dA>=0?`Distance to goal A ${j.dA} mm, goal B ${j.dB} mm -> nearest ${j.dB<j.dA?'B':'A'}${j.auto?' | this run: goal '+j.goal+' (auto)':''}`:'Automatic low goal: A (new straight route)';
 if(j.lock)document.getElementById('near').textContent+=' | TEST: SP locked during this task';
 const r=j.run;
 document.getElementById('st').textContent=
 `last result: ${j.result}\n`+
 `${j.high?'HIGH ':''}goal ${j.goal}  sign ${r.sign>0?'+1':'-1'}${r.learned?' (learned)':''}${r.flipped?' FLIPPED':''}  heading ${r.hok?r.th.toFixed(1)+' deg':'unknown'} from ${r.dual?'BOTH Vives':'one Vive (estimate)'}  fixes ${r.fixes}\n`+
 `left Vive ${j.left.ok?'OK ('+j.left.x+', '+j.left.y+')':'NO'}  | turn gain x${r.gain.toFixed(2)}  dual offset ${r.doff.toFixed(1)} deg  curve bias ${r.bias.toFixed(2)} deg/m\n`+
 `to target ${r.dist} mm  err ${r.err.toFixed(1)} deg  | wall ${r.along} mm (stop ${r.stop})  cube lateral ${r.lat} mm  heading to wall ${r.psi.toFixed(1)} deg  retries ${r.retries}\n`+
 `check: ${r.check||'-'}\n`+
 `wheels L ${r.L} R ${r.R}  ack ${j.ack}  front ToF ${j.front}  | Vive ${j.vive.ok?'OK':'NO'} (${j.vive.x}, ${j.vive.y}) age ${j.vive.age} ms | gripper ${j.grip}`;
 const c=j.cfg,v={ts:c.ts,doff:c.doff,swap:c.swap,merge:c.merge,upm:c.upm,sr:c.sr,sf:c.sf,cube:c.cube,appr:c.appr,rel:c.rel,trim:c.trim,tof:c.tof,
 ltol:c.ltol,htol:c.htol,retry:c.retry,any:c.any,back:c.back,cru:c.cru,turn:c.turn,apc:c.apc,minc:c.minc,
 a1x:j.goals[0].e1[0],a1y:j.goals[0].e1[1],a2x:j.goals[0].e2[0],a2y:j.goals[0].e2[1],b1x:j.goals[1].e1[0],b1y:j.goals[1].e1[1],b2x:j.goals[1].e2[0],b2y:j.goals[1].e2[1]};
 if(fillCfg){for(const k in v){const e=document.getElementById('f_'+k);if(e)e.value=v[k]}fillCfg=false}   // Live never overwrites what you type
 draw(j)}
function draw(j){const cv=document.getElementById('map'),x=cv.getContext('2d');x.clearRect(0,0,cv.width,cv.height);
 const whiteA=[1731,3636.5],whiteB=[1852,3198],releaseA=[1824.5,3644.5]; const P=[[4978,4198],[3011,4150],whiteA,whiteB,releaseA];j.goals.forEach(g=>{P.push(g.e1,g.e2);if(g.taught)P.push(g.s)});j.path.forEach(p=>P.push(p));if(j.vive.ok)P.push([j.vive.x,j.vive.y]);if(j.me&&j.me.ok)P.push([j.me.x,j.me.y]);
 j.hi.forEach(h=>{if(h.fok)P.push(h.f);if(h.tok)P.push(h.t);if(h.rok)P.push(h.r)});
 (j.box||[]).forEach(p=>P.push(p));(j.obs||[]).forEach(q=>q.forEach(p=>P.push(p)));
 let x0=Math.min(...P.map(p=>p[0]))-250,x1=Math.max(...P.map(p=>p[0]))+250,y0=Math.min(...P.map(p=>p[1]))-400,y1=Math.max(...P.map(p=>p[1]))+400;
 const k=Math.min(cv.width/(x1-x0),cv.height/(y1-y0)),X=p=>(p[0]-x0)*k,Y=p=>cv.height-(p[1]-y0)*k;
 x.font='13px system-ui';
 const poly=(q,fill,stroke,dash)=>{if(!q||!q.length)return;x.beginPath();q.forEach((p,i)=>i?x.lineTo(X(p),Y(p)):x.moveTo(X(p),Y(p)));x.closePath();
  if(fill){x.fillStyle=fill;x.fill()}if(stroke){x.strokeStyle=stroke;x.lineWidth=2;x.setLineDash(dash||[]);x.stroke();x.setLineDash([])}};
 if(j.box){poly(j.box,null,'#667',[8,6]);x.fillStyle='#889';x.fillText('field edge (12-07 H, approx.)',X(j.box[2])+6,Y(j.box[2])+16)}
 if(j.obs){const nm=['bridge','red bin stand','blue bin stand'];j.obs.forEach((q,i)=>{poly(q,i?'rgba(255,92,122,.35)':'rgba(150,150,170,.35)',i?'#ff5c7a':'#aab');
  const c=q.reduce((a,p)=>[a[0]+p[0]/q.length,a[1]+p[1]/q.length],[0,0]);x.fillStyle='#dde';x.fillText(nm[i]||'obstacle',X(c)-30,Y(c)+(i?-14:4))})}
 if(j.route&&j.route.length){x.strokeStyle='#4dd0e1';x.lineWidth=2;x.setLineDash([4,4]);x.beginPath();j.route.forEach((p,i)=>i?x.lineTo(X(p),Y(p)):x.moveTo(X(p),Y(p)));x.stroke();x.setLineDash([]);
  x.fillStyle='#4dd0e1';j.route.forEach((p,i)=>{x.beginPath();x.arc(X(p),Y(p),4,0,7);x.fill();x.fillText('wp'+(i+1),X(p)+6,Y(p)-6)})}
 x.strokeStyle='#4dd0e1';x.lineWidth=2;x.beginPath();[[4978,4198],[3011,4150],whiteA].forEach((p,i)=>{if(i)x.lineTo(X(p),Y(p));else x.moveTo(X(p),Y(p));x.fillStyle='#4dd0e1';x.fillText('WP'+(i+1),X(p)+6,Y(p)-6)});x.stroke();
 x.strokeStyle='#fff';x.lineWidth=4;x.beginPath();x.moveTo(X(whiteA),Y(whiteA));x.lineTo(X(whiteB),Y(whiteB));x.stroke();x.fillStyle='#fff';x.fillText('White line / 60 mm',X(whiteB)+8,Y(whiteB));x.fillStyle='#ffb347';x.beginPath();x.arc(X(releaseA),Y(releaseA),6,0,7);x.fill();x.fillText('New A release',X(releaseA)+8,Y(releaseA));
 j.goals.forEach((g,i)=>{if(i===0)return;x.strokeStyle='#ffb347';x.lineWidth=5;x.beginPath();x.moveTo(X(g.e1),Y(g.e1));x.lineTo(X(g.e2),Y(g.e2));x.stroke();
  x.fillStyle='#ffb347';x.fillText('goal '+(i?'B':'A'),X(g.e1)+6,Y(g.e1)+16);
  if(g.taught){x.fillStyle='#7cf';x.beginPath();x.arc(X(g.s),Y(g.s),4,0,7);x.fill();x.fillText('taught S',X(g.s)+6,Y(g.s)-6)}});
 j.hi.forEach((h,i)=>{x.fillStyle=x.strokeStyle='#d58cff';x.lineWidth=2;if(h.fok&&h.rok){x.setLineDash([6,4]);x.beginPath();x.moveTo(X(h.f),Y(h.f));x.lineTo(X(h.r),Y(h.r));x.stroke();x.setLineDash([])}
  if(h.fok){x.beginPath();x.arc(X(h.f),Y(h.f),4,0,7);x.fill();x.fillText('foot '+(i?'B':'A'),X(h.f)+6,Y(h.f)+14)}
  if(h.tok){x.beginPath();x.arc(X(h.t),Y(h.t),4,0,7);x.fill();x.fillText('top '+(i?'B':'A'),X(h.t)+6,Y(h.t)+14)}
  });   // [HPWEB 12-08] old high-goal markers removed (high goal = /s3/hpatrol)
 if(j.path.length){x.strokeStyle='#5fd38d';x.lineWidth=2;x.beginPath();j.path.forEach((p,i)=>i?x.lineTo(X(p),Y(p)):x.moveTo(X(p),Y(p)));x.stroke()}
 if(j.vive.ok){x.fillStyle='#fff';x.beginPath();x.arc(X([j.vive.x,j.vive.y]),Y([j.vive.x,j.vive.y]),4,0,7);x.fill()}
 const m=j.me;if(m&&m.ok){const c=[m.x,m.y],L=220,h=m.th*Math.PI/180,e=[c[0]+L*Math.cos(h),c[1]+L*Math.sin(h)];
  x.strokeStyle='#ff5c7a';x.lineWidth=3;x.beginPath();x.moveTo(X(c),Y(c));x.lineTo(X(e),Y(e));x.stroke();
  x.fillStyle='#ff5c7a';x.beginPath();x.arc(X(c),Y(c),7,0,7);x.fill();x.fillText('robot now',X(c)+9,Y(c)+16)}
 x.fillStyle='#8aa';x.fillText('Vive x ->  green = last run path, red = robot now, white = right sensor, grey = bridge, pink = bin stands, cyan = planned waypoints'+(j.rwhy?' ('+j.rwhy+', release shift '+j.rshift+' mm)':''),8,cv.height-8)}
async function refresh(){show(await get('/s3/goal/status'))}
async function cmd(c,g,k){fillCfg=true;let u='/s3/goal/cmd?c='+c;if(g)u+='&g='+g;if(k)u+='&k='+k;show(await get(u))}
async function save(){const p=new URLSearchParams();F.forEach(f=>p.append(f[0],document.getElementById('f_'+f[0]).value));fillCfg=true;show(await get('/s3/goal/cfg?'+p))}
function live(){if(timer){clearInterval(timer);timer=null}const on=document.getElementById('live').checked;try{localStorage.setItem('goalLive',on?'1':'0')}catch(e){}if(on)timer=setInterval(refresh,1000)}
try{if(localStorage.getItem('goalLive')==='1'){document.getElementById('live').checked=true;live()}}catch(e){}
refresh();
</script>)GOALHTML";

static void handleGoalPage() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", FPSTR(GOAL_PAGE));
}

static void sendGoalStatus() {
  const auto &c = gsCfg;
  if (!goalScoreBusy()) gsPickNearest();        // live distances while idle (keeps the last pick during a run)
  const ViveState v = readVive();
  const GoalNav::Vec C = gsCtl.centre();
  String j; j.reserve(3600);
  char b[900];
  snprintf(b, sizeof(b),
           "{\"mode\":\"%s\",\"note\":\"%s\",\"result\":\"%s\",\"goal\":\"%c\",\"auto\":%s,\"dA\":%.0f,\"dB\":%.0f,\"ack\":%u,\"front\":%u,\"grip\":\"%s\","
           "\"vive\":{\"ok\":%s,\"x\":%u,\"y\":%u,\"age\":%lu},"
           "\"run\":{\"sign\":%d,\"learned\":%s,\"flipped\":%s,\"hok\":%s,\"th\":%.1f,\"cx\":%.0f,\"cy\":%.0f,\"err\":%.1f,\"dist\":%.0f,"
           "\"along\":%.0f,\"stop\":%.0f,\"lat\":%.0f,\"psi\":%.1f,\"retries\":%d,\"fixes\":%d,\"bias\":%.2f,\"L\":%d,\"R\":%d,\"check\":\"%s\","
           "\"dual\":%s,\"dsign\":%s,\"gain\":%.2f,\"doff\":%.1f},\"left\":{\"ok\":%s,\"x\":%u,\"y\":%u},",
           gsModeName(), gsNote, gsResult, gsGoal ? 'B' : 'A', gsAuto ? "true" : "false", gsDistA, gsDistB, cubeDriveAck.status, cubeDriveAck.frontMm, gripperGetStatus().state,
           v.rok ? "true" : "false", v.rx, v.ry, (unsigned long)(v.updatedAt ? millis() - v.updatedAt : 0),
           gsCtl.turnSign(), gsCtl.turnSignLearned() ? "true" : "false", gsCtl.turnSignFlipped() ? "true" : "false",
           gsCtl.haveHeading() ? "true" : "false", gsOutThDeg(C, gsCtl.headingDeg()), gsOutPt(C).x, gsOutPt(C).y, gsCtl.errDeg(), gsCtl.distMm(),
           gsCtl.alongMm(), gsCtl.stopMm(), gsCtl.cubeLatMm(), gsCtl.psiDeg(), gsCtl.retries(), gsCtl.fixes(), gsCtl.biasDegPerM(),
           gsCtl.cmdLeft(), gsCtl.cmdRight(), gsCtl.lastCheck(),
           gsCtl.dualOn() ? "true" : "false", gsCtl.dualSignDecided() ? "true" : "false", gsCtl.rotGain(), gsCtl.dualOffDeg(),
           (v.dual && v.lok) ? "true" : "false", v.lx, v.ly);
  j += b;
  snprintf(b, sizeof(b),
           "\"cfg\":{\"ts\":%d,\"learn\":%d,\"test\":%d,\"doff\":%.1f,\"swap\":%d,\"merge\":%d,\"upm\":%.3f,\"sr\":%.1f,\"sf\":%.1f,\"cube\":%.0f,\"appr\":%.0f,\"rel\":%.0f,\"trim\":%.0f,"
           "\"tof\":%d,\"ltol\":%.0f,\"htol\":%.1f,\"retry\":%d,\"any\":%d,\"back\":%.0f,\"cru\":%.0f,\"turn\":%.0f,\"apc\":%.0f,\"minc\":%.0f},\"goals\":[",
           c.turnSign, c.learnTurnSign ? 1 : 0, c.signTest ? 1 : 0, c.dualOffsetDeg, c.swapLR ? 1 : 0, c.useCorridorMerge ? 1 : 0,
           c.unitsPerMm, c.sensorRightMm, c.sensorFwdMm, c.cubeAheadMm, c.approachMm,
           c.releaseMm, c.latTrimMm, c.tofStopMm, c.latTolMm, c.headTolDeg, c.maxRetries, c.releaseAnyway ? 1 : 0, c.backoffMm,
           c.cruiseCps, c.turnCps, c.approachCps, c.minCps);
  j += b;
  for (int i = 0; i < 2; i++) {
    const auto &g = c.goals[i];
    const GoalNav::Vec pt = (g.taughtDual && GoalNav::norm(g.teachC) > 100.0f) ? g.teachC : g.teachS;
    snprintf(b, sizeof(b), "%s{\"e1\":[%.0f,%.0f],\"e2\":[%.0f,%.0f],\"taught\":%s,\"dual\":%s,\"s\":[%.0f,%.0f],\"tof\":%d}", i ? "," : "",
             g.e1.x, g.e1.y, g.e2.x, g.e2.y, g.taught ? "true" : "false", g.taughtDual ? "true" : "false", pt.x, pt.y, g.teachTofMm);
    j += b;
  }
  j += "],\"high\":"; j += gsHigh ? "true" : "false";   // [HIGH 12-08]
  j += ",\"hi\":[";
  for (int i = 0; i < 2; i++) {
    const auto &h = gsHi[i];
    const char *why = hgWhyNot(i);   // also checks the planned route
    snprintf(b, sizeof(b), "%s{\"fok\":%s,\"f\":[%.0f,%.0f],\"tok\":%s,\"t\":[%.0f,%.0f],\"rok\":%s,\"r\":[%.0f,%.0f],\"tof\":%d,\"plan\":\"%s\"}",
             i ? "," : "", h.footOk ? "true" : "false", h.footC.x, h.footC.y, h.topOk ? "true" : "false", h.topC.x, h.topC.y,
             h.relOk ? "true" : "false", h.relC.x, h.relC.y, h.relTofMm, why ? why : "route OK");
    j += b;
  }
  j += "],\"path\":[";
  const uint32_t n = min(gsRowN, (uint32_t)GS_LOG_ROWS);
  const uint32_t step = n > 80 ? (n + 79) / 80 : 1;
  bool first = true;
  for (uint32_t i = gsRowN - n; i < gsRowN; i += step) {
    const GsRow &r = gsRows[i % GS_LOG_ROWS];
    if (!(r.flags & 2)) continue;                 // no heading yet -> centre unknown
    snprintf(b, sizeof(b), "%s[%u,%u]", first ? "" : ",", r.cx, r.cy); j += b; first = false;
  }
  // [LIVE 12-08] robot pose right now: during a run the controller's centre / heading, idle = from both Vives
  // (midpoint of the two sensors, heading as the controller reads it). ok = false if a sensor is missing.
  {
    bool ok = false; float mx = 0, my = 0, mth = 0;
    const bool fresh = v.updatedAt && millis() - v.updatedAt < 500;
    if (goalScoreBusy() && gsCtl.haveHeading()) { const GoalNav::Vec Cr = gsOutPt(C); ok = true; mx = Cr.x; my = Cr.y; mth = gsOutThDeg(C, gsCtl.headingDeg()); }
    else if (!goalScoreBusy() && fresh && v.dual && v.lok && v.rok) {
      const GoalNav::Vec R = GoalNav::mk(v.rx, v.ry), L = GoalNav::mk(v.lx, v.ly);
      ok = true; mx = (R.x + L.x) * 0.5f; my = (R.y + L.y) * 0.5f; mth = gsCtl.dualHeadingFrom(R, L) * GoalNav::R2D;
    }
    snprintf(b, sizeof(b), "],\"me\":{\"ok\":%s,\"x\":%.0f,\"y\":%.0f,\"th\":%.1f},\"lock\":%s",
             ok ? "true" : "false", mx, my, mth, tophatTestLockSp() ? "true" : "false");
    j += b;
  }
  // [MAP 12-08] field outline (12-07 H), bridge + bin stands (12-08 measurement), last planned route
  {
    FieldMap::Lens lens; FieldMap::Homography H; gsFieldH(lens, H);
    const FieldMap::Pt fc[4] = {FieldMap::pt(0, 0), FieldMap::pt(FieldMap::FIELD_W, 0),
                                FieldMap::pt(FieldMap::FIELD_W, FieldMap::FIELD_L), FieldMap::pt(0, FieldMap::FIELD_L)};
    j += ",\"box\":[";
    for (int i = 0; i < 4; i++) { float x = 0, y = 0; FieldMap::fieldToRaw(lens, H, fc[i], x, y); snprintf(b, sizeof(b), "%s[%.0f,%.0f]", i ? "," : "", x, y); j += b; }
    j += "],\"obs\":[";
    GoalNav::Obstacle ob[3]; const int n = FieldObs::rawObstacles(lens, H, FieldObs::Measured(), ob);
    for (int i = 0; i < n; i++) {
      j += i ? ",[" : "[";
      for (int k = 0; k < ob[i].n; k++) { snprintf(b, sizeof(b), "%s[%.0f,%.0f]", k ? "," : "", ob[i].p[k].x, ob[i].p[k].y); j += b; }
      j += "]";
    }
    j += "],\"route\":[";
    for (int i = 0; i < gsCtl.routeLen(); i++) { snprintf(b, sizeof(b), "%s[%.0f,%.0f]", i ? "," : "", gsOutPt(gsCtl.routePt(i)).x, gsOutPt(gsCtl.routePt(i)).y); j += b; }
    snprintf(b, sizeof(b), "],\"rwhy\":\"%s\",\"rshift\":%.0f}", gsCtl.routeWhy(), gsCtl.releaseShiftMm());
    j += b;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

static void handleGoalStatus() { sendGoalStatus(); }

static void handleGoalCmd() {
  const String c = server.arg("c"), g = server.arg("g"), k = server.arg("k");
  const int gi = (g == "n" || g == "N") ? -1 : (g == "b" || g == "B") ? 1 : 0;
  const bool allowed = motionAllowed();
  if      (c == "hstart")   goalScoreStart(gi < 0 ? 0 : gi, allowed, true);   // [HIGH 12-08]
  else if (c == "hchain")   goalScoreChain(gi < 0 ? 0 : gi, allowed, true);
  else if (c == "hforget")  { gsHi[gi < 0 ? 0 : gi] = GoalNav::HighGoal(); hgSave(); gsNote = "High-goal poses forgotten"; }
  else if (c == "start")    goalScoreStart(gi, allowed);
  else if (c == "chain")    goalScoreChain(gi, allowed);
  else if (c == "stop")     goalScoreStop("Stopped from the goal page");
  else if (gi < 0 && c != "stop" && c != "defaults") gsNote = "Nearest only works for start / chain";
  else if (c == "teach")    goalScoreTeach(gi, k == "e1" ? GsTeach::Edge1 : k == "e2" ? GsTeach::Edge2 :
                                            k == "hfoot" ? GsTeach::HiFoot : k == "htop" ? GsTeach::HiTop : k == "hrel" ? GsTeach::HiRel : GsTeach::Pose, allowed);
  else if (c == "forget")   { gsCfg.goals[gi].taught = false; gsCfg.goals[gi].taughtDual = false; gsSave(); gsNote = "Taught pose forgotten"; }
  else if (c == "defaults") { if (goalScoreBusy()) goalScoreStop("Defaults"); gsDefaults(gsCfg); gsSave(); gsNote = "Defaults restored"; }
  sendGoalStatus();
}

static void handleGoalCfg() {
  if (goalScoreActive()) { gsNote = "Stop the run before changing settings"; sendGoalStatus(); return; }
  auto &c = gsCfg;
  auto num = [](const char *k, float &dst, float lo, float hi) { if (server.hasArg(k) && server.arg(k).length()) dst = constrain(server.arg(k).toFloat(), lo, hi); };
  auto inum = [](const char *k, int &dst, int lo, int hi) { if (server.hasArg(k) && server.arg(k).length()) dst = constrain(server.arg(k).toInt(), lo, hi); };
  auto flag = [](const char *k, bool &dst) { if (server.hasArg(k) && server.arg(k).length()) dst = server.arg(k).toInt() != 0; };
  if (server.hasArg("ts") && server.arg("ts").length()) c.turnSign = server.arg("ts").toInt() < 0 ? -1 : 1;
  flag("learn", c.learnTurnSign); flag("test", c.signTest); flag("any", c.releaseAnyway);
  flag("swap", c.swapLR); flag("merge", c.useCorridorMerge);
  num("doff", c.dualOffsetDeg, -180.0f, 180.0f);
  num("upm", c.unitsPerMm, 0.5f, 3.0f);   num("sr", c.sensorRightMm, -200, 200); num("sf", c.sensorFwdMm, -200, 200);
  num("cube", c.cubeAheadMm, 0, 500);     num("appr", c.approachMm, 250, 1500);  num("rel", c.releaseMm, 80, 600);
  num("trim", c.latTrimMm, -300, 300);    inum("tof", c.tofStopMm, 0, 1000);
  num("ltol", c.latTolMm, 5, 100);        num("htol", c.headTolDeg, 2, 30);      inum("retry", c.maxRetries, 0, 5);
  num("back", c.backoffMm, 0, 500);       num("cru", c.cruiseCps, 80, 650);      num("turn", c.turnCps, 70, 450);
  num("apc", c.approachCps, 70, 350);     num("minc", c.minCps, 40, 250);
  c.maxCps = min(680.0f, max(480.0f, c.cruiseCps + 80.0f));
  num("a1x", c.goals[0].e1.x, 0, 9000); num("a1y", c.goals[0].e1.y, 0, 9000); num("a2x", c.goals[0].e2.x, 0, 9000); num("a2y", c.goals[0].e2.y, 0, 9000);
  num("b1x", c.goals[1].e1.x, 0, 9000); num("b1y", c.goals[1].e1.y, 0, 9000); num("b2x", c.goals[1].e2.x, 0, 9000); num("b2y", c.goals[1].e2.y, 0, 9000);
  gsSave();
  gsNote = "Settings saved";
  sendGoalStatus();
}

// [FEED 12-08] GET /s3/goal/feed?boot=&run=&from=&ev=  incremental run log for the PC recorder (tools/goal_recorder).
// Returns at most 25 rows + 10 events after 'from' / 'ev' (115200 baud link: keep replies ~2.5 KB), the live pose,
// live ToF and the planned route. boot changes when the S3 restarts, run when a new run starts (log restarts at 0).
static void gsJsonText(String &j, const char *t) {
  j += '"';
  for (const char *p = t ? t : ""; *p; p++) j += (*p == '"' || *p == '\\' || (uint8_t)*p < 32) ? '\'' : *p;
  j += '"';
}
static void handleGoalFeed() {
  static uint32_t bootId = 0;
  if (!bootId) bootId = (esp_random() % 900000u) + 100000u;
  const uint32_t run = server.hasArg("run") ? strtoul(server.arg("run").c_str(), nullptr, 10) : 0;
  const uint32_t boot = server.hasArg("boot") ? strtoul(server.arg("boot").c_str(), nullptr, 10) : 0;
  uint32_t from = server.hasArg("from") ? strtoul(server.arg("from").c_str(), nullptr, 10) : 0;
  uint32_t evFrom = server.hasArg("ev") ? strtoul(server.arg("ev").c_str(), nullptr, 10) : 0;
  if (run != gsRunId || boot != bootId) { from = 0; evFrom = 0; }
  const uint32_t first = gsRowN > GS_LOG_ROWS ? gsRowN - GS_LOG_ROWS : 0;
  if (from < first) from = first;
  if (from > gsRowN) from = gsRowN;
  const uint32_t to = min(gsRowN, from + 25u);
  const uint32_t evFirst = gsEvN > GS_LOG_EVENTS ? gsEvN - GS_LOG_EVENTS : 0;
  if (evFrom < evFirst) evFrom = evFirst;
  if (evFrom > gsEvN) evFrom = gsEvN;
  const uint32_t evTo = min(gsEvN, evFrom + 10u);
  const ViveState v = readVive();
  String j; j.reserve(3200);
  char b[260];
  snprintf(b, sizeof(b), "{\"boot\":%lu,\"run\":%lu,\"t\":%lu,\"busy\":%d,\"high\":%d,\"goal\":\"%c\",\"state\":\"%s\",\"mode\":\"%s\",\"note\":",
           (unsigned long)bootId, (unsigned long)gsRunId, (unsigned long)(millis() - gsRunStart), goalScoreBusy() ? 1 : 0, gsHigh ? 1 : 0,
           gsGoal ? 'B' : 'A', GoalNav::stateName(gsCtl.state()), gsModeName());
  j += b; gsJsonText(j, gsNote); j += ",\"result\":"; gsJsonText(j, gsResult); j += ",\"cnote\":"; gsJsonText(j, gsCtl.note());
  snprintf(b, sizeof(b), ",\"rowN\":%lu,\"from\":%lu,\"rows\":[", (unsigned long)gsRowN, (unsigned long)from);
  j += b;
  for (uint32_t i = from; i < to; i++) {
    const GsRow &r = gsRows[i % GS_LOG_ROWS];
    snprintf(b, sizeof(b), "%s[%lu,%u,%u,%d,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u]", i > from ? "," : "",
             (unsigned long)r.ms, r.st, r.flags, r.sign, r.ack, r.sx, r.sy, r.lx, r.ly, r.cx, r.cy, r.front,
             r.th10, r.err10, r.dist, r.along, r.lat, r.psi10, r.L, r.R, r.rf, r.rm);
    j += b;
  }
  snprintf(b, sizeof(b), "],\"evN\":%lu,\"evFrom\":%lu,\"ev\":[", (unsigned long)gsEvN, (unsigned long)evFrom);
  j += b;
  for (uint32_t i = evFrom; i < evTo; i++) {
    const GsEvent &e = gsEvents[i % GS_LOG_EVENTS];
    snprintf(b, sizeof(b), "%s[%lu,\"%s\",", i > evFrom ? "," : "", (unsigned long)e.ms, GoalNav::stateName((GoalNav::State)e.st));
    j += b; gsJsonText(j, e.note); j += ']';
  }
  // live pose (same as the goal page): controller during a run, both Vives while idle
  bool ok = false; float mx = 0, my = 0, mth = 0;
  const bool fresh = v.updatedAt && millis() - v.updatedAt < 500;
  if (goalScoreBusy() && gsCtl.haveHeading()) { const GoalNav::Vec C = gsCtl.centre(), Cr = gsOutPt(C); ok = true; mx = Cr.x; my = Cr.y; mth = gsOutThDeg(C, gsCtl.headingDeg()); }
  else if (!goalScoreBusy() && fresh && v.dual && v.lok && v.rok) {
    const GoalNav::Vec R = GoalNav::mk(v.rx, v.ry), L = GoalNav::mk(v.lx, v.ly);
    ok = true; mx = (R.x + L.x) * 0.5f; my = (R.y + L.y) * 0.5f; mth = gsCtl.dualHeadingFrom(R, L) * GoalNav::R2D;
  }
  snprintf(b, sizeof(b), "],\"me\":{\"ok\":%d,\"x\":%.0f,\"y\":%.0f,\"th\":%.1f},\"vive\":[%d,%u,%u,%d,%u,%u,%lu],\"tof\":[%u,%u,%u],\"lock\":%d,\"route\":[",
           ok ? 1 : 0, mx, my, mth, v.rok ? 1 : 0, v.rx, v.ry, (v.dual && v.lok) ? 1 : 0, v.lx, v.ly,
           (unsigned long)(v.updatedAt ? millis() - v.updatedAt : 99999), cubeDriveAck.frontMm, cubeDriveAck.rfMm, cubeDriveAck.rmMm,
           tophatTestLockSp() ? 1 : 0);
  j += b;
  for (int i = 0; i < gsCtl.routeLen(); i++) { snprintf(b, sizeof(b), "%s[%.0f,%.0f]", i ? "," : "", gsOutPt(gsCtl.routePt(i)).x, gsOutPt(gsCtl.routePt(i)).y); j += b; }
  const GoalNav::Vec ap = gsOutPt(gsCtl.approachTarget());
  snprintf(b, sizeof(b), "],\"ap\":[%.0f,%.0f],\"rwhy\":", ap.x, ap.y);
  j += b; gsJsonText(j, gsCtl.routeWhy());
  snprintf(b, sizeof(b), ",\"rshift\":%.0f,\"nobs\":%d}", gsCtl.releaseShiftMm(), gsCtl.obstacleCount());
  j += b;
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

static void handleGoalCsv() {
  if (goalScoreActive()) { server.send(409, "text/plain", "Run in progress: stop it first, or use serial 'glog'"); return; }
  const uint32_t n = min(gsRowN, (uint32_t)GS_LOG_ROWS);
  const uint32_t step = n > 250 ? (n + 249) / 250 : 1;
  String out; out.reserve(26000);
  out += "# result: "; out += gsResult; out += "\n";
  const uint32_t nEv = min(gsEvN, (uint32_t)GS_LOG_EVENTS);
  for (uint32_t i = gsEvN - nEv; i < gsEvN; i++) {
    const GsEvent &e = gsEvents[i % GS_LOG_EVENTS];
    out += "# event "; out += e.ms; out += " "; out += GoalNav::stateName((GoalNav::State)e.st); out += " "; out += e.note; out += "\n";
  }
  out += GS_CSV_HEAD;
  char line[200];
  for (uint32_t i = gsRowN - n; i < gsRowN; i += step) { gsRowCsv(gsRows[i % GS_LOG_ROWS], line, sizeof(line)); out += line; }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/csv", out);
}
