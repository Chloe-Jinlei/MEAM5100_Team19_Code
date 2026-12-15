const fs=require('fs'),path=require('path'),http=require('http');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE || 'playwright');
const root=path.resolve(__dirname,'..');
const out=process.env.SCREENSHOT_DIR || path.join(root,'screenshots');fs.mkdirSync(out,{recursive:true});
const fixture=JSON.parse(fs.readFileSync(path.join(__dirname,'preview_fixtures.json'),'utf8'));
fixture.status.test=false;fixture.arm.beacon={stale:false,freq:'25 Hz',goal:'Low goal A',lpp:420,rpp:415,err:0.01};
fixture.drive.vive={...fixture.drive.vive,x:3011,y:4150,lx:3025,ly:4007,rx:2997,ry:4293,hdg:-177.5,sep:287,upmm:1.55};
fixture.goal.note='Offline preview: no robot connected';fixture.goal.result='No live run';
fixture.goal.hi=[{fok:false,tok:false,rok:false,plan:'Offline preview'},{fok:false,tok:false,rok:false,plan:'Offline preview'}];
fixture.goal.me={ok:true,x:3011,y:4150,th:-177.5};
fixture.goal.path=[[4978,4198],[3011,4150],[1852,3198],[1824.5,3644.5]];
fixture.goal.vive={ok:true,x:2997,y:4293,age:30};fixture.goal.left={ok:true,x:3025,y:4007};
fixture.goal.goals[0].s=[1824.5,3644.5];fixture.goal.run.check='Offline sample';
fixture.mission={count:0,total:3,step:'IDLE',note:'Offline preview: ready',detail:'Start pose is recorded when the task starts.',hz:25,startX:3011,startY:4150};
fixture.high={mode:'IDLE',note:'Offline preview: no robot connected',result:'No live run',plan_ok:false,plan_why:'Preview only; live plan is not evaluated',vive:true,s_mm:0,lat_mm:0,axle_mm:0,hdg:92.7,armed:false,drv:'STOPPED',err:0,poses:['up crest wall: L(3231,2774) R(3270,2489)','up crest field: L(3282,3246) R(3315,2926)','release: L(4626,3155) R(4932,3186) C(4779,3171)'],ev:['Offline preview: no task has been started.']};
fixture.beacon={mode:'IDLE',result:'Ready',note:'Offline preview',freq:25,L:420,R:415,err:0.01,yawDeg:0,valid:true,ts:1,rg:1};
fixture.beacon.last='No live run';fixture.beacon.beacon={freq:'25Hz',lpp:420,rpp:415,lclip:0,rclip:0,mode:'IDLE',valid:true,aligned:true,err:0.01,stopBand:0.08};
const pages={'/':'app','/s3/auto':'autoPage','/s3/log':'log','/s3/cam':'cam','/s3/goal':'goal','/s3/beacon':'beacon'};
const raw={};
for(const [url,file,symbol] of [['/s3/hpatrol','high_patrol.h','HP_PAGE'],['/s3/mission','score_mission.h','MISSION_PAGE']]){
 const s=fs.readFileSync(path.join(root,'s3_integrated',file),'utf8');
 const re=new RegExp(symbol+'\\[\\]\\s+PROGMEM\\s*=\\s*R"([^ (]+)\\(([\\s\\S]*?)\\)\\1"');const m=s.match(re);if(!m)throw Error('Missing raw page '+file);raw[url]=m[2];
}
const requests=[],errors=[],shots=[],checks=[];
const assert=require('assert'),zlib=require('zlib');
const assets={};const header=fs.readFileSync(path.join(root,'Drive_ESP32_WROOM_ViveCube_S3Web/web_assets.h'),'utf8');
for(const m of header.matchAll(/const\s+uint8_t\s+(\w+)\[\]\s+PROGMEM\s*=\s*\{([\s\S]*?)\};/g))assets[m[1]]=zlib.gunzipSync(Buffer.from([...m[2].matchAll(/0x([0-9a-fA-F]{2})/g)].map(x=>parseInt(x[1],16)))).toString('utf8');
raw['/s3/hpatrol']=assets.highPage;raw['/s3/mission']=assets.mission;
const server=http.createServer(async(req,res)=>{
 const u=new URL(req.url,'http://127.0.0.1'),p=u.pathname;let requestBody='';for await(const chunk of req)requestBody+=chunk;requests.push(p+u.search+(requestBody?' BODY '+requestBody:''));
 let page=pages[p]?assets[pages[p]]:raw[p];
 if(p==='/s3/hpatrol'&&u.search)page=null;
 if(page){res.writeHead(200,{'Content-Type':'text/html; charset=utf-8','Set-Cookie':'t19_session=12345; Path=/; SameSite=Strict'});res.end(page);return;}
 let key=p==='/telemetry'?'drive':p==='/s3/hpatrol'?'high':p.startsWith('/s3/mission/')?'mission':p.startsWith('/s3/beacon/')?'beacon':p.startsWith('/s3/ui/')?(p==='/s3/ui/config'?'cfg':'status'):['/s3/telemetry','/s3/arm','/s3/gripper'].includes(p)?'arm':p.startsWith('/s3/goal/')?'goal':p==='/s3/auto/log'?'log':p==='/s3/cam/log'?'cam':null;
 if(key){res.writeHead(200,{'Content-Type':'application/json'});res.end(JSON.stringify(fixture[key]));return;}
 if(p.startsWith('/s3/auto/')){res.end('State: IDLE\nOffline preview: no robot connected');return;}
 res.writeHead(204);res.end();
});
(async()=>{
 await new Promise(r=>server.listen(0,'127.0.0.1',r));const origin='http://127.0.0.1:'+server.address().port;
 const browser=await chromium.launch({channel:'msedge',headless:true});
 function check(label,result){assert(result,label);checks.push(label);console.log('PASS '+label);}
 try{
  const context=await browser.newContext({viewport:{width:1440,height:1100},deviceScaleFactor:1});
  await context.route('**/*',r=>new URL(r.request().url()).origin===origin?r.continue():r.abort());
  const page=await context.newPage();page.on('pageerror',e=>errors.push(String(e)));
  await page.goto(origin,{waitUntil:'networkidle'});
  check('All 13 ordered sections exist',await page.locator('section.workspace-section').count()===13);
  check('All sections are visible without tab switching',await page.locator('section.workspace-section:visible').count()===13);
  await page.evaluate(()=>window.T19Workspace.loadAll());
  check('All 7 inline tools loaded',await page.locator('.tool-host.loaded iframe').count()===7);
  const sections=[['match','Match controls'],['drive','Manual driving'],['arm','Arm and gripper'],['nav','Vive navigation'],['patrol','Wall patrol'],['low','Low goal'],['high','High goal'],['beacon','Beacon'],['mission','Automatic scoring'],['pickup','Grab settings'],['camera','Camera'],['logs','Run logs'],['diagnostics','System status']];
  const f=async key=>await (await page.locator('#view-'+key+' iframe').elementHandle()).contentFrame();
  check('Low-goal map status rendered',(await (await f('low')).locator('#st').innerText()).includes('last result'));
  check('Beacon status rendered',(await (await f('beacon')).locator('#beacon-freq').innerText())==='25Hz');
  await page.locator('#app-refresh').click();await page.waitForTimeout(250);
  const low=await f('low');await low.getByRole('button',{name:'Score A',exact:true}).click();await page.waitForTimeout(150);
  check('Low goal uses existing A command',requests.some(x=>x.includes('/s3/goal/cmd?c=start&g=a')));
  const high=await f('high');await high.getByRole('button',{name:'High (patrol)',exact:true}).click();await page.waitForTimeout(150);
  check('High-goal command unchanged',requests.includes('/s3/hpatrol?c=start'));
  const mission=await f('mission');await mission.locator('[data-c="triple"]').click();await page.waitForTimeout(150);
  check('Three-cube command unchanged',requests.includes('/s3/mission/cmd?c=triple'));
  const camera=await f('camera');await camera.locator('#liveBtn').click();await page.waitForTimeout(200);await camera.locator('#liveBtn').click();
  await camera.evaluate(()=>window.previewMarker='retained');
  await page.evaluate(()=>T19GoSection('match'));await page.waitForTimeout(200);await page.evaluate(()=>T19GoSection('camera'));await page.waitForTimeout(200);
  check('Tool state survives section navigation',await camera.evaluate(()=>window.previewMarker==='retained'));
  await high.locator('a[href="/s3/goal"]').click();await page.waitForTimeout(150);
  check('Tool links jump within main page',page.url().includes('#view-low')&&page.frames().length===8);
  // Simulated commands only; every endpoint is served by the local fixture server.
  await page.locator('[data-tab="drive"]').click();const forward=page.locator('[data-motion="forward"]');await forward.scrollIntoViewIfNeeded();await forward.dispatchEvent('pointerdown',{pointerId:1,button:0});await page.waitForTimeout(100);await forward.dispatchEvent('pointerup',{pointerId:1,button:0});
  await page.locator('#app-stop').click();await page.waitForTimeout(250);
  check('Global STOP reaches both controllers',requests.some(x=>x.startsWith('/drive BODY')&&x.includes('stop'))&&requests.includes('/s3/ui/stop'));
  check('Global STOP acknowledged',(await page.locator('#app-stop-status').innerText()).includes('Confirmed'));
  const han=new RegExp(String.fromCodePoint(91,13312,45,40959,93));
  for(const fr of page.frames())check('English text in '+(fr===page.mainFrame()?'main page':await fr.title()),!han.test(await fr.locator('body').innerText()));
  for(let i=0;i<sections.length;i++){
    const [key,label]=sections[i],file=String(i+1).padStart(2,'0')+'-'+key+'.png';
    const section=page.locator('#view-'+key);await section.scrollIntoViewIfNeeded();await page.waitForTimeout(250);
    await section.screenshot({path:path.join(out,file),animations:'disabled',style:'.section-menu,.stop-dock{visibility:hidden!important}'});shots.push({file,label});
  }
  await page.evaluate(()=>window.scrollTo(0,0));await page.waitForTimeout(250);await page.screenshot({path:path.join(out,'14-desktop-home.png')});
  await page.screenshot({path:path.join(out,'15-full-page.png'),fullPage:true});
  await page.setViewportSize({width:430,height:932});await page.evaluate(()=>window.scrollTo(0,0));await page.waitForTimeout(350);
  check('Mobile main page fits width',await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
  await page.screenshot({path:path.join(out,'16-mobile-home.png')});
  await page.locator('#view-mission').screenshot({path:path.join(out,'17-mobile-scoring.png'),style:'.section-menu,.stop-dock{visibility:hidden!important}'});
  for(const key of ['low','high','mission','beacon','pickup','camera','logs']){
    const fr=await f(key);check('Mobile tool width: '+key,await fr.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
  }
  check('No browser runtime errors',errors.length===0);
  fs.writeFileSync(path.join(root,'tools/single_page_validation.json'),JSON.stringify({checks,errors,requests,mode:'Offline synthetic data only; no robot connection'},null,2));
  fs.writeFileSync(path.join(out,'README.txt'),'Team 19 - single-page English control UI\nAll 13 sections are on the same scrolling page.\nScreenshots show offline synthetic data, not a live robot run.\n\n'+shots.map(x=>x.file+' : '+x.label).join('\n')+'\n14-desktop-home.png : Desktop entry\n15-full-page.png : Entire page\n16-mobile-home.png : Mobile entry\n17-mobile-scoring.png : Mobile scoring\n');
  console.log(JSON.stringify({out,checks:checks.length,images:17,errors}));
 }finally{await browser.close();server.close();}
})().catch(e=>{console.error(e);server.close();process.exitCode=1});
