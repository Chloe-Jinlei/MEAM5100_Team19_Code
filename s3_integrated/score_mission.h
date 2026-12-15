#pragma once
// Thin sequencer: existing camera grab, low goal planner and high wall patrol do the work.
enum class MissionStep : uint8_t { Idle, ReadBeacon, StartScore, Score, StartReturn, Return, Done, Stopped };
static MissionStep missionStep = MissionStep::Idle;
static bool missionTriple = false, missionGrab = false, missionHigh = false;
static bool missionScanChanged = false;
static int missionOldScan = 0, missionCount = 0, missionHz = 0;
static uint32_t missionSince = 0;
static GoalNav::Vec missionR, missionL;
static String missionNote = "Ready";
static bool scoreMissionActive() { return missionStep >= MissionStep::ReadBeacon && missionStep <= MissionStep::Return; }
static const char* missionStepName() {
  switch (missionStep) {
    case MissionStep::ReadBeacon: return "READ_BEACON";
    case MissionStep::StartScore: return "START_SCORE";
    case MissionStep::Score: return "GRAB_SCORE";
    case MissionStep::StartReturn: return "START_RETURN";
    case MissionStep::Return: return "RETURN_AND_FACE_CUBES";
    case MissionStep::Done: return "DONE";
    case MissionStep::Stopped: return "STOPPED";
    default: return "IDLE";
  }
}
static void missionSet(MissionStep s, const char* note) {
  missionStep = s; missionSince = millis(); missionNote = note;
  Serial.printf("[Mission] %s %d/%d: %s\n", missionStepName(), missionCount, missionTriple ? 3 : 1, note);
}
static void missionRestoreScan() {
  if (!missionScanChanged) return;
  CubeAutoConfig c = readCubeConfig(); c.scanMode = missionOldScan; writeCubeConfig(c);
  missionScanChanged = false;
}
static void scoreMissionStop(const char* why) {
  if (!scoreMissionActive()) return;
  missionSet(MissionStep::Stopped, why);
  beaconFaceStop("Mission stopped");
  highPatrolStop("Mission stopped");
  goalScoreStop("Mission stopped");
  if (cubeAutoActive()) cubeAutoStop("Mission stopped");
  missionRestoreScan();
}
static bool missionReadFrequency() {
  const BeaconState b = readBeacon();
  if (!b.dataValid || b.conflict || !b.updatedAt || millis() - b.updatedAt > 300) return false;
  if (b.freq != BEACON_25HZ && b.freq != BEACON_662HZ) return false;
  missionHigh = b.freq == BEACON_662HZ;
  missionHz = missionHigh ? 662 : 25;
  beaconFaceStop("Frequency selected");
  missionSet(MissionStep::StartScore, missionHigh ? "662 Hz: high goal" : "25 Hz: low goal A");
  return true;
}
static bool scoreMissionStart(bool triple, bool grab) {
  if (scoreMissionActive() || goalScoreBusy() || highPatrolBusy() || cubeAutoActive() || beaconFaceActive()) {
    missionNote = "Another task is running; stop it first"; return false;
  }
  if (!motionAllowed()) { missionNote = "Motion not allowed"; return false; }
  const ViveState v = readVive();
  if (triple && (!v.lok || !v.rok || !v.updatedAt || millis() - v.updatedAt > 500)) {
    missionNote = "Need both Vive sensors to save start pose"; return false;
  }
  missionTriple = triple; missionGrab = grab; missionHigh = false; missionCount = 0; missionHz = 0;
  if (triple) {
    missionR = GoalNav::mk(v.rx, v.ry); missionL = GoalNav::mk(v.lx, v.ly);
    CubeAutoConfig c = readCubeConfig(); missionOldScan = c.scanMode;
    c.scanMode = 1; writeCubeConfig(c); missionScanChanged = true;
    missionSet(MissionStep::StartScore, "Start saved; camera grab then low goal A");
  } else {
    missionSet(MissionStep::ReadBeacon, "Reading beacon");
    if (!missionReadFrequency()) {
      if (const char* why = beaconFaceStart(true)) { scoreMissionStop(why); return false; }
    }
  }
  return true;
}
static void scoreMissionUpdate(bool allowed) {
  if (!scoreMissionActive()) return;
  if (!allowed) { scoreMissionStop("Motion permission lost"); return; }
  switch (missionStep) {
    case MissionStep::ReadBeacon:
      if (missionReadFrequency()) break;
      if (!beaconFaceActive()) scoreMissionStop("Beacon search ended without 25 / 662 Hz");
      break;
    case MissionStep::StartScore:
    case MissionStep::StartReturn: {
      // Existing drive protocol needs 300 ms stopped before a new session.
      if (millis() - missionSince < 500) break;
      const bool returning = missionStep == MissionStep::StartReturn;
      const bool ok = returning ? goalReturnStart(missionR, missionL, allowed) :
        missionHigh ? highPatrolStart(missionGrab, allowed) :
        missionGrab ? goalScoreChain(0, allowed) : goalScoreStart(0, allowed);
      if (!ok) { scoreMissionStop(missionHigh && !returning ? hpNote : gsNote); break; }
      missionSet(returning ? MissionStep::Return : MissionStep::Score,
                 returning ? "Return to start and face original cube area" : missionHigh ? "High goal running" : "Grab/score low goal A");
      break;
    }
    case MissionStep::Score:
      if (missionHigh ? highPatrolBusy() : goalScoreBusy()) break;
      if (missionHigh ? (hpMode != HpMode::Done || strncmp(hpResult, "DONE", 4) != 0) : (gsCtl.state() != GoalNav::State::Done || strncmp(gsResult, "DONE", 4) != 0)) {
        scoreMissionStop(missionHigh ? hpResult : gsResult); break;
      }
      ++missionCount;
      if (missionTriple && missionCount < 3) missionSet(MissionStep::StartReturn, "Score finished; return for next cube");
      else { missionSet(MissionStep::Done, "Scoring sequence completed"); missionRestoreScan(); }
      break;
    case MissionStep::Return:
      if (goalScoreBusy()) break;
      if (gsCtl.state() != GoalNav::State::Done || strncmp(gsResult, "DONE", 4) != 0) { scoreMissionStop(gsResult); break; }
      missionSet(MissionStep::StartScore, "Facing cube area; grab next cube then choose goal A");
      break;
    default: break;
  }
}
#ifndef MISSION_HOST_TEST
static void handleMissionStatus() {
  String j = "{\"step\":"; hpJsonStr(j, missionStepName());
  j += ",\"note\":"; hpJsonStr(j, missionNote.c_str());
  j += ",\"detail\":"; hpJsonStr(j, missionStep == MissionStep::Score ? (missionHigh ? hpNote : gsNote) : missionStep == MissionStep::Return ? gsNote : "");
  j += ",\"count\":"; j += missionCount;
  j += ",\"total\":"; j += missionTriple ? 3 : 1;
  j += ",\"hz\":"; j += missionHz;
  j += ",\"active\":"; j += scoreMissionActive() ? "true" : "false";
  j += ",\"startX\":"; j += (missionR.x + missionL.x) / 2;
  j += ",\"startY\":"; j += (missionR.y + missionL.y) / 2;
  j += '}'; server.send(200, "application/json", j);
}
static void handleMissionCommand() {
  const String c = server.arg("c");
  if (c == "beacon_score") scoreMissionStart(false, false);
  else if (c == "beacon_grab") scoreMissionStart(false, true);
  else if (c == "triple") scoreMissionStart(true, true);
  else if (c == "stop") scoreMissionStop("Stopped by operator");
  else { server.send(400, "text/plain", "Unknown mission command"); return; }
  handleMissionStatus();
}
static const char MISSION_PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Automatic scoring</title>
<style>body{font:18px system-ui;background:#eef3f1;color:#163b32;max-width:850px;margin:24px auto;padding:18px}section{background:white;padding:24px;border-radius:18px;margin:18px 0}button,a{font:inherit}button{padding:16px;margin:6px;border:0;border-radius:10px;background:#16705b;color:white;cursor:pointer}.stop{background:#ad302c}pre{white-space:pre-wrap}small{color:#52665f}</style>
<a href="/">← Home</a><h1>Automatic scoring</h1><section><h2>Beacon automatic goal selection</h2><p>25 Hz → A Low goal · 662 Hz → High goal wall patrol</p><button data-c="beacon_score">Score · Already holding cube</button><button data-c="beacon_grab">Grab + Score</button><p><small>Read the frequency and retain that goal for this task. Score uses the existing release flow with a held cube and raised gripper.</small></p></section>
<section><h2>3 Cubes · Repeated low-goal scoring</h2><p>Face the cube area before starting. Record the current Vive position and heading, grab using the camera, score at low goal A, then return and face the cube area. Stop after the third cube.</p><button data-c="triple">Start grab and score × 3</button></section>
<section><h2 id="progress">0 / 1</h2><pre id="status">Waiting for status</pre><button id="refresh">Refresh</button><label><input type="checkbox" id="live">Live refresh (one request every 2 seconds)</label></section>
<button class="stop" id="stop">STOP automatic tasks</button><p><small>The count increases when the scoring state machine completes. There is no goal sensor to confirm a score. </small></p>
<script>let busy=false;function show(j){document.getElementById('progress').textContent=j.count+' / '+j.total;document.getElementById('status').textContent=j.step+'\n'+j.note+'\n'+j.detail+'\nBeacon: '+j.hz+' Hz\nStart pose: '+j.startX+', '+j.startY}async function req(url){if(busy)return;busy=true;try{let r=await fetch(url,{cache:'no-store'});if(!r.ok)throw Error(r.status);show(await r.json())}catch(e){document.getElementById('status').textContent='Request failed, refresh to check: '+e}finally{busy=false}}document.querySelectorAll('[data-c]').forEach(b=>b.onclick=()=>req('/s3/mission/cmd?c='+b.dataset.c));document.getElementById('refresh').onclick=()=>req('/s3/mission/status');document.getElementById('stop').onclick=async()=>{await fetch('/s3/ui/stop');req('/s3/mission/status')};setInterval(()=>{if(document.getElementById('live').checked&&!document.hidden)req('/s3/mission/status')},2000);req('/s3/mission/status');</script></html>)HTML";
static void handleMissionPage() { server.send(200, "text/html; charset=utf-8", FPSTR(MISSION_PAGE)); }
#endif
