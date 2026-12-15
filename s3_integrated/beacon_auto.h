#pragma once
// beacon_auto.h — [BFACE] function block: turn in place until the robot faces the IR beacon.
// Revived from Lab 4 EC3 (Auto Face). The controller itself is beacon_face.h, unchanged.
//
// What is new for the final robot:
//   - The S3 has no wheel encoders. The wheels are driven through the drive board's auto session
//     (AR / AC / AX frames, drivelink.h, the same session cube auto and goal score use).
//   - yaw for the controller = integral of the commanded wheel speeds, (L - R) / 2 in encoder counts.
//     The drive runs a wheel-speed PID on the same counts/s, so this follows the real turn closely.
//     "Encoder direction mismatch" / "Turn stalled" can therefore not fire here.
//   - Left / right signal = beacon_s3.h (GPIO4 / GPIO5), right channel scaled by "rgain".
//
// API for other blocks (all non-blocking, call from loop()):
//   const char *beaconFaceStart(bool allowed)  nullptr = started, else the reason it did not start
//   void        beaconFaceStop(const char *why)
//   bool        beaconFaceActive()             handshake or turning
//   BfResult    beaconFaceResult()             Idle / Running / Aligned / Estimated / Fault
//   void        beaconFaceUpdate(bool allowed) every loop()
// Web: /s3/beacon (page), /s3/beacon/cmd?c=start|stop|status|cfg (&ts=1|-1&rg=<gain>) -> JSON.
//
// Needs: beacon_s3.h, drivelink.h, cube_auto.h, goal_score.h, uart_web.h server, included before this.
#include <Preferences.h>
#include "beacon_face.h"

enum class BfMode : uint8_t { Idle, Handshake, Run };
enum class BfResult : uint8_t { Idle, Running, Aligned, Estimated, Fault };

static BfMode   bfMode = BfMode::Idle;
static BfResult bfResult = BfResult::Idle;
static BeaconFaceController bfCtl;
static Preferences bfPrefs;
static int      bfTurnSign = 1;            // -1 if the robot turns AWAY from the beacon
static float    bfRightGain = RIGHT_GAIN;  // right pp x this = left pp when the beacon is straight ahead
static uint32_t bfToken = 0, bfSince = 0, bfTry = 0, bfRetryAt = 0, bfLastMs = 0, bfRunStart = 0;
static uint8_t  bfTries = 0;
static uint32_t bfGen = 0;                 // [EC3REF] run number, the web page's "generation"
static float    bfYaw = 0;                 // dead-reckoned, counts, + = turned right
static int      bfCmdL = 0, bfCmdR = 0;    // last wheel command, counts/s
static const char *bfNote = "Idle";
static char     bfLast[120] = "No run yet";
static const float BF_DEG_PER_COUNT = 2.0f * (3.14159265f * 65.0f / 740.0f) / 205.0f * 57.29578f;  // wheel 65 mm, 740 cpr, track 205 mm

static bool beaconFaceActive() { return bfMode != BfMode::Idle; }
static BfResult beaconFaceResult() { return bfResult; }
static const char *bfResultName(BfResult r) {
  switch (r) { case BfResult::Idle: return "IDLE"; case BfResult::Running: return "RUNNING";
               case BfResult::Aligned: return "ALIGNED"; case BfResult::Estimated: return "ESTIMATED"; default: return "FAULT"; }
}

static void bfLoad() {
  bfPrefs.begin("beaconface", true);
  bfTurnSign = bfPrefs.getInt("ts", 1) < 0 ? -1 : 1;
  bfRightGain = constrain(bfPrefs.getFloat("rg", RIGHT_GAIN), 0.2f, 5.0f);
  bfPrefs.end();
  beaconRightGain = bfRightGain;   // [EC3REF] detector uses the same gain as Auto Face
}
static void bfSave() {
  bfPrefs.begin("beaconface", false);
  bfPrefs.putInt("ts", bfTurnSign);
  bfPrefs.putFloat("rg", bfRightGain);
  bfPrefs.end();
  beaconRightGain = bfRightGain;   // [EC3REF] detector uses the same gain as Auto Face
}

// Ends the run. Only cancels the drive session if it is still ours (another block may have taken it).
static void bfEnd(BfResult r, const char *why) {
  if (bfMode != BfMode::Idle && cubeDriveToken == bfToken) cubeDriveCancel();
  bfMode = BfMode::Idle; bfResult = r; bfNote = why; bfCmdL = bfCmdR = 0;
  snprintf(bfLast, sizeof(bfLast), "%s in %.1f s: %s (turned %+.0f deg)", bfResultName(r),
           (millis() - bfRunStart) / 1000.0f, why, bfYaw * BF_DEG_PER_COUNT);
  Serial.printf("[BeaconFace] %s\n", bfLast);
}
static void beaconFaceStop(const char *why) { if (beaconFaceActive()) bfEnd(BfResult::Idle, why); }

static const char *beaconFaceStart(bool allowed) {
  const auto d = driveLinkStatus();
  const char *err = nullptr;
  if (beaconFaceActive())               err = "Already running";
  else if (!allowed)                    err = "Motion not allowed (SP 0 / no Top Hat)";
  else if (!d.alive || !d.heard)        err = "No two-way drive link";
  else if (cubeAutoActive())            err = "Cube auto is running";
  else if (goalScoreBusy())             err = "Goal score is running";
  else if (!readBeacon().dataValid)     err = "Beacon ADC not running (USE_BEACON 0?)";
  if (err) { bfNote = err; return err; }
  bfToken = esp_random() | 1U;
  ++bfGen;   // [EC3REF]
  cubeDriveStart(bfToken);
  bfMode = BfMode::Handshake; bfResult = BfResult::Running;
  bfSince = bfTry = bfRunStart = millis(); bfRetryAt = 0; bfTries = 0;
  bfYaw = 0; bfCmdL = bfCmdR = 0;
  bfNote = "Requesting drive control";
  Serial.println("[BeaconFace] start");
  return nullptr;
}

static void beaconFaceUpdate(bool allowed) {
  if (bfMode == BfMode::Idle) return;
  const uint32_t now = millis();
  const auto d = driveLinkStatus();
  if (!allowed || !d.alive || !d.heard) { bfEnd(BfResult::Fault, "Permission or drive link lost"); return; }
  if (cubeDriveToken != bfToken) { bfEnd(BfResult::Fault, "Another block took the drive"); return; }

  if (bfMode == BfMode::Handshake) {
    if (bfRetryAt) {
      if (now >= bfRetryAt) { bfRetryAt = 0; bfToken = esp_random() | 1U; cubeDriveStart(bfToken); bfTry = now; }
      return;
    }
    cubeDriveCommand(0, 0);
    if (cubeDriveAck.token == bfToken && cubeDriveAck.status == 1 && now - cubeDriveAck.at < 200) {
      bfYaw = 0; bfLastMs = now; bfCmdL = bfCmdR = 0;
      bfCtl.reset(now, bfYaw, bfTurnSign);
      bfMode = BfMode::Run; bfNote = bfCtl.status();
      return;
    }
    if (now - bfTry > 1500 || cubeDriveAck.status >= 2) {
      cubeDriveCancel(); bfToken = 0;                                   // both tokens are 0 now
      if (++bfTries <= 3) { bfRetryAt = now + 400; return; }             // drive needs 300 ms standstill
      bfEnd(BfResult::Fault, "Drive rejected the session (stopped? manual drive off?)");
    }
    return;
  }

  // ---- Run ----
  if (cubeDriveAck.status != 1 || now - cubeDriveAck.at > 200 || (uint16_t)(cubeDriveSeq - cubeDriveAck.seq) > 5) {
    bfEnd(BfResult::Fault, "Drive ended the session (SP / ACK timeout)"); return;
  }
  // yaw from what the wheels were told to do since the last loop
  const float dt = fminf(0.1f, (now - bfLastMs) * 0.001f);
  bfLastMs = now;
  bfYaw += 0.5f * (bfCmdL - bfCmdR) * dt;

  const BeaconState b = readBeacon();
  FaceSample s;
  s.now = now;
  s.stamp = b.sequence;
  s.yaw = bfYaw;
  s.left = b.leftPp;
  s.right = b.rightPp * bfRightGain;
  s.moving = bfCmdL != 0 || bfCmdR != 0 || !cubeDriveAck.stopped;   // drive: stopped = 0 target for 300 ms
  s.fresh = b.updatedAt != 0 && now - b.updatedAt < 300 && b.dataValid;
  s.identified = identified(b.freq);
  s.frequency = b.freq;
  s.conflict = b.conflict;
  s.leftClipped = b.leftClipped;
  s.rightClipped = b.rightClipped;
  s.dcClipped = b.dcClipped;
  const FaceCommand c = bfCtl.update(s);
  if (bfNote != bfCtl.status()) {
    bfNote = bfCtl.status();
    Serial.printf("[BeaconFace] %s | L=%u R=%u err=%+.3f yaw=%+.1f deg\n", bfNote, b.leftPp, b.rightPp,
                  bfCtl.error(), bfYaw * BF_DEG_PER_COUNT);
  }
  if (bfCtl.completed()) { bfEnd(bfCtl.estimated() ? BfResult::Estimated : BfResult::Aligned, bfCtl.status()); return; }
  if (bfCtl.failed())    { bfEnd(BfResult::Fault, bfCtl.status()); return; }
  bfCmdL = c.turn * (int)c.speed;     // Lab 4 mapping: turn +1 = left wheel forward, right wheel back
  bfCmdR = -c.turn * (int)c.speed;
  cubeDriveCommand(bfCmdL, bfCmdR);
}

static void beaconFaceBegin() { bfLoad(); }

// ---------------- web ----------------
// [EC3REF 2026-12-08] The beacon web section is now the same as Lab4_2_EC3_SmoothRefine_MobileUI
// ("4.2.EC3 Beacon": one Start / Cancel Auto Face button + Frequency, Auto Face status, Clipped samples,
// Direction, Signal). The "beacon" JSON object uses the same keys as that sketch's /telemetry "beacon".

// Auto Face result for the web page (also used by sendStatus() in s3_integrated.ino).
static void beaconFaceWebFlags(const char *&mode, bool &running, bool &aligned, bool &completed,
                               bool &estimated, bool &failed, uint32_t &generation) {
  running = beaconFaceActive();
  mode = bfNote;
  aligned = !running && bfResult == BfResult::Aligned;
  completed = !running && (bfResult == BfResult::Aligned || bfResult == BfResult::Estimated);
  estimated = !running && bfResult == BfResult::Estimated;
  failed = !running && bfResult == BfResult::Fault;
  generation = bfGen;
}

static int beaconEc3Json(char *out, size_t n) {
  const BeaconState b = readBeacon();
  const char *mode; bool running, aligned, completed, estimated, failed; uint32_t gen;
  beaconFaceWebFlags(mode, running, aligned, completed, estimated, failed, gen);
  return snprintf(out, n,
    "{\"freq\":\"%s\",\"side\":%d,\"err\":%.4f,\"lpp\":%u,\"rpp\":%u,\"lclip\":%u,\"rclip\":%u,"
    "\"clipped\":%s,\"valid\":%s,\"conflict\":%s,\"mode\":\"%s\",\"aligned\":%s,\"stopBand\":%.4f,"
    "\"completed\":%s,\"estimated\":%s,\"failed\":%s,\"generation\":%lu,\"running\":%s}",
    beaconFreqName(b.freq), b.side, b.err, (unsigned)b.leftPp, (unsigned)b.rightPp,
    (unsigned)b.leftClipPermille, (unsigned)b.rightClipPermille,
    (b.leftClipped || b.rightClipped || b.dcClipped) ? "true" : "false",
    b.dataValid ? "true" : "false", b.conflict ? "true" : "false",
    mode, aligned ? "true" : "false", BeaconFaceController::STOP_ERROR,
    completed ? "true" : "false", estimated ? "true" : "false", failed ? "true" : "false",
    (unsigned long)gen, running ? "true" : "false");
}

static void sendBeaconFaceStatus() {
  char beacon[480];
  beaconEc3Json(beacon, sizeof(beacon));
  char s[1100];
  snprintf(s, sizeof(s),
    "{\"beacon\":%s,\"mode\":\"%s\",\"result\":\"%s\",\"note\":\"%s\",\"last\":\"%s\",\"yawDeg\":%.1f,"
    "\"cmdL\":%d,\"cmdR\":%d,\"ts\":%d,\"rg\":%.3f,\"allowed\":%s}",
    beacon, bfMode == BfMode::Idle ? "idle" : bfMode == BfMode::Handshake ? "handshake" : "run",
    bfResultName(bfResult), bfNote, bfLast, bfYaw * BF_DEG_PER_COUNT, bfCmdL, bfCmdR,
    bfTurnSign, bfRightGain, motionAllowed() ? "true" : "false");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

static void handleBeaconFaceCmd() {
  const String c = server.arg("c");
  if (c == "start") beaconFaceStart(motionAllowed());
  else if (c == "stop") beaconFaceStop("Stopped from the beacon page");
  else if (c == "cfg") {
    if (beaconFaceActive()) bfNote = "Stop the run before changing settings";
    else {
      if (server.hasArg("ts") && server.arg("ts").length()) bfTurnSign = server.arg("ts").toInt() < 0 ? -1 : 1;
      if (server.hasArg("rg") && server.arg("rg").length()) bfRightGain = constrain(server.arg("rg").toFloat(), 0.2f, 5.0f);
      bfSave(); bfNote = "Settings saved";
    }
  } else if (c == "cal") {     // beacon straight ahead, robot still: rgain = L pp / R pp
    const BeaconState b = readBeacon();
    if (beaconFaceActive()) bfNote = "Stop the run first";
    else if (!identified(b.freq) || b.leftClipped || b.rightClipped || b.rightPp < 50) bfNote = "Calibrate: need an identified, unclipped beacon straight ahead";
    else { bfRightGain = constrain((float)b.leftPp / b.rightPp, 0.2f, 5.0f); bfSave(); bfNote = "Right gain calibrated"; }
  }
  sendBeaconFaceStatus();
}

// /s3/beacon: the Lab4_2_EC3 beacon section (same CSS, text, table and button), plus the S3-only
// turn sign / right gain settings that used to be on this page.
static const char BEACON_FACE_PAGE[] PROGMEM = R"BFHTML(<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>4.2.EC3 Beacon</title>
<style>
  :root { color-scheme: light; color: #172337; background: #eef2f7;
          font-family: system-ui, sans-serif; }
  body { margin: 0; padding: clamp(.5rem, 2vw, 2rem) .5rem; }
  main { box-sizing: border-box; max-width: 31rem; margin: 0 auto;
         padding: clamp(.65rem, 3vw, 1.5rem); text-align: center;
         background: #fff; border: 1px solid #dce4ee; border-radius: 1rem;
         box-shadow: 0 10px 30px #142e4c13; }
  h1 { margin: 0; font-size: clamp(1.2rem, 4.5vw, 1.9rem); }
  .instructions { margin: .65rem 0 0; color: #475569; line-height: 1.5; }
  #status { min-height: 1.4rem; margin: .65rem 0 0; padding: .65rem .4rem;
            background: #f1f5f9; border-radius: .5rem; color: #334155; }
  .test { margin-top: 1.3rem; padding-top: 1rem; border-top: 1px solid #dce4ee; }
  .test h2 { margin: 0; font-size: 1.15rem; }
  .test-controls { display: flex; flex-wrap: wrap; justify-content: center;
                   gap: .5rem; margin: .85rem 0; }
  .test-controls button { padding: .65rem .8rem; border: 1px solid #c3d2ea;
                          border-radius: .5rem; background: #eaf1ff; color: #172337;
                          font: inherit; cursor: pointer; user-select: none; touch-action: none; }
  .test-controls button:active { background: #c3d2ea; }
  .readings { width: 100%; margin-top: .85rem; border-collapse: collapse;
              font-variant-numeric: tabular-nums; }
  .readings th, .readings td { padding: .45rem .15rem; border-bottom: 1px solid #dce4ee; }
  .readings tbody th { text-align: left; }
  .readings-note { margin: .6rem 0 0; font-size: .9rem; color: #475569; }
  .speed-settings { margin-top: 1rem; border: 1px solid #dce4ee; border-radius: .6rem;
                    padding: .6rem; }
  .speed-settings legend { padding: 0 .4rem; font-weight: 650; }
  .speed-fields { display: flex; flex-wrap: wrap; justify-content: center; gap: .75rem 1rem; }
  .speed-fields label { display: grid; gap: .35rem; text-align: left; }
  .speed-fields input { width: 7ch; padding: .35rem .5rem; font: inherit;
                        color: inherit; border: 1px solid #8ca2bb; border-radius: .35rem; }
  .speed-settings p { margin: .6rem 0 0; font-size: .9rem; color: #475569; }
  #beacon-auto.on { background: #166534; border-color: #166534; color: #fff; }
</style>
<main>
  <p><a href="/s3">&larr; S3</a> · <a href="/s3/goal">Goal</a> · <a href="/s3/auto">Cube auto</a></p>
  <h1>Team 19 Robot</h1>
  <p id="status" role="status">Ready</p>
  <section class="test" aria-labelledby="beacon-heading">
    <h2 id="beacon-heading">4.2.EC3 Beacon</h2>
    <p class="instructions">Press Start Auto Face once. The rover turns continuously and uses a slower final approach. It stops to check the result and applies continuous low-speed correction if needed. Both channels clipped: scan the boundaries and return to their estimated midpoint. Auto Face ends automatically. Keep space clear.</p>
    <div class="test-controls" role="group" aria-label="Beacon control">
      <button type="button" id="beacon-auto"><span class="label">Start Auto Face</span></button>
    </div>
    <table class="readings" aria-label="Live beacon readings">
      <tbody>
        <tr><th scope="row">Frequency</th><td id="beacon-freq" colspan="2">—</td></tr>
        <tr><th scope="row">Auto Face status</th><td id="beacon-mode" colspan="2">Idle</td></tr>
        <tr><th scope="row">Clipped samples L / R</th><td id="beacon-lclip">--</td><td id="beacon-rclip">--</td></tr>
        <tr><th scope="row">Direction</th><td id="beacon-side" colspan="2">—</td></tr>
        <tr><th scope="row">Signal L / R (raw ADC p-p)</th><td id="beacon-lpp">—</td><td id="beacon-rpp">—</td></tr>
      </tbody>
    </table>
  </section>
  <fieldset class="speed-settings">
    <legend>Beacon Settings (S3)</legend>
    <div class="speed-fields">
      <label>Turn sign <input id="ts" type="number" min="-1" max="1" step="2"></label>
      <label>Right gain <input id="rg" type="number" step="0.01"></label>
    </div>
    <div class="test-controls">
      <button type="button" id="cfg-save">Save</button>
      <button type="button" id="cfg-cal">Calibrate gain (beacon straight ahead)</button>
    </div>
    <p id="cfg-note">Turn sign -1 if the rover turns away from the beacon. Right gain = L p-p / R p-p with the beacon straight ahead.</p>
  </fieldset>
</main>
<script>
  const statusMessage = document.querySelector("#status");
  const beaconCells = {
    freq: document.querySelector("#beacon-freq"),
    side: document.querySelector("#beacon-side"),
    lpp: document.querySelector("#beacon-lpp"),
    rpp: document.querySelector("#beacon-rpp"),
    mode: document.querySelector("#beacon-mode"),
    lclip: document.querySelector("#beacon-lclip"),
    rclip: document.querySelector("#beacon-rclip")
  };

  function showBeacon(b) {
    beaconCells.freq.textContent = b ? b.freq : "—";
    beaconCells.lpp.textContent = b ? String(b.lpp) : "—";
    beaconCells.rpp.textContent = b ? String(b.rpp) : "—";
    beaconCells.mode.textContent = b ? b.mode : "Unavailable";
    beaconCells.lclip.textContent = b ? (b.lclip / 10).toFixed(1) + "%" : "--";
    beaconCells.rclip.textContent = b ? (b.rclip / 10).toFixed(1) + "%" : "--";
    if (!b) { beaconCells.side.textContent = "—"; return; }
    const found = b.freq === "25Hz" || b.freq === "662Hz";
    const where = b.conflict ? "Different beacons" : !b.valid ? "ADC data invalid" :
                  !found ? "Not identified" : b.clipped ? "Clipped: direction needs scan" :
                  b.aligned ? "Aligned" : b.err < -b.stopBand ? "Left" :
                  b.err > b.stopBand ? "Right" : "Balanced (awaiting settled confirmation)";
    beaconCells.side.textContent = where + " (err " + b.err.toFixed(3) + ")";
  }

  const ts = document.querySelector("#ts"), rg = document.querySelector("#rg");
  const cfgNote = document.querySelector("#cfg-note");
  let cfgFilled = false;
  function showCfg(j) {
    if (!cfgFilled) { ts.value = j.ts; rg.value = j.rg; cfgFilled = true; }
    cfgNote.textContent = j.note + " · Last run: " + j.last;
  }

  // Each request goes to the S3 over the drive's UART link and costs 1 SP, so Auto Face is polled
  // every 0.5 s only while it runs. Stop is always sent, even while another request is waiting.
  let beaconBusy = false;
  async function beaconCmd(c, q = "", force = false) {
    if (beaconBusy && !force) return null;
    beaconBusy = true;
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 3000);
    try {
      const response = await fetch("/s3/beacon/cmd?c=" + c + q, { cache: "no-store", signal: controller.signal });
      if (!response.ok) throw new Error("rejected");
      const j = await response.json();
      showBeacon(j.beacon);
      showCfg(j);
      return j;
    } catch {
      showBeacon(null);
      return null;
    } finally {
      clearTimeout(timeout);
      beaconBusy = false;
    }
  }

  const autoButton = document.querySelector("#beacon-auto");
  let autoRun = null, autoTimer = null;
  function showAuto(on) {
    autoButton.classList.toggle("on", on);
    autoButton.querySelector(".label").textContent = on ? "Cancel Auto Face" : "Start Auto Face";
  }
  function endAuto() { autoRun = null; clearInterval(autoTimer); autoTimer = null; showAuto(false); }
  function stopAuto(message) {
    endAuto();
    statusMessage.textContent = message;
    beaconCmd("stop", "", true);
  }
  // The S3 already stopped this run. Ignore replies from an earlier run.
  function finishAutoFromTelemetry(b) {
    if (!b || !autoRun || b.generation !== autoRun.generation || b.running) return;
    endAuto();
    if (b.completed) statusMessage.textContent = b.estimated ?
      "Estimated saturation midpoint reached. Auto Face has ended." : "Alignment complete. Auto Face has ended.";
    else statusMessage.textContent = "Auto Face stopped: " + b.mode;
  }
  function followRun(generation) {
    autoRun = { generation };
    showAuto(true);
    autoTimer = setInterval(async () => {
      const j = await beaconCmd("status");
      if (j) finishAutoFromTelemetry(j.beacon);
    }, 500);
  }
  autoButton.addEventListener("click", async () => {
    if (autoRun) { stopAuto("Auto face stopped."); return; }
    showAuto(true);
    statusMessage.textContent = "Aligning: continuous turn with a low-speed final approach.";
    const j = await beaconCmd("start", "", true);
    if (!j || !j.beacon.running) {
      showAuto(false);
      statusMessage.textContent = j ? "Auto Face stopped: " + j.beacon.mode : "No reply from robot";
      return;
    }
    followRun(j.beacon.generation);
  });
  window.addEventListener("blur", () => { if (autoRun) stopAuto("Control released."); });
  window.addEventListener("pagehide", () => { if (autoRun) fetch("/s3/beacon/cmd?c=stop", { keepalive: true }); });
  document.addEventListener("visibilitychange", () => { if (document.hidden && autoRun) stopAuto("Control released."); });

  document.querySelector("#cfg-save").addEventListener("click", () =>
    beaconCmd("cfg", "&ts=" + encodeURIComponent(ts.value) + "&rg=" + encodeURIComponent(rg.value), true));
  document.querySelector("#cfg-cal").addEventListener("click", async () => {
    cfgFilled = false;
    await beaconCmd("cal", "", true);
  });

  beaconCmd("status").then(j => { if (j && j.beacon.running) followRun(j.beacon.generation); });
</script>
</html>)BFHTML";

static void handleBeaconFacePage() { server.send(200, "text/html", FPSTR(BEACON_FACE_PAGE)); }
