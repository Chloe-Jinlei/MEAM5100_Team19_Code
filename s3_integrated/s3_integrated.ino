// MEAM 5100 Final Project — ESP32-S3 (MERGED: VIVELINK + Cube AutoGrab + PCA9685 Gripper):
// Top Hat + WiFi attack arm + IR beacon + 2 Vive sensors (+ VV UART link to drive)
// + AI camera (+ Cube AutoGrab /auto page & AR/AC/AX/AK UART link) + PCA9685 Gripper (Jaw + Lift)
//
// Inherited from tophat_arm_beacon_s3 (same Top Hat, Beacon, Vive, Drive UART link, Attack Arm,
// Grove Vision AI V2 camera, and WiFi AP), plus:
//   - Shared Wire1 mutex manager (i2c1_bus.h): PCA9685 (0x40) and AI Camera (0x62) share
//     I2C1 (SDA GPIO17 / SCL GPIO18) safely with 512-byte I2C buffer and FreeRTOS mutex.
//   - PCA9685 Gripper module (gripper_pca_s3.h): Jaw MG995 on ch0, Lift MG995 on ch1,
//     optional clock calibration jumper ch15 -> GPIO15.
//   - Full Serial CLI calibration/test commands (ld/lu/jo/jc, j<us>/l<us>, j±d/l±d, so/sc/sd/su,
//     h/g/r/c/u/o/x, w WIDE mode, f fast mode, m clock check, p/s/s0 I2C diag, k/kr/?)
//   - Web UI Gripper controls & live status on http://192.168.4.1 (1 button press = 1 SP)
//   - Top Hat R4/R33 safety: when SP == 0 or Top Hat is silent, wheels stop (en=0),
//     attack arm freezes, and gripper freezes where it is (cancels active sequences).
//
// Wiring summary (S3 pins in use):
//   GPIO4, GPIO5   : IR Beacon dual receiver (ADC DMA, beacon_s3.h)
//   GPIO6, GPIO7   : Top Hat I2C0 (Wire, 0x28, 40 kHz)
//   GPIO9          : DEAD on this S3 (do not use)
//   GPIO11, GPIO12 : Vive left / right sensors (vive_s3.h)
//   GPIO15         : optional PCA9685 ch15 PWM clock check jumper
//   GPIO16         : free (attack arm moved to PCA9685 ch11 on 2026-12-08)
//   GPIO17, GPIO18 : Shared I2C1 (Wire1, 100 kHz) -> Grove Vision AI V2 (0x62) + PCA9685 (0x40)
//                    PCA9685 VCC -> S3 3V3 (NEVER 5V), green terminal V+/GND -> 4xAA servo battery, common GND
//                    PCA9685 ch0 -> Jaw MG995, ch1 -> Lift MG995, ch11 -> attack arm 9 g servo
//   GPIO39, GPIO42 : Drive ESP32-WROOM UART link (RX=39 <- drive TX2/17, TX=42 -> drive RX2/16)
//
// Build: fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc  |  Serial Monitor: 115200, Newline
// WiFi:  [S3WEB] the S3 has NO Wi-Fi. Join the drive AP "MEAM5100-Rover" (MEAM5100Lab4) and open
//        http://192.168.1.117/s3  (the drive forwards /s3/... to this board over the UART link)

#include <WiFi.h>
#include "uart_web.h"   // [S3WEB] web pages are served by the DRIVE board's Wi-Fi, forwarded over UART
#include "tophat.h"
#include "beacon_s3.h"
#include "vive_s3.h"
#include "drivelink.h"
#include "i2c1_bus.h"
#include "camera_s3.h"
#include "gripper_pca_s3.h"
#include "cube_auto.h"
#include "goal_score.h"     // [GOAL] low goal with the right Vive only (goal_nav_core.h)

#define TOPHAT_SDA  6
#define TOPHAT_SCL  7

// ===== TEST SWITCH =====
// 1 = bench test WITHOUT the Top Hat: Top Hat is ignored, arm and gripper always obey commands.
// 0 = normal: SP 0 or no Top Hat reply locks everything (required for checkoff item 4).
// SET BACK TO 0 BEFORE CHECKOFF.
#define TEST_WITHOUT_TOPHAT 0

// [TEST 12-08] Test phase only (agreed with the TA): while a goal task runs (/s3/goal Score / Grab + Score),
// the drive's packets are NOT reported to the Top Hat, so SP stays and the ring stays shielded.
// SET BACK TO 0 BEFORE CHECKOFF AND MATCHES (R31 / R32: every packet must be reported).
#define TEST_LOCK_SP_IN_GOAL 1

// ===== SERIAL LOG QUIET SWITCH =====
// 1 = silence periodic Beacon / Vive / Drive / Camera serial prints so Gripper CLI is clean.
// Type 'q' in Serial Monitor at any time to toggle all other logs on/off.
#define DEBUG_QUIET_OTHER_LOGS 1
volatile bool serialQuietLogs = (DEBUG_QUIET_OTHER_LOGS != 0);

// ===== MODULE SWITCHES =====
#define USE_BEACON     1
#define USE_VIVE       1
#define USE_DRIVE_LINK 1
#define USE_CAMERA     1
#define USE_GRIPPER    1

// [TEST 12-08] drivelink.h asks this before reporting the drive's packets to the Top Hat.
static bool highPatrolBusy();   // [HPATROL] high_patrol.h
bool tophatTestLockSp() { return TEST_LOCK_SP_IN_GOAL && (goalScoreBusy() || highPatrolBusy()); }

bool motionAllowed() {
#if TEST_WITHOUT_TOPHAT
  return true;
#else
  return tophatMotorsAllowed();
#endif
}

// ---------- attack arm (2026-12-08: 9 g micro servo on PCA9685 ch11; pulses in us from the C3 bench test) ----------
#define ARM_PCA_CH 11                      // 12th output of the PCA9685, counting from 0
// 2026-12-08 team values: 1500 = stow (middle of the servo), 650 = attack limit. The old 500/520 attack sat on the
// servo end stop and the servo got hot. Every move (buttons, swipe) is kept inside 650..1500.
// (Servo end stops measured on the C3: 520 / 2440 us -- do not go past them.)
const int ARM_STOW_US   = 1500;            // arm points to the rear
const int ARM_ATTACK_US = 650;             // arm swung out to the side = attack limit
const int ARM_MIN_US    = ARM_ATTACK_US;   // limits for every move
const int ARM_MAX_US    = ARM_STOW_US;
const int ARM_JOG_US    = 50;              // web +/- buttons
const float ARM_MANUAL_US_PER_S = 2000.0f; // Out / In / +- buttons: about 180 deg/s
// swipe = the C3 'g': out and back are written at once (servo full speed), then timed waits
const unsigned long ARM_OUT_MS = 180, ARM_HOLD_MS = 120, ARM_BACK_MS = 180;



UartWebServer server;   // [S3WEB] requests arrive as @Q frames from the drive

// ---------- arm ----------
enum ArmState { ARM_IDLE, ARM_GOING_OUT, ARM_HOLDING, ARM_COMING_BACK };
ArmState armState = ARM_IDLE;
float armNow = ARM_STOW_US;                // pulse now / target in us (float: the web JSON prints %.1f)
float armTarget = ARM_STOW_US;
bool armJump = false;                      // true during a swipe: write the target at once
int armWritten = -1;                       // last pulse sent to the PCA (-1 = none yet)
int swipesLeft = 0;
unsigned long armStateMs = 0;
unsigned long lastArmMs = 0;

float clampArm(float us) { return us < ARM_MIN_US ? ARM_MIN_US : (us > ARM_MAX_US ? ARM_MAX_US : us); }

// Send the pulse to PCA ch11 (only when it changed). False = PCA missing / bus busy -> retried next tick.
bool armWrite(int us) {
#if USE_GRIPPER
  if (!GripperImpl::pcaOK) return false;
  if (us == armWritten) return true;
  if (!GripperImpl::pcaSetCount(ARM_PCA_CH, GripperImpl::usToCount(us))) return false;
  armWritten = us;
  return true;
#else
  (void)us;
  return false;
#endif
}

const char *armStateName() {
  switch (armState) {
    case ARM_GOING_OUT:   return "out";
    case ARM_HOLDING:     return "hold";
    case ARM_COMING_BACK: return "back";
    default:              return "idle";
  }
}

void armSetState(int s) { armState = (ArmState)s; armStateMs = millis(); }   // int: Arduino auto-prototypes come before the enum

void armMoveTo(float us) {
  swipesLeft = 0;
  armJump = false;
  armSetState(ARM_IDLE);
  armTarget = clampArm(us);
}

void armStartSwipe(int n) {
  swipesLeft = n;
  armJump = true;
  armTarget = clampArm(ARM_ATTACK_US);
  armSetState(ARM_GOING_OUT);
}

void armFreeze() {
  swipesLeft = 0;
  armJump = false;
  armState = ARM_IDLE;
  armTarget = armNow;
}

void armUpdate() {
  if (millis() - lastArmMs < 20) return;   // 50 Hz, same as the servo frame
  lastArmMs = millis();

  if (!motionAllowed()) {
    armFreeze();
    return;
  }

  float step = ARM_MANUAL_US_PER_S * 0.02f;
  float err = armTarget - armNow;
  if (armJump || fabsf(err) <= step) armNow = armTarget;
  else armNow += (err > 0 ? step : -step);
  armWrite((int)(armNow + 0.5f));

  unsigned long dt = millis() - armStateMs;
  switch (armState) {
    case ARM_GOING_OUT:
      if (dt >= ARM_OUT_MS) armSetState(ARM_HOLDING);
      break;
    case ARM_HOLDING:
      if (dt >= ARM_HOLD_MS) {
        armTarget = clampArm(ARM_STOW_US);
        armSetState(ARM_COMING_BACK);
      }
      break;
    case ARM_COMING_BACK:
      if (dt >= ARM_BACK_MS) {
        if (--swipesLeft > 0) { armTarget = clampArm(ARM_ATTACK_US); armSetState(ARM_GOING_OUT); }
        else { swipesLeft = 0; armJump = false; armSetState(ARM_IDLE); }
      }
      break;
    default:
      break;
  }

  static ArmState lastState = ARM_IDLE;
  if (armState != lastState) {
    Serial.printf("[Arm] %s  pulse %.0f -> %.0f us  swipes left %d\n", armStateName(), armNow, armTarget, swipesLeft);
    lastState = armState;
  }
}

// ---------- web page ----------
const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Team 19 Robot</title>
<style>
  :root { color-scheme: light; color: #172337; background: #eef2f7;
          font-family: system-ui, sans-serif; }
  body { margin: 0; padding: clamp(1rem, 5vw, 3rem) 1rem; }
  main { box-sizing: border-box; max-width: 31rem; margin: 0 auto;
         padding: clamp(1rem, 5vw, 2rem); text-align: center;
         background: #fff; border: 1px solid #dce4ee; border-radius: 1rem;
         box-shadow: 0 10px 30px #142e4c13; }
  h1 { margin: 0; font-size: clamp(1.4rem, 5vw, 1.9rem); }
  .instructions { margin: .65rem 0 0; color: #475569; line-height: 1.5; }
  .banner { margin: .65rem 0 0; padding: .5rem; border-radius: .5rem;
            background: #fef3c7; color: #92400e; font-weight: 650; }
  #status { min-height: 1.4rem; margin: .8rem 0 0; padding: .65rem .4rem;
            background: #f1f5f9; border-radius: .5rem; color: #334155; }
  #status.benched { background: #fee2e2; color: #991b1b; font-weight: 650; }
  .test { margin-top: 1.3rem; padding-top: 1rem; border-top: 1px solid #dce4ee; }
  .test h2 { margin: 0; font-size: 1.15rem; }
  .test-controls { display: flex; flex-wrap: wrap; justify-content: center;
                   gap: .5rem; margin: .85rem 0; }
  .test-controls button { padding: .65rem .8rem; border: 1px solid #c3d2ea;
                          border-radius: .5rem; background: #eaf1ff; color: #172337;
                          font: inherit; cursor: pointer; user-select: none; touch-action: manipulation; }
  .test-controls button:active { background: #c3d2ea; }
  .test-controls button.danger { background: #fee2e2; border-color: #f87171; color: #991b1b; font-weight: 650; }
  .readings { width: 100%; margin-top: .85rem; border-collapse: collapse;
              font-variant-numeric: tabular-nums; }
  .readings th, .readings td { padding: .45rem .15rem; border-bottom: 1px solid #dce4ee; }
  .readings tbody th { text-align: left; }
  .readings-note { margin: .6rem 0 0; font-size: .9rem; color: #475569; }
  #beacon-live.on { background: #166534; border-color: #166534; color: #fff; }
  #beacon-auto.on { background: #166534; border-color: #166534; color: #fff; }
  .ok { color: #166534; font-weight: 650; }
  .no { color: #b91c1c; font-weight: 650; }
</style>
<main>
<p><a href="/">&larr; Rover control (drive)</a></p>
<p><a href="/s3/auto">Cube: automatic approach and grab</a></p>
<p><a href="/s3/goal" style="display:inline-block;padding:.7rem 1.2rem;border-radius:.6rem;background:#1b7f4b;color:#fff;font-weight:700;text-decoration:none">Low goal: auto score (Vive)</a></p>
<p><a href="/s3/hpatrol" style="display:inline-block;padding:.7rem 1.2rem;border-radius:.6rem;background:#6b3fa0;color:#fff;font-weight:700;text-decoration:none">High goal: wall patrol + Vive release</a></p>
<p><a href="/s3/beacon">Beacon: auto face (Lab 4 EC3)</a></p>
<p><a href="/s3/cam">Camera test recorder (/s3/cam)</a></p>
  <h1>Team 19 Robot</h1>
  %BANNER%
  <p class="instructions">Each button press is one WiFi packet and costs 1 SP.</p>
  <p id="status" role="status">SP: — (press any button). Drive from the drive board page.</p>

  <section class="test" aria-labelledby="grip-heading">
    <h2 id="grip-heading">Gripper (PCA9685)</h2>
    <p class="instructions">Home = lowest lift position (1900) and open jaw (2300); Grab Only = close at the lowered position (1400); Grab + Lift = close, then raise to the highest position (950).</p>
    <div class="test-controls" role="group" aria-label="Gripper flow">
      <button type="button" data-grip="home">Home</button>
      <button type="button" data-grip="grab_only">Grab Only</button>
      <button type="button" data-grip="grab_lift">Grab + Lift</button>
      <button type="button" data-grip="stop" class="danger">STOP / Relax</button>
    </div>
    <div class="test-controls" role="group" aria-label="Gripper jog">
      <button type="button" data-grip="jminus">Jaw −20</button>
      <button type="button" data-grip="jplus">Jaw +20</button>
      <button type="button" data-grip="lminus">Lift −20</button>
      <button type="button" data-grip="lplus">Lift +20</button>
      <button type="button" data-grip="ld">Lift Down</button>
      <button type="button" data-grip="lu">Lift Up</button>
    </div>
    <table class="readings" aria-label="Gripper readings">
      <tbody>
        <tr><th scope="row">State / PCA9685</th><td id="grip-state">—</td><td id="grip-pca">—</td></tr>
        <tr><th scope="row">Jaw now / target (us)</th><td id="grip-jnow">—</td><td id="grip-jtgt">—</td></tr>
        <tr><th scope="row">Lift now / target (us)</th><td id="grip-lnow">—</td><td id="grip-ltgt">—</td></tr>
        <tr><th scope="row">Cal Jaw O/C · Lift D/U</th><td id="grip-calj">—</td><td id="grip-call">—</td></tr>
      </tbody>
    </table>
    <p id="grip-note" class="readings-note">No reading yet</p>
  </section>

  <section class="test" aria-labelledby="arm-heading">
    <h2 id="arm-heading">Attack Arm</h2>
    <p class="instructions">One press runs the whole swipe on the robot.</p>
    <div class="test-controls" role="group" aria-label="Arm controls">
      <button type="button" data-arm="swipe1">Swipe ×1</button>
      <button type="button" data-arm="swipe3">Swipe ×3</button>
      <button type="button" data-arm="out">Out</button>
      <button type="button" data-arm="in">In (stow)</button>
      <button type="button" data-arm="minus">−50 µs</button>
      <button type="button" data-arm="plus">+50 µs</button>
    </div>
    <table class="readings" aria-label="Arm readings">
      <tbody>
        <tr><th scope="row">Pulse now / target (µs)</th><td id="arm-now">—</td><td id="arm-target">—</td></tr>
        <tr><th scope="row">State</th><td id="arm-state" colspan="2">—</td></tr>
      </tbody>
    </table>
  </section>

  <!-- [EC3REF 2026-12-08] beacon section = Lab4_2_EC3_SmoothRefine_MobileUI "4.2.EC3 Beacon" section -->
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

  <section class="test" aria-labelledby="vive-heading">
    <h2 id="vive-heading">Vive Position</h2>
    <p class="instructions">Raw Vive readings in microseconds (sync flash to sweep). Updated with every reply; use Refresh or Live above.</p>
    <!-- [EC3REF] Refresh / Live moved here unchanged from the old IR Beacon section (they refresh the whole page) -->
    <p class="instructions">Refresh reads once. Live reads every 0.5 s and costs 2 SP per second; turn it off before driving.</p>
    <div class="test-controls" role="group" aria-label="Readings">
      <button type="button" id="beacon-refresh">Refresh</button>
      <button type="button" id="beacon-live">Live: Off</button>
    </div>
    <p id="beacon-note" class="readings-note">No reading yet</p>
    <table class="readings" aria-label="Vive readings">
      <thead><tr><th scope="col">Reading</th><th scope="col">x</th><th scope="col">y</th></tr></thead>
      <tbody>
        <tr><th scope="row"><span id="vive-lname">Sensor</span> <span id="vive-lok"></span></th><td id="vive-lx">—</td><td id="vive-ly">—</td></tr>
        <tr id="vive-rrow"><th scope="row">Right sensor <span id="vive-rok"></span></th><td id="vive-rx">—</td><td id="vive-ry">—</td></tr>
        <tr><th scope="row">Centre</th><td id="vive-cx">—</td><td id="vive-cy">—</td></tr>
        <tr id="vive-hrow"><th scope="row">Heading / separation</th><td id="vive-hdg">—</td><td id="vive-sep">—</td></tr>
      </tbody>
    </table>
    <p id="vive-note" class="readings-note">No reading yet</p>
  </section>
</main>
<script>
  const statusMessage = document.querySelector("#status");
  const cells = { note: document.querySelector("#beacon-note") };   // [EC3REF] Refresh / Live note
  const armCells = { now: document.querySelector("#arm-now"), target: document.querySelector("#arm-target"),
                     state: document.querySelector("#arm-state") };
  const gripCells = {};
  for (const id of ["state", "pca", "jnow", "jtgt", "lnow", "ltgt", "calj", "call", "note"])
    gripCells[id] = document.querySelector("#grip-" + id);

  function fmtCal(v) { return v < 0 ? "--" : String(v); }

  function showGripper(g) {
    if (!g) { gripCells.state.textContent = "—"; gripCells.note.textContent = "No reply"; return; }
    gripCells.state.textContent = g.off ? "OFF" : g.state;
    gripCells.pca.textContent = g.off ? "disabled" : (g.pca ? "0x40 ok" : "NOT FOUND");
    gripCells.pca.className = g.off ? "" : (g.pca ? "ok" : "no");
    gripCells.jnow.textContent = g.jon ? String(g.jnow) : "limp";
    gripCells.jtgt.textContent = g.jon ? String(g.jtgt) : "—";
    gripCells.lnow.textContent = g.lon ? String(g.lnow) : "limp";
    gripCells.ltgt.textContent = g.lon ? String(g.ltgt) : "—";
    gripCells.calj.textContent = fmtCal(g.jo) + " / " + fmtCal(g.jc);
    gripCells.call.textContent = fmtCal(g.ld) + " / " + fmtCal(g.lu);
    gripCells.note.textContent = g.note || "";
  }

  // [EC3REF 2026-12-08] beacon section logic = Lab4_2_EC3_SmoothRefine_MobileUI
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

  // Auto Face runs on the S3 (/s3/beacon/cmd). Each request goes over the drive's UART link and
  // costs 1 SP, so the run is polled every 0.5 s only while it runs. Stop is always sent.
  let beaconBusy = false;
  async function beaconCmd(c, force = false) {
    if (beaconBusy && !force) return null;
    beaconBusy = true;
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 3000);
    try {
      const response = await fetch("/s3/beacon/cmd?c=" + c, { cache: "no-store", signal: controller.signal });
      if (!response.ok) throw new Error("rejected");
      const j = await response.json();
      showBeacon(j.beacon);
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
    beaconCmd("stop", true);
  }
  // The S3 already stopped this run. Ignore replies from an earlier run.
  function finishAutoFromTelemetry(b) {
    if (!b || !autoRun || b.generation !== autoRun.generation || b.running) return;
    endAuto();
    if (b.completed) statusMessage.textContent = b.estimated ?
      "Estimated saturation midpoint reached. Auto Face has ended." : "Alignment complete. Auto Face has ended.";
    else statusMessage.textContent = "Auto Face stopped: " + b.mode;
  }
  autoButton.addEventListener("click", async () => {
    if (autoRun) { stopAuto("Auto face stopped."); return; }
    showAuto(true);
    statusMessage.textContent = "Aligning: continuous turn with a low-speed final approach.";
    const j = await beaconCmd("start", true);
    if (!j || !j.beacon.running) {
      showAuto(false);
      statusMessage.textContent = j ? "Auto Face stopped: " + j.beacon.mode : "No reply from robot";
      return;
    }
    autoRun = { generation: j.beacon.generation };
    autoTimer = setInterval(async () => {
      const k = await beaconCmd("status");
      if (k) finishAutoFromTelemetry(k.beacon);
    }, 500);
  });
  window.addEventListener("blur", () => { if (autoRun) stopAuto("Control released."); });
  window.addEventListener("pagehide", () => { if (autoRun) fetch("/s3/beacon/cmd?c=stop", { keepalive: true }); });
  document.addEventListener("visibilitychange", () => { if (document.hidden && autoRun) stopAuto("Control released."); });

  const viveCells = {};
  for (const id of ["lok", "rok", "lx", "ly", "rx", "ry", "cx", "cy", "hdg", "sep", "note"])
    viveCells[id] = document.querySelector("#vive-" + id);

  function showVive(v) {
    const dual = v && v.dual;
    document.querySelector("#vive-rrow").hidden = !dual;
    document.querySelector("#vive-hrow").hidden = !dual;
    document.querySelector("#vive-lname").textContent = dual ? "Left sensor" : "Right sensor (GPIO12, 50Hz)";
    const okMark = (cell, ok) => { cell.textContent = v ? (ok ? "ok" : "--") : ""; cell.className = ok ? "ok" : "no"; };
    okMark(viveCells.lok, v && v.lok);
    okMark(viveCells.rok, v && v.rok);
    viveCells.lx.textContent = v ? String(v.lx) : "—";
    viveCells.ly.textContent = v ? String(v.ly) : "—";
    viveCells.rx.textContent = v ? String(v.rx) : "—";
    viveCells.ry.textContent = v ? String(v.ry) : "—";
    const both = v && v.both;
    viveCells.cx.textContent = both ? v.cx.toFixed(1) : "—";
    viveCells.cy.textContent = both ? v.cy.toFixed(1) : "—";
    viveCells.hdg.textContent = both ? v.hdg.toFixed(1) + "°" : "—";
    viveCells.sep.textContent = both ? v.sep.toFixed(1) : "—";
    viveCells.note.textContent = !v ? "No reply from robot" : v.off ? "Vive off (USE_VIVE 0)" :
      v.stale ? "Vive task stopped" : both ? (dual ? "Both sensors receiving" : "Receiving") :
      (v.lok || v.rok) ? "Only one sensor receiving" : "No Vive signal (check base station / wiring)";
  }

  function showStatus(j) {
    statusMessage.textContent = "SP: " + j.sp + (j.allowed ? "" : " · BENCHED: motion locked, command ignored") +
      " · Drive link: " + (j.drv.off ? "off" : !j.drv.ok ? "LOST - wheels locked" :
        "ok, " + j.drv.state + (j.drv.heard ? ", hears S3" : ", NOT hearing S3") +
        (j.drv.rtt >= 0 ? ", " + j.drv.rtt + " ms" : "") + ", " + j.drv.total + " pkts" +
        (j.drv.bad ? ", " + j.drv.bad + " bad" : ""));
    statusMessage.classList.toggle("benched", !j.allowed);
    armCells.now.textContent = j.arm.now.toFixed(0);
    armCells.target.textContent = j.arm.target.toFixed(0);
    armCells.state.textContent = j.arm.state;
    showGripper(j.grip);
    showBeacon(j.beacon);
    finishAutoFromTelemetry(j.beacon);   // [EC3REF]
    showVive(j.vive);
    cells.note.textContent = "Updated " + new Date().toLocaleTimeString() + (live ? " · Live (2 SP/s)" : "");
  }

  let busy = false;
  async function send(url) {
    if (busy) return;
    busy = true;
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 3000);   // [S3WEB] reply comes over UART
    try {
      const response = await fetch(url, { cache: "no-store", signal: controller.signal });
      if (!response.ok) throw new Error("rejected");
      showStatus(await response.json());
    } catch {
      statusMessage.textContent = "No reply from robot";
      statusMessage.classList.remove("benched");
      showGripper(null);
      showBeacon(null);
      showVive(null);
    } finally {
      clearTimeout(timeout);
      busy = false;
    }
  }

  for (const button of document.querySelectorAll("[data-grip]"))
    button.addEventListener("click", () => send("/s3/gripper?c=" + button.dataset.grip));
  for (const button of document.querySelectorAll("[data-arm]"))
    button.addEventListener("click", () => send("/s3/arm?c=" + button.dataset.arm));
  document.querySelector("#beacon-refresh").addEventListener("click", () => send("/s3/telemetry"));

  const liveButton = document.querySelector("#beacon-live");
  let live = null;
  function setLive(on) {
    if (live) { clearInterval(live); live = null; }
    if (on) { live = setInterval(() => send("/s3/telemetry"), 500); send("/s3/telemetry"); }
    liveButton.classList.toggle("on", on);
    liveButton.textContent = on ? "Live: On" : "Live: Off";
  }
  liveButton.addEventListener("click", () => setLive(!live));
  document.addEventListener("visibilitychange", () => { if (document.hidden) setLive(false); });
</script>
</html>)HTML";

const char *beaconGoalName(BeaconFreq f) {
  if (f == BEACON_662HZ) return "Ramp-top goal";
  if (f == BEACON_25HZ)  return "Elevated goal";
  return "";
}

// [EC3REF] Auto Face result for the beacon section (defined in beacon_auto.h, included below).
static void beaconFaceWebFlags(const char *&mode, bool &running, bool &aligned, bool &completed,
                               bool &estimated, bool &failed, uint32_t &generation);

void sendStatus(bool allowed) {
  const BeaconState b = readBeacon();
  const char *bfMode; bool bfRunning, bfAligned, bfCompleted, bfEstimated, bfFailed; uint32_t bfGeneration;   // [EC3REF]
  beaconFaceWebFlags(bfMode, bfRunning, bfAligned, bfCompleted, bfEstimated, bfFailed, bfGeneration);
  const bool stale = b.updatedAt == 0 || millis() - b.updatedAt >= 300;
  const ViveState v = readVive();
  const bool viveStale = v.updatedAt == 0 || millis() - v.updatedAt >= 1000;
  const DriveLinkStatus d = driveLinkStatus();
  const GripperStatus g = gripperGetStatus();
  char json[1900];   // [EC3REF] was 1600: beacon object has the Lab4_2_EC3 Auto Face fields
  snprintf(json, sizeof(json),
           "{\"sp\":%u,\"allowed\":%s,\"drv\":{\"off\":%s,\"ok\":%s,\"heard\":%s,\"state\":\"%s\",\"rtt\":%ld,\"total\":%lu,\"bad\":%lu},"
           "\"arm\":{\"now\":%.1f,\"target\":%.1f,\"state\":\"%s\"},"
           "\"grip\":{\"off\":%s,\"pca\":%s,\"state\":\"%s\",\"jon\":%s,\"jnow\":%d,\"jtgt\":%d,"
           "\"lon\":%s,\"lnow\":%d,\"ltgt\":%d,\"jo\":%d,\"jc\":%d,\"ld\":%d,\"lu\":%d,\"note\":\"%s\"},"
           "\"beacon\":{\"freq\":\"%s\",\"goal\":\"%s\",\"side\":%d,\"err\":%.4f,\"lpp\":%u,\"rpp\":%u,"
           "\"lclip\":%u,\"rclip\":%u,\"clipped\":%s,\"valid\":%s,\"conflict\":%s,\"stale\":%s,"
           "\"stopBand\":%.4f,\"mode\":\"%s\",\"aligned\":%s,\"completed\":%s,\"estimated\":%s,"
           "\"failed\":%s,\"generation\":%lu,\"running\":%s},"
           "\"vive\":{\"dual\":%s,\"off\":%s,\"stale\":%s,\"lok\":%s,\"rok\":%s,\"both\":%s,"
           "\"lx\":%u,\"ly\":%u,\"rx\":%u,\"ry\":%u,\"cx\":%.1f,\"cy\":%.1f,\"sep\":%.1f,\"hdg\":%.1f}}",
           tophatSP(), allowed ? "true" : "false",
           USE_DRIVE_LINK ? "false" : "true", d.alive ? "true" : "false", d.heard ? "true" : "false",
           driveStateName(d.state), (long)d.rttMs, (unsigned long)d.total, (unsigned long)d.rxBad,
           armNow, armTarget, armStateName(),
           USE_GRIPPER ? "false" : "true", g.pcaOK ? "true" : "false", g.state,
           g.jawOn ? "true" : "false", g.jawNow, g.jawTarget,
           g.liftOn ? "true" : "false", g.liftNow, g.liftTarget,
           g.jawOpenUs, g.jawCloseUs, g.liftDownUs, g.liftUpUs, g.note,
           beaconFreqName(b.freq), stale ? "" : beaconGoalName(b.freq), b.side, b.err, b.leftPp, b.rightPp,
           b.leftClipPermille, b.rightClipPermille,
           (b.leftClipped || b.rightClipped || b.dcClipped) ? "true" : "false",
           b.dataValid ? "true" : "false", b.conflict ? "true" : "false", stale ? "true" : "false",
           ALIGN_DEADBAND,
           bfMode, bfAligned ? "true" : "false", bfCompleted ? "true" : "false", bfEstimated ? "true" : "false",
           bfFailed ? "true" : "false", (unsigned long)bfGeneration, bfRunning ? "true" : "false",
           v.dual ? "true" : "false", USE_VIVE ? "false" : "true", viveStale ? "true" : "false",
           v.lok ? "true" : "false", v.rok ? "true" : "false", v.both ? "true" : "false",
           v.lx, v.ly, v.rx, v.ry, v.cx, v.cy, v.sep, v.hdg);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void handleRoot() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  String page = FPSTR(PAGE);
  page.replace("%BANNER%", TEST_WITHOUT_TOPHAT ? "<p class=\"banner\">TEST MODE: Top Hat ignored</p>" : "");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", page);
}

void handleArm() {
  if(cubeAutoActive()) cubeAutoStop("Manual arm command");
  if(goalScoreBusy()) goalScoreStop("Manual arm command");
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  bool allowed = motionAllowed();
  String c = server.arg("c");
  if (allowed) {
    if      (c == "swipe1") armStartSwipe(1);
    else if (c == "swipe3") armStartSwipe(3);
    else if (c == "out")    armMoveTo(ARM_ATTACK_US);
    else if (c == "in")     armMoveTo(ARM_STOW_US);
    else if (c == "plus")   armMoveTo(armTarget + ARM_JOG_US);
    else if (c == "minus")  armMoveTo(armTarget - ARM_JOG_US);
  }
  Serial.printf("[Arm] web '%s'%s\n", c.c_str(), allowed ? "" : " ignored (benched)");
  sendStatus(allowed);
}

void handleGripper() {
  if(cubeAutoActive()) cubeAutoStop("Manual gripper command");
  if(goalScoreBusy()) goalScoreStop("Manual gripper command");
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  bool allowed = motionAllowed();
  String c = server.arg("c");
#if USE_GRIPPER
  gripperHandleWebCmd(c, allowed);
#endif
  Serial.printf("[Gripper] web '%s'%s\n", c.c_str(), (allowed || c == "stop") ? "" : " ignored (benched)");
  sendStatus(allowed);
}

void handleTelemetry() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  sendStatus(motionAllowed());
}

void handleOther() {
  // [S3WEB] counted by the drive (each /s3 request = 1 HTTP request there)
  server.send(404, "text/plain", "not found");
}

#include "cube_auto_web.h"
#include "goal_score_web.h"
#include "beacon_auto.h"     // [BFACE] Lab 4 EC3 auto face, revived 2026-12-08 (/s3/beacon)
#include "high_patrol.h"     // [HPATROL 12-08] high goal by the drive's wall patrol (/s3/hpatrol)
#include "cam_test_web.h"

static bool ledFromLoop = !USE_BEACON;

#include "score_mission.h"
#include "ui_web.h"  // UI-only compact status / stop / configuration adapters

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);              // never stall when USB serial monitor is closed
  cubeAutoBegin();
  goalScoreBegin();

#if USE_DRIVE_LINK
  driveLinkBegin();
  Serial.printf("Drive link: TX GPIO%d -> drive GPIO16, RX GPIO%d <- drive GPIO17, %d baud\n", DRIVE_TX_PIN, DRIVE_RX_PIN, DRIVE_BAUD);
#else
  Serial.println("Drive link OFF (USE_DRIVE_LINK 0)");
#endif

  // Attack arm: PCA9685 ch11, set to STOW right after gripperBegin() below

  // [S3WEB] No Wi-Fi on the S3: the drive board's AP serves our pages and forwards them over UART.
  WiFi.mode(WIFI_OFF);
  driveLinkWebHook = [](const char *line, size_t len) { server.onLine(line, len); };

#if TEST_WITHOUT_TOPHAT
  Serial.println("!!! TEST MODE: Top Hat ignored, motion always allowed. Set TEST_WITHOUT_TOPHAT 0 for the checkoff !!!");
#else
  tophatBegin(TOPHAT_SDA, TOPHAT_SCL);
#endif
#if TEST_LOCK_SP_IN_GOAL
  Serial.println("!!! TEST MODE: packets are not reported to the Top Hat during goal tasks. Set TEST_LOCK_SP_IN_GOAL 0 for checkoff / matches !!!");
#endif

  // Initialize shared I2C1 (Wire1, GPIO17/18, 512-byte buffer) before PCA9685 and Camera
#if USE_GRIPPER || USE_CAMERA
  i2c1Begin();
#endif

#if USE_GRIPPER
  gripperBegin();
  // Attack arm (PCA9685 ch11) -> stow on boot
  armNow = armTarget = ARM_STOW_US;
  armWrite(ARM_STOW_US);
  Serial.printf("[Arm] PCA9685 ch%d  stow %d us  attack %d us  range %d..%d us%s\n", ARM_PCA_CH, ARM_STOW_US, ARM_ATTACK_US,
                ARM_MIN_US, ARM_MAX_US, GripperImpl::pcaOK ? "" : "  (PCA not found: arm waits for it)");
#else
  Serial.println("[Arm] needs USE_GRIPPER 1 (PCA9685 ch11)");
  Serial.println("Gripper OFF (USE_GRIPPER 0)");
#endif

  server.on("/s3", handleRoot);
  server.on("/s3/arm", handleArm);
  server.on("/s3/gripper", handleGripper);
  server.on("/s3/telemetry", handleTelemetry);
  server.on("/s3/auto", handleAutoPage);
  server.on("/s3/auto/status", handleAutoStatus);
  server.on("/s3/auto/cmd", handleAutoCommand);
  server.on("/s3/auto/cfg", handleAutoConfig);
  server.on("/s3/auto/log", handleAutoLogJson);
  server.on("/s3/log", handleLogPage);
  server.on("/s3/cam", handleCamPage);
  server.on("/s3/cam/log", handleCamLog);
  server.on("/s3/goal", handleGoalPage);            // [GOAL]
  server.on("/s3/goal/status", handleGoalStatus);
  server.on("/s3/goal/cmd", handleGoalCmd);
  server.on("/s3/goal/cfg", handleGoalCfg);
  server.on("/s3/goal/csv", handleGoalCsv);
  server.on("/s3/goal/feed", handleGoalFeed);   // [FEED 12-08] PC recorder
  server.on("/s3/beacon", handleBeaconFacePage);    // [BFACE]
  server.on("/s3/beacon/cmd", handleBeaconFaceCmd);
  server.on("/s3/ui/status", handleUiStatus);
  server.on("/s3/ui/stop", handleUiStop);
  server.on("/s3/ui/auto", handleUiAuto);
  server.on("/s3/ui/config", handleUiConfig);
  server.on("/s3/version", [](){ server.send(200, "application/json", "{\"version\":\"low-waypoints-20261209-r2\",\"waypoints\":[[4978,4198],[3011,4150]],\"arrivalMm\":60}"); });
  server.on("/s3/mission", handleMissionPage);
  server.on("/s3/mission/cmd", handleMissionCommand);
  server.on("/s3/mission/status", handleMissionStatus);
  server.on("/s3/hpatrol", handleHighPatrol);   // [HPATROL 12-08]
  server.onNotFound(handleOther);
  server.begin();

#if USE_BEACON
  if (!beaconBegin()) {
    Serial.println("!!! BEACON INIT FAILED (ADC DMA / task) - beacon will show 'stale'");
    ledFromLoop = true;
  }
  else Serial.printf("Beacon: left GPIO%d, right GPIO%d, 10 kS/s each\n", IR_LEFT_PIN, IR_RIGHT_PIN);
  beaconFaceBegin();   // [BFACE] load turn sign / right gain from NVS
  hpLoad();            // [HPATROL 12-08] taught bridge / release poses (NVS "hpatrol", defaults = 12-08 night)
#else
  Serial.println("Beacon OFF (USE_BEACON 0)");
#endif

#if USE_VIVE
  if (!viveBegin()) Serial.println("!!! VIVE TASK FAILED TO START");
  else if (VIVE_SINGLE_RIGHT_ONLY) Serial.printf("Vive: single right sensor on GPIO%d (50Hz + X/Y de-swapper)\n", VIVE_RIGHT_PIN);
  else if (VIVE_DUAL) Serial.printf("Vive: left GPIO%d, right GPIO%d\n", VIVE_LEFT_PIN, VIVE_RIGHT_PIN);
  else Serial.printf("Vive: one sensor on GPIO%d\n", VIVE_LEFT_PIN);
#else
  Serial.println("Vive OFF (USE_VIVE 0)");
#endif

#if USE_CAMERA
  Serial.println("[Firmware] low-waypoints-20261209-r2 | WP1 4978,4198 | WP2 3011,4150 | 60 mm");
  Serial.println("[Camera] Starting task");
  cameraBegin();
  Serial.println("[Camera] Task creation returned");
#else
  Serial.println("Camera OFF (USE_CAMERA 0)");
#endif
}

void loop() {
  server.handleClient();
#if !TEST_WITHOUT_TOPHAT
  tophatUpdate();
#endif

  bool canMove = motionAllowed();
  rgbLocked = !canMove;
  if (ledFromLoop) showColor(canMove ? 0 : 60, canMove ? 0 : 40, 0);

  static bool wasAllowed = true;
  if (canMove != wasAllowed) {
    Serial.println(canMove ? ">>> SP back - motion allowed (send a new command)"
                           : ">>> BENCHED / no Top Hat - wheels, arm and gripper locked");
    wasAllowed = canMove;
  }

#if USE_DRIVE_LINK
  driveLinkUpdate(canMove);
#if USE_VIVE
  {                                     // [VIVELINK] Vive readings to the drive every 40 ms (VV frame)
    const ViveState vv = readVive();
    if (vv.updatedAt) driveLinkSendVive(vv.lx, vv.ly, vv.rx, vv.ry, (!VIVE_SINGLE_RIGHT_ONLY) && vv.lok, vv.rok, vv.updatedAt);
  }
#endif
#endif
  cubeAutoUpdate(canMove);
  goalScoreUpdate(canMove);   // [GOAL]
  beaconFaceUpdate(canMove);  // [BFACE]
  highPatrolUpdate(canMove);  // [HPATROL 12-08]
  scoreMissionUpdate(canMove);
  armUpdate();
#if USE_GRIPPER
  gripperUpdate(canMove);
#endif
#if USE_CAMERA
  cameraStatusUpdate();
#endif
}
