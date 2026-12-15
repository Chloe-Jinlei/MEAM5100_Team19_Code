// high_patrol.h — [HPATROL 12-08] High goal by WALL PATROL (S3 side).
//
// Flow (team plan 2026-12-08 night, kept simple because it repeats the patrol):
//   (grab the cube with cube auto)  ->  WP,1: the drive runs its own WP17 right-hand wall patrol (up the ramp)
//   -> S3 watches both Vives; once the robot is on the bridge (past the up-ramp crest line) and its AXLE reaches
//      the release axle position along the bridge (minus a lead), WP,0 stops the patrol
//   -> S3 takes the drive with an AR session: ALIGN (straight, fix the axle along the bridge) -> TURN in place to the
//      release heading -> CREEP straight until the Vive midpoint C is on the taught release C -> open the jaw ("jo").
//   The robot then stays where it is.
//
// Taught data = 5 dual-Vive poses in raw Vive units (both sensors, read from the drive's "Vive points" page or taught
// here): up-ramp crest wall side / field side (car facing along the bridge), down-ramp crest wall / field side,
// release pose (jaw opens there). Headings are recomputed from the raw L/R with ONE formula
//   h = angle(R - L) + 90 deg       (right-handed Vive frame, turnSign +1; = drive page hdg + 3.1 deg)
// so any constant mounting offset cancels between taught and live poses.
//   C = (L + R) / 2,  k = |R - L| / 184.9 mm  (raw units per real mm at that height; plateau ~1.8)
//   axle = C - 115 mm * k * unit(h)          (in-place turn centre; CAD: Vive midpoint 114.9 mm ahead of the axle)
//
// Serial: hps (start, cube already held) | hpg (grab, then start) | hpx (stop) | hpp (print)
//         hpt uw|uf|dw|df|rel (teach that pose from the live Vives, 1.5 s median) | hpdef (12-08 values)
//         hpset lead|align|creep|turn|ov|arm|cps|tcps <value>
//         hpraw uw|uf|dw|df|rel lx ly rx ry  (type the numbers from the drive's Vive page)
// Web:    /s3/hpatrol (page), /s3/hpatrol?j=1 (status), /s3/hpatrol?c=start|grab|stop|teach&k=..
//
// Needs the drive firmware with WP frames (s3PatrolCommand). Old drive: "Drive did not start the wall patrol".
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include "drivelink.h"
#include "vive_s3.h"
#include "cube_auto.h"
#include "high_arrival.h"

namespace HPat {

struct Raw { float lx = 0, ly = 0, rx = 0, ry = 0; bool ok = false; };
struct V2 { float x = 0, y = 0; };
inline V2 v2(float x, float y) { V2 r; r.x = x; r.y = y; return r; }
inline V2 sub(V2 a, V2 b) { return v2(a.x - b.x, a.y - b.y); }
inline V2 add(V2 a, V2 b) { return v2(a.x + b.x, a.y + b.y); }
inline V2 mul(V2 a, float s) { return v2(a.x * s, a.y * s); }
inline float dot(V2 a, V2 b) { return a.x * b.x + a.y * b.y; }
inline float len(V2 a) { return sqrtf(a.x * a.x + a.y * a.y); }
inline V2 unitA(float a) { return v2(cosf(a), sinf(a)); }
inline float wrap(float a) { while (a > PI) a -= 2 * PI; while (a < -PI) a += 2 * PI; return a; }

const float VIVE_SEP_MM = 184.9f;   // CAD distance between the two photodiodes
const float AXLE_TO_C_MM = 115.0f;  // CAD: Vive midpoint ahead of the drive axle

inline V2 mid(const Raw& p) { return v2(0.5f * (p.lx + p.rx), 0.5f * (p.ly + p.ry)); }
inline float head(const Raw& p) { return wrap(atan2f(p.ry - p.ly, p.rx - p.lx) + 0.5f * PI); }
inline float sepU(const Raw& p) { return hypotf(p.rx - p.lx, p.ry - p.ly); }

#define HP_CFG_VERSION 1
struct Settings {
  uint32_t version = HP_CFG_VERSION;
  Raw upW, upF, dnW, dnF, rel;   // up-ramp crest wall / field side, down-ramp crest wall / field side, release
  float leadMm = 40;      // stop the patrol this much before the release axle (coast); ALIGN fixes the rest
  float alignTolMm = 20;
  float creepTolMm = 25;
  float turnTolDeg = 15; // Same heading tolerance as the current low goal
  float overMm = 90;      // axle past the release axle by more than this (patrol / align) -> stop + fault
  float armMm = 60;       // C this far past the up-crest line = on the bridge (arms the stop)
  float cps = 160;        // ALIGN / CREEP top speed (counts/s); never below 125 (wheels stall)
  float turnCps = 210;    // in-place turn top speed, tapers to 110 near the target
};

inline Raw raw(float lx, float ly, float rx, float ry) { Raw r; r.lx = lx; r.ly = ly; r.rx = rx; r.ry = ry; r.ok = true; return r; }
// 2026-12-08 22:22-22:23 team measurement (drive "Vive points" page, car pressed against the wall / the field edge)
inline void defaults(Settings& s) {
  s = Settings();
  s.upW = raw(3231, 2774, 3270, 2489);   // up crest, wall side   (C 2856,3069  hdg -4.4)
  s.upF = raw(3282, 3246, 3315, 2926);   // up crest, field side  (C 2909,3511  hdg  1.0)
  s.dnW = raw(4365, 2811, 4353, 3092);   // down crest, wall side (C 4359,2952  hdg 179.3)
  s.dnF = raw(4412, 3231, 4411, 3571);   // down crest, field side(C 4412,3401  hdg 177.1)
  s.rel = raw(4626, 3155, 4932, 3186);   // 12-09 new release measurement
}

// geometry of the bridge from the taught poses (raw units)
struct Plan {
  bool ok = false; const char* why = "";
  V2 U, D, u, n;          // up-crest mid, down-crest mid, unit along the bridge (patrol direction), left normal
  float Lp = 0;           // crest-to-crest distance (units)
  float k = 1.8f;         // units per mm on the bridge (release pose spacing)
  float latMax = 0;       // |lateral| inside this = on the bridge lane (units)
  V2 relC; float relH = 0; V2 relA; float sRelA = 0;   // release C, heading, axle, axle position along the bridge
  float turnDeg = 0;      // release heading - bridge heading
};

inline Plan plan(const Settings& s) {
  Plan p;
  if (!s.upW.ok || !s.upF.ok || !s.rel.ok) { p.why = "Teach up-crest endpoints and release pose"; return p; }
  p.U = mul(add(mid(s.upW), mid(s.upF)), 0.5f);
  // Travel direction comes from the two measured uphill headings, not an old downhill crest.
  const V2 d = add(unitA(head(s.upW)), unitA(head(s.upF)));
  if (len(d) < 0.1f) { p.why = "Up-crest headings disagree"; return p; }
  p.u = mul(d, 1.0f / len(d)); p.n = v2(-p.u.y, p.u.x);
  p.k = sepU(s.rel) / VIVE_SEP_MM;
  if (p.k < 1.1f || p.k > 2.6f) { p.why = "Release Vive spacing invalid"; return p; }
  p.latMax = 0.5f * fabsf(dot(sub(mid(s.upF),mid(s.upW)),p.n)) + 150.0f*p.k;
  p.relC = mid(s.rel); p.relH = head(s.rel);
  p.relA = sub(p.relC,mul(unitA(p.relH),AXLE_TO_C_MM*p.k));
  p.sRelA = dot(sub(p.relA,p.U),p.u);
  p.turnDeg = wrap(p.relH-atan2f(p.u.y,p.u.x))*180.0f/PI;
  p.D = p.relA; p.Lp = p.sRelA; // telemetry span to release station, NOT bridge length
  p.ok = true;
  return p;
}

}  // namespace HPat

// ------------------------------------------------------------------------------------------------ S3 glue
enum class HpMode : uint8_t { Idle, WaitGrab, StartPatrol, Patrol, StopPatrol, Settle, Handshake, Align, Turn, Creep, Release, Done, Fault, EarlyTurn, Transfer };
static constexpr float HP_EARLY_TURN_MM = 130.0f;
static const char* hpModeName(HpMode m) {
  switch (m) {
    case HpMode::EarlyTurn: return "EarlyTurn"; case HpMode::Transfer: return "Transfer";
    case HpMode::Idle: return "Idle"; case HpMode::WaitGrab: return "WaitGrab"; case HpMode::StartPatrol: return "StartPatrol";
    case HpMode::Patrol: return "Patrol"; case HpMode::StopPatrol: return "StopPatrol"; case HpMode::Settle: return "Settle";
    case HpMode::Handshake: return "Handshake"; case HpMode::Align: return "Align"; case HpMode::Turn: return "Turn";
    case HpMode::Creep: return "Creep"; case HpMode::Release: return "Release"; case HpMode::Done: return "Done";
    default: return "Fault";
  }
}

static HPat::Settings hpS;
static HPat::Plan hpPl;
static Preferences hpPrefs;
static HpMode hpMode = HpMode::Idle;
static float hpDropDeg = 0.0f;     // [HDROP 12-08 night] lower the lift this much before opening (serial "hpset drop <deg>", not stored)
static bool hpJawSent = false;
static uint32_t hpSince = 0, hpStart = 0, hpLastSend = 0, hpLastVive = 0, hpViveAt = 0, hpNotPatrolSince = 0, hpTry = 0;
static uint32_t hpRetryAt = 0;
static uint8_t hpTries = 0, hpArmN = 0, hpOkN = 0;
static bool hpArmed = false;
static HighArrival::Tracker hpArrival;
static char hpNote[120] = "Ready";
static char hpResult[120] = "";
// live numbers (mm, deg) for the page
static float hpSC = 0, hpLat = 0, hpSA = 0, hpErr = 0, hpHdg = 0;
static bool hpViveOk = false;
// teach
static HPat::Raw* hpTeachDst = nullptr;
static const char* hpTeachName = "";
static uint32_t hpTeachStart = 0;
static uint16_t hpTn = 0;
static float hpTlx[80], hpTly[80], hpTrx[80], hpTry_[80];
// events
#define HP_EV 16
static char hpEv[HP_EV][96];
static uint8_t hpEvN = 0;

static void hpEvent(const char* fmt, ...) {
  char b[96]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  const uint32_t t = hpStart ? millis() - hpStart : 0;
  snprintf(hpEv[hpEvN % HP_EV], sizeof(hpEv[0]), "%5.1f s  %s", t / 1000.0f, b);
  hpEvN++;
  Serial.printf("[HPatrol] %s\n", b);
}
static void hpSetNote(const char* s) { strncpy(hpNote, s, sizeof(hpNote) - 1); hpNote[sizeof(hpNote) - 1] = 0; }
static void hpSet(HpMode m, const char* note) { hpMode = m; hpSince = millis(); hpSetNote(note); hpEvent("%s: %s", hpModeName(m), note); }

static bool highPatrolBusy() { return hpMode != HpMode::Idle && hpMode != HpMode::Done && hpMode != HpMode::Fault; }

static void hpSave() {
  if (!hpPrefs.begin("hpatrol", false)) { Serial.println("[HPatrol] NVS open failed"); return; }
  hpPrefs.putBytes("s", &hpS, sizeof(hpS));
  hpPrefs.end();
}
static void hpLoad() {
  HPat::defaults(hpS);
  bool updateRelease = true;
  bool updateArrival = true;
  bool updateGeometry = true;
  if (hpPrefs.begin("hpatrol", true)) {
    HPat::Settings t;
    if (hpPrefs.getBytesLength("s") == sizeof(t) && hpPrefs.getBytes("s", &t, sizeof(t)) == sizeof(t) && t.version == HP_CFG_VERSION) hpS = t;
    updateRelease = hpPrefs.getUInt("relrev", 0) != 2026120904U;
    updateArrival = hpPrefs.getUInt("arrrev", 0) != 1U;
    updateGeometry = hpPrefs.getUInt("geomrev", 0) != 2026120902U;
    hpPrefs.end();
  }
  if (updateRelease) {
    hpS.rel = HPat::raw(4626, 3155, 4932, 3186);
    // One-time migration; later live re-teaching remains authoritative.
    if (hpPrefs.begin("hpatrol", false)) {
      if (hpPrefs.putBytes("s", &hpS, sizeof(hpS)) == sizeof(hpS)) hpPrefs.putUInt("relrev", 2026120904U);
      hpPrefs.end();
    }
  }
  if (updateArrival) {
    hpS.alignTolMm = 20; hpS.creepTolMm = 25; hpS.turnTolDeg = 15;
    if (hpPrefs.begin("hpatrol", false)) {
      if (hpPrefs.putBytes("s", &hpS, sizeof(hpS)) == sizeof(hpS)) hpPrefs.putUInt("arrrev", 1U);
      hpPrefs.end();
    }
  }
  if (updateGeometry) {
    hpS.upW = HPat::raw(3231,2774,3270,2489);
    hpS.upF = HPat::raw(3282,3246,3315,2926);
    hpS.rel = HPat::raw(4626,3155,4932,3186);
    if (hpPrefs.begin("hpatrol",false)) {
      if (hpPrefs.putBytes("s",&hpS,sizeof(hpS))==sizeof(hpS)) hpPrefs.putUInt("geomrev",2026120902U);
      hpPrefs.end();
    }
  }
  hpPl = HPat::plan(hpS);
}

static void drivePatrolSend(bool start) { uint32_t v[] = {start ? 1u : 0u}; cubeDriveSend("WP", v, 1); }

static bool hpPatrolStates() { return hpMode == HpMode::StartPatrol || hpMode == HpMode::Patrol || hpMode == HpMode::StopPatrol; }
static bool hpSessionStates() { return hpMode == HpMode::Handshake || hpMode == HpMode::Align || hpMode == HpMode::EarlyTurn || hpMode == HpMode::Transfer || hpMode == HpMode::Turn || hpMode == HpMode::Creep || hpMode == HpMode::Release; }

static void hpEnd(bool fault, const char* why) {
  if (hpMode == HpMode::WaitGrab && cubeAutoActive()) cubeAutoStop("Stopped by the high patrol");
  if (hpPatrolStates() || hpMode == HpMode::Settle) { drivePatrolSend(false); drivePatrolSend(false); }
  if (hpSessionStates()) cubeDriveCancel();
  snprintf(hpResult, sizeof(hpResult), "%s: %s", fault ? "FAULT" : (hpMode == HpMode::Release ? "DONE" : "STOPPED"), why);
  hpSet(fault ? HpMode::Fault : HpMode::Done, why);
}
static void highPatrolStop(const char* why) { if (highPatrolBusy()) hpEnd(false, why); }

static const char* hpCanStart(bool allowed) {
  const auto d = driveLinkStatus();
  if (highPatrolBusy()) return "Already running";
  if (!allowed) return "Motion not allowed (SP 0 / no Top Hat)";
  if (!d.alive || !d.heard) return "No two-way drive link";
  if (cubeAutoActive()) return "Cube auto is running";
  if (goalScoreBusy()) return "A goal task is running (/s3/goal)";
  if (beaconFaceActive()) return "Beacon auto-face is running";
  if (d.state != 0) return "The drive is not stopped (stop manual driving / patrol first)";
  hpPl = HPat::plan(hpS);
  if (!hpPl.ok) return hpPl.why;
  return nullptr;
}

static void hpBeginPatrol() { hpTries = 0; hpLastSend = 0; hpArmed = false; hpArmN = 0; hpNotPatrolSince = 0; hpSet(HpMode::StartPatrol, "Starting the drive's wall patrol"); }

static bool highPatrolStart(bool grabFirst, bool allowed) {
  if (const char* why = hpCanStart(allowed)) { hpSetNote(why); Serial.printf("[HPatrol] %s\n", why); return false; }
  hpStart = millis(); hpEvN = 0; hpResult[0] = 0; hpViveAt = 0;
  if (grabFirst) {
    cubeAutoCommand("start", allowed);
    if (!cubeAutoActive()) { hpSetNote("Cube auto did not start (see /s3/auto)"); return false; }
    hpSet(HpMode::WaitGrab, "Auto grab running, then the wall patrol");
    return true;
  }
  hpBeginPatrol();
  return true;
}

// one dual-Vive pose of the robot now (C, heading, axle) in raw units; false = not both sensors / stale
static bool hpPose(HPat::V2& C, float& h, HPat::V2& A, bool& fresh) {
  const ViveState v = readVive();
  fresh = v.updatedAt != hpLastVive; hpLastVive = v.updatedAt;
  if (!v.lok || !v.rok || !v.updatedAt || millis() - v.updatedAt > 200) return false;
  HPat::Raw r = HPat::raw(v.lx, v.ly, v.rx, v.ry);
  const float sep = HPat::sepU(r);
  if (sep < 0.6f * HPat::VIVE_SEP_MM * hpPl.k || sep > 1.5f * HPat::VIVE_SEP_MM * hpPl.k) return false;   // glitch
  C = HPat::mid(r); h = HPat::head(r);
  A = HPat::sub(C, HPat::mul(HPat::unitA(h), HPat::AXLE_TO_C_MM * hpPl.k));
  return true;
}

static void hpWheels(float l, float r) { cubeDriveCommand((int)lroundf(l), (int)lroundf(r)); }
static float hpSpeed(float errMm, float gain, float top) {   // signed straight speed, min 125 cps (stall)
  const float a = fminf(top, fmaxf(125.0f, fabsf(errMm) * gain));
  return errMm >= 0 ? a : -a;
}

static void hpTeachUpdate() {
  if (!hpTeachDst) return;
  const ViveState v = readVive();
  static uint32_t last = 0;
  if (v.updatedAt != last && v.lok && v.rok && hpTn < 80) { hpTlx[hpTn] = v.lx; hpTly[hpTn] = v.ly; hpTrx[hpTn] = v.rx; hpTry_[hpTn] = v.ry; hpTn++; }
  last = v.updatedAt;
  if (millis() - hpTeachStart < 1500) return;
  if (hpTn < 8) { hpSetNote("Teach failed: both Vives not seen"); Serial.println("[HPatrol] teach failed: both Vives not seen"); hpTeachDst = nullptr; return; }
  auto med = [](float* a, int n) { for (int i = 1; i < n; i++) { float x = a[i]; int j = i - 1; while (j >= 0 && a[j] > x) { a[j + 1] = a[j]; j--; } a[j + 1] = x; } return a[n / 2]; };
  *hpTeachDst = HPat::raw(med(hpTlx, hpTn), med(hpTly, hpTn), med(hpTrx, hpTn), med(hpTry_, hpTn));
  hpSave(); hpPl = HPat::plan(hpS);
  char b[120];
  snprintf(b, sizeof(b), "Taught %s: L(%.0f,%.0f) R(%.0f,%.0f) | plan %s", hpTeachName, hpTeachDst->lx, hpTeachDst->ly, hpTeachDst->rx, hpTeachDst->ry, hpPl.ok ? "OK" : hpPl.why);
  hpSetNote(b); Serial.printf("[HPatrol] %s\n", b);
  hpTeachDst = nullptr;
}

static HPat::Raw* hpPoseRef(const String& k, const char*& name) {
  if (k == "uw") { name = "up crest wall side"; return &hpS.upW; }
  if (k == "uf") { name = "up crest field side"; return &hpS.upF; }
  if (k == "dw") { name = "down crest wall side"; return &hpS.dnW; }
  if (k == "df") { name = "down crest field side"; return &hpS.dnF; }
  if (k == "rel") { name = "release"; return &hpS.rel; }
  return nullptr;
}
static bool hpTeach(const String& k) {
  if (highPatrolBusy() || hpTeachDst) { hpSetNote("Busy"); return false; }
  const char* name = "";
  HPat::Raw* dst = hpPoseRef(k, name);
  if (!dst) { hpSetNote("Unknown pose (uw uf dw df rel)"); return false; }
  hpTeachDst = dst; hpTeachName = name; hpTeachStart = millis(); hpTn = 0;
  char b[80]; snprintf(b, sizeof(b), "Teaching %s: hold still 1.5 s", name); hpSetNote(b);
  return true;
}

// ---------- loop ----------
static void highPatrolUpdate(bool allowed) {
  hpTeachUpdate();
  // live numbers for the page (also when idle)
  HPat::V2 C, A; float h = 0; bool fresh = false;
  const bool ok = hpPl.ok && hpPose(C, h, A, fresh);
  const uint32_t now = millis();
  hpViveOk = ok;
  if (ok) {
    hpViveAt = now;
    hpSC = HPat::dot(HPat::sub(C, hpPl.U), hpPl.u) / hpPl.k;
    hpLat = HPat::dot(HPat::sub(C, hpPl.U), hpPl.n) / hpPl.k;
    hpSA = HPat::dot(HPat::sub(A, hpPl.U), hpPl.u) / hpPl.k;
    hpHdg = h * 180.0f / PI;
  }
  if (!highPatrolBusy()) return;

  const auto d = driveLinkStatus();
  if (hpMode != HpMode::WaitGrab && (!allowed || !d.alive || !d.heard)) { hpEnd(true, "Permission (SP / Top Hat) or drive link lost"); return; }
  if (hpSessionStates() && now - hpStart > 180000) { hpEnd(true, "High goal adjustment time limit"); return; }
  const float sRelMm = hpPl.sRelA / hpPl.k, LpMm = hpPl.Lp / hpPl.k;
  const float sTurnMm = sRelMm - HP_EARLY_TURN_MM;
  const bool viveLost = !hpViveAt || now - hpViveAt > 400;

  switch (hpMode) {
    case HpMode::WaitGrab: {
      if (cubeAutoActive()) return;
      if (caState != CubeAutoState::Done) { hpEnd(true, "Auto grab did not finish"); return; }
      if (now - caSince < 700) return;     // the drive needs 300 ms of standstill
      hpBeginPatrol();
      return;
    }
    case HpMode::StartPatrol: {
      if (d.state == 2) { hpArmed = false; hpArmN = 0; hpNotPatrolSince = 0; hpSet(HpMode::Patrol, "Wall patrol running: waiting for the bridge"); return; }
      if (now - hpLastSend >= 200) { hpLastSend = now; drivePatrolSend(true); }
      if (now - hpSince > 2500) hpEnd(true, "Drive did not start the wall patrol (drive stopped? new drive firmware? see drive serial)");
      return;
    }
    case HpMode::Patrol: {
      if (d.state != 2) {
        if (!hpNotPatrolSince) hpNotPatrolSince = now;
        if (now - hpNotPatrolSince > 300) { hpEnd(true, d.state == 4 ? "Wall patrol FAULT on the drive (stuck / front) before the release" : "Wall patrol ended on the drive before the release"); return; }
      } else hpNotPatrolSince = 0;
      if (now - hpStart > 180000) { hpEnd(true, "Timeout: 180 s without reaching the release point"); return; }
      if (!hpArmed) {
        const bool on = ok && hpSC > hpS.armMm && fabsf(hpLat) * hpPl.k < hpPl.latMax;
        if (on && fresh) { if (++hpArmN >= 3) { hpArmed = true; hpEvent("On the bridge: s %.0f mm, lateral %.0f mm, axle %.0f / %.0f mm", hpSC, hpLat, hpSA, sRelMm); } }
        else if (!on && fresh) hpArmN = 0;
        return;
      }
      if (viveLost) { drivePatrolSend(false); hpEnd(true, "Both Vives lost on the bridge: patrol stopped"); return; }
      if (hpSC > LpMm + 160.0f || hpSA > sRelMm + hpS.overMm) {
        hpEnd(true, "Passed the release / down crest: patrol stopped"); return;
      }
      if (ok && hpSA >= sTurnMm - hpS.leadMm) {
        drivePatrolSend(false); hpLastSend = now;
        char b[96]; snprintf(b, sizeof(b), "Early turn approach (%.0f / %.0f mm): stopping the patrol", hpSA, sTurnMm);
        hpSet(HpMode::StopPatrol, b);
      }
      return;
    }
    case HpMode::StopPatrol: {
      if (d.state != 2) { hpSet(HpMode::Settle, "Patrol stopped: waiting for standstill"); return; }
      if (now - hpLastSend >= 100) { hpLastSend = now; drivePatrolSend(false); }
      if (now - hpSince > 1500) hpEnd(true, "The drive did not stop the patrol");
      return;
    }
    case HpMode::Settle: {
      if (now - hpSince < 450) return;
      hpTries = 0; hpTry = now; hpRetryAt = 0;
      cubeDriveStart(esp_random() | 1U);
      hpSet(HpMode::Handshake, "Requesting drive control");
      return;
    }
    case HpMode::Handshake: {
      if (hpRetryAt) {                                   // waiting to retry a refused / unanswered request
        if ((int32_t)(now - hpRetryAt) >= 0) { hpRetryAt = 0; hpTry = now; cubeDriveStart(esp_random() | 1U); }
        return;
      }
      cubeDriveCommand(0, 0);
      if (cubeDriveAck.token == cubeDriveToken && cubeDriveAck.status == 1 && now - cubeDriveAck.at < 200) {
        hpOkN = 0;
        char b[96]; snprintf(b, sizeof(b), "Early turn axle: %.0f -> %.0f mm", hpSA, sTurnMm);
        hpSet(HpMode::Align, b); return;
      }
      if (now - hpTry > 1200 || cubeDriveAck.status >= 2) {
        cubeDriveCancel();
        if (++hpTries > 4) { hpEnd(true, "Drive rejected the session after the patrol"); return; }
        hpRetryAt = now + 400;   // the drive wants 300 ms of standstill
      }
      return;
    }
    default: break;
  }

  // ---- AR session states ----
  if (!ok) { hpWheels(0, 0); if (viveLost) hpEnd(true, "Both Vives lost: stopped"); return; }
  if (cubeDriveAck.status != 1 || now - cubeDriveAck.at > 250) { hpEnd(true, "Drive ended the session (stall / SP / ACK timeout)"); return; }
  if (viveLost) { hpEnd(true, "Both Vives lost: stopped"); return; }

  // Capture BEFORE recomputing a bearing: the bearing becomes unstable near
  // the target. Once captured, final alignment never returns to point chasing.
  if (hpMode == HpMode::EarlyTurn || hpMode == HpMode::Transfer) {
    const float distance = HPat::len(HPat::sub(hpPl.relA, A)) / hpPl.k;
    const auto arrival = hpArrival.update(distance, now);
    if (arrival == HighArrival::Result::Captured) {
      hpWheels(0, 0); hpOkN = 0;
      hpEvent("Captured axle: dist %.0f mm, tolerance 60 mm", distance);
      hpSet(HpMode::Turn, "Inside arrival zone: final heading alignment"); return;
    }
    if (arrival == HighArrival::Result::Timeout) { hpEnd(true, "Approach exceeded 20 s total: stopped"); return; }
  }

  switch (hpMode) {
    case HpMode::Align: {
      const float e = sTurnMm - hpSA;
      hpErr = e;
      if (hpSA > sRelMm + hpS.overMm) { hpEnd(true, "Axle past the release by too much"); return; }
      if (fabsf(e) > 300) { hpEnd(true, "Stopped too far from the release (check the taught poses)"); return; }
      if (now - hpSince > 6000) { hpEnd(true, "Align timeout"); return; }
      if (fabsf(e) <= hpS.alignTolMm) {
        hpWheels(0, 0);
        if (fresh && ++hpOkN >= 2) { hpOkN = 0; hpArrival.begin(now); hpSet(HpMode::EarlyTurn, "130 mm early: face the release axle"); }
        return;
      }
      hpOkN = 0;
      const float herr = HPat::wrap(atan2f(hpPl.u.y, hpPl.u.x) - h);
      if (fabsf(herr) > 25.0f * PI / 180.0f) { hpEnd(true, "Bridge heading error too large for straight alignment"); return; }
      const float v = hpSpeed(e, 3.0f, hpS.cps);
      const float corr = constrain(herr * 180.0f / PI * 4.0f, -40.0f, 40.0f);
      hpWheels(v - corr, v + corr);
      return;
    }
    case HpMode::EarlyTurn:
    case HpMode::Turn: {
      const bool early = hpMode == HpMode::EarlyTurn;
      const HPat::V2 delta = HPat::sub(hpPl.relA, A);
      const float targetH = early ? atan2f(delta.y, delta.x) : hpPl.relH;
      const float err = HPat::wrap(targetH - h);
      hpErr = err * 180.0f / PI;
      if (now - hpSince > 9000) { hpEnd(true, "Turn timeout"); return; }
      const float aDeg = fabsf(hpErr);
      if (aDeg <= hpS.turnTolDeg) {
        hpWheels(0, 0);
        if (fresh && ++hpOkN >= 3) { hpOkN = 0; hpSet(early ? HpMode::Transfer : HpMode::Creep, early ? "Approach the release axle" : "Creep to the release point"); }
        return;
      }
      hpOkN = 0;
      float v = hpS.turnCps;
      if (aDeg < 40.0f) v = 110.0f + (hpS.turnCps - 110.0f) * fminf(1.0f, fmaxf(0.0f, (aDeg - hpS.turnTolDeg) / 37.0f));
      const float dir = err > 0 ? 1.0f : -1.0f;
      hpWheels(-dir * v, dir * v);
      return;
    }
    case HpMode::Transfer: {
      const HPat::V2 delta = HPat::sub(hpPl.relA, A);
      const float dist = HPat::len(delta) / hpPl.k;
      hpErr = dist;
      if (now - hpSince > 10000 || dist > 400) { hpEnd(true, "Early approach outside distance/time limit"); return; }
      hpOkN = 0;
      const float err = HPat::wrap(atan2f(delta.y, delta.x) - h) * 180.0f / PI;
      if (fabsf(err) > 45) {
        hpWheels(0, 0);
        if (!hpArrival.reorient()) { hpEnd(true, "Approach reorientation limit: stopped"); return; }
        hpEvent("Reorient %u/2: dist %.0f mm, heading error %.0f deg", hpArrival.reorients, dist, err);
        hpSet(HpMode::EarlyTurn, "Reorient before approaching release axle"); return;
      }
      const uint16_t f = cubeDriveAck.frontMm;
      if (f > 0 && f <= 30) { hpEnd(true, "Front obstacle during early approach"); return; }
      const float v = hpSpeed(dist, 3.0f, hpS.cps);
      const float corr = constrain(err * 4.0f, -40.0f, 40.0f);
      hpWheels(v - corr, v + corr);
      return;
    }
    case HpMode::Creep: {
      const float e = HPat::dot(HPat::sub(hpPl.relC, C), HPat::unitA(hpPl.relH)) / hpPl.k;   // + = forward
      hpErr = e;
      if (now - hpSince > 6000) { hpEnd(true, "Creep timeout"); return; }
      if (fabsf(e) > 250) { hpEnd(true, "Release point too far after the turn (check the taught poses)"); return; }
      const uint16_t f = cubeDriveAck.frontMm;
      const bool touching = e > 0 && f >= 1 && f <= 15;
      const float lateral = fabsf(HPat::dot(HPat::sub(hpPl.relC, C), HPat::v2(-sinf(hpPl.relH), cosf(hpPl.relH)))) / hpPl.k;
      const float headingError = fabsf(HPat::wrap(hpPl.relH - h)) * 180.0f / PI;
      if (touching && fabsf(e) > hpS.creepTolMm) { hpEnd(true, "Front blocked before taught release point"); return; }
      if (fabsf(e) <= hpS.creepTolMm) {
        hpWheels(0, 0);
        if (lateral > HighArrival::RELEASE_LATERAL_MM || headingError > hpS.turnTolDeg) { hpEnd(true, "Release pose lateral / heading mismatch: holding cube"); return; }
        if (touching) hpEvent("Front ToF %u mm: stop here", f);
        hpJawSent = false;
        if (hpDropDeg > 0.5f && gripperLiftLowerDeg(hpDropDeg, true)) hpSet(HpMode::Release, "Lowering the lift before opening");
        else { hpSet(HpMode::Release, "Opening the jaw"); gripperHandleWebCmd("jo", true); hpJawSent = true; }
        return;
      }
      const float herr = HPat::wrap(hpPl.relH - h) * 180.0f / PI;
      const float v = hpSpeed(e, 3.0f, hpS.cps);
      const float corr = fminf(40.0f, fmaxf(-40.0f, herr * 4.0f));
      hpWheels(v - corr, v + corr);
      return;
    }
    case HpMode::Release: {
      hpWheels(0, 0);
      if (!hpJawSent) {   // [HDROP 12-08 night] lift down ~30 deg first, then open
        if (!gripperLiftArrived() && now - hpSince < 1500) return;
        gripperHandleWebCmd("jo", true); hpJawSent = true; hpSince = now;
        hpEvent("Lift lowered %.0f deg: opening the jaw", hpDropDeg);
        return;
      }
      if (now - hpSince < 800) return;
      char b[110]; snprintf(b, sizeof(b), "Jaw opened at the release (heading err %.1f deg)", HPat::wrap(hpPl.relH - h) * 180.0f / PI);
      hpEnd(false, b);
      return;
    }
    default: return;
  }
}

static void hpPrint() {
  hpPl = HPat::plan(hpS);
  auto pr = [](const char* n, const HPat::Raw& r) {
    const HPat::V2 c = HPat::mid(r);
    Serial.printf("[HPatrol]   %-22s L(%.0f,%.0f) R(%.0f,%.0f)  C(%.0f,%.0f) h %.1f sep %.0f\n", n, r.lx, r.ly, r.rx, r.ry, c.x, c.y, HPat::head(r) * 180 / PI, HPat::sepU(r));
  };
  Serial.printf("[HPatrol] mode %s | %s | last: %s\n", hpModeName(hpMode), hpNote, hpResult);
  pr("up crest wall", hpS.upW); pr("up crest field", hpS.upF); pr("down crest wall", hpS.dnW); pr("down crest field", hpS.dnF); pr("release", hpS.rel);
  if (hpPl.ok) Serial.printf("[HPatrol] plan OK: release station %.0f mm (k %.2f u/mm), release axle %.0f mm past the up crest, turn %.0f deg\n",
                             hpPl.Lp / hpPl.k, hpPl.k, hpPl.sRelA / hpPl.k, hpPl.turnDeg);
  else Serial.printf("[HPatrol] plan NOT OK: %s\n", hpPl.why);
  Serial.printf("[HPatrol] lead %.0f align %.0f creep %.0f turn %.1f over %.0f arm %.0f cps %.0f tcps %.0f\n",
                hpS.leadMm, hpS.alignTolMm, hpS.creepTolMm, hpS.turnTolDeg, hpS.overMm, hpS.armMm, hpS.cps, hpS.turnCps);
}

static bool highPatrolSerial(const String& s, bool allowed) {
  if (!s.startsWith("hp")) return false;
  if (s == "hps") { highPatrolStart(false, allowed); return true; }
  if (s == "hpg") { highPatrolStart(true, allowed); return true; }
  if (s == "hpx") { highPatrolStop("Stopped (serial)"); return true; }
  if (s == "hpp") { hpPrint(); return true; }
  if (s == "hpdef") { if (highPatrolBusy()) { Serial.println("[HPatrol] stop first"); return true; } HPat::defaults(hpS); hpSave(); hpPrint(); return true; }
  if (s.startsWith("hpt ")) { hpTeach(s.substring(4)); Serial.printf("[HPatrol] %s\n", hpNote); return true; }
  if (s.startsWith("hpraw ")) {
    char key[8] = {0}; float v[4];
    if (sscanf(s.c_str() + 6, "%7s %f %f %f %f", key, &v[0], &v[1], &v[2], &v[3]) == 5 && !highPatrolBusy()) {
      const char* name = ""; HPat::Raw* dst = hpPoseRef(String(key), name);
      if (dst) { *dst = HPat::raw(v[0], v[1], v[2], v[3]); hpSave(); hpPrint(); return true; }
    }
    Serial.println("[HPatrol] usage: hpraw uw|uf|dw|df|rel lx ly rx ry  (robot idle)");
    return true;
  }
  if (s.startsWith("hpset ")) {
    char key[8] = {0}; float v = 0;
    if (sscanf(s.c_str() + 6, "%7s %f", key, &v) == 2 && !highPatrolBusy()) {
      const String k(key); bool ok = true;
      if (k == "lead") hpS.leadMm = constrain(v, 0.0f, 200.0f);
      else if (k == "align") hpS.alignTolMm = constrain(v, 3.0f, 40.0f);
      else if (k == "creep") hpS.creepTolMm = constrain(v, 3.0f, 40.0f);
      else if (k == "turn") hpS.turnTolDeg = constrain(v, 1.0f, 25.0f);
      else if (k == "ov") hpS.overMm = constrain(v, 30.0f, 300.0f);
      else if (k == "arm") hpS.armMm = constrain(v, 0.0f, 400.0f);
      else if (k == "cps") hpS.cps = constrain(v, 125.0f, 300.0f);
      else if (k == "tcps") hpS.turnCps = constrain(v, 120.0f, 350.0f);
      else if (k == "drop") { hpDropDeg = constrain(v, 0.0f, 80.0f); Serial.printf("[HPatrol] lift drop before release %.0f deg\n", hpDropDeg); return true; }
      else ok = false;
      if (ok) { hpSave(); hpPrint(); return true; }
    }
    Serial.println("[HPatrol] usage: hpset lead|align|creep|turn|ov|arm|cps|tcps|drop <value>  (robot idle)");
    return true;
  }
  return false;
}

// ---------- web: one route, /s3/hpatrol (page) | ?j=1 (status) | ?c=start|grab|stop|teach&k=uw.. ----------
static const char HP_PAGE[] PROGMEM = R"HP(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>High goal (wall patrol)</title><style>body{font-family:system-ui;margin:12px;max-width:760px;background:#0d1117;color:#e6edf3}
button{font-size:16px;padding:10px 14px;margin:4px;border-radius:8px;border:1px solid #30363d;background:#21262d;color:#e6edf3}
.go{background:#1f6f3f}.stop{background:#b62324}.note{color:#d29922;font-size:14px}pre{white-space:pre-wrap;font-size:13px;background:#161b22;padding:8px;border-radius:8px}
h2{font-size:18px}</style></head><body>
<p><a href="/s3/goal" style="color:#58a6ff">&larr; Goals</a></p>
<h1>High goal by wall patrol</h1>
<p class="note">Robot holds the cube (or use Grab + High). The drive's wall patrol climbs the ramp; on the bridge the S3 stops it,
aligns 130 mm before the release axle, turns toward it, approaches it, then aligns to the final release heading and opens the jaw. Patrol speed: 320 mm/s. Each button / refresh = 1 HTTP request.</p>
<div><button class="go" onclick="cmd('start')">High (patrol)</button><button class="go" onclick="cmd('grab')">Grab + High (patrol)</button>
<button class="stop" onclick="cmd('stop')">STOP</button><button onclick="refresh()">Refresh</button><label><input type="checkbox" id="live" onchange="live()"> Live</label></div>
<h2 id="head">-</h2><pre id="st"></pre>
<h2>Teach (robot still 1.5 s, both Vives)</h2>
<p class="note">Crest poses: car on the crest line, pressed against the wall / the field-side edge, facing along the bridge. Release: where the jaw opens.</p>
<div><button onclick="cmd('teach','uw')">Up crest wall</button><button onclick="cmd('teach','uf')">Up crest field</button><br>
<button onclick="cmd('teach','dw')">Down crest wall</button><button onclick="cmd('teach','df')">Down crest field</button><br>
<button onclick="cmd('teach','rel')">Release pose</button></div>
<script>let timer=null;
async function get(u){const r=await fetch(u,{cache:'no-store'});const t=await r.text();try{return JSON.parse(t)}catch(e){document.getElementById('st').textContent=t;return null}}
function f(x){return (x===null||x===undefined)?'-':(+x).toFixed(0)}
function show(j){if(!j)return;document.getElementById('head').textContent=j.mode+' | '+j.note;
let s='Last result: '+(j.result||'-')+'\nPlan: '+(j.plan_ok?('OK  bridge '+f(j.bridge_mm)+' mm, release axle '+f(j.rel_axle_mm)+' mm past the up crest, turn '+f(j.turn_deg)+' deg, k '+j.k):('NOT OK: '+j.plan_why));
s+='\nVive: '+(j.vive?'both OK':'NOT both')+'  s(C) '+f(j.s_mm)+' mm  lateral '+f(j.lat_mm)+' mm  s(axle) '+f(j.axle_mm)+' mm  heading '+f(j.hdg)+' deg';
s+='\nArmed (on the bridge): '+(j.armed?'yes':'no')+'   drive state '+j.drv+'   error '+f(j.err);
s+='\n\nPoses:\n'+j.poses.join('\n')+'\n\nEvents:\n'+j.ev.join('\n');document.getElementById('st').textContent=s}
async function refresh(){show(await get('/s3/hpatrol?j=1'))}
async function cmd(c,k){let u='/s3/hpatrol?c='+c;if(k)u+='&k='+k;show(await get(u))}
function live(){if(timer){clearInterval(timer);timer=null}if(document.getElementById('live').checked)timer=setInterval(refresh,1000)}
refresh();</script></body></html>)HP";

static void hpJsonStr(String& j, const char* s) {
  j += '"';
  for (const char* p = s; *p; ++p) { if (*p == '"' || *p == '\\') j += '\\'; if ((uint8_t)*p >= 32) j += *p; }
  j += '"';
}
static void hpSendStatus() {
  String j; j.reserve(2600);
  char b[200];
  snprintf(b, sizeof(b), "{\"mode\":\"%s\",\"busy\":%d,\"armed\":%d,\"vive\":%d,\"drv\":\"%s\",\"s_mm\":%.0f,\"lat_mm\":%.0f,\"axle_mm\":%.0f,\"hdg\":%.1f,\"err\":%.1f,",
           hpModeName(hpMode), highPatrolBusy() ? 1 : 0, hpArmed ? 1 : 0, hpViveOk ? 1 : 0, driveStateName(driveLinkStatus().state), hpSC, hpLat, hpSA, hpHdg, hpErr);
  j += b;
  j += "\"note\":"; hpJsonStr(j, hpNote); j += ",\"result\":"; hpJsonStr(j, hpResult);
  snprintf(b, sizeof(b), ",\"plan_ok\":%d,\"bridge_mm\":%.0f,\"rel_axle_mm\":%.0f,\"turn_deg\":%.1f,\"k\":%.2f,\"plan_why\":",
           hpPl.ok ? 1 : 0, hpPl.ok ? hpPl.Lp / hpPl.k : 0.0f, hpPl.ok ? hpPl.sRelA / hpPl.k : 0.0f, hpPl.turnDeg, hpPl.k);
  j += b; hpJsonStr(j, hpPl.why);
  j += ",\"early_mm\":130,\"turn_axle_mm\":"; j += hpPl.ok ? hpPl.sRelA / hpPl.k - HP_EARLY_TURN_MM : 0.0f;
  j += ",\"capture_mm\":60,\"release_lat_mm\":60,\"turn_tol_deg\":"; j += hpS.turnTolDeg;
  j += ",\"creep_tol_mm\":"; j += hpS.creepTolMm;
  j += ",\"reorients\":"; j += hpArrival.reorients;
  j += ",\"poses\":[";
  const HPat::Raw* P[5] = {&hpS.upW, &hpS.upF, &hpS.dnW, &hpS.dnF, &hpS.rel};
  const char* N[5] = {"up crest wall", "up crest field", "down crest wall", "down crest field", "release"};
  for (int i = 0; i < 5; i++) {
    const HPat::V2 c = HPat::mid(*P[i]);
    snprintf(b, sizeof(b), "%s%s: L(%.0f,%.0f) R(%.0f,%.0f) C(%.0f,%.0f) h %.1f", i ? "," : "", N[i], P[i]->lx, P[i]->ly, P[i]->rx, P[i]->ry, c.x, c.y, HPat::head(*P[i]) * 180 / PI);
    if (i) j += ','; hpJsonStr(j, b + (i ? 1 : 0));
  }
  j += "],\"ev\":[";
  const uint8_t first = hpEvN > HP_EV ? hpEvN - HP_EV : 0;
  for (uint8_t i = first; i < hpEvN; i++) { if (i != first) j += ','; hpJsonStr(j, hpEv[i % HP_EV]); }
  j += "]}";
  server.send(200, "application/json", j);
}
static void handleHighPatrol() {
  if (server.hasArg("c")) {
    const String c = server.arg("c");
    const bool allowed = motionAllowed();
    if (c == "start") highPatrolStart(false, allowed);
    else if (c == "grab") highPatrolStart(true, allowed);
    else if (c == "stop") { if (highPatrolBusy()) highPatrolStop("Stopped from the page"); else hpSetNote("Stopped"); }
    else if (c == "teach") hpTeach(server.arg("k"));
    hpSendStatus();
    return;
  }
  if (server.hasArg("j")) { hpSendStatus(); return; }
  server.send(200, "text/html", FPSTR(HP_PAGE));
}
