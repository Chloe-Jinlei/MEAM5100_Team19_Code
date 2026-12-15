// goal_score.h — S3 glue: drive to a low goal with the RIGHT Vive only and release the cube (2026-12-07).
// The navigation itself is goal_nav_core.h (plain C++, simulated in ../host_sim_goal/goal_sim.cpp).
//
// What this file does
//   - owns the drive session (AR/AC/AX/AK in drivelink.h, the same exclusive session cube auto uses)
//   - feeds the controller: right Vive (vive_s3.h), front ToF (from AK), gripper done flags
//   - runs the gripper: "jo" (open jaw, lift stays up) at the goal, "home" (lower + open) after backing off
//   - chain mode: start cube auto, wait for its DONE, then score
//   - teach: average the sensor 3 s (median) -> goal edges or the release pose (+ front ToF)
//   - config + goals in NVS namespace "goalnav"; run log in RAM (serial "glog", web /s3/goal/csv)
//
// Serial commands (type in the Serial Monitor, 115200, newline):
//   gs a | gs b | gs   score into goal A / B / the NEAREST goal (the robot already holds the cube, lift up)
//   ggs a | ggs b | ggs   auto grab first (cube auto), then score (nearest: picked where the grab ended)
//   gx                 stop
//   gp                 print config, goals and the last result
//   gt a | gt b        teach the release pose of goal A / B (robot standing in the ideal pose, cube held)
//   ge a 1 | ge a 2    teach edge 1 / 2 of goal A (hold the right Vive on the edge of the goal mouth)
//   gu a | gu b        forget the taught release pose
//   gsign 1 | gsign -1 | gsign learn | gsign fixed    turn sign / whether to learn it each run
//   glog               dump the last run as CSV
//   gdef               factory defaults (12-07 goal edges)
//   gav 0|1            obstacle avoidance off / on (12-08 PM, default on, not stored)
//   gbox 0|1           field outline from the 12-07 H: geofence + virtual walls off / on (default on)
//   gedge a|b x1 y1 x2 y2   set the goal-mouth edges (Vive units) without the web page
//   gstraight 0|1      facing the goal (+-30 deg): drive straight, no route / in-place turns (default on, not stored)
//   gblock 0|1         front blocked: 1 = stop 1 s -> back 150 mm straight -> re-plan (default); 0 = Goalv2 AVOID (not stored)
//   gobs 0|1           route around the bridge + bin stands (12-08 evening measurement), default on, not stored
//   gfar <cps>         low-goal approach speed while far from the goal (default 330, 0 = off), not stored
//   gspeed <cruise> [turn] [approach]   GOTO / turn / docking speeds in cps (stored)
// High goal (ramp-top bin, 2026-12-08; same "teach the pose, drive there, open the jaw" idea, both Vives needed).
// A / B = the pocket (end) the climb starts from: A = far / blue end, B = near / red start end (like the low goals).
//   htf a | htf b      teach the FOOT pose: robot in the pocket at the ramp foot, facing straight up the ramp
//   htt a | htt b      teach the TOP pose: rear wheels just over the crest, centred in the lane, facing along the ramp
//   htr a | htr b      teach the RELEASE pose: robot facing the bin where the jaw should open (cube held), + front ToF
//   hs a | hs b        go: beside the pocket -> along the end wall to the foot -> face up -> climb to the top ->
//                      plateau to the turn point -> face the bin -> short move -> open jaw -> back to the turn point
//   hgs a | hgs b      auto grab first, then the high goal
//   hu a | hu b        forget the high-goal poses of A / B          hp   print the high goals + the planned route
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "goal_nav_core.h"
#include "field_map.h"     // [AVOID 12-08] field outline (teammate H, 12-07 23:25) -> Vive units for the geofence / virtual walls
#include "high_plan.h"     // [HIGH 12-08] high-goal route in field mm through the same H
#include "field_obstacles.h" // [ROUTE 12-08] bridge + bin stands measured 12-08 evening -> planner obstacles
#include "drivelink.h"
#include "vive_s3.h"
#include "gripper_pca_s3.h"
#include "cube_auto.h"

#define GS_CFG_VERSION 2
#define GS_LOG_ROWS    900    // 10 rows/s -> 90 s (= run timeout)
#define GS_LOG_EVENTS  48
#define GS_TEACH_MS    3000
#define GS_CFG_REV     3      // [AVOID 12-08] NVS patch level inside the same version (keeps taught poses)
static bool gsAvoidOn = true; // serial "gav 0|1" (not stored)
static bool gsObsOn = true;   // [ROUTE 12-08] serial "gobs 0|1": route around the bridge / bin stands (not stored)
static bool gsStraightOn = true;  // [STRAIGHT 12-08] serial "gstraight 0|1" (not stored)
static bool gsBlockSimple = true; 
static bool gsGoalFirst = true;   // [GOALFIRST 12-08] serial "gfirst 0|1": in front of the goal -> straight in (not stored) // [BLOCK 12-08] serial "gblock 0|1": 0 = Goalv2 AVOID, 1 = stop + straight back (not stored)
static float gsFarCps = 330;  // [SPEED 12-08] serial "gfar <cps>": low-goal approach speed while far from the goal (0 = off)
static bool gsBoxOn = true;   // serial "gbox 0|1": field outline from the 12-07 H (geofence + virtual walls)

enum class GsMode : uint8_t { Idle, WaitGrab, Handshake, Run, Teach };
enum class GsTeach : uint8_t { Pose, Edge1, Edge2, HiFoot, HiRel, HiTop };

static GoalNav::Config     gsCfg;
static GoalNav::Controller gsCtl;
static Preferences         gsPrefs;
static GoalNav::HighGoal   gsHi[2];          // [HIGH 12-08] taught high-goal poses, NVS "highgoal" (Config untouched)
static bool                gsHigh = false;   // the current / last run is a high-goal run
static GsMode   gsMode = GsMode::Idle;
static int      gsGoal = 0;
static bool     gsAuto = false;              // goal picked automatically (nearest)
static float    gsDistA = -1, gsDistB = -1;  // mm from the robot to each goal centre at the last pick
// last right-Vive samples, always collected (nearest-goal pick)
static uint16_t gsRingX[16], gsRingY[16];
static uint32_t gsRingT[16], gsRingLastVive = 0;
static uint8_t  gsRingN = 0, gsRingI = 0;
static const char *gsNote = "Idle";
static char     gsResult[256] = "No run yet";
static uint32_t gsSince = 0, gsLastVive = 0, gsRunStart = 0, gsLastRow = 0, gsHandshakeTry = 0, gsRetryAt = 0;
static int      gsTries = 0;
static bool     gsAfterHandshakeTeach = false;
static GoalNav::State gsLastState = GoalNav::State::Idle;
// teach
static GsTeach  gsTeachKind = GsTeach::Pose;
static int      gsTeachGoal = 0;
static bool     gsTeachSession = false;
static uint16_t gsTx[220], gsTy[220];
static int      gsTn = 0;
static uint16_t gsLx[220], gsLy[220];
static int      gsLn = 0;
static uint16_t gsTof[80];
static int      gsTofN = 0;

// ---------- run log ----------
struct GsRow {
  uint32_t ms;
  uint8_t  st, flags;            // flags: 1 vive ok, 2 heading, 4 sign learned, 8 sign flipped, 16 left ok, 32 dual heading on
  int8_t   sign;
  uint8_t  ack;
  uint16_t sx, sy, lx, ly, cx, cy, front;
  int16_t  th10, err10, dist, along, lat, psi10, L, R;
  uint16_t rf, rm;               // [AVOID 12-08] right-front / right-middle ToF
};
struct GsEvent { uint32_t ms; uint8_t st; char note[60]; };
static GsRow   gsRows[GS_LOG_ROWS];
static GsEvent gsEvents[GS_LOG_EVENTS];
static uint32_t gsRowN = 0, gsEvN = 0;

static void gsEvent(const char *note) {
  GsEvent &e = gsEvents[gsEvN % GS_LOG_EVENTS];
  e.ms = millis() - gsRunStart; e.st = (uint8_t)gsCtl.state();
  strlcpy(e.note, note ? note : "", sizeof(e.note));
  gsEvN++;
  Serial.printf("[Goal] %s | %s\n", GoalNav::stateName(gsCtl.state()), note ? note : "");
}

static int16_t gsI16(float v) { return (int16_t)constrain(lroundf(v), -32000, 32000); }

static GoalNav::Vec gsOutPt(GoalNav::Vec p);          // [MM 12-08 night] controller -> raw units (below)
static float gsOutThDeg(GoalNav::Vec p, float thDeg);
static void gsPushRow(const ViveState &v) {
  GsRow &r = gsRows[gsRowN % GS_LOG_ROWS];
  const GoalNav::Vec c = gsOutPt(gsCtl.centre());
  r.ms = millis() - gsRunStart; r.st = (uint8_t)gsCtl.state();
  r.flags = (v.rok ? 1 : 0) | (gsCtl.haveHeading() ? 2 : 0) | (gsCtl.turnSignLearned() ? 4 : 0) | (gsCtl.turnSignFlipped() ? 8 : 0) |
            ((v.dual && v.lok) ? 16 : 0) | (gsCtl.dualOn() ? 32 : 0);
  r.sign = (int8_t)gsCtl.turnSign(); r.ack = cubeDriveAck.status;
  r.sx = v.rx; r.sy = v.ry; r.lx = v.dual ? v.lx : 0; r.ly = v.dual ? v.ly : 0; r.cx = (uint16_t)constrain(lroundf(c.x), 0, 65535); r.cy = (uint16_t)constrain(lroundf(c.y), 0, 65535);
  r.front = cubeDriveAck.frontMm; r.rf = cubeDriveAck.rfMm; r.rm = cubeDriveAck.rmMm;
  r.th10 = gsI16(gsOutThDeg(gsCtl.centre(), gsCtl.headingDeg()) * 10); r.err10 = gsI16(gsCtl.errDeg() * 10); r.dist = gsI16(gsCtl.distMm());
  r.along = gsI16(gsCtl.alongMm()); r.lat = gsI16(gsCtl.cubeLatMm()); r.psi10 = gsI16(gsCtl.psiDeg() * 10);
  r.L = gsCtl.cmdLeft(); r.R = gsCtl.cmdRight();
  gsRowN++;
}

// Teammate floor homography (2026-12-07 23:25, 7 296-point session): field mm <-> raw Vive units.
static void gsFieldH(FieldMap::Lens &lens, FieldMap::Homography &H) {
  lens = FieldMap::Lens();
  const double h[9] = {0.001857, 1.691063, 0.840271, -1.598946, 0.000085, 1.534461, -0.010827, 0.008642, 1.0};
  for (int i = 0; i < 9; i++) H.h[i] = h[i];
  H.ok = true;
}
// [MM 12-08 night] Low-goal runs work in FIELD MM: every Vive reading goes through the 12-07 H before the controller
// sees it. Raw Vive units are not square (x and y scale differ, and change across the field), so a heading taken
// from (R - L) in raw units was off by 12 deg median / 25 deg max on the 12-08 runs. Teach data, goal edges, field box
// and obstacles stay stored in raw units and are converted when a run starts. Pages / logs get raw units back.
// High goal stays raw (high_plan.h already handles it). Serial "gmm 0|1" (not stored).
static bool gsMmOn = true;
static bool gsReturnOnly = false;
static GoalNav::Vec gsReturnR, gsReturnL;
static bool gsMmRun = false;   // the current / last run is in mm
static GoalNav::Vec gsRawToMm(float x, float y) {
  FieldMap::Lens l; FieldMap::Homography H; gsFieldH(l, H); FieldMap::Pt p;
  if (x <= 0 || y <= 0 || !FieldMap::rawToField(l, H, x, y, p)) return GoalNav::mk(0, 0);
  return GoalNav::mk(p.u, p.v);
}
static GoalNav::Vec gsRawToMm(GoalNav::Vec r) { return gsRawToMm(r.x, r.y); }
static GoalNav::Vec gsMmToRaw(GoalNav::Vec m) {
  FieldMap::Lens l; FieldMap::Homography H; gsFieldH(l, H); float x = 0, y = 0;
  FieldMap::fieldToRaw(l, H, FieldMap::pt(m.x, m.y), x, y);
  return GoalNav::mk(x, y);
}
static GoalNav::Vec gsOutPt(GoalNav::Vec p) { return gsMmRun ? gsMmToRaw(p) : p; }   // controller -> raw (pages)
static float gsOutThDeg(GoalNav::Vec p, float thDeg) {
  if (!gsMmRun) return thDeg;
  const float t = thDeg * GoalNav::D2R;
  const GoalNav::Vec a = gsMmToRaw(p), b = gsMmToRaw(GoalNav::add(p, GoalNav::mk(100.0f * cosf(t), 100.0f * sinf(t))));
  return GoalNav::ang(GoalNav::sub(b, a)) * GoalNav::R2D;
}
// stored raw config -> the same config in field mm
static GoalNav::Config gsCfgToMm(const GoalNav::Config &c) {
  GoalNav::Config m = c;
  m.unitsPerMm = 1.0f;
  for (int i = 0; i < 2; i++) {
    GoalNav::Goal &g = m.goals[i];
    g.e1 = gsRawToMm(g.e1); g.e2 = gsRawToMm(g.e2);
    if (g.taught) g.teachS = gsRawToMm(g.teachS);
    if (g.taughtDual) {
      const GoalNav::Vec d = GoalNav::mk(50.0f * cosf(g.teachDualAng), 50.0f * sinf(g.teachDualAng));
      const GoalNav::Vec R = gsRawToMm(GoalNav::add(g.teachC, d)), L = gsRawToMm(GoalNav::sub(g.teachC, d));
      g.teachC = gsRawToMm(g.teachC);
      g.teachDualAng = GoalNav::ang(GoalNav::sub(R, L));
    }
  }
  // dual offset again in the mm frame: from the dual-taught goal(s), else the sensor-geometry default
  float off[2]; int n = 0;
  for (int i = 0; i < 2; i++) {
    const GoalNav::Goal &g = m.goals[i]; float o = 0;
    if (g.taught && g.taughtDual && GoalNav::Controller::calibrateDualOffsetFromTeach(m, i, g.teachDualAng, o)) off[n++] = o;
  }
  if (n == 2) m.dualOffsetDeg = atan2f(sinf(off[0] * GoalNav::D2R) + sinf(off[1] * GoalNav::D2R),
                                       cosf(off[0] * GoalNav::D2R) + cosf(off[1] * GoalNav::D2R)) * GoalNav::R2D;
  else if (n == 1) m.dualOffsetDeg = off[0];
  else m.dualOffsetDeg = GoalNav::Config().dualOffsetDeg;
  return m;
}
static GoalNav::Config gsRunCfg;   // the config of the current run (mm or raw)

// [HIGH 12-08] the route of high goal gi from its three taught poses
static HighPlan::Plan hgPlan(int gi) {
  FieldMap::Lens lens; FieldMap::Homography H; gsFieldH(lens, H);
  GoalNav::HighCfg hc; hc.axleToCMm = 115.0f;
  return HighPlan::make(lens, H, FieldMap::Car(), gsHi[gi], hc);
}

// [AVOID 12-08] obstacle avoidance / geofence / ToF docking settings for this firmware (C = Vive midpoint).
static void gsApplyAvoid() {
  gsCtl.av = GoalNav::AvoidCfg();
  gsCtl.av.enabled = gsAvoidOn;
  gsCtl.av.noseFromCMm = 33.0f;          // CAD: nose 148 - Vive midpoint 115 (mm ahead of the axle)
  gsCtl.av.halfWidthMm = 123.0f;
  gsCtl.hc = GoalNav::HighCfg();         // [HIGH 12-08]
  gsCtl.hc.axleToCMm = 115.0f;           // CAD: Vive midpoint 114.9 mm ahead of the axle
  gsCtl.clearFieldBox();
  gsMmRun = gsMmOn && !gsHigh;
  if (gsBoxOn && gsMmRun) {
    const GoalNav::Vec box[4] = {GoalNav::mk(0, 0), GoalNav::mk(FieldMap::FIELD_W, 0),
                                 GoalNav::mk(FieldMap::FIELD_W, FieldMap::FIELD_L), GoalNav::mk(0, FieldMap::FIELD_L)};
    gsCtl.setFieldBox(box);
  } else if (gsBoxOn) {
    // field corners through the teammate's floor H (2026-12-07 23:25, 7 296-point session). The base station moves
    // 5-10 cm between sessions: the geofence margin (250 mm) and virtual-wall trigger (130 mm) are sized for that.
    FieldMap::Lens lens; FieldMap::Homography H; gsFieldH(lens, H);
    const FieldMap::Pt fc[4] = {FieldMap::pt(0, 0), FieldMap::pt(FieldMap::FIELD_W, 0),
                                FieldMap::pt(FieldMap::FIELD_W, FieldMap::FIELD_L), FieldMap::pt(0, FieldMap::FIELD_L)};
    GoalNav::Vec box[4]; bool ok = true;
    for (int i = 0; i < 4; i++) { float x, y; ok = ok && FieldMap::fieldToRaw(lens, H, fc[i], x, y); box[i] = GoalNav::mk(x, y); }
    if (ok) gsCtl.setFieldBox(box);
  }
  // [ROUTE 12-08] plan around the bridge and the two bin stands; shift the low-goal release pose off the bridge side
  gsCtl.pc = GoalNav::PlanCfg();
  gsCtl.pc.farCps = gsFarCps;
  gsCtl.pc.straightOn = gsStraightOn;
  gsCtl.pc.simpleBlock = gsBlockSimple;
  gsCtl.pc.goalFirst = gsGoalFirst;
  if (gsMmRun) gsCtl.pc.kRaw = 1.0f;
  gsCtl.clearObstacles();
  if (gsObsOn) {
    FieldMap::Lens lens; FieldMap::Homography H; gsFieldH(lens, H);
    GoalNav::Obstacle ob[3];
    const int n = gsMmRun ? FieldObs::mmObstacles(lens, H, FieldObs::Measured(), ob) : FieldObs::rawObstacles(lens, H, FieldObs::Measured(), ob);
    if (n > 0) gsCtl.setObstacles(ob, n);
  }
}

static uint32_t gsRunId = 0;  // [FEED 12-08] +1 per run, so the PC recorder knows a new log started
static void gsLogClear() { gsRowN = 0; gsEvN = 0; gsRunStart = millis(); gsRunId++; }

// ---------- config ----------
static void gsDefaults(GoalNav::Config &c) {
  c = GoalNav::Config();
  // 2026-12-07 recording (session_2026-12-07_215744_lowgoal): right Vive held on the goal-mouth edges
  c.goals[0].e1 = GoalNav::mk(1612, 3815); c.goals[0].e2 = GoalNav::mk(1623, 4044);   // goal A (x ~1620 end)
  c.goals[1].e1 = GoalNav::mk(6037, 3794); c.goals[1].e2 = GoalNav::mk(6043, 4084);   // goal B (x ~6040 end)
  // [AVOID 12-08] the controller centre C is the Vive MIDPOINT, ~115 mm ahead of the axle and only ~33 mm behind
  // the nose (CAD). The old 210 mm "release distance" therefore parked the nose ~240 mm short of the real wall (the
  // edge recording sits ~60 mm in front of it through the 12-07 H) -> the 12-08 photo. Untaught runs now dock on the
  // front ToF (Controller::av.dockTofMm); releaseMm 0 is only the Vive stop when the ToF is silent.
  c.releaseMm = 0.0f;
  c.cubeAheadMm = 30.0f;     // C -> held cube (axle 145 - midpoint 115)
  c.tofStopMm = 0;           // 0 = use av.dockTofMm (12 mm nose clearance); a taught ToF overrides
}
// [AVOID 12-08] patch a stored v2 config without losing taught poses: only fields still at the old defaults change.
static bool gsPatchRev3(GoalNav::Config &c) {
  bool ch = false;
  if (fabsf(c.releaseMm - 210.0f) < 0.5f) { c.releaseMm = 0.0f; ch = true; }
  if (fabsf(c.cubeAheadMm - 230.0f) < 0.5f) { c.cubeAheadMm = 30.0f; ch = true; }
  return ch;
}
static uint32_t gsVersionKey() { return ((uint32_t)GS_CFG_VERSION << 16) | (uint32_t)sizeof(GoalNav::Config); }
static void gsSave();
static void gsLoad() {
  gsDefaults(gsCfg);
  if (!gsPrefs.begin("goalnav", true)) return;   // namespace not created yet -> defaults
  bool loaded = false; uint32_t rev = 0;
  if (gsPrefs.getUInt("ver", 0) == gsVersionKey() && gsPrefs.getBytesLength("cfg") == sizeof(GoalNav::Config)) {
    gsPrefs.getBytes("cfg", &gsCfg, sizeof(gsCfg));
    loaded = true; rev = gsPrefs.getUInt("rev", 0);
  }
  gsPrefs.end();
  if (loaded && rev < GS_CFG_REV) {
    const bool ch = gsPatchRev3(gsCfg);
    gsSave();
    Serial.printf("[Goal] NVS config patched to rev %d%s (taught poses kept)\n", GS_CFG_REV, ch ? ": release 210->0, cube ahead 230->30" : "");
  }
}
static void gsSave() {
  if (!gsPrefs.begin("goalnav", false)) { Serial.println("[Goal] NVS open failed"); return; }
  gsPrefs.putUInt("ver", gsVersionKey());
  gsPrefs.putUInt("rev", GS_CFG_REV);
  gsPrefs.putBytes("cfg", &gsCfg, sizeof(gsCfg));
  gsPrefs.end();
}

// [HIGH 12-08] high-goal poses: own namespace, so the low-goal Config / teach in "goalnav" never changes.
static void hgLoad() {
  gsHi[0] = GoalNav::HighGoal(); gsHi[1] = GoalNav::HighGoal();
  if (!gsPrefs.begin("highgoal", true)) return;
  if (gsPrefs.getUInt("ver", 0) == (uint32_t)sizeof(gsHi) && gsPrefs.getBytesLength("hg") == sizeof(gsHi)) gsPrefs.getBytes("hg", gsHi, sizeof(gsHi));
  gsPrefs.end();
}
static void hgSave() {
  if (!gsPrefs.begin("highgoal", false)) { Serial.println("[Goal] NVS open failed (highgoal)"); return; }
  gsPrefs.putUInt("ver", (uint32_t)sizeof(gsHi));
  gsPrefs.putBytes("hg", gsHi, sizeof(gsHi));
  gsPrefs.end();
}
static const char *hgWhyNot(int gi) {
  if (gi < 0 || gi > 1) return "High goal: pick A or B";
  if (!gsHi[gi].footOk) return gi ? "High goal B: foot pose not taught (htf b)" : "High goal A: foot pose not taught (htf a)";
  if (!gsHi[gi].topOk) return gi ? "High goal B: top pose not taught (htt b)" : "High goal A: top pose not taught (htt a)";
  if (!gsHi[gi].relOk) return gi ? "High goal B: release pose not taught (htr b)" : "High goal A: release pose not taught (htr a)";
  static HighPlan::Plan pl; pl = hgPlan(gi);
  if (!pl.ok) return pl.why;
  return nullptr;
}

// ---------- state ----------
static bool goalScoreActive() { return gsMode == GsMode::Handshake || gsMode == GsMode::Run || gsMode == GsMode::Teach; }
static bool goalScoreBusy() { return gsMode != GsMode::Idle; }
static const char *gsModeName() {
  switch (gsMode) {
    case GsMode::WaitGrab:  return "WAIT_GRAB";
    case GsMode::Handshake: return "HANDSHAKE";
    case GsMode::Run:       return GoalNav::stateName(gsCtl.state());
    case GsMode::Teach:     return "TEACH";
    default:                return gsCtl.state() == GoalNav::State::Done ? "DONE" :
                                   gsCtl.state() == GoalNav::State::Fault ? "FAULT" : "IDLE";
  }
}
static void gsSetMode(GsMode m, const char *note) { gsMode = m; gsSince = millis(); gsNote = note; gsEvent(note); }

static void gsFinishSign() {
  // keep what the run learned: the next run starts with the right sign & L/R sensor order immediately
  bool changed = false;
  if (gsCtl.turnSignLearned() && gsCtl.turnSign() != gsCfg.turnSign) {
    gsCfg.turnSign = gsCtl.turnSign();
    changed = true;
    Serial.printf("[Goal] turn sign learned: %+d (saved)\n", gsCfg.turnSign);
  }
  if ((gsCtl.mountFlips() & 1) != 0) {
    gsCfg.swapLR = !gsCfg.swapLR;
    changed = true;
    Serial.printf("[Goal] L/R Vive swap auto-detected -> swapLR=%d (saved)\n", gsCfg.swapLR ? 1 : 0);
  }
  if (changed) gsSave();
}

static void goalScoreStop(const char *why, bool fault = false) {
  if (gsMode == GsMode::WaitGrab && cubeAutoActive()) cubeAutoStop("Stopped from the goal page");
  if (gsMode == GsMode::Handshake || gsMode == GsMode::Run || (gsMode == GsMode::Teach && gsTeachSession)) cubeDriveCancel();
  if (gsCtl.active()) { gsCtl.stop(); if (fault) gsCtl.fail(why); }
  gsFinishSign();
  snprintf(gsResult, sizeof(gsResult), "%s: %s", fault ? "FAULT" : "STOPPED", why);
  gsMode = GsMode::Idle; gsNote = why; gsEvent(why);
}

static const char *gsCanDrive(bool allowed) {
  const auto d = driveLinkStatus();
  if (!allowed) return "Motion not allowed (SP 0 / no Top Hat)";
  if (!d.alive || !d.heard) return "No two-way drive link";
  if (cubeAutoActive()) return "Cube auto is running";
  if (!gripperGetStatus().pcaOK) return "PCA9685 unavailable";
  return nullptr;
}
static bool gsViveFresh() {
  const ViveState v = readVive();
  return (v.rok || (v.dual && v.lok)) && v.updatedAt && millis() - v.updatedAt < 500;
}

static void gsBeginHandshake(const char *why) {
  cubeDriveStart(esp_random() | 1U);
  gsHandshakeTry = millis();
  gsSetMode(GsMode::Handshake, why);
}

static uint16_t gsMedian(uint16_t *a, int n);
static void gsRingUpdate() {
  const ViveState v = readVive();
  const bool hasDual = v.dual && v.lok && v.rok;
  if ((!v.rok && !(v.dual && v.lok)) || v.updatedAt == gsRingLastVive) return;
  gsRingLastVive = v.updatedAt;
  const uint16_t px = hasDual ? (uint16_t)((v.lx + v.rx) / 2) : (v.rok ? v.rx : v.lx);
  const uint16_t py = hasDual ? (uint16_t)((v.ly + v.ry) / 2) : (v.rok ? v.ry : v.ly);
  gsRingX[gsRingI] = px; gsRingY[gsRingI] = py; gsRingT[gsRingI] = millis();
  gsRingI = (gsRingI + 1) % 16; if (gsRingN < 16) gsRingN++;
}
// Nearest goal from the median of the right-Vive samples of the last 0.6 s. -1 = not enough samples.
// The sensor sits ~92 mm from the robot centre: far below the ~3.6 m between the goals, so it does not matter here.
static int gsPickNearest() {
  // Only A is calibrated for today's cross-field route.
  gsDistA = gsDistB = -1; return 0;
}

// Score into goal gi (0 = A, 1 = B, -1 = nearest). The robot must already hold the cube with the lift up.
// high = true: the ramp-top bin of side gi (taught foot + release poses), never "nearest".
static bool goalScoreStart(int gi, bool allowed, bool high = false) {
  if (goalScoreBusy()) { gsNote = "Already running"; return false; }
  if (const char *why = gsCanDrive(allowed)) { gsNote = why; return false; }
  if (!gsViveFresh()) { gsNote = "Right Vive not seen"; return false; }
  if (high) {
    if (const char *why = hgWhyNot(gi)) { gsNote = why; return false; }
    gsHigh = true; gsAuto = false; gsGoal = gi; gsTries = 0; gsRetryAt = 0; gsAfterHandshakeTeach = false;
    gsLogClear();
    gsBeginHandshake(gi ? "High goal B: requesting drive control" : "High goal A: requesting drive control");
    return true;
  }
  gsReturnOnly = false;
  gsHigh = false;
  gsAuto = gi < 0;
  if (gsAuto && (gi = gsPickNearest()) < 0) { gsNote = "Nearest goal: not enough Vive readings"; return false; }
  gsGoal = gi; gsTries = 0; gsRetryAt = 0; gsAfterHandshakeTeach = false;
  gsLogClear();
  if (gsAuto) {
    static char why[80];
    snprintf(why, sizeof(why), "Selected goal %c (distance telemetry %.0f / %.0f): requesting drive control", gi ? 'B' : 'A', gsDistA, gsDistB);
    gsBeginHandshake(why);
  } else gsBeginHandshake(gi ? "Goal B: requesting drive control" : "Goal A: requesting drive control");
  return true;
}

static bool goalReturnStart(GoalNav::Vec R, GoalNav::Vec L, bool allowed) {
  if (!goalScoreStart(0, allowed)) return false;
  gsReturnR = R; gsReturnL = L; gsReturnOnly = true;
  return true;
}

// Auto grab (cube_auto.h) first, then score.
static bool goalScoreChain(int gi, bool allowed, bool high = false) {
  if (goalScoreBusy()) { gsNote = "Already running"; return false; }
  if (const char *why = gsCanDrive(allowed)) { gsNote = why; return false; }
  if (!gsViveFresh()) { gsNote = "Right Vive not seen"; return false; }
  if (high) { if (const char *why = hgWhyNot(gi)) { gsNote = why; return false; } }
  gsReturnOnly = false;
  gsHigh = high;
  gsAuto = !high && gi < 0; gsDistA = gsDistB = -1;
  gsGoal = gsAuto ? 0 : gi; gsTries = 0; gsRetryAt = 0; gsAfterHandshakeTeach = false;
  gsLogClear();
  cubeAutoCommand("start", allowed);
  if (!cubeAutoActive()) { gsNote = "Cube auto did not start (see /s3/auto)"; return false; }
  gsSetMode(GsMode::WaitGrab, high ? "Auto grab running, then the high goal" : "Auto grab running, then the goal");
  return true;
}

// Teach: Pose = release pose of goal gi (+ front ToF through a short drive session); Edge1/2 = goal-mouth edge.
static bool goalScoreTeach(int gi, GsTeach kind, bool allowed) {
  if (goalScoreBusy()) { gsNote = "Busy"; return false; }
  if (!gsViveFresh()) { gsNote = "Vive not seen"; return false; }
  gsTeachGoal = gi; gsTeachKind = kind; gsTn = 0; gsLn = 0; gsTofN = 0; gsTeachSession = false; gsTries = 0; gsRetryAt = 0;
  if ((kind == GsTeach::Pose || kind == GsTeach::HiRel) && !gsCanDrive(allowed) && driveLinkStatus().state == 0) {
    gsAfterHandshakeTeach = true;           // a 0,0 drive session only to read the front ToF
    gsBeginHandshake("Teach: requesting the ToF reading");
  } else {
    gsSetMode(GsMode::Teach, kind == GsTeach::Edge1 || kind == GsTeach::Edge2 ? "Teach edge: hold still 3 s" :
                             kind == GsTeach::HiFoot ? "Teach high-goal foot: hold still 3 s" :
                             kind == GsTeach::HiTop ? "Teach high-goal top: hold still 3 s" : "Teach pose (no ToF): hold still 3 s");
  }
  return true;
}

static uint16_t gsMedian(uint16_t *a, int n) {
  for (int i = 1; i < n; i++) { const uint16_t k = a[i]; int j = i - 1; while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; } a[j + 1] = k; }
  return n ? a[n / 2] : 0;
}

static void gsTeachFinish() {
  if (gsTeachSession) cubeDriveCancel();
  if (gsTn < 20) { snprintf(gsResult, sizeof(gsResult), "Teach failed: only %d right-Vive samples", gsTn); gsMode = GsMode::Idle; gsNote = "Teach failed"; gsEvent(gsResult); return; }
  const float mx = gsMedian(gsTx, gsTn), my = gsMedian(gsTy, gsTn);
  GoalNav::Goal &g = gsCfg.goals[gsTeachGoal];
  const char gname = gsTeachGoal ? 'B' : 'A';
  if (gsTeachKind == GsTeach::HiFoot || gsTeachKind == GsTeach::HiRel || gsTeachKind == GsTeach::HiTop) {   // [HIGH 12-08] dual poses only
    const char *what = gsTeachKind == GsTeach::HiFoot ? "FOOT" : gsTeachKind == GsTeach::HiTop ? "TOP" : "RELEASE";
    bool ok = gsLn >= 15;
    GoalNav::Vec C, rv, R, L;
    if (ok) {
      const float mlx = gsMedian(gsLx, gsLn), mly = gsMedian(gsLy, gsLn);
      R = gsCfg.swapLR ? GoalNav::mk(mlx, mly) : GoalNav::mk(mx, my);   // physical right / left sensor
      L = gsCfg.swapLR ? GoalNav::mk(mx, my) : GoalNav::mk(mlx, mly);
      rv = GoalNav::sub(R, L);
      const float sep = GoalNav::norm(rv);
      ok = sep >= 90.0f && sep <= 480.0f;
      C = GoalNav::mk(0.5f * (mx + mlx), 0.5f * (my + mly));
    }
    if (!ok) {
      snprintf(gsResult, sizeof(gsResult), "High-goal teach failed: both Vives needed (left %d samples)", gsLn);
    } else {
      GoalNav::HighGoal &h = gsHi[gsTeachGoal];
      if (gsTeachKind == GsTeach::HiFoot) { h.footC = C; h.footAng = GoalNav::ang(rv); h.footR = R; h.footL = L; h.footOk = true; }
      else if (gsTeachKind == GsTeach::HiTop) { h.topC = C; h.topAng = GoalNav::ang(rv); h.topR = R; h.topL = L; h.topOk = true; }
      else { h.relC = C; h.relAng = GoalNav::ang(rv); h.relR = R; h.relL = L; h.relTofMm = gsTofN >= 5 ? gsMedian(gsTof, gsTofN) : 0; h.relOk = true; }
      hgSave();
      const HighPlan::Plan pl = hgPlan(gsTeachGoal);
      char tail[140];
      if (!h.footOk || !h.topOk || !h.relOk) snprintf(tail, sizeof(tail), "still to teach:%s%s%s", h.footOk ? "" : " foot", h.topOk ? "" : " top", h.relOk ? "" : " release");
      else if (!pl.ok) snprintf(tail, sizeof(tail), "ROUTE NOT OK: %s", pl.why);
      else snprintf(tail, sizeof(tail), "route OK: foot (%.0f,%.0f) mm, plateau x%.3f, %s", pl.foot.P.u, pl.foot.P.v, pl.rel.kappa,
                    pl.route.turn ? "turn to the bin on the plateau" : "release straight ahead");
      snprintf(gsResult, sizeof(gsResult), "Taught high goal %c %s: C=(%.0f,%.0f)%s | %s", gname, what, C.x, C.y,
               gsTeachKind == GsTeach::HiRel ? (h.relTofMm ? " ToF on" : " ToF none") : "", tail);
    }
    gsMode = GsMode::Idle; gsNote = ok ? "High-goal teach saved" : "High-goal teach failed"; gsEvent(gsResult);
    return;
  }
  if (gsTeachKind == GsTeach::Pose) {
    g.teachS = GoalNav::mk(mx, my); g.taught = true;
    g.teachTofMm = gsTofN >= 5 ? gsMedian(gsTof, gsTofN) : 0;
    g.taughtDual = false;
    if (gsLn >= 15) {
      const float mlx = gsMedian(gsLx, gsLn), mly = gsMedian(gsLy, gsLn);
      const GoalNav::Vec rv = gsCfg.swapLR ? GoalNav::mk(mlx - mx, mly - my) : GoalNav::mk(mx - mlx, my - mly);
      const float sep = GoalNav::norm(rv);
      if (sep >= 90.0f && sep <= 480.0f) {
        g.teachC = GoalNav::mk(0.5f * (mx + mlx), 0.5f * (my + mly));
        g.teachDualAng = GoalNav::ang(rv);
        g.taughtDual = true;
        float calOff = gsCfg.dualOffsetDeg;
        if (GoalNav::Controller::calibrateDualOffsetFromTeach(gsCfg, gsTeachGoal, g.teachDualAng, calOff)) {
          // If the other goal was also dual-taught, blend both wall references; otherwise adopt directly
          const GoalNav::Goal &other = gsCfg.goals[1 - gsTeachGoal];
          float otherOff = calOff;
          if (other.taught && other.taughtDual &&
              GoalNav::Controller::calibrateDualOffsetFromTeach(gsCfg, 1 - gsTeachGoal, other.teachDualAng, otherOff)) {
            const float a1 = calOff * GoalNav::D2R, a2 = otherOff * GoalNav::D2R;
            gsCfg.dualOffsetDeg = atan2f(sinf(a1) + sinf(a2), cosf(a1) + cosf(a2)) * GoalNav::R2D;
          } else {
            gsCfg.dualOffsetDeg = calOff;
          }
        }
      }
    }
    float along = 0, lat = 0;
    GoalNav::Controller::teachNumbers(gsCfg, gsTeachGoal, g.teachS, along, lat);
    if (g.taughtDual) {
      snprintf(gsResult, sizeof(gsResult), "Taught goal %c (DUAL): C=(%.0f,%.0f) %.0f mm from wall, %.0f mm lat, dualOff=%.1f deg, ToF %d mm",
               gname, g.teachC.x, g.teachC.y, along, lat, gsCfg.dualOffsetDeg, g.teachTofMm);
    } else {
      snprintf(gsResult, sizeof(gsResult), "Taught goal %c (1-Vive): S=(%.0f,%.0f) %.0f mm from wall, %.0f mm lat, ToF %d mm",
               gname, mx, my, along, lat, g.teachTofMm);
    }
  } else {
    (gsTeachKind == GsTeach::Edge1 ? g.e1 : g.e2) = GoalNav::mk(mx, my);
    snprintf(gsResult, sizeof(gsResult), "Taught goal %c edge %d: (%.0f,%.0f) from %d samples", gname,
             gsTeachKind == GsTeach::Edge1 ? 1 : 2, mx, my, gsTn);
  }
  gsSave();
  gsMode = GsMode::Idle; gsNote = "Teach saved"; gsEvent(gsResult);
}

static void gsGrip(GoalNav::Grip g) {
  if (g == GoalNav::Grip::OpenJaw) gripperHandleWebCmd("jo", true);
  else if (g == GoalNav::Grip::Home) gripperHandleWebCmd("home", true);
}

// ---------- loop ----------
static void goalScoreUpdate(bool allowed) {
  gsRingUpdate();
  const uint32_t now = millis();
  const auto d = driveLinkStatus();

  if (gsMode == GsMode::WaitGrab) {
    if (cubeAutoActive()) return;
    if (caState != CubeAutoState::Done) { goalScoreStop("Auto grab did not finish", true); return; }
    if (now - caSince < 700) return;       // the drive needs 300 ms of standstill before a new session
    if (!allowed || !d.alive || !d.heard) { goalScoreStop("Permission or drive link lost", true); return; }
    if (gsAuto) {                          // pick the goal where the grab ended (robot standing still)
      const int gi = gsPickNearest();
      if (gi < 0) { if (now - caSince > 2500) goalScoreStop("Nearest goal: Vive not seen after the grab", true); return; }
      gsGoal = gi;
      static char why[80];
      snprintf(why, sizeof(why), "Grabbed. Selected goal %c (distance telemetry %.0f / %.0f)", gi ? 'B' : 'A', gsDistA, gsDistB);
      gsBeginHandshake(why);
      return;
    }
    gsBeginHandshake("Grabbed: requesting drive control for the goal");
    return;
  }

  if (gsMode == GsMode::Handshake) {
    if (!allowed || !d.alive || !d.heard) { goalScoreStop("Permission or drive link lost", true); return; }
    if (gsRetryAt) {                                   // waiting to retry a rejected request
      if (now >= gsRetryAt) { gsRetryAt = 0; cubeDriveStart(esp_random() | 1U); gsHandshakeTry = now; }
      return;
    }
    cubeDriveCommand(0, 0);
    if (cubeDriveAck.token == cubeDriveToken && cubeDriveAck.status == 1 && now - cubeDriveAck.at < 200) {
      if (gsAfterHandshakeTeach) {
        gsAfterHandshakeTeach = false; gsTeachSession = true;
        gsSetMode(GsMode::Teach, "Teach pose: hold still 3 s");
        return;
      }
      const bool straightA = !gsHigh && !gsReturnOnly && gsGoal == 0;
      if (straightA || gsReturnOnly) {
        gsMmRun = false; // Raw waypoint/return mode does not prepare the old map or geofence.
        gsCtl.clearObstacles(); gsCtl.clearFieldBox();
      } else gsApplyAvoid();
      if (gsHigh) {
        const HighPlan::Plan pl = hgPlan(gsGoal);
        if (!pl.ok) { goalScoreStop(pl.why, true); return; }
        if (!gsCtl.startHigh(gsCfg, gsHi[gsGoal], pl.route, now)) { goalScoreStop(gsCtl.note(), true); return; }
      } else {
        gsRunCfg = gsMmRun ? gsCfgToMm(gsCfg) : gsCfg;
        // [RELAX 12-08 night] "roughly in the mouth is enough": run_26 looped 6x at lat -25..-43 mm (tol 28) and never
        // released. Low goal: lateral 50 mm, heading 15 deg, one retry, then release anyway.
        if (gsRunCfg.latTolMm < 50.0f) gsRunCfg.latTolMm = 50.0f;
        if (gsRunCfg.headTolDeg < 15.0f) gsRunCfg.headTolDeg = 15.0f;
        // (one alignment retry, then it opens anyway: PlanCfg::alignRetries in goal_nav_core.h)
        if (gsReturnOnly) gsCtl.startStraightReturn(gsRunCfg, gsReturnR, gsReturnL, now);
        else if (straightA) gsCtl.startStraightA(gsRunCfg, now);
        else gsCtl.start(gsRunCfg, gsGoal, now);
      }
      gsLastState = gsCtl.state(); gsLastVive = 0; gsLastRow = 0;
      gsSetMode(GsMode::Run, gsCtl.note());
      return;
    }
    if (now - gsHandshakeTry > 1500 || cubeDriveAck.status >= 2) {
      cubeDriveCancel();
      if (++gsTries <= 3) { gsRetryAt = now + 400; return; }     // drive was not stopped for 300 ms yet
      if (gsAfterHandshakeTeach) {                               // teach anyway, just without the ToF reading
        gsAfterHandshakeTeach = false; gsTeachSession = false; gsTn = 0; gsLn = 0; gsTofN = 0;
        gsSetMode(GsMode::Teach, "Teach pose (drive refused, no ToF): hold still 3 s");
        return;
      }
      goalScoreStop("Drive rejected the session (is it stopped? manual drive off?)", true);
    }
    return;
  }

  if (gsMode == GsMode::Teach) {
    const ViveState v = readVive();
    if (v.updatedAt != gsLastVive) {
      if (v.rok && gsTn < (int)(sizeof(gsTx) / sizeof(gsTx[0]))) { gsTx[gsTn] = v.rx; gsTy[gsTn] = v.ry; gsTn++; }
      if (v.dual && v.lok && gsLn < (int)(sizeof(gsLx) / sizeof(gsLx[0]))) { gsLx[gsLn] = v.lx; gsLy[gsLn] = v.ly; gsLn++; }
    }
    gsLastVive = v.updatedAt;
    if (gsTeachSession) {
      if (cubeDriveAck.status != 1 || now - cubeDriveAck.at > 200) { gsTeachSession = false; }   // keep teaching without ToF
      else {
        cubeDriveCommand(0, 0);
        static uint32_t lastTof = 0;
        const uint16_t f = cubeDriveAck.frontMm;
        if (now - lastTof >= 50 && f >= 1 && f <= 2000 && gsTofN < (int)(sizeof(gsTof) / sizeof(gsTof[0]))) { gsTof[gsTofN++] = f; lastTof = now; }
      }
    }
    if (now - gsSince >= GS_TEACH_MS) gsTeachFinish();
    return;
  }

  if (gsMode != GsMode::Run) return;

  if (!allowed || !d.alive || !d.heard) { goalScoreStop("Permission or drive link lost", true); return; }
  if (cubeDriveAck.status != 1 || now - cubeDriveAck.at > 200 || (uint16_t)(cubeDriveSeq - cubeDriveAck.seq) > 5) {
    // [DELIVER 12-09] say which one: status 2 = drive cancelled (wheel stall / SP off / command gap), 3 = AX
    static char why[120];
    snprintf(why, sizeof(why), "Drive ended the session: AK status %u, last AK %lu ms ago, seq gap %u (2 = stall/SP/cmd gap)",
             (unsigned)cubeDriveAck.status, (unsigned long)(now - cubeDriveAck.at), (unsigned)(uint16_t)(cubeDriveSeq - cubeDriveAck.seq));
    Serial.printf("[Goal] %s\n", why);
    goalScoreStop(why, true); return;
  }

  const ViveState v = readVive();
  GoalNav::Input in;
  in.now = now;
  in.viveNew = v.updatedAt != gsLastVive; gsLastVive = v.updatedAt;
  in.viveOk = v.rok; in.sx = v.rx; in.sy = v.ry;
  in.leftOk = v.dual && v.lok; in.lx = v.lx; in.ly = v.ly;   // dual mode: heading from both sensors
  if (gsMmRun) {   // [MM 12-08 night] field mm
    if (in.viveOk) { const GoalNav::Vec p = gsRawToMm(v.rx, v.ry); in.sx = p.x; in.sy = p.y; }
    if (in.leftOk) { const GoalNav::Vec p = gsRawToMm(v.lx, v.ly); in.lx = p.x; in.ly = p.y; }
  }
  in.frontMm = cubeDriveAck.frontMm;
  in.rfMm = cubeDriveAck.rfMm; in.rmMm = cubeDriveAck.rmMm;   // [AVOID 12-08] 0 with an older drive firmware
  const GripperStatus g = gripperGetStatus();
  in.jawOpenDone = g.jawOn && g.jawNow == g.jawOpenUs;
  in.homeDone = strcmp(g.state, "READY") == 0 && g.liftNow == g.liftDownUs;

  const GoalNav::Output out = gsCtl.tick(in);
  gsGrip(out.grip);
  if (gsCtl.state() != gsLastState) {
    gsLastState = gsCtl.state();
    gsEvent(gsCtl.note());
    if (gsCtl.state() == GoalNav::State::Settle || gsCtl.state() == GoalNav::State::Release ||
        gsCtl.state() == GoalNav::State::Retreat) if (gsCtl.lastCheck()[0]) gsEvent(gsCtl.lastCheck());
  }
  if (now - gsLastRow >= 100) { gsLastRow = now; gsPushRow(v); }

  if (gsCtl.active()) { cubeDriveCommand(out.left, out.right); return; }

  // run ended (DONE or FAULT)
  cubeDriveCancel();
  gsPushRow(v);
  gsFinishSign();
  const bool ok = gsCtl.state() == GoalNav::State::Done;
  snprintf(gsResult, sizeof(gsResult), "%s %sgoal %c in %.1f s: %s | %s | dock %s | avoid x%d | stuck x%d | repeat x%d detour %.0f learn x%d bridge+%.0f | apShift %.0f | geofence %lu | sign %+d%s | dual %lu, turn x%.2f, off %.1f",
           ok ? "DONE" : "FAULT", gsHigh ? "HIGH " : "", gsGoal ? 'B' : 'A', (now - gsRunStart) / 1000.0f, gsCtl.note(), gsCtl.lastCheck(),
           gsCtl.dockStop()[0] ? gsCtl.dockStop() : "-", gsCtl.avoidCount(), gsCtl.stuckCount(), gsCtl.repeatCount(), gsCtl.detourMm(), gsCtl.learnCount(), gsCtl.learnedMm(0), gsCtl.approachShiftMm(), (unsigned long)gsCtl.geofenceHolds(),
           gsCtl.turnSign(), gsCtl.turnSignFlipped() ? " (flipped)" : "", (unsigned long)gsCtl.dualSamples(), gsCtl.rotGain(), gsCtl.dualOffDeg());
  gsMode = GsMode::Idle; gsNote = gsCtl.note(); gsEvent(gsResult);
}

static void goalScoreBegin() {
  gsLoad();
  hgLoad();
  Serial.printf("[Goal] high goals: A foot %s top %s rel %s | B foot %s top %s rel %s\n", gsHi[0].footOk ? "ok" : "-", gsHi[0].topOk ? "ok" : "-",
                gsHi[0].relOk ? "ok" : "-", gsHi[1].footOk ? "ok" : "-", gsHi[1].topOk ? "ok" : "-", gsHi[1].relOk ? "ok" : "-");
  Serial.printf("[Goal] low-goal scoring ready: A edges (%.0f,%.0f)-(%.0f,%.0f)%s, B edges (%.0f,%.0f)-(%.0f,%.0f)%s, sign %+d\n",
                gsCfg.goals[0].e1.x, gsCfg.goals[0].e1.y, gsCfg.goals[0].e2.x, gsCfg.goals[0].e2.y, gsCfg.goals[0].taught ? " taught" : "",
                gsCfg.goals[1].e1.x, gsCfg.goals[1].e1.y, gsCfg.goals[1].e2.x, gsCfg.goals[1].e2.y, gsCfg.goals[1].taught ? " taught" : "",
                gsCfg.turnSign);
}

// ---------- CSV ----------
static const char *GS_CSV_HEAD = "ms,state,vive_ok,heading_ok,sign_learned,sign,left_ok,dual_on,ack,sx,sy,lx,ly,cx,cy,front_mm,heading_deg,err_deg,dist_mm,along_mm,cube_lat_mm,psi_deg,L,R,rf_mm,rm_mm\n";
static void gsRowCsv(const GsRow &r, char *buf, size_t n) {
  snprintf(buf, n, "%lu,%s,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%.1f,%.1f,%d,%d,%d,%.1f,%d,%d,%u,%u\n", (unsigned long)r.ms,
           GoalNav::stateName((GoalNav::State)r.st), r.flags & 1, (r.flags >> 1) & 1, (r.flags >> 2) & 1, r.sign,
           (r.flags >> 4) & 1, (r.flags >> 5) & 1, r.ack, r.sx, r.sy, r.lx, r.ly, r.cx, r.cy, r.front, r.th10 / 10.0f, r.err10 / 10.0f, r.dist, r.along, r.lat, r.psi10 / 10.0f, r.L, r.R, r.rf, r.rm);
}
static void gsDumpSerial() {
  Serial.setTxTimeoutMs(100);
  const uint32_t nEv = min(gsEvN, (uint32_t)GS_LOG_EVENTS), nRows = min(gsRowN, (uint32_t)GS_LOG_ROWS);
  Serial.printf("#GOAL begin %sgoal=%c rows=%lu events=%lu result=%s\n", gsHigh ? "high " : "", gsGoal ? 'B' : 'A', (unsigned long)nRows, (unsigned long)nEv, gsResult);
  for (uint32_t i = gsEvN - nEv; i < gsEvN; i++) {
    const GsEvent &e = gsEvents[i % GS_LOG_EVENTS];
    Serial.printf("E,%lu,%s,%s\n", (unsigned long)e.ms, GoalNav::stateName((GoalNav::State)e.st), e.note);
  }
  Serial.print(GS_CSV_HEAD);
  char line[200];
  for (uint32_t i = gsRowN - nRows; i < gsRowN; i++) { gsRowCsv(gsRows[i % GS_LOG_ROWS], line, sizeof(line)); Serial.print(line); }
  Serial.println("#GOAL end");
  Serial.flush();
  Serial.setTxTimeoutMs(0);
}

static void gsPrint() {
  const auto &c = gsCfg;
  for (int i = 0; i < 2; i++) {
    const auto &g = c.goals[i];
    float along = 0, lat = 0;
    if (g.taught) GoalNav::Controller::teachNumbers(c, i, g.teachS, along, lat);
    Serial.printf("[Goal] %c: e1 (%.0f,%.0f) e2 (%.0f,%.0f) | %s", i ? 'B' : 'A', g.e1.x, g.e1.y, g.e2.x, g.e2.y,
                  g.taught ? (g.taughtDual ? "taught(DUAL)" : "taught(1V)") : "not taught");
    if (g.taught) {
      if (g.taughtDual) Serial.printf(" C=(%.0f,%.0f) ang=%.1f deg", g.teachC.x, g.teachC.y, g.teachDualAng * GoalNav::R2D);
      Serial.printf(" S=(%.0f,%.0f) -> %.0f mm from wall, %.0f mm off centre, ToF %d mm", g.teachS.x, g.teachS.y, along, lat, g.teachTofMm);
    }
    Serial.println();
  }
  Serial.printf("[Goal] sign %+d dualOff %.1f deg swapLR %d merge %d | units/mm %.2f | sensor R %.1f F %.1f | cube ahead %.0f | approach %.0f | release %.0f | tol lat %.0f head %.0f | cruise %.0f turn %.0f approach %.0f cps\n",
                c.turnSign, c.dualOffsetDeg, c.swapLR ? 1 : 0, c.useCorridorMerge ? 1 : 0, c.unitsPerMm, c.sensorRightMm, c.sensorFwdMm, c.cubeAheadMm, c.approachMm,
                c.releaseMm, c.latTolMm, c.headTolDeg, c.cruiseCps, c.turnCps, c.approachCps);
  Serial.printf("[Goal] avoid %s, field outline %s, untaught dock at front ToF <= %d mm | live ToF front %u rf %u rm %u\n",
                gsAvoidOn ? "ON" : "OFF", gsBoxOn ? "ON" : "OFF", c.tofStopMm > 0 ? c.tofStopMm : GoalNav::AvoidCfg().dockTofMm,
                cubeDriveAck.frontMm, cubeDriveAck.rfMm, cubeDriveAck.rmMm);
  Serial.printf("[Goal] straight-when-facing %s, blocked -> %s\n", gsStraightOn ? "ON" : "OFF", gsBlockSimple ? "stop + back" : "Goalv2 AVOID");
  Serial.printf("[Goal] route around bridge / bins %s (%d obstacles), far-approach %.0f cps | last route: %s, %d waypoints, release shift %.0f mm\n",
                gsObsOn ? "ON" : "OFF", gsCtl.obstacleCount(), gsFarCps, gsCtl.routeWhy(), gsCtl.routeLen(), gsCtl.releaseShiftMm());
  for (int i = 0; i < gsCtl.routeLen(); i++) { const GoalNav::Vec q = gsOutPt(gsCtl.routePt(i)); Serial.printf("[Goal]   waypoint %d: raw (%.0f,%.0f)\n", i, q.x, q.y); }
  Serial.printf("[Goal] low goal in field mm %s (last run %s)\n", gsMmOn ? "ON" : "OFF", gsMmRun ? "mm" : "raw");
  Serial.printf("[Goal] [DELIVER 12-09] last run: pre-goal point (%.0f,%.0f), shifted %.0f mm away from the bridge, stuck events %d\n",
                gsOutPt(gsCtl.approachTarget()).x, gsOutPt(gsCtl.approachTarget()).y, gsCtl.approachShiftMm(), gsCtl.stuckCount());
  Serial.printf("[Goal] mode %s | %s | last: %s\n", gsModeName(), gsNote, gsResult);
}
static void hgPrint() {
  for (int i = 0; i < 2; i++) {
    const auto &h = gsHi[i];
    Serial.printf("[High] %c: foot %s", i ? 'B' : 'A', h.footOk ? "" : "not taught");
    if (h.footOk) Serial.printf("C=(%.0f,%.0f) ang %.1f", h.footC.x, h.footC.y, h.footAng * GoalNav::R2D);
    Serial.printf(" | release %s", h.relOk ? "" : "not taught");
    if (h.relOk) Serial.printf("C=(%.0f,%.0f) ang %.1f ToF %d", h.relC.x, h.relC.y, h.relAng * GoalNav::R2D, h.relTofMm);
    Serial.printf(" | top %s", h.topOk ? "" : "not taught");
    if (h.topOk) Serial.printf("C=(%.0f,%.0f) ang %.1f", h.topC.x, h.topC.y, h.topAng * GoalNav::R2D);
    Serial.println();
    if (h.footOk && h.topOk && h.relOk) {
      const HighPlan::Plan pl = hgPlan(i);
      if (!pl.ok) Serial.printf("[High] %c: ROUTE NOT OK: %s\n", i ? 'B' : 'A', pl.why);
      else Serial.printf("[High] %c route (field mm): foot axle (%.0f,%.0f) head %.1f | top (%.0f,%.0f) | release (%.0f,%.0f) head %.1f, plateau x%.3f | "
                         "turn point (%.0f,%.0f) %s | GOTO (%.0f,%.0f) -> end-wall line from (%.0f,%.0f) | k foot %.2f top %.2f\n",
                         i ? 'B' : 'A', pl.foot.P.u, pl.foot.P.v, pl.foot.th * GoalNav::R2D, pl.top.P.u, pl.top.P.v, pl.rel.P.u, pl.rel.P.v,
                         pl.rel.th * GoalNav::R2D, pl.rel.kappa, pl.turnAxle.u, pl.turnAxle.v,
                         !pl.route.turn ? "(no turn)" : pl.route.turnOnSlopeLine ? "(at the crest)" : "", pl.preAxle.u, pl.preAxle.v,
                         pl.entryAxle.u, pl.entryAxle.v, pl.route.kFoot, pl.route.kTop);
    }
  }
  const GoalNav::HighCfg hc;
  Serial.printf("[High] GOTO %.0f mm out + %.0f mm up of the foot, climb %.0f cps, stop %.0f mm early, stop if off line > %.0f deg for 0.4 s\n",
                hc.preFootMm, hc.preUpMm, hc.climbCps, hc.finalLeadMm, hc.lineFailDeg);
}

// Serial CLI. Called first from cubeAutoSerial() (cube_auto.h). Returns true if the line was ours.
static bool goalScoreSerial(const String &s, bool allowed) {
  auto goalOf = [](const String &t) { return (t.endsWith("b") || t.endsWith("B")) ? 1 : 0; };
  if (s == "gs a" || s == "gs b")   { goalScoreStart(goalOf(s), allowed); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "ggs a" || s == "ggs b") { goalScoreChain(goalOf(s), allowed); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "gs" || s == "gs n")     { goalScoreStart(-1, allowed); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "ggs" || s == "ggs n")   { goalScoreChain(-1, allowed); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "gx" || s == "hx") { goalScoreStop("Serial stop"); return true; }
  // [HIGH 12-08]
  if (s == "hs a" || s == "hs b")   { goalScoreStart(goalOf(s), allowed, true); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "hgs a" || s == "hgs b") { goalScoreChain(goalOf(s), allowed, true); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "htf a" || s == "htf b") { goalScoreTeach(goalOf(s), GsTeach::HiFoot, allowed); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "htr a" || s == "htr b") { goalScoreTeach(goalOf(s), GsTeach::HiRel, allowed); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "htt a" || s == "htt b") { goalScoreTeach(goalOf(s), GsTeach::HiTop, allowed); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "hu a" || s == "hu b")   { gsHi[goalOf(s)] = GoalNav::HighGoal(); hgSave(); hgPrint(); return true; }
  if (s == "hp")   { hgPrint(); return true; }
  if (s == "gp")   { gsPrint(); return true; }
  if (s.startsWith("gav ")) { gsAvoidOn = s.substring(4).toInt() != 0; Serial.printf("[Goal] obstacle avoidance %s\n", gsAvoidOn ? "ON" : "OFF"); return true; }
  if (s.startsWith("gstraight ")) { gsStraightOn = s.substring(10).toInt() != 0; Serial.printf("[Goal] straight when facing the goal %s\n", gsStraightOn ? "ON" : "OFF"); return true; }
  if (s.startsWith("gfirst ")) { gsGoalFirst = s.substring(7).toInt() != 0; Serial.printf("[Goal] in front of the goal -> straight in %s\n", gsGoalFirst ? "ON" : "OFF"); return true; }
  if (s.startsWith("gmm ")) { gsMmOn = s.substring(4).toInt() != 0; Serial.printf("[Goal] low goal in field mm %s\n", gsMmOn ? "ON (heading from the H)" : "OFF (old raw units)"); return true; }
  if (s.startsWith("gblock ")) { gsBlockSimple = s.substring(7).toInt() != 0; Serial.printf("[Goal] blocked -> %s\n", gsBlockSimple ? "stop + straight back (no pivot)" : "Goalv2 AVOID (awayDir + stuck + learn)"); return true; }
  if (s.startsWith("gobs ")) { gsObsOn = s.substring(5).toInt() != 0; Serial.printf("[Goal] route around bridge / bin stands %s\n", gsObsOn ? "ON" : "OFF"); return true; }
  if (s.startsWith("gfar ")) { gsFarCps = constrain(s.substring(5).toFloat(), 0.0f, 600.0f); Serial.printf("[Goal] far-approach speed %.0f cps\n", gsFarCps); return true; }
  if (s.startsWith("gspeed ")) {   // gspeed <cruise> [turn] [approach]   (stored)
    if (goalScoreBusy()) { Serial.println("[Goal] stop first"); return true; }
    float v[3] = {-1, -1, -1}; int n = sscanf(s.c_str() + 7, "%f %f %f", &v[0], &v[1], &v[2]);
    if (n >= 1 && v[0] >= 150 && v[0] <= 650) gsCfg.cruiseCps = v[0];
    if (n >= 2 && v[1] >= 100 && v[1] <= 400) gsCfg.turnCps = v[1];
    if (n >= 3 && v[2] >= 100 && v[2] <= 300) gsCfg.approachCps = v[2];
    gsCfg.maxCps = fminf(680.0f, fmaxf(480.0f, gsCfg.cruiseCps + 80.0f));
    gsSave(); gsPrint(); return true;
  }
  if (s.startsWith("gbox ")) { gsBoxOn = s.substring(5).toInt() != 0; Serial.printf("[Goal] field outline (geofence / virtual walls) %s\n", gsBoxOn ? "ON" : "OFF"); return true; }
  if (s == "glog") { gsDumpSerial(); return true; }
  if (s == "gdef") { if (goalScoreBusy()) goalScoreStop("Defaults"); gsDefaults(gsCfg); gsSave(); gsPrint(); return true; }
  if (s == "gt a" || s == "gt b") { goalScoreTeach(goalOf(s), GsTeach::Pose, allowed); Serial.printf("[Goal] %s\n", gsNote); return true; }
  if (s == "gu a" || s == "gu b") { auto &g = gsCfg.goals[goalOf(s)]; g.taught = false; g.taughtDual = false; gsSave(); gsPrint(); return true; }
  if (s.startsWith("goff ")) { gsCfg.dualOffsetDeg = constrain(s.substring(5).toFloat(), -180.0f, 180.0f); gsSave(); gsPrint(); return true; }
  if (s.startsWith("gswap ")) { gsCfg.swapLR = s.substring(6).toInt() != 0; gsSave(); gsPrint(); return true; }
  if (s.startsWith("gmerge ")) { gsCfg.useCorridorMerge = s.substring(7).toInt() != 0; gsSave(); gsPrint(); return true; }
  if (s.startsWith("gpose ")) {   // [12-08 night] "gpose a|b rx ry lx ly": release pose from the Vive page (dual)
    const int gi = (s.length() > 6 && (s[6] == 'b' || s[6] == 'B')) ? 1 : 0;
    float v[4]; int n = sscanf(s.c_str() + 7, "%f %f %f %f", &v[0], &v[1], &v[2], &v[3]);
    bool ok = n == 4 && !goalScoreBusy();
    for (int i = 0; ok && i < 4; i++) ok = v[i] > 0 && v[i] < 9000;
    if (!ok) { Serial.println("[Goal] usage: gpose a|b rx ry lx ly  (right then left Vive, robot idle)"); return true; }
    GoalNav::Goal &g = gsCfg.goals[gi];
    const GoalNav::Vec R = GoalNav::mk(v[0], v[1]), L = GoalNav::mk(v[2], v[3]);
    const GoalNav::Vec rv = gsCfg.swapLR ? GoalNav::sub(L, R) : GoalNav::sub(R, L);
    g.teachS = R; g.teachC = GoalNav::mul(GoalNav::add(R, L), 0.5f); g.teachDualAng = GoalNav::ang(rv);
    g.taught = true; g.taughtDual = true;
    float off[2]; int k = 0;
    for (int i = 0; i < 2; i++) {
      const GoalNav::Goal &q = gsCfg.goals[i]; float o = 0;
      if (q.taught && q.taughtDual && GoalNav::Controller::calibrateDualOffsetFromTeach(gsCfg, i, q.teachDualAng, o)) off[k++] = o;
    }
    if (k == 2) gsCfg.dualOffsetDeg = atan2f(sinf(off[0] * GoalNav::D2R) + sinf(off[1] * GoalNav::D2R), cosf(off[0] * GoalNav::D2R) + cosf(off[1] * GoalNav::D2R)) * GoalNav::R2D;
    else if (k == 1) gsCfg.dualOffsetDeg = off[0];
    Serial.printf("[Goal] goal %c release pose set: C=(%.0f,%.0f) ang %.1f deg, ToF %d mm kept\n", gi ? 'B' : 'A', g.teachC.x, g.teachC.y, g.teachDualAng * GoalNav::R2D, g.teachTofMm);
    gsSave(); gsPrint(); return true;
  }
  if (s.startsWith("gedge ")) {   // [12-08] "gedge a x1 y1 x2 y2": set the goal-mouth edges in Vive units
    const int gi = (s.length() > 6 && (s[6] == 'b' || s[6] == 'B')) ? 1 : 0;
    float v[4]; int n = sscanf(s.c_str() + 7, "%f %f %f %f", &v[0], &v[1], &v[2], &v[3]);
    bool ok = n == 4 && !goalScoreBusy();
    for (int i = 0; ok && i < 4; i++) ok = v[i] > 0 && v[i] < 9000;
    if (!ok) { Serial.println("[Goal] usage: gedge a|b x1 y1 x2 y2  (Vive units 0..9000, robot idle)"); return true; }
    gsCfg.goals[gi].e1 = GoalNav::mk(v[0], v[1]); gsCfg.goals[gi].e2 = GoalNav::mk(v[2], v[3]);
    gsSave(); gsPrint(); return true;
  }
  if (s.startsWith("ge ") && s.length() == 6) {   // "ge a 1"
    const int gi = (s[3] == 'b' || s[3] == 'B') ? 1 : 0;
    goalScoreTeach(gi, s[5] == '2' ? GsTeach::Edge2 : GsTeach::Edge1, allowed);
    Serial.printf("[Goal] %s\n", gsNote); return true;
  }
  if (s.startsWith("gsign ")) {
    const String a = s.substring(6);
    if (a == "1" || a == "+1") gsCfg.turnSign = 1;
    else if (a == "-1") gsCfg.turnSign = -1;
    else if (a == "learn") gsCfg.learnTurnSign = true;
    else if (a == "fixed") gsCfg.learnTurnSign = false;
    gsSave(); gsPrint(); return true;
  }
  return false;
}
