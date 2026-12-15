// goal_nav_core.h — Dual-Vive (with single-Vive fallback) low-goal navigation & cube release (2026-12-08).
// Plain C++ (no Arduino calls): S3 glue is goal_score.h, PC simulation is ../host_sim_goal/goal_sim.cpp.
//
// Key design (fixing 12-07 / 12-08 road-test failures):
//   1. Instant 50 Hz Dual-Vive pose:
//        C  = 0.5 * (L + R)                       (midpoint of GPIO11 Left & GPIO12 Right sensors)
//        th = angle(R - L) + turnSign * 90 deg + dualOffsetRad
//      Decouples coordinate-frame handedness (turnSign = +1 fixed for our right-handed Vive field)
//      from sensor-bar mounting offset (dualOffsetDeg = -3.1 deg default for 185 mm spacing / right +10 mm ahead,
//      plus optional swapLR). NEVER flips turnSign to -1 when L/R angle differs, preventing runaway steering.
//   2. ZERO blind backup (no PROBE) whenever both Vives are seen:
//      Acquire locks dual pose in ~40 ms while stationary, then turns immediately toward the corridor/goal.
//      (Probe only runs as an emergency fallback if one Vive sensor is completely dead at start.)
//   3. Corridor obstacle-safe routing (MERGE -> GOTO -> FACE -> APPROACH):
//      The line between Goal A (1618, 3930) and Goal B (6040, 3939) at y ~3935 runs straight down the clear
//      corridor lane between the bridge/ramp (y ~3220..3720) and the 3 wall-follow obstacles (y ~4350..4660).
//      If the robot starts off-lane near an obstacle or the bridge, MERGE pulls it into the safe y ~3935 spine
//      before GOTO drives down the corridor to the pre-goal approach point.
//   4. Direct Dual-Vive Teach:
//      Teaching the release pose records teachC = (L+R)/2, teachDualAng = angle(R-L), teachS = R, and front ToF,
//      and auto-calibrates dualOffsetDeg so any mounting skew or L/R pin swap is absorbed automatically.
//   5. (2026-12-08 PM) Obstacle avoidance + wall guard + ToF docking, see struct AvoidCfg:
//      - AVOID state in MERGE/GOTO: front ToF (or a virtual field wall from the Vive field box) closer than
//        av.trigMm -> short reverse if touching, pivot left until the front is open, then follow the obstacle on
//        the RIGHT with the two right ToFs (same law as the drive's WP17 wall_patrol.h: curvature =
//        DIST_GAIN (d - wall) + ANGLE_GAIN angle), arc right around its end, and leave as soon as the target is
//        no longer on the obstacle side and the front is open.
//      - Geofence: a Vive position outside the field box (bad sample / x-y swap) stops the wheels instead of
//        steering on it.
//      - APPROACH ends on the front ToF (nose clearance av.dockTofMm, or the taught ToF), accepted only when the
//        Vive also says the wall is near; the Vive release distance is only a backstop (base-station drift of
//        5-10 cm moved the 12-08 release ~20 cm short of the goal).
#pragma once
#include <math.h>
#include <stdint.h>
#include "vive_waypoint.h"

namespace GoalNav {

constexpr float PI_F = 3.14159265f;
constexpr float D2R = PI_F / 180.0f, R2D = 180.0f / PI_F;
inline float wrapRad(float a) { while (a > PI_F) a -= 2 * PI_F; while (a <= -PI_F) a += 2 * PI_F; return a; }
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

struct Vec { float x = 0, y = 0; };
inline Vec mk(float x, float y) { Vec v; v.x = x; v.y = y; return v; }
inline Vec add(Vec a, Vec b) { return mk(a.x + b.x, a.y + b.y); }
inline Vec sub(Vec a, Vec b) { return mk(a.x - b.x, a.y - b.y); }
inline Vec mul(Vec a, float k) { return mk(a.x * k, a.y * k); }
inline float dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y; }
inline float norm(Vec a) { return sqrtf(dot(a, a)); }
inline Vec unit(float th) { return mk(cosf(th), sinf(th)); }
inline float ang(Vec a) { return atan2f(a.y, a.x); }

struct Goal {
    Vec   e1, e2;
    bool  taught = false;
    Vec   teachS;               // right Vive reading in the taught release pose
    int   teachTofMm = 0;       // front ToF in the taught release pose (0 = not recorded)
    bool  taughtDual = false;   // true when both L & R sensors were recorded during teach
    Vec   teachC;               // midpoint (L+R)/2 in the taught release pose
    float teachDualAng = 0.0f;  // angle(R - L) in radians in the taught release pose
};

// High goal (ramp-top bin, 2026-12-08): same idea as the taught low-goal release pose. Three DUAL poses in raw Vive
// units, each recorded at its real height, so the Vive height error cancels at the taught points:
//   foot = robot standing in the pocket at the ramp foot, facing straight up the ramp
//   top  = robot just on the plateau (rear wheels just over the crest), facing along the ramp, centred in the lane
//   rel  = robot standing where the jaw opens (facing the bin), cube held
// A raised sensor is seen pushed away from the base station (~10 % of its distance at 216 mm), so the climb is NOT
// a straight line in raw units: floor -> slope -> plateau bends at the crest. Each of foot->top (slope) and
// top->turn point (plateau) is straight in 3D at a linear / constant height, so each is straight in raw units.
struct HighGoal {
    bool  footOk = false; Vec footC; float footAng = 0;   // midpoint (L+R)/2 and angle(R-L)
    bool  relOk = false;  Vec relC;  float relAng = 0;
    int   relTofMm = 0;                                   // front ToF in the release pose (0 = none / no echo)
    Vec   footR, footL, relR, relL;                       // raw sensor medians (after the L/R swap) -> high_plan.h
    bool  topOk = false;  Vec topC;  float topAng = 0;
    Vec   topR, topL;
};

// Waypoints of one high-goal run in raw Vive units, made in field mm by high_plan.h (the raw scale is not uniform).
struct HighRoute {
    Vec   preAxle;                 // GOTO target beside the pocket, out in the field (room to turn): AXLE middle, raw
    Vec   pocketS, footT;          // pocket line (C): from pocketS (level with preAxle) along the end wall to the foot
    Vec   turnC;                   // C at the turn point on the plateau (= relC if no turn)
    bool  turn = false;            // release heading differs from the climb: turn on the plateau, then a short move
    bool  turnOnSlopeLine = false; // turn point at / before the taught top: the slope line runs foot C -> turnC (no plateau leg)
    float relInMm = 0;             // turn point -> release axle (also the back-off after the release)
    float kFoot = 1.25f, kTop = 1.25f;   // local raw units per mm (pocket / plateau)
    // Local raw-per-mm Jacobians (d raw / d field mm, column-major: [dx/du, dy/du, dx/dv, dy/dv]) at the foot and on
    // the plateau. The raw scale differs by ~1.4x between the axes, and the dual heading angle(R-L)+90 deg is then
    // NOT the raw direction of travel off the axes (up to 2x the true angle at 30 deg): pursuit errors are compared
    // in field mm with these. jOk = false: plain raw angles (old behaviour).
    bool  jOk = false;
    float jFoot[4] = {1, 0, 0, 1}, jTop[4] = {1, 0, 0, 1};
};

// High-goal tuning. NOT stored in NVS; the S3 glue / sim sets it before startHigh(). mm and counts/s.
// The pocket in front of a ramp foot is only ~334 mm deep: an in-place turn swings the nose corners 192 mm, so the
// robot turns out in the field (preAxle), then follows a line along the end wall into the foot, then turns up the ramp.
struct HighCfg {
    float axleToCMm = 115.0f;      // axle middle (in-place turn centre) -> controller centre C (Vive midpoint)
    float preFootMm = 1000.0f;     // pocket line starts this far from the foot axle toward the field interior
    float preUpMm = 130.0f;        // GOTO point: this far up-ramp of the pocket line (in-place turn clears the end wall)
    float preArriveMm = 60.0f;     // arrival tolerance at that pre-foot point
    float pocketLookMm = 200.0f;   // pure-pursuit lookahead on the pocket line (joins it from preUpMm away)
    float pocketFailDeg = 65.0f;   // heading error to the pocket line above this -> stop
    float noAvoidNearMm = 420.0f;  // no AVOID / turn-block this close to the pre-foot point
    float climbCps = 270.0f;       // up the ramp
    float pocketLeadMm = 15.0f;    // pocket line: stop this much before the foot (the in-place turn there swings 192 mm)
    float finalLeadMm = 20.0f;     // last stage: stop this much early (coast; the rail is right past the release nose)
    float slowMm = 120.0f;         // last mm before the release pose slow down to minCps
    float tofGateMm = 160.0f;      // a taught front ToF may stop the climb only this close to the Vive release point
    float tofBackstopMm = 20.0f;   // ToF taught: the Vive still stops here (the rail is posts: the ToF may see nothing)
    float lineFailDeg = 40.0f;     // heading error to the ramp line above this -> stop (never turn on the ramp)
    float backoffMm = 150.0f;      // back down the ramp after the jaw opened (no turn at the top)
    // Bins hang off the plateau's side face (12-08 photos): the release pose faces the bin, ~90 deg from the climb.
    float turnDeg = 20.0f;         // release heading this far from the climb heading -> turn on the plateau first
    float relInMm = 70.0f;         // the turn happens this far back from the release axle (untaught ToF)
    float turnClearMm = 235.0f;    // taught ToF: nose-corner swing (192) + ~40 mm from the rail ahead -> turn point
    float tofFwdMm = 147.0f;       // axle -> front ToF window
};

struct Config {
    Goal  goals[2];
    int   turnSign = 1;           // +1: right-handed Vive frame (CCW robot turn increases Vive angle; confirmed 12-06 & 12-07)
    bool  learnTurnSign = true;   // verified purely from in-place dual-Vive rotation delta (100% immune to L/R swap!)
    bool  signTest = false;       // no 70-deg blind spin test
    float dualOffsetDeg = -3.1f;  // -asin(10 / 185): right Vive is 10 mm ahead of left Vive across 185 mm spacing
    bool  swapLR = false;         // set true only if GPIO11 & GPIO12 plugs are physically swapped (adds 180 deg, keeps turnSign=+1)
    bool  useCorridorMerge = true;// pull into safe central corridor spine before long-range GOTO to clear obstacles
    float corridorHalfWidthMm = 175.0f; // off-spine threshold to trigger MERGE
    float unitsPerMm = 1.25f;     // 12-07 calibration: ~1.21 along X, ~1.35 across Y
    float sensorRightMm = 92.5f;  // half of 185 mm sensor spacing
    float sensorFwdMm = 5.0f;     // right Vive +5 mm, left Vive -5 mm relative to midpoint C
    float trackMm = 205.0f, mmPerCount = 0.276f;
    float cubeAheadMm = 230.0f;   // robot centre -> centre of held cube
    float probeMm = 100.0f, probeCps = 180.0f;
    float signTestDeg = 70.0f;
    // Speeds matched to Drive PI closed-loop regulation range (with Drive Motion::Cube raised to 65% PWM / +-700 cps)
    float cruiseCps = 340.0f;     // ~94 mm/s smooth corridor cruise
    float turnCps = 230.0f;       // ~35 deg/s crisp in-place pivot (tapers to turnMinCps near target)
    float approachCps = 175.0f;   // ~48 mm/s final straight docking into goal mouth
    float minCps = 135.0f;        // keeps inner wheel rolling smoothly over OSB wood seams
    float maxCps = 480.0f;
    float approachMm = 460.0f;    // pre-goal alignment point distance from goal wall
    float arriveMm = 75.0f;
    float turnEnterDeg = 38.0f, turnExitDeg = 14.0f, faceTolDeg = 6.0f;
    float headKp = 2.2f;          // rad/s of turn per rad of heading error while driving
    float maxTurnRate = 0.45f;    // rad/s max differential turn rate while driving
    float minRadiusMm = 220.0f;
    float lookaheadMm = 175.0f;
    float releaseMm = 210.0f;     // untaught robot centre -> wall plane at release
    float latTrimMm = 0.0f;       // untaught lateral shift along wall
    int   tofStopMm = 0;          // >0: untaught front ToF stop threshold (taught value overrides)
    float latTolMm = 28.0f, headTolDeg = 8.5f;
    int   maxRetries = 2;
    float retryBackMm = 250.0f;
    bool  releaseAnyway = false;
    float backoffMm = 160.0f;
    float trackWinMm = 80.0f;
    float trackGain = 0.55f;
    float slideGain = 0.05f;
    float biasGain = 0.3f;
    float maxBiasPerM = 0.5f;
    float circleGain = 0.15f;
    uint32_t settleMs = 400, viveStaleMs = 450, viveLostMs = 3500, runTimeoutMs = 90000;
};

enum class State : uint8_t {
    Idle, Acquire, Probe, Merge, Goto, Face, Approach, Settle, Retreat, Release, Backoff, Home, Done, Fault,
    Avoid   // appended last so the numeric codes of the older states (CSV logs) do not change
};
inline const char* stateName(State s) {
    switch (s) {
        case State::Idle:     return "IDLE";
        case State::Acquire:  return "ACQUIRE";
        case State::Probe:    return "PROBE";
        case State::Merge:    return "MERGE";
        case State::Goto:     return "GOTO";
        case State::Face:     return "FACE";
        case State::Approach: return "APPROACH";
        case State::Settle:   return "SETTLE";
        case State::Retreat:  return "RETREAT";
        case State::Release:  return "RELEASE";
        case State::Backoff:  return "BACKOFF";
        case State::Home:     return "HOME";
        case State::Done:     return "DONE";
        case State::Avoid:    return "AVOID";
        default:              return "FAULT";
    }
}

enum class Grip : uint8_t { None, OpenJaw, Home };

struct Input {
    uint32_t now = 0;
    bool viveNew = false;
    bool viveOk = false;
    float sx = 0, sy = 0;   // right sensor (GPIO12), Vive units
    bool leftOk = false;
    float lx = 0, ly = 0;   // left sensor (GPIO11), Vive units
    int frontMm = 0;        // front ToF: 0 unknown, 9999 no echo, else mm (= nose clearance, sensor at the nose)
    int rfMm = 0, rmMm = 0; // right-front / right-middle ToF (lateral distance to a surface on the right), same coding
    bool jawOpenDone = false, homeDone = false;
};
struct Output { int16_t left = 0, right = 0; Grip grip = Grip::None; };
#include "low_straight.h"

// Obstacle avoidance / wall guard / docking tuning. NOT stored in NVS (Config layout unchanged), the S3 glue
// sets the geometry fields for its reference point. Distances in mm, speeds in counts/s like Config.
struct AvoidCfg {
    bool  enabled = true;
    // trigger + pivot (front ToF reads the nose clearance)
    float trigMm = 200.0f;          // MERGE/GOTO: front closer than this -> AVOID (WP17 inner start: 100 + 110)
    float clearMm = 300.0f;         // pivot ends once the front is at least this open (and >= 10 deg turned)
    float leaveClearMm = 420.0f;    // leaving toward the target needs this much open front (or no echo)
    float contactMm = 35.0f;        // front this close -> reverse first (WP17 FRONT_CONTACT 30)
    float sideContactMm = 22.0f;    // right side this close -> reverse first (WP17 SIDE_CONTACT 20)
    float backMm = 60.0f;
    float sameSpotMm = 0.0f;        // >0: a new AVOID this close to an earlier one goes round the other side (blind
                                    //     left pass; sim 12-08: more crashes than it saves without a front-left ToF)
    float passExtraDeg = 35.0f;     // right pivot (obstacle on the blind left side): turn at least this far
    float passMm = 380.0f;          // then drive straight this far before rejoining the route
    float turnFrontMm = 110.0f;     // no in-place turn with the front this close ...
    float turnSideMm = 110.0f;      // ... or a right turn with the right side this close: AVOID instead
    // right-hand following (WP17 numbers: wall 80, band 120, baseline 97, gains 1e-4 / 0.016)
    float wallMm = 110.0f, bandMm = 130.0f, baselineMm = 97.0f;   // [DELIVER 12-09] wall 80 -> 110 (gripper + cube, run_02)
    float distGain = 1.0e-4f, angleGain = 0.016f;
    float maxKappaRight = 1.0f / 180.0f, maxKappaLeft = 1.0f / 110.0f;
    float rollMm = 70.0f;           // straight roll after the right side loses the surface (axle to the edge)
    float outerRadiusMm = 230.0f, seekRadiusMm = 800.0f;
    float followCps = 300.0f, arcCps = 260.0f, pivotCps = 210.0f, backCps = 200.0f;
    // leaving
    float minFollowMm = 140.0f;     // drive at least this far in AVOID before leaving
    float leaveBearingDeg = -20.0f; // leave when the target bearing (physical, + = left) is >= this
    uint32_t maxMs = 35000;         // one obstacle may take this long
    int   maxCount = 25;            // AVOID entries per run ([DELIVER 12-09] 8 -> 25: keep trying, the run time budget ends it)
    // body seen from the controller reference point C (s3_integrated: Vive midpoint, s3_fieldnav: axle middle)
    float noseFromCMm = 33.0f;      // C -> nose (L1 front edge)
    float halfWidthMm = 123.0f;
    // virtual walls from the field box (setFieldBox)
    float virtTrigMm = 130.0f;      // a nose corner this close to a field wall along the heading -> AVOID
    float geofenceMm = 250.0f;      // C this far outside the field box -> do not drive on that pose
    uint32_t geofenceFailMs = 3000;
    // docking (APPROACH)
    int   dockTofMm = 12;           // untaught front-ToF release clearance; a taught ToF (teachTofMm) overrides
    float dockGateMm = 320.0f;      // a ToF stop counts only when the Vive along-distance is <= stop + this
    float dockSlowMm = 90.0f;       // last this many mm of ToF clearance at minCps
    float viveBackstopMm = -110.0f; // ToF alive: Vive-only stop this far past the Vive release distance (> base drift)
    uint32_t dockStallMs = 1000;    // near the wall and the Vive along-distance stopped falling (< 8 mm) -> docked
    int   dockStallTofMm = 60;      // ... but only if the front ToF is silent or already this close
    uint32_t blockedMs = 3000;      // APPROACH: something in front far from the wall -> wait, then retry
};

// [ROUTE 12-08] Static obstacles (bridge, high-goal bin stands) as CONVEX polygons in Vive units, measured on the
// field with the robot nose. GOTO plans a polyline around them (visibility graph over the inflated corners) instead
// of the straight corridor spine; the low-goal release pose is shifted away from an obstacle that is too close.
struct Obstacle { Vec p[6]; int n = 0; float marginMm = 50.0f; };
struct PlanCfg {
    bool  enabled = true;
    float kRaw = 1.55f;          // Vive units per REAL mm near the obstacles (dual-Vive spacing 275..303 u over 185 mm)
    float halfWidthMm = 125.0f;  // centre line -> side (wheels 122.4 / whisker body 123.2)
    float rearFromCMm = 157.0f;  // C -> rear face
    float nodeExtraMm = 50.0f;   // corner waypoints sit this much beyond the inflated corner
    float wpNearMm = 45.0f;      // ... and are always passed this close (earlier only if the next leg is clear)
    float preLineMm = 250.0f;
    float farCps = 330.0f;       // low-goal approach: this speed while still farther than farUntilMm (controller mm) from the stop
    float farUntilMm = 220.0f;   // ... then ramp down over 120 mm to approachCps for the ToF docking    // low goal: extra waypoint this far beyond the approach point on the approach line
    float sweepMinMm = 5.0f;     // GOTO: an in-place turn must keep the body this far from the bridge / bins
    float escapeMaxMm = 300.0f;  // ... otherwise drive straight away first, at most this far per GOTO
    float wpArriveMm = 120.0f;   // intermediate waypoint may be left this early (controller mm) if the next leg is clear
    float relClearMm = 50.0f;    // low goal: side of the robot at the release pose at least this far from an obstacle
    float cubeHalfMm = 25.4f, mouthEdgeMm = 15.0f;   // release shift limit: cube edge this far inside the mouth edge
    float sideTofMm = 55.0f;     // low-goal APPROACH: right ToF closer than this -> steer away ([DELIVER 12-09] 40 -> 55)
    // [DELIVER 12-09] pre-goal point / approach line kept away from the bridge (goal B sits right beside it)
    float apClearMm = 100.0f;    // body (facing the wall) at the pre-goal point at least this far from an obstacle
    float apShiftMaxMm = 260.0f; // [12-08 night] 120 -> 260: goal B's pre-goal point needs ~210 off the real bridge end // ... shifting the pre-goal point along the wall by at most this much
    float apHoldMm = 420.0f;     // APPROACH keeps the full inward offset until C is this far (mm) before the stop ...
    float repeatMm = 250.0f;     // [DELIVER 12-09] an AVOID / stuck event this close to an earlier one is a repeat ...
    float detourStepMm = 60.0f;  // ... each repeat keeps the route this much further from the bridge / bins
    float detourMaxMm = 150.0f;
    int   maxRepeats = 3;        // the detour stops growing after this many repeats (no FAULT: the robot keeps trying)
    // learning the real obstacle position (the 12-08 map was 6-15 cm off): contact / right-ToF evidence moves the
    // obstacle surface toward the robot (per obstacle, only ever closer), then release line / pre-goal point / route
    // are recomputed
    float learnRangeMm = 220.0f; // only an obstacle the map puts this close to the body can be the one we touched
    float learnMaxMm = 160.0f;   // at most this much correction per obstacle
    float learnTofMinMm = 30.0f; // right ToF closer than the map by more than this (parallel, 200 ms) -> learn
    uint32_t runBudgetMs = 170000; // whole run (overrides a shorter NVS runTimeoutMs)
    int   extraRetries = 4;
    int   alignRetries = 1;
    float foreAftTolMm = 15.0f;  // [FOREAFT 12-08 night] front ToF at release <= taught dock distance + this
    int   foreAftCreeps = 2;     // creep-ins before a full retry      // [RELAX 12-08 night] docked but outside tolerance: this many retries, then release (-1 = off)      // APPROACH retries on top of the NVS maxRetries before giving up
    float apMergeMm = 230.0f;    // ... and has blended back onto the release line by this far before the stop (straight last part)
    // [GOALFIRST 12-08] low goal: the robot is already in front of the goal -> straight into APPROACH (no pre-goal
    // point, no in-place turn). In front = between the wall and goalFirstMaxMm out, within goalFirstLatMm of the
    // centre line, and the APPROACH steering error small enough to fix while rolling.
    bool  goalFirst = true;
    float goalFirstMaxMm = 1500.0f;  // along-wall distance (beyond the stop) at most this
    float goalFirstLatMm = 260.0f;   // off the goal centre line at most this
    float goalFirstDeg = 50.0f;      // at the start / after a retreat: steering error at most this
    float goalFirstGotoDeg = 35.0f;  // during GOTO (incl. its in-place turn): switch to APPROACH below this
    float approachFailFarDeg = 62.0f;
    // [BLOCKSHIFT 12-08] APPROACH: front ToF sees something while the wall is still far (run_05: B-end of the bridge)
    // -> shift the approach line this much away from where the ToF hit, square up on it, go straight in again
    float blockShiftStepMm = 100.0f;
    int   blockShiftMax = 2;         // shifts per run; blocked again after that -> FAULT (no endless back-and-forth)
    float squareLatMm = 60.0f;       // after a shift: on the line within this ...
    float squareDeg = 15.0f;         // ... and facing the goal within this before going straight in// APPROACH far part (> 250 mm before the stop): drift FAULT only above this
    // [STRAIGHT 12-08] robot placed roughly facing the goal: no planned route, no in-place turns, just drive
    bool  straightOn = true;
    float straightDeg = 30.0f;   // heading within this of "facing the goal wall" AND the pre-goal point within this + 10 of the nose
    float straightQuitDeg = 60.0f;   // steering error above this in straight mode -> fall back to the normal GOTO
    // [BLOCK 12-08] optional simple block mode (gblock 1): stop, wait, back straight, re-plan; default false = Goalv2 AVOID
    bool  simpleBlock = false;
    uint32_t blockWaitMs = 1000;
    float blockBackMm = 150.0f;
    int   blockMax = 4;          // this many simple stops in one run -> FAULT
};

// [DELIVER 12-09] no-progress (stuck) detection in MERGE / GOTO / FACE / AVOID
struct StuckCfg {
    bool  enabled = true;
    uint32_t windowMs = 1500;    // judged over this window
    float minExpectMm = 60.0f;   // commanded translation in the window at least this (175 cps docking = ~72 mm) ...
    float maxMovedMm = 25.0f;    // ... but C moved less than this (Vive noise ~15 mm)
    float minExpectDeg = 30.0f;  // commanded rotation in the window at least this ...
    float maxTurnDeg = 8.0f;     // ... but the dual heading turned less than this
    float backMm = 120.0f;       // stuck -> straight reverse this far, then turn away from the nearest obstacle
    int   maxCount = 25;         // more stuck events than this in one run -> FAULT (the run time budget usually ends it first)
};

// Goal geometry derived from the two mouth edges: centre g, along-wall unit t, inward normal n.
struct Frame { Vec g, t, n; float wallHeading = 0; bool ok = false; };
inline Frame frameOf(const Goal& gl, Vec fieldMid) {
    Frame f;
    const Vec d = sub(gl.e2, gl.e1);
    const float L = norm(d);
    if (L < 20) return f;
    f.g = mul(add(gl.e1, gl.e2), 0.5f);
    f.t = mul(d, 1.0f / L);
    f.n = mk(-f.t.y, f.t.x);
    if (dot(f.n, sub(fieldMid, f.g)) < 0) f.n = mul(f.n, -1);
    f.wallHeading = ang(mul(f.n, -1));
    f.ok = true;
    return f;
}

class Controller {
public:
    AvoidCfg av;   // set by the glue before start(); not persisted

    // Field outline (4 corners, either winding) in controller units, e.g. the field-map H corners. Optional.
    void setFieldBox(const Vec* c4) {
        for (int i = 0; i < 4; ++i) box_[i] = c4[i];
        float a = 0;
        for (int i = 0; i < 4; ++i) { const Vec p = box_[i], q = box_[(i + 1) % 4]; a += p.x * q.y - q.x * p.y; }
        boxCcw_ = a > 0;
        boxOk_ = fabsf(a) > 1.0f;
    }
    void clearFieldBox() { boxOk_ = false; }

    // [ROUTE 12-08] static obstacles (convex, Vive units). Set before start(); none = old corridor behaviour.
    PlanCfg pc;
    void setObstacles(const Obstacle* o, int n) {
        obsN_ = 0;
        for (int i = 0; i < n && obsN_ < 4; ++i) if (o[i].n >= 3 && o[i].n <= 6) obs_[obsN_++] = o[i];
        mapObsN_ = obsN_;
    }
    void clearObstacles() { obsN_ = 0; mapObsN_ = 0; }
    int keepoutCount() const { return obsN_ - mapObsN_; }
    int obstacleCount() const { return obsN_; }
    const Obstacle& obstacle(int i) const { return obs_[i]; }
    int routeLen() const { return routeN_; }
    int routeIndex() const { return routeI_; }
    Vec routePt(int i) const { return route_[i]; }
    float releaseShiftMm() const { return relShiftMm_; }
    float approachShiftMm() const { return apShiftMm_ + blockShift_; }   // [DELIVER 12-09] + [BLOCKSHIFT 12-08]
    int stuckCount() const { return stuckN_; }              // [DELIVER 12-09]
    int repeatCount() const { return repeatN_; }            // [DELIVER 12-09] hits at an earlier spot
    float detourMm() const { return detourMm_; }
    int learnCount() const { return learnN_; }
    float learnedMm(int i) const { return i >= 0 && i < 4 ? learn_[i] : 0.0f; }
    StuckCfg sc;                                            // [DELIVER 12-09] set by the glue before start(); not persisted
    const char* routeWhy() const { return routeWhy_; }
    // robot body clearance (real mm, < 0 = overlap) to the obstacles with the centre C and heading th
    float bodyClearMm(Vec C, float th) const {
        const Vec h = unit(th);
        float best = 1e9f;
        best = segClearMm(add(C, mul(h, av.noseFromCMm * pc.kRaw)), sub(C, mul(h, pc.rearFromCMm * pc.kRaw)), false);
        return best;
    }
    bool fieldBoxOk() const { return boxOk_; }
    // Right sensor offset from robot centre C for heading th and turnSign s
    Vec offsetRight(float th, int s) const {
        const float k = cfg_.unitsPerMm;
        const Vec h = unit(th);
        const Vec r = s > 0 ? mk(h.y, -h.x) : mk(-h.y, h.x);
        return add(mul(h, k * cfg_.sensorFwdMm), mul(r, k * cfg_.sensorRightMm));
    }
    // Left sensor offset from robot centre C (mirror of right sensor)
    Vec offsetLeft(float th, int s) const {
        return mul(offsetRight(th, s), -1.0f);
    }
    Vec offset(float th, int s) const { return offsetRight(th, s); }

    float effectiveDualOffsetRad() const {
        const Goal& g = cfg_.goals[gi_];
        if (g.taught && g.taughtDual) {   // low-goal frame of end gi_ (f_ is the ramp line in high mode)
            return wrapRad((gi_ == 0 ? fa_ : fb_).wallHeading - wrapRad(g.teachDualAng + s_ * PI_F * 0.5f));
        }
        const Goal& other = cfg_.goals[1 - gi_];
        const Frame& fo = (gi_ == 0) ? fb_ : fa_;
        if (other.taught && other.taughtDual && fo.ok) {
            return wrapRad(fo.wallHeading - wrapRad(other.teachDualAng + s_ * PI_F * 0.5f));
        }
        return cfg_.dualOffsetDeg * D2R + dualOff_;
    }

    Vec learnedRightOff() const {
        const Vec h = unit(th_);
        const Vec r = s_ > 0 ? mk(h.y, -h.x) : mk(-h.y, h.x);
        return add(mul(h, offFwd_), mul(r, offRight_));
    }

    float dualHeadingFrom(Vec R, Vec L) const {
        const Vec rv = cfg_.swapLR ? sub(L, R) : sub(R, L);
        return wrapRad(ang(rv) + s_ * PI_F * 0.5f + effectiveDualOffsetRad());
    }

    HighCfg hc;    // high-goal tuning, set by the glue before startHigh(); not persisted

    bool start(const Config& cfg, int goalIdx, uint32_t now) { simpleLow_ = false; high_ = false; pointOnly_ = false; return begin_(cfg, goalIdx, now); }

    // High goal: GOTO beside the pocket -> pocket line into the foot -> face up the ramp -> slope line to the taught
    // top -> plateau line to the turn point -> face the bin -> short move -> open jaw. Never a recovery turn on the ramp.
    // The low-goal edges are still needed: the end nearest the foot gives the corridor spine and the dual offset.
    bool startHigh(const Config& cfg, const HighGoal& hg, const HighRoute& rt, uint32_t now) {
        simpleLow_ = false; high_ = false; pointOnly_ = false;
        if (!hg.footOk || !hg.relOk || !hg.topOk) { fail("High goal not taught (foot + top + release pose)"); return false; }
        if (norm(sub(hg.topC, hg.footC)) < 400.0f * cfg.unitsPerMm) { fail("High goal: top pose too close to the foot"); return false; }
        if (rt.kFoot <= 0.2f || rt.kTop <= 0.2f) { fail("High goal: no route (field H)"); return false; }
        const Frame a = frameOf(cfg.goals[0], mk(0, 0)), b = frameOf(cfg.goals[1], mk(0, 0));
        if (!a.ok || !b.ok) { fail("Goal edges not set"); return false; }
        const int end = norm(sub(hg.footC, b.g)) < norm(sub(hg.footC, a.g)) ? 1 : 0;
        high_ = true; hg_ = hg; rt_ = rt;
        if (!begin_(cfg, end, now)) { high_ = false; return false; }
        return true;
    }
    bool startStraightA(const Config& cfg, uint32_t now) {
        high_ = false; pointOnly_ = false; simpleLow_ = true;
        if (!begin_(cfg, 0, now)) return false;
        lowStraight_.begin(cfg, now);
        return true;
    }
    bool startStraightReturn(const Config& cfg, Vec R, Vec L, uint32_t now) {
        high_ = false; pointOnly_ = false; simpleLow_ = true;
        if (!begin_(cfg, 0, now)) return false;
        lowStraight_.beginReturn(cfg,R,L,now);
        return true;
    }
    bool startPoint(const Config& cfg, Vec R, Vec L, uint32_t now) {
        simpleLow_ = false; high_ = false; pointOnly_ = true; pointTurn_ = false; pointTarget_ = mul(add(R, L), 0.5f);
        if (!begin_(cfg, 0, now)) return false;
        pointHeading_ = dualHeadingFrom(R, L);
        return true;
    }
    bool high() const { return high_; }
    int highLeg() const { return hiLeg_; }     // GOTO legs: 0 corridor end, 1 pre-foot point
    // 0 GOTO, 1 face the pocket line, 2 pocket line, 3 face up, 4 slope, 5 plateau, 6 face the bin, 7 to the release pose
    int highStage() const { return hiStage_; }
    bool highTurn() const { return hiTurn_; }
    Vec highWaypoint(int i) const {
        return i == 0 ? hiSpine_ : i == 1 ? rt_.preAxle : i == 2 ? rt_.pocketS : i == 3 ? rt_.footT : i == 4 ? hg_.topC : i == 5 ? hiTurnC_ : hg_.relC;
    }

private:
    bool begin_(const Config& cfg, int goalIdx, uint32_t now) {
        cfg_ = cfg;
        hiLeg_ = 0; hiStage_ = 0; hiOffMs_ = 0;
        s_ = cfg.turnSign >= 0 ? 1 : -1;
        if (goalIdx < 0 || goalIdx > 1) { fail("Bad goal index"); return false; }
        gi_ = goalIdx;
        fa_ = frameOf(cfg.goals[0], mk(0, 0));
        fb_ = frameOf(cfg.goals[1], mk(0, 0));
        if (!fa_.ok || !fb_.ok) { fail("Goal edges not set"); return false; }
        fieldMid_ = mul(add(fa_.g, fb_.g), 0.5f);
        fa_ = frameOf(cfg.goals[0], fieldMid_);
        fb_ = frameOf(cfg.goals[1], fieldMid_);
        f_ = gi_ == 0 ? fa_ : fb_;

        startMs_ = now; lastTick_ = now; lastViveMs_ = 0;
        haveHeading_ = false; turnSignSure_ = !cfg.learnTurnSign; flipped_ = false;
        vL_ = vR_ = 0; cmdL_ = cmdR_ = 0;
        nAvgR_ = nAvgC_ = 0; rejectsR_ = 0; haveLastR_ = false;
        kappa_ = 0; fixes_ = 0; lastMeas_ = 0; fixTh_ = 0; rotSinceFix_ = 0; agree_ = disagree_ = 0;
        trackOn_ = false; turning_ = false; retries_ = 0; check_[0] = 0;
        dualRawMs_ = dualMs_ = 0; dualA_ = 0; dualRej_ = 0; dualSign_ = true; dualSamples_ = 0;
        dualTurnOn_ = false; rotGain_ = 1.0f; rotGainN_ = 0; dualOff_ = 0;
        dualHavePrev_ = false; dualPrevMs_ = 0; signCorr_ = 0; signDisagree_ = 0; flip180_ = 0; mountFlips_ = 0;
        liveHalfSep_ = cfg_.unitsPerMm * cfg_.sensorRightMm;
        offFwd_ = cfg_.unitsPerMm * cfg_.sensorFwdMm; offRight_ = cfg_.unitsPerMm * cfg_.sensorRightMm;
        probeFwd_ = false;
        avCount_ = 0; avHitN_ = 0; avPhase_ = AvPhase::None; avReason_ = ""; frontNearMs_ = 0; blockedMs_ = 0; geoOutMs_ = 0;
        tofDeadMs_ = 0; tofDockMs_ = 0; geoHolds_ = 0; geoNote_ = nullptr; rfLostMs_ = rmLostMs_ = 0; rfSeenMs_ = 0; virtFront_ = 99999.0f; stopWhy_ = "";
        routeN_ = 0; routeI_ = 0; routeCheckMs_ = 0; routeWhy_ = "";
        straight_ = false; blockN_ = 0; alignRetryN_ = 0; creepN_ = 0;
        blockShift_ = 0; blockShiftN_ = 0; squareFirst_ = false;
        obsN_ = mapObsN_; for (int i = 0; i < 6; ++i) learn_[i] = 0;   // [KEEPOUT 12-08] temporary keepouts are per run
        stuckN_ = 0; stWinMs_ = 0; avBackMm_ = av.backMm; repeatN_ = 0; detourMm_ = 0;   // [DELIVER 12-09]
        for (int i = 0; i < 4; ++i) learn_[i] = 0;
        learnN_ = 0; tofLearnMs_ = 0;
        applyTeach();
        enter(State::Acquire, "Locking dual-Vive pose (no backup)", now);
        return true;
    }

public:
    void stop() { state_ = State::Idle; note_ = "Stopped"; }
    void fail(const char* why) { state_ = State::Fault; note_ = why; }
    bool active() const { return state_ != State::Idle && state_ != State::Done && state_ != State::Fault; }

    Output tick(const Input& in) {
        Output out;
        if (!active()) { cmdL_ = cmdR_ = 0; return out; }
        const uint32_t now = in.now;
        if (simpleLow_) {
            out = lowStraight_.tick(in);
            state_ = lowStraight_.state(); note_ = lowStraight_.note;
            C_ = lowStraight_.C; th_ = lowStraight_.th; dist_ = lowStraight_.dist; err_ = lowStraight_.err;
            haveHeading_ = lowStraight_.lastPose != 0; lastTick_ = now; dualMs_ = lowStraight_.lastPose;
            cmdL_ = out.left; cmdR_ = out.right;
            return out;
        }
        float dt = (now - lastTick_) * 0.001f;
        lastTick_ = now;
        if (dt < 0 || dt > 0.2f) dt = 0.02f;
        if (now - startMs_ > (cfg_.runTimeoutMs > pc.runBudgetMs ? cfg_.runTimeoutMs : pc.runBudgetMs)) { fail("Run timeout"); return out; }

        predict(dt);

        if (in.viveNew) {
            const bool dualValid = in.viveOk && in.leftOk && dualUpdate(mk(in.sx, in.sy), mk(in.lx, in.ly), now);
            if (in.viveOk) sampleRight(mk(in.sx, in.sy), dualValid, now);
            else if (in.leftOk) {
                // Right sensor temporarily occluded, left sensor alive -> maintain position from left sensor
                lastViveMs_ = now ? now : 1;
                if (haveHeading_) C_ = add(mk(in.lx, in.ly), learnedRightOff());   // left = C - (R - C)
            }
        }

        const bool viveFresh = lastViveMs_ && (now - lastViveMs_ <= cfg_.viveStaleMs);
        const bool needsVive = state_ != State::Release && state_ != State::Home && state_ != State::Backoff;
        if (needsVive && !viveFresh) {
            if (now - (lastViveMs_ ? lastViveMs_ : startMs_) > cfg_.viveLostMs) { fail("Vive signal lost"); return out; }
            note_ = "Waiting for Vive signal";
            stateMs_ = now;
            setCmd(0, 0, out);
            return out;
        }

        // Geofence: a pose outside the field (bad Vive sample, x/y swap) must not be steered on.
        if (needsVive && boxOk_ && C_.x != 0 && outsideMm(C_) > av.geofenceMm) {
            if (!geoOutMs_) geoOutMs_ = now ? now : 1;
            if (now - geoOutMs_ > av.geofenceFailMs) { fail("Vive position outside the field (check base station / H)"); return out; }
            if (!geoNote_) geoNote_ = note_;
            note_ = "Vive position outside the field: holding";
            ++geoHolds_;
            setCmd(0, 0, out);
            return out;
        }
        geoOutMs_ = 0;
        if (geoNote_) { note_ = geoNote_; geoNote_ = nullptr; }
        virtFront_ = virtualFrontMm();
        if (stuckCheck(now, dt)) { if (!active()) return out; setCmd(0, 0, out); return out; }   // [DELIVER 12-09]
        if (state_ == State::Goto || state_ == State::Merge || state_ == State::Approach || state_ == State::Avoid) learnFromSideTof(in, now);

        switch (state_) {
            case State::Avoid:
                avoidTick(in, out, now, dt);
                break;

            case State::Acquire: {
                setCmd(0, 0, out);
                // Dual Vive locked -> zero backup! Route immediately via corridor spine or direct approach.
                if (haveHeading_ && dualSamples_ >= 2) {
                    routeFromCurrentPose(now);
                    break;
                }
                // After 350 ms without dual sensors, if single sensor is alive, use short straight probe for heading
                if (now - stateMs_ >= 350) {
                    if (haveHeading_) {
                        routeFromCurrentPose(now);
                    } else {
                        // Prefer probing forward if front ToF is open (>320 mm or 9999), else back up
                        probeFwd_ = (in.frontMm == 9999 || in.frontMm == 0 || in.frontMm > 320);
                        enter(State::Probe, probeFwd_ ? "Single-Vive fallback: moving forward for heading"
                                                      : "Single-Vive fallback: backing up for heading", now);
                    }
                }
                break;
            }

            case State::Probe: {
                // If dual Vive comes online during fallback probe, immediately switch to direct navigation!
                if (dualOn() && haveHeading_) {
                    routeFromCurrentPose(now);
                    break;
                }
                const float moved = movedMm();
                if (haveHeading_ && moved >= cfg_.probeMm) {
                    routeFromCurrentPose(now);
                    break;
                }
                if (now - stateMs_ > straightTimeMs(cfg_.probeMm, cfg_.probeCps)) {
                    fail(haveHeading_ ? "Single-Vive probe too short" : "No heading: Vive did not see robot move");
                    break;
                }
                const float v = probeFwd_ ? cfg_.probeCps : -cfg_.probeCps;
                setCmd(v, v, out);
                break;
            }

            case State::Merge: {
                // Pull out from obstacle/bridge zone onto the clear central corridor spine (y ~3935)
                float latOffMm = 0, remLongMm = 0;
                const Vec wp = mergeTarget(latOffMm, remLongMm);
                const Vec d = sub(wp, C_);
                dist_ = norm(d) / cfg_.unitsPerMm;
                err_ = wrapRad(ang(d) - th_);

                if (avoidTrigger(in, now)) break;
                if (latOffMm < 110.0f || remLongMm < 340.0f || dist_ < 85.0f) {
                    // Seamlessly transition to Goto without stopping the wheels
                    state_ = State::Goto;
                    note_ = "On corridor lane: driving to pre-goal point";
                    stateMs_ = now;
                } else if (turning_ ? fabsf(err_) > cfg_.turnExitDeg * D2R : fabsf(err_) > cfg_.turnEnterDeg * D2R) {
                    if (turnBlocked(in, err_) && avoidTrigger(in, now, true)) break;
                    turnInPlace(err_, out, now);
                    break;
                } else {
                    endTurn();
                    drive(cfg_.cruiseCps * 0.9f, err_, cfg_.maxTurnRate, out);
                    break;
                }
                [[fallthrough]];
            }

            case State::Goto: {
                if (goalFrontOk(pc.goalFirstGotoDeg)) {   // [GOALFIRST 12-08] in front of the goal now: go in
                    straight_ = false; routeN_ = 0; routeI_ = 0; routeWhy_ = "goal first";
                    enter(State::Approach, "In front of the goal: driving in", now);
                    break;
                }
                if (!straight_) routeShortcut(now);
                const bool interm = routeInterm();
                const Vec tgt = gotoTarget();
                // high goal, beside the pocket: steer the axle (turn centre) there; C is 115 mm ahead in whatever heading
                const Vec from = (high_ && hiLeg_ == 1) ? sub(C_, mul(unit(th_), hc.axleToCMm * kNow())) : C_;
                const Vec d = sub(tgt, from);
                dist_ = norm(d) / kNow();
                err_ = wrapRad((high_ && hiLeg_ == 1 ? measHeadingOf(d) : ang(d)) - th_);
                lineErrors();

                if (pointOnly_ && (pointTurn_ || norm(sub(pointTarget_, C_)) / kNow() <= 60.0f)) {
                    pointTurn_ = true;
                    err_ = wrapRad(pointHeading_ - th_);
                    if (fabsf(err_) <= 15.0f * D2R) {
                        setCmd(0, 0, out);
                        enter(State::Done, "Returned and facing cube area", now);
                    } else turnInPlace(err_, out, now);
                    break;
                }
                if (interm) {   // [ROUTE 12-08] corner waypoint: switch to the next one without stopping
                    const Vec next = routeI_ + 1 < routeN_ ? route_[routeI_ + 1] : approachPoint();
                    if (dist_ < pc.wpNearMm || (dist_ < pc.wpArriveMm && legOk(C_, next, true, routeI_ + 1 >= routeN_))) { ++routeI_; break; }
                } else if (high_) {
                    const float legTol = hiLeg_ == 0 ? 2.0f * cfg_.arriveMm : hc.preArriveMm;
                    if (dist_ < legTol || (dist_ < 2.2f * legTol && fabsf(err_) > 75.0f * D2R)) {
                        if (hiLeg_ == 0) {   // keep rolling: corridor end -> beside the pocket
                            hiLeg_ = 1; note_ = "Corridor end: driving to the side of the ramp pocket";
                            break;
                        }
                        hiStage_ = 1; setHighFrame();
                        enter(State::Face, "Beside the ramp pocket: turning onto the pocket line", now);
                        break;
                    }
                } else if (!pointOnly_ && (dist_ < cfg_.arriveMm || (dist_ < 2.2f * cfg_.arriveMm && fabsf(err_) > 75.0f * D2R))) {
                    enter(State::Face, "Squaring up to face the low goal", now);
                    break;
                }
                if (!turning_ && avoidTrigger(in, now)) break;
                if (straight_) {   // [STRAIGHT 12-08] never turn in place: steer while rolling, give up if it gets large
                    if (fabsf(err_) > pc.straightQuitDeg * D2R) {
                        straight_ = false; routeFromCurrentPose(now);
                        note_ = "Straight run drifted off: normal route";
                        break;
                    }
                    float v = cfg_.cruiseCps;
                    if (dist_ < 340.0f) v = cfg_.approachCps + (cfg_.cruiseCps - cfg_.approachCps) * clampf(dist_ / 340.0f, 0.0f, 1.0f);
                    drive(v, err_, cfg_.maxTurnRate, out);
                    break;
                }
                if (turning_ ? fabsf(err_) > cfg_.turnExitDeg * D2R : fabsf(err_) > cfg_.turnEnterDeg * D2R) {
                    if (!turning_ && escapeFromSweep(in, out)) break;   // [ROUTE 12-08] the turn would hit the bridge / a bin
                    if (turnBlocked(in, err_) && avoidTrigger(in, now, true)) break;
                    turnInPlace(err_, out, now);
                } else {
                    endTurn();
                    float v = cfg_.cruiseCps;
                    if (!interm && dist_ < 340.0f) {
                        const float slow = cfg_.approachCps;
                        v = slow + (cfg_.cruiseCps - slow) * clampf(dist_ / 340.0f, 0.0f, 1.0f);
                    }
                    drive(v, err_, cfg_.maxTurnRate, out);
                }
                break;
            }

            case State::Face: {
                lineErrors();
                err_ = wrapRad(targetWallHeading_ - th_);
                if (fabsf(err_) <= cfg_.faceTolDeg * D2R) {
                    endTurn();
                    setCmd(0, 0, out);
                    if (!faceOkMs_) faceOkMs_ = now ? now : 1;
                    if (now - faceOkMs_ >= 200) {
                        if (high_) {
                            const char* why = "Facing the bin: moving to the release pose";
                            if (hiStage_ == 1) why = "On the pocket line: driving in to the ramp foot";
                            else if (hiStage_ == 3) { applyHigh(); why = "Aligned: climbing the ramp to the top"; }   // fresh dual offset
                            ++hiStage_; setHighFrame();
                            enter(State::Approach, why, now);
                        } else {
                            enter(State::Approach, "Aligned: gliding into low goal on centre line", now);
                        }
                    }
                } else {
                    faceOkMs_ = 0;
                    // [DELIVER 12-09] the turn would sweep the body into the bridge / a bin: roll straight first
                    if (!high_ && !turning_ && escapeFromSweep(in, out)) break;
                    turnInPlace(err_, out, now);
                }
                if (now - stateMs_ > 12000) fail("Timeout facing the goal wall");
                break;
            }

            case State::Approach: {
                if (high_) { climbTick(in, out, now); break; }
                lineErrors();
                // Pure-pursuit along the goal approach axis (-approachNormal_ through linePoint_)
                const Vec P0 = add(linePoint_, mul(approachTangent_, approachLineOffMm() * pc.kRaw));   // [DELIVER 12-09]
                err_ = approachErr();

                // Docking: the front ToF (nose clearance, drift-free) ends the approach; the Vive along-distance gates
                // it (a reading far from the wall is an obstacle, not the goal wall) and is only a backstop.
                const int tofStop = dockTofMm();
                const bool tofNum = in.frontMm >= 1 && in.frontMm <= 2000;
                if (in.frontMm == 0) { if (!tofDeadMs_) tofDeadMs_ = now ? now : 1; } else tofDeadMs_ = 0;
                const bool tofAlive = !tofDeadMs_ || now - tofDeadMs_ < 300;
                const bool nearWall = along_ <= stopMm_ + av.dockGateMm;
                if (tofNum && in.frontMm <= tofStop && nearWall) { if (!tofDockMs_) tofDockMs_ = now ? now : 1; }
                else tofDockMs_ = 0;
                const bool tofHit = tofDockMs_ && now - tofDockMs_ >= 60;   // two ToF frames
                // [FOREAFT 12-08 night] creeping in after a short dock: the Vive backstop may give 60 mm more per creep
                const float viveStop = (tofAlive ? stopMm_ + av.viveBackstopMm : stopMm_) - (high_ ? 0.0f : 60.0f * creepN_);
                // pushing on the wall: the along-distance stops falling although the wheels are driven forward.
                // Only believed when the ToF agrees (no reading, or the nose already close): the Vive scale near
                // the far end is compressed (~0.65 in the 12-07 H), so a slow approach can look like a stall.
                if (!dockRefMs_ || along_ < dockRefAlong_ - 8.0f) { dockRefMs_ = now ? now : 1; dockRefAlong_ = along_; }
                const bool tofAgrees = !tofAlive || !tofNum || in.frontMm <= av.dockStallTofMm;
                const bool stalled = tofAgrees && along_ <= stopMm_ + 200.0f && now - dockRefMs_ >= av.dockStallMs;
                if (tofHit || along_ <= viveStop || stalled) {
                    setCmd(0, 0, out);
                    stopWhy_ = tofHit ? "tof" : stalled ? "stall" : (tofAlive ? "vive-backstop" : "vive");
                    enter(State::Settle, tofHit ? "Docked on the front ToF" : stalled ? "Docked: stopped moving at the wall" :
                          tofAlive ? "Vive backstop reached (ToF never saw the wall close)" : "Reached Vive release distance (no ToF)", now);
                    break;
                }
                // something in front while the Vive says the wall is still far: obstacle / robot in the mouth
                if (tofNum && in.frontMm <= av.trigMm && !nearWall) {
                    setCmd(0, 0, out);
                    if (!blockedMs_) blockedMs_ = now ? now : 1;
                    note_ = "Something in front of the goal: waiting";
                    if (now - blockedMs_ > av.blockedMs) {
                        blockedMs_ = 0;
                        if (!high_) {   // [BLOCKSHIFT 12-08] never repeat the same blocked line
                            if (blockShiftN_ >= pc.blockShiftMax) { fail("Goal approach blocked again after shifting the line: stopped"); break; }
                            ++blockShiftN_; squareFirst_ = true;
                            if (addKeepout(in.frontMm)) {   // [KEEPOUT 12-08] what the ToF sees goes on the map, the
                                applyTeach();               // pre-goal point moves to the clear side of it
                                retryOrFail("Goal approach blocked: marked it on the map, new pre-goal point on the open side", now);
                            } else {   // no room for another keepout: old fixed shift
                                const float k = kNow();
                                const Vec hit = add(C_, mul(unit(th_), (av.noseFromCMm + (float)in.frontMm) * k));
                                const float side = dot(sub(hit, linePoint_), approachTangent_) / k - (apShiftMm_ + blockShift_);
                                blockShift_ += (side > 0 ? -1.0f : 1.0f) * pc.blockShiftStepMm;
                                retryOrFail("Goal approach blocked: line shifted 100 mm", now);
                            }
                        } else retryOrFail("Goal approach blocked", now);
                    }
                    break;
                }
                blockedMs_ = 0;
                if (fabsf(err_) > (along_ - stopMm_ > 250.0f ? pc.approachFailFarDeg : 48.0f) * D2R) {   // [GOALFIRST 12-08]
                    retryOrFail("Drifted off goal centre line", now);
                    break;
                }
                float v = cfg_.approachCps;
                float rem = along_ - viveStop;
                if (tofNum && nearWall) rem = fminf(rem, (float)(in.frontMm - tofStop));
                if (rem < av.dockSlowMm) v = clampf(cfg_.minCps + (cfg_.approachCps - cfg_.minCps) * (rem / av.dockSlowMm), cfg_.minCps, cfg_.approachCps);
                else if (!high_ && pc.farCps > cfg_.approachCps && (!tofNum || in.frontMm > 250))   // [SPEED 12-08] far part faster
                    v = cfg_.approachCps + (pc.farCps - cfg_.approachCps) * clampf((rem - pc.farUntilMm) / 120.0f, 0.0f, 1.0f);
                if (planOn()) {   // [ROUTE 12-08] right side scraping the bridge / a bin stand: steer away (left)
                    const float rf = tofVal(in.rfMm), rm = tofVal(in.rmMm);
                    const float side = fminf(rf >= 0 ? rf : 1e4f, rm >= 0 ? rm : 1e4f);
                    if (side < pc.sideTofMm) err_ += s_ * 0.12f * clampf((pc.sideTofMm - side) / 20.0f, 0.3f, 1.0f);
                }
                drive(v, err_, cfg_.maxTurnRate, out);
                break;
            }

            case State::Settle: {
                setCmd(0, 0, out);
                if (now - stateMs_ < cfg_.settleMs) break;
                lineErrors();
                // [FOREAFT 12-08 night] left/right may be off by up to latTolMm (50), but front/back must be right: the
                // front ToF (drift-free) must read the taught dock distance (+ foreAftTolMm), or the nose is pushing on
                // the wall (stall). Short -> creep in again (not a retry). ToF silent (0) -> cannot check, accept.
                if (!high_) {
                    const bool num = in.frontMm >= 1 && in.frontMm <= 2000;
                    const bool foreAftOk = !num || in.frontMm <= dockTofMm() + (int)pc.foreAftTolMm ||
                                           (stopWhy_[0] == 's' && in.frontMm <= dockTofMm() + 40);
                    if (!foreAftOk) {
                        if (creepN_ < pc.foreAftCreeps) { ++creepN_; enter(State::Approach, "Not fully in the goal yet (front ToF): creeping in", now); break; }
                        formatCheck("OUT");
                        retryOrFail("Could not get fully into the goal (front ToF)", now);
                        break;
                    }
                }
                const bool ok = fabsf(cubeLat_) <= cfg_.latTolMm && fabsf(psi_) <= cfg_.headTolDeg * D2R;
                formatCheck(ok ? "OK" : "OUT");
                if (high_) {   // never manoeuvre on the ramp: the check is only logged
                    enter(State::Release, ok ? "At the release pose: opening jaw" : "Release pose (outside tolerance, logged): opening jaw", now);
                    out.grip = Grip::OpenJaw;
                } else if (ok) {
                    enter(State::Release, "In goal mouth: opening jaw to score", now);
                    out.grip = Grip::OpenJaw;
                } else if (pc.alignRetries >= 0 && alignRetryN_ >= pc.alignRetries) {   // [RELAX 12-08 night]
                    enter(State::Release, "Docked in the goal mouth (not perfectly aligned): opening jaw anyway", now);
                    out.grip = Grip::OpenJaw;
                } else {
                    ++alignRetryN_;
                    retryOrFail("Alignment outside tolerance", now);
                }
                break;
            }

            case State::Retreat: {
                const float moved = movedMm();
                if (moved >= cfg_.retryBackMm || now - stateMs_ > straightTimeMs(cfg_.retryBackMm, cfg_.approachCps)) {
                    enter(State::Goto, "Retry: returning to pre-goal centre line", now);
                    break;
                }
                setCmd(-cfg_.approachCps, -cfg_.approachCps, out);
                break;
            }

            case State::Release: {
                setCmd(0, 0, out);
                if (in.jawOpenDone && !jawDoneMs_) jawDoneMs_ = now ? now : 1;
                if ((jawDoneMs_ && now - jawDoneMs_ >= 350) || now - stateMs_ > 2200) {
                    enter(State::Backoff, !high_ ? "Cube released: backing away from goal" :
                          hiTurn_ ? "Cube released: backing away from the bin" : "Cube released: backing down the ramp", now);
                }
                break;
            }

            case State::Backoff: {
                const float moved = viveFresh ? movedMm() : 0.0f;
                const float back = !high_ ? cfg_.backoffMm : hiTurn_ ? hiRelIn_ : hc.backoffMm;   // turned: back to the turn point only
                if (moved >= back || now - stateMs_ > straightTimeMs(back, cfg_.approachCps)) {
                    setCmd(0, 0, out);
                    if (!high_) {   // [RELAX 12-08 night] low goal: jaw stays open, gripper not homed, just backed off
                        state_ = State::Done; note_ = "Scored in low goal! (jaw left open, gripper not homed)";
                        break;
                    }
                    enter(State::Home, "Lowering gripper to home", now);
                    out.grip = Grip::Home;
                    break;
                }
                setCmd(-cfg_.approachCps, -cfg_.approachCps, out);
                break;
            }

            case State::Home: {
                setCmd(0, 0, out);
                if (in.homeDone || now - stateMs_ > 3800) {
                    state_ = State::Done;
                    note_ = high_ ? "Released at the high goal!" : "Scored in low goal!";
                }
                break;
            }

            default: break;
        }
        return out;
    }

    // ---- telemetry
    State state() const { return state_; }
    const char* note() const { return note_; }
    int turnSign() const { return s_; }
    bool turnSignLearned() const { return turnSignSure_; }
    bool turnSignFlipped() const { return flipped_; }
    bool haveHeading() const { return haveHeading_; }
    bool dualOn() const { return dualMs_ && (lastTick_ - dualMs_ < 350); }
    bool dualSignDecided() const { return dualSign_; }
    uint32_t dualSamples() const { return dualSamples_; }
    float rotGain() const { return rotGain_; }
    float dualOffDeg() const { return effectiveDualOffsetRad() * R2D; }
    float headingDeg() const { return th_ * R2D; }
    Vec centre() const { return C_; }
    Vec approachTarget() const { return approachPoint(); }
    Vec sensor() const { return avgR(); }
    float errDeg() const { return err_ * R2D; }
    float distMm() const { return dist_; }
    float alongMm() const { return along_; }
    float cubeLatMm() const { return cubeLat_; }
    float psiDeg() const { return psi_ * R2D; }
    int retries() const { return retries_; }
    int goalIndex() const { return gi_; }
    const char* lastCheck() const { return check_; }
    int16_t cmdLeft() const { return (int16_t)cmdL_; }
    int16_t cmdRight() const { return (int16_t)cmdR_; }
    const Frame& frame() const { return f_; }
    float stopMm() const { return stopMm_; }
    float latTrim() const { return latTrim_; }
    float biasDegPerM() const { return kappa_ * 1000.0f * R2D; }
    int fixes() const { return fixes_; }
    int mountFlips() const { return mountFlips_; }
    int avoidCount() const { return avCount_; }
    uint32_t geofenceHolds() const { return geoHolds_; }   // ticks held because the Vive pose was outside the field
    const char* avoidPhase() const { return avPhaseName(avPhase_); }
    float virtualFrontMm() const { return virtFrontAt(C_, th_); }
    const char* dockStop() const { return stopWhy_; }   // "tof" / "stall" / "vive-backstop" / "vive" / ""
    int dockTofMm() const {
        if (high_) return (hg_.relTofMm > 0 && (hiStage_ == 7 || (!hiTurn_ && hiStage_ == 5))) ? hg_.relTofMm + 3 : 0;
        const Goal& g = cfg_.goals[gi_];
        if (g.taught && g.teachTofMm > 0) return g.teachTofMm + 3;
        return cfg_.tofStopMm > 0 ? cfg_.tofStopMm : av.dockTofMm;
    }   // times the L/R 180 deg ambiguity was corrected this run

    // Release-pose numbers from a taught pose (prefers dual midpoint teachC when available, else teachS).
    static bool teachNumbers(const Config& cfg, int gi, Vec teachS, float& alongMm, float& latMm) {
        Frame fa = frameOf(cfg.goals[0], mk(0, 0)), fb = frameOf(cfg.goals[1], mk(0, 0));
        if (!fa.ok || !fb.ok) return false;
        const Vec mid = mul(add(fa.g, fb.g), 0.5f);
        const Frame f = frameOf(cfg.goals[gi], mid);
        Controller c; c.cfg_ = cfg;
        const int s = cfg.turnSign >= 0 ? 1 : -1;
        const Goal& g = cfg.goals[gi];
        const Vec C = (g.taughtDual && norm(g.teachC) > 100.0f) ? g.teachC : sub(teachS, c.offsetRight(f.wallHeading, s));
        alongMm = dot(sub(C, f.g), f.n) / cfg.unitsPerMm;
        latMm = dot(sub(C, f.g), f.t) / cfg.unitsPerMm;
        return true;
    }

    // Auto-compute dualOffsetDeg when the robot stands facing goal gi during Teach
    static bool calibrateDualOffsetFromTeach(const Config& cfg, int gi, float measuredDualAngRad, float& outOffsetDeg) {
        Frame fa = frameOf(cfg.goals[0], mk(0, 0)), fb = frameOf(cfg.goals[1], mk(0, 0));
        if (!fa.ok || !fb.ok) return false;
        const Vec mid = mul(add(fa.g, fb.g), 0.5f);
        const Frame f = frameOf(cfg.goals[gi], mid);
        const int s = cfg.turnSign >= 0 ? 1 : -1;
        const float base = wrapRad(measuredDualAngRad + s * PI_F * 0.5f);
        outOffsetDeg = wrapRad(f.wallHeading - base) * R2D;
        return true;
    }

private:
    const Goal& goal() const { return cfg_.goals[gi_]; }

    // ================= obstacle avoidance (right-hand wall following, port of WP17 wall_patrol.h) =================
    enum class AvPhase : uint8_t { None, Back, Pivot, Follow, Roll, Outer, Seek, Pass, Hold, BackOut };
    static const char* avPhaseName(AvPhase p) {
        switch (p) {
            case AvPhase::Back: return "back"; case AvPhase::Pivot: return "pivot"; case AvPhase::Follow: return "follow";
            case AvPhase::Roll: return "roll"; case AvPhase::Outer: return "outer"; case AvPhase::Seek: return "seek";
            case AvPhase::Pass: return "pass"; case AvPhase::Hold: return "hold"; case AvPhase::BackOut: return "backout";
            default: return "-";
        }
    }
    static float tofVal(int mm) { return mm >= 1 && mm <= 2000 ? (float)mm : (mm == 9999 ? 1e4f : -1.0f); }   // -1 unknown, 1e4 open
    Vec rightOf(Vec h) const { return s_ > 0 ? mk(h.y, -h.x) : mk(-h.y, h.x); }   // physical right in controller coords
    float physTurned() const { return s_ * wrapRad(th_ - avTh0_); }                // physical CCW turn since phase start

    // ---- [ROUTE 12-08] geometry (Vive units in, real mm out)
    static float ptSegDist(Vec p, Vec a, Vec b) {
        const Vec ab = sub(b, a); const float L2 = dot(ab, ab);
        const float t = L2 > 1e-6f ? clampf(dot(sub(p, a), ab) / L2, 0.0f, 1.0f) : 0.0f;
        return norm(sub(p, add(a, mul(ab, t))));
    }
    static float cross2(Vec a, Vec b) { return a.x * b.y - a.y * b.x; }
    static bool segsCross(Vec a, Vec b, Vec c, Vec d) {
        const float d1 = cross2(sub(b, a), sub(c, a)), d2 = cross2(sub(b, a), sub(d, a));
        const float d3 = cross2(sub(d, c), sub(a, c)), d4 = cross2(sub(d, c), sub(b, c));
        return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
    }
    static float segSegDist(Vec a, Vec b, Vec c, Vec d) {
        if (segsCross(a, b, c, d)) return 0.0f;
        return fminf(fminf(ptSegDist(a, c, d), ptSegDist(b, c, d)), fminf(ptSegDist(c, a, b), ptSegDist(d, a, b)));
    }
    static bool inPoly(Vec p, const Obstacle& o) {
        int pos = 0, neg = 0;
        for (int i = 0; i < o.n; ++i) {
            const float c = cross2(sub(o.p[(i + 1) % o.n], o.p[i]), sub(p, o.p[i]));
            if (c > 0) ++pos; else if (c < 0) ++neg;
        }
        return pos == 0 || neg == 0;
    }
    static float segPolyDist(Vec a, Vec b, const Obstacle& o) {
        if (inPoly(a, o) || inPoly(b, o)) return 0.0f;
        float best = 1e9f;
        for (int i = 0; i < o.n; ++i) best = fminf(best, segSegDist(a, b, o.p[i], o.p[(i + 1) % o.n]));
        return best;
    }
    // clearance (real mm) of the robot body swept along the segment a-b: distance - half width (- margin)
    float segClearMm(Vec a, Vec b, bool withMargin) const {
        float best = 1e9f;
        for (int i = 0; i < obsN_; ++i)
            best = fminf(best, segPolyDist(a, b, obs_[i]) / pc.kRaw - pc.halfWidthMm - learn_[i] - (withMargin ? obs_[i].marginMm + detourMm_ : 0.0f));
        return best;
    }
    float ptClearMm(Vec p, bool withMargin) const { return segClearMm(p, p, withMargin); }
    bool planOn() const { return pc.enabled && obsN_ > 0; }
    bool planActive() const { return planOn() && !(high_ && hiLeg_ >= 1); }
    bool routeInterm() const { return planActive() && routeI_ < routeN_; }
    Vec gotoTarget() const { return routeInterm() ? route_[routeI_] : approachPoint(); }

    // a straight move from a to b is allowed if the body keeps the margin, or (when it starts / ends tight) does not
    // get closer than it already is at the tight end
    bool legOk(Vec a, Vec b, bool aTight, bool bTight) const {
        float thr = 0.0f;
        if (aTight) thr = fminf(thr, ptClearMm(a, true) - 10.0f);
        if (bTight) thr = fminf(thr, ptClearMm(b, true) - 10.0f);
        return segClearMm(a, b, true) >= thr;
    }

    // low goal: come in along the approach line through a point preLineMm further out (if that point is reachable
    // and the robot is not already between it and the approach point)
    void planRoute(Vec S, Vec G) {
        const Vec pre = add(G, mul(approachNormal_, pc.preLineMm * cfg_.unitsPerMm));
        const bool usePre = !high_ && planActive() && dot(sub(S, G), approachNormal_) > 0.8f * pc.preLineMm * cfg_.unitsPerMm;
        if (usePre && legOk(pre, G, true, true) && ptClearMm(pre, true) > ptClearMm(G, true) - 30.0f) {
            planRouteTo(S, pre);
            if (routeN_ < 16) route_[routeN_++] = pre;
            return;
        }
        planRouteTo(S, G);
    }

    // shortest polyline S -> G over the inflated obstacle corners (Dijkstra on <= 26 nodes)
    void planRouteTo(Vec S, Vec G) {
        routeN_ = 0; routeI_ = 0; routeCheckMs_ = 0;
        if (!planActive()) { routeWhy_ = ""; return; }
        if (legOk(S, G, true, true)) { routeWhy_ = "direct"; return; }   // (G may be the pre-line point: kept by planRoute)
        Vec node[26]; int n = 0;
        node[n++] = S; node[n++] = G;
        for (int k = 0; k < obsN_; ++k) {
            const Obstacle& o = obs_[k];
            float area = 0; for (int i = 0; i < o.n; ++i) area += cross2(o.p[i], o.p[(i + 1) % o.n]);
            const float w = area > 0 ? 1.0f : -1.0f;   // CCW: outward normal of edge e = (e.y, -e.x)
            for (int i = 0; i < o.n && n < 26; ++i) {
                const Vec v = o.p[i], e1 = sub(v, o.p[(i + o.n - 1) % o.n]), e2 = sub(o.p[(i + 1) % o.n], v);
                const Vec n1 = unit(ang(mk(w * e1.y, -w * e1.x))), n2 = unit(ang(mk(w * e2.y, -w * e2.x)));
                const Vec bis = unit(ang(add(n1, n2)));
                const float c = fmaxf(0.35f, dot(bis, n1));
                const Vec q = add(v, mul(bis, (pc.halfWidthMm + o.marginMm + learn_[k] + detourMm_ + pc.nodeExtraMm) * pc.kRaw / c));
                if (ptClearMm(q, true) < -1.0f) continue;                                   // inside another obstacle
                if (boxOk_ && outsideMm(q) * cfg_.unitsPerMm / pc.kRaw > -(pc.halfWidthMm + 20.0f)) continue;   // off the field
                node[n++] = q;
            }
        }
        float dist[26]; int prev[26]; bool done[26];
        for (int i = 0; i < n; ++i) { dist[i] = 1e18f; prev[i] = -1; done[i] = false; }
        dist[0] = 0;
        for (;;) {
            int u = -1;
            for (int i = 0; i < n; ++i) if (!done[i] && dist[i] < 1e17f && (u < 0 || dist[i] < dist[u])) u = i;
            if (u < 0 || u == 1) break;
            done[u] = true;
            for (int v = 0; v < n; ++v) {
                if (done[v] || v == u) continue;
                const float dv = dist[u] + norm(sub(node[v], node[u]));
                if (dv >= dist[v]) continue;
                if (!legOk(node[u], node[v], u <= 1, v <= 1)) continue;
                dist[v] = dv; prev[v] = u;
            }
        }
        if (prev[1] < 0) { routeWhy_ = "no clear path: direct"; return; }
        int chain[26], m = 0;
        for (int v = prev[1]; v > 0 && m < 26; v = prev[v]) chain[m++] = v;
        for (int i = m - 1; i >= 0 && routeN_ < 16; --i) route_[routeN_++] = node[chain[i]];
        routeWhy_ = "around obstacles";
    }

    // body clearance (real mm) during an in-place turn by err (about the axle), worst sampled pose
    float sweepClearMm(float err) const {
        const float a2c = 115.0f * pc.kRaw;
        const Vec axle = sub(C_, mul(unit(th_), a2c));
        float worst = 1e9f;
        const int n = 1 + (int)(fabsf(err) / (6.0f * D2R));
        for (int i = 1; i <= n; ++i) {
            const float th = th_ + err * i / n;
            worst = fminf(worst, bodyClearMm(add(axle, mul(unit(th), a2c)), th));
        }
        return worst;
    }
    // GOTO before an in-place turn: if the sweep gets closer to the bridge / a bin than sweepMinMm (and closer than
    // now), roll straight (forward or back, whichever opens the gap) first
    bool escapeFromSweep(const Input& in, Output& out) {
        if (!planActive()) return false;
        const float cur = bodyClearMm(C_, th_);
        if (sweepClearMm(err_) >= fminf(pc.sweepMinMm, cur - 5.0f) || escapeMm_ >= pc.escapeMaxMm) return false;
        const Vec h = unit(th_);
        const float fwd = bodyClearMm(add(C_, mul(h, 60.0f * pc.kRaw)), th_), back = bodyClearMm(sub(C_, mul(h, 60.0f * pc.kRaw)), th_);
        const float f = tofVal(in.frontMm);
        int dir = fwd > back ? 1 : -1;
        if (dir > 0 && f >= 0 && f < 150.0f) dir = -1;
        endTurn();
        setCmd(dir * cfg_.approachCps, dir * cfg_.approachCps, out);
        escapeMm_ += cfg_.approachCps * cfg_.mmPerCount * 0.02f;   // ~one 20 ms tick
        note_ = dir > 0 ? "Too close to the bridge / a bin to turn: rolling forward first" : "Too close to the bridge / a bin to turn: backing out first";
        return true;
    }

    // GOTO: skip a waypoint once the next one (or the approach point) is directly reachable
    void routeShortcut(uint32_t now) {
        if (!routeInterm() || now - routeCheckMs_ < 250) return;
        routeCheckMs_ = now ? now : 1;
        const Vec next = routeI_ + 1 < routeN_ ? route_[routeI_ + 1] : approachPoint();
        if (legOk(C_, next, true, routeI_ + 1 >= routeN_)) ++routeI_;
    }

    // low goal: move the release line along the wall away from an obstacle that is closer than relClearMm
    void shiftReleaseFromObstacles() {
        relShiftMm_ = 0;
        if (!planOn() || high_) return;
        const float u = cfg_.unitsPerMm, k = pc.kRaw;
        const float mouthHalf = 0.5f * norm(sub(goal().e2, goal().e1)) / k;
        const float maxShift = fmaxf(0.0f, mouthHalf - pc.cubeHalfMm - pc.mouthEdgeMm);
        const float th = ang(mul(approachNormal_, -1.0f));
        auto relC = [&](float shiftMm) {
            return add(add(f_.g, mul(approachNormal_, stopMm_ * u)), mul(approachTangent_, latTrim_ * u + shiftMm * k));
        };
        const float c0 = bodyClearMm(relC(0), th);
        if (c0 >= pc.relClearMm) return;
        const int dir = bodyClearMm(relC(5.0f), th) >= bodyClearMm(relC(-5.0f), th) ? 1 : -1;
        const float lim = fmaxf(0.0f, maxShift - dir * latTrim_ * u / k);   // cube stays inside the mouth
        float s = 0;
        while (s < lim && bodyClearMm(relC(dir * s), th) < pc.relClearMm) s += 2.0f;
        s = fminf(s, lim);
        relShiftMm_ = dir * s;
        latTrim_ += dir * s * k / u;
        linePoint_ = add(f_.g, mul(approachTangent_, latTrim_ * u));
    }

    // [DELIVER 12-09] low goal: the pre-goal point (and the start of the approach line) moves along the wall away
    // from an obstacle closer than apClearMm. Goal B's line runs ~35 mm from the bridge side and the FACE turn there
    // used to sweep the body into it. APPROACH blends the offset out over the last part (see approachLineOffMm()).
    void shiftApproachFromObstacles() {
        apShiftMm_ = 0;
        if (!planOn() || high_ || pc.apClearMm <= 0) return;
        const float th = ang(mul(approachNormal_, -1.0f));
        const Vec base = add(linePoint_, mul(approachNormal_, cfg_.approachMm * cfg_.unitsPerMm));
        auto P = [&](float sMm) { return add(base, mul(approachTangent_, sMm * pc.kRaw)); };
        const float need = pc.apClearMm + detourMm_, maxS = pc.apShiftMaxMm + detourMm_;   // [DELIVER 12-09] wider after repeats
        if (bodyClearMm(P(0), th) >= need) return;
        const int dir = bodyClearMm(P(5.0f), th) >= bodyClearMm(P(-5.0f), th) ? 1 : -1;
        float s = 0;
        while (s < maxS && bodyClearMm(P(dir * s), th) < need) s += 5.0f;
        s = fminf(s, maxS);
        if (boxOk_) while (s > 0 && outsideMm(P(dir * s)) * cfg_.unitsPerMm / pc.kRaw > -(pc.halfWidthMm + 40.0f)) s -= 5.0f;
        apShiftMm_ = dir * s;
    }
    // inward offset (real mm along approachTangent_) of the APPROACH pursuit line at the current along-distance
    float approachLineOffMm() const {
        const float sh = apShiftMm_ + blockShift_;   // [BLOCKSHIFT 12-08]
        if (sh == 0.0f) return 0.0f;
        const float a = along_ - stopMm_;
        const float span = fmaxf(pc.apHoldMm - pc.apMergeMm, 1.0f);
        return sh * clampf((a - pc.apMergeMm) / span, 0.0f, 1.0f);
    }
    // physical side of the nearest mapped obstacle (+1 left, -1 right, 0 none within nearMm of the body)
    int nearestObstacleSide(float nearMm) const {
        if (!planOn()) return 0;
        float best = 1e9f; Vec bp;
        for (int o = 0; o < obsN_; ++o) for (int i = 0; i < obs_[o].n; ++i) {
            const Vec a = obs_[o].p[i], b = obs_[o].p[(i + 1) % obs_[o].n], ab = sub(b, a);
            const float L2 = dot(ab, ab);
            const float t = L2 > 1e-6f ? clampf(dot(sub(C_, a), ab) / L2, 0.0f, 1.0f) : 0.0f;
            const Vec q = add(a, mul(ab, t));
            const float d = norm(sub(q, C_));
            if (d < best) { best = d; bp = q; }
        }
        if (best / pc.kRaw - pc.halfWidthMm > nearMm) return 0;
        return s_ * wrapRad(ang(sub(bp, C_)) - th_) >= 0 ? 1 : -1;
    }
    // AVOID pivot direction: +1 left (then follow it on the right), -1 right (then pass it on the left).
    // [DELIVER 12-09] used to be always left: with the bridge on the LEFT (driving toward goal A) that turned the nose
    // straight into it (run_01 12-08).
    int awayDir() const { return nearestObstacleSide(250.0f) > 0 ? -1 : 1; }

    // [DELIVER 12-09] break the "hit -> back off -> same path -> hit" loop. Every AVOID / stuck event is recorded; one
    // within repeatMm of an earlier one escalates: the planner keeps detourStepMm more from the bridge / bins (route
    // corners + the pre-goal point move outward), so the next try takes a different, wider path. maxRepeats -> FAULT.
    bool noteHit() {
        int same = 0;
        for (int i = 0; i < avHitN_ && i < 8; ++i) if (norm(sub(avHit_[i], C_)) / cfg_.unitsPerMm < pc.repeatMm) ++same;
        avHit_[avHitN_ % 8] = C_; ++avHitN_;
        if (same == 0 || high_) return false;
        ++repeatN_;
        detourMm_ = fminf(pc.detourStepMm * (repeatN_ < pc.maxRepeats ? repeatN_ : pc.maxRepeats), pc.detourMaxMm);
        if (!high_) shiftApproachFromObstacles();   // the pre-goal point moves out too (approach line start)
        return false;   // never a FAULT here: keep trying (run time budget)
    }

    // [DELIVER 12-09] obstacle-position learning
    float believedClearMm(int i, Vec C, float th) const {   // body clearance to obstacle i incl. the learned shift
        const Vec h = unit(th);
        return segPolyDist(add(C, mul(h, av.noseFromCMm * pc.kRaw)), sub(C, mul(h, pc.rearFromCMm * pc.kRaw)), obs_[i]) / pc.kRaw
               - pc.halfWidthMm - learn_[i];
    }
    int nearestObs(float& clear) const {
        int best = -1; clear = 1e9f;
        for (int i = 0; i < obsN_; ++i) { const float c = believedClearMm(i, C_, th_); if (c < clear) { clear = c; best = i; } }
        return best;
    }
    // touching something the map says is still `c` mm away: move that obstacle by c (+15) toward us
    void learnFromContact() {
        if (!planOn() || high_) return;
        float c = 0; const int i = nearestObs(c);
        if (i < 0 || c > pc.learnRangeMm || c < 5.0f) return;
        const float nl = fminf(learn_[i] + c + 15.0f, pc.learnMaxMm);
        if (nl > learn_[i] + 5.0f) { learn_[i] = nl; ++learnN_; relearnPlan(); }
    }
    // right ToFs see a parallel surface closer than the map's obstacle on the right: same correction
    void learnFromSideTof(const Input& in, uint32_t now) {
        if (!planOn() || high_) { tofLearnMs_ = 0; return; }
        const float rf = tofVal(in.rfMm), rm = tofVal(in.rmMm);
        float c = 0; const int i = nearestObs(c);
        bool ok = i >= 0 && rf > 0 && rm > 0 && rf < 300.0f && rm < 300.0f && fabsf(rf - rm) < 30.0f && c < pc.learnRangeMm + 100.0f;
        float d = 0.5f * (rf + rm);
        if (ok) {   // that obstacle must be on the right
            float best = 1e9f; Vec bp;
            for (int k = 0; k < obs_[i].n; ++k) {
                const Vec a = obs_[i].p[k], b = obs_[i].p[(k + 1) % obs_[i].n], ab = sub(b, a);
                const float L2 = dot(ab, ab), t = L2 > 1e-6f ? clampf(dot(sub(C_, a), ab) / L2, 0.0f, 1.0f) : 0.0f;
                const Vec q = add(a, mul(ab, t)); const float dd = norm(sub(q, C_)); if (dd < best) { best = dd; bp = q; }
            }
            ok = s_ * wrapRad(ang(sub(bp, C_)) - th_) < -40.0f * D2R && c - d > pc.learnTofMinMm;
        }
        if (!ok) { tofLearnMs_ = 0; return; }
        if (!tofLearnMs_) { tofLearnMs_ = now ? now : 1; return; }
        if (now - tofLearnMs_ < 200) return;
        tofLearnMs_ = 0;
        const float nl = fminf(learn_[i] + (c - d), pc.learnMaxMm);
        if (nl > learn_[i] + 5.0f) { learn_[i] = nl; ++learnN_; relearnPlan(); }
    }
    // [KEEPOUT 12-08] (idea from the teammate's open_side_v2) the front ToF sees something the map does not have:
    // put a 260 x 80 mm box where it hit (just beyond the reading), for this run only. The planner and the pre-goal
    // point shift then go round it on the open side. Cheap: one more convex polygon, no search.
    bool addKeepout(int frontMm) {
        if (high_ || frontMm < 1 || frontMm > 600) return false;
        const float k = kNow();
        const Vec h = unit(th_), r = mk(h.y, -h.x);
        const Vec hit = add(C_, mul(h, (av.noseFromCMm + (float)frontMm) * k));
        for (int i = mapObsN_; i < obsN_; ++i) {   // same thing again: no second box
            Vec c = mk(0, 0); for (int q = 0; q < obs_[i].n; ++q) c = add(c, obs_[i].p[q]);
            if (norm(sub(mul(c, 1.0f / obs_[i].n), hit)) / k < 150.0f) return true;
        }
        if (obsN_ >= 6) return false;
        Obstacle o; o.n = 4; o.marginMm = 20.0f;
        const float w = 130.0f * k, d = 80.0f * k;
        o.p[0] = add(hit, mul(r, -w)); o.p[1] = add(hit, mul(r, w));
        o.p[2] = add(add(hit, mul(r, w)), mul(h, d)); o.p[3] = add(add(hit, mul(r, -w)), mul(h, d));
        learn_[obsN_] = 0;
        obs_[obsN_++] = o;
        return true;
    }
    void relearnPlan() {
        applyTeach();   // release line shift + pre-goal point with the corrected obstacle
        if (state_ == State::Goto) planRoute(C_, approachPoint());
    }

    // [DELIVER 12-09] stuck detection. Commanded motion is integrated from the wheel commands, the real motion is the
    // Vive centre / dual heading. Returns true when it handled the tick.
    void stuckReset(uint32_t now) {
        stWinMs_ = now ? now : 1; stC0_ = C_; stTh0_ = th_; stExpMm_ = 0; stExpRad_ = 0;
    }
    bool stuckCheck(uint32_t now, float dt) {
        if (!sc.enabled) return false;
        const bool watched = state_ == State::Merge || state_ == State::Goto || state_ == State::Face || state_ == State::Approach ||
                             (state_ == State::Avoid && avPhase_ != AvPhase::None);
        if (!watched || high_) { stWinMs_ = 0; return false; }
        if (!stWinMs_) { stuckReset(now); return false; }
        stExpMm_ += fabsf(cmdL_ + cmdR_) * 0.5f * cfg_.mmPerCount * dt;
        stExpRad_ += fabsf(cmdR_ - cmdL_) * cfg_.mmPerCount / cfg_.trackMm * dt;
        if (now - stWinMs_ < sc.windowMs) return false;
        const float moved = norm(sub(C_, stC0_)) / cfg_.unitsPerMm;
        const float turned = fabsf(wrapRad(th_ - stTh0_)) * R2D;
        const bool noMove = stExpMm_ >= sc.minExpectMm && moved < sc.maxMovedMm && (stExpRad_ * R2D < sc.minExpectDeg || turned < sc.maxTurnDeg);
        const bool noTurn = stExpRad_ * R2D >= sc.minExpectDeg && turned < sc.maxTurnDeg && moved < sc.maxMovedMm;
        stuckReset(now);
        if (!noMove && !noTurn) return false;
        ++stuckN_;
        straight_ = false;
        learnFromContact();   // [DELIVER 12-09] we are touching something: correct the map
        if (stuckN_ > sc.maxCount) { fail("Stuck: wheels driven but the robot does not move (bridge / bin contact?)"); return true; }
        if (state_ == State::Approach) {   // pinned in the goal mouth at an angle (ToF too far for the dock stall): retry
            retryOrFail("Stuck in the goal approach (pinned at an angle)", now);
            return true;
        }
        if (state_ == State::Avoid && avPhase_ == AvPhase::Back) {   // cannot even reverse: turn away instead
            avDir_ = awayDir();
            avSet(AvPhase::Pivot, "stuck while reversing: turning away", now);
            return true;
        }
        if (state_ != State::Avoid) {
            if (++avCount_ > av.maxCount) { fail("Too many obstacles / walls on the way (AVOID limit)"); return true; }
            avFrom_ = state_ == State::Face ? State::Goto : state_;
            enter(State::Avoid, "Stuck (no motion): backing out", now);
            avStart_ = now; avPath_ = 0; avHadSurface_ = false; frontNearMs_ = 0; rfLostMs_ = rmLostMs_ = 0; rfSeenMs_ = 0;
            avVirtual_ = false;
            if (noteHit()) return true;
        }
        avDir_ = awayDir();
        avBackMm_ = sc.backMm;
        avSet(AvPhase::Back, "stuck (no motion): straight reverse", now);
        return true;
    }

    // signed distance of p outside the field box (mm, <= 0 inside)
    float outsideMm(Vec p) const {
        if (!boxOk_) return -1e9f;
        float worst = -1e9f;
        for (int i = 0; i < 4; ++i) {
            const Vec a = box_[i], b = box_[(i + 1) % 4];
            const Vec e = sub(b, a); const float L = norm(e); if (L < 1) continue;
            const Vec nOut = boxCcw_ ? mk(e.y / L, -e.x / L) : mk(-e.y / L, e.x / L);
            const float d = dot(sub(p, a), nOut) / cfg_.unitsPerMm;
            if (d > worst) worst = d;
        }
        return worst;
    }
    // distance (mm) from the nose corners to the field box along the heading (99999 if no box / no hit)
    float virtFrontAt(Vec C, float th) const {
        if ((!boxOk_ && !planActive()) || !haveHeading_) return 99999.0f;
        const float k = cfg_.unitsPerMm;
        const Vec h = unit(th), r = rightOf(h);
        float best = 99999.0f;
        for (int side = -1; side <= 1; side += 2) {
            const Vec p = add(C, add(mul(h, av.noseFromCMm * k), mul(r, side * av.halfWidthMm * k)));
            for (int i = 0; boxOk_ && i < 4; ++i) {
                const Vec a = box_[i], e = sub(box_[(i + 1) % 4], a);
                const float den = h.x * e.y - h.y * e.x;
                if (fabsf(den) < 1e-6f) continue;
                const Vec ap = sub(a, p);
                const float tRay = (ap.x * e.y - ap.y * e.x) / den;    // along h
                const float uSeg = (ap.x * h.y - ap.y * h.x) / den;    // along the edge
                if (tRay >= -0.5f * k * av.virtTrigMm && uSeg >= -0.05f && uSeg <= 1.05f) best = fminf(best, tRay / k);
            }
            // [ROUTE 12-08] bridge / bin edges: only hits before the current GOTO target count (the planned leg is
            // clear; a hit beyond the waypoint is where the route turns anyway)
            if (planActive() && (state_ == State::Goto || state_ == State::Avoid)) {
                const float limit = state_ == State::Goto ? norm(sub(gotoTarget(), C)) / k : 1e9f;
                for (int o = 0; o < obsN_; ++o) for (int i = 0; i < obs_[o].n; ++i) {
                    const Vec a = obs_[o].p[i], e = sub(obs_[o].p[(i + 1) % obs_[o].n], a);
                    const float den = h.x * e.y - h.y * e.x;
                    if (fabsf(den) < 1e-6f) continue;
                    const Vec ap = sub(a, p);
                    const float tRay = (ap.x * e.y - ap.y * e.x) / den, uSeg = (ap.x * h.y - ap.y * h.x) / den;
                    if (tRay >= 0 && uSeg >= 0 && uSeg <= 1 && tRay / k < limit) best = fminf(best, tRay / k);
                }
            }
        }
        return best;
    }
    // where MERGE / GOTO is heading right now (for the leave test)
    Vec routeTarget() const {
        if (cfg_.useCorridorMerge && avFrom_ == State::Merge && !planActive()) { float a = 0, b = 0; return mergeTarget(a, b); }
        return gotoTarget();
    }

    // An in-place turn swings the nose corners on a ~190 mm circle around the axle: a right (clockwise) turn moves
    // the right side into whatever the right ToFs see, any turn moves the front-right corner into a close front.
    // High goal: the end wall and the ramp foot are SUPPOSED to be close in the pocket -> no AVOID there.
    bool hiQuiet() const { return high_ && (hiStage_ >= 1 || (hiLeg_ == 1 && state_ == State::Goto && dist_ < hc.noAvoidNearMm)); }

    bool turnBlocked(const Input& in, float errVive) const {
        if (!av.enabled || hiQuiet()) return false;
        const float f = tofVal(in.frontMm), rf = tofVal(in.rfMm), rm = tofVal(in.rmMm);
        const bool rightTurn = s_ * errVive < 0;
        if (f >= 0 && f <= av.turnFrontMm) return true;
        if (rightTurn && ((rf >= 0 && rf <= av.turnSideMm) || (rm >= 0 && rm <= av.turnSideMm))) return true;
        return false;
    }

    bool avoidTrigger(const Input& in, uint32_t now, bool force = false) {
        if (!av.enabled || hiQuiet()) return false;
        const float f = tofVal(in.frontMm);
        const bool near = f >= 0 && f <= av.trigMm;
        if (near) { if (!frontNearMs_) frontNearMs_ = now ? now : 1; } else frontNearMs_ = 0;
        const bool tofHit = force || (frontNearMs_ && now - frontNearMs_ >= 60);
        const bool virtHit = virtFront_ <= av.virtTrigMm;
        if (!tofHit && !virtHit) return false;
        if (blockSimple()) {   // [BLOCK 12-08] optional simple block mode (gblock 1): stop -> wait -> straight back -> wider replan
            if (++blockN_ > pc.blockMax) { fail("Blocked again: stopped (no turning near the bridge)"); return true; }
            straight_ = false;
            avFrom_ = state_;
            enter(State::Avoid, force ? "Too close to turn here: stopping" : tofHit ? "Something in front (front ToF): stopping" :
                  "Bridge / wall ahead on the map: stopping", now);
            avStart_ = now; avPath_ = 0; frontNearMs_ = 0;
            noteHit();
            const float rf = tofVal(in.rfMm), rm = tofVal(in.rmMm);
            if ((f >= 0 && f <= av.contactMm) || (rf >= 0 && rf <= av.sideContactMm) || (rm >= 0 && rm <= av.sideContactMm)) learnFromContact();
            if (!force && f >= 0 && f <= av.trigMm + 40.0f && addKeepout((int)f)) applyTeach();   // [KEEPOUT 12-08]
            avSet(AvPhase::Hold, "blocked: waiting", now);
            return true;
        }
        if (++avCount_ > av.maxCount) { fail("Too many obstacles / walls on the way (AVOID limit)"); return true; }
        avFrom_ = state_;
        enter(State::Avoid, force ? "Too close to turn in place: going around first" :
              tofHit ? "Obstacle ahead (front ToF): going around it" : "Field wall ahead (Vive field box): turning away", now);
        avStart_ = now; avPath_ = 0; avHadSurface_ = false; frontNearMs_ = 0; rfLostMs_ = rmLostMs_ = 0; rfSeenMs_ = 0;
        // pivot left (obstacle ends up on the right) unless a virtual wall says the field interior is to the right.
        // Hitting the same spot again means the right-hand way round did not work (gap too narrow, dead end):
        // try the other side (pivot right, then pass the obstacle on the left with the front ToF only).
        avDir_ = 1; avVirtual_ = !tofHit;
        if (!tofHit) {
            const Vec toMid = sub(fieldMid_, C_);
            const float bear = s_ * wrapRad(ang(toMid) - th_);
            avDir_ = bear >= 0 ? 1 : -1;
        } else {
            int same = 0;
            for (int i = 0; i < avHitN_ && i < 8; ++i) if (norm(sub(avHit_[i], C_)) / cfg_.unitsPerMm < av.sameSpotMm) ++same;
            if (same % 2 == 1) avDir_ = -1;
            if (awayDir() < 0) avDir_ = -1;   // [DELIVER 12-09] mapped bridge / bin on the left: turn right
        }
        avBackMm_ = av.backMm;
        if (noteHit()) return true;   // [DELIVER 12-09] same spot again: wider route next time / FAULT
        const float rf = tofVal(in.rfMm), rm = tofVal(in.rmMm);
        const bool contact = (f >= 0 && f <= av.contactMm) || (rf >= 0 && rf <= av.sideContactMm) || (rm >= 0 && rm <= av.sideContactMm);
        if (contact) learnFromContact();   // [DELIVER 12-09]
        avSet(contact ? AvPhase::Back : AvPhase::Pivot, contact ? "touching: short reverse" : "pivoting away", now);
        return true;
    }

    void avSet(AvPhase p, const char* why, uint32_t now) {
        avPhase_ = p; avReason_ = why; avPhaseMs_ = now; avPhasePath_ = avPath_; avTh0_ = th_;
        note_ = why;
    }

    void wheelsKappa(float cps, float kappaRight, Output& out) {   // physical: + kappa = curve right
        const float d = kappaRight * cfg_.trackMm * 0.5f;
        setCmd(cps * (1.0f + d), cps * (1.0f - d), out);
    }

    void avoidLeave(uint32_t now) {
        avPhase_ = AvPhase::None;
        routeFromCurrentPose(now);
        note_ = "Way is clear: back on route";
    }

    void avoidTick(const Input& in, Output& out, uint32_t now, float dt) {
        avPath_ += fabsf(cmdL_ + cmdR_) * 0.5f * cfg_.mmPerCount * dt;
        if (avPhase_ == AvPhase::Hold || avPhase_ == AvPhase::BackOut) {   // [BLOCK 12-08]
            const float f = tofVal(in.frontMm);
            if (avPhase_ == AvPhase::Hold) {
                setCmd(0, 0, out);
                const bool clear = (f < 0 || f > av.trigMm + 60.0f) && virtFront_ > av.virtTrigMm + 60.0f;
                if (now - avPhaseMs_ >= pc.blockWaitMs) {
                    if (clear) { avoidLeave(now); note_ = "Way is clear again: going on"; }
                    else avSet(AvPhase::BackOut, "still blocked: backing straight out", now);
                }
                return;
            }
            if (avPath_ - avPhasePath_ >= pc.blockBackMm || now - avPhaseMs_ > 2500) { setCmd(0, 0, out); avoidLeave(now); note_ = "Backed out: new route"; return; }
            setCmd(-av.backCps, -av.backCps, out);
            return;
        }
        if (now - avStart_ > av.maxMs) {   // [DELIVER 12-09] no FAULT: give up this way round, replan wider
            detourMm_ = fminf(detourMm_ + pc.detourStepMm, pc.detourMaxMm);
            if (!high_) shiftApproachFromObstacles();
            avoidLeave(now); note_ = "AVOID took too long: replanning a wider route"; return;
        }
        const float f = tofVal(in.frontMm), rf = tofVal(in.rfMm), rm = tofVal(in.rmMm);
        const bool fKnown = f >= 0;                  // a number or a clean no-echo
        const bool rfWall = rf >= 0 && rf <= av.wallMm + av.bandMm, rmWall = rm >= 0 && rm <= av.wallMm + av.bandMm;
        if (rfWall) { rfLostMs_ = 0; if (!rfSeenMs_) rfSeenMs_ = now ? now : 1; } else { rfSeenMs_ = 0; if (!rfLostMs_) rfLostMs_ = now ? now : 1; }
        if (rmWall) rmLostMs_ = 0; else if (!rmLostMs_) rmLostMs_ = now ? now : 1;
        if (rfWall || rmWall) avHadSurface_ = true;
        const bool bothLost = rfLostMs_ && rmLostMs_ && now - rfLostMs_ >= 100 && now - rmLostMs_ >= 100;
        const bool rfSeen = rfSeenMs_ && now - rfSeenMs_ >= 100;
        const bool frontNear = (f >= 0 && f <= av.trigMm) || virtFront_ <= av.virtTrigMm;
        const float turned = physTurned();

        // contact protection in every phase but the reverse itself
        if (avPhase_ != AvPhase::Back &&
            ((f >= 0 && f <= av.contactMm) || (rf >= 0 && rf <= av.sideContactMm) || (rm >= 0 && rm <= av.sideContactMm))) {
            avDir_ = awayDir(); avVirtual_ = false; avBackMm_ = av.backMm;   // [DELIVER 12-09] was always left
            avSet(AvPhase::Back, "almost touching: short reverse", now);
        }

        // leave test (only while driving forward along / around the obstacle)
        if (avPhase_ == AvPhase::Follow || avPhase_ == AvPhase::Roll || avPhase_ == AvPhase::Outer || avPhase_ == AvPhase::Seek) {
            const Vec tgt = routeTarget();
            err_ = wrapRad(ang(sub(tgt, C_)) - th_);
            dist_ = norm(sub(tgt, C_)) / cfg_.unitsPerMm;
            const float bear = s_ * err_;   // physical, + = target on the left
            const bool open = (!fKnown || f >= av.leaveClearMm) && virtFront_ > av.virtTrigMm + 150.0f;
            if (avPath_ >= av.minFollowMm && bear >= av.leaveBearingDeg * D2R && open) { avoidLeave(now); return; }
            if (dist_ < cfg_.arriveMm * 1.5f && open) { avoidLeave(now); return; }
        }

        switch (avPhase_) {
            case AvPhase::Back:
                if (avPath_ - avPhasePath_ >= avBackMm_ || now - avPhaseMs_ > 2500) { avSet(AvPhase::Pivot, "pivoting away", now); return; }
                setCmd(-av.backCps, -av.backCps, out);
                return;

            case AvPhase::Pivot: {
                const bool clear = (!fKnown || f >= av.clearMm) && virtFront_ > av.virtTrigMm + 60.0f;
                const float t = avDir_ * turned;
                if ((clear && t >= (avDir_ < 0 ? av.passExtraDeg : 10.0f) * D2R) || t >= 120.0f * D2R) {
                    // turned right: the obstacle is on the LEFT where we have no ToF -> pass it straight, then rejoin
                    if (avDir_ < 0 && avVirtual_) { avoidLeave(now); return; }   // only a virtual wall: just rejoin
                    if (avDir_ < 0) { avSet(AvPhase::Pass, "passing the obstacle on the left", now); return; }
                    avSet(AvPhase::Follow, "following the obstacle on the right", now);
                    return;
                }
                setCmd(-avDir_ * av.pivotCps, avDir_ * av.pivotCps, out);
                return;
            }

            case AvPhase::Follow: {
                if (frontNear) { avSet(AvPhase::Pivot, "inner corner: pivot left", now); avDir_ = 1; return; }
                if (bothLost && avHadSurface_) { avSet(AvPhase::Roll, "obstacle ended: roll to its edge", now); return; }
                if (bothLost) { avSet(AvPhase::Seek, "no surface on the right: gentle right search", now); return; }
                float kappa = 0;
                if (rfWall && rmWall) {
                    const float a = atanf((rf - rm) / av.baselineMm);
                    const float d = 0.5f * (rf + rm) * cosf(a);
                    kappa = av.distGain * (d - av.wallMm) + av.angleGain * a;
                    if (d < av.wallMm) kappa = fminf(kappa, 0.0f);   // [DELIVER 12-09] already too close: no right turn
                    const float nearest = fminf(rf, rm);
                    if (nearest < av.wallMm - 20.0f) kappa = fminf(kappa, 3.0f * av.distGain * (nearest - av.wallMm));
                } else if (rmWall) {
                    kappa = av.distGain * (rm - av.wallMm);
                } else if (rfWall) {
                    kappa = av.distGain * (rf - av.wallMm);
                }
                kappa = clampf(kappa, -av.maxKappaLeft, av.maxKappaRight);
                float v = av.followCps;
                if (f >= 0 && f < av.trigMm + 150.0f) v = fmaxf(cfg_.minCps, v * 0.6f);
                wheelsKappa(v, kappa, out);
                note_ = "following the obstacle on the right";
                return;
            }

            case AvPhase::Roll:
                if (frontNear) { avSet(AvPhase::Pivot, "inner corner: pivot left", now); avDir_ = 1; return; }
                if (rfSeen && rmWall) { avSet(AvPhase::Follow, "short gap: keep following", now); return; }
                if (avPath_ - avPhasePath_ >= av.rollMm) { avSet(AvPhase::Outer, "arcing right around the edge", now); return; }
                wheelsKappa(av.arcCps, 0.0f, out);
                return;

            case AvPhase::Outer:
                if (frontNear) { avSet(AvPhase::Pivot, "surface ahead during the arc: pivot left", now); avDir_ = 1; return; }
                if (turned <= -25.0f * D2R && rfSeen) { avSet(AvPhase::Follow, "next face found: following", now); return; }
                if (turned <= -150.0f * D2R) { avSet(AvPhase::Seek, "no surface after the arc: gentle right search", now); return; }
                wheelsKappa(av.arcCps, (fminf(rf < 0 ? 1e4f : rf, rm < 0 ? 1e4f : rm) < 45.0f) ? 0.0f : 1.0f / av.outerRadiusMm, out);
                return;

            case AvPhase::Pass:
                if (frontNear) { avSet(AvPhase::Pivot, "surface ahead while passing: turn further right", now); avDir_ = -1; return; }
                if (avPath_ - avPhasePath_ >= av.passMm) { avoidLeave(now); return; }
                wheelsKappa(av.arcCps, 0.0f, out);
                return;

            case AvPhase::Seek:
            default:
                if (frontNear) { avSet(AvPhase::Pivot, "surface ahead: pivot left", now); avDir_ = 1; return; }
                if (rfSeen) { avSet(AvPhase::Follow, "surface found: following", now); return; }
                wheelsKappa(av.arcCps, 1.0f / av.seekRadiusMm, out);
                return;
        }
    }

    // High goal: waypoints come from high_plan.h (field mm through the H). Headings stay in raw units, the same
    // frame th_ lives in: up = the taught foot heading, bin = the taught release heading (dual angle + offset).
    float headingOfDualAng(float a) const { return wrapRad(a + s_ * PI_F * 0.5f + effectiveDualOffsetRad()); }
    void applyHigh() {
        hiTurn_ = rt_.turn;
        hiRelIn_ = rt_.relInMm;
        hiRelHead_ = headingOfDualAng(hg_.relAng);
        hiFootHead_ = headingOfDualAng(hg_.footAng);
        hiTurnC_ = hiTurn_ ? rt_.turnC : hg_.relC;
        hiSpine_ = gi_ == 0 ? spinePointA() : spinePointB();       // low-goal approach point of this end (corridor)
        setHighFrame();
    }
    // Line frame of the current high stage (see highStage()); linePoint_ = f_.g = where that line ends.
    void setHighFrame() {
        Vec dir, to;
        if (hiStage_ <= 2) { to = rt_.footT; dir = sub(rt_.footT, rt_.pocketS); }
        else if (hiStage_ <= 4) { to = rt_.turnOnSlopeLine ? hiTurnC_ : hg_.topC; dir = sub(to, hg_.footC); }   // after the turn up, C = taught foot C
        else if (hiStage_ == 5) { to = hiTurnC_; dir = sub(hiTurnC_, hg_.topC); }
        else { to = hg_.relC; dir = unit(hiRelHead_); }
        dir = mul(dir, 1.0f / fmaxf(norm(dir), 1e-3f));
        targetWallHeading_ = ang(dir);
        approachNormal_ = mul(dir, -1.0f);
        approachTangent_ = mk(approachNormal_.y, -approachNormal_.x);
        f_.g = to; f_.n = approachNormal_; f_.t = approachTangent_; f_.wallHeading = targetWallHeading_; f_.ok = true;
        stopMm_ = 0; latTrim_ = 0; linePoint_ = to;
        if (hiStage_ == 1) targetWallHeading_ = measHeadingOf(sub(pursuitPt(), C_));   // toward where the pocket line is joined
        if (hiStage_ == 3) targetWallHeading_ = hiFootHead_;                 // up the ramp
        if (hiStage_ == 6) targetWallHeading_ = hiRelHead_;                  // the bin
    }
    float hiLookMm() const { return hiStage_ <= 2 ? hc.pocketLookMm : cfg_.lookaheadMm; }
    // Raw direction d -> the dual heading th_ reads when the robot really travels along d (see HighRoute::jOk).
    float measHeadingOf(Vec d) const {
        if (!high_ || !rt_.jOk) return ang(d);
        const float* J = hiStage_ <= 3 ? rt_.jFoot : rt_.jTop;
        const float det = J[0] * J[3] - J[2] * J[1];
        if (fabsf(det) < 1e-6f) return ang(d);
        const Vec dm = mk((J[3] * d.x - J[2] * d.y) / det, (-J[1] * d.x + J[0] * d.y) / det);   // field mm
        // field mm (u, v) is right-handed for the car (FieldMap::bodyToField): right side R-L = forward rotated -90
        const Vec lat = mk(dm.y, -dm.x);
        const Vec latRaw = mk(J[0] * lat.x + J[2] * lat.y, J[1] * lat.x + J[3] * lat.y);
        return wrapRad(ang(latRaw) + s_ * PI_F * 0.5f + effectiveDualOffsetRad());   // what dualHeadingFrom() reads
    }
    Vec pursuitPt() const {
        const float sAlong = dot(sub(C_, linePoint_), approachNormal_);
        const Vec proj = add(linePoint_, mul(approachNormal_, sAlong));
        return sub(proj, mul(approachNormal_, hiLookMm() * kNow()));
    }

    Vec approachPoint() const {
        if (simpleLow_) return lowStraight_.gateTarget;
        if (pointOnly_) return pointTarget_;
        if (high_) return hiLeg_ == 0 ? hiSpine_ : rt_.preAxle;
        return add(add(linePoint_, mul(approachNormal_, cfg_.approachMm * cfg_.unitsPerMm)), mul(approachTangent_, (apShiftMm_ + blockShift_) * pc.kRaw));
    }

    // High goal APPROACH (stages 2 pocket, 4 slope, 5 plateau, 7 to the release pose): pure pursuit on the stage
    // line, no in-place turns. Stops on the Vive line end (or a taught ToF in the last stage).
    void climbTick(const Input& in, Output& out, uint32_t now) {
        lineErrors();
        err_ = wrapRad(measHeadingOf(sub(pursuitPt(), C_)) - th_);
        dist_ = along_;
        const bool last = hiStage_ == 7 || (hiStage_ == 5 && !hiTurn_);
        const int tofStop = last ? dockTofMm() : 0;
        const bool tofNum = in.frontMm >= 1 && in.frontMm <= 2000;
        const bool gate = along_ <= hc.tofGateMm;
        if (tofStop && tofNum && in.frontMm <= tofStop && gate) { if (!tofDockMs_) tofDockMs_ = now ? now : 1; }
        else tofDockMs_ = 0;
        const bool tofHit = tofDockMs_ && now - tofDockMs_ >= 60;
        const float viveStop = tofStop ? hc.tofBackstopMm : (last ? hc.finalLeadMm : hiStage_ == 2 ? hc.pocketLeadMm : 0.0f);
        if (tofHit || along_ <= viveStop) {
            if (hiStage_ == 4 && !rt_.turnOnSlopeLine) {   // over the crest: straight on along the plateau line, no stop
                hiStage_ = 5; setHighFrame();
                note_ = hiTurn_ ? "On the plateau: driving to the turn point" : "On the plateau: driving to the release pose";
                return;
            }
            setCmd(0, 0, out);
            if (hiStage_ == 2) {
                hiStage_ = 3; setHighFrame();
                enter(State::Face, "At the ramp foot: turning to face up the ramp", now);
                return;
            }
            if ((hiStage_ == 5 || hiStage_ == 4) && hiTurn_) {   // at the turn point on the plateau
                hiStage_ = 6; setHighFrame();
                enter(State::Face, "On the plateau beside the bin: turning to face it", now);
                return;
            }
            stopWhy_ = tofHit ? "tof" : "vive";
            enter(State::Settle, tofHit ? "Release pose reached (front ToF)" : "Release pose reached (Vive)", now);
            return;
        }
        const float failDeg = hiStage_ == 2 ? hc.pocketFailDeg : hc.lineFailDeg;
        if (fabsf(err_) > failDeg * D2R) { if (!hiOffMs_) hiOffMs_ = now ? now : 1; } else hiOffMs_ = 0;
        if (hiOffMs_ && now - hiOffMs_ >= 400) {   // a single Vive glitch is not a reason to stop on the ramp
            setCmd(0, 0, out);
            fail(hiStage_ == 2 ? "Off the pocket line: stopped" : "Off the line on the ramp: stopped (no recovery turns there)");
            return;
        }
        const float top = hiStage_ == 2 ? cfg_.approachCps : hc.climbCps;
        float v = top;
        float rem = along_ - viveStop;
        if (hiStage_ == 4 && !rt_.turnOnSlopeLine) rem = 1e6f;   // the crest is not a stop
        if (tofStop && tofNum && gate) rem = fminf(rem, (float)(in.frontMm - tofStop));
        if (rem < hc.slowMm) v = clampf(cfg_.minCps + (top - cfg_.minCps) * (rem / hc.slowMm), cfg_.minCps, top);
        drive(v, err_, cfg_.maxTurnRate, out);
    }

    // Safe central corridor spine between Goal A's approach point and Goal B's approach point (y ~3935).
    Vec spinePointA() const { return add(fa_.g, mul(fa_.n, cfg_.approachMm * cfg_.unitsPerMm)); }
    Vec spinePointB() const { return add(fb_.g, mul(fb_.n, cfg_.approachMm * cfg_.unitsPerMm)); }

    void applyTeach() {
        if (high_) { applyHigh(); return; }
        stopMm_ = cfg_.releaseMm;
        latTrim_ = cfg_.latTrimMm;
        targetWallHeading_ = f_.wallHeading;
        approachNormal_ = f_.n;
        approachTangent_ = f_.t;

        const Goal& g = goal();
        if (g.taught) {
            if (g.taughtDual && norm(g.teachC) > 100.0f) {
                // Exact dual-Vive taught release pose: heading & centre directly in dual-Vive coordinates!
                targetWallHeading_ = wrapRad(g.teachDualAng + s_ * PI_F * 0.5f + effectiveDualOffsetRad());
                approachNormal_ = mul(unit(targetWallHeading_), -1.0f);
                // Ensure approachNormal_ points inward into the field
                if (dot(approachNormal_, f_.n) < 0) {
                    approachNormal_ = f_.n;
                    targetWallHeading_ = f_.wallHeading;
                }
                approachTangent_ = mk(approachNormal_.y, -approachNormal_.x);
                if (dot(approachTangent_, f_.t) < 0) approachTangent_ = mul(approachTangent_, -1.0f);
                stopMm_ = dot(sub(g.teachC, f_.g), approachNormal_) / cfg_.unitsPerMm;
                latTrim_ = dot(sub(g.teachC, f_.g), approachTangent_) / cfg_.unitsPerMm;
            } else {
                float a = 0, l = 0;
                Config c = cfg_; c.turnSign = s_;
                if (teachNumbers(c, gi_, g.teachS, a, l)) { stopMm_ = a; latTrim_ = l; }
            }
        }
        linePoint_ = add(f_.g, mul(approachTangent_, latTrim_ * cfg_.unitsPerMm));
        shiftReleaseFromObstacles();   // [ROUTE 12-08]
        shiftApproachFromObstacles();  // [DELIVER 12-09]
    }

    Vec mergeTarget(float& outLatOffMm, float& outRemLongMm) const {
        const Vec A = gi_ == 0 ? spinePointB() : spinePointA(); // far end of spine
        const Vec B = approachPoint();                          // our target end of spine
        const Vec AB = sub(B, A);
        const float L = norm(AB);
        if (L < 50.0f) { outLatOffMm = 0; outRemLongMm = 0; return B; }
        const Vec u = mul(AB, 1.0f / L);
        const float sProj = clampf(dot(sub(C_, A), u), 0.0f, L);
        const Vec closest = add(A, mul(u, sProj));
        outLatOffMm = norm(sub(C_, closest)) / cfg_.unitsPerMm;
        outRemLongMm = (L - sProj) / cfg_.unitsPerMm;
        // Aim 280 mm further along the spine toward our target so the merge curve is smooth
        const float sAim = clampf(sProj + 280.0f * cfg_.unitsPerMm, 0.0f, L);
        return add(A, mul(u, sAim));
    }

    // [GOALFIRST 12-08] APPROACH pure-pursuit steering error from the current pose. The lookahead grows with the
    // distance off the centre line, so a robot placed beside the line merges in a smooth arc instead of a hard turn.
    float approachErr() const {
        const float k = kNow();
        const Vec P0 = add(linePoint_, mul(approachTangent_, approachLineOffMm() * pc.kRaw));   // [DELIVER 12-09]
        const float sAlong = dot(sub(C_, P0), approachNormal_);
        const float lat = fabsf(dot(sub(C_, P0), approachTangent_)) / k;
        const float la = high_ ? cfg_.lookaheadMm : fmaxf(cfg_.lookaheadMm, fminf(1.3f * lat, 420.0f));
        const Vec proj = add(P0, mul(approachNormal_, sAlong));
        const Vec Q = sub(proj, mul(approachNormal_, la * cfg_.unitsPerMm));
        return wrapRad(ang(sub(Q, C_)) - th_);
    }
    bool goalFrontOk(float maxErrDeg) {
        if (pointOnly_ || high_ || !pc.goalFirst || !haveHeading_) return false;
        lineErrors();
        const float a = along_ - stopMm_;
        if (a < 60.0f || a > pc.goalFirstMaxMm) return false;
        const Vec P0 = add(linePoint_, mul(approachTangent_, approachLineOffMm() * pc.kRaw));
        const float latNow = fabsf(dot(sub(C_, P0), approachTangent_)) / kNow();
        if (latNow > pc.goalFirstLatMm) return false;
        if (squareFirst_ && (latNow > pc.squareLatMm || fabsf(psi_) > pc.squareDeg * D2R)) return false;   // [BLOCKSHIFT 12-08]
        return fabsf(approachErr()) <= maxErrDeg * D2R;
    }

    // [STRAIGHT 12-08] facing the goal and the pre-goal point is ahead: just drive there (only if leg is clear)
    bool straightOk() const {
        if (pointOnly_ || high_ || !pc.straightOn || !haveHeading_) return false;
        const Vec ap = approachPoint();
        if (dot(sub(C_, ap), approachNormal_) <= 0.0f) return false;          // already past the pre-goal point
        if (planActive() && !legOk(C_, ap, true, true)) return false;         // obstacle in the way -> let planner route around
        const float face = fabsf(wrapRad(ang(mul(approachNormal_, -1.0f)) - th_));
        const float toAp = fabsf(wrapRad(ang(sub(ap, C_)) - th_));
        return face <= pc.straightDeg * D2R && toAp <= (pc.straightDeg + 10.0f) * D2R;
    }
    bool blockSimple() const { return pc.simpleBlock && !high_; }

    void routeFromCurrentPose(uint32_t now) {
        straight_ = false;
        if (pointOnly_) {
            planRoute(C_, pointTarget_);
            enter(State::Goto, "Returning to saved start", now);
            return;
        }
        if (goalFrontOk(pc.goalFirstDeg)) {   // [GOALFIRST 12-08] already in front of the goal: no pre-goal point, no turn
            routeN_ = 0; routeI_ = 0; routeWhy_ = "goal first";
            enter(State::Approach, "In front of the goal: driving straight in (no turn)", now);
            return;
        }
        if (straightOk()) {
            routeN_ = 0; routeI_ = 0; routeWhy_ = "straight (facing the goal)"; straight_ = true;
            enter(State::Goto, "Facing the goal: driving straight to the pre-goal point", now);
            return;
        }
        if (planActive()) {   // [ROUTE 12-08] planned polyline around the bridge / bins replaces the corridor merge
            planRoute(C_, approachPoint());
            enter(State::Goto, routeN_ ? "Driving around the bridge / bins to the pre-goal point" : "Driving to pre-goal point", now);
            return;
        }
        if (cfg_.useCorridorMerge && !(high_ && hiLeg_ >= 1)) {
            float latOffMm = 0, remLongMm = 0;
            mergeTarget(latOffMm, remLongMm);
            if (latOffMm > cfg_.corridorHalfWidthMm && remLongMm > 360.0f) {
                enter(State::Merge, "Merging into safe central corridor lane", now);
                return;
            }
        }
        enter(State::Goto, "Driving down corridor to pre-goal point", now);
    }

    Vec curPosForMove() const { return dualOn() && nAvgC_ ? C_ : avgR(); }
    float movedMm() const {
        return moveStartOk_ ? norm(sub(curPosForMove(), moveStart_)) / kNow() : 0.0f;
    }

    // raw units per mm for distances: global in low-goal runs, local (high_plan.h) in the pocket / on the ramp
    float kNow() const {
        if (!high_) return cfg_.unitsPerMm;
        if (hiStage_ == 0) return hiLeg_ >= 1 ? rt_.kFoot : cfg_.unitsPerMm;
        if (hiStage_ <= 3) return rt_.kFoot;
        return hiStage_ == 4 ? 0.5f * (rt_.kFoot + rt_.kTop) : rt_.kTop;
    }

    void lineErrors() {
        const float k = kNow();
        along_ = dot(sub(C_, f_.g), approachNormal_) / k;
        const Vec cube = add(C_, mul(unit(th_), k * cfg_.cubeAheadMm));
        cubeLat_ = dot(sub(cube, linePoint_), approachTangent_) / k;
        psi_ = wrapRad(th_ - targetWallHeading_);
    }

    void formatCheck(const char* tag) {
        char* p = check_; const char* q = tag; while (*q) *p++ = *q++;
        auto num = [&](const char* label, float v) {
            const char* r = label; while (*r) *p++ = *r++;
            int iv = (int)(v < 0 ? v - 0.5f : v + 0.5f);
            if (iv < 0) { *p++ = '-'; iv = -iv; }
            char b[8]; int n = 0; do { b[n++] = (char)('0' + iv % 10); iv /= 10; } while (iv && n < 7);
            while (n) *p++ = b[--n];
        };
        num(" lat ", cubeLat_); num(" mm, head ", psi_ * R2D); num(" deg, wall ", along_);
        const char* e = " mm"; while (*e) *p++ = *e++;
        *p = 0;
    }

    void retryOrFail(const char* why, uint32_t now) {
        if (retries_ < cfg_.maxRetries + (high_ ? 0 : pc.extraRetries)) { ++retries_; enter(State::Retreat, why, now); }
        else if (cfg_.releaseAnyway) {
            enter(State::Release, "Max retries reached: releasing anyway", now);
        } else {
            fail("Out of retries: cube not aligned with goal");
        }
    }

    uint32_t straightTimeMs(float mm, float cps) const {
        const float v = (cps > 40 ? cps : 40) * cfg_.mmPerCount;
        return (uint32_t)(mm / v * 1000.0f * 2.2f) + 1200;
    }

    void enter(State s, const char* why, uint32_t now) {
        if ((s == State::Goto && state_ != State::Goto) || s == State::Face) escapeMm_ = 0;
        stWinMs_ = 0;   // [DELIVER 12-09] new stuck window per state
        state_ = s; note_ = why; stateMs_ = now; faceOkMs_ = 0; jawDoneMs_ = 0; dockRefMs_ = 0; tofDockMs_ = 0; blockedMs_ = 0;
        moveStart_ = curPosForMove();
        moveStartOk_ = (nAvgC_ > 0 || nAvgR_ > 0);
        trackOn_ = false; straightN_ = 0;
        endTurn();
    }

    // ---- motion commands
    void setCmd(float l, float r, Output& out) {
        cmdL_ = clampf(l, -cfg_.maxCps, cfg_.maxCps);
        cmdR_ = clampf(r, -cfg_.maxCps, cfg_.maxCps);
        out.left = (int16_t)cmdL_;
        out.right = (int16_t)cmdR_;
    }

    // Proportional in-place turn: tapers smoothly near target angle to eliminate overshoot & 250ms brake chatter
    void turnInPlace(float errVive, Output& out, uint32_t /*now*/) {
        const int dir = (errVive > 0 ? 1 : -1) * s_; // +1 = CCW left turn (right wheel +, left wheel -)
        if (!turning_) {
            turning_ = true;
            turnAccum_ = 0;
            turnCentre_ = C_;
        }
        const float aDeg = fabsf(errVive) * R2D;
        const float minTurn = clampf(105.0f, 90.0f, cfg_.turnCps);
        float v = cfg_.turnCps;
        if (aDeg < 45.0f) {
            v = minTurn + (cfg_.turnCps - minTurn) * clampf((aDeg - 3.0f) / 42.0f, 0.0f, 1.0f);
        }
        setCmd(-dir * v, dir * v, out);
    }

    void endTurn() {
        if (dualTurnOn_) {
            const float cmd = rotSinceFix_ - dualCmd0_;
            if (fabsf(cmd) >= 25.0f * D2R) {
                const float g = s_ * dualAcc_ / cmd;
                if (g > 0.4f && g < 2.8f) {
                    rotGain_ = rotGainN_ ? (0.6f * rotGain_ + 0.4f * g) : g;
                    ++rotGainN_;
                }
            }
            dualTurnOn_ = false;
        }
        turning_ = false;
    }

    void drive(float v, float errVive, float maxRate, Output& out) {
        float lim = maxRate;
        const float vmm = v * cfg_.mmPerCount;
        if (cfg_.minRadiusMm > 0 && vmm / cfg_.minRadiusMm < lim) lim = vmm / cfg_.minRadiusMm;
        const float wRobot = clampf(cfg_.headKp * errVive, -lim, lim) * s_; // CCW +
        const float d = wRobot * cfg_.trackMm * 0.5f / cfg_.mmPerCount;
        float l = v - d, r = v + d;
        const float lo = l < r ? l : r;
        if (v > 0 && lo < cfg_.minCps) { l += cfg_.minCps - lo; r += cfg_.minCps - lo; }
        setCmd(l, r, out);
    }

    // ---- state estimation
    void predict(float dt) {
        const float a = clampf(dt / 0.12f, 0.0f, 1.0f);
        vL_ += (cmdL_ - vL_) * a;
        vR_ += (cmdR_ - vR_) * a;
        const float w = (vR_ - vL_) * cfg_.mmPerCount / cfg_.trackMm;
        const float v = (vR_ + vL_) * 0.5f * cfg_.mmPerCount;
        // Between Vive samples, propagate smoothly; 50 Hz dual-Vive measurement overrides drift immediately
        th_ = wrapRad(th_ + s_ * w * rotGain_ * dt + kappa_ * v * dt);
        if (turning_) turnAccum_ += w * dt;
        rotSinceFix_ += w * dt;
    }

    Vec avgR() const {
        if (!nAvgR_) return lastR_;
        Vec m; for (int i = 0; i < nAvgR_; ++i) m = add(m, ringR_[i]);
        return mul(m, 1.0f / nAvgR_);
    }

    Vec avgC() const {
        if (!nAvgC_) return C_;
        Vec m; for (int i = 0; i < nAvgC_; ++i) m = add(m, ringC_[i]);
        return mul(m, 1.0f / nAvgC_);
    }

    // Process a dual-sensor sample (L & R). Returns true if geometry is sane.
    bool dualUpdate(Vec R, Vec L, uint32_t now) {
        const Vec rv = cfg_.swapLR ? sub(L, R) : sub(R, L);
        const float sepMm = norm(rv) / cfg_.unitsPerMm;
        const float wantMm = 2.0f * fabsf(cfg_.sensorRightMm);
        // Valid 185 mm baseline across field scale variation (1.15..1.55 u/mm) -> ~110..300 mm nominal
        if (wantMm > 20.0f && (sepMm < 0.52f * wantMm || sepMm > 1.75f * wantMm)) return false;

        dualA_ = ang(rv);
        dualRawMs_ = now ? now : 1;
        liveHalfSep_ = 0.85f * liveHalfSep_ + 0.15f * (0.5f * norm(rv));

        // Turn sign = does the rigid R-L vector rotate the same way as the commanded rotation?
        // (independent of L/R wiring). 2026-12-08 fix: dualPrev_ is updated on EVERY sample and steps
        // > 10 deg count as 0, so a one-frame glitch (x/y swap near x==y) adds and removes nothing;
        // each step is weighted by the sign of the commanded rotation, so a turn that keeps reversing
        // (stuck near +-180 deg error with a wrong sign) still accumulates evidence instead of cancelling.
        const bool stepOk = dualHavePrev_ && now - dualPrevMs_ < 150;
        const float dA = stepOk ? wrapRad(dualA_ - dualPrev_) : 0.0f;
        dualPrev_ = dualA_; dualPrevMs_ = now ? now : 1; dualHavePrev_ = true;
        const float wModel = (vR_ - vL_) * cfg_.mmPerCount / cfg_.trackMm;   // lagged wheel model, CCW +
        if (stepOk && fabsf(dA) < 10.0f * D2R) {
            if (cfg_.learnTurnSign && fabsf(wModel) > 0.25f) {
                signCorr_ += wModel > 0 ? dA : -dA;
                if (fabsf(signCorr_) >= 25.0f * D2R) {
                    const int sReal = signCorr_ > 0 ? 1 : -1;
                    signCorr_ = 0;
                    if (sReal == s_) { signDisagree_ = 0; turnSignSure_ = true; }
                    else if (!turnSignSure_ || ++signDisagree_ >= 2) {
                        s_ = sReal; flipped_ = !flipped_; kappa_ = 0; signDisagree_ = 0; turnSignSure_ = true;
                        offRight_ = -offRight_;            // 'right' basis flips with s_, the sensor does not move
                        applyTeach();
                        th_ = dualHeadingFrom(R, L);
                    }
                }
            }
            if (turning_) {                       // measured rotation of this in-place turn -> rotGain_
                if (!dualTurnOn_) { dualTurnOn_ = true; dualAcc_ = 0; dualCmd0_ = rotSinceFix_; }
                else dualAcc_ += dA;
            }
        }
        if (!turning_) dualTurnOn_ = false;

        const float thD = dualHeadingFrom(R, L);

        if (!haveHeading_) {
            th_ = thD;
            haveHeading_ = true;
        } else {
            const float e = wrapRad(thD - th_);
            if (fabsf(e) > 45.0f * D2R && dualOn() && ++dualRej_ < 4) return false;
            dualRej_ = 0;
            th_ = wrapRad(th_ + 0.45f * e); // fast ~35 ms tracking at 50 Hz
        }

        // Smooth midpoint C = (L + R) / 2 with a 3-point moving average (~40 ms)
        const Vec mid = mul(add(L, R), 0.5f);
        for (int i = (nAvgC_ < 3 ? nAvgC_ : 2); i > 0; --i) ringC_[i] = ringC_[i - 1];
        ringC_[0] = mid;
        if (nAvgC_ < 3) ++nAvgC_;
        C_ = avgC();
        {   // learn where the right sensor really sits on the body (used when the left one drops out)
            const Vec h = unit(th_);
            const Vec rg = s_ > 0 ? mk(h.y, -h.x) : mk(-h.y, h.x);
            const Vec d = sub(R, mid);
            offFwd_ += 0.1f * (dot(d, h) - offFwd_);
            offRight_ += 0.1f * (dot(d, rg) - offRight_);
        }
        if (!moveStartOk_) { moveStart_ = C_; moveStartOk_ = true; }

        lastViveMs_ = now ? now : 1;
        dualMs_ = now ? now : 1;
        ++dualSamples_;
        return true;
    }

    // Process right sensor (also maintains straight-line track fixes for fine dualOffset trim & single-Vive fallback)
    void sampleRight(Vec S, bool dualValid, uint32_t now) {
        if (haveLastR_ && now - lastViveMs_ < 500 && norm(sub(S, lastR_)) > 220 && rejectsR_ < 3) {
            ++rejectsR_;
            return;
        }
        if (rejectsR_ >= 3) nAvgR_ = 0;
        rejectsR_ = 0; lastR_ = S; haveLastR_ = true;
        lastViveMs_ = now ? now : 1;

        for (int i = (nAvgR_ < 4 ? nAvgR_ : 3); i > 0; --i) ringR_[i] = ringR_[i - 1];
        ringR_[0] = S;
        if (nAvgR_ < 4) ++nAvgR_;
        const Vec A = avgR();
        if (!moveStartOk_) { moveStart_ = dualValid ? C_ : A; moveStartOk_ = true; }

        // Straight-line track fix (used in single-Vive fallback, and gently trims residual <10 deg mount offset)
        const bool straight = cmdL_ * cmdR_ > 0 && fabsf(cmdL_ + cmdR_) * 0.5f >= 60.0f &&
                              fabsf(cmdR_ - cmdL_) <= 0.35f * fabsf(cmdR_ + cmdL_);
        const int dirNow = cmdL_ > 0 ? 1 : -1;
        const Vec trackPt = dualValid ? C_ : A;

        if (!straight || (trackOn_ && dirNow != trackDir_)) {
            trackOn_ = false;
            straightN_ = 0;
        } else if (!trackOn_) {
            if (++straightN_ >= 8) {
                trackOn_ = true;
                anchorS_ = trackPt;
                anchorTh_ = th_;
                trackDir_ = dirNow;
            }
        } else {
            const Vec d = sub(trackPt, anchorS_);
            if (norm(d) >= cfg_.trackWinMm * cfg_.unitsPerMm) {
                const float thTrack = ang(mul(d, (float)trackDir_));
                const float half = wrapRad(th_ - anchorTh_) * 0.5f;
                const float delta = wrapRad(thTrack - (anchorTh_ + half));
                const float thMeas = wrapRad(thTrack + half);
                lastMeas_ = thMeas;

                if (dualValid && !goal().taughtDual && !cfg_.goals[1 - gi_].taughtDual) {
                    // Trim fore/aft mounting offset (or even L/R swap!) from unbiased straight-line motion of C_
                    const float rawDual = wrapRad(dualA_ + s_ * PI_F * 0.5f + cfg_.dualOffsetDeg * D2R);
                    const float e = wrapRad(thMeas - rawDual - dualOff_);
                    if (fabsf(e) < 30.0f * D2R) {
                        flip180_ = 0;
                        // high goal: no trim -- off the raw axes the track direction and angle(R-L)+90 disagree by
                        // the raw scale ratio (~1.4), which would teach a wrong offset (sim 12-08: up to 45 deg)
                        if (!high_) dualOff_ = wrapRad(dualOff_ + 0.45f * e);
                        th_ = dualHeadingFrom(S, sub(mul(C_, 2.0f), S));
                    } else if (fabsf(e) > 150.0f * D2R && ++flip180_ >= 2) {
                        // The car moved the opposite way to the two-sensor heading twice in a row:
                        // GPIO11/12 plugs are swapped (or sensors mounted the other way) -> add 180 deg.
                        flip180_ = 0;
                        dualOff_ = wrapRad(dualOff_ + PI_F);
                        offFwd_ = -offFwd_; offRight_ = -offRight_;   // heading turned 180: same sensor, mirrored body coords
                        th_ = dualHeadingFrom(S, sub(mul(C_, 2.0f), S));
                        ++mountFlips_;
                    }
                } else if (!dualOn()) {
                    // Single-Vive fallback: check turnSign vote between track fixes + update heading & curvature bias
                    if (haveHeading_ && cfg_.learnTurnSign && fabsf(rotSinceFix_) >= 40.0f * D2R && fabsf(rotSinceFix_) <= 150.0f * D2R) {
                        const float dm = wrapRad(thMeas - fixTh_);
                        const int sEst = ((dm > 0) == (rotSinceFix_ > 0)) ? 1 : -1;
                        if (fabsf(dm) >= 20.0f * D2R) {
                            if (sEst == s_) ++agree_; else ++disagree_;
                            if (disagree_ > agree_) {
                                s_ = -s_; flipped_ = !flipped_; th_ = thMeas; kappa_ = 0; applyTeach();
                                const int t = agree_; agree_ = disagree_; disagree_ = t;
                            }
                            turnSignSure_ = agree_ > disagree_;
                        }
                    }
                    if (!haveHeading_) {
                        th_ = thMeas;
                        haveHeading_ = true;
                    } else {
                        th_ = wrapRad(th_ + cfg_.trackGain * delta);
                        const float lenMm = norm(d) / cfg_.unitsPerMm;
                        kappa_ = clampf(kappa_ + cfg_.biasGain * trackDir_ * delta / lenMm,
                                        -cfg_.maxBiasPerM * 0.001f, cfg_.maxBiasPerM * 0.001f);
                    }
                }
                ++fixes_;
                fixTh_ = th_;
                rotSinceFix_ = 0;
                anchorS_ = trackPt;
                anchorTh_ = th_;
            }
        }

        if (!dualValid && haveHeading_) {
            const Vec h = unit(th_);
            const Vec r = s_ > 0 ? mk(h.y, -h.x) : mk(-h.y, h.x);
            const Vec liveOff = add(mul(h, offFwd_), mul(r, offRight_));   // learned from dual samples
            C_ = (turning_ && !dualOn()) ? turnCentre_ : sub(A, liveOff);
        }
    }

    Config cfg_;
    Frame fa_, fb_, f_;
    Vec fieldMid_, linePoint_, approachNormal_, approachTangent_;
    float targetWallHeading_ = 0;
    int gi_ = 0, s_ = 1, retries_ = 0;
    State state_ = State::Idle;
    const char* note_ = "Idle";
    char check_[64] = {0};
    uint32_t startMs_ = 0, stateMs_ = 0, lastTick_ = 0, lastViveMs_ = 0, faceOkMs_ = 0, jawDoneMs_ = 0;

    bool haveHeading_ = false, turnSignSure_ = true, flipped_ = false, probeFwd_ = false;
    float th_ = 0, vL_ = 0, vR_ = 0, cmdL_ = 0, cmdR_ = 0;
    Vec C_, lastR_, ringR_[4], ringC_[3], moveStart_;
    bool moveStartOk_ = false;
    int nAvgR_ = 0, nAvgC_ = 0, rejectsR_ = 0;
    bool haveLastR_ = false;

    bool trackOn_ = false;
    int straightN_ = 0, trackDir_ = 1;
    Vec anchorS_;
    float anchorTh_ = 0, lastMeas_ = 0;
    bool turning_ = false;
    Vec turnCentre_;
    float turnAccum_ = 0;

    uint32_t dualRawMs_ = 0, dualMs_ = 0, dualSamples_ = 0;
    float offFwd_ = 6.25f, offRight_ = 115.6f;   // right sensor in body coords (Vive units), learned
    float dualA_ = 0, dualPrev_ = 0, dualAcc_ = 0, dualCmd0_ = 0, rotGain_ = 1.0f, dualOff_ = 0, liveHalfSep_ = 115.6f;
    int dualRej_ = 0, rotGainN_ = 0;
    bool dualSign_ = true, dualTurnOn_ = false;
    bool dualHavePrev_ = false;
    uint32_t dualPrevMs_ = 0;
    float signCorr_ = 0;
    int signDisagree_ = 0, flip180_ = 0, mountFlips_ = 0;

    float kappa_ = 0, fixTh_ = 0, rotSinceFix_ = 0;
    int fixes_ = 0, agree_ = 0, disagree_ = 0;
    float stopMm_ = 210, latTrim_ = 0, err_ = 0, dist_ = 0, along_ = 0, cubeLat_ = 0, psi_ = 0;

    // avoidance / geofence / docking
    Vec box_[4];
    bool boxOk_ = false, boxCcw_ = true;
    AvPhase avPhase_ = AvPhase::None;
    State avFrom_ = State::Goto;
    const char* avReason_ = "";
    const char* stopWhy_ = "";
    int avCount_ = 0, avDir_ = 1, avHitN_ = 0;
    Vec avHit_[8];
    bool avHadSurface_ = false, avVirtual_ = false;
    float avPath_ = 0, avPhasePath_ = 0, avTh0_ = 0, virtFront_ = 99999.0f;
    uint32_t avStart_ = 0, avPhaseMs_ = 0, frontNearMs_ = 0, blockedMs_ = 0, geoOutMs_ = 0, tofDeadMs_ = 0, tofDockMs_ = 0;
    uint32_t rfLostMs_ = 0, rmLostMs_ = 0, rfSeenMs_ = 0, dockRefMs_ = 0, geoHolds_ = 0;
    const char* geoNote_ = nullptr;
    float dockRefAlong_ = 0;

    // high goal
    bool simpleLow_ = false;
    LowStraight lowStraight_;
    bool pointOnly_ = false, pointTurn_ = false;
    float pointHeading_ = 0;
    Vec pointTarget_ = mk(0, 0);
    bool high_ = false;
    HighGoal hg_;
    int hiLeg_ = 0, hiStage_ = 0;
    bool hiTurn_ = false;
    float hiRelHead_ = 0, hiRelIn_ = 0;
    HighRoute rt_;
    float hiFootHead_ = 0;
    uint32_t hiOffMs_ = 0;
    Vec hiSpine_, hiTurnC_;

    // [ROUTE 12-08]
    Obstacle obs_[6];               // [KEEPOUT 12-08] 4 map + 2 temporary (ToF-seen) keepouts
    int obsN_ = 0, mapObsN_ = 0;
    Vec route_[16];
    int routeN_ = 0, routeI_ = 0;   // intermediate waypoints only; the approach point follows the last one
    uint32_t routeCheckMs_ = 0;
    float relShiftMm_ = 0;          // real mm the low-goal release pose was shifted away from an obstacle
    float escapeMm_ = 0;            // straight roll before a blocked in-place turn (this GOTO)
    bool straight_ = false;         // [STRAIGHT 12-08] GOTO without route / in-place turns
    int  alignRetryN_ = 0;
    int  creepN_ = 0;               // [FOREAFT 12-08 night] creep-ins this run          // [RELAX 12-08 night] docked-but-misaligned retries this run
    float blockShift_ = 0;          // [BLOCKSHIFT 12-08] extra approach-line shift (real mm along approachTangent_)
    int  blockShiftN_ = 0;
    bool squareFirst_ = false;      // after a shift: line up on the line before APPROACH
    int  blockN_ = 0;               // [BLOCK 12-08] simple stops this run
    const char* routeWhy_ = "";
    // [DELIVER 12-09]
    float apShiftMm_ = 0;           // real mm the pre-goal point sits along the wall away from an obstacle
    float avBackMm_ = 60.0f;        // length of the current AVOID reverse
    int stuckN_ = 0, repeatN_ = 0;
    float detourMm_ = 0;            // extra planning margin after repeated hits at one spot
    float learn_[6] = {0, 0, 0, 0, 0, 0}; // learned map correction per obstacle (mm, surface moved toward the field)
    int learnN_ = 0;
    uint32_t tofLearnMs_ = 0;
    uint32_t stWinMs_ = 0;
    Vec stC0_;
    float stTh0_ = 0, stExpMm_ = 0, stExpRad_ = 0;
};

}  // namespace GoalNav
