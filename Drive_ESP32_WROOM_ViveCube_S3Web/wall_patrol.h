#pragma once
#include <stdint.h>
#include <math.h>
#include "tof_calibration.h"

// WP17-RECOVER (based on WP16-ARC): continuous right-hand wall following.
//   + inner arc ends only once the rover is roughly parallel to the new face
//   + a short low-gain "settle" after every left turn (no S-shaped snaking)
//   + UNSTICK: encoder stall detection (e.g. a front caster jammed on the
//     3-5 mm ramp lip) -> straight push, reverse-and-turn, retry.
//
// Design rule: keep moving. Corners are driven as arcs, uncertainty slows the
// rover down instead of stopping it, and the only stops are (a) a sensor that
// has gone silent for more than 1 s and (b) a very short back-off when the nose
// or the right side is about to touch something.
//
//   FOLLOW      distance + angle feedback on the right wall, speed scheduled by
//               the front gap.
//   INNER_ARC   wall / obstacle ahead: forward left arc of radius INNER_RADIUS.
//   PIVOT_LEFT  only if the front got too close during the arc.
//   OUTER_ARC   right wall ended (right-middle lost too): forward right arc
//               around the edge, radius computed from the rover geometry.
//   SEEK        no surface after a long right arc: gentle right curve.
//   BACK_OFF    short reverse when contact is imminent, then PIVOT_LEFT.
//   UNSTICK     wheels commanded forward but not turning: push / back / retry.
//
// The motor task is the sole owner; the public interface is kept compatible
// with the WP12-WP15 sketch and web page.
namespace WallPatrol {
constexpr float PI_F = 3.14159265358979323846f;

// ---- Rover geometry (mm). Measured: wheel 65, track 205, RM-to-tail 95-100.
// Measured: axle-to-nose 190-200, width ~240, RF-RM spacing 95-100, ToF height 35-40.
constexpr float AXLE_TO_NOSE_MM = 195.0f;   // measured 190-200
constexpr float HALF_WIDTH_MM = 120.0f;     // measured width ~240
constexpr float SIDE_BASELINE_MM = 97.0f;   // right-front to right-middle spacing, measured 95-100

// ---- Timing / sensing.
constexpr uint32_t SENSOR_FRESH_MS = 250;     // used by the sketch
constexpr uint32_t SENSOR_GRACE_MS = 150;     // keep last command over a short gap
constexpr uint32_t SENSOR_HOLD_MS = 1000;     // then stop and report
constexpr float FRONT_OPTICAL_OFFSET_MM = RoverTof::FRONT_SENSOR_TO_NOSE_MM;

// ---- Speeds (mm/s).
constexpr float INNER_ARC_SPEED_MM_S = 140.0f;
constexpr float OUTER_ARC_SPEED_MM_S = 160.0f;
constexpr float SEEK_SPEED_MM_S = 120.0f;
constexpr float CLOSE_SPEED_MM_S = 60.0f;     // something within a few cm
constexpr float FRONT_RAMP_GAIN_PER_S = 1.5f; // extra speed per mm of spare gap
constexpr float PIVOT_RAD_S = 0.9f;
constexpr float BACK_OFF_SPEED_MM_S = 80.0f, BACK_OFF_MM = 50.0f;

// ---- Inner corner (left arc). Starts when the front gap reaches
// frontTurnMm + INNER_START_EXTRA_MM. With INNER_RADIUS 150, a nose 195 mm
// ahead of the axle and a 240 mm body, the front-right corner keeps ~70 mm from
// the wall ahead at the tightest point of the turn.
constexpr float INNER_RADIUS_MM = 150.0f;
constexpr float INNER_START_EXTRA_MM = 110.0f;
constexpr float INNER_MIN_TURN_RAD = 35.0f * PI_F / 180.0f;
constexpr float INNER_MAX_TURN_RAD = 100.0f * PI_F / 180.0f;
constexpr float INNER_OPEN_TURN_RAD = 70.0f * PI_F / 180.0f;
constexpr float PIVOT_ENTER_FRACTION = 0.55f; // pivot if gap < frontTurn * this
constexpr float PIVOT_MAX_RAD = 120.0f * PI_F / 180.0f;

// ---- Outer corner. When the right-middle sensor loses the surface, the axle
// is still behind the edge, so the rover first rolls straight until the axle
// is level with the edge (no stop), then arcs right with radius
// half width + wall distance + 0.2 * corner margin (~220 mm by default). The
// rover's right side passes the edge with ~(wall + margin) to spare and ends
// about that far from the next face. A tighter arc also needs less room on the
// left (e.g. the 16.5 in pocket between the ramp end and the field wall).
constexpr float OUTER_MIN_TURN_RAD = 25.0f * PI_F / 180.0f;
constexpr float OUTER_MAX_TURN_RAD = 150.0f * PI_F / 180.0f;
constexpr float SEEK_RADIUS_MM = 800.0f;

// ---- Wall-following law, in curvature (1/mm, positive = right):
// kappa = DIST_GAIN * (distance - wall) + ANGLE_GAIN * angle.
// Gives a ~300 mm settling distance, independent of speed.
constexpr float DIST_GAIN = 1.0e-4f, ANGLE_GAIN = 0.016f;
constexpr float FOLLOW_MAX_KAPPA = 1.0f / 180.0f;      // toward the wall (right)
constexpr float FOLLOW_MAX_AWAY_KAPPA = 1.0f / 110.0f; // away from the wall (left)
constexpr float STEEP_ANGLE_RAD = 15.0f * PI_F / 180.0f, STEEP_SPEED_MM_S = 150.0f;
constexpr float WALL_BAND_MM = 120.0f;       // surface counts as "wall" up to wall + this
constexpr uint8_t LOST_FRAMES = 2, SEEN_FRAMES = 2, FRONT_FRAMES = 2;

// ---- Contact protection (the only "stop" conditions besides sensor loss).
constexpr float FRONT_CONTACT_MM = 30.0f;
constexpr float SIDE_CONTACT_MM = 20.0f;
constexpr float SIDE_CLOSE_MM = 45.0f, SIDE_SLOW_MM = 60.0f;

// ---- WP17: inner-arc exit and settle.
// The arc may end early (>= INNER_MIN_TURN) only when both side sensors see the
// new face and it is within INNER_EXIT_ANGLE of parallel; one sensor alone only
// counts after INNER_OPEN_TURN. After any left turn, Follow runs SETTLE_MM with
// a gentler curvature limit so leftover angle is removed in one smooth sweep.
constexpr float INNER_EXIT_ANGLE_RAD = 20.0f * PI_F / 180.0f;
#ifndef WP17_ONE_SIDE_DEG
#define WP17_ONE_SIDE_DEG 55
#endif
constexpr float INNER_ONE_SIDE_TURN_RAD = WP17_ONE_SIDE_DEG * PI_F / 180.0f;
constexpr float SETTLE_MM = 180.0f;
constexpr float SETTLE_MAX_KAPPA = 1.0f / 350.0f;
constexpr float SETTLE_ANGLE_GAIN = 0.010f;
constexpr float SETTLE_SPEED_MM_S = 170.0f;

// ---- WP17: stall detection and recovery (UNSTICK).
// A wheel commanded >= STALL_MIN_CPS forward whose filtered speed stays below
// STALL_FRACTION of the command for STALL_MS is "stuck" (the motor layer would
// otherwise cut power after its own no-motion timeout).
constexpr float STALL_FRACTION = 0.25f;
constexpr uint32_t STALL_MS = 250;
constexpr uint32_t STALL_GRACE_MS = 450;     // after a stop/brake or start
constexpr float STALL_MIN_CPS = 90.0f;
constexpr float SPEED_FILTER_MS = 60.0f;
constexpr float UNSTICK_PUSH_SPEED_MM_S = 330.0f;  // straight, PI saturates to the duty limit
constexpr uint32_t UNSTICK_PUSH_MS = 450;        // first push (no brake needed)
constexpr uint32_t UNSTICK_REPUSH_MS = 750;      // after a reverse: includes the 250 ms motor brake
constexpr float UNSTICK_FREED_MM = 30.0f;          // forward travel that counts as free
constexpr float UNSTICK_BACK_SPEED_MM_S = 100.0f;  // the one reversing wheel
constexpr float UNSTICK_TURN_RAD = 12.0f * PI_F / 180.0f;  // heading change per retry (one-wheel reverse)
constexpr uint32_t UNSTICK_BACK_MAX_MS = 1500;
constexpr uint8_t UNSTICK_MAX_TRIES = 3;
constexpr float UNSTICK_RESET_MM = 200.0f;         // free travel that resets the try counter

constexpr int MAX_COUNTS_PER_SECOND = 1500;
constexpr int MIN_PATROL_COUNTS_PER_SECOND = 100;

struct Config {
    float wheelDiameterMm = 65.0f;
    float trackMm = 205.0f;
    float countsPerRev = 740.0f;
    float midToTailMm = 100.0f;
    float cornerMarginMm = 100.0f;
    float wallMm = 80.0f;
    float cruiseMmPerSec = 300.0f;  // was 250
    float frontTurnMm = 100.0f;
    uint16_t dutyLimit = 85;
    float mmPerCount() const { return PI_F * wheelDiameterMm / countsPerRev; }
    float quarterTurnCounts() const { return trackMm * countsPerRev / (4.0f * wheelDiameterMm); }
    bool valid() const {
        return isfinite(wheelDiameterMm) && wheelDiameterMm >= 20 && wheelDiameterMm <= 200 &&
            isfinite(trackMm) && trackMm >= 80 && trackMm <= 500 &&
            isfinite(countsPerRev) && countsPerRev >= 10 && countsPerRev <= 100000 &&
            isfinite(midToTailMm) && midToTailMm >= 0 && midToTailMm <= 400 &&
            isfinite(cornerMarginMm) && cornerMarginMm >= 20 && cornerMarginMm <= 100 &&
            isfinite(wallMm) && wallMm >= 50 && wallMm <= 200 &&
            isfinite(cruiseMmPerSec) && cruiseMmPerSec >= 30 && cruiseMmPerSec <= 400 &&
            isfinite(frontTurnMm) && frontTurnMm >= 70 && frontTurnMm <= 180 &&
            dutyLimit >= 25 && dutyLimit <= 100;
    }
};

struct Measurement {
    bool valid = false, fresh = false;
    float mm = 0;
    uint32_t frameAt = 0;
    uint16_t rawMm = 0;
    bool noEcho = false;
};
struct Input {
    Measurement front, rightFront, rightMid;
    int32_t leftCount = 0, rightCount = 0;
};
struct Output { int16_t left = 0, right = 0; };
enum class State : uint8_t { Idle, Follow, InnerArc, PivotLeft, OuterArc, Seek, BackOff, Fault, Unstick };
inline const char* name(State state) {
    switch (state) {
    case State::Idle: return "IDLE";
    case State::Follow: return "FOLLOW_RIGHT_WALL";
    case State::InnerArc: return "ARC_LEFT_INNER_CORNER";
    case State::PivotLeft: return "PIVOT_LEFT_FRONT_CLOSE";
    case State::OuterArc: return "ARC_RIGHT_OUTER_CORNER";
    case State::Seek: return "SEEK_RIGHT_SURFACE";
    case State::BackOff: return "BACK_OFF_CONTACT";
    case State::Fault: return "FAULT";
    case State::Unstick: return "UNSTICK_WHEELS_STALLED";
    }
    return "UNKNOWN";
}
inline float clamp(float v, float low, float high) { return v < low ? low : v > high ? high : v; }
inline float wrap(float a) {
    while (a > PI_F) a -= 2 * PI_F;
    while (a < -PI_F) a += 2 * PI_F;
    return a;
}

class Controller {
public:
    bool start(const Config& config, const Input& input, uint32_t now) {
        *this = Controller();
        config_ = config;
        if (!config.valid()) { fail("Invalid patrol settings"); return false; }
        if (!live(input.front) || !live(input.rightFront) || !live(input.rightMid)) {
            fail("Start requires all three ToF sensors to be reporting"); return false;
        }
        previousLeft_ = input.leftCount; previousRight_ = input.rightCount;
        active_ = true; lastLive_ = now; lastTick_ = now; notForwardAt_ = now;
        enter(State::Follow, "Following the wall on the right");
        return true;
    }
    // "Recover" simply restarts continuous following from the current pose.
    bool startRecovery(const Config& config, const Input& input, uint32_t now) { return start(config, input, now); }
    void stop() { active_ = false; state_ = State::Idle; reason_ = "Patrol stopped"; sensorHold_ = false; }
    void fail(const char* reason) {
        stopFront_ = sampleFront_; stopRf_ = sampleRf_; stopRm_ = sampleRm_;
        stopFrontRaw_ = sampleFrontRaw_; stopRfRaw_ = sampleRfRaw_; stopRmRaw_ = sampleRmRaw_;
        active_ = false; state_ = State::Fault; reason_ = reason; sensorHold_ = false;
    }

    Output tick(const Input& input, uint32_t now) {
        const Output out = step(input, now);
        last_ = active_ ? out : Output{};
        return last_;
    }

    // ---- Telemetry (names kept for the existing web page).
    bool active() const { return active_; }
    bool avoiding() const { return state_ != State::Follow && state_ != State::Idle; }
    bool sensorHold() const { return sensorHold_; }
    bool frontNoEcho() const { return active_ && frontNoEcho_; }
    State state() const { return state_; }
    const char* stateName() const { return sensorHold_ ? "SENSOR_HOLD" : name(state_); }
    const char* reason() const { return sensorHold_ ? "Waiting for live ToF frames (stops after 1 s)" : reason_; }
    float headingDegrees() const { return heading_ * 180 / PI_F; }
    float pathMm() const { return path_; }
    float frontGapMm() const { return frontGap_; }
    float triggerCorrectedMm() const { return triggerMm_; }
    uint16_t triggerRawMm() const { return triggerRaw_; }
    float triggerGapMm() const { return triggerGap_; }
    const char* triggerSource() const { return triggerMm_ > 0 ? "LIVE_FRONT" : "NONE"; }
    bool obstacleRemembered() const { return false; }
    float rememberedGapMm() const { return -1; }
    uint8_t frontConfirmFrames() const { return frontNear_; }
    float turnRemainingDegrees() const { return turnedDegrees(); }
    float alignmentErrorDegrees() const { return 0; }
    float recoveryAngleDegrees() const { return 0; }
    uint32_t recoveryElapsedMs() const { return 0; }
    float recoveryInitialMm() const { return -1; }
    float recoveryBestMm() const { return -1; }
    float stopRightFrontMm() const { return stopRf_; }
    float stopRightMiddleMm() const { return stopRm_; }
    float stopFrontMm() const { return stopFront_; }
    uint16_t stopRightFrontRaw() const { return stopRfRaw_; }
    uint16_t stopFrontRaw() const { return stopFrontRaw_; }
    uint16_t stopRightMiddleRaw() const { return stopRmRaw_; }
    uint32_t turns() const { return turns_; }
    uint8_t rightTurnRetries() const { return backOffs_ > 255 ? 255 : static_cast<uint8_t>(backOffs_); }
    bool headingSuspended() const { return false; }
    uint8_t stableWallFrames() const { return 0; }
    uint8_t clearanceRetries() const { return unstickTries_; }
    uint32_t unstickEvents() const { return unstickEvents_; }
    const Config& config() const { return config_; }

private:
    Output step(const Input& input, uint32_t now) {
        if (!active_) return {};
        record(input);
        odometry(input, now);

        // Sensor liveness: a stale or errored sensor (not a clean no-echo)
        // holds briefly, then stops. This is the only non-contact stop.
        if (!live(input.front) || !live(input.rightFront) || !live(input.rightMid)) {
            if (!sensorHold_) { sensorHold_ = true; holdAt_ = now; }
            if (now - holdAt_ >= SENSOR_HOLD_MS) { fail("ToF sensor stopped reporting for 1 s; check wiring"); return {}; }
            if (now - holdAt_ < SENSOR_GRACE_MS && state_ != State::BackOff) return last_;
            return {};
        }
        sensorHold_ = false;

        // Front gap: valid range, or "far" for a clean no-echo.
        frontNoEcho_ = noEcho(input.front);
        frontGap_ = good(input.front) ? input.front.mm - FRONT_OPTICAL_OFFSET_MM : -1.0f;
        const bool frontKnown = frontGap_ >= 0;
        if (input.front.frameAt != frontAt_) {
            frontAt_ = input.front.frameAt;
            frontNear_ = frontKnown && frontGap_ <= innerStart() ?
                static_cast<uint8_t>(frontNear_ < 255 ? frontNear_ + 1 : 255) : 0;
        }

        // Right-side surfaces, with distinct-frame counting.
        const bool rfWall = sideWall(input.rightFront), rmWall = sideWall(input.rightMid);
        countSide(input.rightFront, rfWall, rfAt_, rfLost_, rfSeen_);
        countSide(input.rightMid, rmWall, rmAt_, rmLost_, rmSeen_);

        // ---- Contact protection (any state).
        const float rfMm = good(input.rightFront) ? input.rightFront.mm : 9999.0f;
        const float rmMm = good(input.rightMid) ? input.rightMid.mm : 9999.0f;
        if (state_ != State::BackOff &&
            ((frontKnown && frontGap_ <= FRONT_CONTACT_MM) || fminf(rfMm, rmMm) <= SIDE_CONTACT_MM)) {
            ++backOffs_; backStart_ = path_;
            enter(State::BackOff, frontKnown && frontGap_ <= FRONT_CONTACT_MM ?
                "Nose almost touching: short reverse, then turn left" :
                "Right side almost touching: short reverse, then turn left");
        }

        // ---- Stall detection (forward-driving states only).
        if (stalled(now) && state_ != State::Unstick && state_ != State::BackOff && state_ != State::PivotLeft) {
            if (path_ - lastFreePath_ >= UNSTICK_RESET_MM) unstickTries_ = 0;
            resume_ = state_; resumeTurnStart_ = turnStart_; ++unstickEvents_;
            unstickPhase_ = 0; phaseAt_ = now; phasePath_ = path_;
            turnDir_ = (state_ == State::OuterArc || state_ == State::Seek) ? 1.0f : -1.0f;
            state_ = State::Unstick; reason_ = "Wheels stalled (caster on a lip?): straight push";
        }

        switch (state_) {
        case State::Unstick:
            return unstick(now);

        case State::BackOff:
            if (path_ - backStart_ >= BACK_OFF_MM) {
                enter(State::PivotLeft, "Back-off done; turn left until the front is clear");
                return {};
            }
            return wheels(-BACK_OFF_SPEED_MM_S, 0);

        case State::PivotLeft: {
            const bool clear = !frontKnown || frontGap_ >= config_.frontTurnMm + 60.0f;
            if ((clear && turned() >= 10.0f * PI_F / 180) || turned() >= PIVOT_MAX_RAD) {
                ++turns_; enter(State::Follow, "Front clear after left pivot; continue");
                settleUntil_ = path_ + SETTLE_MM;
                return follow(input, rfWall, rmWall);
            }
            return wheels(0, -PIVOT_RAD_S);
        }

        case State::InnerArc: {
            if (frontKnown && frontGap_ < config_.frontTurnMm * PIVOT_ENTER_FRACTION) {
                enter(State::PivotLeft, "Front closing during left arc; finish the turn in place");
                return {};
            }
            // End the arc as soon as the way ahead is open and either a side
            // surface is back or ~70 deg are done; over-turning around a small
            // or curved obstacle points the rover into open field.
            // WP17: one side sensor seeing something mid-turn is not enough;
            // leaving at a large angle is what produced the S-shaped path.
            const bool bothBack = rfSeen_ >= SEEN_FRAMES && rmSeen_ >= SEEN_FRAMES;
            const bool parallel = bothBack && rfWall && rmWall &&
                fabsf(atanf((input.rightFront.mm - input.rightMid.mm) / SIDE_BASELINE_MM)) <= INNER_EXIT_ANGLE_RAD;
            const bool frontOpen = !frontKnown || frontGap_ > innerStart() + 40.0f;
            const bool oneBack = rfSeen_ >= SEEN_FRAMES || rmSeen_ >= SEEN_FRAMES;
            if ((turned() >= INNER_MIN_TURN_RAD && frontOpen &&
                 (parallel || (oneBack && turned() >= INNER_ONE_SIDE_TURN_RAD) || turned() >= INNER_OPEN_TURN_RAD)) ||
                turned() >= INNER_MAX_TURN_RAD) {
                ++turns_; enter(State::Follow, "Left arc complete; following the new surface");
                settleUntil_ = path_ + SETTLE_MM;
                return follow(input, rfWall, rmWall);
            }
            return arc(INNER_ARC_SPEED_MM_S, -1.0f / INNER_RADIUS_MM, frontKnown);
        }

        case State::OuterArc: {
            // A surface ahead during the arc takes priority.
            if (frontNear_ >= FRONT_FRAMES) return beginInner(input, now);
            if (path_ - outerStartPath_ < rmAheadOfAxle()) {
                turnStart_ = heading_;  // the arc angle counts from the end of the roll
                if (rfSeen_ >= SEEN_FRAMES && rmSeen_ >= SEEN_FRAMES) {
                    enter(State::Follow, "Short gap in the surface; continue following");
                    return follow(input, rfWall, rmWall);
                }
                return arc(OUTER_ARC_SPEED_MM_S, 0.0f, frontKnown);
            }
            if (turned() >= OUTER_MIN_TURN_RAD && rfSeen_ >= SEEN_FRAMES) {
                ++turns_; enter(State::Follow, "Right arc complete; following the next face");
                return follow(input, rfWall, rmWall);
            }
            if (turned() >= OUTER_MAX_TURN_RAD) {
                enter(State::Seek, "No surface after a long right arc: gentle right search");
                return {};
            }
            // Something very close on the right during the arc: tighten less.
            const float k = fminf(rfMm, rmMm) < SIDE_CLOSE_MM ? 0.0f : 1.0f / outerRadius();
            return arc(OUTER_ARC_SPEED_MM_S, k, frontKnown);
        }

        case State::Seek:
            if (frontNear_ >= FRONT_FRAMES) return beginInner(input, now);
            if (rfSeen_ >= SEEN_FRAMES || rmSeen_ >= SEEN_FRAMES) {
                enter(State::Follow, "Right surface found; following");
                return follow(input, rfWall, rmWall);
            }
            return arc(SEEK_SPEED_MM_S, 1.0f / SEEK_RADIUS_MM, frontKnown);

        case State::Follow:
        default:
            if (frontNear_ >= FRONT_FRAMES) return beginInner(input, now);
            // Outer edge: both side sensors have lost the surface they had.
            if (rfLost_ >= LOST_FRAMES && rmLost_ >= LOST_FRAMES && hadSurface_) {
                enter(State::OuterArc, "Right surface ended: roll to the edge, then arc right");
                outerStartPath_ = path_;
                return arc(OUTER_ARC_SPEED_MM_S, 0.0f, frontKnown);
            }
            if (rfLost_ >= LOST_FRAMES && rmLost_ >= LOST_FRAMES && !hadSurface_) {
                enter(State::Seek, "No right surface yet: gentle right search");
                return {};
            }
            return follow(input, rfWall, rmWall);
        }
    }

    // ---- Behaviours.
    Output follow(const Input& input, bool rfWall, bool rmWall) {
        if (rfWall || rmWall) hadSurface_ = true;
        float kappa = 0, angle = 0;
        if (rfWall && rmWall) {
            angle = atanf((input.rightFront.mm - input.rightMid.mm) / SIDE_BASELINE_MM);
            const float distance = 0.5f * (input.rightFront.mm + input.rightMid.mm) * cosf(angle);
            kappa = DIST_GAIN * (distance - config_.wallMm) + (settling() ? SETTLE_ANGLE_GAIN : ANGLE_GAIN) * angle;
            // Convex surfaces (bucket, cylinder) fool the two-point angle:
            // the front reading grows as the surface curves away, which looks
            // like "nose pointing away". Never steer further right while either
            // sensor is already inside the target distance.
            const float nearestSide = fminf(input.rightFront.mm, input.rightMid.mm);
            if (nearestSide < config_.wallMm - 20.0f)
                kappa = fminf(kappa, 3.0f * DIST_GAIN * (nearestSide - config_.wallMm));
            reason_ = "Following the wall on the right";
        } else if (rmWall) {
            // Front sensor already past the end of the surface: hold course,
            // keep only distance feedback, and let the middle sensor reach the edge.
            kappa = DIST_GAIN * (input.rightMid.mm - config_.wallMm);
            reason_ = "Right-front past the edge; holding course to the corner";
        } else if (rfWall) {
            // Only the front sees a surface (new face after a step): approach it.
            kappa = 2.0f * DIST_GAIN * (input.rightFront.mm - config_.wallMm);
            reason_ = "Right-front sees a new surface; closing in";
        }
        // Nose too close to the right: steer away regardless of the law above.
        if (good(input.rightFront) && input.rightFront.mm < SIDE_CLOSE_MM) kappa = fminf(kappa, -1.0f / 200.0f);
        kappa = clamp(kappa, -FOLLOW_MAX_AWAY_KAPPA, FOLLOW_MAX_KAPPA);
        // WP17: right after a left turn, the angle reading is still settling;
        // limit curvature both ways (the close-to-wall override above still wins).
        if (settling() && !(good(input.rightFront) && input.rightFront.mm < SIDE_CLOSE_MM))
            kappa = clamp(kappa, -SETTLE_MAX_KAPPA, SETTLE_MAX_KAPPA);

        float speed = config_.cruiseMmPerSec;
        if (frontGap_ >= 0) speed = fminf(speed, INNER_ARC_SPEED_MM_S + FRONT_RAMP_GAIN_PER_S * (frontGap_ - innerStart()));
        const float nearest = fminf(good(input.rightFront) ? input.rightFront.mm : 9999.0f,
                                    good(input.rightMid) ? input.rightMid.mm : 9999.0f);
        if (nearest < SIDE_SLOW_MM) speed = fminf(speed, CLOSE_SPEED_MM_S + 20.0f);
        if (nearest < SIDE_CLOSE_MM) speed = fminf(speed, CLOSE_SPEED_MM_S);
        // Steep approach to / departure from a surface: keep the correction local.
        if (fabsf(angle) > STEEP_ANGLE_RAD) speed = fminf(speed, STEEP_SPEED_MM_S);
        if (settling()) speed = fminf(speed, SETTLE_SPEED_MM_S);
        speed = fmaxf(speed, CLOSE_SPEED_MM_S);
        return wheels(speed, kappa * speed);
    }
    Output beginInner(const Input& input, uint32_t now) {
        (void)now;
        triggerMm_ = input.front.mm; triggerRaw_ = input.front.rawMm; triggerGap_ = frontGap_;
        enter(State::InnerArc, "Surface ahead: arc left while moving");
        return arc(INNER_ARC_SPEED_MM_S, -1.0f / INNER_RADIUS_MM, frontGap_ >= 0);
    }
    Output arc(float speed, float kappa, bool frontKnown) {
        speed = fminf(speed, config_.cruiseMmPerSec);
        if (frontKnown && state_ != State::InnerArc)
            speed = fminf(speed, fmaxf(CLOSE_SPEED_MM_S, INNER_ARC_SPEED_MM_S + FRONT_RAMP_GAIN_PER_S * (frontGap_ - innerStart())));
        return wheels(speed, kappa * speed);
    }
    float innerStart() const { return config_.frontTurnMm + INNER_START_EXTRA_MM; }
    bool settling() const { return path_ < settleUntil_; }

    // ---- WP17 stall handling.
    bool forwardCommand() const { return last_.left >= 0 && last_.right >= 0 && (last_.left > 0 || last_.right > 0); }
    bool stalled(uint32_t now) {
        if (!forwardCommand()) { notForwardAt_ = now; stallSince_ = 0; return false; }
        if (now - notForwardAt_ < STALL_GRACE_MS) { stallSince_ = 0; return false; }
        const bool leftStuck = last_.left >= STALL_MIN_CPS && speedL_ < STALL_FRACTION * last_.left;
        const bool rightStuck = last_.right >= STALL_MIN_CPS && speedR_ < STALL_FRACTION * last_.right;
        if (!leftStuck && !rightStuck) { stallSince_ = 0; return false; }
        if (!stallSince_) stallSince_ = now ? now : 1;
        return now - stallSince_ >= STALL_MS;
    }
    Output unstick(uint32_t now) {
        if (unstickPhase_ == 0) {
            // Phase 0: straight push. Straight, so a swivel caster lines up with
            // the travel direction and rolls over the lip instead of skidding.
            if (path_ - phasePath_ >= UNSTICK_FREED_MM) return unstickDone(now);
            if (now - phaseAt_ < (unstickTries_ ? UNSTICK_REPUSH_MS : UNSTICK_PUSH_MS)) return wheels(UNSTICK_PUSH_SPEED_MM_S, 0);
            if (unstickTries_ >= UNSTICK_MAX_TRIES) {
                // Give up for now: back off straight and let the normal logic re-plan.
                unstickTries_ = 0; ++backOffs_; backStart_ = path_;
                enter(State::BackOff, "Still stalled after retries: reverse, then turn left");
                return {};
            }
            ++unstickTries_;
            unstickPhase_ = 1; phaseAt_ = now; phasePath_ = path_; turnStart_ = heading_;
            reason_ = "Push failed: reverse while turning, then push again";
            return {};
        }
        // Phase 1: reverse ONE wheel (the left one when the rover was turning
        // left). The rover pivots about the other wheel: the jammed front
        // caster is pulled back off the lip, the heading moves further into
        // the turn so the next approach is less oblique, and the tail barely
        // swings (a full reverse arc pushed the tail into the side wall).
        if (fabsf(wrap(heading_ - turnStart_)) >= UNSTICK_TURN_RAD || now - phaseAt_ >= UNSTICK_BACK_MAX_MS) {
            unstickPhase_ = 0; phaseAt_ = now; phasePath_ = path_; notForwardAt_ = now;
            reason_ = "Retry: straight push";
            return {};
        }
        const int16_t back = static_cast<int16_t>(-lroundf(fmaxf(UNSTICK_BACK_SPEED_MM_S / config_.mmPerCount(), MIN_PATROL_COUNTS_PER_SECOND)));
        return turnDir_ < 0 ? Output{back, 0} : Output{0, back};
    }
    Output unstickDone(uint32_t now) {
        (void)now;
        state_ = resume_; turnStart_ = resumeTurnStart_; stallSince_ = 0; lastFreePath_ = path_;
        if (state_ == State::Follow) settleUntil_ = path_ + SETTLE_MM;
        reason_ = "Free again; continuing";
        return {static_cast<int16_t>(last_.left > 0 ? last_.left : 0), static_cast<int16_t>(last_.right > 0 ? last_.right : 0)};
    }
    float rmAheadOfAxle() const {
        // Right-middle sits SIDE_BASELINE behind the nose sensor and midToTail
        // ahead of the tail; the axle is AXLE_TO_NOSE behind the nose.
        const float axleToTail = fmaxf(0.0f, SIDE_BASELINE_MM + config_.midToTailMm - AXLE_TO_NOSE_MM);
        return fmaxf(0.0f, config_.midToTailMm - axleToTail);
    }
    float outerRadius() const { return HALF_WIDTH_MM + config_.wallMm + 0.2f * config_.cornerMarginMm; }

    // ---- Helpers.
    void enter(State s, const char* why) {
        state_ = s; reason_ = why; turnStart_ = heading_;
        if (s == State::Follow || s == State::Seek) { rfSeen_ = rmSeen_ = 0; }
        if (s == State::InnerArc || s == State::OuterArc || s == State::PivotLeft) { rfSeen_ = rmSeen_ = 0; }
        if (s == State::Follow) frontNear_ = 0;
    }
    float turned() const { return fabsf(wrap(heading_ - turnStart_)); }
    float turnedDegrees() const { return turned() * 180 / PI_F; }
    static bool live(const Measurement& m) { return m.fresh; }
    static bool good(const Measurement& m) { return m.fresh && m.valid && isfinite(m.mm) && m.mm > 0; }
    static bool noEcho(const Measurement& m) { return m.fresh && !m.valid && m.noEcho; }
    bool sideWall(const Measurement& m) const { return good(m) && m.mm <= config_.wallMm + WALL_BAND_MM; }
    static void countSide(const Measurement& m, bool visible, uint32_t& at, uint8_t& lost, uint8_t& seen) {
        if (m.frameAt == at) return;
        at = m.frameAt;
        lost = visible ? 0 : static_cast<uint8_t>(lost < 255 ? lost + 1 : 255);
        seen = visible ? static_cast<uint8_t>(seen < 255 ? seen + 1 : 255) : 0;
    }
    void odometry(const Input& input, uint32_t now) {
        const float dtMs = static_cast<float>(now - lastTick_); lastTick_ = now;
        const int32_t dl = static_cast<int32_t>(static_cast<uint32_t>(input.leftCount) - static_cast<uint32_t>(previousLeft_));
        const int32_t dr = static_cast<int32_t>(static_cast<uint32_t>(input.rightCount) - static_cast<uint32_t>(previousRight_));
        previousLeft_ = input.leftCount; previousRight_ = input.rightCount;
        const float left = dl * config_.mmPerCount(), right = dr * config_.mmPerCount();
        heading_ = wrap(heading_ + (right - left) / config_.trackMm);
        if (dtMs > 0) {
            const float a = fminf(1.0f, dtMs / SPEED_FILTER_MS);
            speedL_ += (dl * 1000.0f / dtMs - speedL_) * a;
            speedR_ += (dr * 1000.0f / dtMs - speedR_) * a;
        }
        path_ += 0.5f * (fabsf(left) + fabsf(right));
    }
    void record(const Input& in) {
        sampleFront_ = good(in.front) ? in.front.mm : -1; sampleRf_ = good(in.rightFront) ? in.rightFront.mm : -1;
        sampleRm_ = good(in.rightMid) ? in.rightMid.mm : -1;
        sampleFrontRaw_ = in.front.rawMm; sampleRfRaw_ = in.rightFront.rawMm; sampleRmRaw_ = in.rightMid.rawMm;
    }
    Output wheels(float forward, float clockwise) const {
        float left = (forward + clockwise * config_.trackMm * 0.5f) / config_.mmPerCount();
        float right = (forward - clockwise * config_.trackMm * 0.5f) / config_.mmPerCount();
        const float largest = fmaxf(fabsf(left), fabsf(right));
        if (largest > MAX_COUNTS_PER_SECOND) { left *= MAX_COUNTS_PER_SECOND / largest; right *= MAX_COUNTS_PER_SECOND / largest; }
        // Arcs: an inner wheel below the motor's reliable minimum is held at
        // zero (pivot about that wheel) rather than stalling at a tiny target.
        if (forward != 0) {
            if (fabsf(left) < MIN_PATROL_COUNTS_PER_SECOND * 0.5f) left = 0;
            if (fabsf(right) < MIN_PATROL_COUNTS_PER_SECOND * 0.5f) right = 0;
        }
        if (left > 0 && left < MIN_PATROL_COUNTS_PER_SECOND) left = MIN_PATROL_COUNTS_PER_SECOND;
        if (left < 0 && left > -MIN_PATROL_COUNTS_PER_SECOND) left = -MIN_PATROL_COUNTS_PER_SECOND;
        if (right > 0 && right < MIN_PATROL_COUNTS_PER_SECOND) right = MIN_PATROL_COUNTS_PER_SECOND;
        if (right < 0 && right > -MIN_PATROL_COUNTS_PER_SECOND) right = -MIN_PATROL_COUNTS_PER_SECOND;
        return {static_cast<int16_t>(lroundf(left)), static_cast<int16_t>(lroundf(right))};
    }

    Config config_;
    State state_ = State::Idle;
    bool active_ = false, sensorHold_ = false, frontNoEcho_ = false, hadSurface_ = false;
    const char* reason_ = "Patrol stopped";
    uint32_t holdAt_ = 0, lastLive_ = 0, turns_ = 0, backOffs_ = 0;
    int32_t previousLeft_ = 0, previousRight_ = 0;
    float heading_ = 0, path_ = 0, frontGap_ = -1, turnStart_ = 0, backStart_ = 0, outerStartPath_ = 0;
    uint32_t frontAt_ = 0, rfAt_ = 0, rmAt_ = 0;
    uint8_t frontNear_ = 0, rfLost_ = 0, rmLost_ = 0, rfSeen_ = 0, rmSeen_ = 0;
    Output last_;
    // WP17
    float resumeTurnStart_ = 0, settleUntil_ = 0, speedL_ = 0, speedR_ = 0, phasePath_ = 0, lastFreePath_ = 0, turnDir_ = -1;
    uint32_t lastTick_ = 0, notForwardAt_ = 0, stallSince_ = 0, phaseAt_ = 0, unstickEvents_ = 0;
    uint8_t unstickPhase_ = 0, unstickTries_ = 0;
    State resume_ = State::Follow;
    float triggerMm_ = 0, triggerGap_ = 0; uint16_t triggerRaw_ = 0;
    float sampleFront_ = -1, sampleRf_ = -1, sampleRm_ = -1, stopFront_ = -1, stopRf_ = -1, stopRm_ = -1;
    uint16_t sampleFrontRaw_ = 0, sampleRfRaw_ = 0, sampleRmRaw_ = 0, stopFrontRaw_ = 0, stopRfRaw_ = 0, stopRmRaw_ = 0;
};
}  // namespace WallPatrol
