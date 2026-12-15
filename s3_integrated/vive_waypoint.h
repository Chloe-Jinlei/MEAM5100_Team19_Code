// vive_nav.h — "drive to Vive points" controller for the drive ESP32 (WP18-VIVE).
// Plain C++ (no Arduino calls) so host_sim/vive_sim.cpp can test it on a PC.
//
// Input : raw Vive readings of the two sensors, as the S3 measures them (microseconds from the
//         sync flash to the sweep, same units as the course's vive510 library and the TA's coordinates).
// Output: left / right wheel targets in encoder counts/s (positive = forward), for motorStep().
//
// Pose, from the two sensors L and R:
//   centre  = (L + R) / 2 + the reference-point offset (refFwd, refLeft, Vive units, along the robot)
//   heading = direction of (L - R) turned by -90 deg, + headingOffsetDeg
//   headingOffsetDeg absorbs: sensors not side by side, the Vive frame being mirrored (adds 180 deg),
//   and which sensor is "left". Measure it with the web page's 2-step heading calibration
//   (drive straight forward ~40 cm by hand between the two presses).
//
// Turning direction: in a mirrored Vive frame a left (counter-clockwise) turn DEcreases the frame
// angle. turnSign = +1 or -1 says which. If the first in-place turn makes the angle error grow,
// the controller flips turnSign once by itself (autoTurnSign) and reports it.
#pragma once
#include <math.h>
#include <stdint.h>

namespace ViveNav {

constexpr int MAX_TARGETS = 3;

struct Point { float x = 0, y = 0; };

struct Sample {               // one VV frame from the S3
    float lx = 0, ly = 0, rx = 0, ry = 0;
    bool lok = false, rok = false;
    uint32_t at = 0;          // millis() when it arrived
    bool valid = false;       // at least one frame received
};

// [VIVE2] Measured sensor mounting (2026-12-07): sensors 185 mm apart left/right,
// the RIGHT one 10 mm further forward than the left one. The car position = midpoint of the two.
#ifndef VIVE_SENSOR_SPACING_MM
#define VIVE_SENSOR_SPACING_MM 185.0f
#endif
#ifndef VIVE_RIGHT_AHEAD_MM
#define VIVE_RIGHT_AHEAD_MM 10.0f
#endif
// Angle between the left->right sensor line and the robot's true left-right axis (~3.1 deg).
inline float mountDeg() { return asinf(VIVE_RIGHT_AHEAD_MM / VIVE_SENSOR_SPACING_MM) * 57.29577951f; }
// The heading offset this mounting needs: -mount in a normal Vive frame, 180+mount in a mirrored one.
inline float geometryOffsetDeg(int turnSign) {
    float a = turnSign > 0 ? -mountDeg() : 180.0f + mountDeg();
    while (a > 180) a -= 360;
    while (a <= -180) a += 360;
    return a;
}
// After the drive-forward calibration: which turnSign matches the measured offset?
// Returns +1 / -1, or 0 if the offset fits neither (left/right sensors swapped?).
inline int inferTurnSign(float measuredOffsetDeg, float toleranceDeg = 45) {
    auto near = [&](float a) { float d = measuredOffsetDeg - a; while (d > 180) d -= 360; while (d <= -180) d += 360; return d < 0 ? -d < toleranceDeg : d < toleranceDeg; };
    if (near(geometryOffsetDeg(1))) return 1;
    if (near(geometryOffsetDeg(-1))) return -1;
    return 0;
}

struct Calib {
    float headingOffsetDeg = -3.1f;   // [VIVE2] default = geometryOffsetDeg(+1) for the 185 / 10 mm mounting
    int   turnSign = 1;           // +1: CCW turn increases the Vive angle. -1: mirrored frame
    float refFwd = 0, refLeft = 0;// robot reference point relative to the sensor midpoint, Vive units
    bool  swapLR = false;         // true if the S3's "left" sensor is physically on the right
};

struct Config {
    Point targets[MAX_TARGETS];
    int   count = 3;
    float arriveRadius = 80;      // Vive units (~mm near the middle of the field; tune on site)
    float slowRadius = 300;       // start slowing down inside this distance
    float cruise = 650;           // counts/s straight-line speed (600 counts/s ~ 165 mm/s)
    float minWheel = 220;         // counts/s; slower wheels stall (motor layer stops below that)
    float turnSpeed = 380;        // counts/s for in-place turns
    float turnEnterDeg = 35;      // |angle error| above this: stop and turn in place
    float turnExitDeg = 12;       // ... until it is below this
    float steerGain = 9;          // counts/s of wheel difference per degree of error while driving
    uint32_t dwellMs = 250;       // stay inside arriveRadius this long to count the point
    uint32_t staleMs = 350;       // no fresh pose for this long: wheels stop and wait
    uint32_t lostFailMs = 4000;   // no pose for this long: give up
    uint32_t runTimeoutMs = 60000;// whole run
    bool  autoTurnSign = true;
};

enum class State : uint8_t { Idle, Turning, Driving, Arrived, WaitVive, Done, Fault };

inline const char* stateName(State s) {
    switch (s) {
        case State::Idle: return "IDLE";
        case State::Turning: return "TURN";
        case State::Driving: return "DRIVE";
        case State::Arrived: return "AT_POINT";
        case State::WaitVive: return "WAIT_VIVE";
        case State::Done: return "DONE";
        default: return "FAULT";
    }
}

inline float wrapDeg(float a) {
    while (a > 180) a -= 360;
    while (a <= -180) a += 360;
    return a;
}
constexpr float RAD2DEG = 57.29577951f;

struct Pose {
    bool ok = false;
    float x = 0, y = 0, hdg = 0, sep = 0;   // hdg in degrees, Vive frame
};

// Pose from one sample. ok = both sensors fresh and a sane separation.
inline Pose poseFrom(const Sample& s, const Calib& c, uint32_t now, uint32_t staleMs) {
    Pose p;
    if (!s.valid || !s.lok || !s.rok || now - s.at > staleMs) return p;
    float lx = s.lx, ly = s.ly, rx = s.rx, ry = s.ry;
    if (c.swapLR) { float t = lx; lx = rx; rx = t; t = ly; ly = ry; ry = t; }
    const float dx = lx - rx, dy = ly - ry;
    p.sep = sqrtf(dx * dx + dy * dy);
    if (p.sep < 5) return p;                                  // sensors on top of each other: bad read
    // R->L vector turned -90 deg = forward (right-handed frame); the offset fixes everything else.
    const float raw = atan2f(-dx, dy) * RAD2DEG;
    p.hdg = wrapDeg(raw + c.headingOffsetDeg);
    const float h = p.hdg / RAD2DEG;
    const float fx = cosf(h), fy = sinf(h);                   // forward unit vector
    const float lfx = -fy * c.turnSign, lfy = fx * c.turnSign;// robot-left unit vector in the frame
    p.x = (lx + rx) * 0.5f + c.refFwd * fx + c.refLeft * lfx;
    p.y = (ly + ry) * 0.5f + c.refFwd * fy + c.refLeft * lfy;
    p.ok = true;
    return p;
}

struct Output { int16_t left = 0, right = 0; };

class Controller {
public:
    bool start(const Config& cfg, const Calib& cal, uint32_t now) {
        if (cfg.count < 1 || cfg.count > MAX_TARGETS || cfg.arriveRadius <= 0) { fail("Bad target list"); return false; }
        cfg_ = cfg; cal_ = cal;
        idx_ = 0; startMs_ = now; lastPoseMs_ = now; inRadiusSince_ = 0; arrivedAt_ = 0;
        turnCheckArmed_ = cfg.autoTurnSign; turnStartMs_ = 0; turnStartErr_ = 0; flipped_ = false;
        state_ = State::WaitVive; reason_ = "Waiting for both Vive sensors";
        return true;
    }
    void stop() { state_ = State::Idle; reason_ = "Stopped"; }
    void fail(const char* why) { state_ = State::Fault; reason_ = why; }
    bool active() const { return state_ != State::Idle && state_ != State::Done && state_ != State::Fault; }
    State state() const { return state_; }
    const char* reason() const { return reason_; }
    int index() const { return idx_; }
    float dist() const { return dist_; }
    float errDeg() const { return err_; }
    const Pose& pose() const { return pose_; }
    const Calib& calib() const { return cal_; }   // turnSign may have been flipped
    bool flippedTurnSign() const { return flipped_; }

    Output tick(const Sample& s, uint32_t now) {
        Output out;
        if (!active()) return out;
        if (now - startMs_ > cfg_.runTimeoutMs) { fail("Run timeout"); return out; }

        if (state_ == State::Arrived) {                       // short stop at the point, then the next one
            if (now - arrivedAt_ < 300) return out;
            if (++idx_ >= cfg_.count) { state_ = State::Done; reason_ = "All points reached"; return out; }
            state_ = State::Turning; reason_ = "Turning to the next point"; turnStartMs_ = 0; inRadiusSince_ = 0;
            return out;
        }

        const Pose fresh = poseFrom(s, cal_, now, cfg_.staleMs);
        // One bad frame (one sensor missed a sweep) must not stop the wheels: keep the last good pose
        // for up to staleMs, then stop and wait.
        if (fresh.ok) { pose_ = fresh; lastPoseMs_ = now; }
        else if (state_ != State::WaitVive && pose_.ok && now - lastPoseMs_ <= cfg_.staleMs) { /* coast on pose_ */ }
        else {
            pose_.ok = false;
            if (now - lastPoseMs_ > cfg_.lostFailMs) { fail("Vive lost too long (both sensors needed)"); return out; }
            state_ = State::WaitVive; reason_ = "Waiting for both Vive sensors";
            inRadiusSince_ = 0; turnStartMs_ = 0;
            return out;                                        // wheels stop while blind
        }

        const Point& t = cfg_.targets[idx_];
        const float dx = t.x - pose_.x, dy = t.y - pose_.y;
        dist_ = sqrtf(dx * dx + dy * dy);
        err_ = wrapDeg(atan2f(dy, dx) * RAD2DEG - pose_.hdg);

        if (state_ == State::WaitVive) { state_ = State::Turning; reason_ = "Turning to the point"; turnStartMs_ = 0; }

        // Arrival: inside the radius for dwellMs.
        if (dist_ < cfg_.arriveRadius) {
            if (!inRadiusSince_) inRadiusSince_ = now ? now : 1;
            if (now - inRadiusSince_ >= cfg_.dwellMs) {
                state_ = State::Arrived; arrivedAt_ = now; reason_ = "Point reached";
                return out;
            }
            return out;                                       // stop inside the circle and confirm
        }
        inRadiusSince_ = 0;

        const float aerr = fabsf(err_);
        if (state_ == State::Driving && aerr > cfg_.turnEnterDeg) { state_ = State::Turning; turnStartMs_ = 0; reason_ = "Re-aiming"; }
        if (state_ == State::Turning && aerr < cfg_.turnExitDeg) { state_ = State::Driving; reason_ = "Driving to the point"; }

        if (state_ == State::Turning) {
            // Learn the turn direction once: if the error grew after turning 0.6 s, the frame is mirrored.
            if (!turnStartMs_) { turnStartMs_ = now ? now : 1; turnStartErr_ = aerr; }
            else if (turnCheckArmed_ && now - turnStartMs_ > 600) {
                turnCheckArmed_ = false;
                if (aerr > turnStartErr_ + 8) { cal_.turnSign = -cal_.turnSign; flipped_ = true; turnStartMs_ = 0; }
            }
            const bool left = (err_ > 0) == (cal_.turnSign > 0);    // CCW needed
            const int16_t v = (int16_t)cfg_.turnSpeed;
            out.left = left ? -v : v;
            out.right = left ? v : -v;
            return out;
        }

        // Driving: forward speed, slowed near the point and when the error is larger.
        float v = cfg_.cruise;
        if (dist_ < cfg_.slowRadius) v = cfg_.minWheel + (cfg_.cruise - cfg_.minWheel) * dist_ / cfg_.slowRadius;
        v *= 1.0f - 0.5f * (aerr / cfg_.turnEnterDeg);
        if (v < cfg_.minWheel) v = cfg_.minWheel;
        float steer = cfg_.steerGain * err_ * (float)cal_.turnSign;  // >0 = turn left (CCW)
        const float maxSteer = v - cfg_.minWheel;                     // keep both wheels moving forward
        if (steer > maxSteer) steer = maxSteer;
        if (steer < -maxSteer) steer = -maxSteer;
        out.left = (int16_t)(v - steer);
        out.right = (int16_t)(v + steer);
        return out;
    }

private:
    Config cfg_;
    Calib cal_;
    State state_ = State::Idle;
    const char* reason_ = "Idle";
    int idx_ = 0;
    uint32_t startMs_ = 0, lastPoseMs_ = 0, inRadiusSince_ = 0, arrivedAt_ = 0, turnStartMs_ = 0;
    float turnStartErr_ = 0, dist_ = 0, err_ = 0;
    bool turnCheckArmed_ = true, flipped_ = false;
    Pose pose_;
};

// Two-step heading calibration: drive straight forward between begin() and finish().
// Returns the headingOffsetDeg that makes the computed heading match the direction of motion.
struct HeadingCal {
    bool started = false;
    float x0 = 0, y0 = 0;
    float rawSumX = 0, rawSumY = 0;   // mean raw heading over both ends (unit-vector average)
    bool begin(const Pose& rawPose) {  // pose computed with headingOffsetDeg = 0, ref offset 0
        if (!rawPose.ok) return false;
        started = true; x0 = rawPose.x; y0 = rawPose.y;
        rawSumX = cosf(rawPose.hdg / RAD2DEG); rawSumY = sinf(rawPose.hdg / RAD2DEG);
        return true;
    }
    // minMove: Vive units the robot must have moved. Returns false if not started / too short.
    bool finish(const Pose& rawPose, float minMove, float& offsetDeg, float& moved) {
        if (!started || !rawPose.ok) return false;
        const float dx = rawPose.x - x0, dy = rawPose.y - y0;
        moved = sqrtf(dx * dx + dy * dy);
        if (moved < minMove) return false;
        started = false;
        const float sx = rawSumX + cosf(rawPose.hdg / RAD2DEG), sy = rawSumY + sinf(rawPose.hdg / RAD2DEG);
        offsetDeg = wrapDeg(atan2f(dy, dx) * RAD2DEG - atan2f(sy, sx) * RAD2DEG);
        return true;
    }
};

}  // namespace ViveNav
