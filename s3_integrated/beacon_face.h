// beacon_face.h — Lab 4 EC3 "Auto Face" controller, revived UNCHANGED from
//   Final Project/Lab4_2_EC3_SmoothRefine/beacon_face.h (2026-11-16, SmoothRefine).
// On the S3 there are no encoders: beacon_auto.h feeds it a yaw dead-reckoned from the wheel
// speeds it commands to the drive (the drive runs its own wheel-speed PID).
// Continuous, saturation-aware ONE-SHOT auto facing. Host-testable C++17.
#pragma once
#include <stdint.h>
#include <math.h>

struct FaceSample {
    uint32_t now = 0, stamp = 0;
    float yaw = 0;  // (forward-normalized left count - right count) / 2; right is positive.
    float left = 0, right = 0;
    bool moving = false, fresh = false, identified = false, conflict = false;
    bool leftClipped = false, rightClipped = false, dcClipped = false;
    uint8_t frequency = 0;
};
struct FaceCommand { int8_t turn = 0; uint16_t speed = 0; };

class BeaconFaceController {
public:
    static constexpr float STOP_ERROR = 0.020f;
    static constexpr float RESUME_ERROR = 0.035f;  // detector direction display hysteresis
    static constexpr float TRACK_GAIN = 1500.0f;
    static constexpr float MIN_TURN_SPEED = 120.0f;
    static constexpr float MAX_TURN_SPEED = 420.0f;
    static constexpr float SCAN_SPEED = 140.0f;
    static constexpr float FINE_MIN_SPEED = 100.0f;
    static constexpr float FINE_MAX_SPEED = 160.0f;
    static constexpr float FINE_STOP_ERROR = 0.006f;
    static constexpr uint32_t VERIFY_MS = 600;
    static constexpr float SPEED_SLEW = 1000.0f;
    static constexpr float CENTER_TOLERANCE = 6.0f;
    static constexpr float BRAKE_LOOKAHEAD_S = 0.08f;
    static constexpr uint32_t SETTLE_MS = 400;
    static constexpr uint32_t ALIGN_TIMEOUT_MS = 60000;
    static constexpr uint32_t SCAN_TIMEOUT_MS = 45000;
    static constexpr float MAX_SCAN_TRAVEL = 6000.0f;
    enum Mode { Track, FindFirstEdge, FindOtherEdge, ReturnCenter, Verify, Completed, Fault };

    void reset(uint32_t now, float yaw, int turnSign = 1) {
        *this = BeaconFaceController();
        turnSign_ = turnSign < 0 ? -1 : 1;
        lastYaw_ = yaw;
        lastUpdate_ = now;
        invalidSince_ = now;
        runStarted_ = now;
        pauseUntil_ = now + 100;
    }
    const char* status() const { return status_; }
    Mode mode() const { return mode_; }
    float error() const { return rawError_; }
    float center() const { return center_; }
    bool completed() const { return mode_ == Completed; }
    bool failed() const { return mode_ == Fault; }
    bool estimated() const { return estimated_; }
    bool aligned() const { return completed() && !estimated_; }

    FaceCommand update(const FaceSample& s) {
        const uint32_t elapsed = s.now - lastUpdate_;
        const float dt = fminf(0.1f, elapsed * 0.001f);
        const float deltaYaw = s.yaw - lastYaw_;
        if (elapsed) velocity_ += 0.3f * (deltaYaw * 1000.0f / elapsed - velocity_);
        lastUpdate_ = s.now;
        lastYaw_ = s.yaw;
        if (completed() || failed()) return {};  // terminal until the user starts a NEW run
        if (s.now - runStarted_ > ALIGN_TIMEOUT_MS) return fail("Alignment timeout: restart / check sensors");
        const bool scanning = mode_ == FindFirstEdge || mode_ == FindOtherEdge || mode_ == ReturnCenter ||
                              (mode_ == Verify && estimated_);
        if (scanning) scanTravel_ += fabsf(deltaYaw);
        if (!s.fresh || s.conflict || s.dcClipped) {
            requestedSpeed_ = signedSpeed_ = 0;
            stable_ = badVerify_ = 0;
            clearVerify();
            filterReady_ = false;
            cleanFrames_ = 0;
            if (scanning) return fail("Scan interrupted: restart Auto Face");
            if (s.conflict || s.dcClipped)
                return fail(s.conflict ? "Different beacons: cannot face" : "DC clipped: check circuit / reduce gain");
            if (!invalid_) { invalid_ = true; invalidSince_ = s.now; }
            if (s.now - invalidSince_ > 3000) return fail("ADC data unavailable: restart Auto Face");
            status_ = "Waiting for fresh ADC data";
            return {};
        }
        invalid_ = false;
        if (s.identified) lastIdentifiedAt_ = s.now;
        if (scanning && (s.now - scanStarted_ > SCAN_TIMEOUT_MS || scanTravel_ > MAX_SCAN_TRAVEL))
            return fail("Scan limit: reduce gain / check encoders");
        if (scanning && ((s.identified && s.frequency != scanFrequency_) || s.now - lastIdentifiedAt_ > 750))
            return fail("Beacon changed/lost during scan");
        if (s.moving && fabsf(signedSpeed_) > 1) {
            const int dir = signedSpeed_ > 0 ? 1 : -1;
            if (monitorDirection_ != dir) {
                monitorDirection_ = static_cast<int8_t>(dir); monitorYaw_ = s.yaw; monitorAt_ = s.now;
            }
            const float travel = (s.yaw - monitorYaw_) * dir;
            if (travel < -6) return fail("Encoder direction mismatch: check wiring");
            if (travel >= 2) { monitorYaw_ = s.yaw; monitorAt_ = s.now; }
            if (s.now - monitorAt_ > 1200) return fail("Turn stalled: check encoders");
        } else monitorDirection_ = 0;

        const bool newWindow = s.stamp != lastStamp_;
        const float previousRaw = rawError_;
        if (newWindow) {
            lastStamp_ = s.stamp;
            // Approximate the center position of the 50 ms ADC window.
            sampleYaw_ = s.yaw - velocity_ * 0.025f;
            const float sum = s.left + s.right;
            rawError_ = sum > 0 ? (s.right - s.left) / sum : 0;
            const bool clean = s.identified &&
                               !s.leftClipped && !s.rightClipped;
            if (!clean) {
                filterReady_ = false;
                cleanFrames_ = 0;
                errorRate_ = 0;
                lastFrameAt_ = 0;
                if (s.leftClipped || s.rightClipped) fine_ = true;
            } else {
                const float prior = filteredError_;
                const uint32_t frameElapsed = s.now - lastFrameAt_;
                if (!filterReady_) {
                    filteredError_ = rawError_;
                    errorRate_ = 0;
                    filterReady_ = true;
                } else {
                    filteredError_ += 0.55f * (rawError_ - filteredError_);
                    errorRate_ = lastFrameAt_ && frameElapsed ?
                        (filteredError_ - prior) * 1000.0f / frameElapsed : 0;
                }
                lastFrameAt_ = s.now;
                if (cleanFrames_ < 255) ++cleanFrames_;
            }
        }
        if (static_cast<int32_t>(s.now - pauseUntil_) < 0) return command(0, dt);
        const bool both = s.leftClipped && s.rightClipped;
        if (mode_ == Verify) {
            requestedSpeed_ = signedSpeed_ = 0;
            if (s.moving || fabsf(deltaYaw) > 0.5f ||
                fabsf(s.yaw - verifyAnchor_) > 1.0f ||
                fabsf(velocity_) > 5.0f) {
                verifyAnchor_ = s.yaw;
                settleUntil_ = s.now + SETTLE_MS;
                stable_ = badVerify_ = 0;
                clearVerify();
                return {};
            }
            if (static_cast<int32_t>(s.now - settleUntil_) < 0 ||
                !newWindow) return {};

            const bool valid = s.identified &&
                               s.frequency == verifyFrequency_;
            const bool onTarget = valid && (estimated_ ?
                fabsf(center_ - s.yaw) <= CENTER_TOLERANCE :
                !s.leftClipped && !s.rightClipped &&
                fabsf(rawError_) <= 0.015f);

            if (onTarget) {
                badVerify_ = 0;
                if (!verifyCount_) verifyStarted_ = s.now;
                ++verifyCount_;
                verifySum_ += rawError_;
                verifySquares_ += rawError_ * rawError_;

                if (verifyCount_ < 12 ||
                    s.now - verifyStarted_ < VERIFY_MS) return {};

                const float mean = verifySum_ / verifyCount_;
                const float variance = fmaxf(
                    0.0f, verifySquares_ / verifyCount_ - mean * mean
                );
                if (estimated_ ||
                    (fabsf(mean) <= 0.008f &&
                     variance <= 0.000036f)) {
                    mode_ = Completed;
                    status_ = estimated_ ?
                        "Estimated saturation midpoint reached" :
                        "Alignment complete";
                    return {};
                }
            } else {
                clearVerify();
                if (++badVerify_ < 2) return {};
            }

            badVerify_ = 0;
            clearVerify();
            if (++verifyAttempts_ > 20)
                return fail("Cannot settle: check signal / minimum turn speed");

            mode_ = estimated_ ? ReturnCenter : Track;
            fine_ = true;
            filterReady_ = false;
            cleanFrames_ = 0;
            lastFrameAt_ = 0;
            status_ = estimated_ ?
                "Continuous midpoint correction" :
                "Continuous low-speed correction";
            return {};
        }
        if (!newWindow) return command(requestedSpeed_, dt);

        if (mode_ == FindFirstEdge) {
            if (both) { lastInside_ = sampleYaw_; boundaryConfirm_ = 0; }
            else {
                if (!boundaryConfirm_) firstOutside_ = sampleYaw_;
                if (++boundaryConfirm_ >= 3) {
                    edgeA_ = 0.5f * (lastInside_ + firstOutside_);
                    scanDirection_ = -scanDirection_;
                    crossedInside_ = false;
                    boundaryConfirm_ = 0;
                    mode_ = FindOtherEdge;
                    status_ = "Continuous scan: opposite edge";
                    pauseUntil_ = s.now + 300;
                    return command(0, dt);
                }
            }
            return command(scanDirection_ * SCAN_SPEED, dt);
        }
        if (mode_ == FindOtherEdge) {
            if (both) { crossedInside_ = true; lastInside_ = sampleYaw_; boundaryConfirm_ = 0; }
            else if (crossedInside_) {
                if (!boundaryConfirm_) firstOutside_ = sampleYaw_;
                if (++boundaryConfirm_ >= 3) {
                    const float edgeB = 0.5f * (lastInside_ + firstOutside_);
                    center_ = 0.5f * (edgeA_ + edgeB);
                    mode_ = ReturnCenter;
                    estimated_ = true;
                    status_ = "Smooth return to estimated midpoint";
                    pauseUntil_ = s.now + 300;
                    return command(0, dt);
                }
            }
            return command(scanDirection_ * SCAN_SPEED, dt);
        }
        if (mode_ == ReturnCenter) {
            const float remaining = center_ - s.yaw;
            const float predicted = remaining - velocity_ * BRAKE_LOOKAHEAD_S;
            if (fabsf(remaining) <= CENTER_TOLERANCE ||
                (fabsf(remaining) < 40 && remaining * predicted <= 0)) return verify(s, true);
            return command((remaining > 0 ? 1 : -1) *
                           fminf(200.0f, fmaxf(FINE_MIN_SPEED, 2.0f * fabsf(remaining))), dt);
        }
        if (!s.identified) {
            if (!searching_) { searching_ = true; searchStarted_ = s.now; searchOrigin_ = s.yaw; }
            if (s.now - searchStarted_ > 20000 || fabsf(s.yaw - searchOrigin_) > 4000)
                return fail("Search limit: beacon not identified");
            status_ = "Continuous beacon search";
            return command(lastTurn_ * 200.0f, dt);
        }
        searching_ = false;
        if (both) {
            mode_ = FindFirstEdge;
            scanStarted_ = s.now;
            scanTravel_ = 0;
            scanFrequency_ = s.frequency;
            scanDirection_ = lastTurn_;
            lastInside_ = sampleYaw_;
            boundaryConfirm_ = 0;
            status_ = "Both clipped: continuous boundary scan";
            return command(scanDirection_ * SCAN_SPEED, dt);
        }
        if (s.leftClipped || s.rightClipped) {
            lastTurn_ = (s.rightClipped ? 1 : -1) * turnSign_;
            status_ = "Continuous turn: one channel clipped";
            return command(lastTurn_ * 200.0f, dt);
        }
        const float magnitude = fabsf(rawError_);
        fine_ = magnitude < 0.12f || (fine_ && magnitude < 0.18f);

        const bool crossed = fine_ &&
                             previousRaw * rawError_ < 0 &&
                             magnitude < 0.025f;
        const float predicted =
            filteredError_ + errorRate_ * BRAKE_LOOKAHEAD_S;
        const bool brakingSoon = fine_ &&
                                 magnitude < 0.025f &&
                                 filteredError_ * predicted < 0;

        if (cleanFrames_ >= 3 &&
            (magnitude <= FINE_STOP_ERROR || crossed || brakingSoon))
            return verify(s, false);

        // Already balanced at startup: collect clean windows first.
        if (!s.moving && magnitude <= FINE_STOP_ERROR &&
            cleanFrames_ < 3) return command(0, dt);

        lastTurn_ = (rawError_ > 0 ? 1 : -1) * turnSign_;
        status_ = fine_ ?
            "Continuous low-speed approach" :
            "Continuous coarse alignment";
        const float minimum =
            fine_ ? FINE_MIN_SPEED : MIN_TURN_SPEED;
        const float maximum =
            fine_ ? FINE_MAX_SPEED : MAX_TURN_SPEED;
        return command(
            lastTurn_ * fminf(
                maximum,
                fmaxf(minimum, TRACK_GAIN * fabsf(filteredError_))
            ), dt
        );
    }

private:
    FaceCommand command(float target, float dt) {
        requestedSpeed_ = target;
        if (target == 0) { signedSpeed_ = 0; return {}; }
        if (signedSpeed_ * target < 0) signedSpeed_ = 0;
        if (signedSpeed_ == 0) signedSpeed_ = (target > 0 ? 1 : -1) * fminf(MIN_TURN_SPEED, fabsf(target));
        const float change = SPEED_SLEW * dt;
        signedSpeed_ += fmaxf(-change, fminf(change, target - signedSpeed_));
        return {static_cast<int8_t>(signedSpeed_ > 0 ? 1 : -1),
                static_cast<uint16_t>(fabsf(signedSpeed_) + 0.5f)};
    }
    FaceCommand verify(const FaceSample& s, bool estimated) {
        mode_ = Verify;
        estimated_ = estimated;
        verifyFrequency_ = s.frequency;
        verifyAnchor_ = s.yaw;
        clearVerify();
        stable_ = badVerify_ = 0;
        settleUntil_ = s.now + SETTLE_MS;
        requestedSpeed_ = signedSpeed_ = 0;
        status_ = estimated ? "Verifying saturation midpoint" : "Verifying final alignment";
        return {};
    }
    void clearVerify() {
        verifyCount_ = 0;
        verifyStarted_ = 0;
        verifySum_ = verifySquares_ = 0;
    }
    FaceCommand fail(const char* message) {
        mode_ = Fault; status_ = message;
        requestedSpeed_ = signedSpeed_ = 0;
        return {};
    }
    float sampleYaw_ = 0, verifyAnchor_ = 0;
    float verifySum_ = 0, verifySquares_ = 0;
    uint32_t verifyStarted_ = 0;
    uint16_t verifyCount_ = 0;
    uint8_t cleanFrames_ = 0, verifyFrequency_ = 0;
    bool fine_ = false;
    Mode mode_ = Track;
    const char* status_ = "Starting one-shot alignment";
    float rawError_ = 0, filteredError_ = 0, errorRate_ = 0, lastYaw_ = 0, velocity_ = 0;
    float requestedSpeed_ = 0, signedSpeed_ = 0;
    float edgeA_ = 0, center_ = 0, lastInside_ = 0, firstOutside_ = 0, scanTravel_ = 0;
    float searchOrigin_ = 0, monitorYaw_ = 0;
    uint32_t lastUpdate_ = 0, lastStamp_ = 0, lastFrameAt_ = 0, lastIdentifiedAt_ = 0;
    uint32_t scanStarted_ = 0, searchStarted_ = 0, pauseUntil_ = 0, settleUntil_ = 0, monitorAt_ = 0, invalidSince_ = 0;
    uint32_t runStarted_ = 0;
    uint8_t stable_ = 0, badVerify_ = 0, boundaryConfirm_ = 0, scanFrequency_ = 0, verifyAttempts_ = 0;
    int8_t lastTurn_ = 1, scanDirection_ = 1, turnSign_ = 1, monitorDirection_ = 0;
    bool filterReady_ = false, crossedInside_ = false, estimated_ = false, searching_ = false, invalid_ = false;
};
