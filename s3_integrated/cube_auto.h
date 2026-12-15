#pragma once
#include <Arduino.h>
#include <esp_system.h>
#include "cube_vision.h"
#include "cube_auto_config.h"
#include "cube_rec.h"        // [REC] flight recorder for reliability analysis

// integrated_v1.2 AutoCube:
// Default scanMode = 0 (Direct Front Creep):
//   WAIT_FRONT (wheels 0,0 until cube seen) -> smooth differential creep APPROACH
//   (gentle turn-in-place only if |err| > pivotTol) -> STOP_BEFORE_GRAB -> optional FINAL_BITE_PUSH -> GRAB_LIFT (950 us).
// Optional scanMode = 1: rotate in place if no cube is visible, but if ANY cube is visible, turn TOWARD it (never away!).
enum class CubeAutoState { Idle, Prepare, Handshake, Search, Align, Approach, Settle, FinalPush, FinalStop, Grab, Done, Fault };
static CubeAutoState caState = CubeAutoState::Idle;
static const char *caNote = "Ready (Front-Creep mode, no blind scan). Place cube ahead & press Start.";
static uint32_t caSince = 0, caStarted = 0, caFrameSeq = 0, caSeen = 0, caHealthyAt = 0;
static bool caTracking = false;
static int caLeft = 0, caRight = 0, caStable = 0;
static CubeBox caBox;
static bool caNearLast = false;   // a close, roughly centered cube was seen within lostGrabWindowMs (for lost -> grab)
static uint32_t caNearAt = 0;     // when that close cube was last seen (0 = not since the last trigger)
static int caMiss = 0;            // fresh frames in a row without a cube
static int caPushMiss = 0;        // during FINAL_BITE_PUSH: fresh frames in a row without a cube
static uint32_t caCoveredAt = 0;  // when the cube covered the camera during the push (0 = not yet)
static const char *caGrabWhy = "-";   // why the last grab started (shown on /s3/auto)
static bool caFromLost = false;   // FINAL_BITE_PUSH entered from the lost->grab fallback

static const char *cubeAutoName() {
  switch (caState) {
    case CubeAutoState::Idle:      return "IDLE";
    case CubeAutoState::Prepare:   return "PREPARE";
    case CubeAutoState::Handshake: return "LINK_START";
    case CubeAutoState::Search:    return "ACQUIRE";
    case CubeAutoState::Align:     return "PIVOT_ALIGN";
    case CubeAutoState::Approach:  return "CREEP_APPROACH";
    case CubeAutoState::Settle:    return "STOP_BEFORE_GRAB";
    case CubeAutoState::FinalPush: return "FINAL_BITE_PUSH";
    case CubeAutoState::FinalStop: return "FINAL_BITE_STOP";
    case CubeAutoState::Grab:      return "GRAB_LIFT";
    case CubeAutoState::Done:      return "DONE_UNVERIFIED";
    default:                       return "FAULT";
  }
}

static bool cubeAutoActive() {
  return caState != CubeAutoState::Idle && caState != CubeAutoState::Done && caState != CubeAutoState::Fault;
}

static void cubeAutoState(CubeAutoState s, const char *note) {
  caState = s; caSince = millis(); caNote = note;
  recEvent((uint8_t)s, note);   // [REC]
  Serial.printf("[AutoCube] %s: %s\n", cubeAutoName(), note);
}

static void cubeAutoStop(const char *reason, bool fault = false) {
  cubeDriveCancel(); caLeft = caRight = 0; caTracking = false; caStable = 0; caNearLast = false; caNearAt = 0; caMiss = 0;
  gripperFreeze();
  cubeAutoState(fault ? CubeAutoState::Fault : CubeAutoState::Idle, reason);
}

static void cubeAutoBegin() {
  Serial.println("[AutoCube v1.2] Front-Creep default (scanMode=0, no blind spin) + /log recorder. CLI: auto, ax, cam, scan 0|1");
}

static bool cubeChoose(const CubeFrame &f, const CubeAutoConfig &cfg, CubeBox &selected) {
  if (!f.ok || millis() - f.at > (uint32_t)cfg.frameMaxAgeMs || !f.count) return false;
  int best = -1, bestCost = 1000000;
  for (int i = 0; i < f.count; ++i) {
    const auto &b = f.boxes[i];
    const int maxW = max(cfg.imageW, 320), maxH = max(cfg.imageH, 320);
    if (b.x < 0 || b.x >= maxW || b.y < 0 || b.y >= maxH || b.w <= 0 || b.h <= 0) continue;
    if (b.y < cfg.topIgnoreY) continue;   // false hits on ceiling lights / wall at the top of the frame
    // Prefer lower-in-frame (closer on floor, larger y) and closer to centerX, plus higher score
    int cost = abs(b.x - cfg.centerX) * 6 - b.y * 2 - b.score;
    // Tracking gate: only boxes near the last one. Dropped after reacquireMisses empty frames, otherwise a cube
    // that moved > 75 px while the detector dropped out (road test 2026-12-07 17:49) is never picked up again.
    if (caTracking && caMiss < max(1, cfg.reacquireMisses)) {
      if (abs(b.x - caBox.x) > 75 || abs(b.y - caBox.y) > 75 || b.w * 2 < caBox.w || b.w > caBox.w * 2) continue;
      cost = abs(b.x - caBox.x) * 3 + abs(b.y - caBox.y) * 2 + abs(b.w - caBox.w) - b.score / 10;
    }
    if (cost < bestCost) { best = i; bestCost = cost; }
  }
  if (best < 0) return false;
  selected = f.boxes[best];
  return true;
}

static bool cubeFillsFrame(const CubeBox &b, const CubeAutoConfig &cfg) {
  // Pure-vision distance gate: requires visible width %, visible height %, AND box bottom near floor edge.
  const int left   = max(0, b.x - b.w / 2);
  const int right  = min(cfg.imageW, b.x + (b.w + 1) / 2);
  const int top    = max(0, b.y - b.h / 2);
  const int bottom = min(cfg.imageH, b.y + (b.h + 1) / 2);
  return (right - left) * 100 >= cfg.imageW * cfg.fillWidthPct &&
         (bottom - top) * 100 >= cfg.imageH * cfg.fillHeightPct &&
         bottom >= cfg.minBottomY;
}

// Time (ms) to drive coverExtraMm at nearSpeed.
static uint32_t cubeCoverExtraMs(const CubeAutoConfig &cfg) {
  if (cfg.coverExtraMm <= 0 || cfg.nearSpeed <= 0 || cfg.wheelMmPerCount <= 0) return 0;
  return (uint32_t)(cfg.coverExtraMm * 1000.0f / (cfg.nearSpeed * cfg.wheelMmPerCount) + 0.5f);
}

static int cubeGrabCenterTol(const CubeAutoConfig &cfg) { return max(cfg.alignTol + 14, 34); }

// Close and roughly in front: if the cube disappears soon after, it is inside the jaw covering the camera.
// (Very close, the box shrinks upward and jitters sideways, so only width and a loose center window count.)
static bool cubeNearAndCentered(const CubeBox &b, const CubeAutoConfig &cfg) {
  const int bottom = min(cfg.imageH, b.y + (b.h + 1) / 2);
  return bottom >= cfg.lostGrabBotY && b.w * 100 >= cfg.imageW * cfg.lostGrabWidthPct &&
         abs(b.x - cfg.centerX) <= max(cfg.pivotTol, cubeGrabCenterTol(cfg));
}

// Remember when a close cube was last seen; caNearLast = still within the window.
static void cubeNoteNear(const CubeBox *b, const CubeAutoConfig &cfg, uint32_t now) {
  if (b && cubeNearAndCentered(*b, cfg)) caNearAt = now;
  caNearLast = caNearAt && now - caNearAt <= (uint32_t)cfg.lostGrabWindowMs;
}

static bool cubeGripReady() {
  auto g = gripperGetStatus();
  return g.pcaOK && strcmp(g.state, "READY") == 0 && g.jawOn && g.liftOn &&
         g.jawNow == g.jawOpenUs && g.liftNow == g.liftDownUs;
}

static bool goalScoreActive();   // [GOAL] goal_score.h
static void cubeAutoCommand(const String &command, bool allowed) {
  if (command == "stop") { cubeAutoStop("Stopped by user"); return; }
  if (command != "start") return;
  if (cubeAutoActive()) { Serial.println("[AutoCube] Already running"); return; }
  if (goalScoreActive()) { caNote = "Goal scoring owns the drive: stop it first"; return; }
  auto d = driveLinkStatus();
  if (!allowed || !d.alive || !d.heard || d.state != 0) {
    caNote = "Need movement permission, two-way drive link, and stopped wheels"; recEvent((uint8_t)caState, caNote); return;
  }
  if (!gripperGetStatus().pcaOK) { caNote = "PCA9685 unavailable"; recEvent((uint8_t)caState, caNote); return; }
  caStarted = millis(); caTracking = false; caStable = 0; caLeft = caRight = 0; caNearLast = false; caNearAt = 0; caMiss = 0; caGrabWhy = "-"; caFromLost = false; caCoveredAt = 0; caPushMiss = 0;
  gripperHandleWebCmd("home", true);
  cubeAutoState(CubeAutoState::Prepare, "Opening/lowering gripper automatically");
}

static void cubeAutoUpdateCore(bool allowed) {
  if (!cubeAutoActive()) return;
  const uint32_t now = millis();
  const auto d = driveLinkStatus();
  const CubeAutoConfig cfg = readCubeConfig();

  if (!allowed || !d.alive || !d.heard) { cubeAutoStop("Permission or drive link lost", true); return; }
  if (now - caStarted > (uint32_t)cfg.runTimeoutMs) { cubeAutoStop("Operation timed out", true); return; }

  if (caState == CubeAutoState::Prepare) {
    if (d.state != 0 || now - caSince > 15000) { cubeAutoStop("Gripper preparation failed or drive moved", true); return; }
    if (cubeGripReady()) {
      cubeDriveStart(esp_random() | 1U);
      cubeAutoState(CubeAutoState::Handshake, "Requesting exclusive drive control");
    }
    return;
  }
  if (caState == CubeAutoState::Handshake) {
    cubeDriveCommand(0, 0);
    if (cubeDriveAck.token == cubeDriveToken && cubeDriveAck.status == 1 && now - cubeDriveAck.at < 200) {
      caFrameSeq = readCubeFrame().sequence; caSeen = caHealthyAt = now;
      cubeAutoState(CubeAutoState::Search,
                    cfg.scanMode ? "Scan enabled: looking for cube" : "Front-only mode: waiting to lock cube in view (no spin)");
    } else if (now - caSince > 1500 || cubeDriveAck.status >= 2) {
      cubeAutoStop("Drive rejected auto session", true);
    }
    return;
  }
  if (cubeDriveAck.status != 1 || now - cubeDriveAck.at > 200 || (uint16_t)(cubeDriveSeq - cubeDriveAck.seq) > 5) {
    cubeAutoStop("Drive stopped (ToF guard / manual override / ACK timeout)", true);
    return;
  }
  if (caState == CubeAutoState::FinalPush) {
    // Watch the camera while pushing: the cube in the jaw covers the lens (white frame, no detection).
    const auto pf = readCubeFrame();
    if (pf.sequence != caFrameSeq) {
      caFrameSeq = pf.sequence;
      if (pf.ok && now - pf.at <= (uint32_t)cfg.frameMaxAgeMs) {
        caHealthyAt = now;
        CubeBox pb;
        if (cubeChoose(pf, cfg, pb)) { caPushMiss = 0; caBox = pb; }
        else if (++caPushMiss >= cfg.coverFrames && !caCoveredAt && cfg.pushUntilCovered) caCoveredAt = now;
      }
    }
    // Once covered, the extra distance always completes (the max time only limits the search for "covered").
    const bool covered = caCoveredAt && now - caCoveredAt >= cubeCoverExtraMs(cfg);
    const bool timeUp  = !caCoveredAt && now - caSince >= (uint32_t)cfg.finalPushMs;
    if (!covered && !timeUp) {
      caLeft = caRight = cfg.nearSpeed;
      cubeDriveCommand(caLeft, caRight);
    } else {
      caLeft = caRight = 0;
      cubeDriveCommand(0, 0, true);
      if (!caFromLost)
        caGrabWhy = covered ? "gate -> pushed until the cube covered the camera -> +extra mm -> grab"
                            : (cfg.pushUntilCovered ? "gate -> push hit the max time (camera never covered)" : "gate -> fixed push");
      cubeAutoState(CubeAutoState::FinalStop, covered ? "Cube covers the camera (in the jaw): stopping to grab"
                                                      : "Push time limit reached: stopping to grab");
    }
    return;
  }
  if (caState == CubeAutoState::FinalStop) {
    caLeft = caRight = 0;
    cubeDriveCommand(0, 0);
    if (now - caSince >= (uint32_t)cfg.stopHoldMs && cubeDriveAck.stopped) {
      gripperHandleWebCmd("grab_lift", true);
      cubeAutoState(CubeAutoState::Grab, "Closing jaw and lifting to 950; wheels held stopped");
    } else if (now - caSince > 3000) {
      cubeAutoStop("Wheels failed to confirm stop after final push", true);
    }
    return;
  }
  if (caState == CubeAutoState::Grab) {
    cubeDriveCommand(0, 0);
    auto g = gripperGetStatus();
    if (strcmp(g.state, "CARRYING") == 0) {
      cubeDriveCancel();
      cubeAutoState(CubeAutoState::Done, "Sequence finished (lifted to 950); visually confirm cube is held");
    } else if (now - caSince > 18000 || !g.pcaOK || strcmp(g.state, "MANUAL") == 0 || strcmp(g.state, "STOPPED") == 0) {
      cubeAutoStop("Gripper sequence interrupted or timed out", true);
    }
    return;
  }

  auto f = readCubeFrame();
  const bool fresh = f.ok && (now - f.at <= (uint32_t)cfg.frameMaxAgeMs);
  if (!fresh) { caLeft = caRight = 0; caStable = 0; caSince = now; }

  if (f.sequence != caFrameSeq) {
    caFrameSeq = f.sequence;
    if (fresh) caHealthyAt = now;
    CubeBox b;
    const bool found = cubeChoose(f, cfg, b);

    if (caState == CubeAutoState::Search) {
      if (fresh) {
        if (found) {
          caBox = b; caSeen = now; caTracking = true; caStable = 0;
          caMiss = 0; cubeNoteNear(&b, cfg, now);
          const int err = b.x - cfg.centerX;
          if (abs(err) <= cfg.pivotTol) {
            // Cube is already in front! Go straight into smooth creeping approach!
            cubeAutoState(CubeAutoState::Approach, "Cube locked ahead: creeping forward with gentle steering");
          } else {
            // Cube is visible near left/right edge: pivot TOWARD it (never blindly spin away!)
            caLeft = (err > 0 ? cfg.alignSpeed : -cfg.alignSpeed) * cfg.turnSign;
            caRight = -caLeft;
            cubeAutoState(CubeAutoState::Align, "Cube seen off-center: pivoting toward cube");
          }
        } else if (cfg.scanMode) {
          caLeft = cfg.scanSpeed * cfg.turnSign;
          caRight = -caLeft;
        } else {
          // scanMode == 0: stay still and wait for cube in front
          caLeft = caRight = 0;
        }
      }
    } else if (!found) {
      caLeft = caRight = 0; caStable = 0; caSince = now;
      cubeDriveCommand(0, 0, true);
      if (fresh) ++caMiss;
      cubeNoteNear(nullptr, cfg, now);
      if (cfg.lostGrabFrames > 0 && caNearLast && caMiss >= cfg.lostGrabFrames) {
        // A close cube was in front moments ago and vanished: it is in the jaw, covering the camera (white frame).
        // Drive coverExtraMm further so it seats deep in the jaw, then stop and grab.
        caNearLast = false; caNearAt = 0;
        caGrabWhy = "lost right after a close box (camera covered) -> +extra mm -> grab";
        if (cubeCoverExtraMs(cfg) == 0) {
          cubeAutoState(CubeAutoState::FinalStop, "Cube vanished at grab range (in the jaw, covering the camera): stop and grab");
        } else {
          caFromLost = true; caPushMiss = cfg.coverFrames; caCoveredAt = now;   // already covered: FINAL_BITE_PUSH runs only the extra distance
          caLeft = caRight = cfg.nearSpeed;
          cubeDriveCommand(caLeft, caRight, true);
          cubeAutoState(CubeAutoState::FinalPush, "Cube vanished at grab range (in the jaw): pushing the extra distance, then grab");
        }
        return;
      }
      if (caState != CubeAutoState::Align)
        cubeAutoState(CubeAutoState::Align, "Target briefly missing: paused waiting for cube");
    } else {
      caBox = b; caSeen = now;
      caMiss = 0; cubeNoteNear(&b, cfg, now);
      const int error = b.x - cfg.centerX;
      const bool full = cubeFillsFrame(b, cfg);

      if (full && abs(error) <= cubeGrabCenterTol(cfg)) {
        // Reached grab size & roughly centered -> brake and settle before closing jaws
        caLeft = caRight = 0; cubeDriveCommand(0, 0, true);
        if (caState != CubeAutoState::Settle) {
          caStable = 1;
          cubeAutoState(CubeAutoState::Settle, "Cube reached grab threshold: stopping before closing gripper");
        } else {
          ++caStable;
          if (now - caSince >= (uint32_t)cfg.stopHoldMs && cubeDriveAck.stopped && caStable >= cfg.confirmFrames) {
            if (cfg.finalPushMs > 0) {
              caLeft = caRight = cfg.nearSpeed;
              caFromLost = false; caPushMiss = 0; caCoveredAt = 0;
              cubeDriveCommand(caLeft, caRight, true);
              cubeAutoState(CubeAutoState::FinalPush, cfg.pushUntilCovered ? "Pushing straight until the cube covers the camera (in the jaw)"
                                                                            : "Blind straight bite push into jaws");
            } else {
              caGrabWhy = "gate -> grab without push";
              gripperHandleWebCmd("grab_lift", true);
              cubeAutoState(CubeAutoState::Grab, "Closing jaw and lifting to 950; wheels held stopped");
            }
            return;
          }
        }
      } else if (abs(error) > cfg.pivotTol) {
        // Large horizontal error -> gentle in-place pivot toward cube
        caStable = 0; caSince = now;
        caLeft = (error > 0 ? cfg.alignSpeed : -cfg.alignSpeed) * cfg.turnSign;
        caRight = -caLeft;
        if (caState != CubeAutoState::Align)
          cubeAutoState(CubeAutoState::Align, "Cube far off-center: pivoting toward cube");
      } else {
        // Inside pivotTol -> smooth creeping forward with proportional differential steering!
        if (caState != CubeAutoState::Approach) {
          caStable = 0;
          cubeAutoState(CubeAutoState::Approach, "Creeping forward toward cube");
        }
        const int base = (b.w * 100 >= cfg.imageW * cfg.slowWidthPct) ? cfg.nearSpeed : cfg.forwardSpeed;
        int delta = 0;
        if (abs(error) > cfg.alignTol) {
          delta = constrain((error * cfg.steerGainX10) / 10, -35, 35) * cfg.turnSign;
        }
        caLeft  = constrain(base + delta, -250, 250);
        caRight = constrain(base - delta, -250, 250);
        const int slow = min(caLeft, caRight);
        if (cfg.minWheelCps > 0 && slow < cfg.minWheelCps) { caLeft += cfg.minWheelCps - slow; caRight += cfg.minWheelCps - slow; }
      }
    }
  }

  if (now - caHealthyAt > (uint32_t)cfg.cameraFailMs) {
    cubeAutoStop("Camera stopped returning fresh frames", true);
    return;
  }
  if (caState != CubeAutoState::Search && now - caSeen > (uint32_t)cfg.targetLostMs) {
    cubeAutoStop("Cube lost while approaching (check close-range model dropout / fill%)", true);
    return;
  }
  cubeDriveCommand(caLeft, caRight);
}

// ---------- [REC] flight recorder ----------
static const char *cubeStateNameOf(uint8_t s) {
  const CubeAutoState keep = caState;
  caState = (CubeAutoState)s;
  const char *n = cubeAutoName();
  caState = keep;
  return n;
}

static uint32_t caRecSeq = 0;
static void cubeRecordStep(bool allowed, bool force) {
  const CubeFrame f = readCubeFrame();
  if (!force && f.sequence == caRecSeq) return;
  caRecSeq = f.sequence;
  const CubeAutoConfig cfg = readCubeConfig();
  CubeBox b;
  const bool found = cubeChoose(f, cfg, b);
  const bool fresh = f.ok && millis() - f.at <= (uint32_t)cfg.frameMaxAgeMs;
  RecRow r = {};
  r.ms = millis(); r.seq = f.sequence; r.state = (uint8_t)caState;
  r.count = f.count; r.raw = f.rawTotal;
  r.flags = (found ? 1 : 0) | (caNearLast ? 2 : 0) | (caCoveredAt ? 4 : 0) | (caTracking ? 8 : 0) |
            (allowed ? 16 : 0) | (fresh ? 32 : 0) | (cubeDriveAck.stopped ? 64 : 0);
  if (found) { r.x = b.x; r.y = b.y; r.w = b.w; r.h = b.h; r.sc = (uint8_t)b.score; }
  if (f.rawTotal) { r.bx = f.bestRaw.x; r.by = f.bestRaw.y; r.bw = f.bestRaw.w; r.bh = f.bestRaw.h;
                    r.bsc = (uint8_t)f.bestRaw.score; r.bcls = (uint8_t)f.bestRaw.target; }
  r.miss = (int8_t)constrain(caMiss, -128, 127); r.pmiss = (int8_t)constrain(caPushMiss, -128, 127);
  r.L = (int16_t)caLeft; r.R = (int16_t)caRight;
  r.ack = cubeDriveAck.status; r.front = cubeDriveAck.frontMm;
  r.grip = gripperGetStatus().state;
  recPushRow(r);
}

static void cubeAutoUpdate(bool allowed) {
  static bool wasActive = false;
  const bool before = cubeAutoActive();
  cubeAutoUpdateCore(allowed);
  const bool active = cubeAutoActive();
  if (active || before || wasActive) cubeRecordStep(allowed, !active);   // last row when a run ends
  wasActive = active;
}

static void cubeRecDump() {
  const CubeAutoConfig c = readCubeConfig();
  Serial.setTxTimeoutMs(100);   // do not drop lines while the Mac is reading
  const uint32_t nRows = min(recRowCount, (uint32_t)REC_MAX_ROWS), nEv = min(recEventCount, (uint32_t)REC_MAX_EVENTS);
  Serial.printf("#REC begin uptime=%lu rows=%lu events=%lu overflow=%d state=%s\n", (unsigned long)millis(),
                (unsigned long)nRows, (unsigned long)nEv, recOverflow() ? 1 : 0, cubeAutoName());
  Serial.printf("#CFG fw=%d fh=%d bot=%d cx=%d atol=%d ptol=%d grabTol=%d sc=%d topy=%d lgf=%d lgbot=%d lgw=%d lgwin=%d minWheel=%d reacq=%d "
                "puc=%d pushMax=%d coverFrames=%d extraMm=%d extraMs=%lu nspd=%d fspd=%d slowW=%d stopHold=%d confirm=%d lostMs=%d\n",
                c.fillWidthPct, c.fillHeightPct, c.minBottomY, c.centerX, c.alignTol, c.pivotTol, cubeGrabCenterTol(c),
                c.minScore, c.topIgnoreY, c.lostGrabFrames, c.lostGrabBotY, c.lostGrabWidthPct, c.lostGrabWindowMs, c.minWheelCps, c.reacquireMisses, c.pushUntilCovered,
                c.finalPushMs, c.coverFrames, c.coverExtraMm, (unsigned long)cubeCoverExtraMs(c), c.nearSpeed,
                c.forwardSpeed, c.slowWidthPct, c.stopHoldMs, c.confirmFrames, c.targetLostMs);
  Serial.printf("#LAST grabWhy=%s | note=%s\n", caGrabWhy, caNote);
  Serial.println("#COLS E,ms,state,note");
  for (uint32_t i = recEventCount - nEv; i < recEventCount; i++) {
    const RecEvent &e = recEvents[i % REC_MAX_EVENTS];
    Serial.printf("E,%lu,%s,%s\n", (unsigned long)e.ms, cubeStateNameOf(e.state), e.note);
  }
  Serial.println("#COLS R,ms,seq,state,count,raw,flags,x,y,w,h,sc,bx,by,bw,bh,bsc,bcls,miss,pmiss,L,R,ack,front,grip");
  for (uint32_t i = recRowCount - nRows; i < recRowCount; i++) {
    const RecRow &r = recRows[i % REC_MAX_ROWS];
    Serial.printf("R,%lu,%lu,%s,%u,%u,%u,%d,%d,%d,%d,%u,%d,%d,%d,%d,%u,%u,%d,%d,%d,%d,%u,%u,%s\n",
                  (unsigned long)r.ms, (unsigned long)r.seq, cubeStateNameOf(r.state), r.count, r.raw, r.flags,
                  r.x, r.y, r.w, r.h, r.sc, r.bx, r.by, r.bw, r.bh, r.bsc, r.bcls, r.miss, r.pmiss, r.L, r.R,
                  r.ack, r.front, r.grip ? r.grip : "?");
  }
  Serial.printf("#REC end rows=%lu events=%lu\n", (unsigned long)nRows, (unsigned long)nEv);
  Serial.flush();
  Serial.setTxTimeoutMs(0);
}

// Serial CLI handler for vision, single-Vive de-swapper, and AutoCube commands
static bool goalScoreSerial(const String &s, bool allowed);   // [GOAL] goal_score.h
static bool highPatrolSerial(const String &s, bool allowed);  // [HPATROL 12-08] high_patrol.h
static bool cubeAutoSerial(const String &s, bool allowed) {
  if (highPatrolSerial(s, allowed)) return true;
  if (goalScoreSerial(s, allowed)) return true;
  if (s == "auto") { cubeAutoCommand("start", allowed); return true; }
  if (s == "recinfo") {   // [REC]
    Serial.printf("#RECINFO uptime=%lu rows=%lu events=%lu overflow=%d active=%d state=%s\n", (unsigned long)millis(),
                  (unsigned long)recRowCount, (unsigned long)recEventCount, recOverflow() ? 1 : 0, cubeAutoActive() ? 1 : 0, cubeAutoName());
    return true;
  }
  if (s == "recsave") {   // [REC] stop an active run first (the user said "stop"), then dump
    if (cubeAutoActive()) cubeAutoStop("Stopped for data save (recsave)");
    cubeRecDump();
    return true;
  }
  if (s == "recclear") { recClear(); Serial.println("#RECCLEAR ok"); return true; }
  if (s == "ax")   { cubeAutoStop("Serial stop"); return true; }
  if (s == "cam")  { cameraPrintDiag(); return true; }
  if (s == "wifi") {
    Serial.printf("[WiFiDiag] mode=%d ssid=\"%s\" ch=%d ip=%s stations=%u txpwr=%d\n",
                  (int)WiFi.getMode(), WiFi.softAPSSID().c_str(), (int)WiFi.channel(),
                  WiFi.softAPIP().toString().c_str(), (unsigned)WiFi.softAPgetStationNum(),
                  (int)WiFi.getTxPower());
    return true;
  }
  if (s == "vx")   { viveToggleDeswap(); return true; }
  if (s == "vr")   { viveResetDeswap(); return true; }

  if (s.startsWith("scan ")) {
    CubeAutoConfig c = readCubeConfig();
    c.scanMode = (s.substring(5).toInt() != 0) ? 1 : 0;
    writeCubeConfig(c);
    Serial.printf("[AutoCube] scanMode=%d (%s)\n", c.scanMode, c.scanMode ? "ROTATE_SCAN" : "FRONT_CREEP_ONLY");
    return true;
  }
  if (s.startsWith("img ")) {
    int sz = s.substring(4).toInt();
    if (sz == 192 || sz == 240 || (sz >= 96 && sz <= 320)) {
      CubeAutoConfig c = readCubeConfig();
      c.imageW = c.imageH = sz;
      c.centerX = sz / 2;
      writeCubeConfig(c);
      Serial.printf("[AutoCube] image=%dx%d centerX=%d\n", c.imageW, c.imageH, c.centerX);
    }
    return true;
  }
  if (s.startsWith("cx ")) {
    CubeAutoConfig c = readCubeConfig();
    c.centerX = constrain(s.substring(3).toInt(), 20, 300);
    writeCubeConfig(c);
    Serial.printf("[AutoCube] centerX=%d\n", c.centerX);
    return true;
  }
  if (s.startsWith("fill ")) {
    int sp = s.indexOf(' ', 5);
    if (sp > 5) {
      CubeAutoConfig c = readCubeConfig();
      c.fillWidthPct  = constrain(s.substring(5, sp).toInt(), 15, 98);
      c.fillHeightPct = constrain(s.substring(sp + 1).toInt(), 15, 98);
      writeCubeConfig(c);
      Serial.printf("[AutoCube] fill=%d%% x %d%%\n", c.fillWidthPct, c.fillHeightPct);
    }
    return true;
  }
  if (s.startsWith("score ")) {
    CubeAutoConfig c = readCubeConfig();
    c.minScore = constrain(s.substring(6).toInt(), 10, 99);
    writeCubeConfig(c);
    Serial.printf("[AutoCube] minScore=%d\n", c.minScore);
    return true;
  }
  if (s.startsWith("turn ")) {
    int ts = s.substring(5).toInt();
    if (ts == 1 || ts == -1) {
      CubeAutoConfig c = readCubeConfig();
      c.turnSign = ts;
      writeCubeConfig(c);
      Serial.printf("[AutoCube] turnSign=%d\n", c.turnSign);
    }
    return true;
  }
  if (s.startsWith("tofgrab ")) {
    CubeAutoConfig c = readCubeConfig();
    c.tofGrabMm = constrain(s.substring(8).toInt(), 0, 300);
    writeCubeConfig(c);
    Serial.printf("[AutoCube] tofGrabMm=%d (0=disabled)\n", c.tofGrabMm);
    return true;
  }
  if (s.startsWith("bot ")) {
    CubeAutoConfig c = readCubeConfig();
    c.minBottomY = constrain(s.substring(4).toInt(), 0, 240);
    writeCubeConfig(c);
    Serial.printf("[AutoCube] minBottomY=%d\n", c.minBottomY);
    return true;
  }
  if (s.startsWith("push ")) {
    CubeAutoConfig c = readCubeConfig();
    c.finalPushMs = constrain(s.substring(5).toInt(), 0, 4000);
    writeCubeConfig(c);
    Serial.printf("[AutoCube] finalPushMs=%d ms (0=immediate grab)\n", c.finalPushMs);
    return true;
  }

  if (cubeAutoActive() && s != "?" && s != "q" && s != "k" && s != "v") {
    cubeAutoStop("Manual gripper command");
  }
  return false;
}
