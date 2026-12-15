#pragma once
#include <Arduino.h>

// Runtime-tunable vision & approach parameters for on-robot testing (integrated_v1).
// Class 0 is the trained white cube class. Coordinates (x, y) from SSCMA boxes() are box CENTERS.
struct CubeAutoConfig {
  int scanMode        = 0;    // 0 = Front-only creep approach (NO blind spin!); 1 = Rotate-to-scan
  int imageW          = 240;  // confirmed 240x240 from SenseCraft log
  int imageH          = 240;
  int centerX         = 105;  // calibrated for slight camera mount offset (was 120; front cube read ~99-103)
  int alignTol        = 24;   // straight-ahead deadband (+/- px)
  int pivotTol        = 58;   // beyond +/-58 px: pause forward & gently pivot toward cube; inside: smooth differential creep
  int scanTol         = 34;   // brake window when scanMode == 1
  // 2026-12-07 camtest (516 frames): the closest STABLE box is ~157x132 px (65% x 55%), bottom 232..236.
  // Width never reached 70% and height is capped ~55% because the box bottom is cut by the frame edge,
  // so the old 70% / 62% gate could never fire. Closer than that the camera saturates and loses the cube.
  // 2026-12-07 21:46 camtest (622 frames): box sizes are quantized (..., 120, 132, 157 px), so at grab
  // range w flickers 132 (55%) <-> 157 (65%). 54% accepts the 132 step; bottom >= 230 keeps it near-only
  // (every pass in the data had bottom 232..240). The cube entered the jaw at x = 107..112 -> centerX 105 is right.
  int fillWidthPct    = 54;   // visible box width % to stop and grab
  int fillHeightPct   = 52;   // visible box height % to stop and grab (h caps ~55%: bottom cut by frame edge)
  int minBottomY      = 230;  // box bottom (y + h/2) must be >= 230 of 240
  // Cube inside the jaw covers the camera (all white, valid=0). If the last box was at grab range and
  // centered and then this many fresh frames have NO cube, stop and grab anyway. 0 = off.
  // Stricter after the 2nd road test (it stopped short): the last boxes before the cube really entered the jaw
  // had bottom 240 and w 132 (55%), and the white-out then lasted 8..22 frames.
  // 3rd road test (run_logs/20261207_173825, 10 of 10 failures): when the cube is really close the box
  // SHRINKS UPWARD (bottom 240 -> 139..190) and jitters left/right (dx up to +/-52) for ~0.5 s before the
  // white-out, so "the LAST box was at grab range" never held and the robot paused, then faulted.
  // Now: a big box (w >= lostGrabWidthPct, |dx| <= pivotTol) seen within lostGrabWindowMs before the
  // white-out is enough. Replay: 10/10 real jaw entries trigger, 0 false triggers.
  int lostGrabFrames  = 3;
  int lostGrabBotY    = 0;    // optional: also need bottom >= this (0 = off; bottom is unreliable that close)
  int lostGrabWidthPct = 50;  // box width (120 px step and up) = "close"
  int lostGrabWindowMs = 1500;// the close box must be at most this old when the cube vanishes
  int topIgnoreY      = 65;   // ignore boxes whose CENTER y < this (ceiling light / wall false hits at y 20..49; real cubes y >= 80). 0 = off
  int slowWidthPct    = 42;   // slow down from forwardSpeed to nearSpeed above this width %
  int minScore        = 35;   // minimum confidence score (real cube reads 46..76)
  int scanSpeed       = 65;   // gentle rotate speed when scanMode == 1 (counts/s)
  int alignSpeed      = 65;   // gentle pivot speed when |error| > pivotTol (counts/s)
  int forwardSpeed    = 120;  // gentle creep speed far (counts/s)
  int nearSpeed       = 75;   // gentle creep speed near (counts/s)
  // Drive cancels the cube session when a wheel shows no encoder progress for 750 ms (NO_MOTION_MS, duty
  // limit 35 in cube mode). Road tests: the inner wheel at 42..50 counts/s stalled -> "Drive stopped" (2 of 2 cases).
  // Steering keeps the difference but lifts both wheels so the slower one is >= this. 0 = off.
  int minWheelCps     = 70;
  int reacquireMisses = 3;    // after this many empty frames, stop requiring the new box to be near the old one
  int steerGainX10    = 6;    // differential steer gain * 10: delta = (error * steerGainX10) / 10, clamped to +/-35 counts/s
  int turnSign        = 1;    // -1 only if camera image / turn direction is inverted
  // After the grab gate the robot pushes straight at nearSpeed UNTIL the cube covers the camera (it is in the
  // jaw: coverFrames fresh frames with no cube), then coverExtraMs more, then stops and grabs. finalPushMs is the
  // safety limit for that push. pushUntilCovered = 0 -> old behaviour: fixed blind push of finalPushMs.
  int pushUntilCovered = 1;
  int finalPushMs     = 1500; // max push time (ms); fixed push time when pushUntilCovered = 0
  int coverFrames     = 2;    // fresh frames without a cube = camera covered by the cube in the jaw
  // White-out (camera covered, by the push above OR by the lost->grab fallback): drive this much further
  // at nearSpeed before stopping and grabbing, so the cube seats deep in the jaw. 0 = stop at once.
  // The S3 has no encoders: distance is converted to time with the drive's wheel (wall_patrol.h:
  // 65 mm wheel, 740 counts/rev -> 0.276 mm/count). 30 mm at 75 counts/s = ~1.45 s.
  int coverExtraMm    = 30;
  float wheelMmPerCount = 0.276f;
  int tofGrabMm       = 0;    // 0 = disabled; >0 = also trigger grab when centered & front ToF <= mm
  int stopHoldMs      = 350;
  int confirmFrames   = 2;
  int frameMaxAgeMs   = 600;
  int cameraFailMs    = 1800;
  int targetLostMs    = 2500;
  int runTimeoutMs    = 120000;
};

static portMUX_TYPE cubeCfgMux = portMUX_INITIALIZER_UNLOCKED;
static CubeAutoConfig cubeCfg;

static inline CubeAutoConfig readCubeConfig() {
  portENTER_CRITICAL(&cubeCfgMux);
  CubeAutoConfig c = cubeCfg;
  portEXIT_CRITICAL(&cubeCfgMux);
  return c;
}

static inline void writeCubeConfig(const CubeAutoConfig &c) {
  portENTER_CRITICAL(&cubeCfgMux);
  cubeCfg = c;
  portEXIT_CRITICAL(&cubeCfgMux);
}
