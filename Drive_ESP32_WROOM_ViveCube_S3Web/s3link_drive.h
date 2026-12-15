// [VIVELINK] WP18-VIVE copy: also accepts VV frames (raw Vive readings) from the S3, see S3Link::vive().
// s3link_drive.h — DRIVE side (classic ESP32-WROOM, "ESP32 Dev Module") of the UART link to the S3.
// Needs linkframe.h in the same sketch folder (identical copy of the S3's linkframe.h).
//
// ===================== WIRING (3 wires) =====================
//   drive GPIO16 (RX2)  <-  S3 GPIO42 (TX)
//   drive GPIO17 (TX2)  ->  S3 GPIO39 (RX)
//   drive GND           --  S3 GND                 (required)
//   Both boards are 3.3 V: no level shifter. Do NOT join their 5V / 3V3 pins.
//   GPIO16/17 are free in WP16/WP17 (motors 4 5 25 26, encoders 32 33 18 19, ToF 21 22, XSHUT 13 14 27).
//
// ===================== PROTOCOL v2 =====================
// 115200 baud 8N1, one ASCII frame per line: TAG,<n>,<n>,...*HH\n  (HH = XOR of the chars before '*').
//
// S3 -> drive, every 100 ms (and at once when en changes):
//     SP,<seq>,<sp>,<en>*HH          e.g.  SP,17,100,1*29
//   seq 1..65535 (+1 per frame), sp = Top Hat stamina 0..100,
//   en  = 1 wheels may move, 0 they must not.
//   THE DRIVE MUST put the motors at 0 when en != 1 OR no valid SP for 300 ms,
//   and must NOT restart by itself when en comes back (new command / new patrol start needed).
//
// drive -> S3, every 100 ms (sent by update()):
//     PK,<ack>,<total>,<state>*HH    e.g.  PK,17,1234,2*07
//   ack   = seq of the last valid SP received (0 = none yet)
//   total = WiFi packets received SINCE BOOT (never reset). The S3 reports the increase to the Top Hat.
//   state = 0 stopped, 1 manual, 2 patrol, 3 locked by the S3, 4 fault
//
// ===================== USE =====================
//   setup():   S3Link::begin();
//   loop():    S3Link::update(packetTotal, stateCode);     // never blocks
//   motors:    if (!S3Link::motionAllowed()) -> stop and cancel the current command
//              (safe to call from any task / core)
//   S3LINK_ENFORCE 0 (define it BEFORE the #include) = bench mode: frames still flow and are printed,
//   but motionAllowed() is always true. Must be 1 for the checkoff / game.
#pragma once
#include <Arduino.h>
#include "linkframe.h"
#include "weblink.h"     // [S3WEB] '@' lines = S3 web pages carried over this link
#include "cube_remote.h"   // [CUBE] teammate's vision cube approach (AR/AX/AC/AK frames)

#define S3LINK_RX_PIN        16
#define S3LINK_TX_PIN        17
#define S3LINK_BAUD          115200
#define S3LINK_PK_PERIOD_MS  100
#define S3LINK_SP_TIMEOUT_MS 300
#ifndef S3LINK_ENFORCE
#define S3LINK_ENFORCE       1
#endif
#ifndef S3LINK_PRINT_MS
#define S3LINK_PRINT_MS      2000   // link summary on Serial; 0 = only print changes
#endif

namespace S3Link {

enum StateCode : uint8_t { STOPPED = 0, MANUAL = 1, PATROL = 2, LOCKED = 3, FAULT = 4 };

struct Status {
  bool     alive = false;      // valid SP within 300 ms
  bool     allowed = false;    // what motionAllowed() returns now
  uint8_t  sp = 0;             // last stamina from the S3
  bool     en = false;         // last en from the S3
  uint16_t seq = 0;            // last seq received (= ack we send)
  uint32_t ageMs = 0;          // time since the last valid SP
  uint32_t rxGood = 0, rxBad = 0, rxLost = 0, txFrames = 0;
};

static portMUX_TYPE          mux_ = portMUX_INITIALIZER_UNLOCKED;
static WebLink::LineReader reader_;          // [S3WEB] bigger lines for '@' web frames
static void (*webLineHook)(const char *line, size_t len) = nullptr;   // [S3WEB] set by S3Web::begin()
static bool (*patrolHook)(bool start) = nullptr;   // [HPATROL 12-08] WP,1 / WP,0 from the S3 (set in setup())
static uint32_t lastSpMs_ = 0;
static bool     haveSp_ = false;
static uint8_t  sp_ = 0;
static bool     en_ = false;
static uint16_t seq_ = 0;
static uint32_t rxGood_ = 0, rxBad_ = 0, rxLost_ = 0, txFrames_ = 0;

inline void begin() {
  Serial2.setRxBufferSize(4096);   // [S3WEB] room for S3 web replies while loop() is busy
  Serial2.begin(S3LINK_BAUD, SERIAL_8N1, S3LINK_RX_PIN, S3LINK_TX_PIN);
}

inline Status status() {
  Status s;
  portENTER_CRITICAL(&mux_);
  const uint32_t now = millis();
  s.alive = haveSp_ && (now - lastSpMs_) < S3LINK_SP_TIMEOUT_MS;
  s.sp = sp_;
  s.en = en_;
  s.seq = seq_;
  s.ageMs = haveSp_ ? now - lastSpMs_ : 0;
  s.rxGood = rxGood_; s.rxBad = rxBad_; s.rxLost = rxLost_; s.txFrames = txFrames_;
  portEXIT_CRITICAL(&mux_);
  s.allowed = S3LINK_ENFORCE ? (s.alive && s.en) : true;
  return s;
}

// true = the wheels may move. Any task / core.
inline bool motionAllowed() {
#if S3LINK_ENFORCE
  portENTER_CRITICAL(&mux_);
  const bool ok = haveSp_ && en_ && (millis() - lastSpMs_) < S3LINK_SP_TIMEOUT_MS;
  portEXIT_CRITICAL(&mux_);
  return ok;
#else
  return true;
#endif
}

// [VIVELINK] last VV frame from the S3: raw readings of the left / right Vive sensors.
struct ViveRaw {
  uint16_t lx = 0, ly = 0, rx = 0, ry = 0;
  bool lok = false, rok = false;
  uint32_t at = 0;            // millis() when it arrived
  bool valid = false;         // at least one VV frame since boot
  uint32_t frames = 0;
};
static ViveRaw vive_;

inline ViveRaw vive() {
  portENTER_CRITICAL(&mux_);
  const ViveRaw r = vive_;
  portEXIT_CRITICAL(&mux_);
  return r;
}

inline bool handleLine_(const char *line, size_t len) {
  if (remoteHandleLine(line, len)) return true;   // [CUBE] AR / AX / AC frames (SP also updates its lease)
  char tag[3];
  uint32_t v[LINK_MAX_FIELDS];
  const int n = LinkFrame::parse(line, len, tag, v, LINK_MAX_FIELDS);
  if (n == 5 && strcmp(tag, "VV") == 0) {          // [VIVELINK] VV,lx,ly,rx,ry,flags
    if (v[0] > 65535 || v[1] > 65535 || v[2] > 65535 || v[3] > 65535 || v[4] > 3) return false;
    portENTER_CRITICAL(&mux_);
    vive_.lx = (uint16_t)v[0]; vive_.ly = (uint16_t)v[1]; vive_.rx = (uint16_t)v[2]; vive_.ry = (uint16_t)v[3];
    vive_.lok = (v[4] & 1) && v[0] && v[1];
    vive_.rok = (v[4] & 2) && v[2] && v[3];
    vive_.at = millis(); vive_.valid = true; vive_.frames++;
    portEXIT_CRITICAL(&mux_);
    return true;                                     // VV frames never count as SP (no motion permission)
  }
  if (n == 1 && strcmp(tag, "WP") == 0) {          // [HPATROL 12-08] WP,1 start / WP,0 stop the wall patrol
    if (v[0] > 1) return false;
    if (patrolHook) patrolHook(v[0] == 1);
    return true;
  }
  if (n != 3 || strcmp(tag, "SP") != 0 || v[0] < 1 || v[0] > 65535 || v[1] > 255 || v[2] > 1) return false;
  portENTER_CRITICAL(&mux_);
  if (haveSp_ && v[0] != LinkFrame::nextSeq(seq_) && v[0] != seq_) {
    const uint32_t gap = (v[0] + 65535u - LinkFrame::nextSeq(seq_)) % 65535u;   // frames skipped
    rxLost_ += gap < 1000 ? gap : 0;      // a huge jump = the S3 rebooted, not a loss
  }
  seq_ = (uint16_t)v[0];
  sp_ = (uint8_t)v[1];
  en_ = v[2] == 1;
  lastSpMs_ = millis();
  haveSp_ = true;
  portEXIT_CRITICAL(&mux_);
  return true;
}

// Call every loop(). packetTotal = WiFi packets received since boot; state = StateCode.
inline void update(uint32_t packetTotal, uint8_t state) {
  // ---- receive SP frames ----
  while (Serial2.available()) {
    const int r = reader_.feed((char)Serial2.read());
    if (r == 1) {
      if (reader_.buf[0] == '@') { if (webLineHook) webLineHook(reader_.buf, reader_.len); continue; }   // [S3WEB]
      if (handleLine_(reader_.buf, reader_.len)) { portENTER_CRITICAL(&mux_); rxGood_++; portEXIT_CRITICAL(&mux_); }
      else { portENTER_CRITICAL(&mux_); rxBad_++; portEXIT_CRITICAL(&mux_); Serial.printf("[S3] dropped frame: %s\n", reader_.buf); }
    } else if (r < 0) {
      portENTER_CRITICAL(&mux_); rxBad_++; portEXIT_CRITICAL(&mux_);
    }
  }

  // ---- send PK frames ----
  static uint32_t lastSendMs = 0;
  const Status s = status();
  if (millis() - lastSendMs >= S3LINK_PK_PERIOD_MS) {
    lastSendMs = millis();
    const uint32_t v[3] = {s.seq, packetTotal, state};
    char out[LINK_MAX_LINE + 2];
    const size_t n = LinkFrame::build(out, sizeof(out), "PK", v, 3);
    if (n && Serial2.availableForWrite() >= (int)n) {     // never block loop()
      Serial2.write((const uint8_t *)out, n);
      portENTER_CRITICAL(&mux_); txFrames_++; portEXIT_CRITICAL(&mux_);
    }
  }

  // ---- report changes ----
  static bool wasAlive = false, wasAllowed = false;
  if (s.alive != wasAlive) {
    Serial.println(s.alive ? ">>> S3 link UP (SP frames arriving)"
                           : ">>> S3 link LOST: no SP for 300 ms -> motors locked");
    wasAlive = s.alive;
  }
  if (s.allowed != wasAllowed) {
    Serial.println(s.allowed ? ">>> S3 allows motion (send a new command to move)"
                             : ">>> S3 says STOP (en=0 / SP=0 / link lost)");
    wasAllowed = s.allowed;
  }
#if S3LINK_PRINT_MS > 0
  static uint32_t lastPrintMs = 0;
  if (millis() - lastPrintMs >= S3LINK_PRINT_MS) {
    lastPrintMs = millis();
    Serial.printf("[S3] SP %s (age %lu ms) seq %u sp %u en %d -> motion %s | rx ok %lu bad %lu lost %lu | tx %lu | "
                  "we report %lu pkts, state %u%s\n",
                  s.alive ? "ok" : "NONE", (unsigned long)s.ageMs, s.seq, s.sp, s.en ? 1 : 0,
                  s.allowed ? "ALLOWED" : "LOCKED", (unsigned long)s.rxGood, (unsigned long)s.rxBad,
                  (unsigned long)s.rxLost, (unsigned long)s.txFrames, (unsigned long)packetTotal, state,
                  S3LINK_ENFORCE ? "" : "  [S3LINK_ENFORCE 0: bench mode, not enforced]");
  }
#endif
}

}  // namespace S3Link
