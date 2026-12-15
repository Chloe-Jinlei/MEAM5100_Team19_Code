// drivelink.h — S3 side of the UART link to the drive board (classic ESP32-WROOM, 30-pin devkit).
// Replaces c3link.h (2026-12-05: the drive board is no longer the C3).
//
// ===================== WIRING (3 wires) =====================
//   S3 GPIO42 (TX)  ->  drive ESP32 GPIO16 (RX2)
//   S3 GPIO39 (RX)  <-  drive ESP32 GPIO17 (TX2)
//   S3 GND          --  drive ESP32 GND            (required)
//   Both boards are 3.3 V: no level shifter. Do NOT join their 5V / 3V3 pins.
//
// ===================== PROTOCOL v2 =====================
// 115200 baud 8N1, one ASCII frame per line, frame format and checksum in linkframe.h.
//
// S3 -> drive, every 100 ms, and at once when en changes:
//     SP,<seq>,<sp>,<en>*HH          e.g.  SP,17,100,1*29
//   seq = 1..65535, +1 every frame (wraps to 1). The drive sends it back as "ack".
//   sp  = stamina read from the Top Hat (0..100)
//   en  = 1: the wheels may move.  0: they must not (SP == 0, Top Hat silent, or no PK from the drive for 1 s).
//   DRIVE MUST: put the motors at 0 when en != 1 OR no valid SP frame for 300 ms, and not restart
//   by itself when en comes back (a new command from the driver / a new patrol start is needed).
//
// drive -> S3, every 100 ms:
//     PK,<ack>,<total>,<state>*HH    e.g.  PK,17,1234,2*07
//   ack   = seq of the last valid SP frame the drive received (0 = none yet)
//   total = WiFi packets the drive has received SINCE ITS BOOT (never reset, never a delta).
//           The S3 adds only the difference to the Top Hat report: a lost frame loses nothing,
//           a repeated frame counts nothing twice, total smaller than before = drive rebooted.
//           The first PK after the S3 boots only sets the baseline.
//   state = 0 stopped, 1 manual driving, 2 wall patrol, 3 locked by the S3 (en=0 / no SP), 4 fault
//   No valid PK for 1 s -> the S3 sends en = 0 (the drive's packets could not be reported, R32).
//
// [VIVELINK] S3 -> drive, every DRIVE_VV_PERIOD_MS (40 ms) while the Vive task runs:
//     VV,<lx>,<ly>,<rx>,<ry>,<flags>*HH     e.g.  VV,4012,3550,4105,3602,3*1C
//   lx ly = left sensor, rx ry = right sensor, raw vive510 units (us from sync flash to sweep, median of 3)
//   flags bit0 = left sensor receiving, bit1 = right sensor receiving
//   Needs LINK_MAX_FIELDS >= 5 in linkframe.h on BOTH boards (this build uses 6).
//
// [AUTOCUBE] S3 <-> drive exclusive auto-pickup session:
//     AR,<token>*HH              request auto session
//     AC,<token>,<seq>,<L>,<R>*HH  wheel velocity targets (offset +1000, counts/s)
//     AX,<token>*HH              cancel auto session
//     AK,<token>,<seq>,<status>,<stopped>*HH  drive acknowledgment
//
// Unknown tags are counted as bad and ignored, so new frame types can be added later.
#pragma once
#include <Arduino.h>
#include "linkframe.h"
#include "weblink.h"     // [S3WEB] '@' lines = web requests from the drive's Wi-Fi
#include "tophat.h"
bool tophatTestLockSp();   // [TEST 12-08] defined in s3_integrated.ino (TEST_LOCK_SP_IN_GOAL)

#define DRIVE_TX_PIN        42   // right header (J3)
#define DRIVE_RX_PIN        39
#define DRIVE_BAUD          115200
#define DRIVE_SP_PERIOD_MS  100
#define DRIVE_PK_TIMEOUT_MS 1000
#define DRIVE_VV_PERIOD_MS  40   // [VIVELINK] Vive frame period
#define DRIVE_PRINT_MS      2000 // link summary on Serial; 0 = only print changes

struct DriveLinkStatus {
  bool     alive = false;        // valid PK within 1 s
  bool     heard = false;        // the drive acked one of our SP frames sent in the last 1 s
  uint32_t total = 0;            // drive's packet total (last PK)
  uint8_t  state = 0;            // drive state code (last PK)
  uint16_t lastAck = 0;
  int32_t  rttMs = -1;           // SP sent -> PK with that ack arrived; -1 = unknown
  uint32_t lastPkAgeMs = 0;
  uint32_t txFrames = 0, rxGood = 0, rxBad = 0;
};

static DriveLinkStatus     dl;
static WebLink::LineReader dlReader;        // [S3WEB] bigger lines for '@' web frames
static void (*driveLinkWebHook)(const char *line, size_t len) = nullptr;   // [S3WEB] set in setup()
static bool          dlHaveTotal = false;
static unsigned long dlLastPkMs  = 0;
static uint16_t      dlSeq       = 0;
static uint16_t      dlSentSeq[16];
static unsigned long dlSentMs[16];
static unsigned long dlLastHeardMs = 0;
static bool          dlHeardOnce = false;
struct CubeDriveAck {
  uint32_t token=0, at=0;
  uint16_t seq=0;
  uint8_t status=0;
  bool stopped=false;
  uint16_t frontMm=0; // 0=unknown/old-fw/invalid, 9999=no-echo(open), 1..2000=front ToF mm
  uint16_t rfMm=0, rmMm=0; // [AVOID 12-08] right-front / right-middle ToF, same coding (0 with an older drive fw)
};
static CubeDriveAck cubeDriveAck;
static uint32_t cubeDriveToken=0, cubeDriveLastSend=0;
static uint16_t cubeDriveSeq=0;
static void cubeDriveSend(const char *tag,const uint32_t *v,int count) {
  char out[LINK_MAX_LINE+2];
  size_t n=LinkFrame::build(out,sizeof(out),tag,v,count);
  if(n) Serial1.write((const uint8_t*)out,n);
}
static void cubeDriveStart(uint32_t token) {
  cubeDriveToken=token;cubeDriveSeq=0;cubeDriveLastSend=0;
  cubeDriveAck=CubeDriveAck{};
  uint32_t v[]={token};cubeDriveSend("AR",v,1);
}
static void cubeDriveCommand(int left,int right,bool force=false) {
  if(!cubeDriveToken || (!force && millis()-cubeDriveLastSend<50)) return;
  cubeDriveLastSend=millis();cubeDriveSeq=LinkFrame::nextSeq(cubeDriveSeq);
  uint32_t v[]={cubeDriveToken,cubeDriveSeq,(uint32_t)(constrain(left,-700,700)+1000),
               (uint32_t)(constrain(right,-700,700)+1000)};
  cubeDriveSend("AC",v,4);
}
static void cubeDriveCancel() {
  if(!cubeDriveToken) return;
  cubeDriveCommand(0,0,true);
  uint32_t v[]={cubeDriveToken};cubeDriveSend("AX",v,1);
  cubeDriveToken=0;
}

const char *driveStateName(uint8_t s) {
  switch (s) {
    case 0: return "stopped";
    case 1: return "manual";
    case 2: return "patrol";
    case 3: return "locked";
    case 4: return "fault";
    case 5: return "cube auto";
    default: return "?";
  }
}

bool driveLinkAlive() { return dlHaveTotal && (millis() - dlLastPkMs) < DRIVE_PK_TIMEOUT_MS; }

DriveLinkStatus driveLinkStatus() {
  DriveLinkStatus s = dl;
  s.alive = driveLinkAlive();
  s.heard = dlHeardOnce && (millis() - dlLastHeardMs) < DRIVE_PK_TIMEOUT_MS;
  s.lastPkAgeMs = dlHaveTotal ? millis() - dlLastPkMs : 0;
  return s;
}

static void dlSendSP(uint8_t sp, int en) {
  dlSeq = LinkFrame::nextSeq(dlSeq);
  dlSentSeq[dlSeq & 15] = dlSeq;
  dlSentMs[dlSeq & 15] = millis();
  uint32_t v[3] = {dlSeq, sp, (uint32_t)(en ? 1 : 0)};
  char out[LINK_MAX_LINE + 2];
  size_t n = LinkFrame::build(out, sizeof(out), "SP", v, 3);
  if (n) { Serial1.write((const uint8_t *)out, n); dl.txFrames++; }
}

static bool dlHandleLine(const char *line, size_t len) {
  char tag[3];
  uint32_t v[LINK_MAX_FIELDS];
  int n = LinkFrame::parse(line, len, tag, v, LINK_MAX_FIELDS);
  if((n>=4 && n<=6) && strcmp(tag,"AK")==0 && v[1]<=65535 && v[2]<=3 && v[3]<=1) {
    // Accepts 4-field AK (legacy Drive fw), 5-field AK (+frontMm) and 6-field AK (+rf*10000+rm, 12-08 PM).
    if(cubeDriveToken && v[0]==cubeDriveToken) {
      uint16_t fmm = (n>=5 && v[4]<=9999) ? (uint16_t)v[4] : cubeDriveAck.frontMm;
      uint16_t rf = 0, rm = 0;
      if(n==6) { const uint32_t a=v[5]/10000UL, b=v[5]%10000UL; if(a<=9999) { rf=(uint16_t)a; rm=(uint16_t)b; } }
      cubeDriveAck={v[0],millis(),(uint16_t)v[1],(uint8_t)v[2],v[3]!=0,fmm,rf,rm};
    }
    return true;
  }
  if (n != 3 || strcmp(tag, "PK") != 0 || v[0] > 65535 || v[2] > 255) return false;

  const uint16_t ack = (uint16_t)v[0];
  const uint32_t total = v[1];
  uint32_t delta;
  if (!dlHaveTotal)          delta = 0;                 // first frame: baseline only
  else if (total >= dl.total) delta = total - dl.total;
  else                        delta = total;            // drive rebooted
  dlHaveTotal = true;
  dl.total = total;
  dl.state = (uint8_t)v[2];
  dlLastPkMs = millis();
  if (delta && !tophatTestLockSp()) tophatCountPackets(delta);   // [TEST 12-08] see TEST_LOCK_SP_IN_GOAL

  if (ack != 0 && ack != dl.lastAck && dlSentSeq[ack & 15] == ack) {
    unsigned long sentAt = dlSentMs[ack & 15];
    if (millis() - sentAt < DRIVE_PK_TIMEOUT_MS) {     // an ack of a recent frame: the drive hears us
      dl.rttMs = (int32_t)(millis() - sentAt);
      dlLastHeardMs = millis();
      dlHeardOnce = true;
    }
  }
  dl.lastAck = ack;
  return true;
}

void driveLinkBegin() {
  Serial1.setRxBufferSize(512);
  Serial1.setTxBufferSize(1024);   // [S3WEB] web replies are streamed through this (see uart_web.h)
  Serial1.begin(DRIVE_BAUD, SERIAL_8N1, DRIVE_RX_PIN, DRIVE_TX_PIN);
  memset(dlSentSeq, 0, sizeof(dlSentSeq));
  dlSendSP(tophatSP(), 0);              // wheels stay still while the rest boots
}

// Call every loop(). motionAllowed = the Top Hat says the robot may move.
void driveLinkUpdate(bool motionAllowed) {
  // ---- receive PK frames ----
  while (Serial1.available()) {
    int r = dlReader.feed((char)Serial1.read());
    if (r == 1) {
      if (dlReader.buf[0] == '@') { if (driveLinkWebHook) driveLinkWebHook(dlReader.buf, dlReader.len); continue; }   // [S3WEB]
      if (dlHandleLine(dlReader.buf, dlReader.len)) dl.rxGood++;
      else { dl.rxBad++; Serial.printf("[Drive] dropped frame: %s\n", dlReader.buf); }
    } else if (r < 0) {
      dl.rxBad++;
    }
  }

  // ---- report changes ----
  static bool wasAlive = false, wasHeard = false;
  DriveLinkStatus s = driveLinkStatus();
  if (s.alive != wasAlive) {
    Serial.println(s.alive ? ">>> Drive link UP (PK frames arriving)"
                           : ">>> Drive link LOST: no PK for 1 s, sending en=0");
    wasAlive = s.alive;
  }
  if (s.heard != wasHeard) {
    Serial.println(s.heard ? ">>> Drive hears the S3 (acks arriving)"
                           : ">>> Drive does NOT ack our SP frames (check S3 GPIO42 -> drive GPIO16)");
    wasHeard = s.heard;
  }

  // ---- send SP frames ----
  static unsigned long lastSendMs = 0;
  static int lastEn = -1;
  int en = (motionAllowed && s.alive) ? 1 : 0;
  if (en != lastEn || millis() - lastSendMs >= DRIVE_SP_PERIOD_MS) {
    lastSendMs = millis();
    lastEn = en;
    dlSendSP(tophatSP(), en);
  }

#if DRIVE_PRINT_MS > 0
  static unsigned long lastPrintMs = 0;
  if (millis() - lastPrintMs >= DRIVE_PRINT_MS) {
    lastPrintMs = millis();
    extern volatile bool serialQuietLogs;
    if (!serialQuietLogs) {
      Serial.printf("[Drive] tx %lu  rx ok %lu bad %lu  | PK %s (age %lu ms) ack %u heard %s rtt %ld ms | "
                    "drive %s, %lu pkts | we send sp %u en %d\n",
                    (unsigned long)s.txFrames, (unsigned long)s.rxGood, (unsigned long)s.rxBad,
                    s.alive ? "ok" : "NONE", (unsigned long)s.lastPkAgeMs, s.lastAck, s.heard ? "yes" : "NO",
                    (long)s.rttMs, driveStateName(s.state), (unsigned long)s.total, tophatSP(), en);
    }
  }
#endif
}

// [VIVELINK] Send the two raw Vive readings to the drive. Call every loop(); sends at most every
// DRIVE_VV_PERIOD_MS and only when the Vive task produced a new reading. Never blocks.
void driveLinkSendVive(uint16_t lx, uint16_t ly, uint16_t rx, uint16_t ry, bool lok, bool rok, uint32_t updatedAt) {
  static unsigned long lastMs = 0;
  static uint32_t lastUpdate = 0;
  if (updatedAt == lastUpdate || millis() - lastMs < DRIVE_VV_PERIOD_MS) return;
  lastUpdate = updatedAt;
  lastMs = millis();
  uint32_t v[5] = {lx, ly, rx, ry, (uint32_t)((lok ? 1 : 0) | (rok ? 2 : 0))};
  char out[LINK_MAX_LINE + 2];
  size_t n = LinkFrame::build(out, sizeof(out), "VV", v, 5);
  if (n && Serial1.availableForWrite() >= (int)n) Serial1.write((const uint8_t *)out, n);
}
