// cube_rec.h — [REC] on-board flight recorder for the cube auto-grab (reliability analysis).
//
// While a cube run is active, every new camera frame adds one row (state, chosen box, best raw box,
// miss counters, wheel commands, drive ACK, gripper state), and every state change adds one event
// (with the note shown on /s3/auto). It runs whether or not USB is plugged in; RAM only (lost on power-off).
//
// Serial commands (115200, Newline), used by tools/rover_rec.py on the Mac:
//   recinfo   one line: uptime, rows, events, overflow, active
//   recsave   stop the cube run if one is active, then dump everything (#REC begin ... #REC end)
//   recclear  forget everything (the Mac script sends it after a dump was saved and checked)
#pragma once
#include <Arduino.h>

#define REC_MAX_ROWS   2500   // ~6 min of active runs at ~7 FPS (~105 kB RAM)
#define REC_MAX_EVENTS 256

struct RecRow {
  uint32_t ms;
  uint32_t seq;
  uint8_t  state;
  uint8_t  count, raw;
  uint8_t  flags;        // bit0 found, 1 nearLast, 2 covered, 3 tracking, 4 allowed, 5 frameFresh, 6 driveStopped
  int16_t  x, y, w, h;   // chosen box (0 if none)
  uint8_t  sc;
  int16_t  bx, by, bw, bh;  // best raw box (any class / score), for "why was it lost"
  uint8_t  bsc, bcls;
  int8_t   miss, pmiss;
  int16_t  L, R;
  uint8_t  ack;
  uint16_t front;
  const char *grip;      // gripper state name (string literal)
};

struct RecEvent {
  uint32_t ms;
  uint8_t  state;
  const char *note;      // string literal (state notes)
};

static RecRow   recRows[REC_MAX_ROWS];
static RecEvent recEvents[REC_MAX_EVENTS];
static uint32_t recRowCount = 0, recEventCount = 0;   // total pushed since the last clear

static inline void recPushRow(const RecRow &r) { recRows[recRowCount % REC_MAX_ROWS] = r; recRowCount++; }

static inline void recEvent(uint8_t state, const char *note) {
  RecEvent &e = recEvents[recEventCount % REC_MAX_EVENTS];
  e.ms = millis(); e.state = state; e.note = note ? note : "";
  recEventCount++;
}

static inline void recClear() { recRowCount = 0; recEventCount = 0; }
static inline bool recOverflow() { return recRowCount > REC_MAX_ROWS || recEventCount > REC_MAX_EVENTS; }
