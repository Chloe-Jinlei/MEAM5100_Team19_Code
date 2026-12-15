// gripper_pca_s3.h — MG995 Jaw + Lift Gripper via PCA9685 on shared Wire1 (ESP32-S3)
//
// Combines:
//   - PCA9685 I2C driver, clock measurement (ch15 -> GPIO15), and I2C diagnostics
//     from gripper_pca_cal / gripper_pca_test_s3
//   - Latest calibration defaults (JAW 1950/1300, LIFT_DOWN 1800, LIFT_UP TBD),
//     ld/lu/jo/jc shortcuts, variable delta steps (j+50 / l-50), and WIDE mode
//     (300..2800 us) from gripper_direct_cal (2026-12-06)
//   - Mutex-protected Wire1 sharing with Grove Vision AI V2 camera (i2c1_bus.h)
//   - Top Hat R4 / R33 freeze support when motionAllowed() is false
//
// Wiring:
//   PCA9685 6-pin header:
//     VCC -> S3 3V3 (NEVER 5V)       GND -> S3 GND
//     SDA -> S3 GPIO17 (Wire1, shared with camera 0x62)
//     SCL -> S3 GPIO18 (Wire1, shared with camera 0x62)
//     OE  -> not connected           V+  -> not connected
//   PCA9685 green terminal:
//     V+  -> servo battery + (4 x AA)   GND -> servo battery - (common GND with S3)
//   Servos (brown on GND row, red middle, orange on PWM row):
//     Jaw  MG995 -> channel 0
//     Lift MG995 -> channel 1
//   Optional clock check:
//     PCA channel 15 PWM pin -> S3 GPIO15 (type 'm' or auto-check at boot)
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "i2c1_bus.h"

#define GRIPPER_PCA_ADDR   0x40
#define GRIPPER_JAW_CH     0
#define GRIPPER_LIFT_CH    1
#define GRIPPER_MEAS_CH    15
#define GRIPPER_MEAS_PIN   15      // optional jumper from PCA ch15 PWM -> GPIO15
#define GRIPPER_CAL_NS     "grippca2"

// Calibrated defaults (us) measured on S3 + PCA9685 (2026-12-06).
// Smaller lift pulse width = LIFT UP. Saved flash values override these at boot.
static constexpr int GRIP_DEF_JAW_OPEN  = 2300;  // jaw open
static constexpr int GRIP_DEF_JAW_CLOSE = 1400;  // jaw closed on cube
static constexpr int GRIP_DEF_LIFT_DOWN = 1900;  // lowest / home / grab height
static constexpr int GRIP_DEF_LIFT_UP   = 950;   // highest / lifted height

enum GripperState {
  GRIP_READY,
  GRIP_PREP_LOWER,
  GRIP_CLOSING,
  GRIP_LIFTING,
  GRIP_CARRYING,
  GRIP_LOWERING,
  GRIP_OPENING,
  GRIP_MANUAL,
  GRIP_STOPPED,
  GRIP_GRIPPED
};

static const char *GRIP_STATE_NAME[] = {
  "READY", "PREP_LOWER", "CLOSING", "LIFTING", "CARRYING", "LOWERING", "OPENING", "MANUAL", "STOPPED", "GRIPPED"
};

struct GripperStatus {
  bool pcaOK;
  bool fastMode;
  bool wideMode;
  float clockScale;
  const char *state;
  bool jawOn;
  int jawNow, jawTarget;
  bool liftOn;
  int liftNow, liftTarget;
  int jawOpenUs, jawCloseUs, liftDownUs, liftUpUs;
  char note[96];
};

extern volatile bool serialQuietLogs;
// Defined by cube_auto.h in this sketch; keep a single owner of Serial input.
static bool cubeAutoSerial(const String &s, bool allowed);

namespace GripperImpl {

// Pulse limits & motion parameters
static constexpr int SAFE_MIN = 500, SAFE_MAX = 2500;
static constexpr int WIDE_MIN = 300, WIDE_MAX = 2800;
static constexpr int STEP_US = 20;
static constexpr int WIDE_STEP_US = 10;
static constexpr int JAW_US_PER_TICK  = 20;   // every 20 ms -> 1000 us/s (~0.9 s full stroke)
static constexpr int LIFT_US_PER_TICK = 12;   // every 20 ms -> 600 us/s  (~1.6 s full lift)
static constexpr unsigned long GRIP_SETTLE_MS = 250;
static constexpr unsigned long OPEN_SETTLE_MS = 180;

// PCA9685 timing
static constexpr float   PCA_OSC_HZ   = 25000000.0f;
static constexpr uint8_t PCA_PRESCALE = 121;  // 25 MHz / (4096 * 122) = 50.03 Hz
static constexpr float   TICK_US      = (PCA_PRESCALE + 1) * 1e6f / PCA_OSC_HZ;

struct GripServo {
  const char *name;
  uint8_t ch;
  int usPerTick;
  bool on;
  int now, target;
};

static Preferences prefs;
static int jawOpenUs  = GRIP_DEF_JAW_OPEN;
static int jawCloseUs = GRIP_DEF_JAW_CLOSE;
static int liftDownUs = GRIP_DEF_LIFT_DOWN;
static int liftUpUs   = GRIP_DEF_LIFT_UP;

static float clockScale = 1.0f;
static bool  pcaOK      = false;
static bool  fastMode   = false;
static bool  wideMode   = false;

static GripServo jaw  = {"jaw",  GRIPPER_JAW_CH,  JAW_US_PER_TICK,  false, 0, 0};
static GripServo lift = {"lift", GRIPPER_LIFT_CH, LIFT_US_PER_TICK, false, 0, 0};

static GripperState state = GRIP_STOPPED;
static unsigned long settleStart = 0;
static bool settling = false;
static bool liftAfterClose = true;
static unsigned long lastTickMs = 0;
static char lastNote[96] = "Boot: servos limp";

static inline int usMin() { return wideMode ? WIDE_MIN : SAFE_MIN; }
static inline int usMax() { return wideMode ? WIDE_MAX : SAFE_MAX; }
static inline int usToCount(int us) { return (int)(us / (TICK_US * clockScale) + 0.5f); }
static inline int countToUs(int c)  { return (int)(c * TICK_US * clockScale + 0.5f); }

static void setNote(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(lastNote, sizeof(lastNote), fmt, ap);
  va_end(ap);
}

static void loadCal() {
  prefs.begin(GRIPPER_CAL_NS, true);
  jawOpenUs  = prefs.getInt("jo", GRIP_DEF_JAW_OPEN);
  jawCloseUs = prefs.getInt("jc", GRIP_DEF_JAW_CLOSE);
  liftDownUs = prefs.getInt("ld", GRIP_DEF_LIFT_DOWN);
  liftUpUs   = prefs.getInt("lu", GRIP_DEF_LIFT_UP);
  prefs.end();
}

static String calStr(int v) { return v < 0 ? String("--") : String(v); }

static void printCal() {
  Serial.printf("[Gripper] cal: JAW_OPEN=%s  JAW_CLOSE=%s  LIFT_DOWN=%s  LIFT_UP=%s\n",
                calStr(jawOpenUs).c_str(), calStr(jawCloseUs).c_str(),
                calStr(liftDownUs).c_str(), calStr(liftUpUs).c_str());
}

static void saveCal(const char *key, int &var, int us) {
  var = us;
  prefs.begin(GRIPPER_CAL_NS, false);
  prefs.putInt(key, us);
  prefs.end();
  Serial.printf("[Gripper] saved %s = %d. ", key, us);
  printCal();
  setNote("Saved %s = %d us", key, us);
}

static bool needCal(bool jo, bool jc, bool ld, bool lu) {
  String miss;
  if (jo && jawOpenUs  < 0) miss += " jaw OPEN (so)";
  if (jc && jawCloseUs < 0) miss += " jaw CLOSE (sc)";
  if (ld && liftDownUs < 0) miss += " lift DOWN (sd)";
  if (lu && liftUpUs   < 0) miss += " lift UP (su)";
  if (miss.length()) {
    Serial.printf("[Gripper] not calibrated yet:%s\n", miss.c_str());
    setNote("Need cal:%s", miss.c_str());
    return false;
  }
  return true;
}

// ---------- Low-level PCA9685 I2C helpers (mutex-protected) ----------
static bool pcaWriteLocked(uint8_t reg, const uint8_t *data, uint8_t n) {
  Wire1.beginTransmission(GRIPPER_PCA_ADDR);
  Wire1.write(reg);
  Wire1.write(data, n);
  return Wire1.endTransmission() == 0;
}

static bool pcaWrite8Locked(uint8_t reg, uint8_t v) {
  return pcaWriteLocked(reg, &v, 1);
}

static bool pcaReadLocked(uint8_t reg, uint8_t *out, uint8_t n) {
  Wire1.beginTransmission(GRIPPER_PCA_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)GRIPPER_PCA_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) out[i] = Wire1.read();
  return true;
}

// count: 0..4095, or -1 = full off (servo limp).
// Returns true if written, false if lock busy or I2C NACK.
static bool pcaSetCount(uint8_t ch, int count, uint32_t lockTimeoutMs = 15) {
  if (!i2c1Lock(lockTimeoutMs)) return false;
  uint8_t d[4] = {0, 0, 0, 0};
  if (count < 0) d[3] = 0x10;                 // LEDn_OFF_H bit 4 = full off
  else {
    int c = constrain(count, 0, 4095);
    d[2] = c & 0xFF;
    d[3] = (c >> 8) & 0x0F;
  }
  bool ok = pcaWriteLocked(0x06 + 4 * ch, d, 4);
  i2c1Unlock();
  if (!ok) Serial.printf("[PCA] write ch%d failed\n", ch);
  return ok;
}

// Returns: 1 = PCA already running, 0 = fresh start, -1 = not found
static int pcaBegin() {
  if (!i2c1Begin()) return -1;
  if (!i2c1Lock(500)) return -1;
  uint8_t mode1 = 0;
  if (!pcaReadLocked(0x00, &mode1, 1)) {
    i2c1Unlock();
    return -1;
  }
  uint8_t pre = 0;
  pcaReadLocked(0xFE, &pre, 1);
  bool running = !(mode1 & 0x10) && pre == PCA_PRESCALE;
  if (!running) {
    pcaWrite8Locked(0x00, 0x10);              // sleep to set prescale
    pcaWrite8Locked(0xFE, PCA_PRESCALE);
    pcaWrite8Locked(0xFD, 0x10);              // ALL_LED_OFF_H: all channels limp
    pcaWrite8Locked(0x01, 0x04);              // MODE2: totem-pole outputs
  }
  pcaWrite8Locked(0x00, 0x20);                // awake, auto-increment, no all-call
  delay(2);                                   // oscillator startup (500 us)
  i2c1Unlock();
  return running ? 1 : 0;
}

static int pcaReadUs(uint8_t ch) {
  if (!i2c1Lock(100)) return -1;
  uint8_t d[4];
  bool ok = pcaReadLocked(0x06 + 4 * ch, d, 4);
  i2c1Unlock();
  if (!ok || (d[3] & 0x10)) return -1;
  int count = d[2] | ((d[3] & 0x0F) << 8);
  return count ? countToUs(count) : -1;
}

static bool writeUs(GripServo &s, int us, uint32_t lockTimeoutMs = 15) {
  return pcaSetCount(s.ch, usToCount(us), lockTimeoutMs);
}

static void servoStop(GripServo &s) {
  pcaSetCount(s.ch, -1, 500);
  s.on = false;
}

static bool goTo(GripServo &s, int us) {
  us = constrain(us, WIDE_MIN, WIDE_MAX);
  if (!s.on) {                                // limp -> jump straight to target
    if (!writeUs(s, us, 200)) return false;
    s.now = us;
    s.on = true;
  }
  s.target = us;
  if (fastMode && s.now != us) {
    if (writeUs(s, us, 200)) s.now = us;
  }
  return true;
}

static void tickServo(GripServo &s) {
  if (!s.on || s.now == s.target) return;
  int d = s.target - s.now;
  int step = fastMode ? abs(d) : min(abs(d), s.usPerTick);
  int nextUs = s.now + (d > 0 ? step : -step);
  // Short lock timeout so loop() never stalls if cameraTask is mid-invoke;
  // only advance s.now when the I2C write actually goes out.
  if (writeUs(s, nextUs, 5)) {
    s.now = nextUs;
  }
}

static bool arrived(const GripServo &s) { return s.on && s.now == s.target; }

static void setState(GripperState st) {
  state = st;
  settling = false;
  Serial.printf("[Gripper:%s] jaw %s %d->%d  lift %s %d->%d\n",
                GRIP_STATE_NAME[st],
                jaw.on ? "ON" : "OFF", jaw.now, jaw.target,
                lift.on ? "ON" : "OFF", lift.now, lift.target);
}

static bool settled(unsigned long ms) {
  if (!settling) { settling = true; settleStart = millis(); }
  return millis() - settleStart >= ms;
}

static void startHome() {                     // lower to LIFT_DOWN first, then open to JAW_OPEN
  if (!goTo(lift, liftDownUs)) { setNote("PCA write failed"); return; }
  if (!jaw.on) goTo(jaw, jawOpenUs);          // jaw limp: lift going down, safe to open
  setState(GRIP_LOWERING);
  setNote("Resetting: lower 1900 -> open 2300");
}

static void startGrabSequence(bool withLift) {
  liftAfterClose = withLift;
  // Already gripped at bottom: if grab+lift requested, lift straight up
  if (withLift && state == GRIP_GRIPPED && arrived(lift) && lift.now == liftDownUs) {
    if (!goTo(lift, liftUpUs)) { setNote("PCA write failed"); return; }
    setState(GRIP_LIFTING);
    setNote("Lifting to %d us", liftUpUs);
    return;
  }
  // Ensure lift is at lowest/grab position first before closing jaw
  if (!goTo(lift, liftDownUs)) { setNote("PCA write failed"); return; }
  // If jaw was limp, energize it at open first so it ramps smoothly instead of snapping
  if (!jaw.on) {
    if (!goTo(jaw, jawOpenUs)) { setNote("PCA write failed"); return; }
  }
  if (arrived(lift)) {
    if (!goTo(jaw, jawCloseUs)) { setNote("PCA write failed"); return; }
    setState(GRIP_CLOSING);
  } else {
    setState(GRIP_PREP_LOWER);
  }
  setNote(withLift ? "Grab + Lift started" : "Grab Only started");
}

// ---------- Diagnostics ----------
static void i2c1Scan() {
  if (!i2c1Lock(500)) { Serial.println("[I2C1] busy"); return; }
  Serial.printf("[I2C1] scan GPIO%d/%d:", I2C1_SDA, I2C1_SCL);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire1.beginTransmission(a);
    if (Wire1.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      found++;
    }
  }
  i2c1Unlock();
  Serial.println(found ? "  (PCA=0x40, camera=0x62, all-call=0x70)"
                       : " nothing! Check VCC->3V3, GND, SDA/SCL");
}

static const char *pinLevel(int pin) {
  pinMode(pin, INPUT_PULLDOWN); delay(5);
  int dn = digitalRead(pin);
  pinMode(pin, INPUT_PULLUP);   delay(5);
  int up = digitalRead(pin);
  if (dn && up)   return "HIGH ok (pull-up seen)";
  if (!dn && up)  return "FLOATING (wire open or VCC unpowered)";
  if (!dn && !up) return "LOW (shorted to GND or unpowered board)";
  return "odd";
}

static void lineCheck() {
  if (!i2c1Lock(1000)) { Serial.println("[I2C1] busy"); return; }
  Wire1.end();
  Serial.printf("[I2C1] line check: GPIO%d (SDA) = %s\n", I2C1_SDA, pinLevel(I2C1_SDA));
  Serial.printf("                   GPIO%d (SCL) = %s\n", I2C1_SCL, pinLevel(I2C1_SCL));
  Wire1.begin(I2C1_SCL, I2C1_SDA, I2C1_HZ);   // intentionally swapped
  Wire1.setTimeOut(20);
  Wire1.beginTransmission(GRIPPER_PCA_ADDR);
  bool swapped = (Wire1.endTransmission() == 0);
  i2c1ReinitLocked();                         // restore normal pins + 512B buffer for camera
  Wire1.beginTransmission(GRIPPER_PCA_ADDR);
  bool normal = (Wire1.endTransmission() == 0);
  i2c1Unlock();

  if (normal)       Serial.println("[I2C1] PCA9685 answers at 0x40 on normal pins: wiring OK");
  else if (swapped) Serial.printf("[I2C1] PCA9685 answers ONLY with SDA/SCL swapped! Move SDA->GPIO%d, SCL->GPIO%d\n", I2C1_SDA, I2C1_SCL);
  else              Serial.println("[I2C1] PCA9685 does not answer either way");
}

static void scanBus0() {
  Serial.print("[I2C0] scan GPIO6/7 (Top Hat bus):");
  int found = 0;
  bool pca = false;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      found++;
      if (a == GRIPPER_PCA_ADDR || a == 0x70) pca = true;
    }
    delay(1);
  }
  Serial.println(found ? "" : " nothing");
  if (pca) Serial.printf("[I2C0] PCA9685 is on GPIO6/7 -> move SDA to GPIO%d, SCL to GPIO%d\n", I2C1_SDA, I2C1_SCL);
}

static bool measureClock() {
  const int askUs = 1500;
  float oldScale = clockScale;
  clockScale = 1.0f;
  int count = usToCount(askUs);
  if (!pcaSetCount(GRIPPER_MEAS_CH, count, 200)) {
    clockScale = oldScale;
    return false;
  }
  delay(60);
  pinMode(GRIPPER_MEAS_PIN, INPUT_PULLDOWN);
  unsigned long sum = 0;
  int n = 0;
  for (int i = 0; i < 8; i++) {
    unsigned long p = pulseIn(GRIPPER_MEAS_PIN, HIGH, 60000);
    if (p > 1000 && p < 2000) { sum += p; n++; }
  }
  pcaSetCount(GRIPPER_MEAS_CH, -1, 200);
  if (n < 4) {
    clockScale = oldScale;
    Serial.printf("[PCA clock] no pulse on GPIO%d (ch15 jumper not fitted). scale=%.4f\n",
                  GRIPPER_MEAS_PIN, clockScale);
    return false;
  }
  float real = (float)sum / n;
  clockScale = real / (count * TICK_US);
  Serial.printf("[PCA clock] nominal %.0f us, measured %.1f us -> scale %.4f (%+.1f%%)\n",
                count * TICK_US, real, clockScale, (clockScale - 1.0f) * 100.0f);
  setNote("Clock scale %.4f", clockScale);
  return true;
}

static bool ensurePcaReady() {
  if (pcaOK) return true;
  int r = pcaBegin();
  if (r < 0) {
    Serial.println("[Gripper] PCA9685 not found at 0x40 on Wire1 (GPIO17/18). Type 's' or 'p'.");
    setNote("PCA9685 not found at 0x40");
    return false;
  }
  pcaOK = true;
  Serial.println("[Gripper] PCA9685 found");
  return true;
}

static void printStatus() {
  Serial.printf("[Gripper] state=%s | jaw %s %d->%d | lift %s %d->%d | %s | range %d..%d%s | PCA %s (scale %.4f)\n",
                GRIP_STATE_NAME[state],
                jaw.on ? "ON" : "OFF", jaw.now, jaw.target,
                lift.on ? "ON" : "OFF", lift.now, lift.target,
                fastMode ? "fast" : "slow", usMin(), usMax(), wideMode ? " WIDE" : "",
                pcaOK ? "ok" : "NOT FOUND", clockScale);
  printCal();
}

static void runFlow() {
  switch (state) {
    case GRIP_PREP_LOWER:
      if (arrived(lift)) {
        if (goTo(jaw, jawCloseUs)) setState(GRIP_CLOSING);
      }
      break;
    case GRIP_CLOSING:
      if (arrived(jaw) && settled(GRIP_SETTLE_MS)) {
        if (liftAfterClose) {
          if (goTo(lift, liftUpUs)) setState(GRIP_LIFTING);
        } else {
          setState(GRIP_GRIPPED);
          setNote("Gripped (grab only)");
        }
      }
      break;
    case GRIP_LIFTING:
      if (arrived(lift)) { setState(GRIP_CARRYING); setNote("Carrying (grab + lift)"); }
      break;
    case GRIP_LOWERING:
      if (arrived(lift)) {
        if (goTo(jaw, jawOpenUs)) setState(GRIP_OPENING);
      }
      break;
    case GRIP_OPENING:
      if (arrived(jaw) && settled(OPEN_SETTLE_MS)) { setState(GRIP_READY); setNote("Ready (home)"); }
      break;
    default:
      break;
  }
}

static void cmdManualJog(GripServo &sv, int delta) {
  if (!sv.on) {
    int def = (&sv == &jaw) ? jawOpenUs : liftDownUs;
    if (def < 0) {
      Serial.printf("[Gripper] %s is limp: send %c<us> first\n", sv.name, sv.name[0]);
      setNote("%s limp: use %c<us>", sv.name, sv.name[0]);
      return;
    }
    goTo(sv, def);
    setState(GRIP_MANUAL);
    setNote("%s -> %d us", sv.name, sv.target);
    return;
  }
  int us = constrain(sv.target + delta, usMin(), usMax());
  goTo(sv, us);
  if (state != GRIP_MANUAL) setState(GRIP_MANUAL);
  Serial.printf("[Gripper] %s -> %d us\n", sv.name, sv.target);
  setNote("%s -> %d us", sv.name, sv.target);
}

static void handleCommandLine(String s, bool allowed) {
  s.trim();
  if (s.length() == 0) return;

  // Always-allowed emergency stop & diagnostics (even if benched)
  if (s == "x") {
    servoStop(jaw);
    servoStop(lift);
    setState(GRIP_STOPPED);
    setNote("STOPPED (both limp)");
    Serial.println("[Gripper] both servos limp. h = home");
    return;
  }
  if (s == "?")  { printStatus(); return; }
  if (s == "v")  { vivePrintDiag(); return; }
  if (s == "q")  {
    ::serialQuietLogs = !::serialQuietLogs;
    Serial.printf("[Serial] Other module logs %s (type q to toggle)\n", ::serialQuietLogs ? "MUTED" : "ON");
    return;
  }
  if (s == "k")  { printCal(); return; }
  if (s == "kr") {
    prefs.begin(GRIPPER_CAL_NS, false); prefs.clear(); prefs.end();
    loadCal();
    Serial.print("[Gripper] saved values cleared. "); printCal();
    setNote("Calibration reset to defaults");
    return;
  }
  if (s == "s")  { i2c1Scan(); return; }
  if (s == "s0") { scanBus0(); return; }
  if (s == "p")  { lineCheck(); return; }
  if (s == "f")  { fastMode = !fastMode; printStatus(); setNote(fastMode ? "Fast mode ON" : "Slow mode ON"); return; }
  if (s == "w")  {
    wideMode = !wideMode;
    if (wideMode) {
      Serial.printf("[Gripper] WIDE mode ON: manual range %d..%d us (%d us steps outside %d..%d). Buzzing -> type x NOW!\n",
                    WIDE_MIN, WIDE_MAX, WIDE_STEP_US, SAFE_MIN, SAFE_MAX);
      setNote("WIDE mode ON (%d..%d)", WIDE_MIN, WIDE_MAX);
    } else {
      Serial.printf("[Gripper] WIDE mode OFF: manual range %d..%d us\n", SAFE_MIN, SAFE_MAX);
      setNote("WIDE mode OFF (%d..%d)", SAFE_MIN, SAFE_MAX);
    }
    return;
  }
  if (s == "so" || s == "sc" || s == "sd" || s == "su") {
    GripServo &sv = (s == "so" || s == "sc") ? jaw : lift;
    if (!sv.on) {
      Serial.printf("[Gripper] %s is limp: move it first\n", sv.name);
      setNote("%s limp: move it first", sv.name);
      return;
    }
    if (s == "so") saveCal("jo", jawOpenUs,  sv.target);
    if (s == "sc") saveCal("jc", jawCloseUs, sv.target);
    if (s == "sd") saveCal("ld", liftDownUs, sv.target);
    if (s == "su") {
      if (liftDownUs > 0 && sv.target >= liftDownUs)
        Serial.printf("[Gripper] warning: LIFT_UP (%d) >= LIFT_DOWN (%d); expected smaller us for LIFT UP!\n",
                      sv.target, liftDownUs);
      saveCal("lu", liftUpUs, sv.target);
    }
    return;
  }

  if (!ensurePcaReady()) return;
  if (s == "m") { measureClock(); return; }

  // Motion commands below require Top Hat permission (R4 / R33)
  if (!allowed) {
    Serial.println("[Gripper] BLOCKED: Top Hat benched / not connected (set TEST_WITHOUT_TOPHAT 1 for bench test without Top Hat)");
    setNote("Blocked (benched / no Top Hat)");
    return;
  }

  if (s == "ld") {
    if (!needCal(false, false, true, false)) return;
    goTo(lift, liftDownUs);
    if (state != GRIP_MANUAL) setState(GRIP_MANUAL);
    Serial.printf("[Gripper] lift -> %d us (down)\n", lift.target);
    setNote("lift -> %d us (down)", lift.target);
    return;
  }
  if (s == "lu") {
    if (!needCal(false, false, false, true)) return;
    goTo(lift, liftUpUs);
    if (state != GRIP_MANUAL) setState(GRIP_MANUAL);
    Serial.printf("[Gripper] lift -> %d us (up)\n", lift.target);
    setNote("lift -> %d us (up)", lift.target);
    return;
  }
  if (s == "jo") {
    if (!needCal(true, false, false, false)) return;
    goTo(jaw, jawOpenUs);
    if (state != GRIP_MANUAL) setState(GRIP_MANUAL);
    Serial.printf("[Gripper] jaw -> %d us (open)\n", jaw.target);
    setNote("jaw -> %d us (open)", jaw.target);
    return;
  }
  if (s == "jc") {
    if (!needCal(false, true, false, false)) return;
    goTo(jaw, jawCloseUs);
    if (state != GRIP_MANUAL) setState(GRIP_MANUAL);
    Serial.printf("[Gripper] jaw -> %d us (close)\n", jaw.target);
    setNote("jaw -> %d us (close)", jaw.target);
    return;
  }

  if (s == "h") { if (needCal(true, false, true, false)) startHome(); return; }
  if (s == "g") {
    if (!needCal(true, true, true, true)) return;
    startGrabSequence(true);
    return;
  }
  if (s == "c") {
    if (!needCal(true, true, true, false)) return;
    startGrabSequence(false);
    return;
  }
  if (s == "u") {
    if (!needCal(false, false, false, true)) return;
    if (state != GRIP_GRIPPED) {
      Serial.printf("[Gripper] u only from GRIPPED (now %s)\n", GRIP_STATE_NAME[state]);
      setNote("u needs GRIPPED (now %s)", GRIP_STATE_NAME[state]);
      return;
    }
    goTo(lift, liftUpUs);
    setState(GRIP_LIFTING);
    setNote("Lifting");
    return;
  }
  if (s == "o") {
    if (!needCal(true, false, false, false)) return;
    if (state != GRIP_GRIPPED) {
      Serial.printf("[Gripper] o only from GRIPPED (now %s)\n", GRIP_STATE_NAME[state]);
      setNote("o needs GRIPPED (now %s)", GRIP_STATE_NAME[state]);
      return;
    }
    goTo(jaw, jawOpenUs);
    setState(GRIP_OPENING);
    setNote("Opening jaw");
    return;
  }
  if (s == "r") {
    if (!needCal(true, false, true, false)) return;
    startHome();
    return;
  }

  char c = s.charAt(0);
  if (c == 'j' || c == 'l') {
    GripServo &sv = (c == 'j') ? jaw : lift;
    String rest = s.substring(1);
    int base = sv.target;
    int us = 0;
    int up   = (wideMode && base >= SAFE_MAX) ? WIDE_STEP_US : STEP_US;
    int down = (wideMode && base <= SAFE_MIN) ? WIDE_STEP_US : STEP_US;
    if (rest.length() && isDigit(rest.charAt(0))) {
      us = rest.toInt();
    } else if (rest.startsWith("+")) {
      int delta = rest.length() > 1 ? rest.substring(1).toInt() : up;
      if (delta <= 0) { Serial.println("[Gripper] ?? j<us> j+ j- j+<d> j-<d> / l<us> l+ l- l+<d> l-<d>"); return; }
      us = base + delta;
    } else if (rest.startsWith("-")) {
      int delta = rest.length() > 1 ? rest.substring(1).toInt() : down;
      if (delta <= 0) { Serial.println("[Gripper] ?? j<us> j+ j- j+<d> j-<d> / l<us> l+ l- l+<d> l-<d>"); return; }
      us = base - delta;
    } else {
      Serial.println("[Gripper] ?? j<us> j+ j- j+<d> j-<d> / l<us> l+ l- l+<d> l-<d>");
      return;
    }

    if (!sv.on && !isDigit(rest.charAt(0))) {
      Serial.printf("[Gripper] %s is limp: send %s first\n", sv.name, (c == 'l') ? "ld (1900) or l<us>" : "jo (2300) or j<us>");
      setNote("%s limp: send %c<us> first", sv.name, c);
      return;
    }
    if (!sv.on && (us < usMin() || us > usMax())) {
      Serial.printf("[Gripper] %s: give a pulse %d..%d us\n", sv.name, usMin(), usMax());
      return;
    }
    if (us < usMin() || us > usMax()) {
      Serial.printf("[Gripper] limited to %d..%d us%s\n", usMin(), usMax(), wideMode ? "" : " (w = WIDE 300..2800)");
      us = constrain(us, usMin(), usMax());
    }
    goTo(sv, us);
    if (state != GRIP_MANUAL) setState(GRIP_MANUAL);
    if (sv.target < SAFE_MIN || sv.target > SAFE_MAX)
      Serial.printf("[Gripper] %s -> %d us  OUTSIDE 500..2500: buzzing -> type x NOW\n", sv.name, sv.target);
    else
      Serial.printf("[Gripper] %s -> %d us\n", sv.name, sv.target);
    setNote("%s -> %d us", sv.name, sv.target);
    return;
  }

  Serial.println("[Gripper] cmds: h g r c u o x | ld lu jo jc | j<us> j+ j- j+<d> l<us> l+ l- l-<d> | so sc sd su k kr | w f m p s s0 ?");
}

}  // namespace GripperImpl

// ---------- Public API ----------
static void gripperBegin() {
  using namespace GripperImpl;
  loadCal();
  Serial.printf("[Gripper] PCA9685 on shared Wire1 (SDA=GPIO%d SCL=GPIO%d, addr 0x%02X, jaw=ch%d lift=ch%d, clock=ch%d->GPIO%d)\n",
                I2C1_SDA, I2C1_SCL, GRIPPER_PCA_ADDR, GRIPPER_JAW_CH, GRIPPER_LIFT_CH, GRIPPER_MEAS_CH, GRIPPER_MEAS_PIN);
  printCal();
  i2c1Begin();
  int r = pcaBegin();
  pcaOK = (r >= 0);
  if (!pcaOK) {
    Serial.println("[Gripper] PCA9685 NOT found at 0x40. Type 's' (scan) or 'p' (line check) in Serial Monitor.");
    setNote("PCA9685 NOT found at 0x40");
  } else {
    measureClock();
    if (r == 1) {
      int j = pcaReadUs(GRIPPER_JAW_CH);
      int l = pcaReadUs(GRIPPER_LIFT_CH);
      if (j > 0) { jaw.on = true;  jaw.now = jaw.target = j; }
      if (l > 0) { lift.on = true; lift.now = lift.target = l; }
      Serial.println("[Gripper] PCA was running: holding current pulses. Type x=limp, h=home");
      setState((jaw.on || lift.on) ? GRIP_MANUAL : GRIP_STOPPED);
      setNote((jaw.on || lift.on) ? "PCA resumed holding" : "PCA running (limp)");
    } else {
      pcaSetCount(GRIPPER_JAW_CH, -1, 200);
      pcaSetCount(GRIPPER_LIFT_CH, -1, 200);
      Serial.println("[Gripper] PCA fresh start: both servos limp. Type ld / l- / su / h / g / r / ?");
      setState(GRIP_STOPPED);
      setNote("PCA OK (both servos limp)");
    }
  }
}

// Freeze in place when benched (R4 / R33): cancel any sequence and hold current pulse.
static void gripperFreeze() {
  using namespace GripperImpl;
  jaw.target  = jaw.now;
  lift.target = lift.now;
  settling = false;
  if (state == GRIP_PREP_LOWER || state == GRIP_CLOSING || state == GRIP_LIFTING || state == GRIP_LOWERING || state == GRIP_OPENING) {
    setState((jaw.on || lift.on) ? GRIP_MANUAL : GRIP_STOPPED);
    setNote("Frozen (benched)");
  }
}

static void gripperUpdate(bool allowed) {
  using namespace GripperImpl;

  // Non-blocking Serial CLI for calibration & bench testing
  static String line;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      line.trim();
      if (line.length()) {
        if (!cubeAutoSerial(line, allowed)) handleCommandLine(line, allowed);
        line = "";
      }
    } else if (line.length() < 48) {
      line += ch;
    }
  }

  if (!allowed) {
    gripperFreeze();
    return;
  }

  if (pcaOK && millis() - lastTickMs >= 20) {
    lastTickMs = millis();
    tickServo(jaw);
    tickServo(lift);
    runFlow();
  }
}

static void gripperHandleWebCmd(const String &c, bool allowed) {
  using namespace GripperImpl;
  if      (c == "stop")                           handleCommandLine("x", true);
  else if (c == "home" || c == "release")         handleCommandLine("h", allowed);
  else if (c == "grab" || c == "grab_lift")       handleCommandLine("g", allowed);
  else if (c == "close" || c == "grab_only")      handleCommandLine("c", allowed);
  else if (c == "lift")                           handleCommandLine("u", allowed);
  else if (c == "open")                           handleCommandLine("o", allowed);
  else if (c == "ld")      handleCommandLine("ld", allowed);
  else if (c == "lu")      handleCommandLine("lu", allowed);
  else if (c == "jo")      handleCommandLine("jo", allowed);
  else if (c == "jc")      handleCommandLine("jc", allowed);
  else if (c == "jplus")   { if (!allowed) { setNote("Blocked (benched)"); return; } if (ensurePcaReady()) cmdManualJog(jaw,  +STEP_US); }
  else if (c == "jminus")  { if (!allowed) { setNote("Blocked (benched)"); return; } if (ensurePcaReady()) cmdManualJog(jaw,  -STEP_US); }
  else if (c == "lplus")   { if (!allowed) { setNote("Blocked (benched)"); return; } if (ensurePcaReady()) cmdManualJog(lift, +STEP_US); }
  else if (c == "lminus")  { if (!allowed) { setNote("Blocked (benched)"); return; } if (ensurePcaReady()) cmdManualJog(lift, -STEP_US); }
  else if (c == "so")      handleCommandLine("so", true);
  else if (c == "sc")      handleCommandLine("sc", true);
  else if (c == "sd")      handleCommandLine("sd", true);
  else if (c == "su")      handleCommandLine("su", true);
  else if (c == "fast")    handleCommandLine("f", true);
}

// [HDROP 12-08 night] high goal: lower the lift by ~deg toward its DOWN end before the jaw opens (cube fell out
// when the jaw opened fully lifted). Standard 9 g servo: ~11.1 us per degree. Jaw untouched, state -> MANUAL so the
// grip state machine does not lift it back.
static bool gripperLiftLowerDeg(float deg, bool allowed) {
  using namespace GripperImpl;
  if (!allowed || !ensurePcaReady() || !lift.on) return false;
  const int dir = liftDownUs > liftUpUs ? 1 : -1;
  int t = lift.now + dir * (int)lroundf(deg * 11.1f);
  if (dir > 0 ? t > liftDownUs : t < liftDownUs) t = liftDownUs;
  if (!goTo(lift, t)) return false;
  if (state != GRIP_MANUAL) setState(GRIP_MANUAL);
  Serial.printf("[Gripper] lift lowered %.0f deg -> %d us\n", deg, t);
  return true;
}
static bool gripperLiftArrived() { using namespace GripperImpl; return arrived(lift); }

static GripperStatus gripperGetStatus() {
  using namespace GripperImpl;
  GripperStatus s;
  s.pcaOK      = pcaOK;
  s.fastMode   = fastMode;
  s.wideMode   = wideMode;
  s.clockScale = clockScale;
  s.state      = GRIP_STATE_NAME[state];
  s.jawOn      = jaw.on;
  s.jawNow     = jaw.now;
  s.jawTarget  = jaw.target;
  s.liftOn     = lift.on;
  s.liftNow    = lift.now;
  s.liftTarget = lift.target;
  s.jawOpenUs  = jawOpenUs;
  s.jawCloseUs = jawCloseUs;
  s.liftDownUs = liftDownUs;
  s.liftUpUs   = liftUpUs;
  strncpy(s.note, lastNote, sizeof(s.note) - 1);
  s.note[sizeof(s.note) - 1] = '\0';
  return s;
}
