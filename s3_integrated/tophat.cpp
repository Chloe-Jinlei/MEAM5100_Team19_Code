// tophat.cpp — see tophat.h

#include "tophat.h"
#include <Wire.h>

static portMUX_TYPE  pktMux     = portMUX_INITIALIZER_UNLOCKED;
static uint32_t      pktCount   = 0;      // packets since last successful report
static uint8_t       sp         = 100;    // last stamina read from Top Hat
static bool          linkOK     = false;
static unsigned long lastSendMs = 0;
static unsigned long lastOkMs   = 0;
static int           sdaPinUsed = -1;     // kept so the bus can be re-initialised after a failure
static int           sclPinUsed = -1;
static uint32_t      reinitCount = 0;

static void tophatWireStart() {
  Wire.begin(sdaPinUsed, sclPinUsed, TOPHAT_I2C_HZ);
  Wire.setTimeOut(20);                    // ms; don't let a stuck bus hang loop()
}

void tophatBegin(int sdaPin, int sclPin) {
  sdaPinUsed = sdaPin;
  sclPinUsed = sclPin;
  tophatWireStart();
  lastOkMs = millis();                    // give the Top Hat one timeout to boot
}

void tophatCountPacket() {
  portENTER_CRITICAL(&pktMux);
  pktCount++;
  portEXIT_CRITICAL(&pktMux);
}

void tophatCountPackets(uint32_t n) {
  portENTER_CRITICAL(&pktMux);
  pktCount += n;
  portEXIT_CRITICAL(&pktMux);
}

// write the packet count; returns true on ACK
static bool tophatSend(uint8_t n) {
  Wire.beginTransmission(TOPHAT_ADDR);
  Wire.write(n);
  uint8_t err = Wire.endTransmission();   // 0 ok, 2 addr NACK, 3 data NACK, 5 timeout
  if (err != 0) Serial.printf("[TopHat] send error %u\n", err);
  return err == 0;
}

// read 1 byte of SP; returns true on success
static bool tophatReceive(uint8_t &out) {
  uint8_t n = Wire.requestFrom((uint8_t)TOPHAT_ADDR, (uint8_t)1);
  if (n == 1 && Wire.available()) {
    out = Wire.read();
    return true;
  }
  Serial.println("[TopHat] read failed");
  return false;
}

void tophatUpdate() {
  unsigned long now = millis();
  if (now - lastSendMs < TOPHAT_PERIOD_MS) return;
  lastSendMs = now;

  // snapshot the count; only clear it once the Top Hat has ACKed it,
  // so packets are never lost from the report if one write fails
  portENTER_CRITICAL(&pktMux);
  uint32_t n = pktCount;
  portEXIT_CRITICAL(&pktMux);
  uint8_t report = n > 255 ? 255 : (uint8_t)n;

  bool sent = tophatSend(report);
  if (sent) {
    portENTER_CRITICAL(&pktMux);
    pktCount -= report;                   // keep packets that arrived meanwhile
    portEXIT_CRITICAL(&pktMux);
  }

  uint8_t newSP;
  bool got = tophatReceive(newSP);
  if (got) {
    sp = newSP;
    lastOkMs = now;
  }
  linkOK = sent && got;

  // 2026-12-03: after ONE failed exchange the I2C driver kept failing forever (e.g. S3 booted
  // before the Top Hat wires were on). Re-initialise the bus after every failure so the link
  // comes back by itself. While it is down, tophatMotorsAllowed() still locks the robot.
  if (!linkOK) {
    Wire.end();
    tophatWireStart();
    reinitCount++;
    Serial.printf("[TopHat] I2C re-initialised (%lu times)\n", (unsigned long)reinitCount);
  }

  Serial.printf("[TopHat] pkts=%u  SP=%u  link=%s\n", report, sp, linkOK ? "ok" : "FAIL");
}

uint8_t tophatSP()       { return sp; }
bool    tophatLinkOK()   { return linkOK; }

bool tophatMotorsAllowed() {
  bool alive = (millis() - lastOkMs) < TOPHAT_TIMEOUT_MS;
  return alive && sp > 0;
}
