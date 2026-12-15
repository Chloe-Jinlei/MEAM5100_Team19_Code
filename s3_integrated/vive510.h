/*
 * header for MEAM510 hacks for vive interface
 * May 2021
 * Use at your own risk
 *
 * 2026-12-06 fix: ISR-based pulse counting in sync() (immune to FreeRTOS task
 * preemption from Beacon/Camera/WiFi), IRAM_ATTR on ISR helpers, volatile
 * shared fields, and pulse-width counters for live diagnostics ('v' command).
 */

#ifndef VIVE510
#define VIVE510

#include <arduino.h>

// vive status errors
#define VIVE_NO_SIGNAL 0
#define VIVE_SYNC_ONLY 1
#define VIVE_RECEIVING 2

#define KTYPE 2
#define JTYPE 1

struct VivePulseStats {
  uint32_t falls;
  uint32_t syncs;
  uint32_t sweeps;
  uint32_t longs;
  uint32_t lastWidth;
};

class Vive510
{
private:

  volatile uint32_t m_usRising = 0;   // updated by interrupts
  volatile uint32_t m_usFalling = 0;
  volatile uint16_t m_xCoord = 0;
  volatile uint16_t m_yCoord = 0;
  volatile int m_vivestatus = 0;
  int m_pin;                          // signal input pin
  int m_sweepWidth = 50;
  volatile int m_pulseType = 0;       // 1 is J, 2 is K

  volatile uint32_t m_lastFalling = 0;
  volatile int m_spurious = 0;

  // 120 Hz (8333.33 us) phase-locked J/K axis decoder (immune to far-field pulse-width shift & x==y swaps)
  volatile uint32_t m_gridUs = 0;
  volatile uint32_t m_lastSyncRiseUs = 0;
  volatile bool     m_gridValid = false;
  volatile uint8_t  m_slotParity = 0;   // 0: even slot = J (Y), odd = K (X); 1: swapped
  volatile int8_t   m_parityScore = 0;  // hysteresis counter (-6..+6)
  volatile uint8_t  m_gridMiss = 0;
  volatile uint8_t  m_winMin[2] = {255, 255};
  volatile uint8_t  m_winMax[2] = {0, 0};
  volatile uint8_t  m_winCnt[2] = {0, 0};
  volatile uint8_t  m_baseMinW = 70;

  volatile uint32_t m_lastXUs = 0;
  volatile uint32_t m_lastYUs = 0;
  uint32_t m_pollMs = 0;
  uint32_t m_pollFalls = 0;

  // ISR-counted pulse stats (immune to FreeRTOS preemption)
  volatile uint32_t m_fallCount = 0;
  volatile uint32_t m_syncCount = 0;
  volatile uint32_t m_sweepCount = 0;
  volatile uint32_t m_longCount = 0;
  volatile uint32_t m_lastWidth = 0;

  int IRAM_ATTR isJPulse(uint32_t pulsewidth);
  int IRAM_ATTR isKPulse(uint32_t pulsewidth);
  void IRAM_ATTR processPulse();

public:
  Vive510(int pin);
  uint16_t xCoord();
  uint16_t yCoord();
  bool coordsFresh(uint32_t maxAgeUs = 120000U);
  int pollSync(uint32_t nowMs);
  int parityScore() const { return m_parityScore; }
  uint32_t sync(int);
  int status();
  int pin() const { return m_pin; }
  VivePulseStats stats();
  void stop();
  void start();
  void begin();
  void begin(int);

  void IRAM_ATTR pulseISR(uint32_t); // need public for global interrupt Arduino hack
};

#endif
