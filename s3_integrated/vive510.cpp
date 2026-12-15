/*
 * MEAM510 hacks for Vive Interface V2
 * Dec 2021
 * Use at your own risk
 *
 * Mark Yim
 * University of Pennsylvania
 * copyright (c) 2021 All Rights Reserved
 *
 * 2026-12-06 fix:
 *  - Count falling edges directly inside m_pulseISR (m_fallCount) so sync() never
 *    misses pulses when FreeRTOS preempts viveTask for Beacon/Camera/WiFi/loop().
 *  - Sleep with vTaskDelay() in sync() instead of busy-spinning Core 1.
 *  - Mark all ISR-called methods IRAM_ATTR and use fast gpio_get_level().
 */

#include "vive510.h"
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
//#define DEBUG
//#define DEBUG2

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// need global interrupt Arduino attachInterrupt won't take member function as interrupt
// need to pass THIS as arg since all vive object interrupts call same global interrupt
void IRAM_ATTR m_pulseISR(void *v) {
  const uint32_t nowUs = micros();   // capture timestamp BEFORE spinlock so dual sensors don't skew each other
  portENTER_CRITICAL_ISR(&mux);
  static_cast<Vive510 *>(v)->pulseISR(nowUs);
  portEXIT_CRITICAL_ISR(&mux);
}

Vive510::Vive510(int pin) {
  m_pin = pin;
}

void IRAM_ATTR Vive510::pulseISR(uint32_t us) {
  if (gpio_get_level((gpio_num_t)m_pin) == 1) {
    m_usRising = us;
  } else {
    m_usFalling = us;
    m_fallCount++;
    uint32_t w = us - m_usRising;
    m_lastWidth = w;
    if (w <= (uint32_t)m_sweepWidth) m_sweepCount++;
    else if (w <= 145) m_syncCount++;
    else m_longCount++;

    if (m_vivestatus == VIVE_RECEIVING) processPulse();
    else m_lastFalling = m_usFalling;
  }
}

uint16_t Vive510::xCoord() {
  return m_xCoord;
}

uint16_t Vive510::yCoord() {
  return m_yCoord;
}

bool Vive510::coordsFresh(uint32_t maxAgeUs) {
  const uint32_t now = micros();
  portENTER_CRITICAL(&mux);
  const uint32_t lx = m_lastXUs, ly = m_lastYUs, lf = m_usFalling;
  const int8_t pScore = m_parityScore;
  if (lf == 0 || (uint32_t)(now - lf) > 200000U) {
    if (m_vivestatus == VIVE_RECEIVING) m_vivestatus = VIVE_NO_SIGNAL;
    // Keep m_gridValid alive up to 1.5 s (checked in processPulse) so brief shadows keep exact J/K phase!
  }
  portEXIT_CRITICAL(&mux);
  return pScore != 0 && lx != 0 && ly != 0 &&
         (uint32_t)(now - lx) <= maxAgeUs && (uint32_t)(now - ly) <= maxAgeUs;
}

int Vive510::pollSync(uint32_t nowMs) {
  if (m_vivestatus == VIVE_RECEIVING) return m_vivestatus;
  if (m_pollMs == 0) {
    m_pollMs = nowMs ? nowMs : 1;
    m_pollFalls = m_fallCount;
    return m_vivestatus;
  }
  if (nowMs - m_pollMs >= 60) {
    const uint32_t df = m_fallCount - m_pollFalls;
    m_pollMs = nowMs ? nowMs : 1;
    m_pollFalls = m_fallCount;
    if (df == 0) m_vivestatus = VIVE_NO_SIGNAL;
    else if (df < 10) m_vivestatus = VIVE_SYNC_ONLY;
    else { m_spurious = 0; m_vivestatus = VIVE_RECEIVING; }
  }
  return m_vivestatus;
}

VivePulseStats Vive510::stats() {
  VivePulseStats s;
  portENTER_CRITICAL(&mux);
  s.falls = m_fallCount;
  s.syncs = m_syncCount;
  s.sweeps = m_sweepCount;
  s.longs = m_longCount;
  s.lastWidth = m_lastWidth;
  portEXIT_CRITICAL(&mux);
  return s;
}

int IRAM_ATTR Vive510::isKPulse(uint32_t pulsewidth) {
  if (pulsewidth < 75 ||
      (pulsewidth > 85 && pulsewidth < 95) ||
      (pulsewidth > 106 && pulsewidth < 117) ||
      (pulsewidth > 127 && pulsewidth < 137)
  ) return false;
  else return true;
}

int IRAM_ATTR Vive510::isJPulse(uint32_t pulsewidth) {
  if (pulsewidth < 75 ||
      (pulsewidth > 85 && pulsewidth < 95) ||
      (pulsewidth > 106 && pulsewidth < 117) ||
      (pulsewidth > 127 && pulsewidth < 137)
  ) return true;
  else return false;
}

void IRAM_ATTR Vive510::processPulse() {
  if (m_lastFalling != m_usFalling) {
    const int pulsewidth = (int)(m_usFalling - m_usRising);

    if (pulsewidth > m_sweepWidth) {
      if (pulsewidth > 145) { // pulse too long: bad pulse
        m_pulseType = 0;
      } else {
        // Lighthouse 1.0 sync pulses arrive strictly on a 120.000 Hz grid (3 steps = 25000.00 us)
        // and strictly alternate J (Y) <-> K (X) every step. At far range, weak IR pulses shrink
        // by 5..10 us and cross fixed width thresholds, causing (b,a) swaps and (a,a)/(b,b) duplicates.
        // Fix: lock onto the 120 Hz timing grid, and self-calibrate J vs K parity from the invariant
        // fact that K sync pulses are always +10.42 us wider than J sync pulses regardless of offset!
        const uint32_t tRise = m_usRising;
        // Companion slave base-station sync flash (~400 us after primary sync on ANY slot): ignore completely
        // without touching m_pulseType or m_lastFalling so only the primary base station is decoded!
        if (m_gridValid && m_lastSyncRiseUs != 0) {
          const uint32_t sinceSync = tRise - m_lastSyncRiseUs;
          if (sinceSync >= 200U && sinceSync <= 650U) return;
        }
        const uint32_t dt = tRise - m_gridUs;
        bool onGrid = false;
        uint8_t slot = 0;

        // Keep 120 Hz crystal phase across brief (<1.5 s) shadows; if starting a fresh grid, ALWAYS reset parityScore!
        if (!m_gridValid || dt > 1500000U) {
          m_gridUs = tRise;
          m_lastSyncRiseUs = tRise;
          m_gridValid = true;
          m_gridMiss = 0;
          slot = 0;
          m_parityScore = 0;
          m_slotParity = isKPulse((uint32_t)pulsewidth) ? 1 : 0;
          m_winMin[0] = m_winMin[1] = 255;
          m_winMax[0] = m_winMax[1] = 0;
          m_winCnt[0] = m_winCnt[1] = 0;
          m_baseMinW = (pulsewidth < 95) ? (uint8_t)pulsewidth : 70;
          onGrid = true;
        } else {
          const uint32_t steps = (dt * 3U + 12500U) / 25000U;
          if (steps > 0) {
            const int32_t expected = (int32_t)((steps * 25000U) / 3U);
            const int32_t rem = (int32_t)dt - expected;
            if (rem >= -650 && rem <= 650) {
              onGrid = true;
              m_lastSyncRiseUs = tRise;
              m_gridMiss = 0;
              slot = (uint8_t)(steps & 1U);
              if (slot == 0) m_gridUs = tRise;
              else if (steps >= 21) m_gridUs = tRise - 8333U;
            } else if (++m_gridMiss >= 6) {
              m_gridValid = false;
            }
          }
        }

        if (!onGrid) {
          m_pulseType = 0;
        } else {
          const uint8_t w = (uint8_t)pulsewidth;
          if (w < m_baseMinW) m_baseMinW = w;
          // Offset-invariant skip=1 detector: n=0..3 span [minW, minW+31.2], n=4..7 start at minW+41.7!
          if (w > (uint8_t)(m_baseMinW + 36)) {
            m_pulseType = 0;
          } else {
            // Non-skip sync flash (n=0..3: J is {62.5, 83.3}+dw, K is {72.9, 93.8}+dw)
            if (w < m_winMin[slot]) m_winMin[slot] = w;
            if (w > m_winMax[slot]) m_winMax[slot] = w;
            if (m_winCnt[slot] < 250) m_winCnt[slot]++;

            // Fast initial lock (~100 ms = 6 samples/slot) after boot/blackout; 16 samples/slot steady-state
            const uint8_t need = (m_parityScore == 0) ? 6 : 16;
            if (m_winCnt[0] >= need && m_winCnt[1] >= need) {
              const uint8_t curMin = m_winMin[0] < m_winMin[1] ? m_winMin[0] : m_winMin[1];
              // Gently track upward drift of minW as robot drives closer to base station (+1 us per window)
              if (curMin > m_baseMinW) m_baseMinW++;
              const int span0 = (int)m_winMax[0] - (int)m_winMin[0];
              const int span1 = (int)m_winMax[1] - (int)m_winMin[1];
              int vote = 0; // +1 => slot 0 is J (narrower), -1 => slot 0 is K (wider)
              if (span0 >= 13 && span1 >= 13 && span0 <= 30 && span1 <= 30) {
                const int diffSum = ((int)m_winMin[1] + (int)m_winMax[1]) - ((int)m_winMin[0] + (int)m_winMax[0]);
                if (diffSum >= 10) vote = 1;
                else if (diffSum <= -10) vote = -1;
              } else if (m_winCnt[0] >= 14 && m_winCnt[1] >= 14 && span0 <= 8 && span1 <= 8) {
                const int diffMin = (int)m_winMin[1] - (int)m_winMin[0];
                if (diffMin >= 6) vote = 1;
                else if (diffMin <= -6) vote = -1;
              }
              if (vote != 0) {
                int s = (int)m_parityScore + vote;
                if (s > 6) s = 6;
                if (s < -6) s = -6;
                m_parityScore = (int8_t)s;
                if (m_parityScore >= 1) m_slotParity = 0;
                else if (m_parityScore <= -1) m_slotParity = 1;
                m_winMin[0] = m_winMin[1] = 255;
                m_winMax[0] = m_winMax[1] = 0;
                m_winCnt[0] = m_winCnt[1] = 0;
              } else if (m_winCnt[0] >= 24 || m_winCnt[1] >= 24) {
                m_winMin[0] = m_winMin[1] = 255;
                m_winMax[0] = m_winMax[1] = 0;
                m_winCnt[0] = m_winCnt[1] = 0;
              }
            }
            m_pulseType = ((slot ^ m_slotParity) == 0) ? JTYPE : KTYPE;
          }
        }
      }
    } else { // x sweep or y sweep
      // Active Lighthouse 1.0 FOV is ~1200..7200 us. Rejecting <=800 and >=7600 eliminates
      // both slave-sync/reflection spikes and 8300-us missed-sweep wrap glitches.
      const uint32_t d = m_usRising - m_lastFalling;
      if (d > 800 && d < 7600) {
        if (m_pulseType == JTYPE) { m_yCoord = (uint16_t)d; m_lastYUs = m_usRising; }
        else if (m_pulseType == KTYPE) { m_xCoord = (uint16_t)d; m_lastXUs = m_usRising; }
        m_pulseType = 0; // consume axis so any bounce/reflection before next sync is ignored
      }

      m_spurious = 0;
    }

    if (m_spurious++ > 60) {
      m_vivestatus = VIVE_SYNC_ONLY;
      m_gridValid = false;
    }

    m_lastFalling = m_usFalling;
  }
}

void Vive510::start() {
  // use ESP32 version of attachInterrupt to allow THIS argument
  attachInterruptArg(digitalPinToInterrupt(m_pin), m_pulseISR, this, CHANGE);
}

void Vive510::begin() {
  pinMode(m_pin, INPUT);
  start();
}

void Vive510::begin(int pin) {
  m_pin = pin;
  pinMode(m_pin, INPUT);
  start();
}

void Vive510::stop() {
  detachInterrupt(digitalPinToInterrupt(m_pin));
}

int Vive510::status() {
  return m_vivestatus;
}

uint32_t Vive510::sync(int reps) {
  uint32_t startFalls = m_fallCount;
  uint32_t waitMs = (uint32_t)(reps + 1) * 1000UL / 120UL;
  vTaskDelay(pdMS_TO_TICKS(waitMs));
  uint32_t i = m_fallCount - startFalls;

  if (i == 0) {
    m_vivestatus = VIVE_NO_SIGNAL;
#ifdef DEBUG2
    ets_printf("no signal ");
#endif
  } else if (i < (uint32_t)(2 * reps)) {
    m_vivestatus = VIVE_SYNC_ONLY;
#ifdef DEBUG2
    ets_printf("missing some pulses %lu/%d ", (unsigned long)i, 2 * reps);
#endif
  } else {
    m_spurious = 0;
    m_vivestatus = VIVE_RECEIVING;
#ifdef DEBUG2
    ets_printf(" Sweep and Sync received ");
#endif
  }

  return m_vivestatus;
}
