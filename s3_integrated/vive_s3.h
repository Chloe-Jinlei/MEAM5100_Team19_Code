// vive_s3.h — Vive tracker task for the ESP32-S3 (integrated_v1).
//
// Upgrades in integrated_v1:
//   1. VIVE_SINGLE_RIGHT_ONLY = 1 (default for current hardware where left GPIO11 is removed):
//      Polls ONLY the working right sensor on GPIO12 at full 50 Hz (20 ms), completely eliminating
//      the 133 ms v.sync(15) stall caused by a disconnected GPIO11 pin!
//      Set VIVE_SINGLE_RIGHT_ONLY back to 0 when both sensors (GPIO11 & GPIO12) are fitted.
//   2. Real-time X/Y Continuity De-swapper (toggle with Serial 'vx', re-anchor with 'vr'):
//      Fixes the far-field sync pulse-width X/Y swap ((a,b) <-> (b,a)) and drops corrupted
//      same-value frames ((a,a) / (b,b)) observed in 2026-12-06 calibration.
#pragma once
#include <Arduino.h>
#include "vive510.h"

#ifndef VIVE_LEFT_PIN
#define VIVE_LEFT_PIN          11
#endif
#ifndef VIVE_RIGHT_PIN
#define VIVE_RIGHT_PIN         12
#endif
// 1 = Only right sensor (GPIO12) is active; 0 = Dual sensors (GPIO11 + GPIO12)
// 2026-12-07: left sensor re-wired to GPIO11 -> dual mode.
#ifndef VIVE_SINGLE_RIGHT_ONLY
#define VIVE_SINGLE_RIGHT_ONLY 0
#endif

#define VIVE_DUAL              (!VIVE_SINGLE_RIGHT_ONLY && (VIVE_RIGHT_PIN >= 0))
#define VIVE_PERIOD_MS         20     // 50 Hz filter update rate (base station sweeps at 120 Hz)
#define VIVE_PRINT_MS          500
#define VIVE_HEADING_SIGN      1

struct ViveState
{
    uint16_t lx = 0, ly = 0, rx = 0, ry = 0;      // cleaned + 3-pt median coordinates (us)
    uint16_t rawRx = 0, rawRy = 0;                // un-deswapped raw coords from active sensor
    bool lok = false, rok = false, both = false;  // single-right mode: both = rok
    bool dual = VIVE_DUAL;
    bool deswapOn = true;
    bool deswapAnchored = false;
    uint32_t swapsFixed = 0;
    uint32_t sameDropped = 0;
    float cx = 0, cy = 0;       // robot reference Vive position (midpoint in dual; active sensor in single)
    float sep = 0;
    float hdg = 0;
    uint32_t updatedAt = 0;
};

static Vive510 viveLeft(VIVE_LEFT_PIN);
static Vive510 viveRight(VIVE_RIGHT_PIN < 0 ? 0 : VIVE_RIGHT_PIN);
static ViveState viveState;
static portMUX_TYPE viveMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool viveDeswapEnabled = true;
static volatile bool viveDeswapResetReq = false;

static uint16_t viveMed3(uint16_t a, uint16_t b, uint16_t c)
{
    if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    return c;
}

// Per-sensor 50 Hz non-blocking tracker + 3-pt median + glitch gate.
// Note: J/K (Y/X) axis locking is now handled directly in Vive510::processPulse() using the 120 Hz
// Lighthouse crystal timing grid + offset-invariant pulse-width span parity, so there is NO x==y
// diagonal deadzone in the middle of the field ((3935, 3935)) and NO independent L/R vote inversion.
struct ViveSide
{
    Vive510& v;
    uint16_t xh[3] = {0, 0, 0}, yh[3] = {0, 0, 0};
    uint16_t x = 0, y = 0;
    uint16_t rawX = 0, rawY = 0;
    bool ok = false;

    bool anchored = false;
    uint16_t lastGoodX = 0, lastGoodY = 0;
    uint8_t  jumpRejects = 0;
    uint32_t swapsFixed = 0;
    uint32_t sameDropped = 0;

    explicit ViveSide(Vive510& vive) : v(vive) {}

    void resetAnchor()
    {
        anchored = false;
        lastGoodX = lastGoodY = 0;
        jumpRejects = 0;
        xh[0] = xh[1] = xh[2] = 0;
        yh[0] = yh[1] = yh[2] = 0;
    }

    void update(bool /*allowDeswap*/)
    {
        const uint32_t nowMs = millis();
        // Non-blocking 60 ms sync poll: never stalls the other Vive sensor when one is shaded
        if (v.status() != VIVE_RECEIVING) {
            v.pollSync(nowMs);
        }
        const bool fresh = (v.status() == VIVE_RECEIVING) && v.coordsFresh(150000U);
        const uint16_t ux = v.xCoord();
        const uint16_t uy = v.yCoord();
        rawX = ux;
        rawY = uy;
        anchored = (v.parityScore() != 0);

        if (!fresh || ux < 800 || uy < 800 || ux >= 7600 || uy >= 7600) {
            ok = false;
            return;
        }

        // Transient single-frame spike gate (>650 us jump within continuous tracking; accepted after 3 frames)
        if (lastGoodX != 0 && (abs((int)ux - (int)lastGoodX) + abs((int)uy - (int)lastGoodY)) > 650) {
            if (++jumpRejects <= 3) {
                sameDropped++;
                return;
            }
            // Genuine relocation / parity lock settled -> flush median history
            xh[0] = xh[1] = xh[2] = 0;
            yh[0] = yh[1] = yh[2] = 0;
        }
        jumpRejects = 0;
        lastGoodX = ux;
        lastGoodY = uy;

        xh[2] = xh[1]; xh[1] = xh[0]; xh[0] = ux;
        yh[2] = yh[1]; yh[1] = yh[0]; yh[0] = uy;
        x = (xh[2] == 0) ? ux : viveMed3(xh[0], xh[1], xh[2]);
        y = (yh[2] == 0) ? uy : viveMed3(yh[0], yh[1], yh[2]);
        ok = (x != 0 && y != 0);
    }
};

static ViveSide viveSideL(viveLeft);
static ViveSide viveSideR(viveRight);

ViveState readVive()
{
    portENTER_CRITICAL(&viveMux);
    const ViveState s = viveState;
    portEXIT_CRITICAL(&viveMux);
    return s;
}

static void viveToggleDeswap()
{
    viveDeswapEnabled = !viveDeswapEnabled;
    if (viveDeswapEnabled) viveDeswapResetReq = true;
    Serial.printf("[Vive] X/Y continuity de-swapper %s\n", viveDeswapEnabled ? "ON (re-anchoring)" : "OFF (raw median)");
}

static void viveResetDeswap()
{
    viveDeswapResetReq = true;
    Serial.println("[Vive] Re-anchoring X/Y order from current position (keep robot in near/trusted zone for ~0.3s)");
}

static void viveTask(void*)
{
    uint32_t printMs = 0;
    for (;;)
    {
        if (viveDeswapResetReq) {
            viveDeswapResetReq = false;
            viveSideL.resetAnchor();
            viveSideR.resetAnchor();
        }
        const bool deswap = viveDeswapEnabled;

#if VIVE_SINGLE_RIGHT_ONLY
        viveSideR.update(deswap);
#else
        viveSideL.update(deswap);
        if (VIVE_DUAL) viveSideR.update(deswap);
#endif

        ViveState n;
        n.deswapOn = deswap;
#if VIVE_SINGLE_RIGHT_ONLY
        // Single working sensor on GPIO12: mirror into both rx/ry and cx/cy (and lx/ly for single-sensor UI compatibility)
        n.rx = viveSideR.x;     n.ry = viveSideR.y;     n.rok = viveSideR.ok;
        n.lx = viveSideR.x;     n.ly = viveSideR.y;     n.lok = viveSideR.ok;
        n.rawRx = viveSideR.rawX; n.rawRy = viveSideR.rawY;
        n.both = n.rok;
        n.dual = false;
        n.deswapAnchored = viveSideR.anchored;
        n.swapsFixed = viveSideR.swapsFixed;
        n.sameDropped = viveSideR.sameDropped;
        if (n.rok) {
            n.cx = n.rx;
            n.cy = n.ry;
        }
#else
        n.lx = viveSideL.x; n.ly = viveSideL.y; n.lok = viveSideL.ok;
        n.rx = viveSideR.x; n.ry = viveSideR.y; n.rok = viveSideR.ok;
        n.rawRx = viveSideR.rawX; n.rawRy = viveSideR.rawY;
        n.both = VIVE_DUAL ? (n.lok && n.rok) : n.lok;
        n.dual = VIVE_DUAL;
        n.deswapAnchored = viveSideR.anchored || viveSideL.anchored;
        n.swapsFixed = viveSideL.swapsFixed + viveSideR.swapsFixed;
        n.sameDropped = viveSideL.sameDropped + viveSideR.sameDropped;
        if (!VIVE_DUAL && n.lok) {
            n.cx = n.lx;
            n.cy = n.ly;
        } else if (VIVE_DUAL && n.both) {
            n.cx = (n.lx + n.rx) / 2.0f;
            n.cy = (n.ly + n.ry) / 2.0f;
            const float dx = (float)n.lx - n.rx;
            const float dy = (float)n.ly - n.ry;
            n.sep = sqrtf(dx * dx + dy * dy);
            n.hdg = VIVE_HEADING_SIGN * atan2f(-dx, dy) * 180.0f / PI;
        }
#endif
        n.updatedAt = millis();

        portENTER_CRITICAL(&viveMux);
        viveState = n;
        portEXIT_CRITICAL(&viveMux);

        if (n.updatedAt - printMs >= VIVE_PRINT_MS)
        {
            printMs = n.updatedAt;
            extern volatile bool serialQuietLogs;
            if (!serialQuietLogs)
            {
#if VIVE_SINGLE_RIGHT_ONLY
                Serial.printf("VIVE[R-GPIO%d] clean=(%4u,%4u) raw=(%4u,%4u) %s | deswap=%s(%s) fixed=%lu sameDrop=%lu\n",
                              VIVE_RIGHT_PIN, n.rx, n.ry, n.rawRx, n.rawRy, n.rok ? "ok" : "--",
                              n.deswapOn ? "ON" : "OFF", n.deswapAnchored ? "locked" : "seeding",
                              (unsigned long)n.swapsFixed, (unsigned long)n.sameDropped);
#else
                Serial.printf("VIVE L(%4u,%4u) %s   R(%4u,%4u) %s", n.lx, n.ly, n.lok ? "ok" : "--",
                              n.rx, n.ry, n.rok ? "ok" : "--");
                if (VIVE_DUAL && n.both) Serial.printf("   C(%6.1f,%6.1f)  sep=%5.1f  hdg=%6.1f", n.cx, n.cy, n.sep, n.hdg);
                Serial.println();
#endif
            }
        }
        vTaskDelay(pdMS_TO_TICKS(VIVE_PERIOD_MS));
    }
}

bool viveBegin()
{
#if VIVE_SINGLE_RIGHT_ONLY
    viveRight.begin();
#else
    viveLeft.begin();
    if (VIVE_DUAL) viveRight.begin();
#endif
    return xTaskCreatePinnedToCore(viveTask, "vive", 4096, nullptr, 2, nullptr, 1) == pdPASS;
}

static const char *viveStatusStr(int st)
{
    if (st == VIVE_RECEIVING) return "RECEIVING";
    if (st == VIVE_SYNC_ONLY) return "SYNC_ONLY";
    return "NO_SIGNAL";
}

static void vivePrintOneDiag(const char *label, Vive510 &v, const VivePulseStats &a, const VivePulseStats &b, uint32_t dtMs)
{
    const uint32_t df = (b.falls  - a.falls)  * 1000UL / dtMs;
    const uint32_t ds = (b.syncs  - a.syncs)  * 1000UL / dtMs;
    const uint32_t dw = (b.sweeps - a.sweeps) * 1000UL / dtMs;
    const uint32_t dl = (b.longs  - a.longs)  * 1000UL / dtMs;
    const int lvl = digitalRead(v.pin());
    const int st = v.status();
    const char *verdict =
        df == 0 ? "NO PULSES (check 3.3V/GND/signal wire or base station)" :
        dl > ds + dw ? "NOISY (many >140us pulses: room light / op-amp oscillation)" :
        dw == 0 ? "SYNC ONLY (no <=50us sweeps: photodiode angle / gain / base station)" :
        st == VIVE_RECEIVING ? "OK" : "PULSES SEEN, WAITING SYNC";
    Serial.printf("[ViveDiag] %s GPIO%d lvl=%d st=%s | %lu/s (sync=%lu sweep=%lu long=%lu lastW=%luus) | raw=(%u,%u) | %s\n",
                  label, v.pin(), lvl, viveStatusStr(st),
                  (unsigned long)df, (unsigned long)ds, (unsigned long)dw, (unsigned long)dl,
                  (unsigned long)b.lastWidth, v.xCoord(), v.yCoord(), verdict);
}

static void vivePrintDiag()
{
#if VIVE_SINGLE_RIGHT_ONLY
    const VivePulseStats r0 = viveRight.stats();
    const uint32_t t0 = millis();
    delay(500);
    const uint32_t dt = max(1UL, millis() - t0);
    const VivePulseStats r1 = viveRight.stats();
    vivePrintOneDiag("RIGHT(SINGLE)", viveRight, r0, r1, dt);
    const ViveState s = readVive();
    Serial.printf("[ViveDiag] Filter: clean=(%u,%u) raw=(%u,%u) deswap=%s(%s) swapsFixed=%lu sameDropped=%lu (vx=toggle, vr=re-anchor)\n",
                  s.rx, s.ry, s.rawRx, s.rawRy,
                  s.deswapOn ? "ON" : "OFF", s.deswapAnchored ? "ANCHORED" : "SEEDING",
                  (unsigned long)s.swapsFixed, (unsigned long)s.sameDropped);
#else
    const VivePulseStats l0 = viveLeft.stats();
    const VivePulseStats r0 = VIVE_DUAL ? viveRight.stats() : VivePulseStats{};
    const uint32_t t0 = millis();
    delay(500);
    const uint32_t dt = max(1UL, millis() - t0);
    const VivePulseStats l1 = viveLeft.stats();
    const VivePulseStats r1 = VIVE_DUAL ? viveRight.stats() : VivePulseStats{};
    vivePrintOneDiag("LEFT ", viveLeft, l0, l1, dt);
    if (VIVE_DUAL) vivePrintOneDiag("RIGHT", viveRight, r0, r1, dt);
#endif
}
