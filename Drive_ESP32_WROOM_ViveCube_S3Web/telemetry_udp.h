#pragma once
// Read-only UDP telemetry for the drive ESP32 (classic ESP32-WROOM).
//
// Robot -> PC only. The PC sends a small "hello" every second so the robot
// knows where to stream; the hello carries NO drive command and nothing in
// this file can move a motor. If the PC disappears, the lease expires after
// LEASE_MS and the robot simply stops sending.
//
// Generic part: control-loop timing stats, subscriber lease, sender task.
// Rover-specific field collection lives in telemetry_collect.h, which must be
// included after the sketch's globals (just above setup()).
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#ifndef ROVER_TLM_ENABLED
#define ROVER_TLM_ENABLED 1   // 0 = no UDP at all; loop stats still printed on serial
#endif

namespace RoverTlm {
constexpr uint16_t ROBOT_PORT = 47000;     // robot listens for hello here
constexpr uint32_t LEASE_MS = 3000;        // stop streaming 3 s after last hello
constexpr uint8_t DEFAULT_HZ = 20, MIN_HZ = 1, MAX_HZ = 50;
constexpr uint32_t META_MS = 1000;         // metadata packet period
constexpr uint32_t SERIAL_STATS_MS = 5000; // loop-time summary on Serial0
constexpr size_t PACKET_CAP = 1200;        // stays below one Wi-Fi MTU

// ---- Control-loop timing (written by the motor task, read by the sender) ----
// Two independent windows: channel 0 = UDP packets, channel 1 = serial summary.
struct LoopWindow {
    uint32_t steps = 0;         // motorStep calls in this window
    uint64_t sumUs = 0;         // summed execution time
    uint32_t maxUs = 0;         // longest execution in this window
    uint32_t maxPeriodUs = 0;   // longest start-to-start interval in this window
    uint32_t lastUs = 0;        // execution time of the latest motorStep
};
struct LoopStats { LoopWindow win[2]; uint32_t prevStartUs = 0; };
inline portMUX_TYPE& loopMux() { static portMUX_TYPE m = portMUX_INITIALIZER_UNLOCKED; return m; }
inline LoopStats& loopStats() { static LoopStats s; return s; }

// Called from motorTask around motorStep(). A few integer ops: no I/O, no alloc.
inline void noteStep(uint32_t startUs, uint32_t execUs) {
    portENTER_CRITICAL(&loopMux());
    LoopStats& s = loopStats();
    const uint32_t period = s.prevStartUs ? startUs - s.prevStartUs : 0;
    s.prevStartUs = startUs;
    for (LoopWindow& w : s.win) {
        ++w.steps;
        w.sumUs += execUs;
        w.lastUs = execUs;
        if (execUs > w.maxUs) w.maxUs = execUs;
        if (period > w.maxPeriodUs) w.maxPeriodUs = period;
    }
    portEXIT_CRITICAL(&loopMux());
}

// Returns the window accumulated since the previous take() on this channel.
inline LoopWindow takeStats(uint8_t channel) {
    portENTER_CRITICAL(&loopMux());
    LoopWindow& w = loopStats().win[channel];
    const LoopWindow out = w;
    const uint32_t last = w.lastUs;
    w = LoopWindow{};
    w.lastUs = last;
    portEXIT_CRITICAL(&loopMux());
    return out;
}

// ---- Packet writer -----------------------------------------------------------
// Small append-only JSON builder. NaN / "unavailable" values are written as null.
struct Writer {
    char* buf; size_t cap; size_t len = 0; bool overflow = false; bool first = true;
    Writer(char* b, size_t c) : buf(b), cap(c) { buf[0] = 0; }
    void raw(const char* s) {
        const size_t n = strlen(s);
        if (len + n + 1 > cap) { overflow = true; return; }
        memcpy(buf + len, s, n + 1); len += n;
    }
    void key(const char* k) {
        char tmp[40];
        snprintf(tmp, sizeof(tmp), first ? "\"%s\":" : ",\"%s\":", k);
        first = false; raw(tmp);
    }
    void u(const char* k, uint32_t v) { char t[16]; snprintf(t, sizeof(t), "%lu", (unsigned long)v); key(k); raw(t); }
    void i(const char* k, int32_t v) { char t[16]; snprintf(t, sizeof(t), "%ld", (long)v); key(k); raw(t); }
    void b(const char* k, bool v) { key(k); raw(v ? "1" : "0"); }
    void f(const char* k, float v, uint8_t decimals = 1) {
        key(k);
        if (!isfinite(v)) { raw("null"); return; }
        char t[24]; snprintf(t, sizeof(t), "%.*f", decimals, v); raw(t);
    }
    void null(const char* k) { key(k); raw("null"); }
    void s(const char* k, const char* v) {
        key(k);
        raw("\"");
        // Strings come from firmware constants; still escape quotes/backslashes.
        char t[2] = {0, 0};
        for (const char* p = v ? v : ""; *p; ++p) {
            if (*p == '"' || *p == '\\') raw("\\");
            t[0] = (*p >= 32) ? *p : ' '; raw(t);
        }
        raw("\"");
    }
};

// Implemented in telemetry_collect.h (rover-specific).
void writeData(Writer& w);
void writeMeta(Writer& w);
const char* firmwareBuild();

// ---- Sender task -------------------------------------------------------------
struct Status {
    uint32_t sent = 0, sendFail = 0, overflow = 0, hellos = 0;
    uint32_t lastTxUs = 0, maxTxUs = 0;
};
inline Status& status() { static Status s; return s; }

inline void parseHello(const char* text, uint8_t& hz) {
    // Accept {"hello":1,"hz":N}. Anything else is ignored: no commands exist.
    if (!strstr(text, "\"hello\"")) return;
    const char* p = strstr(text, "\"hz\"");
    if (!p) return;
    p = strchr(p, ':');
    if (!p) return;
    const long v = strtol(p + 1, nullptr, 10);
    if (v >= MIN_HZ && v <= MAX_HZ) hz = static_cast<uint8_t>(v);
}

inline void printSerialStats(uint32_t windowMs) {
    const LoopWindow s = takeStats(1);
    const float hz = windowMs ? s.steps * 1000.0f / windowMs : 0;
    const float mean = s.steps ? static_cast<float>(s.sumUs) / s.steps : 0;
    Serial0.printf("[TLM] udp=%s sent=%lu fail=%lu | motorStep %.1f Hz exec mean %.0f us max %lu us, max period %lu us | tx last %lu us max %lu us\n",
        ROVER_TLM_ENABLED ? "on" : "off",
        (unsigned long)status().sent, (unsigned long)status().sendFail, hz, mean,
        (unsigned long)s.maxUs, (unsigned long)s.maxPeriodUs,
        (unsigned long)status().lastTxUs, (unsigned long)status().maxTxUs);
}

inline void task(void*) {
#if ROVER_TLM_ENABLED
    WiFiUDP udp;
    const bool listening = udp.begin(ROBOT_PORT);
    if (!listening) Serial0.println("[TLM] UDP listen failed; telemetry disabled, robot unaffected.");
    static char packet[PACKET_CAP];
    IPAddress peer; uint16_t peerPort = 0; uint32_t leaseAt = 0, metaAt = 0;
    uint8_t hz = DEFAULT_HZ;
    uint32_t seq = 0;
#endif
    uint32_t statsAt = millis();
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
#if ROVER_TLM_ENABLED
        const uint32_t period = 1000U / hz;
#else
        const uint32_t period = 100;
#endif
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(period) ? pdMS_TO_TICKS(period) : 1);
        const uint32_t now = millis();
#if ROVER_TLM_ENABLED
        if (listening) {
            // Non-blocking: parsePacket() returns 0 immediately when nothing is queued.
            for (int n = udp.parsePacket(); n > 0; n = udp.parsePacket()) {
                char in[96];
                const int got = udp.read(in, sizeof(in) - 1);
                in[got > 0 ? got : 0] = 0;
                uint8_t newHz = hz;
                parseHello(in, newHz);
                if (strstr(in, "\"hello\"")) {
                    const bool newPeer = peerPort == 0 || udp.remoteIP() != peer || udp.remotePort() != peerPort ||
                        now - leaseAt >= LEASE_MS;
                    peer = udp.remoteIP(); peerPort = udp.remotePort(); leaseAt = now; hz = newHz;
                    ++status().hellos;
                    if (newPeer) metaAt = now - META_MS;   // send metadata right away
                }
            }
            if (peerPort && now - leaseAt < LEASE_MS) {
                const uint32_t t0 = micros();
                const bool meta = now - metaAt >= META_MS;
                Writer w(packet, sizeof(packet));
                w.raw("{");
                w.s("k", meta ? "m" : "d");
                w.s("src", "ROBOT");
                w.u("seq", seq);
                w.u("t", now);
                if (meta) { metaAt = now; w.u("hz", hz); writeMeta(w); }
                else {
                    const LoopWindow s = takeStats(0);
                    w.u("lp_n", s.steps);
                    w.u("lp_us", s.lastUs);
                    w.f("lp_mean", s.steps ? static_cast<float>(s.sumUs) / s.steps : NAN, 0);
                    w.u("lp_max", s.maxUs);
                    w.u("lp_per_max", s.maxPeriodUs);
                    w.u("tx_us", status().lastTxUs);
                    w.u("tx_fail", status().sendFail);
                    writeData(w);
                }
                w.raw("}");
                if (w.overflow) { ++status().overflow; }
                else {
                    // Robot-side sequence counts every attempted packet (data and
                    // meta), so the PC sees real loss, not just its own gaps.
                    ++seq;
                    const bool ok = udp.beginPacket(peer, peerPort) &&
                        udp.write(reinterpret_cast<const uint8_t*>(packet), w.len) == w.len &&
                        udp.endPacket();
                    if (ok) ++status().sent; else ++status().sendFail;
                }
                status().lastTxUs = micros() - t0;
                if (status().lastTxUs > status().maxTxUs) status().maxTxUs = status().lastTxUs;
            } else if (peerPort && now - leaseAt >= LEASE_MS) {
                peerPort = 0;   // PC gone: robot keeps running, nothing is sent
            }
        }
#else
        takeStats(0);   // telemetry disabled: keep the unused UDP window empty
#endif
        if (now - statsAt >= SERIAL_STATS_MS) {
            printSerialStats(now - statsAt);
            statsAt = now;
        }
    }
}

// Low priority (1, same as the ToF worker; motor task is 2).
inline void begin() {
    if (xTaskCreate(task, "telemetry", 4096, nullptr, 1, nullptr) != pdPASS)
        Serial0.println("[TLM] task create failed; robot unaffected.");
    else
        Serial0.printf("[TLM] %s, UDP port %u, build %s\n",
            ROVER_TLM_ENABLED ? "streaming on hello" : "disabled (serial loop stats only)",
            ROBOT_PORT, firmwareBuild());
}
}  // namespace RoverTlm
