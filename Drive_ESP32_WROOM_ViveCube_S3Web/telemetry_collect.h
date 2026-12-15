#pragma once
// Rover-specific telemetry fields for Drive_ESP32_WROOM_WallPatrol_Recover (WP17-RECOVER).
// Merged from the teammate's WP16-ARC TLM version; WP17 additions are marked [WP17].
// Include this AFTER the sketch's globals, directly above setup().
// Read-only: copies snapshots the firmware already publishes (patrolTelemetry,
// tofArray.snapshot, readRequest) or reads motor-task floats. It performs no
// sensor I/O and no control computation, and never writes any firmware state.
//
// Not on this board (left out of packets, logged as empty by the PC):
// IR beacon, camera, gripper (all on the S3 Top Hat).

namespace RoverTlm {
inline const char* firmwareBuild() { return "WP17-RECOVER-S3B+TLM1"; }

inline void writeTof(Writer& w, const char* p, uint8_t i, const RoverTof::Reading& r) {
    char k[16];
    auto name = [&](const char* suffix) { snprintf(k, sizeof(k), "%s_%s", p, suffix); return k; };
    w.u(name("raw"), r.rawMm);
    // Corrected distance exactly as the patrol controller sees it (null when invalid).
    w.f(name("mm"), r.valid ? RoverTof::correctedMillimeters(i, r.rawMm) : NAN);
    w.b(name("ok"), r.valid);
    w.b(name("ne"), RoverTof::noEchoReading(r));
    w.u(name("st"), static_cast<uint8_t>(r.state));
    if (r.hasFrame) w.u(name("at"), r.frameAt); else w.null(name("at"));
}

inline void writeWheel(Writer& w, const char* p, const Wheel& wheel) {
    char k[16];
    auto name = [&](const char* suffix) { snprintf(k, sizeof(k), "%s_%s", p, suffix); return k; };
    // driveSign * forwardSign = +1 vehicle-forward, -1 reverse, 0 stopped.
    const int dir = wheel.driveSign * wheel.forwardSign;
    w.f(name("pwm"), dir * wheel.duty);                     // applied duty %, signed
    w.i(name("tgt"), dir * static_cast<int32_t>(wheel.target)); // requested target, counts/s
    w.f(name("ramp"), dir * wheel.rampTarget, 0);           // slew-limited target the PI tracks
    w.f(name("cps"), dir * wheel.speed);                    // measured counts/s
    w.i(name("cnt"), readCount(wheel) * wheel.forwardSign); // vehicle-forward counts
}

inline void writeData(Writer& w) {
    RoverTof::Reading tof[RoverTof::COUNT];
    tofArray.snapshot(tof);
    portENTER_CRITICAL(&patrolMux);
    const PatrolTelemetry pt = patrolTelemetry;
    portEXIT_CRITICAL(&patrolMux);
    portENTER_CRITICAL(&telemetryMux);
    const DriveTelemetry dt = telemetry;
    const bool motorStopSeen = motorStopEvent.seen;
    portEXIT_CRITICAL(&telemetryMux);
    const DriveRequest req = readRequest();

    w.u("mot", static_cast<uint8_t>(req.motion));
    writeTof(w, "f", 0, tof[0]);
    writeTof(w, "rf", 1, tof[1]);
    writeTof(w, "rm", 2, tof[2]);
    writeWheel(w, "l", m1);   // M1 = left (readPatrolInput: leftCount = m1)
    writeWheel(w, "r", m2);
    w.u("pwm_lim", dt.dutyLimit);
    w.s("st", pt.state);
    w.s("why", pt.reason);
    w.b("act", pt.active);
    w.b("avd", pt.avoiding);
    w.b("ne", pt.frontNoEcho);
    w.u("turns", pt.turns);
    w.f("hdg", pt.headingDeg);
    w.f("path", pt.pathMm);
    // WP16 returns constant 0 for the old alignment / stable-wall / clearance
    // accessors, so they are not sent. rightTurnRetries() now counts back-offs.
    w.u("boff", pt.rightTurnRetries);
    const float gap = patrolController.frontGapMm();   // float written by motor task; -1 = unknown
    w.f("fgap", pt.active && gap >= 0 ? gap : NAN);
    w.s("trig", pt.triggerSource);
    w.f("trig_mm", pt.triggerCorrectedMm);
    w.f("trig_gap", pt.triggerGapMm);
    w.f("turned", pt.turnRemainingDeg);   // WP16: degrees turned in the current arc/pivot
    w.f("wall_mm", req.patrolConfig.wallMm);
    w.f("fturn", req.patrolConfig.frontTurnMm);
    w.b("mstop", motorStopSeen);
    // [WP17] stall recovery: total UNSTICK events this run and retries in the current one.
    w.u("unstick", patrolController.unstickEvents());
    w.u("ustry", pt.clearanceRetries);
    // [S3LINK] link to the S3 Top Hat board
    const S3Link::Status s3 = S3Link::status();
    w.b("s3ok", s3.alive);
    w.u("s3sp", s3.sp);
    w.b("s3en", s3.en);
    w.b("s3go", s3.allowed || s3Bypass);
    w.b("s3byp", s3Bypass);   // [S3BYPASS] web switch: rule ignored
}

inline void writeMeta(Writer& w) {
    const WallPatrol::Config c = readRequest().patrolConfig;
    w.s("fw", firmwareBuild());
    w.u("schema", 1);
    w.s("board", "ESP32-WROOM drive");
    w.f("wall_mm", c.wallMm);
    w.f("cruise", c.cruiseMmPerSec);
    w.f("fturn", c.frontTurnMm);
    w.f("corner", c.cornerMarginMm);
    w.f("mid_tail", c.midToTailMm);
    w.f("wheel_d", c.wheelDiameterMm);
    w.f("track", c.trackMm);
    w.f("cpr", c.countsPerRev);
    w.u("duty_lim", c.dutyLimit);
    w.f("kp", KP, 3);
    w.f("ki", KI, 3);
    w.f("kff", KFF, 3);
    w.f("accel", ACCEL_COUNTS_PER_S2, 0);
    w.f("dist_gain", WallPatrol::DIST_GAIN * 1e4f, 3);   // x1e-4 per mm
    w.f("ang_gain", WallPatrol::ANGLE_GAIN, 4);
    w.f("axle_nose", WallPatrol::AXLE_TO_NOSE_MM);
    w.f("half_w", WallPatrol::HALF_WIDTH_MM);
    w.f("inner_r", WallPatrol::INNER_RADIUS_MM);
    w.f("wall_band", WallPatrol::WALL_BAND_MM);
    w.u("control_ms", CONTROL_MS);
    w.f("side_base", WallPatrol::SIDE_BASELINE_MM);
    w.u("up_ms", millis());
    portENTER_CRITICAL(&usageMux);
    const uint32_t wifi = wifiRxTotal, http = httpRequestsTotal;
    portEXIT_CRITICAL(&usageMux);
    w.u("wifi_rx", wifi);
    w.u("http_req", http);
    w.u("tx_sent", status().sent);
    w.u("tx_fail", status().sendFail);
    w.u("tx_ovf", status().overflow);
    w.u("tx_max_us", status().maxTxUs);
}
}  // namespace RoverTlm
