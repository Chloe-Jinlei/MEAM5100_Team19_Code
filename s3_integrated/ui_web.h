#pragma once
// UI-only adapters. Existing control functions and UART framing are unchanged.
// Included after the original web handlers and control declarations.
static String uiJsonText(const char *s) {
  String out;
  for (; *s; ++s) {
    const uint8_t c = (uint8_t)*s;
    if (c == '"' || c == '\\') { out += '\\'; out += (char)c; }
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else if (c >= 32) out += (char)c;
  }
  return out;
}
static void handleUiStatus() {
  String s; s.reserve(512);
  s = "{\"sp\":"; s += tophatSP();
  s += ",\"allowed\":"; s += motionAllowed() ? "true" : "false";
  s += ",\"test\":"; s += TEST_WITHOUT_TOPHAT ? "true" : "false";
  s += ",\"goal\":\""; s += gsModeName();
  s += "\",\"note\":\""; s += uiJsonText(gsNote);
  s += "\",\"auto\":\""; s += cubeAutoName();
  s += "\",\"autoNote\":\""; s += uiJsonText(caNote); s += "\"}";
  server.send(200, "application/json", s);
}
static void handleUiStop() {
  scoreMissionStop("Stopped from unified web UI");
  highPatrolStop("Stopped from unified web UI");
  goalScoreStop("Stopped from unified web UI");
  beaconFaceStop("Stopped from unified web UI");   // [BFACE]
  cubeAutoCommand("stop", motionAllowed());
  gripperHandleWebCmd("stop", motionAllowed());
  armFreeze();
  handleUiStatus();
}
static void handleUiAuto() {
  const String c = server.arg("c");
  if (c != "start" && c != "stop") { server.send(400, "text/plain", "Unknown command"); return; }
  cubeAutoCommand(c, motionAllowed());
  handleUiStatus();
}
static void handleUiConfig() {
  const CubeAutoConfig c = readCubeConfig();
  char s[640];
  const int n = snprintf(s, sizeof(s),
    "{\"test\":%s,\"scan\":%d,\"cx\":%d,\"atol\":%d,\"ptol\":%d,\"fw\":%d,\"fh\":%d,"
    "\"bot\":%d,\"topy\":%d,\"lgf\":%d,\"sc\":%d,\"sspd\":%d,\"fspd\":%d,\"nspd\":%d,"
    "\"ts\":%d,\"fp\":%d,\"puc\":%d,\"cxm\":%d}",
    TEST_WITHOUT_TOPHAT ? "true" : "false", c.scanMode, c.centerX, c.alignTol, c.pivotTol,
    c.fillWidthPct, c.fillHeightPct, c.minBottomY, c.topIgnoreY, c.lostGrabFrames, c.minScore,
    c.scanSpeed, c.forwardSpeed, c.nearSpeed, c.turnSign, c.finalPushMs, c.pushUntilCovered, c.coverExtraMm);
  if (n < 0 || (size_t)n >= sizeof(s)) { server.send(500, "text/plain", "UI config buffer too small"); return; }
  server.send(200, "application/json", s);
}
