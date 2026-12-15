#pragma once
#include "web_assets.h"
namespace T19LocalWeb {
static void send(WebServer &server, const uint8_t *data, size_t size) {
  server.sendHeader("Cache-Control", "no-store"); // no stale HTML/session after flashing
  server.sendHeader("Content-Encoding", "gzip");
  server.sendHeader("Vary", "Accept-Encoding");
  server.send_P(200, "text/html; charset=utf-8", (PGM_P)data, size);
}
// Caller counts the HTTP request exactly once, before this lookup.
static bool tool(WebServer &server) {
  if (server.method() != HTTP_GET) return false;
  String p = server.uri();
  while (p.length() > 1 && p.endsWith("/")) p.remove(p.length() - 1);
  if (p == "/s3/auto") send(server, T19Assets::autoPage, sizeof(T19Assets::autoPage));
  else if (p == "/s3/log") send(server, T19Assets::log, sizeof(T19Assets::log));
  else if (p == "/s3/cam") send(server, T19Assets::cam, sizeof(T19Assets::cam));
  else if (p == "/s3/goal") send(server, T19Assets::goal, sizeof(T19Assets::goal));
  else if (p == "/s3/beacon") send(server, T19Assets::beacon, sizeof(T19Assets::beacon));
  else if (p == "/s3/hpatrol" && server.args() == 0) send(server, T19Assets::highPage, sizeof(T19Assets::highPage));
  else if (p == "/s3/mission") send(server, T19Assets::mission, sizeof(T19Assets::mission));
  else if (p == "/favicon.ico") server.send(204);
  else return false;
  return true;
}
}
