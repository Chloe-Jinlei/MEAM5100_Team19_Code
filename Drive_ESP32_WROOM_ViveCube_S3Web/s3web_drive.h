// s3web_drive.h — [S3WEB] the drive's Wi-Fi serves the S3's web pages (arm, gripper, beacon, Vive,
// cube auto, /log, /cam). Every URL that starts with /s3 is forwarded to the S3 over the UART link
// (frame format in weblink.h) and the S3's reply is sent back to the browser.
//
//   Open http://192.168.1.117/s3        S3 main page (arm / gripper / beacon / Vive)
//        http://192.168.1.117/s3/auto   cube auto grab      /s3/log  live log      /s3/cam  camera test
//
// The HTTP handler waits for the reply (a status JSON ~0.15 s, a full page ~1-2 s at 115200 baud), but
// it keeps the S3 link alive while it waits (SP in, PK / AK out), and the motors run in their own task.
// Each /s3 request is still ONE HTTP request for the Top Hat packet count (counted by the drive).
#pragma once
#include <Arduino.h>
#include <WebServer.h>
#include "weblink.h"
#include "s3link_drive.h"

namespace S3Web {

static uint16_t lastId_ = 0, waitId_ = 0;
static bool     gotHead_ = false, done_ = false, bad_ = false;
static int      code_ = 0;
static uint32_t want_ = 0, lastRxMs_ = 0;
static String   ctype_, body_;
static void   (*pump_)() = nullptr;
static uint32_t okCount_ = 0, failCount_ = 0;

static void appendRange_(String &s, const char *a, const char *b) {
  if (b > a) s.concat(a, (unsigned int)(b - a));
}

// Called by S3Link::update() for every line that starts with '@'.
static void onLine(const char *line, size_t len) {
  const int n = WebLink::check(line, len);
  if (n < 0) { if (waitId_) bad_ = true; return; }     // corrupted while a reply is due: fail fast
  if (n < 4 || line[2] != ',') return;                  // shortest frame: "@E,1"
  const char tag = line[1];
  const char *stop = line + n;
  char *p;
  const unsigned long id = strtoul(line + 3, &p, 10);
  if (!waitId_ || id != waitId_) return;                 // a reply nobody waits for any more
  lastRxMs_ = millis();
  if (tag == 'R') {
    if (*p != ',') { bad_ = true; return; }
    code_ = (int)strtol(p + 1, &p, 10);
    if (*p != ',') { bad_ = true; return; }
    want_ = strtoul(p + 1, &p, 10);
    if (*p != ',' || want_ > 60000) { bad_ = true; return; }
    ctype_ = "";
    appendRange_(ctype_, p + 1, stop);
    body_ = "";
    body_.reserve(want_ + 1);
    gotHead_ = true;
  } else if (tag == 'D') {
    if (!gotHead_ || p >= stop || *p != ',' || !WebLink::unescapeAppend(body_, p + 1, (size_t)(stop - p - 1))) bad_ = true;
    else if (body_.length() > want_) bad_ = true;
  } else if (tag == 'E') {
    if (!gotHead_ || body_.length() != want_) bad_ = true;
    else done_ = true;
  }
}

// pump = what loop() must keep doing while a handler waits (S3Link::update + remoteReply).
static void begin(void (*pump)()) {
  pump_ = pump;
  S3Link::webLineHook = onLine;
}

static bool isS3Path(const String &uri) { return uri == "/s3" || uri.startsWith("/s3/"); }

// Forward the current request to the S3 and send its reply. Call only for isS3Path() URIs.
static void proxy(WebServer &server) {
  const String path = server.uri();
  if (!WebLink::safePath(path)) { server.send(400, "text/plain", "Bad path"); return; }

  lastId_ = LinkFrame::nextSeq(lastId_);
  String q = "@Q,";
  q += lastId_;
  q += ',';
  q += path;
  bool first = true;
  for (int i = 0; i < server.args(); i++) {
    if (server.argName(i) == "plain") continue;
    q += first ? '?' : '&';
    first = false;
    WebLink::urlEncodeAppend(q, server.argName(i));
    q += '=';
    WebLink::urlEncodeAppend(q, server.arg(i));
  }
  if (q.length() + 4 > WEB_MAX_LINE) { server.send(414, "text/plain", "Request too long for the S3 link"); return; }
  WebLink::seal(q);

  waitId_ = lastId_;
  gotHead_ = done_ = bad_ = false;
  code_ = 0; want_ = 0; ctype_ = ""; body_ = "";
  Serial2.write((const uint8_t *)q.c_str(), q.length());

  const uint32_t t0 = millis();
  lastRxMs_ = t0;
  while (!done_ && !bad_) {
    // UI poll cancellation closes its HTTP connection. Stop waiting for a
    // reply nobody will read so the single-threaded server can accept STOP.
    // UART framing and all existing length/time limits remain unchanged.
    if (!server.client().connected()) {
      waitId_ = 0;
      body_ = String();
      return;
    }
    if (pump_) pump_();
    const uint32_t now = millis();
    if (!gotHead_ && now - t0 > 1500) break;            // S3 never answered
    if (gotHead_ && now - lastRxMs_ > 1000) break;       // reply stalled
    if (now - t0 > 12000) break;
    delay(1);
  }
  const bool ok = done_ && !bad_;
  const bool heard = gotHead_;
  waitId_ = 0;

  if (!ok) {
    failCount_++;
    body_ = String();
    Serial.printf("[S3WEB] %s failed: %s (ok %lu, failed %lu)\n", path.c_str(),
                  bad_ ? "corrupted reply" : heard ? "reply stalled" : "no reply from the S3",
                  (unsigned long)okCount_, (unsigned long)failCount_);
    server.sendHeader("Cache-Control", "no-store");
    server.send(504, "text/plain", heard || bad_
        ? "S3 reply over the UART link was incomplete. Try again."
        : "No reply from the S3 over UART. Is the S3 on and running the S3WEB firmware? Wires: S3 GPIO42 -> drive GPIO16, S3 GPIO39 <- drive GPIO17, GND.");
    return;
  }
  okCount_++;
  server.sendHeader("Cache-Control", "no-store");
  server.send(code_, ctype_.c_str(), body_);
  body_ = String();                                      // free the page buffer
}

}  // namespace S3Web
