// uart_web.h — [S3WEB] stands in for WebServer on the S3. The S3 has NO Wi-Fi any more: the drive board's
// AP serves every /s3/... URL and forwards it here over the UART link (frame format in weblink.h).
// The handlers keep the WebServer calls they already use: on(), onNotFound(), arg(), hasArg(),
// send(), sendHeader(). The reply is streamed back a chunk at a time from handleClient(), only while the
// UART TX buffer is nearly empty, so SP / VV frames to the drive are never stuck behind a page.
#pragma once
#include <Arduino.h>
#include "weblink.h"

#define UARTWEB_MAX_ROUTES 32   // [HPATROL 12-08] was 24 = exactly full (a 25th route was silently dropped)
#define UARTWEB_MAX_ARGS   24
#define UARTWEB_TXBUF      1024   // Serial1 TX buffer, set in driveLinkBegin()
#define UARTWEB_TX_FREE    640    // send the next @D frame only with this much TX buffer free

class UartWebServer {
public:
  typedef void (*Handler)();

  void on(const char *path, Handler h) {
    if (nRoutes_ < UARTWEB_MAX_ROUTES) { routes_[nRoutes_].path = path; routes_[nRoutes_].fn = h; nRoutes_++; }
  }
  void onNotFound(Handler h) { notFound_ = h; }
  void begin() {}

  const String &uri() const { return path_; }
  int args() const { return nArgs_; }
  bool hasArg(const String &k) const { return find_(k) >= 0; }
  String arg(const String &k) const { const int i = find_(k); return i >= 0 ? val_[i] : String(); }

  void sendHeader(const String &, const String &, bool = false) {}
  void send(int code, const char *type, const String &body) { queue_(code, type, body.c_str(), body.length()); }
  void send(int code, const char *type, const char *body) { queue_(code, type, body, strlen(body)); }
  void send(int code, const char *type, const __FlashStringHelper *body) { send(code, type, reinterpret_cast<const char *>(body)); }
  void send(int code) { queue_(code, "text/plain", "", 0); }

  uint32_t requests() const { return requests_; }

  // Called by the drive-link UART reader for every line that starts with '@'.
  void onLine(const char *line, size_t len) {
    const int n = WebLink::check(line, len);
    if (n < 0 || n < 6 || line[1] != 'Q' || line[2] != ',') return;
    char *p;
    const unsigned long id = strtoul(line + 3, &p, 10);
    if (!id || id > 65535 || *p != ',') return;
    const char *s = p + 1, *stop = line + n;
    const char *qm = (const char *)memchr(s, '?', (size_t)(stop - s));
    const char *pathEnd = qm ? qm : stop;

    txActive_ = false;                       // the drive gave up on any older reply
    txBody_ = String();
    reqId_ = (uint16_t)id;
    path_ = "";
    path_.concat(s, (unsigned int)(pathEnd - s));
    while (path_.length() > 1 && path_.endsWith("/")) path_.remove(path_.length() - 1);
    nArgs_ = 0;
    if (qm) {
      const char *a = qm + 1;
      while (a < stop && nArgs_ < UARTWEB_MAX_ARGS) {
        const char *amp = (const char *)memchr(a, '&', (size_t)(stop - a));
        const char *e = amp ? amp : stop;
        const char *eq = (const char *)memchr(a, '=', (size_t)(e - a));
        if (e > a) {
          key_[nArgs_] = WebLink::urlDecode(a, (size_t)((eq ? eq : e) - a));
          val_[nArgs_] = eq ? WebLink::urlDecode(eq + 1, (size_t)(e - eq - 1)) : String();
          nArgs_++;
        }
        a = e + 1;
      }
    }
    reqReady_ = true;
  }

  // Call every loop(): runs a received request, then streams its reply.
  void handleClient() {
    if (reqReady_) {
      reqReady_ = false;
      requests_++;
      replied_ = false;
      Handler h = notFound_;
      for (int i = 0; i < nRoutes_; i++) if (path_ == routes_[i].path) { h = routes_[i].fn; break; }
      if (h) h();
      if (!replied_) queue_(404, "text/plain", "not found", 9);
    }
    while (txActive_ && Serial1.availableForWrite() >= UARTWEB_TX_FREE) {
      String f;
      f.reserve(WEB_CHUNK_RAW * 2 + 24);
      f = "@";
      if (txStage_ == 0) {
        f += "R,"; f += reqId_; f += ','; f += txCode_; f += ','; f += txBody_.length(); f += ','; f += txType_;
        txStage_ = 1;
      } else if (txOff_ < txBody_.length()) {
        const size_t k = min((size_t)WEB_CHUNK_RAW, (size_t)(txBody_.length() - txOff_));
        f += "D,"; f += reqId_; f += ',';
        WebLink::escapeAppend(f, txBody_.c_str() + txOff_, k);
        txOff_ += k;
      } else {
        f += "E,"; f += reqId_;
        txActive_ = false;
      }
      WebLink::seal(f);
      Serial1.write((const uint8_t *)f.c_str(), f.length());
      if (!txActive_) txBody_ = String();      // done: free the page copy
    }
  }

private:
  struct Route { const char *path; Handler fn; };
  Route routes_[UARTWEB_MAX_ROUTES];
  int nRoutes_ = 0;
  Handler notFound_ = nullptr;

  uint16_t reqId_ = 0;
  bool reqReady_ = false, replied_ = false;
  String path_;
  String key_[UARTWEB_MAX_ARGS], val_[UARTWEB_MAX_ARGS];
  int nArgs_ = 0;
  uint32_t requests_ = 0;

  bool txActive_ = false;
  uint8_t txStage_ = 0;
  int txCode_ = 200;
  String txType_, txBody_;
  size_t txOff_ = 0;

  int find_(const String &k) const {
    for (int i = 0; i < nArgs_; i++) if (key_[i] == k) return i;
    return -1;
  }

  void queue_(int code, const char *type, const char *body, size_t len) {
    if (replied_) return;                      // only the first send() of a handler counts
    replied_ = true;
    txCode_ = code;
    txType_ = type ? type : "text/plain";
    txBody_ = String();
    txBody_.concat(body, (unsigned int)len);
    txOff_ = 0;
    txStage_ = 0;
    txActive_ = true;
  }
};
