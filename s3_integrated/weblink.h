// weblink.h — S3 web pages served through the DRIVE board's Wi-Fi (HTTP carried over the UART link).
// The SAME file is used on both boards (S3: uart_web.h, drive: s3web_drive.h). Keep both copies identical.
//
// Why: the S3's own Wi-Fi AP was slow / invisible. The drive (ESP32-WROOM) already runs the AP, so the
// browser talks only to the drive; every URL starting with /s3 is forwarded to the S3 over the existing
// 115200-baud UART (S3 GPIO42 -> drive GPIO16, S3 GPIO39 <- drive GPIO17, GND).
//
// Frames are one line each and start with '@', so the numeric LinkFrame parser (SP/PK/VV/AR/AC/AX/AK)
// never sees them. HH = XOR of every char before the LAST '*' (2 hex digits); the checksum is always
// the last 3 characters, so the data itself may contain '*' and ','.
//
//   drive -> S3   @Q,<id>,<path>[?k=v&k=v]*HH        keys / values percent-encoded, id 1..65535
//   S3 -> drive   @R,<id>,<code>,<length>,<content-type>*HH
//                 @D,<id>,<data>*HH                  data escaped: '\' -> "\\", LF -> "\n", CR -> "\r"
//                 @E,<id>*HH                         end; the drive checks the byte count
//
// The S3 streams @D frames only while its UART TX buffer is nearly empty, so SP / VV frames are never
// queued behind a big page (at most ~70 ms extra delay; the drive's SP timeout is 300 ms).
#pragma once
#include <Arduino.h>
#include "linkframe.h"

#define WEB_MAX_LINE  640   // longest accepted '@' line, without "\n"
#define WEB_CHUNK_RAW 192   // raw body bytes per @D frame (escaped worst case 384 + header < WEB_MAX_LINE)

namespace WebLink {

// Same behaviour as LinkFrame::LineReader, with room for '@' frames.
struct LineReader {
  char buf[WEB_MAX_LINE + 1];
  size_t len = 0;
  bool overflow = false;
  bool ready = false;

  int feed(char c) {
    if (ready) { len = 0; ready = false; }
    if (c == '\r') return 0;
    if (c == '\n') {
      if (overflow) { overflow = false; len = 0; return -1; }
      if (len == 0) return 0;
      buf[len] = 0;
      ready = true;
      return 1;
    }
    if (overflow) return 0;
    if (len < WEB_MAX_LINE) buf[len++] = c;
    else overflow = true;
    return 0;
  }
};

// Appends "*HH\n" to a frame that holds everything before the '*'.
inline void seal(String &s) {
  char t[6];
  snprintf(t, sizeof(t), "*%02X\n", LinkFrame::xorSum(s.c_str(), s.length()));
  s += t;
}

// Checks an '@' line's trailing "*HH". Returns the payload length (without "*HH"), or -1 if bad.
inline int check(const char *line, size_t len) {
  if (!line || len < 6 || line[0] != '@' || line[len - 3] != '*') return -1;
  const int hi = LinkFrame::hexDigit(line[len - 2]), lo = LinkFrame::hexDigit(line[len - 1]);
  if (hi < 0 || lo < 0 || (uint8_t)(hi * 16 + lo) != LinkFrame::xorSum(line, len - 3)) return -1;
  return (int)len - 3;
}

inline void escapeAppend(String &out, const char *p, size_t n) {
  for (size_t i = 0; i < n; i++) {
    const char c = p[i];
    if (c == '\\')      out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else                out += c;
  }
}

// Returns false on a broken escape sequence.
inline bool unescapeAppend(String &out, const char *p, size_t n) {
  for (size_t i = 0; i < n; i++) {
    char c = p[i];
    if (c == '\\') {
      if (++i >= n) return false;
      c = p[i] == 'n' ? '\n' : p[i] == 'r' ? '\r' : p[i] == '\\' ? '\\' : 0;
      if (!c) return false;
    }
    out += c;
  }
  return true;
}

inline void urlEncodeAppend(String &out, const String &s) {
  static const char hex[] = "0123456789ABCDEF";
  for (size_t i = 0; i < s.length(); i++) {
    const uint8_t c = (uint8_t)s[i];
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') out += (char)c;
    else { out += '%'; out += hex[c >> 4]; out += hex[c & 15]; }
  }
}

inline String urlDecode(const char *p, size_t n) {
  String out;
  out.reserve(n);
  for (size_t i = 0; i < n; i++) {
    if (p[i] == '+') { out += ' '; continue; }
    if (p[i] == '%' && i + 2 < n) {
      const int hi = LinkFrame::hexDigit(p[i + 1]), lo = LinkFrame::hexDigit(p[i + 2]);
      if (hi >= 0 && lo >= 0) { out += (char)(hi * 16 + lo); i += 2; continue; }
    }
    out += p[i];
  }
  return out;
}

// Paths are forwarded verbatim: only plain URL characters are allowed.
inline bool safePath(const String &p) {
  if (!p.length() || p[0] != '/' || p.length() > 96) return false;
  for (size_t i = 0; i < p.length(); i++) {
    const char c = p[i];
    if (!(isalnum((uint8_t)c) || c == '/' || c == '_' || c == '-' || c == '.')) return false;
  }
  return true;
}

}  // namespace WebLink
