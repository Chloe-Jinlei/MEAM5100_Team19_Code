// linkframe.h — frame format of the S3 <-> drive ESP32 (WROOM) UART link.
// The SAME file is used on both boards (S3: drivelink.h, drive ESP32: s3link_drive.h).
// Keep both copies identical. Plain C++, no Arduino calls, so it can be tested on a PC.
//
// One frame = one line of ASCII:   TAG,<n1>,<n2>,...*HH\n
//   TAG  = 2 upper-case letters (SP, PK, VV, AR, AC, AX, AK)
//   n    = unsigned decimal numbers, 1..10 digits, each <= 4294967295, 1..LINK_MAX_FIELDS of them
//   HH   = XOR of every character BEFORE the '*', 2 hex digits (upper case when sent, either case accepted)
//   "\r" is ignored. A line that is too long, has a bad checksum or a bad number is dropped whole.
//   Example: SP,17,100,1*29
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define LINK_MAX_LINE   48   // longest accepted line, without "\n"
#define LINK_MAX_FIELDS 6   // WP18-VIVE: 4 -> 6 for the VV frame (5 numbers)

namespace LinkFrame {

inline uint8_t xorSum(const char *s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
  return c;
}

inline int hexDigit(char h) {
  if (h >= '0' && h <= '9') return h - '0';
  if (h >= 'A' && h <= 'F') return h - 'A' + 10;
  if (h >= 'a' && h <= 'f') return h - 'a' + 10;
  return -1;
}

// Writes "TAG,v0,v1,...*HH\n" into out. Returns its length, or 0 if it does not fit.
inline size_t build(char *out, size_t cap, const char *tag, const uint32_t *v, int n) {
  if (!out || cap < 8 || !tag || n < 1 || n > LINK_MAX_FIELDS) return 0;
  int len = snprintf(out, cap, "%.2s", tag);
  for (int i = 0; i < n && len > 0 && (size_t)len < cap; i++)
    len += snprintf(out + len, cap - len, ",%lu", (unsigned long)v[i]);
  if (len <= 0 || (size_t)len + 4 >= cap) return 0;          // room for "*HH\n" + NUL
  uint8_t sum = xorSum(out, (size_t)len);
  len += snprintf(out + len, cap - len, "*%02X\n", sum);
  return (size_t)len;
}

// Parses one line (without "\n"). On success copies the 2-letter tag into tag[0..2] (NUL ended),
// the numbers into v[0..], and returns how many numbers there were. Returns -1 if the line is bad.
inline int parse(const char *line, size_t len, char tag[3], uint32_t *v, int maxFields) {
  if (!line || len < 7 || len > LINK_MAX_LINE) return -1;     // shortest: "AB,1*HH"
  if (line[0] < 'A' || line[0] > 'Z' || line[1] < 'A' || line[1] > 'Z' || line[2] != ',') return -1;
  const char *star = (const char *)memchr(line, '*', len);
  if (!star || (size_t)(line + len - star) != 3) return -1;
  int hi = hexDigit(star[1]), lo = hexDigit(star[2]);
  if (hi < 0 || lo < 0 || (uint8_t)(hi * 16 + lo) != xorSum(line, (size_t)(star - line))) return -1;

  int n = 0;
  const char *p = line + 3;
  while (p < star) {
    if (n >= maxFields) return -1;
    uint64_t x = 0;
    int digits = 0;
    while (p < star && *p != ',') {
      if (*p < '0' || *p > '9' || ++digits > 10) return -1;
      x = x * 10 + (uint64_t)(*p - '0');
      p++;
    }
    if (digits == 0 || x > 0xFFFFFFFFull) return -1;
    v[n++] = (uint32_t)x;
    if (p < star) {                    // skip the ',' ; a ',' right before '*' is an empty field
      p++;
      if (p == star) return -1;
    }
  }
  if (n == 0) return -1;
  tag[0] = line[0]; tag[1] = line[1]; tag[2] = 0;
  return n;
}

// Collects characters into lines.
//   feed() returns  1 = a line is ready in buf / len (use it before the next feed)
//                   0 = nothing yet
//                  -1 = a line ended but was too long: dropped whole
struct LineReader {
  char buf[LINK_MAX_LINE + 1];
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
    if (len < LINK_MAX_LINE) buf[len++] = c;
    else overflow = true;
    return 0;
  }
};

// 16-bit sequence numbers 1..65535 (0 = "none yet"); next after 65535 is 1.
inline uint16_t nextSeq(uint16_t s) { return s >= 65535 ? 1 : (uint16_t)(s + 1); }

}  // namespace LinkFrame
