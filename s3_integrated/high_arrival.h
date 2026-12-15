#pragma once
#include <stdint.h>
#include <math.h>
namespace HighArrival {
constexpr float CAPTURE_MM = 60.0f;
constexpr float RELEASE_LATERAL_MM = 60.0f;
constexpr uint32_t TIME_LIMIT_MS = 20000;
enum class Result { Continue, Captured, Timeout };
struct Tracker {
  uint32_t started = 0;
  uint8_t reorients = 0;
  bool captured = false;
  void begin(uint32_t now) { started = now; reorients = 0; captured = false; }
  Result update(float distance, uint32_t now) {
    if (captured) return Result::Captured;
    if (isfinite(distance) && distance >= 0 && distance <= CAPTURE_MM) {
      captured = true; return Result::Captured;
    }
    return uint32_t(now - started) >= TIME_LIMIT_MS ? Result::Timeout : Result::Continue;
  }
  bool reorient() { if (reorients >= 2) return false; ++reorients; return true; }
};
}
