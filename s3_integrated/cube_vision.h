#pragma once
#include <Arduino.h>

// Camera-task publishes a bounded copy; loop never reads SSCMA's std::vectors directly.
struct CubeBox {
  int x = 0, y = 0, w = 0, h = 0, score = 0, target = 0;
};

struct CubeFrame {
  uint32_t sequence   = 0;
  uint32_t at         = 0;
  bool     ok         = false;
  uint8_t  count      = 0;     // boxes passing class==0 && score>=minScore
  uint8_t  rawTotal   = 0;     // total raw boxes returned by SSCMA (any class / score)
  uint8_t  classTotal = 0;     // classification outputs (if a classification model is loaded)
  uint16_t preMs      = 0;     // SSCMA preprocess time (ms)
  uint16_t infMs      = 0;     // SSCMA NPU inference time (ms)
  uint16_t postMs     = 0;     // SSCMA postprocess time (ms)
  uint16_t periodMs   = 0;     // measured end-to-end camera task cycle (ms)
  CubeBox  bestRaw;            // highest-score raw box (even if below minScore, for diagnostics)
  CubeBox  boxes[8];
};

static portMUX_TYPE cubeVisionMux = portMUX_INITIALIZER_UNLOCKED;
static CubeFrame cubeFrame;

// Ring of the most recent frames so the /cam recorder can fetch EVERY frame
// (GET /cam/log?since=SEQ) even when the browser polls slower than the camera runs.
static constexpr uint8_t CUBE_RING_LEN = 32;
static CubeFrame cubeRing[CUBE_RING_LEN];

static inline void publishCubeFrame(CubeFrame frame) {
  portENTER_CRITICAL(&cubeVisionMux);
  frame.sequence = cubeFrame.sequence + 1;
  cubeFrame = frame;
  cubeRing[frame.sequence % CUBE_RING_LEN] = frame;
  portEXIT_CRITICAL(&cubeVisionMux);
}

// Copies frames with sequence > since (oldest first) into out[]; returns how many.
// since == 0 or since > latest (S3 rebooted) -> only the latest frame.
static inline uint8_t readCubeFramesSince(uint32_t since, CubeFrame *out, uint8_t maxOut, uint32_t &latest) {
  uint8_t n = 0;
  portENTER_CRITICAL(&cubeVisionMux);
  latest = cubeFrame.sequence;
  if (latest > 0 && since != latest && maxOut > 0) {
    uint32_t first = (since == 0 || since > latest) ? latest : since + 1;
    const uint32_t window = maxOut < CUBE_RING_LEN ? maxOut : CUBE_RING_LEN;
    if (latest - first + 1 > window) first = latest - window + 1;
    for (uint32_t s = first; s <= latest; ++s) out[n++] = cubeRing[s % CUBE_RING_LEN];
  }
  portEXIT_CRITICAL(&cubeVisionMux);
  return n;
}

static inline CubeFrame readCubeFrame() {
  portENTER_CRITICAL(&cubeVisionMux);
  CubeFrame copy = cubeFrame;
  portEXIT_CRITICAL(&cubeVisionMux);
  return copy;
}
