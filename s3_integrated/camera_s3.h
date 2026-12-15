#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "sscma_local.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <atomic>
#include "i2c1_bus.h"
#include "cube_vision.h"
#include "cube_auto_config.h"

// Shared I2C1 (Wire1) with PCA9685 (0x40); Top Hat keeps Wire/I2C0 on GPIO6/7.
static constexpr int      CAMERA_SDA           = I2C1_SDA;
static constexpr int      CAMERA_SCL           = I2C1_SCL;
static constexpr uint32_t CAMERA_LOOP_DELAY_MS = 40; // ~10-15 FPS (was 300ms / ~2.7 FPS)

static SSCMA cameraAI;
static std::atomic<int> cameraStage{0};
static TaskHandle_t cameraTaskHandle = nullptr;
static char cameraDevName[36] = "";
static char cameraDevId[36]   = "";
extern volatile bool serialQuietLogs;

static void cameraStatusUpdate() {
  static uint32_t last = 0;
  if (millis() - last < 3000) return;
  last = millis();
  if (!serialQuietLogs) {
    Serial.printf("[Camera] stage=%d (0=start 1=I2C 2=SSCMA 3=inference 4=retry 5=OK 6=task-failed)\n", cameraStage.load());
  }
}

// One-shot Serial diagnostic ('cam'): works even when serialQuietLogs == true.
static void cameraPrintDiag() {
  const CubeFrame f = readCubeFrame();
  const CubeAutoConfig cfg = readCubeConfig();
  const uint32_t age = f.at ? (millis() - f.at) : 999999UL;
  const float fps = f.periodMs > 0 ? (1000.0f / f.periodMs) : 0.0f;
  Serial.printf("[CamDiag] stage=%d (%s) name=\"%s\" id=\"%s\" | frame#%lu ok=%d age=%lums period=%ums (~%.1f FPS) perf=%u/%u/%ums\n",
                cameraStage.load(),
                cameraStage.load() == 5 ? "OK" : (cameraStage.load() == 3 ? "INVOKE" : "NOT_READY"),
                cameraDevName, cameraDevId,
                (unsigned long)f.sequence, f.ok ? 1 : 0, (unsigned long)age,
                (unsigned)f.periodMs, fps,
                (unsigned)f.preMs, (unsigned)f.infMs, (unsigned)f.postMs);
  Serial.printf("[CamDiag] cfg: img=%dx%d centerX=%d tol=(align:%d scan:%d) fill=%d%%x%d%% slowW=%d%% minScore=%d push=%dms turnSign=%d tofGrab=%dmm\n",
                cfg.imageW, cfg.imageH, cfg.centerX, cfg.alignTol, cfg.scanTol,
                cfg.fillWidthPct, cfg.fillHeightPct, cfg.slowWidthPct,
                cfg.minScore, cfg.finalPushMs, cfg.turnSign, cfg.tofGrabMm);
  Serial.printf("[CamDiag] detections: valid(class0>=%d)=%u  rawTotal=%u  clsTotal=%u\n",
                cfg.minScore, (unsigned)f.count, (unsigned)f.rawTotal, (unsigned)f.classTotal);
  if (f.rawTotal > 0) {
    Serial.printf("[CamDiag] strongest raw box: class=%d score=%d x=%d y=%d w=%d h=%d (w=%d%% h=%d%%)\n",
                  f.bestRaw.target, f.bestRaw.score, f.bestRaw.x, f.bestRaw.y, f.bestRaw.w, f.bestRaw.h,
                  cfg.imageW > 0 ? (f.bestRaw.w * 100 / cfg.imageW) : 0,
                  cfg.imageH > 0 ? (f.bestRaw.h * 100 / cfg.imageH) : 0);
  }
  for (uint8_t i = 0; i < f.count; ++i) {
    const auto &b = f.boxes[i];
    Serial.printf("  box[%u]: score=%d x=%d y=%d w=%d h=%d\n",
                  (unsigned)i, b.score, b.x, b.y, b.w, b.h);
  }
}

// All Wire1 accesses are guarded by i2c1Lock/i2c1Unlock so PCA9685 can safely share I2C1.
static void cameraTask(void *) {
  if (!serialQuietLogs) Serial.println("[Camera] Task entered; waiting 2s for camera boot");
  vTaskDelay(pdMS_TO_TICKS(2000));
  cameraStage = 1;
  while (!i2c1Begin()) {
    if (!serialQuietLogs) Serial.println("[Camera] Shared I2C1 init failed; retrying");
    vTaskDelay(pdMS_TO_TICKS(3000));
  }
  if (!serialQuietLogs) Serial.println("[Camera] Using shared I2C1 (buffer=512 bytes, mutex-protected)");

  for (;;) {
    cameraStage = 1;
    if (!serialQuietLogs) {
      Serial.printf("[Camera] probing address 0x%02X on SDA=%d SCL=%d\n",
                    (unsigned)I2C_ADDRESS, CAMERA_SDA, CAMERA_SCL);
    }
    uint8_t err = 4;
    if (i2c1Lock(200)) {
      Wire1.beginTransmission(I2C_ADDRESS);
      err = Wire1.endTransmission();
      i2c1Unlock();
    }
    if (!serialQuietLogs) {
      Serial.printf("[Camera] probe=%u (0=ACK; nonzero=I2C communication failed)\n", err);
    }
    if (err == 0) {
      cameraStage = 2;
      if (!serialQuietLogs) Serial.println("[Camera] SSCMA begin ENTER (reading ID/name)");
      uint32_t started = millis();
      bool ready = false;
      if (i2c1Lock(500)) {
        ready = cameraAI.begin(&Wire1, -1, I2C_ADDRESS, 2, I2C1_HZ);
        if (ready) {
          const char *nm = cameraAI.name(true);
          const char *id = cameraAI.ID(true);
          if (nm) strncpy(cameraDevName, nm, sizeof(cameraDevName) - 1);
          if (id) strncpy(cameraDevId, id, sizeof(cameraDevId) - 1);
          // Match SenseCraft preview thresholds (score=25, IoU=15) so scores 40..63 are never dropped after power-cycle!
          const char *cmdScore = "AT+TSCORE=25\r\n";
          const char *cmdIou   = "AT+TIOU=15\r\n";
          cameraAI.write(cmdScore, strlen(cmdScore));
          delay(25);
          cameraAI.fetch([](const char *, size_t) {});
          cameraAI.write(cmdIou, strlen(cmdIou));
          delay(25);
          cameraAI.fetch([](const char *, size_t) {});
        }
        i2c1Unlock();
      }
      if (!serialQuietLogs) {
        Serial.printf("[Camera] SSCMA begin RETURN ok=%d elapsed=%lu ms name=\"%s\"\n",
                      ready, (unsigned long)(millis() - started), cameraDevName);
      }
      if (ready) break;
    }
    cameraStage = 4;
    if (!serialQuietLogs) Serial.println("[Camera] Not ready: check power, common GND, SDA/SCL, address and firmware; retry in 3s");
    vTaskDelay(pdMS_TO_TICKS(3000));
  }

  Serial.printf("[Camera] Ready on I2C1 (SDA=%d SCL=%d 0x%02X) device=\"%s\" loopDelay=%lums. Type 'cam' for diagnostics.\n",
                CAMERA_SDA, CAMERA_SCL, (unsigned)I2C_ADDRESS, cameraDevName, (unsigned long)CAMERA_LOOP_DELAY_MS);

  uint32_t prevCaptureMs = 0;
  for (;;) {
    cameraStage = 3;
    int result = -1;
    const uint32_t captureStarted = millis();
    if (i2c1Lock(500)) {
      result = cameraAI.invoke(1, true, false);
      i2c1Unlock();
    }
    if (result != 0) {
      CubeFrame failed;
      failed.at = captureStarted;
      publishCubeFrame(failed);
      cameraStage = 4;
      if (!serialQuietLogs) Serial.printf("[Camera] invoke failed code=%d; retrying\n", result);
      vTaskDelay(pdMS_TO_TICKS(400));
      continue;
    }
    cameraStage = 5;
    const CubeAutoConfig cfg = readCubeConfig();
    CubeFrame frame;
    frame.at         = captureStarted;
    frame.ok         = true;
    frame.rawTotal   = (uint8_t)min<size_t>(255, cameraAI.boxes().size());
    frame.classTotal = (uint8_t)min<size_t>(255, cameraAI.classes().size());
    frame.preMs      = cameraAI.perf().prepocess;
    frame.infMs      = cameraAI.perf().inference;
    frame.postMs     = cameraAI.perf().postprocess;
    frame.periodMs   = prevCaptureMs ? (uint16_t)min<uint32_t>(65535, captureStarted - prevCaptureMs) : 0;
    prevCaptureMs    = captureStarted;

    for (const auto &b : cameraAI.boxes()) {
      CubeBox raw{(int)b.x, (int)b.y, (int)b.w, (int)b.h, (int)b.score, (int)b.target};
      if (raw.score >= frame.bestRaw.score) frame.bestRaw = raw;
      if (b.target != 0 || (int)b.score < cfg.minScore || b.w == 0 || b.h == 0) continue;
      if (frame.count < 8) frame.boxes[frame.count++] = raw;
      else {
        int weakest = 0;
        for (int i = 1; i < 8; ++i)
          if (frame.boxes[i].score < frame.boxes[weakest].score) weakest = i;
        if (raw.score > frame.boxes[weakest].score) frame.boxes[weakest] = raw;
      }
    }
    publishCubeFrame(frame);

    if (!serialQuietLogs) {
      Serial.printf("[Camera] OK (%u/%u/%ums): valid=%u raw=%u cls=%u\n",
                    (unsigned)frame.preMs, (unsigned)frame.infMs, (unsigned)frame.postMs,
                    (unsigned)frame.count, (unsigned)frame.rawTotal, (unsigned)frame.classTotal);
      for (const auto &box : cameraAI.boxes()) {
        Serial.printf("[Camera] class=%d score=%d x=%d y=%d w=%d h=%d\n",
                      (int)box.target, (int)box.score, (int)box.x,
                      (int)box.y, (int)box.w, (int)box.h);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(CAMERA_LOOP_DELAY_MS));
  }
}

static void cameraBegin() {
  if (cameraTaskHandle != nullptr) return;
  // Pin camera I2C/JSON task to Core 1 so Core 0 is 100% dedicated to WiFi AP & HTTP stack.
  if (xTaskCreatePinnedToCore(cameraTask, "camera", 8192, nullptr, 1, &cameraTaskHandle, 1) != pdPASS) {
    cameraTaskHandle = nullptr;
    cameraStage = 6;
    Serial.println("[Camera] Failed to create task");
  }
}
