// i2c1_bus.h — Shared Wire1 (I2C1: SDA GPIO17, SCL GPIO18) bus manager for ESP32-S3
//
// Shared by:
//   - PCA9685 16-channel servo driver at 0x40 (called from loop() / web handlers)
//   - Grove Vision AI V2 camera at 0x62       (called from FreeRTOS cameraTask)
//
// Rules:
//   1. Call i2c1Begin() once in setup() BEFORE starting cameraTask or pcaBegin().
//      It configures Wire1.setBufferSize(512) before Wire1.begin() so SSCMA JSON
//      replies are never truncated.
//   2. Every access to Wire1 must be wrapped in i2c1Lock() / i2c1Unlock().
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

static constexpr int      I2C1_SDA      = 17;
static constexpr int      I2C1_SCL      = 18;
static constexpr uint32_t I2C1_HZ       = 100000;
static constexpr size_t   I2C1_BUF_SIZE = 512;

static SemaphoreHandle_t i2c1Mutex = nullptr;
static bool              i2c1Ready = false;

static inline bool i2c1Lock(uint32_t timeoutMs = 100) {
  if (!i2c1Mutex) return false;
  return xSemaphoreTakeRecursive(i2c1Mutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

static inline void i2c1Unlock() {
  if (i2c1Mutex) xSemaphoreGiveRecursive(i2c1Mutex);
}

static inline bool i2c1ReinitLocked() {
  Wire1.end();
  if (Wire1.setBufferSize(I2C1_BUF_SIZE) != I2C1_BUF_SIZE) {
    Serial.println("[I2C1] Failed to set 512-byte buffer");
    i2c1Ready = false;
    return false;
  }
  if (!Wire1.begin(I2C1_SDA, I2C1_SCL, I2C1_HZ)) {
    Serial.println("[I2C1] Wire1.begin failed");
    i2c1Ready = false;
    return false;
  }
  Wire1.setTimeOut(50);
  Wire1.setTimeout(100);
  i2c1Ready = true;
  return true;
}

static inline bool i2c1Begin() {
  if (!i2c1Mutex) {
    i2c1Mutex = xSemaphoreCreateRecursiveMutex();
    if (!i2c1Mutex) return false;
  }
  if (!i2c1Lock(500)) return false;
  if (i2c1Ready) {
    i2c1Unlock();
    return true;
  }
  if (Wire1.setBufferSize(I2C1_BUF_SIZE) != I2C1_BUF_SIZE) {
    Serial.println("[I2C1] Cannot configure I2C1 buffer to 512 bytes");
    i2c1Unlock();
    return false;
  }
  if (!Wire1.begin(I2C1_SDA, I2C1_SCL, I2C1_HZ)) {
    Serial.println("[I2C1] Wire1.begin failed");
    i2c1Unlock();
    return false;
  }
  Wire1.setTimeOut(50);
  Wire1.setTimeout(100);
  i2c1Ready = true;
  i2c1Unlock();
  Serial.printf("[I2C1] Shared Wire1 ready: SDA=GPIO%d SCL=GPIO%d %lu Hz buf=%u\n",
                I2C1_SDA, I2C1_SCL, (unsigned long)I2C1_HZ, (unsigned)I2C1_BUF_SIZE);
  return true;
}
