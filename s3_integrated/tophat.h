// tophat.h — Top Hat I2C module for the ESP32-S3 (MEAM 5100 final project)
//
// Protocol (from Recitation 11, Top Hat @ 0x28, 40 kHz):
//   every 500 ms:  write 1 byte  = number of WiFi packets received in that window
//                  read  1 byte  = current stamina (SP), 0..100
//
// Rules this module covers:
//   R3 / R32  report packet count and read SP at 2 Hz over I2C
//   R4 / R33  SP == 0 -> robot must not move (Top Hat runs the 15 s bench timer
//             and restores SP itself, so we just obey whatever it reports)
//   Fail-safe: if no good reply from the Top Hat for TOPHAT_TIMEOUT_MS,
//             motors are also disabled.

#pragma once
#include <Arduino.h>

#define TOPHAT_ADDR        0x28
#define TOPHAT_I2C_HZ      40000
#define TOPHAT_PERIOD_MS   500    // 2 Hz
#define TOPHAT_TIMEOUT_MS  1200   // > 2 missed replies -> stop motors

// Call once in setup(). Uses the Wire (I2C0) controller.
void tophatBegin(int sdaPin, int sclPin);

// Call every loop(); non-blocking except for the I2C exchange every 500 ms.
void tophatUpdate();

// Call once for every WiFi packet the robot RECEIVES (safe from any task,
// e.g. inside a UDP / web-server / ESP-NOW receive callback).
void tophatCountPacket();

// Add n packets at once (e.g. the packets the drive ESP32 received, reported over UART).
void tophatCountPackets(uint32_t n);

// Latest stamina from the Top Hat (100 at boot until the first reply).
uint8_t tophatSP();

// true  = Top Hat alive and SP > 0 -> motors may run
// false = benched (SP == 0) or Top Hat not answering -> motors must stop
bool tophatMotorsAllowed();

// true if the last I2C exchange succeeded
bool tophatLinkOK();
