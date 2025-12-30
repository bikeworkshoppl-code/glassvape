#pragma once

#include <Arduino.h>

enum class NeoPixelMode : uint8_t {
  Off,
  PreheatRed,
  SoakToFirstPullRuby,
  SessionGreen
};

void neoPixelBegin();
void neoPixelSetMode(NeoPixelMode mode);
void neoPixelUpdate(uint32_t nowMs,
                    float preheatProgress = 0.0f,
                    uint32_t pulldogRemainingMs = 0,
                    bool pullDetected = false,
                    float flowNorm = 0.0f,
                    bool inSession = false,
                    bool inPreheat = false);
void neoPixelPowerOffImmediate();
void neoPixelFlashWarm(uint32_t durationMs = 250);
// BikeWorkshop - VLAPS ver. b@ta 1.01
