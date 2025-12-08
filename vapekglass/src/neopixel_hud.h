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
void neoPixelUpdate(uint32_t nowMs, float preheatProgress = 0.0f);
void neoPixelPowerOffImmediate();
void neoPixelFlashWarm(uint32_t durationMs = 250);
