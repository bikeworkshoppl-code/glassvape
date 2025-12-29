#include "neopixel_hud.h"

#include <Adafruit_NeoPixel.h>
#include <math.h>

constexpr uint8_t NEOPIXEL_PIN      = 33;
constexpr uint8_t NEOPIXEL_PWR_PIN  = 34;
constexpr uint8_t NEOPIXEL_COUNT    = 1;
constexpr uint8_t RUBY_R = 224;
constexpr uint8_t RUBY_G = 0;   // podbij do 5, jeśli diody są za ciemne
constexpr uint8_t RUBY_B = 35;

static Adafruit_NeoPixel neo(NEOPIXEL_COUNT, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
static NeoPixelMode currentMode = NeoPixelMode::Off;
static uint32_t modeStartMs     = 0;
static bool powerOn             = false;
static bool offShown            = true;
static uint32_t flashUntilMs    = 0;

static void ensurePowerOn() {
  if (powerOn) return;
  pinMode(NEOPIXEL_PWR_PIN, OUTPUT);
  digitalWrite(NEOPIXEL_PWR_PIN, HIGH);
  uint32_t t0 = millis();
  while ((millis() - t0) < 3UL) {
    yield(); // krótka, nieblokująca stabilizacja zasilania
  }
  neo.begin();
  powerOn  = true;
  offShown = false;
}

void neoPixelPowerOffImmediate() {
  if (!powerOn) return;
  neo.clear();
  neo.show();
  digitalWrite(NEOPIXEL_PWR_PIN, LOW);
  powerOn  = false;
  offShown = true;
  flashUntilMs = 0;
}

void neoPixelFlashWarm(uint32_t durationMs) {
  ensurePowerOn();
  modeStartMs = millis();
  flashUntilMs = modeStartMs + durationMs;
}

static uint8_t cosineWave(uint32_t nowMs, uint32_t periodMs, uint8_t maxBrightness) {
  if (periodMs == 0) return maxBrightness;
  float phase = fmodf((float)(nowMs - modeStartMs) / (float)periodMs, 1.0f);
  float norm  = 0.5f * (1.0f + cosf(PI * phase)); // 1..0 (jak w t.txt, jednokrotne gaśnięcie)
  float br    = norm * (float)maxBrightness;
  if (br < 0.0f) br = 0.0f;
  if (br > 255.0f) br = 255.0f;
  return (uint8_t)roundf(br);
}

static void showColor(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness) {
  if (!powerOn) return;
  neo.setBrightness(brightness);
  neo.setPixelColor(0, neo.Color(r, g, b));
  neo.show();
  offShown = (brightness == 0);
}

void neoPixelBegin() {
  ensurePowerOn();
  neo.clear();
  neo.show();
  currentMode = NeoPixelMode::Off;
  modeStartMs = millis();
  offShown    = true;
}

void neoPixelSetMode(NeoPixelMode mode) {
  if (mode == currentMode) return;
  currentMode = mode;
  modeStartMs = millis();

  if (mode == NeoPixelMode::Off) {
    if (powerOn) {
      neo.clear();
      neo.show();
      offShown = true;
    }
    return;
  }

  ensurePowerOn();
}

void neoPixelUpdate(uint32_t nowMs, float preheatProgress) {
  if (flashUntilMs != 0) {
    if (nowMs < flashUntilMs) {
      uint32_t periodMs = flashUntilMs - modeStartMs;
      uint8_t br = cosineWave(nowMs, periodMs, 180); // głębszy, niepełny błysk
      // Flash w rubinowym odcieniu (224,0,35)
      showColor(RUBY_R, RUBY_G, RUBY_B, br);
      return;
    } else {
      flashUntilMs = 0;
      // po błysku kontynuuj normalną logikę
    }
  }

  switch (currentMode) {
    case NeoPixelMode::Off: {
      if (powerOn && !offShown) {
        neo.clear();
        neo.show();
        offShown = true;
      }
      return;
    }
    case NeoPixelMode::PreheatRed: {
      ensurePowerOn();
      if (preheatProgress < 0.0f) preheatProgress = 0.0f;
      if (preheatProgress > 1.0f) preheatProgress = 1.0f;
      // Mapujemy postęp (0.0-1.0) bezpośrednio na jasność (0-255)
      // Używamy liniowego mapowania — im bliżej 1.0 tym jaśniej.
      uint8_t brightness = (uint8_t)roundf(preheatProgress * 255.0f);
      // Eliminujemy migotanie przy bardzo małych wartościach
      if (brightness < 5 && preheatProgress > 0.01f) brightness = 5;
      showColor(255, 0, 0, brightness);
      return;
    }
    case NeoPixelMode::SoakToFirstPullRuby: {
      ensurePowerOn();
      // Głęboki rubin (224,0,35) – pełna jasność w sesji
      showColor(RUBY_R, RUBY_G, RUBY_B, 255);
      return;
    }
    case NeoPixelMode::SessionGreen: {
      ensurePowerOn();
      // Sesja na pełnej jasności
      showColor(0, 255, 0, 255);
      return;
    }
  }
}
