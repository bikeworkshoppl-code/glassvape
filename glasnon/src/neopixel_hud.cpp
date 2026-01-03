#include "neopixel_hud.h"

#include <Adafruit_NeoPixel.h>
#include <math.h>
#include "app_constants.h"

constexpr uint8_t NEOPIXEL_PIN      = 33;
constexpr uint8_t NEOPIXEL_PWR_PIN  = 34;
constexpr uint8_t NEOPIXEL_COUNT    = 1;
constexpr uint8_t RUBY_R = 224;
constexpr uint8_t RUBY_G = 0;   // podbij do 5, jeśli diody są za ciemne
constexpr uint8_t RUBY_B = 35;
constexpr uint8_t BASE_R = 205; // kremowo-mleczny zieleń (A)
constexpr uint8_t BASE_G = 226;
constexpr uint8_t BASE_B = 198;
constexpr uint8_t MAX_BR = 200;

static Adafruit_NeoPixel neo(NEOPIXEL_COUNT, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);
static NeoPixelMode currentMode = NeoPixelMode::Off;
static uint32_t modeStartMs     = 0;
static bool powerOn             = false;
static bool offShown            = true;
static uint32_t flashUntilMs    = 0;
static float preheatEma         = NAN;
static bool prevUiPull          = false;
static float lastFlowNorm       = 0.0f;
static uint32_t sparkNextMs     = 0;
static uint32_t sparkStartMs    = 0;
static uint32_t sparkEndMs      = 0;
static uint32_t sessionTransStartMs = 0;
static uint32_t sessionTransEndMs   = 0;
static uint8_t transFromR = 0;
static uint8_t transFromG = 0;
static uint8_t transFromB = 0;
static inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static inline bool uiPullFromFlow(float flowNorm, bool pullDetected) {
  if (isfinite(flowNorm)) {
    return flowNorm >= FLOW_DETECT_THRESHOLD;
  }
  return pullDetected;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

static void blendColor(uint8_t r1, uint8_t g1, uint8_t b1,
                       uint8_t r2, uint8_t g2, uint8_t b2,
                       float t, uint8_t &rOut, uint8_t &gOut, uint8_t &bOut) {
  t = clampf(t, 0.0f, 1.0f);
  rOut = (uint8_t)roundf((1.0f - t) * r1 + t * r2);
  gOut = (uint8_t)roundf((1.0f - t) * g1 + t * g2);
  bOut = (uint8_t)roundf((1.0f - t) * b1 + t * b2);
}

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
  uint8_t br = brightness;
  if (br > MAX_BR) br = MAX_BR;
  neo.setBrightness(br);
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
  preheatEma  = NAN;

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

void neoPixelUpdate(uint32_t nowMs,
                    float preheatProgress,
                    uint32_t pulldogRemainingMs,
                    bool pullDetected,
                    float flowNorm,
                    bool inSession,
                    bool inPreheat) {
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

  float flow = clampf(flowNorm, 0.0f, 1.0f);
  bool uiPullDetected = uiPullFromFlow(flowNorm, pullDetected);
  if (uiPullDetected) {
    lastFlowNorm = flow;
  }

  bool sessionActive = inSession && uiPullDetected;
  bool preheatActive = inPreheat && uiPullDetected;
  static float pullWhiteBlend = 0.0f;
  static uint32_t pullBlendLastMs = 0;
  uint32_t dtMs = (pullBlendLastMs == 0) ? 0 : (nowMs - pullBlendLastMs);
  pullBlendLastMs = nowMs;
  if (!inSession) {
    pullWhiteBlend = 0.0f;
  } else {
    constexpr uint32_t PULL_FADE_IN_MS = 150;
    constexpr uint32_t PULL_FADE_OUT_MS = 500;
    if (sessionActive) {
      float step = (PULL_FADE_IN_MS > 0) ? ((float)dtMs / (float)PULL_FADE_IN_MS) : 1.0f;
      pullWhiteBlend = clampf(pullWhiteBlend + step, 0.0f, 1.0f);
    } else {
      float step = (PULL_FADE_OUT_MS > 0) ? ((float)dtMs / (float)PULL_FADE_OUT_MS) : 1.0f;
      pullWhiteBlend = clampf(pullWhiteBlend - step, 0.0f, 1.0f);
    }
  }
  // Start pulla w sesji: szybkie przejście do bazy z delikatnym rubinowym błyskiem
  if (sessionActive && uiPullDetected && !prevUiPull) {
    sessionTransStartMs = nowMs;
    sessionTransEndMs   = nowMs + 120UL;
    sparkNextMs = nowMs; // natychmiastowa iskra po wykryciu
    if (currentMode == NeoPixelMode::SessionGreen) {
      transFromR = 0; transFromG = 255; transFromB = 0;
    } else if (currentMode == NeoPixelMode::SoakToFirstPullRuby) {
      transFromR = RUBY_R; transFromG = RUBY_G; transFromB = RUBY_B;
    } else {
      transFromR = 255; transFromG = 0; transFromB = 0;
    }
  }
  prevUiPull = uiPullDetected;

  // PREHEAT + pull -> alarm (czerwono-białe strobe)
  if (preheatActive) {
    ensurePowerOn();
    bool white = ((nowMs / 200UL) % 2UL) == 0UL; // 200 ms na kolor
    if (white) {
      showColor(255, 255, 255, MAX_BR);
    } else {
      showColor(255, 0, 0, MAX_BR);
    }
    return;
  }

  // SESSION + pull -> fanfare (baza + rubinowe iskry)
  if (sessionActive) {
    ensurePowerOn();
    float flowUse = clampf(lastFlowNorm, 0.0f, 1.0f);

    // baza + szybkie przejście na start
    uint8_t baseR = BASE_R;
    uint8_t baseG = BASE_G;
    uint8_t baseB = BASE_B;
    if (sessionTransEndMs != 0 && nowMs < sessionTransEndMs) {
      float t = (float)(nowMs - sessionTransStartMs) / (float)(sessionTransEndMs - sessionTransStartMs);
      blendColor(transFromR, transFromG, transFromB, BASE_R, BASE_G, BASE_B, t, baseR, baseG, baseB);
      float flash = 1.0f - t;
      uint8_t tmpR, tmpG, tmpB;
      blendColor(baseR, baseG, baseB, RUBY_R, RUBY_G, RUBY_B, flash * 0.35f, tmpR, tmpG, tmpB);
      baseR = tmpR; baseG = tmpG; baseB = tmpB;
    } else if (sessionTransEndMs != 0) {
      sessionTransEndMs = 0;
    }

    // iskry: 1..16 Hz, krótsze przy większym flow
    float hz = 1.0f + 15.0f * flowUse;
    uint32_t basePeriodMs = (uint32_t)roundf(1000.0f / hz);
    if (basePeriodMs < 40UL) basePeriodMs = 40UL;
    if (sparkNextMs == 0 || nowMs >= sparkNextMs) {
      uint32_t jitter = basePeriodMs / 2UL;
      uint32_t nextMs = basePeriodMs;
      if (jitter > 0) {
        nextMs = basePeriodMs - (jitter / 2UL) + (uint32_t)random(0, jitter + 1);
      }
      sparkStartMs = nowMs;
      uint32_t sparkDurMs = (uint32_t)roundf(120.0f - 80.0f * flowUse);
      if (sparkDurMs < 40UL) sparkDurMs = 40UL;
      sparkEndMs = nowMs + sparkDurMs;
      sparkNextMs = nowMs + nextMs;
    }

    float sparkAlpha = 0.0f;
    if (nowMs >= sparkStartMs && nowMs < sparkEndMs) {
      float t = (float)(nowMs - sparkStartMs) / (float)(sparkEndMs - sparkStartMs);
      float wave = sinf(PI * t); // szybki peak
      float intensity = 0.35f + 0.65f * flowUse;
      sparkAlpha = wave * intensity;
    }

    uint8_t baseWR = baseR;
    uint8_t baseWG = baseG;
    uint8_t baseWB = baseB;
    if (pullWhiteBlend > 0.0f) {
      blendColor(baseWR, baseWG, baseWB, 255, 255, 255, pullWhiteBlend, baseWR, baseWG, baseWB);
    }

    uint8_t outR = baseWR;
    uint8_t outG = baseWG;
    uint8_t outB = baseWB;
    if (sparkAlpha > 0.001f) {
      blendColor(baseWR, baseWG, baseWB, RUBY_R, RUBY_G, RUBY_B, sparkAlpha, outR, outG, outB);
    }
    showColor(outR, outG, outB, MAX_BR);
    return;
  }

  // Ostrzeżenie pulldoga: ostatnie 4 s – płynne pulsowanie rubinowe
  if (pulldogRemainingMs > 0 && pulldogRemainingMs <= 4000UL) {
    ensurePowerOn();
    constexpr uint32_t PERIOD_MS = 600; // ~1.6 Hz, łagodne pulsowanie
    float phase = fmodf((float)nowMs / (float)PERIOD_MS, 1.0f);
    float wave  = 0.5f * (1.0f + sinf(2.0f * PI * phase)); // 0..1
    float brF   = 70.0f + wave * 185.0f; // 70..255, bez całkowitego zgaszenia
    uint8_t br  = (uint8_t)roundf(brF);
    showColor(RUBY_R, RUBY_G, RUBY_B, br);
    return;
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
      // Wygładzanie progresu, żeby nie skakało wraz z próbkami temp
      if (!isfinite(preheatEma)) {
        preheatEma = preheatProgress;
      } else {
        float delta = preheatProgress - preheatEma;
        float alpha = (fabsf(delta) > 0.15f) ? 0.45f : 0.2f;
        preheatEma += alpha * delta;
      }
      // Easing/gamma dla przyjemniejszego rozświetlania
      float eased = powf(preheatEma, 1.6f);
      uint8_t brightness = (uint8_t)roundf(eased * 255.0f);
      if (brightness < 5 && preheatEma > 0.01f) brightness = 5;
      showColor(255, 0, 0, brightness);
      return;
    }
    case NeoPixelMode::SoakToFirstPullRuby: {
      ensurePowerOn();
      // Głęboki rubin (224,0,35) – pełna jasność w sesji
      uint8_t outR = RUBY_R;
      uint8_t outG = RUBY_G;
      uint8_t outB = RUBY_B;
      if (pullWhiteBlend > 0.0f) {
        blendColor(outR, outG, outB, 255, 255, 255, pullWhiteBlend, outR, outG, outB);
      }
      showColor(outR, outG, outB, 255);
      return;
    }
    case NeoPixelMode::SessionGreen: {
      ensurePowerOn();
      // Sesja na pełnej jasności
      uint8_t outR = 0;
      uint8_t outG = 255;
      uint8_t outB = 0;
      if (pullWhiteBlend > 0.0f) {
        blendColor(outR, outG, outB, 255, 255, 255, pullWhiteBlend, outR, outG, outB);
      }
      showColor(outR, outG, outB, 255);
      return;
    }
  }
}
