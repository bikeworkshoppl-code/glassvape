#include "app_ui.h"

#include <Arduino.h>
#include <math.h>

#include "app_constants.h"
#include "app_globals.h"
#include "app_safety.h"
#include "app_session.h"
#include "app_sensors.h"
#include "app_state.h"
#include "app_utils.h"
#include "batterylog.h"
#include "charge_hud.h"
#include "error_log.h"
#include "hw_pins.h"
#include "neopixel_hud.h"
#ifdef ESP32
#include <SensorQMI8658.hpp>
#endif

// ====================================================================
//  UI
// ====================================================================

float computeReadyTargetPct() {
  if (gLastSessionOutputs.lastSessionEnergy_J > 0.0f &&
      isfinite(gLastSessionOutputs.avgSessionEnergy_J) &&
      BATTERY_USABLE_WH_EST > 0.0f) {
    float energyWh = gLastSessionOutputs.avgSessionEnergy_J / 3600.0f;
    if (energyWh > 0.0f) {
      float pct = 100.0f * energyWh / BATTERY_USABLE_WH_EST;
      return clampFloat(pct, 1.0f, 100.0f);
    }
  }
  return NAN;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

void triggerLowBattBlink() {
  lowBattBlinkActive  = true;
  lowBattBlinkStartMs = gNow;
  digitalWrite(PIN_LED_STATUS, HIGH);
}

void updateLowBattBlink() {
  if (!gDoStep) return;
  if (lowBattBlinkActive && (gNow - lowBattBlinkStartMs >= LOWBATT_BLINK_MS)) {
    digitalWrite(PIN_LED_STATUS, LOW);
    lowBattBlinkActive = false;
  }
}

// Szacowany czas do ~95% (sekundy) na podstawie mocy ładowania
void calculateTtf() {
  gTtfSec = NAN;
  if (!isChargerPresent()) return;
  if (!isfinite(SOC_slow) || SOC_slow >= TTF_TARGET_SOC_PCT) {
    gTtfSec = 0.0f;
    return;
  }

  float powerW = NAN;
  float inaA = NAN, inaW = NAN;
  if (ChargeHud::latestIna(inaA, inaW) && isfinite(inaW)) {
    powerW = fabsf(inaW);
  } else if (isfinite(gUsbPowerLastW)) {
    powerW = fabsf(gUsbPowerLastW);
  }

  if (!isfinite(powerW) || powerW <= 0.5f) {
    gTtfSec = NAN;
    return;
  }

  float socDelta = TTF_TARGET_SOC_PCT - SOC_slow;
  if (socDelta <= 0.0f) {
    gTtfSec = 0.0f;
    return;
  }

  float energyWh = (socDelta / 100.0f) * BAT_CAPACITY_AH * TTF_AVG_CHARGE_V;
  gTtfSec = energyWh / powerW * 3600.0f;
  if (gTtfSec > 21600.0f) { // limit 6 h
    gTtfSec = 21600.0f;
  }
}

void calculateTtnsi() {
  // Dead-reckoning TTNSI z miękką korektą do nowych pomiarów
  static float smoothSec = NAN;
  static uint32_t lastUpdateMs = 0;

  if (!isChargerPresent()) {
    gTtnsiSec = NAN;
    smoothSec = NAN;
    lastUpdateMs = 0;
    return;
  }

  // Wymagaj sensownych danych o energii sesji
  float avgEnergyJ = gLastSessionOutputs.avgSessionEnergy_J;
  if (!isfinite(avgEnergyJ) || avgEnergyJ <= 1.0f) {
    gTtnsiSec = NAN;
    return;
  }

  // Koszt sesji w % SOC
  constexpr float TTNSI_AVG_VOLT = 3.8f;
  float avgEnergyWh = avgEnergyJ / 3600.0f;
  float costPerSessionPct = (avgEnergyWh / (BAT_CAPACITY_AH * TTNSI_AVG_VOLT)) * 100.0f;
  if (!isfinite(costPerSessionPct) || costPerSessionPct <= 0.0f) {
    gTtnsiSec = NAN;
    return;
  }

  // Brakujący ułamek do kolejnej pełnej sesji; jeśli sessionsLeft NaN, przyjmij pełną sesję
  float sessionsEst = gLastSessionOutputs.sessionsLeftEstimate;
  if (!isfinite(sessionsEst) || sessionsEst < 0.0f) {
    sessionsEst = isfinite(gSessionsLeft) ? (float)gSessionsLeft : 0.0f;
  }
  float frac = sessionsEst - floorf(sessionsEst);
  float missingFrac = 1.0f - frac;
  if (missingFrac <= 0.0f || missingFrac > 1.0f) missingFrac = 1.0f; // domyślnie pełna sesja
  float missingSocPct = costPerSessionPct * missingFrac;

  // Aktualna moc ładowania
  float powerW = NAN;
  float inaA = NAN, inaW = NAN;
  if (ChargeHud::latestIna(inaA, inaW) && isfinite(inaW)) {
    powerW = fabsf(inaW);
  } else if (isfinite(gUsbPowerLastW)) {
    powerW = fabsf(gUsbPowerLastW);
  }

  float rawSec = NAN;
  if (isfinite(powerW) && powerW > 0.5f) {
    float requiredEnergyWh = (missingSocPct / 100.0f) * BAT_CAPACITY_AH * TTNSI_AVG_VOLT;
    rawSec = requiredEnergyWh / powerW * 3600.0f;
  }

  uint32_t now = millis();
  float dt = (lastUpdateMs == 0) ? 0.0f : (float)(now - lastUpdateMs) * 0.001f;
  if (dt < 0.0f) dt = 0.0f;
  lastUpdateMs = now;

  if (!isfinite(rawSec)) {
    // Brak surowych danych - utrzymaj poprzedni stan, nie skacz
    gTtnsiSec = smoothSec;
    return;
  }

  if (!isfinite(smoothSec)) {
    // Start: dodaj bufor, żeby licznik miał "z czego schodzić"
    smoothSec = rawSec + 30.0f;
  } else {
    // Symulacja zegara
    smoothSec -= dt;
    if (smoothSec < 0.0f) smoothSec = 0.0f;

    // Delikatna korekta w stronę nowego RAW
    float diff = rawSec - smoothSec;
    float correctionSpeed = (fabsf(diff) > 60.0f) ? 0.2f : 0.05f;
    smoothSec += diff * correctionSpeed * dt;
  }

  if (smoothSec > 1800.0f) { // limit 30 min - inaczej nie pokazuj
    gTtnsiSec = NAN;
  } else {
    gTtnsiSec = smoothSec;
  }
}

void updateNeoPixelModeFromState() {
#ifdef ESP32
  NeoPixelMode mode = NeoPixelMode::Off;
  float progress = 0.0f;
  // Lokalny cel temperatury jak w logice sesji
  float currentTemp = readTemperatureC();
  float targetTemp = sessionTargetTempC();
#if ENABLE_SMART_SESSION_CONTROLLER
  VapeState vapeState = gLastSessionOutputs.state;
  switch (vapeState) {
    case VapeState::PREHEAT: {
      mode = NeoPixelMode::PreheatRed;
      float p = (isfinite(gLastSessionOutputs.preheatProgress) ? gLastSessionOutputs.preheatProgress : 0.0f);
      // Map PREHEAT 0..1 -> combined 0..0.5 (first half)
      if (p < 0.0f) p = 0.0f;
      if (p > 1.0f) p = 1.0f;
      progress = p * 0.5f;
      break;
    }
    case VapeState::PREHEAT_SOAK: {
      mode = NeoPixelMode::PreheatRed;
      // Ramp from 0.5 -> 1.0 over soak duration (match soak gating logic: 10s)
      constexpr uint32_t SOAK_MS = SOAK_DURATION_MS;
      float soakProg = 0.0f;
      uint32_t soakElapsedMs = 0;
      if (gSoakStartMs != 0) {
        soakElapsedMs = gNow - gSoakStartMs;
        soakProg = (float)soakElapsedMs / (float)SOAK_MS;
      }
      if (soakProg < 0.0f) soakProg = 0.0f;
      if (soakProg > 1.0f) soakProg = 1.0f;
      progress = 0.5f + 0.5f * soakProg;
      // Ostatnie 3 sekundy soak - płynny puls (bez całkowitego zgaszenia)
      if (gSoakStartMs != 0 && soakElapsedMs < SOAK_MS) {
        uint32_t remaining = SOAK_MS - soakElapsedMs;
        if (remaining <= 3000UL) {
          constexpr uint32_t PERIOD_MS = 600;
          float phase = fmodf((float)gNow / (float)PERIOD_MS, 1.0f);
          float pulse = 0.5f * (1.0f + sinf(2.0f * PI * phase));
          float scale = 0.65f + 0.35f * pulse; // 0.65..1.0
          progress *= scale;
        }
      }
      break;
    }
    case VapeState::SESSION_IDLE:
      if (!gSoakDoneForPixel) {
        mode = NeoPixelMode::PreheatRed;
      } else if (!gSessionPullSeen) {
        // Do pierwszego pulla zawsze rubin (gotowość po soak)
        mode = NeoPixelMode::SoakToFirstPullRuby;
      } else {
        // Histereza: gdy temp spadnie poniżej celu -3C -> zielony dogrzewania,
        // gdy wróci powyżej celu -1C -> rubin (gotowość)
        // Po reboundzie trzymaj rubin dopóki nie spadnie o więcej (8C), żeby nie migać przy lekkich spadkach
        constexpr float READY_MARGIN_LO = 8.0f;
        constexpr float READY_MARGIN_HI = 1.0f;
        static bool wasReady = false;
        bool tempValid = isfinite(currentTemp);
        if (!tempValid) {
          wasReady = false;
          mode = NeoPixelMode::PreheatRed;
        } else {
          bool ready = wasReady;
          if (currentTemp <= (targetTemp - READY_MARGIN_LO)) {
            ready = false;
          } else if (currentTemp >= (targetTemp - READY_MARGIN_HI)) {
            ready = true;
          }
          wasReady = ready;
          mode = ready ? NeoPixelMode::SoakToFirstPullRuby : NeoPixelMode::SessionGreen;
        }
      }
      break;
    case VapeState::SESSION_PULL:
      mode = (!gSoakDoneForPixel) ? NeoPixelMode::PreheatRed
                                  : NeoPixelMode::SessionGreen;
      break;
    default:
      mode = NeoPixelMode::Off;
      break;
  }
#else
  switch (state) {
    case State::PREHEAT:
      mode = NeoPixelMode::PreheatRed;
      break;
    case State::SESSION:
      mode = (!gSoakDoneForPixel)
                 ? NeoPixelMode::PreheatRed
                 : (gSessionPullSeen ? NeoPixelMode::SessionGreen
                                     : NeoPixelMode::SoakToFirstPullRuby);
      break;
    default:
      mode = NeoPixelMode::Off;
      break;
  }
#endif

  gPreheatProgressPx = progress;
  gNeoPixelModeHud = mode;
  neoPixelSetMode(mode);
#endif
}

void updateHudOrientation() {
  static bool hudFlipped = false;
  static bool pendingFlip = false;
  static bool pendingActive = false;
  static uint32_t pendingSinceMs = 0;
  static bool initDone = false;

  if (!initDone) {
    hudFlipped = ChargeHud::isFlipped();
#ifdef ESP32
    gHudFlipRtc = hudFlipped;
#endif
    initDone = true;
  }

  // Delikatny debounce + histereza, żeby ekran nie "migał" przy szumie ACC.
  constexpr float FLIP_DEADBAND_G = 0.08f;      // martwa strefa wokół 0g
  constexpr uint32_t FLIP_CONFIRM_MS = 250UL;  // ile ms warunek ma trwać, aby wykonać flip

  bool desiredFlip = hudFlipped;
  if (!hudFlipped) {
    if (qmiAcc.x <= -FLIP_DEADBAND_G) desiredFlip = true;
  } else {
    if (qmiAcc.x >= +FLIP_DEADBAND_G) desiredFlip = false;
  }

  if (desiredFlip == hudFlipped) {
    pendingActive = false;
    return;
  }

  if (!pendingActive || pendingFlip != desiredFlip) {
    pendingActive = true;
    pendingFlip = desiredFlip;
    pendingSinceMs = gNow;
    return;
  }

  if ((gNow - pendingSinceMs) >= FLIP_CONFIRM_MS) {
    ChargeHud::setFlipped(desiredFlip);
    hudFlipped = desiredFlip;
#ifdef ESP32
    gHudFlipRtc = hudFlipped;
#endif
    pendingActive = false;
  }
}

static void printProgressBar(const char* label, float progress) {
  const int barWidth = 20;
  if (progress < 0.0f) progress = 0.0f;
  if (progress > 1.0f) progress = 1.0f;
  int pos = (int)(progress * barWidth + 0.5f);

  Serial.printf("%s [", label);
  for (int i = 0; i < barWidth; ++i) {
    Serial.print(i < pos ? '#' : '-');
  }
  Serial.printf("] %3d%%\n", (int)(progress * 100.0f + 0.5f));
}

void updateUserInterface() {
  if (!gDoStep) return;

#ifdef DEBUG_LOG
  // STATUS log wyłączony na czas pracy nad gestami (zostaje tylko LIVE z ACC/GYRO)
#endif

  // HUD TFT: aktualizuj w rytmie pętli (wewnątrz ma własne anti-flicker)
  ChargeHud::HudContext hud{};
  hud.socPct               = gSocSlow;
  hud.voltage              = gBatteryVoltage;
  hud.charging             = isChargerPresent();
  hud.full                 = (hud.socPct >= 99.0f);
  hud.readyTargetPct       = computeReadyTargetPct();
  hud.isAnalyzing          = gIsAnalyzing;
  hud.pullElapsedSec       = -1;
  if (gFirstPullMs != 0 && (state == State::PREHEAT || state == State::SESSION)) {
    hud.pullElapsedSec = (int)((gNow - gFirstPullMs) / 1000UL);
    if (hud.pullElapsedSec < 0) hud.pullElapsedSec = 0;
  }
  hud.idleErrorCode = -1;
  hud.idleFinishCode = 0;
  if (state == State::IDLE) {
    uint8_t lastCode = 0;
    if (errorLogGetLastCode(lastCode)) {
      hud.idleErrorCode = (int)lastCode;
    }
    if (gLastFinishCode != 0) {
      hud.idleFinishCode = gLastFinishCode;
    }
  }
  if (gUsbSource == UsbSource::PC) {
    hud.usb = ChargeHud::UsbIndicator::Pc;
  } else if (gUsbSource == UsbSource::CHARGER) {
    hud.usb = ChargeHud::UsbIndicator::Charger;
  }
  hud.tempC                = readTemperatureC();
  hud.ttfSec               = (hud.charging ? gTtfSec : NAN);
  hud.ttnsiSec             = (hud.charging ? gTtnsiSec : NAN);
  hud.pull                 = gPullDetected;
  hud.inSession            = (state == State::SESSION);
  hud.inPreheat            = (state == State::PREHEAT);
  hud.inIdle               = (state == State::IDLE);
  hud.flowNorm             = gFlowNorm;
  hud.pulldogRemainingMs   = gLastSessionOutputs.pulldogRemainingMs;
  hud.preheatProgress      = (state == State::PREHEAT) ? gLastSessionOutputs.preheatProgress : NAN;
  hud.sessionTargetTempC   = (state == State::SESSION) ? sessionTargetTempC() : NAN;
  hud.neoMode              = gNeoPixelModeHud;
  hud.sessionsLeft         = (int)lroundf(gSessionsLeft);
  hud.avgSessionDuration_s = gAvgSessionDuration_s;
  hud.sessionsDone         = (int)gSessionCount;
  hud.batteryCycles        = gBatteryCycles;
  hud.lastSessionDuration_s = gLastSessionDuration_s;
  hud.lastSessionEnergy_J   = gLastSessionOutputs.lastSessionEnergy_J;
  hud.accX                  = qmiAcc.x;
  hud.accY                  = qmiAcc.y;
  hud.accZ                  = qmiAcc.z;
  hud.gyroX                 = qmiGyro.x;
  hud.gyroY                 = qmiGyro.y;
  hud.gyroZ                 = qmiGyro.z;
  ChargeHud::update(hud);
}
