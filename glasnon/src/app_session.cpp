#include "app_session.h"

#include <math.h>

#include "app_constants.h"
#include "app_control.h"
#include "app_globals.h"
#include "app_input.h"
#include "app_persistence.h"
#include "app_power.h"
#include "app_safety.h"
#include "app_sensors.h"
#include "app_state.h"
#include "app_utils.h"
#include "batterylog.h"
#include "charge_hud.h"

// ====================================================================
//  SESSION
// ====================================================================

static void flushSessionPersistenceIfPending() {
  if (!gPendingSessionPersistence) return;
  saveBatteryPersistence();
  saveCavgToEEPROM();
  gPendingSessionPersistence = false;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

void beginSessionLearning() {
  SOC_start_session = SOC_slow;
  sessionStartMs    = gNow;
  heatingOnAccumMs  = 0;
  heatingOnStartMs  = 0;
  gSessionLearningActive = true;
  gFirstPullMs = 0;
  gPostPullSoakStartMs = 0;
}

void endSessionLearning() {
  if (!gSessionLearningActive) return; // już policzone
  gSessionLearningActive = false;
  SOC_end_session = SOC_slow;
  // Liczymy sesję dopiero od pierwszego pulla i tylko jeśli trwała >=20 s
  uint32_t startForDuration = (gFirstPullMs != 0) ? gFirstPullMs : sessionStartMs;
  uint32_t dur = gNow - startForDuration;
  if (gFirstPullMs == 0 || dur < 20000UL) return;
  float dur_s = dur * 0.001f;
  gLastSessionDuration_s = dur_s;
  if (isnan(gAvgSessionDuration_s)) {
    gAvgSessionDuration_s = dur_s;
  } else {
    gAvgSessionDuration_s = (1.0f - LAMBDA_SESSION_DURATION) * gAvgSessionDuration_s +
                            LAMBDA_SESSION_DURATION * dur_s;
  }

  float deltaSOC = SOC_start_session - SOC_end_session;
  bool deltaOk = (deltaSOC >= DELTA_SOC_MIN && deltaSOC <= DELTA_SOC_MAX);
  if (deltaOk) {
    C_avg = (1.0f - LAMBDA_C) * C_avg + LAMBDA_C * deltaSOC;
    C_avg = clampFloat(C_avg, C_MIN, C_MAX);
    // Ekwiwalentne cykle: każda sesja zużywa deltaSOC% pojemności
    // więc dokładamy deltaSOC/100 do licznika gBatteryCycles
    if (deltaSOC > DELTA_SOC_MIN && deltaSOC < 100.0f) {
      float eqCycleDelta = deltaSOC / 100.0f;
      gBatteryCycles += eqCycleDelta;
    }
  }

  gSessionCount++;
  if (gSessionCount == 0) gSessionCount = 1; // overflow safety
  updateSessionsLeft();
}

void updateSessionsLeft() {
  // Obliczane w updateSmartBatteryManager (batterylog.cpp)
  (void)gDoStep;
}

float sessionTargetTempC() {
  float base = PREHEAT_TARGET_C;
#if ENABLE_SMART_SESSION_CONTROLLER
  if (!gSessionPullSeen && !gLastSessionOutputs.preheatTimedOut) {
    return PREHEAT_PEAK_C;
  }
#endif
  float step = base * SESSION_TEMP_STEP_PCT;
  int pullDrops = gSessionPullCount - 1;
  if (pullDrops < 0) pullDrops = 0;
  float target = base - step * (float)pullDrops;
  float minTemp = base * (1.0f - SESSION_TEMP_DROP_MAX_PCT);
  if (target < minTemp) target = minTemp;
  return target;
}

SessionInputs buildSessionInputs() {
  SessionInputs in{};
  in.nowMs            = gNow;
  in.firePressed      = fireButtonEdge();
  in.fireHeld         = fireButtonIsHeld();
  in.pullDetected     = detectPull();
  in.pressureFault    = gPressureFaultActive;
  in.chargerConnected = isChargerPresent();
  in.sensorFault      = sensorFaultFlag();
  in.overTempBlock    = false; // TODO: podłącz model temperatury bloku
  in.lowBattWarn      = lowBattWarnFlag();
  in.lowBattCut       = lowBattCutFlag();
  in.battVoltage_V    = V_load;
  in.battSoc_pct      = SOC_slow;
  in.battCurrent_A    = estimateBatteryCurrent();
  in.battPower_W      = estimateBatteryPower();

  // Jeśli mamy INA260 z pomiarem mocy - preferuj realny odczyt
  float inaA = NAN, inaW = NAN;
  if (ChargeHud::latestIna(inaA, inaW) && isfinite(inaW)) {
    float p = fabsf(inaW); // jeśli INA ma odwrócony znak, bierzemy wartość bezwzględną
    if (p > 0.0f) {
      in.battPower_W   = p;
      if (isfinite(inaA)) {
        in.battCurrent_A = fabsf(inaA);
      }
    }
  }
  in.flowNorm         = clampFloat(gFlowNorm, 0.0f, 1.0f);
  in.heaterTemp_C     = readTemperatureC();
  // Preheat do +5% ponad bazę (peak), soak na peak; po timeout preheatu trzymamy bazę.
  // Po 1. pullu wracamy do bazy, spadek od 2. pulla o 1%/pull (min -12.5%).
  bool inPreheatPhase = (state == State::PREHEAT);
#if ENABLE_SMART_SESSION_CONTROLLER
  // Jeśli kontroler jest w stanie PREHEAT_SOAK, też trzymaj cel preheatu
  inPreheatPhase = inPreheatPhase ||
                   gLastSessionOutputs.state == VapeState::PREHEAT ||
                   gLastSessionOutputs.state == VapeState::PREHEAT_SOAK;
#endif
  bool preheatTimedOut = false;
#if ENABLE_SMART_SESSION_CONTROLLER
  preheatTimedOut = gLastSessionOutputs.preheatTimedOut;
#endif
  float preheatTarget = preheatTimedOut ? PREHEAT_TARGET_C : PREHEAT_PEAK_C;
  float targetTemp = inPreheatPhase ? preheatTarget : SESSION_TEMP_TARGET_C;
  if (state == State::SESSION) {
    targetTemp = sessionTargetTempC();
  }
  in.heaterTempTarget_C = targetTemp;
  // Przekaż licznik sesji oparty o energię (gSessionsLeft z batterylog)
  in.sessionsLeftExt = gSessionsLeft;
  return in;
}

State mapVapeStateToLegacy(VapeState vapeState) {
  switch (vapeState) {
    case VapeState::IDLE_READY:   return State::IDLE;
    case VapeState::PREHEAT:      return State::PREHEAT;
    case VapeState::PREHEAT_SOAK: return State::PREHEAT;
    case VapeState::SESSION_IDLE: return State::SESSION;
    case VapeState::SESSION_PULL: return State::SESSION;
    case VapeState::COOLDOWN:     return State::COOLDOWN;
    case VapeState::CHARGE:       return State::CHARGE;
    case VapeState::FAULT:        return State::FAULT;
    default:                      return State::IDLE;
  }
}

void applySmartSessionOutputs(const SessionOutputs &out) {
  bool upsideBlock = gUpsideLock;
  State prevLegacyState = state;
  State mapped          = mapVapeStateToLegacy(out.state);
  static VapeState lastVapeState = VapeState::IDLE_READY;
  bool forcedSessionEnd = false;
  if (upsideBlock && (mapped == State::PREHEAT || mapped == State::SESSION)) {
    mapped = State::COOLDOWN;
    forcedSessionEnd = true;
  }
  if (mapped != state) {
    safeStateTransition(mapped);
    if (mapped == State::PREHEAT) {
      beginSessionLearning();
      preheatStartMs = gNow;
      lastPuffMs     = gNow;
      lastMotionMs   = gNow;
    }
    if ((prevLegacyState == State::PREHEAT || prevLegacyState == State::SESSION) &&
        mapped != State::PREHEAT && mapped != State::SESSION) {
      preheatStartMs = 0;
    }
  }

  // Edge detection pull start do modulacji PWM w pullach
  static bool lastPullDetected = false;
  if (gPullDetected && !lastPullDetected) {
    // marker czasu ewentualnie do dalszej logiki pulla
  }
  lastPullDetected = gPullDetected;

  // Edge kontrolera: gdy stan przechodzi na SESSION_PULL, uznaj pull (dla NeoPixela i obniżki temp)
  if (out.state == VapeState::SESSION_PULL && lastVapeState != VapeState::SESSION_PULL) {
    gSessionPullSeen = true;
    if (gFirstPullMs == 0) {
      gFirstPullMs = gNow; // znacznik czasu pierwszego pulla w sesji
    }
    gSessionPullCount++;
    gPostPullSoakStartMs = 0; // resetuj mini-soak po kolejnym pullu
  }
  lastVapeState = out.state;

  gLastSessionOutputs = out;
  // Jednolita logika grzania: preheat 100% PWM do peak (+5%), soak na peak,
  // po 1. pullu wracamy do bazy, spadek od 2. pulla do -12.5% (po timeout preheatu stała baza).
  float pwmCmd = 0.0f;
  if (!upsideBlock && !safetyCriticalError && !gaugeFaultActive) {
    float tNow = readTemperatureC();
    switch (out.state) {
      case VapeState::PREHEAT:
        pwmCmd = 1.0f; // preheat pełne 100% PWM
        break;
      case VapeState::PREHEAT_SOAK: {
        float targetSoakC = out.preheatTimedOut ? PREHEAT_TARGET_C : PREHEAT_PEAK_C;
        constexpr float SOAK_TOL_C    = 0.5f;
        if (isnan(tNow) || tNow < (targetSoakC - SOAK_TOL_C)) {
          pwmCmd = 1.0f; // szybko dogrzej do celu w soak
        } else {
          pwmCmd = 0.0f; // utrzymuj przez wybieganie
        }
      } break;
      case VapeState::SESSION_IDLE:
      case VapeState::SESSION_PULL: {
        float target = sessionTargetTempC();
        // Mini-soak: po osiągnięciu celu trzymaj delikatnie 2 s
        bool postSoakActive = false;
        if (gSessionPullCount > 0) {
          if (gPostPullSoakStartMs == 0) {
            if (!isnan(tNow) && tNow >= target) {
              gPostPullSoakStartMs = gNow;
            }
          } else if ((gNow - gPostPullSoakStartMs) <= 2000UL) {
            postSoakActive = true;
          } else {
            gPostPullSoakStartMs = 0;
          }
        }

        if (out.state == VapeState::SESSION_PULL || gPullDetected) {
          pwmCmd = 1.0f; // pull = pełny PWM
        } else if (postSoakActive) {
          pwmCmd = 0.35f; // delikatny soak po odzyskaniu celu
        } else if (isnan(tNow) || tNow < (target - 0.5f)) {
          pwmCmd = 1.0f; // między pullami szybko wróć do celu
        } else {
          pwmCmd = 0.0f; // trzymaj temperaturę bez podawania mocy
        }
      } break;
      default:
        pwmCmd = 0.0f;
        break;
    }
  }
  applyHeaterPWM(pwmCmd);
  // Track soak timing for NeoPixel gating (czerwony do końca soak) - start liczymy dopiero po osiągnięciu temp limitu
  if (out.state == VapeState::PREHEAT) {
    gSoakDoneForPixel = false;
    gSoakStartMs = 0;
  } else if (out.state == VapeState::PREHEAT_SOAK) {
    if (gSoakStartMs == 0) {
      gSoakStartMs = gNow; // start liczenia soak niezależnie od chwilowej temp
    }
    if (gSoakStartMs != 0 && (gNow - gSoakStartMs) >= SOAK_DURATION_MS) {
      gSoakDoneForPixel = true;
    } else {
      gSoakDoneForPixel = false;
    }
  } else if (out.state == VapeState::SESSION_IDLE || out.state == VapeState::SESSION_PULL) {
    if (gSoakStartMs != 0 && (gNow - gSoakStartMs) >= SOAK_DURATION_MS) {
      gSoakDoneForPixel = true;
    } else {
      gSoakDoneForPixel = false;
    }
  } else {
    gSoakDoneForPixel = false;
    gSoakStartMs = 0;
  }
  // Wentylator - tymczasowo wyłączony (PIN_FAN_PWM zawsze LOW)
  // TODO: UI displayOn/fastCooldown można podpiąć do HUD/LED w kolejnych krokach.

  if (out.endSessionEvent || forcedSessionEnd) {
    endSessionLearning();
    updateSessionsLeft();
    gPendingSessionPersistence = true;
  }

  // Po twardym limicie (7 min) po cooldown idziemy w deep sleep
  if (state == State::COOLDOWN && gDeepSleepAfterSession) {
    gDeepSleepAfterSession = false;
    if (!isChargerPresent()) {
      requestDeepSleep();
    }
  }

  if (gPendingSessionPersistence && prevLegacyState == State::COOLDOWN && state != State::COOLDOWN) {
    flushSessionPersistenceIfPending();
  }
}

void runSmartSessionController() {
  if (!gDoStep) return;
  SessionInputs in = buildSessionInputs();
  SessionOutputs out = sessionCtrl.update(in);
  applySmartSessionOutputs(out);
}

void startFadeOut(uint32_t durationMs, State nextState, bool endSessionOnFinish) {
  fadeActive         = true;
  fadeStartMs        = gNow;
  fadeDurationMs     = durationMs;
  fadeStartPWM       = heaterPWM;
  fadeNextState      = nextState;
  fadeCallEndSession = endSessionOnFinish;
}

void updateFadeOut() {
  if (!gDoStep) return;
  if (!fadeActive) return;

  uint32_t elapsed = gNow - fadeStartMs;
  if (elapsed >= fadeDurationMs) {
    applyHeaterPWM(0.0f);
    fadeActive = false;
    if (fadeCallEndSession) {
      endSessionLearning();
    }
    safeStateTransition(fadeNextState);
    return;
  }

  float factor = 1.0f - (float)elapsed / (float)fadeDurationMs;
  factor = clampFloat(factor, 0.0f, 1.0f);
  applyHeaterPWM(fadeStartPWM * factor);
}
