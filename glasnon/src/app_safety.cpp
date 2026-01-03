#include "app_safety.h"

#include <Arduino.h>
#include <math.h>

#include "app_constants.h"
#include "app_control.h"
#include "app_debug.h"
#include "app_globals.h"
#include "app_sensors.h"
#include "app_session.h"
#include "app_state.h"
#include "app_utils.h"
#include "batterylog.h"
#include "charge_hud.h"
#include "error_log.h"

#ifdef ESP32
#include <esp_system.h>
#endif

// ====================================================================
//  SAFETY / CHARGE
// ====================================================================

bool sensorFaultFlag() {
  float t = readTemperatureC();
  bool tempFault = (gTempFaultCount >= TEMP_FAULT_MAX) || isnan(t) || t < -50.0f || t > 600.0f;
  // Brak BMP280 nie blokuje pracy – tylko wyłączamy funkcje zależne od ciśnienia.
  return gaugeFaultActive || safetyCriticalError || tempFault;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

void updateUsbPowerDetection() {
  static uint32_t lastCheckMs = 0;
  static bool pendingActive = false;
  static UsbSource pendingSource = UsbSource::NONE;
  static uint32_t pendingSinceMs = 0;
  uint32_t now = millis();
  if (now - lastCheckMs < 100UL) return; // szybsze próbkowanie ~10 Hz
  lastCheckMs = now;
  constexpr uint32_t USB_DEBOUNCE_MS = 2000UL;

  // Detekcja USB tylko w stanach spoczynkowych (IDLE / CHARGE).
  // INA260 mierzy też pobór podczas grzania (PREHEAT/SESSION), co potrafi
  // fałszywie wyglądać jak "ładowarka" (TTF/green) i odwracać bilans energii.
  if (state != State::IDLE && state != State::CHARGE) {
    if (gUsbSource != UsbSource::NONE || isfinite(gUsbPowerLastW)) {
      gUsbSource     = UsbSource::NONE;
      gUsbPowerLastW = NAN;
    }
    pendingActive = false;
    return;
  }

  float inaA = NAN, inaW = NAN;
  bool inaOk = ChargeHud::latestIna(inaA, inaW) && isfinite(inaW);

  // Jeśli brak danych z INA - uznaj brak USB po ~2 s stabilnego braku
  if (!inaOk) {
    if (!pendingActive || pendingSource != UsbSource::NONE) {
      pendingActive = true;
      pendingSource = UsbSource::NONE;
      pendingSinceMs = gNow;
    }
    if ((gNow - pendingSinceMs) >= USB_DEBOUNCE_MS) {
      gUsbSource     = UsbSource::NONE;
      gUsbPowerLastW = NAN;
      pendingActive = false;
    }
    return;
  }

  gUsbPowerLastW   = fabsf(inaW); // bierzemy bezwzględną moc (kierunek nieistotny)
  gUsbLastSampleMs = gNow;

  // Prosty podział "na sztywno" z delikatną histerezą dla PC:
  // NONE -> PC przy >=0.64 W, PC -> NONE przy <0.56 W
  // PC/CHARGER rozdział: CHARGER przy >=1.0 W, spadek z CHARGER do PC przy <0.90 W
  UsbSource prev = gUsbSource;
  UsbSource next = gUsbSource;

  switch (gUsbSource) {
    case UsbSource::NONE:
      if (gUsbPowerLastW >= 1.0f) {
        next = UsbSource::CHARGER;
      } else if (gUsbPowerLastW >= 0.64f) {
        next = UsbSource::PC;
      }
      break;
    case UsbSource::PC:
      if (gUsbPowerLastW >= 1.0f) {
        next = UsbSource::CHARGER;
      } else if (gUsbPowerLastW < 0.56f) {
        next = UsbSource::NONE;
      }
      break;
    case UsbSource::CHARGER:
      if (gUsbPowerLastW < 0.90f) {
        if (gUsbPowerLastW >= 0.64f) {
          next = UsbSource::PC;
        } else {
          next = UsbSource::NONE;
        }
      }
      break;
  }

  if (next == gUsbSource) {
    pendingActive = false;
  } else {
    if (!pendingActive || pendingSource != next) {
      pendingActive = true;
      pendingSource = next;
      pendingSinceMs = gNow;
    }
    if ((gNow - pendingSinceMs) >= USB_DEBOUNCE_MS) {
      gUsbSource = next;
      if (gUsbSource == UsbSource::NONE) {
        gUsbPowerLastW = NAN;
      }
      pendingActive = false;
    }
  }

#ifdef DEBUG_LOG
  if (prev != gUsbSource) {
    VDBG("USB DETECT: %s (%.2f W)\n", usbSourceToString(static_cast<uint8_t>(gUsbSource)), gUsbPowerLastW);
  }
#endif
}

bool isChargerPresent() {
  return (gUsbSource == UsbSource::CHARGER);
}

bool isUsbPlugged() {
  return (gUsbSource != UsbSource::NONE);
}

bool isInCoolPhase() {
  // Cooldown po grzaniu: grzałka OFF, mamy timestamp OFF, jeszcze nie przeliczono SOC
  if (heaterOn) return false;
  if (lastHeaterOffMs == 0) return false;
  if (socRestReady) return false;
  if (isChargerPresent()) return false; // przy ładowaniu nie robimy "cool" logic
  return true;
}

bool isStateAllowedToHeat() {
  if (gaugeFaultActive && !gGaugeFaultAllowHeat) return false;
  return (state == State::PREHEAT || state == State::SESSION);
}

void maybeRestSampleWindow() {
  if (!gDoStep) return;
  if (gaugeFaultActive) return;

  if (!heaterOn) {
    lastRestSampleMs = gNow;
    return;
  }

  if (restSampleActive) {
    if (gNow >= restSampleEndMs) {
      if (!fadeActive) {
        applyHeaterPWM(restSamplePrevPWM);
      }
      restSampleActive = false;
      lastRestSampleMs = gNow;
    }
    return;
  }

  if ((gNow - lastRestSampleMs >= REST_SAMPLE_INTERVAL_MS) &&
      heaterOn && !fadeActive) {

    restSamplePrevPWM = heaterPWM;
    applyHeaterPWM(0.0f);
    // Odczyty w oknie: temp i ciśnienie (baseline/sample)
    (void)readTemperatureC(true);
    updatePressureSensor(); // jedna próbka z okna
    restSampleActive = true;
    restSampleEndMs  = gNow + REST_SAMPLE_DURATION_MS;
  }
}

void sagAndVoltageProtection() {
  if (!gDoStep) return;

  if (!heaterOn) {
    lowVCutActive = false;
    return;
  }

  if (V_load < V_EMPTY_LOAD) {
    if (!lowVCutActive) {
      lowVCutActive  = true;
      lowVCutStartMs = gNow;
    } else if (gNow - lowVCutStartMs >= LOWV_CUT_HOLD_MS) {
      errorLogAdd(ErrorCode::LowVCut, V_load, V_EMPTY_LOAD);
      applyHeaterPWM(0.0f);
      lowVCutActive = false;
      if (state == State::PREHEAT || state == State::SESSION) {
        endSessionLearning();
        preheatStartMs = 0;  // reset timera PREHEAT przy awaryjnym zejściu
      }
      gLastFinishCode = '?';
      gFinishSleepCount = 0;
      safeStateTransition(State::LOW_BATT);
    }
  } else {
    lowVCutActive = false;
  }

  // Przy dużym sagu nie redukujemy PWM (test wysokoprądowego ogniwa)
}

void updateSocRestRecalc() {
  if (!gDoStep) return;
  if (heaterOn)             return;
  if (isChargerPresent())   return;
  if (lastHeaterOffMs == 0) return;
  if (socRestReady)         return;

  if (gNow - lastHeaterOffMs >= SOC_REST_RECALC_DELAY_MS) {
    SOC_fast = voltageToSocP50B(V_rest);
    if (!isfinite(SOC_fast)) {
      SOC_fast = calculateSocFromVoltage(V_rest);
    }
    SOC_slow = SOC_fast;
    gSocSlow = SOC_slow;
    socRestReady      = true;
    VDBG("SOC recalculated after rest: %.1f%%\n", SOC_slow);
  }
}

void sanityCheckBattery() {
  if (!gDoStep) return;
  if (!batteryDataReady || gaugeFaultActive) return;
  static bool sanityLogged = false;

  // Napięcie spoza sensownego zakresu lub NaN
  bool badVoltage =
      isnan(V_cell) ||
      (V_cell < V_CELL_MIN_SANITY) ||
      (V_cell > V_CELL_MAX_SANITY);

  // SOC z gauge'a spoza sensownego zakresu lub NaN
  bool badSocGauge =
      isfinite(SOC_MAX) &&
      (SOC_MAX < SOC_GAUGE_MIN_SANITY || SOC_MAX > SOC_GAUGE_MAX_SANITY);

  if (badVoltage || badSocGauge) {
    if (!sanityLogged) {
      errorLogAdd(ErrorCode::BatterySanity, V_cell, SOC_MAX);
      sanityLogged = true;
    }
    applyHeaterPWM(0.0f);          // natychmiastowa reakcja krytyczna
    safetyCriticalError = true;    // sygnalizuj krytyczny błąd

#ifdef DEBUG_LOG
    VDBG("SANITY: V_cell=%.2fV, SOC_MAX=%.1f%% -> critical error, restart required\n",
        V_cell, SOC_MAX);
#endif
    // restart faktycznie załatwi istniejący blok w safetyCheck()
  }
  if (!badVoltage && !badSocGauge) {
    sanityLogged = false;
  }
}

void safetyCheck() {
  if (!gDoStep) return;
  static bool invalidStateLogged = false;
  static bool heaterDisableFailLogged = false;
  static bool loopOverrunLogged = false;

  // 1) sanity check baterii jest wykonywany w sanityCheckBattery()

  // 1b) błąd gauge'a blokuje sterowanie
  if (gaugeFaultActive && heaterOn && !gGaugeFaultAllowHeat) {
    applyHeaterPWM(0.0f);
    if (state == State::PREHEAT || state == State::SESSION) {
      endSessionLearning();
      safeStateTransition(State::COOLDOWN);
    }
    VDBG("SAFETY: gauge fault active -> heating blocked\n");
  }

  // 2) grzałka NIE może być włączona poza PREHEAT/SESSION
  bool heaterInvalid = (heaterOn && !isStateAllowedToHeat());
  if (heaterInvalid) {
    applyHeaterPWM(0.0f);
    if (state == State::PREHEAT || state == State::SESSION) {
      endSessionLearning();
      safeStateTransition(State::COOLDOWN);
    }
    if (!invalidStateLogged) {
      errorLogAdd(ErrorCode::HeaterInvalidState,
                  (float)static_cast<uint8_t>(state),
                  heaterPWM);
      invalidStateLogged = true;
    }
    VDBG("SAFETY: heater ON in invalid state %s -> blocked\n", stateToString(state));
  } else {
    invalidStateLogged = false;
  }

  // 2b) brak świeżych danych z czujników temp/ciśnienia przy grzaniu
  if (heaterOn) {
    static bool tempStaleLogged = false;
    static bool pressStaleLogged = false;
    static bool tempHighLogged = false;
    static bool currentHighLogged = false;
    bool tempStale = (lastTempSampleMs > 0 && (gNow - lastTempSampleMs) > 500UL);
    bool pressStale = !gPressureFaultActive &&
                      (lastPressureSampleMs > 0 && (gNow - lastPressureSampleMs) > 500UL);
    float tNow = readTemperatureC();
    bool tempTooHigh = isfinite(tNow) && (tNow > TEMP_HARD_CUTOFF_C);
    // bieżący prąd z INA (jeśli dostępny)
    float inaA = NAN, inaW = NAN;
    bool inaOk = ChargeHud::latestIna(inaA, inaW);
    bool currentTooHigh = inaOk && isfinite(inaA) && (fabsf(inaA) > INA_HARD_CUTOFF_A);
    if (tempStale && !tempStaleLogged) {
      errorLogAdd(ErrorCode::TempStale, (float)(gNow - lastTempSampleMs), tNow);
      tempStaleLogged = true;
    }
    if (!tempStale) {
      tempStaleLogged = false;
    }
    if (pressStale && !pressStaleLogged) {
      errorLogAdd(ErrorCode::PressureStale, (float)(gNow - lastPressureSampleMs), gFlowNorm);
      pressStaleLogged = true;
    }
    if (!pressStale) {
      pressStaleLogged = false;
    }
    if (tempTooHigh && !tempHighLogged) {
      errorLogAdd(ErrorCode::TempHardCut, tNow, TEMP_HARD_CUTOFF_C);
      tempHighLogged = true;
    }
    if (!tempTooHigh) {
      tempHighLogged = false;
    }
    if (currentTooHigh && !currentHighLogged) {
      errorLogAdd(ErrorCode::InaOvercurrent, inaA, INA_HARD_CUTOFF_A);
      currentHighLogged = true;
    }
    if (!currentTooHigh) {
      currentHighLogged = false;
    }

    if (tempStale || pressStale) {
      applyHeaterPWM(0.0f);
      bool disableFailed = (heaterPWM > 0.01f || heaterOn);
      if (disableFailed) {
        safetyCriticalError = true;
        if (!heaterDisableFailLogged) {
          errorLogAdd(ErrorCode::HeaterDisableFail,
                      heaterPWM,
                      (float)static_cast<uint8_t>(state));
          heaterDisableFailLogged = true;
        }
        VDBG("CRITICAL: Failed to disable heater in safety check!\n");
      } else {
        heaterDisableFailLogged = false;
      }
      VDBG("SAFETY: sensor stale (temp:%d press:%d) -> heater OFF\n", tempStale ? 1 : 0, pressStale ? 1 : 0);
    }
    if (tempTooHigh) {
      applyHeaterPWM(0.0f);
      VDBG("SAFETY: temp %.1fC > hard cutoff (%.0fC) -> cooldown\n", tNow, TEMP_HARD_CUTOFF_C);
      if (state == State::PREHEAT || state == State::SESSION) {
        endSessionLearning();
        safeStateTransition(State::COOLDOWN);
      }
    }
    if (currentTooHigh) {
      applyHeaterPWM(0.0f);
      VDBG("SAFETY: INA current %.2fA > cutoff %.1fA -> heater OFF\n", inaA, INA_HARD_CUTOFF_A);
      if (state == State::PREHEAT || state == State::SESSION) {
        endSessionLearning();
        safeStateTransition(State::COOLDOWN);
      }
    }
  }

  // 4) miękki watchdog na czas wykonania pętli (tylko gdy grzejemy)
  static uint32_t lastLoopTs = 0;
  if (lastLoopTs != 0 && heaterOn) {
    uint32_t dt = gNow - lastLoopTs;
    if (dt > 20 * LOOP_DT_MS) {
      if (!loopOverrunLogged) {
        errorLogAdd(ErrorCode::LoopOverrun,
                    (float)dt,
                    (float)(20 * LOOP_DT_MS));
        loopOverrunLogged = true;
      }
      // tylko ostrzeżenie - bez ingerencji w grzanie, żeby nie zabijać sesji przy logach
      VDBG("SAFETY: loop overrun %lu ms with heater ON (warning only)\n", (unsigned long)dt);
    } else {
      loopOverrunLogged = false;
    }
  } else {
    loopOverrunLogged = false;
  }
  lastLoopTs = gNow;

#ifdef ESP32
  if (safetyCriticalError) {
    VDBG("SAFETY: critical error -> restarting MCU\n");
    blockingWaitMs(50);
    esp_restart();
  }
#endif
}

void enforceChargePriority() {
  if (!gDoStep) return;

  bool charger = isChargerPresent();

  if (charger) {
    applyHeaterPWM(0.0f);
    if (state != State::CHARGE) {
      VDBG("CHARGE PRIORITY: USB detected, forcing CHARGE state\n");

      if (state == State::PREHEAT || state == State::SESSION) {
        endSessionLearning();
        preheatStartMs = 0;
      }

      fadeActive         = false;
      lowVCutActive      = false;
      lastHeaterOffMs    = 0;
      socRestReady       = false;

      safeStateTransition(State::CHARGE);
    }
    return;
  }

  // Brak ładowarki - jeśli byliśmy w CHARGE, wróć do IDLE
  if (state == State::CHARGE) {
    VDBG("CHARGE PRIORITY: USB removed, back to IDLE\n");
    safeStateTransition(State::IDLE);
  }
}
