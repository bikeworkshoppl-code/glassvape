#include "app_input.h"

#include <Arduino.h>
#include <math.h>

#include "app_constants.h"
#include "app_control.h"
#include "app_debug.h"
#include "app_globals.h"
#include "app_persistence.h"
#include "app_power.h"
#include "app_safety.h"
#include "app_sensors.h"
#include "app_session.h"
#include "app_state.h"
#include "batterylog.h"
#include "error_log.h"
#include "hw_pins.h"
#ifdef ESP32
#include <SensorQMI8658.hpp>
#endif

// ====================================================================
//  INPUT
// ====================================================================

// Komendy z portu szeregowego:
// - "RESET"    -> czyści zapis C_avg (NVS) + zeruje uczenie sesji/liczniki w RAM
// - "BATRESET" -> resetuje licznik energii baterii i średnią energię sesji (NVS)
// - "ERRLOG"   -> wypisuje log błędów (NVS)
// - "ERRCLR"   -> czyści log błędów (NVS)
// - "TEMP"     -> wypisuje temperaturę z termopary (MAX6675)
// - "TLOG"     -> włącza/wyłącza okresowy log temp (1 Hz)
// - "f" / "F"  -> ręczny toggle wentylatora ON/OFF (pełne PWM)
void handleSerialCommands() {
  static String cmd;
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (cmd.length() == 0) continue;
      String up = cmd;
      up.toUpperCase();
      if (up == "RESET") {
      #ifdef ESP32
        C_avg = 5.0f;      // domyślna wartość
        saveCavgToEEPROM();
        // wyczyść uczenie/estymaty sesji
        gLastSessionOutputs = SessionOutputs();
        gLastSessionDuration_s = NAN;
        gAvgSessionDuration_s  = NAN;
        gSessionCount = 1;
        updateSessionsLeft();
        saveCavgToEEPROM();
        VDBG("CMD: PREF reset (C_avg=%.2f, session reset, sessionCount=1)\n", C_avg);
      #else
        VDBG("CMD: RESET ignored (no NVS on this target)\n");
      #endif
      } else if (up == "BATRESET") {
      #ifdef ESP32
        resetBatteryEnergyState(true);
        VDBG("CMD: BATRESET done\n");
      #else
        VDBG("CMD: BATRESET ignored (no NVS on this target)\n");
      #endif
      } else if (up == "ERRLOG") {
        errorLogDump();
      } else if (up == "ERRCLR") {
        errorLogClear();
      } else if (up == "TEMP") {
        float tNow = readTemperatureC(true);
        if (isfinite(tNow)) {
          VDBG("TEMP: %.2fC\n", tNow);
        } else {
          VDBG("TEMP: NaN\n");
        }
      } else if (up == "TLOG") {
        gTempLogEnabled = !gTempLogEnabled;
        VDBG("CMD: temp log %s\n", gTempLogEnabled ? "ON" : "OFF");
      } else if (up == "F") {
        gFanManualOverride = !gFanManualOverride;
        if (gFanManualOverride) {
          gFanOverrideUntilMs = 0; // nie wygasa
          VDBG("CMD: fan override ON\n");
        } else {
          gFanOverrideUntilMs = 0;
          VDBG("CMD: fan override OFF\n");
        }
      } else {
        VDBG("CMD: unknown '%s'\n", up.c_str());
      }
      cmd = "";
    } else {
      if (cmd.length() < 32) cmd += c;
    }
  }
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

// Debouncer przycisku (tymczasowy input; docelowo zastąpią go gesty/podciśnienie)
class ButtonDebouncer {
private:
  bool lastStableState = false;
  bool lastRawState    = false;
  uint32_t lastChangeTime = 0;
  static constexpr uint32_t DEBOUNCE_MS = 50;

public:
  bool update(bool currentState, uint32_t now) {
    if (currentState != lastRawState) {
      lastChangeTime = now;
      lastRawState   = currentState;
    }

    if ((now - lastChangeTime) >= DEBOUNCE_MS) {
      if (currentState != lastStableState) {
        lastStableState = currentState;
        return true;
      }
    }
    return false;
  }

  bool getState() const { return lastStableState; }
};

static ButtonDebouncer buttonDebouncer;

bool fireButtonEdge() {
  bool edge = gFireButtonPressEvent;
  gFireButtonPressEvent = false;
  return edge;
}

bool fireButtonIsHeld() {
  return gFireButtonHeldState;
}

void updatePullDebounce(bool pullNow) {
  if (pullNow) {
    pullCntOff = 0;
    if (!gPullDetected) {
      if (pullCntOn < 255) pullCntOn++;
      if (pullCntOn >= PULL_DEBOUNCE_ON) {
        gPullDetected = true;
        pullCntOn = 0;
      }
    } else {
      pullCntOn = 0;
    }
  } else {
    pullCntOn = 0;
    if (gPullDetected) {
      if (pullCntOff < 255) pullCntOff++;
      if (pullCntOff >= PULL_DEBOUNCE_OFF) {
        gPullDetected = false;
        pullCntOff = 0;
      }
    } else {
      pullCntOff = 0;
    }
  }
}

bool detectPull() {
  return gPullDetected;
}

void updateActivityFromSensors(bool puffActive, bool motionActive) {
  static bool lastPuffActive = false;
  bool risingPuff = (puffActive && !lastPuffActive);
  if (puffActive) {
    lastPuffMs = gNow;
    lastUserActivityMs = gNow;
    if (state == State::SESSION && risingPuff) {
      gSessionPullSeen = true; // pull liczymy dopiero w sesji
    }
  }
  lastPuffActive = puffActive;
  if (motionActive) {
    lastMotionMs = gNow;
    lastUserActivityMs = gNow;
#ifdef ESP32
    lastMotionTime = gNow;
#endif
  }
}

void autoStartOnLongPull() {
  // Start preheatu z IDLE po ciągłym pullu >=AUTO_START_HOLD_MS (bez ładowarki)
  static uint32_t pullStartMs = 0;
  static bool fired = false;

  if (state != State::IDLE || isChargerPresent()) {
    pullStartMs = 0;
    fired = false;
    return;
  }

  // Dodatkowy warunek orientacji: oś Y > 0.5 g (środkowy parametr ACC)
  bool orientationOk = (qmiAcc.y > 0.5f);

  // Auto-start tylko, gdy flow wyraźnie przekracza próg detekcji pulla i orientacja jest OK
  if (!gPullDetected || gFlowNorm < AUTO_START_FLOW_MIN || !orientationOk) {
    pullStartMs = 0;
    fired = false;
    return;
  }

  if (pullStartMs == 0) {
    pullStartMs = gNow;
  }

  if (!fired && (gNow - pullStartMs) >= AUTO_START_HOLD_MS) {
    gFireButtonPressEvent = true; // zasymuluj klik startu
    fired = true;
  }
}

void resetPressureBaseline() {
  pressureBaselineReady  = false;
  pressureBaselineSum    = 0.0f;
  pressureBaselineCount  = 0;
  pressureBaselineLastMs = 0;
  flowNormRaw            = 0.0f;
  gFlowNorm              = 0.0f;
  gPullDetected          = false;
  flowBelowThresholdSinceMs = 0;
}

void updateMotionActivity() {
  if (!gDoStep) return;
#ifdef ESP32
  if (!motionReady) {
    lastMotionMs = gNow;
    return;
  }
  bool updated = false;
  unsigned long now = millis();
  if (qmi.getDataReady()) {
    if (qmi.getAccelerometer(qmiAcc.x, qmiAcc.y, qmiAcc.z)) {
      float deltaX = fabsf(qmiAcc.x - prevAx);
      float deltaY = fabsf(qmiAcc.y - prevAy);
      float deltaZ = fabsf(qmiAcc.z - prevAz);
      if (deltaX > NOISE_THRESHOLD || deltaY > NOISE_THRESHOLD || deltaZ > NOISE_THRESHOLD) {
        lastMotionTime = now;
        lastMotionMs   = lastMotionTime;
        updated = true;
      }
      prevAx = qmiAcc.x;
      prevAy = qmiAcc.y;
      prevAz = qmiAcc.z;
    }
    float gx, gy, gz;
    if (qmi.getGyroscope(gx, gy, gz)) {
      qmiGyro.x = gx;
      qmiGyro.y = gy;
      qmiGyro.z = gz;
    }
  }

  if (lastMotionTime == 0) lastMotionTime = now;

  unsigned long timeStill = now - lastMotionTime;
  if ((now % 1000UL) == 0 && timeStill <= SLEEP_TIMEOUT_MS) {
    Serial.printf("[INFO] Czas bezruchu: %lu s (Limit: 10s)\n", timeStill / 1000UL);
  }

  // Deep sleep przy długim bezruchu:
  // - w innych stanach (poza PREHEAT/SESSION/CHARGE): 10 s bez ruchu
  // - jeśli wykryto USB-PC, nie usypiaj (np. debug/monitor)
  if (!updated) {
    // Globalny 10 s timeout poza aktywnymi stanami
    if (timeStill > SLEEP_TIMEOUT_MS &&
        state != State::PREHEAT &&
        state != State::SESSION &&
        state != State::CHARGE &&
        gUsbSource != UsbSource::PC) {
      requestDeepSleep();
    }
  }
  checkUpsideOrientation();
#else
  lastMotionMs = gNow;
#endif
}

void checkUpsideOrientation() {
  // Detekcja "do góry nogami" z histerezą na osi Y (bardziej czuła)
  static uint32_t upsideStartMs = 0;
  bool wasUpside = gUpsideLock;
  if (!gUpsideLock) {
    if (qmiAcc.y <= UPSIDE_ENTER_THRESH) {
      if (upsideStartMs == 0) {
        upsideStartMs = gNow;
      } else if ((gNow - upsideStartMs) >= UPSIDE_CONFIRM_MS) {
        gUpsideLock = true;
      }
    } else {
      upsideStartMs = 0;
    }
  } else if (qmiAcc.y > UPSIDE_EXIT_THRESH) {
    gUpsideLock = false;
    upsideStartMs = 0;
  }

  if (gUpsideLock && !wasUpside) {
    if (state == State::PREHEAT || state == State::SESSION) {
      if (heaterOn) {
        applyHeaterPWM(0.0f);
      }
      endSessionLearning();
      gLastFinishCode = 'U';
      gFinishSleepCount = 0;
      safeStateTransition(State::COOLDOWN);
      VDBG("ORIENT: upside down detected -> cooldown + deep sleep\n");
      requestDeepSleep();
    }
  }
}

void readInputs() {
  // GPIO0 (BOOT): hold to clear error log in IDLE.
  (void)buttonDebouncer;
  static uint32_t pressStartMs = 0;
  static bool clearTriggered = false;

  if (state != State::IDLE) {
    pressStartMs = 0;
    clearTriggered = false;
    return;
  }

  bool pressed = (digitalRead(PIN_BUTTON_START) == LOW);
  uint32_t now = millis();
  if (pressed) {
    if (pressStartMs == 0) {
      pressStartMs = now;
      clearTriggered = false;
    }
    if (!clearTriggered && (now - pressStartMs) >= 500UL) {
      errorLogClear();
      clearTriggered = true;
    }
  } else {
    pressStartMs = 0;
    clearTriggered = false;
  }
}
