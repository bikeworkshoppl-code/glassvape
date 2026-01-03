/*arek111
  Sterownik vaporizera na ogniwo 1S z pomiarem baterii (MAX17043) i ochroną BMS 16 A.
  Cechy:
  - Smart Session Controller: stany IDLE / PREHEAT / PREHEAT_SOAK / SESSION / COOLDOWN / CHARGE / FAULT.
  - Preheat do peak +5% ponad bazę (250°C), 100% PWM bez ograniczeń, płynne przejście do soak 20 s; po 1. pullu
    wracamy do bazy, spadek od 2. pulla o 1%/pull do -12.5%, a po timeout preheatu (4 min) trzymamy bazę.
  - Filtr V_rest (bez sagu) + detekcja sagu (soft/hard), miękkie/twarde ograniczenie mocy.
  - Licznik „ile sesji zostało” oparty o energię (Wh) i średni koszt sesji (EMA), zapis do NVS/Preferences.
  - Deep sleep po 10 s braku ruchu (WoM na QMI8658), wygaszanie pinów RTC/CPU przed snem.
  - SOC po odpoczynku ogniwa (14 s) z paskiem postępu, heartbeat debug.
  - Zakończenie sesji: pulldog 42 s od startu/ostatniego pulla + twardy limit ~6 min 30 s od pierwszego pulla; po limitach cooldown + autosleep, low batt/awarie → cooldown.
  - Tryb CHARGE ma absolutny priorytet, rzadkie odczyty MAX17043 w IDLE/CHARGE dla oszczędności.
  - Debouncing przycisku FIRE; w planie gesty/podciśnienie; auto-start po pullu.
  - HUD ładowania na ST7789 (240x135) z opcjonalnym INA260 (prąd/moc) i NeoPixel HUD sesji.
  - Wybudzanie ruchem (QMI8658 + EXT0) z kalibracją progu; motion watchdog.
  - Termopara MAX6675 (D13/D10/D9) do pomiaru temperatury bloku.
  - Wentylator na MOSFET (PWM LEDC na D8), soft/fast cooldown.
  - Komendy monitora szeregowego (115200):
      RESET  - czyści zapis C_avg (NVS) i liczniki sesji
      f/F    - ręczny toggle wentylatora ON/OFF (pełne PWM)

  Obsługa:
  - Auto-start: ciągły pull ≥200 ms w IDLE bez ładowarki i przy poprawnej orientacji uruchamia preheat.
  - Po preheat: 20 s soak (rubin), gotowość do pierwszego pulla po zakończeniu soak.
  - Podczas sesji: pull = pełny PWM; między pullami utrzymanie celu (po 1. pullu baza, od 2. pulla -1%/pull do -12.5%;
    po timeout preheatu 4 min stała baza);
    brak pulla przełącza do trybu idle sesji, zakończenie wg pulldogu/twardego limitu.
  - Odwrócenie urządzenia (upside lock) blokuje grzanie i wymusza cooldown.
  - Ładowanie: podłącz USB → po ~1 s potwierdzenia stan CHARGE (grzanie wyłączone); odłączenie po potwierdzeniu wraca do IDLE.
  - Deep sleep: 10 s bez ruchu w IDLE/COOLDOWN (jeśli nie ładuje); wake przez przycisk lub ruch (WoM).
*/

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdint.h>

#include "app_constants.h"
#include "app_control.h"
#include "app_debug.h"
#include "app_globals.h"
#include "app_input.h"
#include "app_persistence.h"
#include "app_power.h"
#include "app_safety.h"
#include "app_sensors.h"
#include "app_session.h"
#include "app_state.h"
#include "app_ui.h"
#include "app_utils.h"
#include "batterylog.h"
#include "charge_hud.h"
#include "error_log.h"
#include "hw_pins.h"
#include "i2c_utils.h"
#include "neopixel_hud.h"
#ifdef ESP32
#include "esp32-hal-ledc.h"
#endif
#ifdef ESP32
#include <SensorQMI8658.hpp>
#include <esp_sleep.h>
#endif

#ifdef ESP32
  #include <esp_task_wdt.h>
  #include <esp_system.h>
#endif

#ifdef DEBUG_LOG
void initDebugSerial() {
  static bool dbgStarted = false;
  if (dbgStarted) return;
  Serial.begin(115200);
  uint32_t start = millis();
  while ((millis() - start) < 20U) {
    yield();
  }
  Serial.printf("DEBUG START @%lu ms\n", (unsigned long)millis());
  dbgStarted = true;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01
#endif

// ====================================================================
//  POMOCNICZE: MATH / BUTTON / PWM / CHARGER / LED / WAIT
// ====================================================================

#ifdef DEBUG_LOG
void logChargeGaugeRaw() {
  static uint32_t lastLogStamp = 0;
  if (!isChargerPresent()) return;
  if (!batteryDataReady || gaugeFaultActive) return;
  if (!isfinite(gGaugeSocRaw)) return;
  if (lastBatteryReadMs == 0 || lastBatteryReadMs == lastLogStamp) return;

  lastLogStamp = lastBatteryReadMs;
  VDBG("CHARGE RAW: MAX17043=%.2f%% (filt=%.1f%% V_rest=%.2fV)\n",
      gGaugeSocRaw, SOC_slow, V_rest);
}
#else
void logChargeGaugeRaw() {}
#endif

float heaterPowerToPwm(float targetPowerW) {
  if (targetPowerW <= 0.0f) {
    return 0.0f;
  }
  float voltage = (V_load > 0.0f) ? V_load : V_rest;
  if (voltage <= 0.0f || R_COIL <= 0.0f) {
    return 0.0f;
  }

  // P = V^2 / R * duty → duty = (P * R) / V^2
  float duty = (targetPowerW * R_COIL) / (voltage * voltage);
  return clampFloat(duty, 0.0f, 1.0f);
}

// Blokujące oczekiwanie bez delay() – używane tylko w setup / pseudo-sleep
void blockingWaitMs(uint32_t ms) {
  // Nigdy nie blokuj głównej pętli sterowania
  if (gDoStep) return;
  uint32_t start = millis();
  while (millis() - start < ms) {
  #ifdef ESP32
    if (gWdtArmed) {
      esp_task_wdt_reset();
    }
  #endif
    yield();
  }
}

// ====================================================================
//  TIMEBASE / WATCHDOG
// ====================================================================

// Stanowo zależny interwał pętli:
// - PREHEAT / SESSION: 20 Hz (50 ms)
// - COOL (14 s):        20 Hz (50 ms)
// - CHARGE:             ~0.2 Hz (5000 ms)
// - IDLE / LOW_BATT:    20 Hz (50 ms) – I2C rzadziej
uint32_t getCurrentLoopIntervalMs() {
  if (state == State::CHARGE) {
    return 500UL;
  }

  if (state == State::PREHEAT || state == State::SESSION) {
    return 50UL;
  }

  if (isInCoolPhase()) {
    return 50UL;
  }

  // IDLE / LOW_BATT – pętla responsywna, ale I2C i tak limitujemy w czasie
  return 50UL;
}

void updateTimebase() {
  uint32_t now = millis();
  gNow = now;
  uint32_t interval = getCurrentLoopIntervalMs();
  if (now - lastLoopMs >= interval) {
    lastLoopMs = now;
    gDoStep = true;
  } else {
    gDoStep = false;
  }
}

void serviceWatchdog() {
#ifdef ESP32
  esp_task_wdt_reset();
#endif
}

// ====================================================================
//  BEZPIECZNE PRZEJŚCIA STANÓW
// ====================================================================

void safeStateTransition(State newState) {
  if (state == newState) return;

  bool wasActive = (state == State::PREHEAT || state == State::SESSION);
  bool willBeActive = (newState == State::PREHEAT || newState == State::SESSION);
  if (willBeActive) {
    gFirstPullMs = 0; // resetuj licznik pulla przy wejściu w sesję/preheat
    gSessionTempTargetC = SESSION_TEMP_TARGET_C; // bazowy cel startowy
    gPostPullSoakStartMs = 0;
    if (newState == State::PREHEAT) {
      gSessionPullCount = 0;
    }
  } else if (wasActive && !willBeActive) {
    gFirstPullMs = 0; // wyjście z sesji czyści licznik
    gPostPullSoakStartMs = 0;
    gGaugeFaultAllowHeat = false;
  }

  VDBG("State: %s -> %s, SOC: %.1f%%, V_rest: %.2fV\n",
      stateToString(state), stateToString(newState), SOC_slow, V_rest);

  if (newState == State::PREHEAT) {
    gSessionPullSeen = false;
    gSessionPullCount = 0;
    gSoakDoneForPixel = false;
    gSoakStartMs = 0;
    gLastFinishCode = 0;
    gFinishSleepCount = 0;
  }
  if (newState == State::SESSION) {
    gSessionPullCount = 0;
    gSessionPullSeen = false;
  }

  state = newState;
  if (state == State::PREHEAT) {
    gSoakDoneForPixel = false;
  }
}

// ====================================================================
//  PWM / GRZAŁKA
// ====================================================================

void applyHeaterPWM(float pwm) {
  // Najpierw globalny błąd bezpieczeństwa
  if (safetyCriticalError || gaugeFaultActive) {
    pwm = 0.0f;
  }

  // Grzać wolno TYLKO w PREHEAT lub SESSION
  if (!isStateAllowedToHeat()) {
    pwm = 0.0f;
  }

  pwm = clampFloat(pwm, 0.0f, 1.0f);

  // ramp-up limit: ogranicz przyrost w górę, spadki bez limitu (szybka reakcja)
  static float lastPwmCmd = 0.0f;
  float limitedPwm = pwm;
  if (pwm > lastPwmCmd + PWM_MAX_DELTA_UP) {
    limitedPwm = lastPwmCmd + PWM_MAX_DELTA_UP;
  }
  heaterPWM = limitedPwm;
  lastPwmCmd = limitedPwm;

  int out = int(limitedPwm * 255.0f + 0.5f);

  bool prevHeaterOn = heaterOn;
#ifdef ESP32
  ledcWrite(HEATER_PWM_CHANNEL, out);
#else
  analogWrite(PIN_HEATER_PWM, out);
#endif
  heaterOn = (out > 0);

  // wykrywanie startu / końca grzania
  if (heaterOn && !prevHeaterOn) {
    heatingStartMs   = gNow;
    heatingOnStartMs = gNow;
    lastHeaterOffMs  = 0;
    socRestReady     = false;
  }
  if (!heaterOn && prevHeaterOn) {
    lastHeaterOffMs   = gNow;
    socRestReady      = false;
    if (heatingOnStartMs != 0) {
      heatingOnAccumMs += gNow - heatingOnStartMs;
      heatingOnStartMs = 0;
    }
  }
}

// ====================================================================
//  STATE MACHINE – URUCHOMIENIE HANDLERÓW
// ====================================================================

// ====================================================================
//  SETUP
// ====================================================================

void setup() {
  VDBG_INIT();
  pinMode(PIN_HEATER_PWM,    OUTPUT);
  pinMode(PIN_BUTTON_START,  INPUT_PULLUP);
  pinMode(PIN_LED_STATUS,    OUTPUT);

  digitalWrite(PIN_LED_STATUS, LOW);
  heaterOn  = false;
  heaterPWM = 0.0f;
#ifdef ESP32
  neoPixelBegin();
#endif
#ifdef ESP32
  ledcSetup(HEATER_PWM_CHANNEL, HEATER_PWM_FREQ_HZ, HEATER_PWM_RES_BITS);
  ledcAttachPin(PIN_HEATER_PWM, HEATER_PWM_CHANNEL);
  ledcWrite(HEATER_PWM_CHANNEL, 0);
#else
  analogWrite(PIN_HEATER_PWM, 0);
#endif

#ifdef ESP32
  // Krótki delay na stabilizację po resecie (minimalny)
  blockingWaitMs(20);
#endif

  // Inicjalne timestampy czujników, żeby uniknąć fałszywego "stale" na starcie
  uint32_t nowMs = millis();
  lastTempSampleMs = nowMs;
  lastPressureSampleMs = nowMs;

  VDBG("Sterownik startuje...\n");
#ifdef ESP32
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  VDBG("Wake cause: %d\n", (int)wakeup_reason);
  if (gLastFinishCode == 0) {
    gFinishSleepCount = 0;
  }
  wakeUpFromDeepSleep();
#endif

  #ifdef ESP32
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setTimeOut(1000); // 1 s timeout I2C na wypadek zawieszenia magistrali
  #else
    Wire.begin();
  #endif

  // Wczytaj stan baterii z NVS (SOC, sessionsLeft, R, avgE) zanim ruszy logika
  initBatteryPersistence();
  errorLogInit();

  // Konfiguracja pozostałych pinów na INPUT_PULLDOWN (oszczędność w deep sleep)
#ifdef ESP32
  // Nie dotykaj pinów używanych aktywnie (heater/fan/MAX6675/charger); reszta na pulldown
  pinMode(GPIO_18, INPUT_PULLDOWN);
  pinMode(GPIO_17, INPUT_PULLDOWN);
  pinMode(GPIO_16, INPUT_PULLDOWN);
  pinMode(GPIO_12, INPUT_PULLDOWN);
  pinMode(GPIO_11, INPUT_PULLDOWN);
  pinMode(GPIO_06, INPUT_PULLDOWN);
  pinMode(GPIO_01, INPUT_PULLDOWN);
  pinMode(QMI_INT1_PIN, INPUT_PULLDOWN);
#endif

  initPressureSensor();
  bool initialHudFlip = false;
#ifdef ESP32
  initialHudFlip = gHudFlipRtc;
  max6675Init();
#else
  max6675Init();
#endif
#ifdef ESP32
  motionReady = initMotionSensor();
  lastMotionTime = millis();
  if (motionReady) {
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    bool got = false;
    constexpr uint32_t HUD_ORIENT_TIMEOUT_MS = 40;
    uint32_t tStart = millis();
    while ((millis() - tStart) < HUD_ORIENT_TIMEOUT_MS) {
      if (qmi.getDataReady() && qmi.getAccelerometer(ax, ay, az)) {
        got = true;
        break;
      }
      delay(2);
    }
    if (!got && qmi.getAccelerometer(ax, ay, az)) {
      got = true;
    }
    if (got) {
      qmiAcc.x = ax;
      qmiAcc.y = ay;
      qmiAcc.z = az;
      prevAx = ax;
      prevAy = ay;
      prevAz = az;
      constexpr float HUD_FLIP_DEADBAND_G = 0.08f;
      if (ax <= -HUD_FLIP_DEADBAND_G) {
        initialHudFlip = true;
      } else if (ax >= HUD_FLIP_DEADBAND_G) {
        initialHudFlip = false;
      }
      gHudFlipRtc = initialHudFlip;
    }
  }
#endif
  ChargeHud::init(initialHudFlip);

#ifdef ESP32
  // Fan PWM na razie nieużywany – pin zostaje w spoczynku
  pinMode(PIN_FAN_PWM, OUTPUT);
  digitalWrite(PIN_FAN_PWM, LOW);
#endif

#ifdef ESP32
  // Watchdog sprzętowy – resetuje MCU jeśli loop się zatrzyma
  constexpr int WDT_TIMEOUT_SEC = 2;

  esp_err_t wdtErr = esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
  if (wdtErr != ESP_OK && wdtErr != ESP_ERR_INVALID_STATE) {
    VDBG("TWDT init error: %d\n", (int)wdtErr);
  }

  esp_err_t addErr = esp_task_wdt_add(NULL);

  if (addErr == ESP_OK || addErr == ESP_ERR_INVALID_STATE) {
    gWdtArmed = true; // karmimy WDT w blockingWaitMs
    if (addErr == ESP_ERR_INVALID_STATE) {
      VDBG("TWDT already added, reusing\n");
    }
  } else {
    VDBG("TWDT add error: %d\n", (int)addErr);
  }
#endif

  // Sprawdzenie połączenia z MAX17043 (bez nieskończonej pętli)
  bool gaugeConnected = false;
  constexpr uint8_t MAX17043_INIT_RETRIES = 2;

  for (uint8_t attempt = 0; attempt < MAX17043_INIT_RETRIES; ++attempt) {
    if (isMAX17043Connected()) {
      gaugeConnected = true;
      break;
    }
    // krótkie mrugnięcia zamiast blokującej pętli (na ESP32 unikamy WDT loop)
    digitalWrite(PIN_LED_STATUS, HIGH);
    blockingWaitMs(20);
    digitalWrite(PIN_LED_STATUS, LOW);
    blockingWaitMs(20);
  }

  if (gaugeConnected) {
    // Reset algorytmu + RCOMP dostosowany do P50B
    max17043PowerOnReset();
    blockingWaitMs(200); // po POR ~125 ms na pierwszy pomiar
    max17043SetRcomp(MAX17043_RCOMP_TARGET);
    max17043QuickStart();
    blockingWaitMs(50);

    float initV   = V_cell;
    bool vOk   = max17043ReadVoltage(initV);
    bool socOk = false;
    recordGaugeReadResult(vOk);

    if (vOk) {
      V_cell = initV;
      V_rest = initV;
    }
    float socInit = voltageToSocP50B(V_rest);
    SOC_MAX = isfinite(socInit) ? socInit : 0.0f;
  } else {
    gaugeFaultActive   = true;
    max17043ErrorCount = MAX17043_ERROR_MAX;
    V_cell   = 3.0f;
    V_rest   = 3.0f;
    SOC_MAX  = 0.0f;
    batteryDataReady = false;
    errorLogAdd(ErrorCode::GaugeMissing, V_cell, SOC_MAX);
    VDBG("MAX17043 not detected -> fault mode, heating disabled\n");
  }

  SOC_slow = SOC_MAX;
  SOC_fast = calculateSocFromVoltage(V_rest);
  if (!isfinite(gSocSlow) || (SOC_slow - gSocSlow) > 10.0f) {
    gSocSlow = SOC_slow;
  }

  loadCavgFromEEPROM();

  uint32_t now = millis();
  gNow               = now;
  lastLoopMs         = now;
  lastRestSampleMs   = now;
  lastUserActivityMs = now;
  preheatStartMs     = 0;
  lowBattBlinkActive = false;
  {
    bool prevStep = gDoStep;
    gDoStep = true;
    updateSessionsLeft();
    gDoStep = prevStep;
  }
  heatingStartMs     = 0;
  heatingOnStartMs   = 0;
  heatingOnAccumMs   = 0;
  lastHeaterOffMs    = 0;
  socRestReady       = false;
  lastPuffMs         = now;
  lastMotionMs       = now;
  safetyCriticalError = false;
  gDoStep            = false;
  lastBatteryReadMs  = 0;
  sessionCtrl.begin(now);

  // Sygnalizacja poprawnego startu (krótki "puls" LED)
  digitalWrite(PIN_LED_STATUS, HIGH);
  blockingWaitMs(100);
  digitalWrite(PIN_LED_STATUS, LOW);

  VDBG("Setup OK. Start w stanie %s\n", stateToString(state));
}

// ====================================================================
//  LOOP – tylko wywołania voidów, logika zależna od stanu
// ====================================================================

void loop() {
  handleSerialCommands();

  updateTimebase();
  updateMotionActivity();
  serviceWatchdog();
  readInputs();
  maybeRestSampleWindow();
  updateSmartBatteryManager();
  logChargeGaugeRaw();
  updatePressureSensor();
  updateUsbPowerDetection();
  enforceChargePriority();
  autoStartOnLongPull();
  updateSocRestRecalc();
  sagAndVoltageProtection();
  updateFadeOut();
  sanityCheckBattery();   // NOWY KROK – prosty sanity check V/SOC
  safetyCheck();          // istniejąca logika bezpieczeństwa (w tym restart)
  updateSessionsLeft();
  calculateTtf();
  calculateTtnsi();
  runSmartSessionController();
  updateLowBattBlink();
  updateHudOrientation();
  updateNeoPixelModeFromState();
  updateUserInterface();
#ifdef DEBUG_LOG
  static uint32_t lastFastLog = 0;
  if (gNow - lastFastLog >= 250) {
    lastFastLog = gNow;
    bool upside = (qmiAcc.y < -0.6f);
    VDBG("LIVE: ACC[%.3f,%.3f,%.3f] UPSIDE=%d\n",
        qmiAcc.x, qmiAcc.y, qmiAcc.z,
        (qmiAcc.y <= UPSIDE_ENTER_THRESH) ? 1 : 0);
  }
  static uint32_t lastTempLogMs = 0;
  if (gTempLogEnabled && (gNow - lastTempLogMs >= 1000UL)) {
    lastTempLogMs = gNow;
    float tNow = readTemperatureC();
    if (isfinite(tNow)) {
      VDBG("TEMP: %.2fC\n", tNow);
    } else {
      VDBG("TEMP: NaN\n");
    }
  }
#endif
#ifdef ESP32
  neoPixelUpdate(gNow,
                 gPreheatProgressPx,
                 gLastSessionOutputs.pulldogRemainingMs,
                 gPullDetected,
                 gFlowNorm,
                 state == State::SESSION,
                 state == State::PREHEAT);
  if (gPendingDeepSleep && canSafelySleep()) {
    goToDeepSleep();
  }
#endif
}

// b@ta 1.01
