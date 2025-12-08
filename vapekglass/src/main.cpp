/*dupa
  Sterownik baterii 1S (np. Molicel P50B) z MAX17043 i BMS 16 A
  -------------------------------------------------------------
  Funkcje:fffffgggg
  - odczyt napięcia i SOC z MAX17043 (ModelGauge) z zabezpieczeniem I2C
  - filtr napięcia spoczynkowego V_rest (bez sagu)
  - detekcja sagu (V_rest - V_load) + miękka/twarda ochrona mocy
  - maszyna stanów: IDLE / PREHEAT / SESSION / LOW_BATT / CHARGE
  - uczący się licznik "ile sesji zostało" (ΔSOC + EMA + NVS/Preferences)
  - auto-deep-sleep po 10 s braku ruchu (WoM na QMI8658, wygaszanie pinów przed snem)
  - SOC po odpoczynku ogniwa (14 s) z paskiem postępu
  - zakończenie sesji: brak zaciągu + ruchu 10 s lub brak zaciągu 60 s
  - tryb CHARGE ma absolutny priorytet
  - stanowo zależna częstotliwość pętli + rzadsze odczyty MAX17043 w IDLE/CHARGE
  - debouncing przycisku (tymczasowo jako wejście, docelowo gesty/podciśnienie)
  - HUD ładowania na ST7789 (240x135), opcjonalny INA260
  - Wybudzanie ruchem (QMI8658 + EXT0), kalibracja progu
  - Termopara MAX6675 (piny D13/D10/D9) dla temperatury bloku
  - Wentylator na MOSFET (PWM LEDC na D8)
  - Komendy monitora szeregowego (115200):
      RESET  - czyści zapis C_avg (NVS), liczniki sesji też
      f/F    - ręczny toggle wentylatora ON/OFF (pełne PWM)
*/

#include <stdint.h>

// Stany aplikacji przeniesione przed auto-prototyping Arduino
enum class State : uint8_t {
  IDLE,
  PREHEAT,
  SESSION,
  LOW_BATT,
  COOLDOWN,
  CHARGE,
  FAULT
};

static const char* stateToString(State s) {
  switch (s) {
    case State::IDLE:     return "IDLE";
    case State::PREHEAT:  return "PREHEAT";
    case State::SESSION:  return "SESSION";
    case State::LOW_BATT: return "LOW_BATT";
    case State::COOLDOWN: return "COOLDOWN";
    case State::CHARGE:   return "CHARGE";
    case State::FAULT:    return "FAULT";
    default:              return "UNKNOWN";
  }
}

enum class UsbSource : uint8_t {
  NONE,
  PC,
  CHARGER
};

static const char* usbSourceToString(uint8_t sRaw) {
  UsbSource s = static_cast<UsbSource>(sRaw);
  switch (s) {
    case UsbSource::NONE:    return "NONE";
    case UsbSource::PC:      return "PC";
    case UsbSource::CHARGER: return "CHARGER";
    default:                 return "UNKNOWN";
  }
}

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "SmartSessionController.h"
#include <Adafruit_BMP280.h>
#include "charge_hud.h"
#include "neopixel_hud.h"
#ifdef ESP32
#include "esp32-hal-ledc.h"
#endif
#ifdef ESP32
#include <SensorQMI8658.hpp>
#include <driver/rtc_io.h>
#include <esp_sleep.h>
#endif

#ifndef ENABLE_SMART_SESSION_CONTROLLER
#define ENABLE_SMART_SESSION_CONTROLLER 1
#endif

#ifdef ESP32
  #include <Preferences.h>
  #include <esp_task_wdt.h>
  #include <esp_system.h>
#endif

// SensorLib też definiuje DBG/DBG_INIT – wyczyść, aby użyć własnych makr logujących
#ifdef DBG
#undef DBG
#endif
#ifdef DBG_INIT
#undef DBG_INIT
#endif

// ====================================================================
//  DEBUG
// ====================================================================

// Odkomentuj, aby włączyć logi na Serial
#define DEBUG_LOG

#ifdef DEBUG_LOG
constexpr bool DEBUG_ENABLED = true;
#else
constexpr bool DEBUG_ENABLED = false;
#endif

#ifdef DEBUG_LOG
void initDebugSerial() {
  static bool dbgStarted = false;
  if (dbgStarted) return;
  Serial.begin(115200);
  delay(200); // daj hostowi chwilę na zestawienie CDC
  Serial.printf("DEBUG START @%lu ms\n", (unsigned long)millis());
  dbgStarted = true;
}
#else
void initDebugSerial() {}
#endif

#define DBG_INIT() do { if (DEBUG_ENABLED) initDebugSerial(); } while (0)
#define DBG(...) do { if (DEBUG_ENABLED) { initDebugSerial(); Serial.printf(__VA_ARGS__); Serial.flush(); } } while (0)

// ====================================================================
//  KONFIGURACJA SPRZĘTOWA
// ====================================================================

// PWM do MOSFET-a grzałki
constexpr uint8_t PIN_HEATER_PWM    = 5;
#ifdef ESP32
constexpr uint8_t  HEATER_PWM_CHANNEL  = 0;
constexpr uint32_t HEATER_PWM_FREQ_HZ  = 20000;
constexpr uint8_t  HEATER_PWM_RES_BITS = 8;
#endif

// PWM wentylatora (MOSFET) – D8
constexpr uint8_t PIN_FAN_PWM       = 8;
#ifdef ESP32
constexpr uint8_t  FAN_PWM_CHANNEL  = 1;
constexpr uint32_t FAN_PWM_FREQ_HZ  = 20000;
constexpr uint8_t  FAN_PWM_RES_BITS = 8;
#endif

// MAX6675 (termopara)
constexpr uint8_t MAX6675_SCK = 36; // SCK
constexpr uint8_t MAX6675_CS  = 18; // CS
constexpr uint8_t MAX6675_SO  = 37; // MISO

// Sterowanie ręczne wentylatora (komenda 'f'/'F')
bool     gFanManualOverride = false;
uint32_t gFanOverrideUntilMs = 0;

// Przycisk start/stop sesji / wybudzanie (GPIO0 = BOOT na devkicie, RTC dla EXT0)
constexpr uint8_t PIN_BUTTON_START  = 0;

// Wejście wykrywania ładowarki (np. HIGH = podłączona ładowarka)
constexpr uint8_t PIN_CHARGER_SENSE = 15;

// I2C dla czujników (BMP280) – ESP32-S3: SDA=42, SCL=41
constexpr int PIN_I2C_SDA = 42;
constexpr int PIN_I2C_SCL = 41;

// QMI8658 WoM / wake + pin list do wygaszania
#ifdef ESP32
constexpr int QMI_INT1_PIN    = 3;   // EXT0 wake (INT1 QMI)
constexpr int TFT_I2C_POWER   = 21;  // zasilanie I2C/TFT (RTC)
constexpr int TFT_CS_PIN      = 7;   // TFT CS (RTC)
constexpr int TFT_BACKLIGHT   = 45;  // TFT BL (CPU)
constexpr int TFT_DC_PIN      = 39;  // TFT DC (CPU)
constexpr int TFT_RESET_PIN   = 40;  // TFT RST (CPU)
constexpr int GPIO_18         = 18;
constexpr int GPIO_17         = 17;
constexpr int GPIO_16         = 16;
constexpr int GPIO_15         = 15;
constexpr int GPIO_13         = 13;
constexpr int GPIO_12         = 12;
constexpr int GPIO_11         = 11;
constexpr int GPIO_10         = 10;
constexpr int GPIO_09         = 9;
constexpr int GPIO_06         = 6;
constexpr int GPIO_05         = 5;
constexpr int GPIO_08         = 8;
constexpr int GPIO_01         = 1;

// Piny do wyłączenia (RTC) w deep sleep – tylko 0..21
const gpio_num_t PINS_TO_SHUTDOWN_RTC[] = {
  (gpio_num_t)TFT_I2C_POWER,
  (gpio_num_t)TFT_CS_PIN,
  (gpio_num_t)GPIO_18, (gpio_num_t)GPIO_17, (gpio_num_t)GPIO_16, (gpio_num_t)GPIO_15,
  (gpio_num_t)GPIO_13, (gpio_num_t)GPIO_12, (gpio_num_t)GPIO_11,
  (gpio_num_t)GPIO_10, (gpio_num_t)GPIO_09, (gpio_num_t)GPIO_06,
  (gpio_num_t)GPIO_05, (gpio_num_t)GPIO_08, (gpio_num_t)GPIO_01,
};
const int NUM_PINS_TO_SHUTDOWN_RTC = sizeof(PINS_TO_SHUTDOWN_RTC) / sizeof(PINS_TO_SHUTDOWN_RTC[0]);

// Piny CPU (>21) do zgaszenia przed snem (LOW + INPUT_PULLDOWN)
const gpio_num_t PINS_TO_SHUTDOWN_CPU[] = {
  (gpio_num_t)TFT_BACKLIGHT,  // 45
  (gpio_num_t)PIN_I2C_SDA,    // 42
  (gpio_num_t)PIN_I2C_SCL,    // 41
  (gpio_num_t)TFT_DC_PIN,     // 39
  (gpio_num_t)TFT_RESET_PIN,  // 40
};
const int NUM_PINS_TO_SHUTDOWN_CPU = sizeof(PINS_TO_SHUTDOWN_CPU) / sizeof(PINS_TO_SHUTDOWN_CPU[0]);
#endif

// MAX17043 – adres I2C
constexpr uint8_t MAX17043_I2C_ADDR = 0x36;

// LED do sygnalizacji błędów / statusu
#ifndef LED_BUILTIN
  #define LED_BUILTIN 2
#endif
constexpr uint8_t PIN_LED_STATUS = LED_BUILTIN;

// ====================================================================
//  STANY LOGICZNE
// ====================================================================

State state = State::IDLE;

SessionController sessionCtrl;
SessionOutputs    gLastSessionOutputs;

bool  gFireButtonPressEvent = false;
bool  gFireButtonHeldState  = false;
bool  gPullDetected         = false;
float gFlowNorm             = 0.0f;
constexpr float SESSION_TEMP_TARGET_C = 280.0f;  // bazowa temp. sesji (°C)
float gSessionTempTargetC   = SESSION_TEMP_TARGET_C;
int   gSessionPullCount     = 0;       // ile pulli w bieżącej sesji
UsbSource gUsbSource        = UsbSource::NONE;
float     gUsbPowerLastW    = NAN;
uint32_t  gUsbLastSampleMs  = 0;
float     gTtfSec           = NAN; // czas do ~95% (sekundy) podczas ładowania
float     gPreheatProgressPx = 0.0f; // progres preheatu do NeoPixela
float     gTtnsiSec         = NAN; // czas do kolejnej pełnej sesji (ładowanie)

Adafruit_BMP280 bmp280Sensor;
bool            bmp280Ready = false;
#ifdef ESP32
SensorQMI8658   qmi;                  // QMI8658 do WoM/deep sleep
IMUdata         qmiAcc{};
IMUdata         qmiGyro{};
float           prevAx = 0.0f, prevAy = 0.0f, prevAz = 0.0f;
bool            motionReady = false;
#endif
uint32_t        dbgLastHeartbeatMs = 0;

#ifdef ESP32
static unsigned long lastMotionTime = 0;
static const float NOISE_THRESHOLD = 0.03f; // g (margines ~3% żeby drobne błędy nie wyłączały)
static const float UPSIDE_Y_THRESH = -0.9f;  // Y poniżej ~-0.9g => uznaj "odwrócone"
#endif

// ====================================================================
//  PARAMETRY OGNIWA / PROGI
// ====================================================================

constexpr float V_FULL       = 4.20f;
constexpr float V_EMPTY_LOAD = 3.00f;
constexpr float V_EMPTY_REST = 3.20f;
constexpr float BATTERY_USABLE_WH_EST = 15.0f; // zgodne z SmartSessionController

constexpr float SAG_SOFT     = 0.70f;
constexpr float SAG_HARD     = 0.90f;

constexpr float SOC_LOW          = 20.0f;
constexpr float SOC_CRITICAL     = 7.0f;
constexpr float SOC_RESERVE      = SOC_CRITICAL;

// Histereza dla niskiego napięcia / SOC,
// żeby nie "klikać" między stanami na granicy progu.
constexpr float V_REST_LOW_ENTER = 3.30f; // wejście w LOW_BATT / blokada startu
constexpr float V_REST_LOW_EXIT  = 3.35f; // wyjście / pozwolenie na start

constexpr float SOC_CRIT_ENTER   = SOC_CRITICAL; // wejście w LOW_BATT
constexpr float SOC_CRIT_EXIT    = 7.5f;         // minimalny SOC do startu sesji

constexpr float R_COIL       = 0.50f;  // Ω (podglądowo)
constexpr float I_MAX_BMS    = 16.0f;  // A

// ====================================================================
//  PODCIŚNIENIE / PRZEPŁYW (czujnik ciśnienia)
// ====================================================================

constexpr float FLOW_DELTA_P_MAX_PA        = 1000.0f; // ~10 mbar = jeszcze trudniej dobić do 1.0
constexpr float FLOW_BASELINE_ALPHA        = 0.05f;   // szybsze doganianie bazowego ciśnienia
constexpr float FLOW_FILTER_ALPHA          = 1.0f;    // filtr IIR na flowNorm (maks. szybka reakcja)
constexpr float FLOW_ACTIVITY_THRESHOLD    = 0.044f;  // przeskalowane 0.07
constexpr float FLOW_DETECT_THRESHOLD      = 0.0125f; // przeskalowane 0.02
constexpr uint32_t FLOW_RELEASE_HOLD_MS    = 0;       // histereza zwolnienia zaciągu (natychmiastowe gaśnięcie pull)
constexpr float FLOW_PULL_UNDER_ON         = 0.0125f; // niewykorzystywane w prostym trybie progowym (przeskalowane)
constexpr float FLOW_PULL_UNDER_OFF        = 0.009f;  // niewykorzystywane w prostym trybie progowym (przeskalowane)
constexpr uint8_t PULL_DEBOUNCE_ON         = 1;       // ile kolejnych próbek poniżej progu, by uznać pull
constexpr uint8_t PULL_DEBOUNCE_OFF        = 1;       // ile kolejnych próbek powyżej progu, by puścić pull
constexpr float AUTO_START_FLOW_MIN        = 0.075f;    // przeskalowane 0.12 (wyżej niż próg pull)
constexpr uint32_t AUTO_START_HOLD_MS      = 200;      // czas ciągłego pulla wymagany do auto-startu

// ====================================================================
//  SANITY CHECK – PROGI AWARYJNE DLA NAPIĘCIA I SOC
// ====================================================================

constexpr float V_CELL_MIN_SANITY      = 2.5f;   // poniżej = nielogiczne, twardy błąd
constexpr float V_CELL_MAX_SANITY      = 4.5f;   // powyżej = nielogiczne, twardy błąd

constexpr float SOC_GAUGE_MIN_SANITY   = 0.0f;   // MAX17043 nie powinien zejść poniżej 0%
constexpr float SOC_GAUGE_MAX_SANITY   = 110.0f; // safety margin powyżej 100%


// ====================================================================
//  TIMING / FILTRY / SLEEP
// ====================================================================

// bazowy krok dla safety (podczas grzania)
constexpr uint32_t LOOP_DT_MS              = 50;    // ~20 Hz

constexpr float    ALPHA_VREST             = 0.2f;
constexpr float    BETA_SOC_SLOW           = 0.1f;

constexpr uint32_t REST_SAMPLE_INTERVAL_MS = 250;
constexpr uint32_t REST_SAMPLE_DURATION_MS = 5;

constexpr uint32_t PREHEAT_TIME_MS         = 30000;
constexpr uint32_t FADEOUT_TIME_MS         = 2000;
constexpr uint32_t LOWV_CUT_HOLD_MS        = 80;

// SOC po odpoczynku ogniwa – opóźnienie (cooldown)
constexpr uint32_t SOC_REST_RECALC_DELAY_MS   = 14000; // 14 s – pełne „uspokojenie” ogniwa po grzaniu
constexpr uint32_t SOC_RECOVERY_MS            = 15000; // okno „recovery” po obciążeniu (ignorujemy fałszywe wzrosty SOC)
constexpr uint32_t SLEEP_TIMEOUT_MS           = 10000; // brak ruchu -> deep sleep
constexpr int      WOM_THRESHOLD_MG           = 100;   // próg WoM (mg)

// ====================================================================
//  SESJE – EMA ΔSOC
// ====================================================================

float C_avg = 5.0f;  // średni koszt sesji w %

constexpr float LAMBDA_C      = 0.1f;
constexpr float LAMBDA_SESSION_DURATION = 0.2f;
constexpr float C_MIN         = 1.0f;
constexpr float C_MAX         = 15.0f;

constexpr float DELTA_SOC_MIN = 0.5f;
constexpr float DELTA_SOC_MAX = 20.0f;

float    SOC_start_session = 0.0f;
float    SOC_end_session   = 0.0f;
uint32_t sessionStartMs    = 0;
float    gLastSessionDuration_s = NAN;
float    gAvgSessionDuration_s  = NAN;
bool     gSessionLearningActive = false;
constexpr float PREHEAT_TEMP_LIMIT_PIXEL_C = 280.0f; // zgodny z kontrolerem, do bramkowania NeoPixela
constexpr float SESSION_TEMP_AFTER_PULL_C  = 280.0f; // bazowy cel w sesji (dalsze korekty per pull)

// ====================================================================
//  ZMIENNE BATERII
// ====================================================================

float V_cell   = 0.0f;
float V_rest   = 3.8f;
float V_load   = 3.8f;
float sag      = 0.0f;
constexpr uint8_t MAX17043_ERROR_MAX = 3; // ile kolejnych błędów zanim uznamy fault
uint8_t max17043ErrorCount  = 0;
bool    gaugeFaultActive    = false;
bool    batteryDataReady    = false; // true po pierwszym poprawnym odczycie MAX17043

float SOC_MAX  = 100.0f;  // z MAX17043
float SOC_slow = 100.0f;  // wolny filtr (z gauge)
float SOC_fast = 100.0f;  // z napięcia spoczynkowego
bool  gSoakDoneForPixel = false; // true po zakończeniu soak i wejściu w sesję
uint32_t gSoakStartMs   = 0;     // kiedy weszliśmy w soak
// Dodatkowe zmienne do filtra smart-SOC
static float    gBiosSoc        = -1.0f; // przefiltrowany, „ładny” SOC do UI
static uint32_t gLastLoadMs     = 0;     // ostatni moment pod dużym obciążeniem
static bool     gWasCharging    = false; // detekcja plug/unplug ładowarki
float gBattInternalRes          = 0.035f; // [Ohm] szacowana rezystancja DC (bateria+ścieżki)

// Twardy limit temperatury z termopary (odcięcie grzania)
constexpr float TEMP_HARD_CUTOFF_C = 400.0f;
// Twardy limit prądu z INA260 (odcięcie grzania)
constexpr float INA_HARD_CUTOFF_A = 14.5f;
constexpr float BAT_CAPACITY_AH   = 5.0f;  // do kalkulacji TTF
constexpr float TTF_TARGET_SOC_PCT = 95.0f;
constexpr float TTF_AVG_CHARGE_V   = 4.65f;

// ====================================================================
//  SAFETY LIMITS
// ====================================================================

bool safetyCriticalError = false;

// ====================================================================
//  KONIEC SESJI (gesty / zaciąg)
// ====================================================================

// ====================================================================
//  ZMIENNE CZASU / PĘTLI
// ====================================================================

uint32_t gNow       = 0;     // aktualny czas millis()
bool     gDoStep    = false; // czy w tej iteracji wykonujemy logikę (wg; stanu)
uint32_t lastLoopMs = 0;
bool     gWdtArmed  = false; // czy watchdog został uzbrojony (ESP32)

// ====================================================================
//  ZMIENNE GRZAŁKI / CZAS / SLEEP / LED / UI
// ====================================================================

bool     heaterOn           = false;
float    heaterPWM          = 0.0f;
uint32_t lastRestSampleMs   = 0;

bool     lowVCutActive      = false;
uint32_t lowVCutStartMs     = 0;

bool     fadeActive         = false;
uint32_t fadeStartMs        = 0;
uint32_t fadeDurationMs     = 0;
float    fadeStartPWM       = 0.0f;
State    fadeNextState      = State::IDLE;
bool     fadeCallEndSession = false;

bool     restSampleActive   = false;
uint32_t restSampleEndMs    = 0;
float    restSamplePrevPWM  = 0.0f;

uint32_t lastUserActivityMs = 0;
uint32_t lastTempSampleMs   = 0;
uint32_t lastPressureSampleMs = 0;
bool     gSessionPullSeen   = false;
uint32_t gSessionEnterMs    = 0;
uint32_t gLastPullEventMs   = 0;
uint32_t gUpsideStartMs     = 0;
bool     gUpsideLock        = false;
uint32_t gFirstPullMs       = 0;  // znacznik pierwszego pulla w bieżącej sesji
void autoDeepSleepOnSessionNoPull();

// PREHEAT – znacznik startu podgrzewania
uint32_t preheatStartMs     = 0;

// LED – jednorazowe mrugnięcie „LOW BATT”
bool     lowBattBlinkActive   = false;
uint32_t lowBattBlinkStartMs  = 0;
constexpr uint32_t LOWBATT_BLINK_MS = 100;

// Ramp limit dla PWM – pełny skok w jednym kroku (1.0 = bez ograniczenia)
constexpr float PWM_MAX_DELTA_UP = 1.0f;

// UI / sesje
int gSessionsLeft = 0;      // szacowana liczba pozostałych sesji (obliczana)
uint32_t gSessionCount = 1; // liczba odbytych sesji (persist)

// HEATING / REST-SOC
uint32_t heatingStartMs     = 0;   // kiedy zaczęło się grzanie w danej sesji
uint32_t heatingOnStartMs   = 0;   // początek aktualnego okresu grzania (dla limitu ciągłego)
uint32_t heatingOnAccumMs   = 0;   // suma grzania w bieżącej sesji (liczy przerwy na rest-sample)
uint32_t lastHeaterOffMs    = 0;   // kiedy grzałka przestała grzać
bool     socRestReady       = false; // czy SOC został przeliczony po odpoczynku

// INPUT (zaciąg / ruch)
uint32_t lastPuffMs         = 0;  // ostatni zaciąg (podciśnienie)
uint32_t lastMotionMs       = 0;  // ostatni istotny ruch (gyro/acc)

// Żądania sterowania (docelowo z gestów/podciśnienia)
  bool gStartRequested = false;
  bool gStopRequested  = false;

// Czujnik ciśnienia / flow
float    pressureRawPa             = NAN;
float    pressureBaselinePa        = NAN;
bool     pressureBaselineReady     = false;
float    pressureBaselineSum       = 0.0f;
uint8_t  pressureBaselineCount     = 0;
uint32_t pressureBaselineLastMs    = 0;
float    flowNormRaw               = 0.0f;
uint32_t flowBelowThresholdSinceMs = 0;
uint8_t  pullCntOn = 0;
uint8_t  pullCntOff = 0;
void resetPressureBaseline();

// Pomiary baterii – ograniczanie częstotliwości
uint32_t lastBatteryReadMs  = 0;
float    gBatteryCycles     = 4.0f; // szacowana liczba ekwiwalentnych cykli

// ====================================================================
//  NVS Preferences – C_avg (ESP32) / stub dla innych
// ====================================================================

#ifdef ESP32
Preferences prefs;
constexpr const char* PREF_NAMESPACE = "cfg";
constexpr const char* PREF_KEY_CAVG  = "cavg";
constexpr const char* PREF_KEY_SCNT  = "scnt";
constexpr const char* PREF_KEY_CYC   = "cyc";

void loadCavgFromEEPROM() {
  if (!prefs.begin(PREF_NAMESPACE, true)) return;
  float savedCavg = prefs.getFloat(PREF_KEY_CAVG, NAN);
  uint32_t savedCnt = prefs.getUInt(PREF_KEY_SCNT, 1);
  float savedCycles = prefs.getFloat(PREF_KEY_CYC, NAN);
  prefs.end();
  if (!isnan(savedCavg) && savedCavg >= C_MIN && savedCavg <= C_MAX) {
    C_avg = savedCavg;
  }
  if (savedCnt == 0) savedCnt = 1;
  gSessionCount = savedCnt;

  if (!isnan(savedCycles) && savedCycles >= 0.0f && savedCycles < 10000.0f) {
    gBatteryCycles = savedCycles;
  } else {
    gBatteryCycles = 4.0f;
  }
}

void saveCavgToEEPROM() {
  if (!prefs.begin(PREF_NAMESPACE, false)) return;
  prefs.putFloat(PREF_KEY_CAVG, C_avg);
   prefs.putUInt(PREF_KEY_SCNT, gSessionCount);
  prefs.putFloat(PREF_KEY_CYC, gBatteryCycles);
  prefs.end();
}
#else
void loadCavgFromEEPROM() {}
void saveCavgToEEPROM() {}
#endif

// ====================================================================
//  OBSŁUGA NAPIĘCIA -> SOC (wersja uproszczona)
// ====================================================================

float calculateSocFromVoltage(float v) {
  if (v <= 3.10f) return 0.0f;
  if (v >= 4.20f) return 100.0f;

  if (v < 3.30f) return 10.0f * (v - 3.10f) / 0.20f;          // 0..10%
  if (v < 3.60f) return 10.0f + 15.0f * (v - 3.30f) / 0.30f;  // 10..25%
  if (v < 3.80f) return 25.0f + 25.0f * (v - 3.60f) / 0.20f;  // 25..50%
  if (v < 3.95f) return 50.0f + 25.0f * (v - 3.80f) / 0.15f;  // 50..75%
  return 75.0f + 25.0f * (v - 3.95f) / 0.25f;                 // 75..100%
}

// ====================================================================
//  MAX17043 – I2C + ERRORS
// ====================================================================

bool isMAX17043Connected() {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  return (Wire.endTransmission() == 0);
}

bool max17043ReadVoltage(float &outVoltage) {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x02); // VCELL
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t bytesReceived = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytesReceived < 2) {
    return false;
  }

  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  uint16_t raw = (uint16_t(msb) << 8) | lsb;
  uint16_t v12 = raw >> 4;
  float mv = v12 * 1.25f;
  outVoltage = mv / 1000.0f;
  return true;
}

bool max17043ReadSOC(float &outSoc) {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x04); // SOC
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t bytesReceived = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytesReceived < 2) {
    return false;
  }

  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  uint16_t raw = (uint16_t(msb) << 8) | lsb;
  outSoc = raw / 256.0f; // 8.8 fixed
  return true;
}

void max17043QuickStart() {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x06);
  Wire.write(0x40);
  Wire.write(0x00);
  Wire.endTransmission();
}

void applyHeaterPWM(float pwm);           // forward-deklaracje
void safeStateTransition(State newState); // forward-deklaracje
bool fireButtonEdge();
bool fireButtonIsHeld();
bool detectPull();
bool isUsbPlugged();
bool sensorFaultFlag();
bool lowBattWarnFlag();
bool lowBattCutFlag();
bool isChargerPresent();
float estimateBatteryCurrent();
float estimateBatteryPower();
float heaterPowerToPwm(float targetPowerW);
bool readChamberPressurePa(float &outPa);
void updatePressureSensor();
bool initPressureSensor();
float readTemperatureC(bool force = false);
void updateSocRestRecalc();
void updateActivityFromSensors(bool puffActive, bool motionActive);
void checkUpsideOrientation();
SessionInputs buildSessionInputs();
State mapVapeStateToLegacy(VapeState vapeState);
void applySmartSessionOutputs(const SessionOutputs &out);
void runSmartSessionController();
void updateSessionsLeft();
void max6675Init();
float max6675ReadCelsius();
void handleSerialCommands();
void autoStartOnLongPull();
void updateHudOrientation();
void wakeUpFromDeepSleep();
void goToDeepSleep();
bool initMotionSensor();
void checkUpsideOrientation();
void calculateTtf();
void calculateTtnsi();
float clampFloat(float x, float lo, float hi);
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

void recordGaugeReadResult(bool success) {
  if (success) {
    max17043ErrorCount = 0;
    gaugeFaultActive   = false;
    batteryDataReady   = true;
    return;
  }

  if (max17043ErrorCount < MAX17043_ERROR_MAX) {
    max17043ErrorCount++;
  }

  if (max17043ErrorCount >= MAX17043_ERROR_MAX && !gaugeFaultActive) {
    gaugeFaultActive = true;
    batteryDataReady = false;
    applyHeaterPWM(0.0f);
    safeStateTransition(State::LOW_BATT);
    DBG("GAUGE FAULT: MAX17043 read failed %u times -> stop heating\n", (unsigned)max17043ErrorCount);
  }
}

// ====================================================================
//  POMOCNICZE: MATH / BUTTON / PWM / CHARGER / LED / WAIT
// ====================================================================

float clampFloat(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

// MAX6675 – proste bit-bang SPI (nie wymaga biblioteki)
void max6675Init() {
  pinMode(MAX6675_SCK, OUTPUT);
  pinMode(MAX6675_CS, OUTPUT);
  pinMode(MAX6675_SO, INPUT);
  digitalWrite(MAX6675_CS, HIGH);
  digitalWrite(MAX6675_SCK, LOW);
}

float max6675ReadCelsius() {
  // Odczyt 16-bit: [15:3] temp * 0.25°C, bit2 = fault (otwarta termopara)
  digitalWrite(MAX6675_CS, LOW);
  delayMicroseconds(2);
  uint16_t v = 0;
  for (int i = 15; i >= 0; --i) {
    digitalWrite(MAX6675_SCK, HIGH);
    delayMicroseconds(2);
    v <<= 1;
    v |= (digitalRead(MAX6675_SO) & 0x1);
    digitalWrite(MAX6675_SCK, LOW);
    delayMicroseconds(2);
  }
  digitalWrite(MAX6675_CS, HIGH);

  if (v & 0x4) {
    return NAN; // błąd czujnika / otwarta termopara
  }

  v >>= 3;
  return v * 0.25f;
}

#ifdef DEBUG_LOG
// Loguj temperaturę z MAX6675 co ~250 ms na Serial
void logMax6675Temp() {
  // wyłączone – temp logowana w jednoliniowym statusie
}
#else
void logMax6675Temp() {}
#endif

// Komendy z portu szeregowego:
// - "RESET"    → czyści zapis C_avg (NVS) + zeruje uczenie sesji/liczniki w RAM
// - "f" / "F"  → ręczny toggle wentylatora ON/OFF (pełne PWM)
// - "o" / "O"  → wymuś start preheat (jak wciśnięcie przycisku)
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
        DBG("CMD: PREF reset (C_avg=%.2f, session reset, sessionCount=1)\n", C_avg);
      #else
        DBG("CMD: RESET ignored (no NVS on this target)\n");
      #endif
      } else if (up == "F") {
        gFanManualOverride = !gFanManualOverride;
        if (gFanManualOverride) {
          gFanOverrideUntilMs = 0; // nie wygasa
          DBG("CMD: fan override ON\n");
        } else {
          gFanOverrideUntilMs = 0;
          DBG("CMD: fan override OFF\n");
        }
      } else {
        DBG("CMD: unknown '%s'\n", up.c_str());
      }
      cmd = "";
    } else {
      if (cmd.length() < 32) cmd += c;
    }
  }
}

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

ButtonDebouncer buttonDebouncer;

bool fireButtonEdge() {
  bool edge = gFireButtonPressEvent;
  gFireButtonPressEvent = false;
  return edge;
}

bool fireButtonIsHeld() {
  return gFireButtonHeldState;
}

bool detectPull() {
  return gPullDetected;
}

bool sensorFaultFlag() {
  float t = readTemperatureC();
  bool tempFault = isnan(t) || t < -50.0f || t > 600.0f;
  bool bmpFault  = !bmp280Ready; // brak BMP traktujemy jako fault sensora
  return gaugeFaultActive || safetyCriticalError || tempFault || bmpFault;
}

bool lowBattWarnFlag() {
  bool lowSoc  = (SOC_slow <= SOC_LOW);
  bool lowVolt = (V_rest <= V_REST_LOW_ENTER);
  return lowSoc || lowVolt;
}

bool lowBattCutFlag() {
  bool criticalSoc   = (SOC_slow <= SOC_CRIT_ENTER);
  bool criticalVolt  = (V_rest <= V_EMPTY_REST);
  return lowVCutActive || criticalSoc || criticalVolt;
}

float estimateBatteryCurrent() {
  if (!heaterOn) {
    return 0.0f;
  }
  if (R_COIL <= 0.0f || V_load <= 0.0f || heaterPWM <= 0.0f) {
    return 0.0f;
  }

  // Dla PWM przyjmujemy RMS napięcia = V_load * sqrt(duty)
  float duty = clampFloat(heaterPWM, 0.0f, 1.0f);
  float vrms = V_load * sqrtf(duty);
  return vrms / R_COIL;
}

float estimateBatteryPower() {
  float battCurrent = estimateBatteryCurrent();
  return V_load * battCurrent;
}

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

void updateUsbPowerDetection() {
  static uint32_t lastCheckMs = 0;
  uint32_t now = millis();
  if (now - lastCheckMs < 100UL) return; // szybsze próbkowanie ~10 Hz
  lastCheckMs = now;

  // Detekcja USB tylko w stanach spoczynkowych (IDLE / CHARGE)
  if (state != State::IDLE && state != State::CHARGE) {
    if (gUsbSource != UsbSource::NONE || isfinite(gUsbPowerLastW)) {
      gUsbSource     = UsbSource::NONE;
      gUsbPowerLastW = NAN;
    }
    return;
  }

  float inaA = NAN, inaW = NAN;
  bool inaOk = ChargeHud::latestIna(inaA, inaW) && isfinite(inaW);

  // Jeśli długo nie ma nowych danych z INA – uznaj brak USB (szybkie gaśnięcie ikony)
  if (!inaOk) {
    if (gUsbSource != UsbSource::NONE && (gNow - gUsbLastSampleMs) > 200UL) {
      gUsbSource     = UsbSource::NONE;
      gUsbPowerLastW = NAN;
    }
    return;
  }

  gUsbPowerLastW   = fabsf(inaW); // bierzemy bezwzględną moc (kierunek nieistotny)
  gUsbLastSampleMs = gNow;

  // Prosty podział „na sztywno” z delikatną histerezą dla PC:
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

  gUsbSource = next;
  if (gUsbSource == UsbSource::NONE) {
    gUsbPowerLastW = NAN;
  }

#ifdef DEBUG_LOG
  if (prev != gUsbSource) {
    DBG("USB DETECT: %s (%.2f W)\n", usbSourceToString(static_cast<uint8_t>(gUsbSource)), gUsbPowerLastW);
  }
#endif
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
    // Brak surowych danych – utrzymaj poprzedni stan, nie skacz
    gTtnsiSec = smoothSec;
    return;
  }

  if (!isfinite(smoothSec)) {
    // Start: dodaj bufor, żeby licznik miał „z czego schodzić”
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

  if (smoothSec > 1800.0f) { // limit 30 min – inaczej nie pokazuj
    gTtnsiSec = NAN;
  } else {
    gTtnsiSec = smoothSec;
  }
}

bool isChargerPresent() {
  return (gUsbSource == UsbSource::CHARGER);
}

bool isUsbPlugged() {
  return (gUsbSource != UsbSource::NONE);
}

// ====================================================================
//  COOL PHASE / STATE HELPERS
// ====================================================================

bool isInCoolPhase() {
  // Cooldown po grzaniu: grzałka OFF, mamy timestamp OFF, jeszcze nie przeliczono SOC
  if (heaterOn) return false;
  if (lastHeaterOffMs == 0) return false;
  if (socRestReady) return false;
  if (isChargerPresent()) return false; // przy ładowaniu nie robimy "cool" logic
  return true;
}

bool isStateAllowedToHeat() {
  if (gaugeFaultActive) return false;
  return (state == State::PREHEAT || state == State::SESSION);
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
    gSessionTempTargetC = 280.0f; // bazowy cel startowy
  } else if (wasActive && !willBeActive) {
    gFirstPullMs = 0; // wyjście z sesji czyści licznik
  }

  DBG("State: %s -> %s, SOC: %.1f%%, V_rest: %.2fV\n",
      stateToString(state), stateToString(newState), SOC_slow, V_rest);

  if (state == State::SESSION && newState != State::SESSION) {
    gSessionEnterMs = 0;
  }
  if (newState == State::PREHEAT) {
    gSessionPullSeen = false;
    gSessionPullCount = 0;
    gSoakDoneForPixel = false;
    gSoakStartMs = 0;
  }
  if (newState == State::SESSION) {
    gSessionEnterMs = gNow;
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
//  BATTERY MEASUREMENTS / FILTRY (z ograniczeniem częstotliwości I2C)
// ====================================================================

void updateBatteryMeasurements() {
  if (!gDoStep) return;

  // Tempo odczytów MAX17043 zależne od stanu
  uint32_t minInterval = 0;
  if (state == State::PREHEAT || state == State::SESSION || heaterOn || isInCoolPhase()) {
    minInterval = 0;
  } else if (state == State::CHARGE || state == State::IDLE || state == State::LOW_BATT) {
    minInterval = 5000UL;
  } else {
    minInterval = 1000UL;
  }
  if (minInterval > 0 && (gNow - lastBatteryReadMs) < minInterval) {
    return;
  }
  lastBatteryReadMs = gNow;

  // Odczyt gauge
  float rawV = V_cell;
  float rawSoc = SOC_MAX;
  bool voltageOk = max17043ReadVoltage(rawV);
  bool socOk     = max17043ReadSOC(rawSoc);
  recordGaugeReadResult(voltageOk && socOk);
  if (voltageOk) V_cell = rawV;
  if (socOk)     SOC_MAX = clampFloat(rawSoc, 0.0f, 100.0f);
  if (gaugeFaultActive) return;

  rawV   = V_cell;
  rawSoc = SOC_MAX;

  // ------------------------------------------------------------------
  // 1) Detekcja stanu: ładowanie / obciążenie / recovery / spoczynek
  // ------------------------------------------------------------------

  bool isCharging = isChargerPresent();

  // Obciążenie: aktywne grzanie lub duży prąd
  bool heavyLoad = heaterOn || gLastSessionOutputs.heaterEnable;

  bool isUnderLoad = heavyLoad;

  // Zapamiętaj ostatni moment dużego obciążenia
  if (isUnderLoad) {
    gLastLoadMs = gNow;
  }

  // Okno „recovery” – po puszczeniu przycisku napięcie wraca,
  // MAX17043 potrafi wtedy „oszukiwać” w górę.
  bool isRecovering = (!isUnderLoad &&
                       gLastLoadMs != 0 &&
                       (gNow - gLastLoadMs) < SOC_RECOVERY_MS);

  // Filtracja napięcia
  static float filteredV = 0.0f;
  if (filteredV == 0.0f) filteredV = rawV;
  else filteredV += (rawV - filteredV) * 0.2f;

  static float vRestEst = 0.0f;
  if (vRestEst == 0.0f) vRestEst = rawV;
  // V_rest aktualizujemy tylko, gdy ogniwo jest naprawdę „w spoczynku”
  if (!isUnderLoad && !isRecovering) {
    vRestEst += (rawV - vRestEst) * 0.05f; // powolny drift w spoczynku
  }

  // Inicjalizacja SOC filtra
  if (gBiosSoc < 0.0f) {
    gBiosSoc = rawSoc;
    SOC_slow = rawSoc;
    gWasCharging = isCharging;
  }

  // Detekcja zmiany stanu ładowania (plug/unplug)
  if (isCharging != gWasCharging) {
    // Przy podłączeniu ładowarki pozwólmy wynikowi szybciej „doskoczyć” w górę,
    // żeby UI szybko zareagowało na skok napięcia/SoC z MAX-a.
    if (isCharging && isfinite(rawSoc) && rawSoc > gBiosSoc) {
      gBiosSoc += (rawSoc - gBiosSoc) * 0.5f; // jednorazowy skok o 50% różnicy
    }
    gWasCharging = isCharging;
  }

  // ------------------------------------------------------------------
  // 2) Główna logika filtrowania SOC (smartphone-grade UX)
  // ------------------------------------------------------------------

  float targetSoc = isfinite(rawSoc) ? rawSoc : gBiosSoc;
  float alpha     = 0.0f; // 0.0 = beton, 1.0 = natychmiast

  if (isCharging) {
    // Ładowanie – chcemy widzieć postęp.
    // Wzrosty przyjmujemy dość szybko, spadki (błąd pomiaru) dużo wolniej.
    float diff = targetSoc - gBiosSoc;
    if (diff >= 0.0f) {
      alpha = 0.10f;          // szybciej akceptuj wzrosty na ładowarce
    } else {
      alpha = 0.02f;          // spadki na ładowarce bardzo powoli
    }

  } else if (isUnderLoad) {
    // Obciążenie (grzanie) – nie ufamy gauge'owi, zamrażamy SOC
    // i symulujemy powolne zużycie, żeby nie było „martwej” baterii.
    targetSoc = gBiosSoc - 0.005f; // ~0.1%/s przy 20 Hz
    alpha     = 1.0f;

  } else if (isRecovering) {
    // Recovery – napięcie odbija w górę, gauge potrafi zgłosić fałszywy wzrost.
    if (targetSoc > gBiosSoc) {
      // Wzrost w oknie recovery ignorujemy (trzymamy stary SOC).
      targetSoc = gBiosSoc;
      alpha     = 0.0f;
    } else if (targetSoc < gBiosSoc) {
      // Jeśli mimo recovery gauge pokazuje niżej – to prawdopodobnie realny spadek.
      alpha = 0.05f;
    }

  } else {
    // Spoczynek – telefon leży na stole
    float diff = targetSoc - gBiosSoc;
    if (diff < 0.0f) {
      // Normalne, powolne rozładowanie
      alpha = 0.05f;
    } else if (diff > 3.0f) {
      // Duża korekta w górę (np. korekta kalibracji gauge'a) – bardzo wolno
      alpha = 0.01f;
    } else {
      // Małe wzrosty w spoczynku ignorujemy (monotoniczne rozładowanie w UI)
      alpha = 0.0f;
    }
  }

  // Aplikacja filtra SOC
  if (alpha > 0.0f && isfinite(targetSoc) && isfinite(gBiosSoc)) {
    gBiosSoc += (targetSoc - gBiosSoc) * alpha;
  }

  // Clamp i przypisanie
  if (gBiosSoc > 100.0f) gBiosSoc = 100.0f;
  if (gBiosSoc < 0.0f)   gBiosSoc = 0.0f;
  SOC_slow = gBiosSoc;

  // Napięcia/sag
  V_rest = vRestEst;
  V_load = rawV;
  sag    = V_rest - V_load;

  SOC_fast = calculateSocFromVoltage(V_rest);

#ifdef DEBUG_LOG
  // Prosty log diagnostyczny do strojenia filtra baterii
  // (nie na każdą iterację: ograniczamy do ~1 logu / 2 s)
  static uint32_t lastBattLogMs = 0;
  if (gNow - lastBattLogMs >= 2000UL) {
    lastBattLogMs = gNow;
    DBG("BATT: rawV=%.3fV V_rest=%.3fV V_load=%.3fV sag=%.3fV rawSOC=%.1f%% slowSOC=%.1f%% state=%s charging=%d load=%d rec=%d\n",
        rawV, V_rest, V_load, sag, rawSoc, SOC_slow,
        stateToString(state), (int)isCharging, (int)isUnderLoad, (int)isRecovering);
  }
#endif

  // korekta FULL po długim czasie przy ~4.2 V
  static uint32_t fullTimerStart = 0;
  if (!heaterOn && (V_rest > (V_FULL - 0.05f))) {
    if (fullTimerStart == 0) {
      fullTimerStart = gNow;
    } else if (gNow - fullTimerStart > 300000UL) { // 5 min
      SOC_slow = 100.0f;
    }
  } else {
    fullTimerStart = 0;
  }
}

// ====================================================================
//  PODCIŚNIENIE / FLOW – CZUJNIK CIŚNIENIA
// ====================================================================

#if defined(__GNUC__)
__attribute__((weak))
#endif
bool readChamberPressurePa(float &outPa) {
  if (!bmp280Ready) {
    return false;
  }

  float pressurePa = bmp280Sensor.readPressure(); // zwraca Pa
  if (!isfinite(pressurePa) || pressurePa <= 0.0f) {
    return false;
  }

  outPa = pressurePa;
  return true;
}

bool initPressureSensor() {
  const uint8_t addresses[] = {0x76, 0x77};

  for (uint8_t addr : addresses) {
    if (bmp280Sensor.begin(addr)) {
      bmp280Sensor.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,   // temperatura
        Adafruit_BMP280::SAMPLING_X16,  // ciśnienie
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_1
      );
      bmp280Ready = true;
      DBG("BMP280 ready @ 0x%02X\n", addr);
      return true;
    }
  }

  bmp280Ready = false;
  DBG("BMP280 not detected (0x76/0x77)\n");
  return false;
}

#ifdef ESP32
bool initMotionSensor() {
  motionReady = false;
  bool ok = qmi.begin(Wire, QMI8658_L_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL) ||
            qmi.begin(Wire, QMI8658_H_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL);
  if (!ok) {
    Serial.println("[ERROR] Błąd: Nie znaleziono czujnika QMI8658. Wyłączam wake-on-motion.");
    return false;
  }

  qmi.configAccelerometer(
    SensorQMI8658::ACC_RANGE_4G,
    SensorQMI8658::ACC_ODR_125Hz,
    SensorQMI8658::LPF_MODE_0
  );
  qmi.enableAccelerometer();
  lastMotionTime = millis();
  prevAx = prevAy = prevAz = 0.0f;
  motionReady = true;
  DBG("QMI8658 runtime OK (ACC 4g @125Hz)\n");
  return true;
}

void wakeUpFromDeepSleep() {
  Serial.println("\n[DEBUG] Przywracanie pinów po deep sleep");
  // Odblokuj i zresetuj BACKLIGHT po sleep (był zatrzaśnięty w LOW)
  gpio_hold_dis((gpio_num_t)TFT_BACKLIGHT);
  gpio_reset_pin((gpio_num_t)TFT_BACKLIGHT);
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, LOW); // start od zgaszonego

  for (int i = 0; i < NUM_PINS_TO_SHUTDOWN_RTC; i++) {
    rtc_gpio_deinit(PINS_TO_SHUTDOWN_RTC[i]);
  }
  // Zasilanie LCD (RTC piny)
  pinMode(TFT_I2C_POWER, OUTPUT);
  digitalWrite(TFT_I2C_POWER, HIGH);
  pinMode(TFT_CS_PIN, OUTPUT);
  digitalWrite(TFT_CS_PIN, HIGH);
  // Piny LCD (CPU)
  pinMode(TFT_DC_PIN, OUTPUT);
  digitalWrite(TFT_DC_PIN, HIGH);
  pinMode(TFT_RESET_PIN, OUTPUT);
  digitalWrite(TFT_RESET_PIN, HIGH);
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, LOW); // zostaw podświetlenie wygaszone do czasu pełnego rysowania
  Serial.println("[DEBUG] LCD power/DC/RST przywrócone (BL wciąż LOW)");
  neoPixelFlashWarm(); // krótki ciepły błysk po wybudzeniu
  neoPixelUpdate(millis(), 0.0f); // pokaż błysk od razu
  delay(10);
}

void goToDeepSleep() {
  // Jeśli wykryto USB-PC, nie wchodzimy w deep sleep (utrzymuj komunikację)
  if (gUsbSource == UsbSource::PC) {
    DBG("[INFO] USB PC connected -> skip deep sleep\n");
    return;
  }

  // Logujemy bieżący stan i powód
  Serial.printf("\n[INFO] Brak ruchu. Deep Sleep... state=%s flow=%.2f pull=%d motionIdleMs=%lu\n",
                stateToString(state),
                gFlowNorm,
                gPullDetected ? 1 : 0,
                (unsigned long)(gNow - lastMotionMs));
  Serial.println("\n[INFO] Brak ruchu. Deep Sleep...");
  Serial.flush();
  delay(100);

#ifdef ESP32
  neoPixelSetMode(NeoPixelMode::Off);
  neoPixelPowerOffImmediate();
  Serial.println("[DEBUG] NeoPixel off before deep sleep");
#endif

  if (!qmi.begin(Wire, QMI8658_L_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL)) {
    qmi.begin(Wire, QMI8658_H_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL);
  }

  qmi.configWakeOnMotion(
    WOM_THRESHOLD_MG,
    SensorQMI8658::ACC_ODR_LOWPOWER_11Hz,
    SensorQMI8658::INTERRUPT_PIN_1,
    0
  );

  Wire.end();

  // CPU piny >21: LOW -> INPUT_PULLDOWN
  Serial.println("[DEBUG] Przełączanie pinów CPU (>21) na LOW/PULLDOWN.");
  // Totalne wygaszenie podświetlenia (TFT_BACKLIGHT): odpinamy PWM, wymuszamy LOW i zatrzaskujemy
  gpio_hold_dis((gpio_num_t)TFT_BACKLIGHT);            // pozwól na zmianę
  gpio_reset_pin((gpio_num_t)TFT_BACKLIGHT);           // odłącz LEDC/PWM
  gpio_set_direction((gpio_num_t)TFT_BACKLIGHT, GPIO_MODE_OUTPUT);
  gpio_set_pull_mode((gpio_num_t)TFT_BACKLIGHT, GPIO_PULLDOWN_ONLY);
  gpio_set_level((gpio_num_t)TFT_BACKLIGHT, 0);
  gpio_hold_en((gpio_num_t)TFT_BACKLIGHT);
  gpio_deep_sleep_hold_en(); // aktywuj trzymanie w deep sleep

  for (int i = 0; i < NUM_PINS_TO_SHUTDOWN_CPU; i++) {
    gpio_num_t pin = PINS_TO_SHUTDOWN_CPU[i];
    if (pin == (gpio_num_t)TFT_BACKLIGHT) continue; // BL już zrobiony
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    pinMode(pin, INPUT_PULLDOWN);
  }

  // RTC piny 0..21: RTC_OUTPUT LOW
  Serial.println("[DEBUG] Konfiguracja pinów RTC (0-21) na RTC_OUTPUT LOW.");
  for (int i = 0; i < NUM_PINS_TO_SHUTDOWN_RTC; i++) {
    gpio_num_t pin = PINS_TO_SHUTDOWN_RTC[i];
    rtc_gpio_init(pin);
    rtc_gpio_set_direction(pin, RTC_GPIO_MODE_OUTPUT_ONLY);
    rtc_gpio_set_level(pin, 0);
  }
  Serial.print("[DEBUG] ");
  Serial.print(NUM_PINS_TO_SHUTDOWN_RTC);
  Serial.println(" pinów przełączonych na RTC LOW.");

  esp_sleep_enable_ext0_wakeup((gpio_num_t)QMI_INT1_PIN, 1);
  esp_deep_sleep_start();
}
#endif

void updatePressureSensor() {
  if (!gDoStep) return;

  float samplePa = NAN;
  if (!readChamberPressurePa(samplePa) || !isfinite(samplePa)) {
    // Brak danych – powoli wygaszaj flowNorm i luzuj zaciąg.
    flowNormRaw = 0.0f;
    gFlowNorm   = gFlowNorm + FLOW_FILTER_ALPHA * (0.0f - gFlowNorm);
    lastPressureSampleMs = gNow; // traktuj brak próbki jako „odświeżone” by nie zadziałał stale-cut
    if (gPullDetected) {
      if (flowBelowThresholdSinceMs == 0) {
        flowBelowThresholdSinceMs = gNow;
      } else if (gNow - flowBelowThresholdSinceMs >= FLOW_RELEASE_HOLD_MS) {
        gPullDetected = false;
        flowBelowThresholdSinceMs = 0;
      }
    }
    return;
  }

  pressureRawPa = samplePa;

  // Baseline: po wybudzeniu/IDLE zbierz kilka próbek w odstępach i uśrednij
  if (!pressureBaselineReady) {
    bool idleState = (state == State::IDLE || state == State::LOW_BATT);
    if (idleState && !gPullDetected) {
      if (pressureBaselineLastMs == 0 || (gNow - pressureBaselineLastMs) >= 50) {
        pressureBaselineLastMs = gNow;
        pressureBaselineSum += samplePa;
        pressureBaselineCount++;
      }
      if (pressureBaselineCount >= 10) {
        pressureBaselinePa = pressureBaselineSum / (float)pressureBaselineCount;
        pressureBaselineReady = true;
        flowNormRaw = 0.0f;
        gFlowNorm   = 0.0f;
      }
    }
  }
  // Po wyznaczeniu baseline aktualizujemy go szybciej, gdy nie ma pulla (żeby deltaP wracała do zera)
  if (pressureBaselineReady && !gPullDetected) {
    pressureBaselinePa = pressureBaselinePa + 0.2f * (samplePa - pressureBaselinePa);
  }

  float deltaP = pressureBaselinePa - samplePa;
  if (!isfinite(deltaP) || deltaP < 0.0f) {
    deltaP = 0.0f;
  }

  flowNormRaw = clampFloat(deltaP / FLOW_DELTA_P_MAX_PA, 0.0f, 1.0f);
  gFlowNorm   = gFlowNorm + FLOW_FILTER_ALPHA * (flowNormRaw - gFlowNorm);
  lastPressureSampleMs = gNow;

#ifdef ESP32
  // Jeśli ciśnienie jest wyższe niż baseline o >1% pełnej skali przez 5 s w stanach pasywnych → deep sleep
  static uint32_t pressureHighSinceMs = 0;
  // Wyłączone usypianie na bazie ciśnienia (było podatne na fałszywe triggery)
  (void)pressureHighSinceMs;
#endif

  bool pullNow = (gFlowNorm >= FLOW_DETECT_THRESHOLD);
  updateActivityFromSensors(pullNow, false); // aktualizuj aktywność na każdej próbce, wykryj zbocze wewnątrz
  gPullDetected = pullNow;

#ifdef DEBUG_LOG
  static uint32_t lastPressureLogMs = 0;
  if (gNow - lastPressureLogMs >= 250UL) {
    lastPressureLogMs = gNow;
    DBG("FLOW: raw=%.1fPa base=%.1fPa flow=%.2f pull=%d\n",
        pressureRawPa,
        pressureBaselinePa,
        gFlowNorm,
        gPullDetected ? 1 : 0);
  }
#endif
}

// ====================================================================
//  SESJE – BEGIN / END / EMA
// ====================================================================

void beginSessionLearning() {
  SOC_start_session = SOC_slow;
  sessionStartMs    = gNow;
  heatingOnAccumMs  = 0;
  heatingOnStartMs  = 0;
  gSessionLearningActive = true;
  gFirstPullMs = 0;
}

void endSessionLearning() {
  if (!gSessionLearningActive) return; // już policzone
  gSessionLearningActive = false;
  SOC_end_session = SOC_slow;
  uint32_t dur = gNow - sessionStartMs;
  if (dur < 1000UL) return;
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
  saveCavgToEEPROM();
}

void updateSessionsLeft() {
  // Ograniczenie częstotliwości do kroków pętli
  if (!gDoStep) return;

  // Stabilny SOC (filtrowany)
  float currentSoc = SOC_slow;

  // Rezerwa licznikowa (trochę wyższa niż hard cut)
  constexpr float COUNT_RESERVE = SOC_RESERVE + 2.0f;

  float effectiveSoc = currentSoc - COUNT_RESERVE;
  if (effectiveSoc < 0.0f) effectiveSoc = 0.0f;

  // Koszt sesji w % baterii – obliczany z energii sesji
  float avgJ = gLastSessionOutputs.avgSessionEnergy_J;
  if (!isfinite(avgJ) || avgJ < 50.0f) {
    avgJ = 700.0f; // konserwatywne założenie startowe
  }
  float totalBatteryEnergyJ = BAT_CAPACITY_AH * 3.7f * 3600.0f;
  float costPerSessionPct = (avgJ / totalBatteryEnergyJ) * 100.0f;
  if (costPerSessionPct < 0.5f) costPerSessionPct = 0.5f; // unikaj dzielenia przez małe wartości

  float rawSessions = costPerSessionPct > 0.0f ? (effectiveSoc / costPerSessionPct) : 0.0f;

  // EMA wygładzające
  static float smoothedSessions = -1.0f;
  if (smoothedSessions < 0.0f || isnan(smoothedSessions)) {
    smoothedSessions = rawSessions;
  } else if (isfinite(rawSessions)) {
    const float ALPHA = 0.1f;
    smoothedSessions += (rawSessions - smoothedSessions) * ALPHA;
  }

  gSessionsLeft = smoothedSessions;
  if (effectiveSoc <= 0.0f) gSessionsLeft = 0.0f;
}

SessionInputs buildSessionInputs() {
  SessionInputs in{};
  in.nowMs            = gNow;
  in.firePressed      = fireButtonEdge();
  in.fireHeld         = fireButtonIsHeld();
  in.pullDetected     = detectPull();
  in.chargerConnected = isChargerPresent();
  in.sensorFault      = sensorFaultFlag();
  in.overTempBlock    = false; // TODO: podłącz model temperatury bloku
  in.lowBattWarn      = lowBattWarnFlag();
  in.lowBattCut       = lowBattCutFlag();
  in.battVoltage_V    = V_load;
  in.battSoc_pct      = SOC_slow;
  in.battCurrent_A    = estimateBatteryCurrent();
  in.battPower_W      = estimateBatteryPower();

  // Jeśli mamy INA260 z pomiarem mocy – preferuj realny odczyt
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
  // Bazowy cel = 280°C; po każdym pullu obniż o 3°C do minimum 250°C
  constexpr float BASE_SESSION_TARGET_C = 280.0f;
  float targetTemp = BASE_SESSION_TARGET_C;
  if (state == State::SESSION) {
    float dynamicTarget = BASE_SESSION_TARGET_C - 3.0f * (float)gSessionPullCount;
    if (dynamicTarget < 250.0f) dynamicTarget = 250.0f; // nie schodzimy poniżej 250°C
    targetTemp = dynamicTarget;
  }
  in.heaterTempTarget_C = targetTemp;
  // Przekaż licznik sesji oparty o C_avg (procentowy, odporny na SOH)
  {
    float sessLeftExt = 0.0f;
    float socAvail = SOC_slow - SOC_RESERVE;
    if (socAvail < 0.0f) socAvail = 0.0f;
    if (C_avg > 0.1f) {
      sessLeftExt = socAvail / C_avg;
    }
    in.sessionsLeftExt = sessLeftExt;
  }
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
    gSessionPullCount++;
  }
  lastVapeState = out.state;

  gLastSessionOutputs = out;
  // Jednolita logika grzania: preheat 90% PWM, soak trzyma 280°C, sesja 280°C - 3°C/pull do min 250°C
  float pwmCmd = 0.0f;
  if (!upsideBlock && !safetyCriticalError && !gaugeFaultActive) {
    float tNow = readTemperatureC();
    switch (out.state) {
      case VapeState::PREHEAT:
        pwmCmd = 0.90f; // preheat ograniczony do 90% PWM
        break;
      case VapeState::PREHEAT_SOAK: {
        constexpr float TARGET_SOAK_C = 280.0f;
        constexpr float SOAK_TOL_C    = 0.5f;
        if (isnan(tNow) || tNow < (TARGET_SOAK_C - SOAK_TOL_C)) {
          pwmCmd = 1.0f; // szybko dogrzej do 280°C w soak
        } else {
          pwmCmd = 0.0f; // utrzymuj przez wybieganie
        }
      } break;
      case VapeState::SESSION_IDLE:
      case VapeState::SESSION_PULL: {
        float target = 280.0f - 3.0f * (float)gSessionPullCount; // schodzimy o 3°C na pull
        if (target < 250.0f) target = 250.0f;
        if (out.state == VapeState::SESSION_PULL || gPullDetected) {
          pwmCmd = 1.0f; // pull = pełny PWM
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
  // Track soak timing for NeoPixel gating (czerwony do końca soak) – start liczymy dopiero po osiągnięciu temp limitu
  if (out.state == VapeState::PREHEAT) {
    gSoakDoneForPixel = false;
    gSoakStartMs = 0;
  } else if (out.state == VapeState::PREHEAT_SOAK) {
    if (gSoakStartMs == 0) {
      gSoakStartMs = gNow; // start liczenia soak niezależnie od chwilowej temp
    }
    if (gSoakStartMs != 0 && (gNow - gSoakStartMs) >= 20000UL) {
      gSoakDoneForPixel = true;
    } else {
      gSoakDoneForPixel = false;
    }
  } else if (out.state == VapeState::SESSION_IDLE || out.state == VapeState::SESSION_PULL) {
    if (gSoakStartMs != 0 && (gNow - gSoakStartMs) >= 20000UL) {
      gSoakDoneForPixel = true;
    } else {
      gSoakDoneForPixel = false;
    }
  } else {
    gSoakDoneForPixel = false;
    gSoakStartMs = 0;
  }
  // Wentylator – tymczasowo wyłączony (PIN_FAN_PWM zawsze LOW)
  // TODO: UI displayOn/fastCooldown można podpiąć do HUD/LED w kolejnych krokach.

  if (out.endSessionEvent || forcedSessionEnd) {
    endSessionLearning();
    updateSessionsLeft();
  }
}

void updateNeoPixelModeFromState() {
#ifdef ESP32
  NeoPixelMode mode = NeoPixelMode::Off;
  float progress = 0.0f;
  // Lokalny cel temperatury jak w logice sesji
  float currentTemp = readTemperatureC();
  float targetTemp = 280.0f - 3.0f * (float)gSessionPullCount;
  if (targetTemp < 250.0f) targetTemp = 250.0f;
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
      // Ramp from 0.5 -> 1.0 over soak duration (match soak gating logic: 20s)
      constexpr uint32_t SOAK_MS = 20000UL;
      float soakProg = 0.0f;
      if (gSoakStartMs != 0) soakProg = (float)(gNow - gSoakStartMs) / (float)SOAK_MS;
      if (soakProg < 0.0f) soakProg = 0.0f;
      if (soakProg > 1.0f) soakProg = 1.0f;
      progress = 0.5f + 0.5f * soakProg;
      break;
    }
    case VapeState::SESSION_IDLE:
      if (!gSoakDoneForPixel) {
        mode = NeoPixelMode::PreheatRed;
      } else if (!gSessionPullSeen) {
        // Do pierwszego pulla zawsze rubin (gotowość po soak)
        mode = NeoPixelMode::SoakToFirstPullRuby;
      } else {
        // Histereza: gdy temp spadnie poniżej celu -3°C -> zielony dogrzewania,
        // gdy wróci powyżej celu -1°C -> rubin (gotowość)
        constexpr float READY_MARGIN_LO = 3.0f;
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
  neoPixelSetMode(mode);
#endif
}

void runSmartSessionController() {
  if (!gDoStep) return;
  SessionInputs in = buildSessionInputs();
  SessionOutputs out = sessionCtrl.update(in);
  applySmartSessionOutputs(out);
}

// ====================================================================
//  FADE-OUT
// ====================================================================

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

// ====================================================================
//  OKIENKO REST-SAMPLE (V_rest podczas grzania)
// ====================================================================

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

// ====================================================================
//  SAG / OCHRONA NAPIĘCIOWA
// ====================================================================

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
      applyHeaterPWM(0.0f);
      lowVCutActive = false;
      if (state == State::PREHEAT || state == State::SESSION) {
        endSessionLearning();
        preheatStartMs = 0;  // reset timera PREHEAT przy awaryjnym zejściu
      }
      safeStateTransition(State::LOW_BATT);
    }
  } else {
    lowVCutActive = false;
  }

  // Przy dużym sagu nie redukujemy PWM (test wysokoprądowego ogniwa)
}

// ====================================================================
//  SOC PO ODPOCZYNKU OGNIWA (COOL → SOC → helper)
// ====================================================================

void updateSocRestRecalc() {
  if (!gDoStep) return;
  if (heaterOn)             return;
  if (isChargerPresent())   return;
  if (lastHeaterOffMs == 0) return;
  if (socRestReady)         return;

  if (gNow - lastHeaterOffMs >= SOC_REST_RECALC_DELAY_MS) {
    SOC_fast = calculateSocFromVoltage(V_rest);
    SOC_slow = SOC_fast;
    socRestReady      = true;
    DBG("SOC recalculated after rest: %.1f%%\n", SOC_slow);
  }
}

// ====================================================================
//  INPUT: ZACIĄG / RUCH (docelowo z gyro/acc i czujnika podciśnienia)
// ====================================================================

void updateActivityFromSensors(bool puffActive, bool motionActive) {
  static bool lastPuffActive = false;
  bool risingPuff = (puffActive && !lastPuffActive);
  if (puffActive) {
    lastPuffMs = gNow;
    lastUserActivityMs = gNow;
    if (state == State::SESSION && risingPuff) {
      gSessionPullSeen = true; // pull liczymy dopiero w sesji
      gSessionPullCount++;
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
  // Start preheatu z IDLE po ciągłym pullu ≥500 ms (bez ładowarki)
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

void autoDeepSleepOnSessionNoPull() {
  // Auto-sleep po braku pulli wyłączony – sesja kończona twardym limitem w kontrolerze
  (void)gSessionPullSeen;
  (void)gSessionEnterMs;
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
  if (!updated) {
    // Globalny 10 s timeout poza aktywnymi stanami
    if (timeStill > SLEEP_TIMEOUT_MS &&
        state != State::PREHEAT &&
        state != State::SESSION &&
        state != State::CHARGE) {
      goToDeepSleep();
    }
  }
  checkUpsideOrientation();
#else
  lastMotionMs = gNow;
#endif
}

#ifdef ESP32
void checkUpsideOrientation() {
  // Prosta detekcja "do góry nogami": oś Y poniżej ~-0.9g → natychmiastowy cooldown
  if (qmiAcc.y <= UPSIDE_Y_THRESH) {
    gUpsideLock = true;
    if (heaterOn) {
      applyHeaterPWM(0.0f);
      endSessionLearning();
      safeStateTransition(State::COOLDOWN);
      DBG("ORIENT: upside down detected -> cooldown + deep sleep\n");
      goToDeepSleep();
    }
  } else {
    gUpsideLock = false;
  }
}
#endif

#ifdef ESP32
void updateHudOrientation() {
  static bool hudFlipped = false;
  bool wantFlip = (qmiAcc.x < 0.0f);
  if (wantFlip != hudFlipped) {
    ChargeHud::setFlipped(wantFlip);
    hudFlipped = wantFlip;
  }
}
#endif

// ====================================================================
//  SESJA – AUTO-KONIEC wg zaciągu i ruchu
// ====================================================================

void updateSessionAutoEnd() {}

// ====================================================================
//  UI / DEBUG WYŚWIETLANIE
// ====================================================================

float readTemperatureC(bool force) {
  static uint32_t lastReadMs = 0;
  static float lastVal = NAN;
  uint32_t now = millis();

  // nie czytaj częściej niż co 200 ms, chyba że wymuszone
  if (!force && (now - lastReadMs) < 200) {
    return lastVal;
  }
  lastReadMs = now;

  float tC = max6675ReadCelsius();
  if (isnan(tC) || tC < -50.0f || tC > 600.0f) {
    return lastVal; // zostaw poprzednią wartość
  }
  // tC -= 2.0f; // USUNIĘTE: chcemy surowy odczyt
  lastVal = tC;
  lastTempSampleMs = now;
  return tC;
}

#ifdef DEBUG_LOG
void printProgressBar(const char* label, float progress) {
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
#endif

void updateUserInterface() {
  if (!gDoStep) return;

#ifdef DEBUG_LOG
  // STATUS log wyłączony na czas pracy nad gestami (zostaje tylko LIVE z ACC/GYRO)
#endif

  // HUD TFT: aktualizuj w rytmie pętli (wewnątrz ma własne anti-flicker)
  ChargeHud::HudContext hud{};
  hud.socPct               = SOC_slow;
  hud.voltage              = heaterOn ? V_load : V_rest;
  hud.charging             = isChargerPresent();
  hud.full                 = (hud.socPct >= 99.0f);
  hud.readyTargetPct       = computeReadyTargetPct();
  hud.pullElapsedSec       = -1;
  if (gFirstPullMs != 0 && (state == State::PREHEAT || state == State::SESSION)) {
    hud.pullElapsedSec = (int)((gNow - gFirstPullMs) / 1000UL);
    if (hud.pullElapsedSec < 0) hud.pullElapsedSec = 0;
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
  hud.sessionsLeft         = gSessionsLeft;
  hud.avgSessionDuration_s = gAvgSessionDuration_s;
  hud.sessionsDone         = (int)gSessionCount;
  hud.batteryCycles        = gBatteryCycles;
  ChargeHud::update(hud);
}

// ====================================================================
//  SAFETY CHECK
// ====================================================================

void sanityCheckBattery() {
  if (!gDoStep) return;
  if (!batteryDataReady || gaugeFaultActive) return;

  // Napięcie spoza sensownego zakresu lub NaN
  bool badVoltage =
      isnan(V_cell) ||
      (V_cell < V_CELL_MIN_SANITY) ||
      (V_cell > V_CELL_MAX_SANITY);

  // SOC z gauge’a spoza sensownego zakresu lub NaN
  bool badSocGauge =
      isnan(SOC_MAX) ||
      (SOC_MAX < SOC_GAUGE_MIN_SANITY) ||
      (SOC_MAX > SOC_GAUGE_MAX_SANITY);

  if (badVoltage || badSocGauge) {
    applyHeaterPWM(0.0f);          // natychmiastowa reakcja krytyczna
    safetyCriticalError = true;    // sygnalizuj krytyczny błąd

#ifdef DEBUG_LOG
    DBG("SANITY: V_cell=%.2fV, SOC_MAX=%.1f%% -> critical error, restart required\n",
        V_cell, SOC_MAX);
#endif
    // restart faktycznie załatwi istniejący blok w safetyCheck()
  }
}

void safetyCheck() {
  if (!gDoStep) return;

  // 1) sanity check baterii jest wykonywany w sanityCheckBattery()

  // 1b) błąd gauge'a blokuje sterowanie
  if (gaugeFaultActive && heaterOn) {
    applyHeaterPWM(0.0f);
    if (state == State::PREHEAT || state == State::SESSION) {
      endSessionLearning();
      safeStateTransition(State::IDLE);
    }
    DBG("SAFETY: gauge fault active -> heating blocked\n");
  }

  // 2) grzałka NIE może być włączona poza PREHEAT/SESSION
  if (heaterOn && !isStateAllowedToHeat()) {
    applyHeaterPWM(0.0f);
    if (state == State::PREHEAT || state == State::SESSION) {
      endSessionLearning();
      safeStateTransition(State::IDLE);
    }
    DBG("SAFETY: heater ON in invalid state %s -> blocked\n", stateToString(state));
  }

  // 2b) brak świeżych danych z czujników temp/ciśnienia przy grzaniu
  if (heaterOn) {
    bool tempStale = (lastTempSampleMs > 0 && (gNow - lastTempSampleMs) > 500UL);
    bool pressStale = (lastPressureSampleMs > 0 && (gNow - lastPressureSampleMs) > 500UL);
    float tNow = readTemperatureC();
    bool tempTooHigh = isfinite(tNow) && (tNow > TEMP_HARD_CUTOFF_C);
    // bieżący prąd z INA (jeśli dostępny)
    float inaA = NAN, inaW = NAN;
    bool inaOk = ChargeHud::latestIna(inaA, inaW);
    bool currentTooHigh = inaOk && isfinite(inaA) && (fabsf(inaA) > INA_HARD_CUTOFF_A);
    if (tempStale || pressStale) {
      applyHeaterPWM(0.0f);
      DBG("SAFETY: sensor stale (temp:%d press:%d) -> heater OFF\n", tempStale ? 1 : 0, pressStale ? 1 : 0);
    }
    if (tempTooHigh) {
      applyHeaterPWM(0.0f);
      DBG("SAFETY: temp %.1fC > hard cutoff (%.0fC) -> cooldown\n", tNow, TEMP_HARD_CUTOFF_C);
      if (state == State::PREHEAT || state == State::SESSION) {
        endSessionLearning();
        safeStateTransition(State::COOLDOWN);
      }
    }
    if (currentTooHigh) {
      applyHeaterPWM(0.0f);
      DBG("SAFETY: INA current %.2fA > cutoff %.1fA -> heater OFF\n", inaA, INA_HARD_CUTOFF_A);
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
      // tylko ostrzeżenie – bez ingerencji w grzanie, żeby nie zabijać sesji przy logach
      DBG("SAFETY: loop overrun %lu ms with heater ON (warning only)\n", (unsigned long)dt);
    }
  }
  lastLoopTs = gNow;

#ifdef ESP32
  if (safetyCriticalError) {
    DBG("SAFETY: critical error -> restarting MCU\n");
    blockingWaitMs(50);
    esp_restart();
  }
#endif
}

// ====================================================================
//  CHARGE – PRIORYTET (USB niezależnie od stanu)
// ====================================================================

void enforceChargePriority() {
  if (!gDoStep) return;

  bool charger = isChargerPresent();

  if (charger) {
    applyHeaterPWM(0.0f);
    if (state != State::CHARGE) {
      DBG("CHARGE PRIORITY: USB detected, forcing CHARGE state\n");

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

  // Brak ładowarki – jeśli byliśmy w CHARGE, wróć do IDLE
  if (state == State::CHARGE) {
    DBG("CHARGE PRIORITY: USB removed, back to IDLE\n");
    safeStateTransition(State::IDLE);
  }
}

// ====================================================================
//  INPUT – ODCZYT PRZYCISKU (tymczasowo)
// ====================================================================

void readInputs() {
  // Sterowanie przyciskiem wyłączone (brak start/stop z GPIO0)
}

// ====================================================================
//  STATE MACHINE – URUCHOMIENIE HANDLERÓW
// ====================================================================

// ====================================================================
//  SETUP
// ====================================================================

void setup() {
  DBG_INIT();
  pinMode(PIN_HEATER_PWM,    OUTPUT);
  pinMode(PIN_BUTTON_START,  INPUT_PULLUP);
  pinMode(PIN_CHARGER_SENSE, INPUT); // pin zostaje pasywny; detekcja USB po mocy z INA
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

  DBG("Sterownik startuje...\n");
#ifdef ESP32
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  DBG("Wake cause: %d\n", (int)wakeup_reason);
  wakeUpFromDeepSleep();
#endif

  #ifdef ESP32
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setTimeOut(1000); // 1 s timeout I2C na wypadek zawieszenia magistrali
  #else
    Wire.begin();
  #endif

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
#ifdef ESP32
  max6675Init();
#else
  max6675Init();
#endif
#ifdef ESP32
  motionReady = initMotionSensor();
  lastMotionTime = millis();
#endif
  ChargeHud::init();

#ifdef ESP32
  // Fan PWM na razie nieużywany – pin zostaje w spoczynku
  pinMode(PIN_FAN_PWM, OUTPUT);
  digitalWrite(PIN_FAN_PWM, LOW);
#endif

#ifdef ESP32
  // Watchdog sprzętowy – resetuje MCU jeśli loop się zatrzyma
  constexpr int WDT_TIMEOUT_SEC = 2;

  // Najpierw spróbuj dodać task – jeśli WDT już istnieje, unikniemy spamowania logiem z esp-idf.
  esp_err_t addErr = esp_task_wdt_add(NULL);
  if (addErr == ESP_ERR_INVALID_STATE) {
    // WDT nie był zainicjalizowany – zrób to teraz.
    esp_err_t wdtErr = esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
    if (wdtErr != ESP_OK && wdtErr != ESP_ERR_INVALID_STATE) {
      DBG("TWDT init error: %d\n", (int)wdtErr);
    } else {
      addErr = esp_task_wdt_add(NULL);
    }
  }

  if (addErr == ESP_OK || addErr == ESP_ERR_INVALID_STATE) {
    gWdtArmed = true; // karmimy WDT w blockingWaitMs
    if (addErr == ESP_ERR_INVALID_STATE) {
      DBG("TWDT already added, reusing\n");
    }
  } else {
    DBG("TWDT add error: %d\n", (int)addErr);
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
    max17043QuickStart();
    blockingWaitMs(50);

    float initV   = V_cell;
    float initSOC = SOC_MAX;
    bool vOk   = max17043ReadVoltage(initV);
    bool socOk = max17043ReadSOC(initSOC);
    recordGaugeReadResult(vOk && socOk);

    if (vOk) {
      V_cell = initV;
      V_rest = initV;
    }
    if (socOk) {
      SOC_MAX = clampFloat(initSOC, 0.0f, 100.0f);
    } else {
      SOC_MAX = 0.0f;
    }
  } else {
    gaugeFaultActive   = true;
    max17043ErrorCount = MAX17043_ERROR_MAX;
    V_cell   = 3.0f;
    V_rest   = 3.0f;
    SOC_MAX  = 0.0f;
    batteryDataReady = false;
    DBG("MAX17043 not detected -> fault mode, heating disabled\n");
  }

  SOC_slow = SOC_MAX;
  SOC_fast = calculateSocFromVoltage(V_rest);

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
  gLastPullEventMs   = now;
  gStartRequested    = false;
  gStopRequested     = false;
  safetyCriticalError = false;
  gDoStep            = false;
  lastBatteryReadMs  = 0;
  sessionCtrl.begin(now);

  // Sygnalizacja poprawnego startu (krótki "puls" LED)
  digitalWrite(PIN_LED_STATUS, HIGH);
  blockingWaitMs(100);
  digitalWrite(PIN_LED_STATUS, LOW);

  DBG("Setup OK. Start w stanie %s\n", stateToString(state));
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
  updateBatteryMeasurements();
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
  updateUserInterface();
  updateNeoPixelModeFromState();
#ifdef DEBUG_LOG
  static uint32_t lastFastLog = 0;
  if (gNow - lastFastLog >= 250) {
    lastFastLog = gNow;
    bool upside = (qmiAcc.y < -0.6f);
    DBG("LIVE: ACC[%.3f,%.3f,%.3f] UPSIDE=%d\n",
        qmiAcc.x, qmiAcc.y, qmiAcc.z,
        (qmiAcc.y <= UPSIDE_Y_THRESH) ? 1 : 0);
  }
#endif
#ifdef ESP32
  neoPixelUpdate(gNow, gPreheatProgressPx);
#endif
}
