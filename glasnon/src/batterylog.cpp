#include "batterylog.h"

#include "app_constants.h"
#include "app_control.h"
#include "app_globals.h"
#include "app_safety.h"
#include "app_state.h"
#include "app_utils.h"
#include "error_log.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "charge_hud.h"
#include "SmartSessionController.h"
#include "state_defs.h"
#include "nvs_crc.h"
#include "i2c_utils.h"
#include <Preferences.h>

float estimateBatteryPower();
Preferences batteryPrefs;
constexpr const char* BATTERY_BLOB_KEY = "bat_blob";
constexpr uint32_t NVS_BAT_VERSION = 1;

struct NvsBatteryData {
  uint32_t version;
  float soc;
  float r_int;
  float avgE_J;
  float e_left;
  float e_savg;
  float sess_left;
  uint32_t crc32;
};

// ====================================================================
//  STAŁE / ZMIENNE BATERII
// ====================================================================

const uint8_t MAX17043_I2C_ADDR  = 0x36;
const uint8_t MAX17043_ERROR_MAX = 3; // ile kolejnych błędów zanim uznamy fault
// RCOMP dopasowany do niskiej rezystancji wewnętrznej P50B (domyślnie 0x97 dla LiPo)
const uint8_t MAX17043_RCOMP_TARGET = 0x80;

const float V_FULL            = 4.20f;
const float V_EMPTY_LOAD      = 3.00f;
const float V_EMPTY_REST      = 3.20f;
const float V_REST_LOW_ENTER  = 3.30f; // wejście w LOW_BATT / blokada startu
const float SOC_LOW           = 20.0f;
const float SOC_CRITICAL      = 7.0f;
const float SOC_CRIT_ENTER    = SOC_CRITICAL; // wejście w LOW_BATT
const float R_COIL            = 0.50f;  // Ω (podglądowo)

float V_cell   = 0.0f;
float V_rest   = 3.8f;
float V_load   = 3.8f;
float sag      = 0.0f;
float gBatteryVoltage = 0.0f;   // surowe napięcie z gauge (pod obciążeniem)
float gVirtualVoltage = 0.0f;   // napięcie „bez sagu” (kompensacja IR)
float gBattInternalRes = 0.0128f; // start DCIR [Ohm] ~12.8 mΩ (P50B)
float gGaugeSocRaw = NAN;       // surowy % z rejestru SOC MAX17043

uint8_t max17043ErrorCount  = 0;
bool    gaugeFaultActive    = false;
bool    batteryDataReady    = false; // true po pierwszym poprawnym odczycie MAX17043

float SOC_MAX  = 100.0f;
float SOC_slow = 100.0f;  // wolny filtr (wyświetlany)
float SOC_fast = 100.0f;  // szybki z napięcia spoczynkowego
float gSocSlow = 100.0f;  // alias na wolny filtr

float gSessionsLeft = 0.0f;
bool  gIsAnalyzing  = false;

static float gBiosSoc = -1.0f;         // zapamiętany stabilny SOC
static uint32_t gLastGoodMeasMs = 0;   // ostatni moment zaufanego odczytu

// ====================================================================
//  OBSŁUGA NAPIĘCIA -> SOC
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
// BikeWorkshop - VLAPS ver. b@ta 1.01

// Krzywa OCV dla Molicel P50B
float voltageToSocP50B(float v) {
  if (!isfinite(v)) return NAN;
  struct CurvePoint { float v; float soc; };
  static const CurvePoint pts[] = {
    {4.15f, 100.0f},
    {4.05f,  90.0f},
    {3.75f,  50.0f},
    {3.60f,  25.0f},
    {3.20f,   0.0f},
  };
  const size_t n = sizeof(pts) / sizeof(pts[0]);
  if (v >= pts[0].v) return pts[0].soc;
  for (size_t i = 0; i + 1 < n; ++i) {
    if (v <= pts[i + 1].v) continue;
    float v0 = pts[i].v, v1 = pts[i + 1].v;
    float s0 = pts[i].soc, s1 = pts[i + 1].soc;
    float t = (v - v1) / (v0 - v1);
    return s1 + t * (s0 - s1);
  }
  return pts[n - 1].soc;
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
    i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
    return false;
  }

  uint8_t bytesReceived = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytesReceived < 2) {
    i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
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
    i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
    return false;
  }

  uint8_t bytesReceived = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytesReceived < 2) {
    i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
    return false;
  }

  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  uint16_t raw = (uint16_t(msb) << 8) | lsb;
  outSoc = raw / 256.0f; // 8.8 fixed
  return true;
}

bool max17043PowerOnReset() {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0xFE); // COMMAND
  Wire.write(0x54);
  Wire.write(0x00);
  return (Wire.endTransmission() == 0);
}

bool max17043SetRcomp(uint8_t rcomp) {
  // Odczytaj bieżący CONFIG, podmień bajt RCOMP, zachowaj dolny bajt
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x0C); // CONFIG
  if (Wire.endTransmission(false) != 0) {
    i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
    return false;
  }
  uint8_t bytes = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytes < 2) {
    i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
    return false;
  }
  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read(); // zawiera m.in. alert threshold – zachowujemy
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x0C);
  Wire.write(rcomp);
  Wire.write(lsb);
  return (Wire.endTransmission() == 0);
}

bool max17043SetSleep(bool enable) {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x0C); // CONFIG
  if (Wire.endTransmission(false) != 0) {
    i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
    return false;
  }
  uint8_t bytes = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytes < 2) {
    i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
    return false;
  }
  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  if (enable) {
    msb |= 0x80;  // bit SLEEP
  } else {
    msb &= ~0x80;
  }
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x0C);
  Wire.write(msb);
  Wire.write(lsb);
  return (Wire.endTransmission() == 0);
}

void max17043QuickStart() {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x06);
  Wire.write(0x40);
  Wire.write(0x00);
  Wire.endTransmission();
}

void recordGaugeReadResult(bool success) {
  if (success) {
    max17043ErrorCount = 0;
    gaugeFaultActive   = false;
    batteryDataReady   = true;
    gGaugeFaultAllowHeat = false;
    return;
  }

  if (max17043ErrorCount < MAX17043_ERROR_MAX) {
    max17043ErrorCount++;
  }

  if (max17043ErrorCount >= MAX17043_ERROR_MAX && !gaugeFaultActive) {
    gaugeFaultActive = true;
    batteryDataReady = false;
    gGaugeFaultAllowHeat = (state == State::PREHEAT || state == State::SESSION);
    errorLogAdd(ErrorCode::GaugeFault, V_cell, SOC_slow);
    Serial.printf("GAUGE FAULT: MAX17043 read failed %u times -> recover in background\n",
                  (unsigned)max17043ErrorCount);
  }
}

// ====================================================================
//  FLAGI / ESTYMACJE BATTERY
// ====================================================================

bool lowBattWarnFlag() {
  bool lowSoc  = (SOC_slow <= SOC_LOW);
  bool underLoad = heaterOn || gLastSessionOutputs.heaterEnable;
  bool lowVolt = (!underLoad && (V_rest <= V_REST_LOW_ENTER));
  return lowSoc || lowVolt;
}

bool lowBattCutFlag() {
  bool criticalSoc   = (SOC_slow <= SOC_CRIT_ENTER);
  bool underLoad = heaterOn || gLastSessionOutputs.heaterEnable;
  bool criticalVolt  = (!underLoad && (V_rest <= V_EMPTY_REST));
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

// ====================================================================
//  ENERGIA / PERSISTENCE (NVS)
// ====================================================================

// Szacunek użytecznej energii pakietu 1S (P50B ~18 Wh brutto → ~16 Wh użyteczne)
// Rezerwa energetyczna (nie raportujemy poniżej)
constexpr float ENERGY_RESERVE_WH     = 1.2f;
// Docelowa liczba sesji z pełnej baterii (punkt startowy uczenia)
constexpr float DEFAULT_SESSIONS_PER_FULL = 8.0f;
// Zakres realistyczny sesji z pełnej baterii (clamp na średnią energię sesji)
constexpr float MIN_SESSIONS_PER_FULL = 6.0f; // większa energia na sesję
constexpr float MAX_SESSIONS_PER_FULL = 10.0f; // mniejsza energia na sesję
// Startowy koszt sesji (Wh) – zanim nauczy się z realnych danych
constexpr float SESSION_ENERGY_INIT_WH =
    (BATTERY_USABLE_WH_EST - ENERGY_RESERVE_WH) / DEFAULT_SESSIONS_PER_FULL;
constexpr float SESSION_ENERGY_MIN_WH =
    (BATTERY_USABLE_WH_EST - ENERGY_RESERVE_WH) / MAX_SESSIONS_PER_FULL;
constexpr float SESSION_ENERGY_MAX_WH =
    (BATTERY_USABLE_WH_EST - ENERGY_RESERVE_WH) / MIN_SESSIONS_PER_FULL;
// EMA kosztu sesji (im większe, tym wolniej reaguje)
constexpr float SESSION_ENERGY_ALPHA   = 0.2f;
constexpr float INA_POLARITY_DETECT_W  = 0.8f; // próg wykrycia znaku mocy ładowania

float gEnergyLeft_Wh    = BATTERY_USABLE_WH_EST;
float gSessEnergyAvg_Wh = SESSION_ENERGY_INIT_WH;

static int8_t gInaChargePolarity = 0; // +1: dodatnia moc = ładowanie, -1: ujemna moc = ładowanie

static float socToEnergyWh(float socPct) {
  if (!isfinite(socPct)) return NAN;
  float wh = (socPct / 100.0f) * BATTERY_USABLE_WH_EST;
  return clampFloat(wh, 0.0f, BATTERY_USABLE_WH_EST);
}

static void recomputeSessionsLeft() {
  float usableWh = gEnergyLeft_Wh - ENERGY_RESERVE_WH;
  if (usableWh < 0.0f) usableWh = 0.0f;
  if (gSessEnergyAvg_Wh > 0.0f) {
    gSessionsLeft = usableWh / gSessEnergyAvg_Wh;
  } else {
    gSessionsLeft = 0.0f;
  }
  if (gSessionsLeft < 0.0f) gSessionsLeft = 0.0f;
  if (gSessionsLeft > 999.0f) gSessionsLeft = 999.0f; // sanity cap
}

void resetBatteryEnergyState(bool useSoc) {
  float targetWh = BATTERY_USABLE_WH_EST;
  float socWh = socToEnergyWh(SOC_slow);
  if (useSoc && isfinite(socWh)) {
    targetWh = socWh;
  }
  gEnergyLeft_Wh = targetWh;
  gSessEnergyAvg_Wh = SESSION_ENERGY_INIT_WH;
  gLastSessionOutputs.avgSessionEnergy_J = SESSION_ENERGY_INIT_WH * 3600.0f;
  recomputeSessionsLeft();
  saveBatteryPersistence();
}

void initBatteryPersistence() {
  if (!batteryPrefs.begin("bat", true)) {
    Serial.println("NVS: No saved battery data found (first run?)");
    return;
  }

  bool loaded = false;
  size_t blobLen = batteryPrefs.getBytesLength(BATTERY_BLOB_KEY);
  if (blobLen == sizeof(NvsBatteryData)) {
    NvsBatteryData data{};
    size_t got = batteryPrefs.getBytes(BATTERY_BLOB_KEY, &data, sizeof(data));
    if (got == sizeof(data) && data.version == NVS_BAT_VERSION) {
      uint32_t crc = crc32_compute(reinterpret_cast<const uint8_t*>(&data),
                                   offsetof(NvsBatteryData, crc32));
      if (crc == data.crc32) {
        if (isfinite(data.soc) && data.soc >= 0.0f && data.soc <= 100.0f) {
          gSocSlow = data.soc;
          SOC_slow = data.soc;
        }
        if (isfinite(data.r_int)) {
          gBattInternalRes = clampFloat(data.r_int, 0.010f, 0.150f);
        }
        if (isfinite(data.avgE_J) && data.avgE_J > 50.0f) {
          gLastSessionOutputs.avgSessionEnergy_J = data.avgE_J;
        }
        if (isfinite(data.e_left) && data.e_left > 0.0f) {
          gEnergyLeft_Wh = clampFloat(data.e_left, 0.0f, BATTERY_USABLE_WH_EST);
        }
        if (isfinite(data.e_savg) && data.e_savg > 0.1f) {
          gSessEnergyAvg_Wh = clampFloat(data.e_savg, SESSION_ENERGY_MIN_WH, SESSION_ENERGY_MAX_WH);
        }
        if (isfinite(data.sess_left) && data.sess_left >= 0.0f) {
          gSessionsLeft = data.sess_left;
        }
        loaded = true;
      }
    }
  }
  if (!loaded) {
    float soc      = batteryPrefs.getFloat("soc", -1.0f);
    float rInt     = batteryPrefs.getFloat("r_int", 0.035f);
    float avgE_J   = batteryPrefs.getFloat("avgE", 600.0f);
    float sessL    = batteryPrefs.getFloat("sess_left", -1.0f); // legacy; ignorujemy przy energii
    float eLeft    = batteryPrefs.getFloat("e_left", BATTERY_USABLE_WH_EST);
    float eSessAvg = batteryPrefs.getFloat("e_savg", SESSION_ENERGY_INIT_WH);

    if (isfinite(soc) && soc >= 0.0f && soc <= 100.0f) {
      gSocSlow = soc;
      SOC_slow = soc;
    }

    if (isfinite(rInt)) {
      gBattInternalRes = clampFloat(rInt, 0.010f, 0.150f);
    }

    if (isfinite(avgE_J) && avgE_J > 50.0f) {
      gLastSessionOutputs.avgSessionEnergy_J = avgE_J;
    }

    if (isfinite(eLeft) && eLeft > 0.0f) {
      gEnergyLeft_Wh = clampFloat(eLeft, 0.0f, BATTERY_USABLE_WH_EST);
    }
    if (isfinite(eSessAvg) && eSessAvg > 0.1f) {
      gSessEnergyAvg_Wh = clampFloat(eSessAvg, SESSION_ENERGY_MIN_WH, SESSION_ENERGY_MAX_WH);
    }
    // Legacy sessionsLeft – utrzymujemy dla kompatybilności wyświetlacza, ale zaraz nadpisujemy energią
    if (isfinite(sessL) && sessL >= 0.0f) {
      gSessionsLeft = sessL;
    }
  }
  batteryPrefs.end();

#ifdef DEBUG_LOG
  float avgE_J = gLastSessionOutputs.avgSessionEnergy_J;
  Serial.printf("NVS Loaded: SOC=%.1f%% Sess=%.1f R=%.3f E=%.0fJ E_left=%.2fWh E_sess=%.2fWh\n",
                gSocSlow, gSessionsLeft, gBattInternalRes, avgE_J, gEnergyLeft_Wh, gSessEnergyAvg_Wh);
#endif
}

void saveBatteryPersistence() {
  if (!batteryPrefs.begin("bat", false)) return;

  float avgE = gLastSessionOutputs.avgSessionEnergy_J;
  if (!isfinite(avgE) || avgE < 50.0f) avgE = 600.0f;

  NvsBatteryData data{};
  data.version = NVS_BAT_VERSION;
  data.soc = gSocSlow;
  data.r_int = gBattInternalRes;
  data.avgE_J = avgE;
  data.e_left = gEnergyLeft_Wh;
  data.e_savg = gSessEnergyAvg_Wh;
  data.sess_left = gSessionsLeft;
  data.crc32 = crc32_compute(reinterpret_cast<const uint8_t*>(&data),
                             offsetof(NvsBatteryData, crc32));
  batteryPrefs.putBytes(BATTERY_BLOB_KEY, &data, sizeof(data));

  batteryPrefs.putFloat("soc", gSocSlow);
  batteryPrefs.putFloat("sess_left", gSessionsLeft);
  batteryPrefs.putFloat("r_int", gBattInternalRes);
  batteryPrefs.putFloat("e_left", gEnergyLeft_Wh);
  batteryPrefs.putFloat("e_savg", gSessEnergyAvg_Wh);

  batteryPrefs.putFloat("avgE", avgE);

  batteryPrefs.end();
  Serial.println("NVS Saved: Battery stats stored.");
}

// ====================================================================
//  SMART BATTERY MANAGER
// ====================================================================

void updateSmartBatteryManager() {
  if (!gDoStep) return;
  static uint32_t lastEnergyUpdateMs = 0;
  static uint32_t lastGaugeRecoverMs = 0;

  if (gaugeFaultActive) {
    // Okresowa próba reanimacji MAX17043 po błędzie magistrali/I2C
    if (lastGaugeRecoverMs == 0 || (gNow - lastGaugeRecoverMs) >= 2000UL) {
      lastGaugeRecoverMs = gNow;
      i2cRecoverBus(ErrorCode::I2cRecover_MAX17043, MAX17043_I2C_ADDR);
      max17043PowerOnReset();
      max17043SetRcomp(MAX17043_RCOMP_TARGET);
      max17043QuickStart();

      float v = V_cell;
      float soc = NAN;
      bool vOk = max17043ReadVoltage(v);
      bool socOk = max17043ReadSOC(soc);
      if (vOk && isfinite(v)) {
        V_cell = v;
        V_rest = v;
        gBatteryVoltage = v;
        gLastGoodMeasMs = gNow;
      }
      if (socOk && isfinite(soc)) {
        gGaugeSocRaw = soc;
        SOC_MAX = soc;
      }
      if (vOk || socOk) {
        recordGaugeReadResult(true);
        // Jeżeli byliśmy w LOW_BATT tylko przez błąd gauge, spróbuj wrócić do IDLE
        float socExit = isfinite(SOC_MAX) ? SOC_MAX : voltageToSocP50B(V_rest);
        if (isfinite(socExit)) {
          SOC_slow = socExit;
          gSocSlow = socExit;
        }
        if (state == State::LOW_BATT &&
            isfinite(SOC_slow) && SOC_slow > SOC_CRIT_EXIT &&
            isfinite(V_rest) && V_rest > V_REST_LOW_EXIT) {
          safeStateTransition(State::IDLE);
        }
      }
    }
    return;
  }

  // Tempo odczytów MAX17043 zależne od stanu
  uint32_t minInterval = 0;
  if (state == State::PREHEAT || state == State::SESSION || heaterOn || isInCoolPhase()) {
    minInterval = 0;
  } else if (state == State::CHARGE) {
    minInterval = 5000UL;
  } else if (state == State::IDLE || state == State::LOW_BATT) {
    minInterval = 1000UL;
  } else {
    minInterval = 1000UL;
  }
  if (minInterval > 0 && (gNow - lastBatteryReadMs) < minInterval) {
    return;
  }
  lastBatteryReadMs = gNow;

  // Odczyt napięcia z gauge
  float rawV = V_cell;
  bool voltageOk = max17043ReadVoltage(rawV);
  recordGaugeReadResult(voltageOk);
  if (voltageOk && isfinite(rawV)) {
    V_cell = rawV;
    gBatteryVoltage = rawV;
    gLastGoodMeasMs = gNow;
  } else {
    rawV = V_cell;
  }
  if (gaugeFaultActive) return;

  // Faza startowa: pierwsze 2 s pokazuj klepsydrę i policz sessionsLeft zanim ewentualny deep sleep
  static bool bootCalcDone = false;
  static uint32_t bootCalcStart = 0;
  bool bootAnalyzing = false;
  if (!bootCalcDone) {
    if (bootCalcStart == 0) bootCalcStart = gNow;
    if ((gNow - bootCalcStart) < 2000UL) {
      bootAnalyzing = true;
    } else {
      bootCalcDone = true;
    }
  }

  // Pomiar prądu/mocy z INA260 (opcjonalny)
  float inaA = NAN, inaW = NAN;
  ChargeHud::latestIna(inaA, inaW);
  float measuredA = isfinite(inaA) ? fabsf(inaA) : NAN;
  float measuredW = isfinite(inaW) ? fabsf(inaW) : NAN;
  bool chargerNow = isChargerPresent();
  if (chargerNow && isfinite(inaW) && fabsf(inaW) > INA_POLARITY_DETECT_W) {
    gInaChargePolarity = (inaW >= 0.0f) ? 1 : -1;
  }
  float signedW = NAN;
  if (isfinite(inaW) && gInaChargePolarity != 0) {
    signedW = inaW * (float)gInaChargePolarity; // dodatnie = ładowanie
  }

  // Fallback: oszacuj moc/prąd z PWM i napięcia
  if (!isfinite(measuredW)) {
    float estP = estimateBatteryPower();
    if (isfinite(estP)) measuredW = estP;
  }
  float currentA = measuredA;
  if (!isfinite(currentA) && isfinite(measuredW) && isfinite(rawV) && rawV > 0.05f) {
    currentA = measuredW / rawV;
  }
  if (!isfinite(currentA)) currentA = 0.0f;

  bool loadActive = (currentA > 2.0f) || heaterOn || gLastSessionOutputs.heaterEnable;

  // V_load – bieżące napięcie pod obciążeniem
  if (isfinite(rawV)) {
    V_load = rawV;
  }

  // Filtr V_rest – szybciej w spoczynku, wolno pod obciążeniem
  static bool vRestInit = false;
  if (isfinite(rawV)) {
    if (!vRestInit) {
      V_rest = rawV;
      vRestInit = true;
    }
    float alpha = loadActive ? 0.02f : 0.20f;
    V_rest += (rawV - V_rest) * alpha;
  }
  sag = V_rest - V_load;

  // Uczenie DCIR: zbieraj dane w trakcie pufa >2A, licz w spoczynku 2 s po zakończeniu
  static float puffSumV = 0.0f;
  static float puffSumI = 0.0f;
  static uint32_t puffSamples = 0;
  static uint32_t restStartMs = 0;

  if (loadActive && isfinite(rawV) && isfinite(currentA)) {
    puffSumV += rawV;
    puffSumI += currentA;
    puffSamples++;
    restStartMs = 0;       // przerwij ewentualną analizę
    gIsAnalyzing = false;
  } else if (!loadActive && puffSamples > 0 && restStartMs == 0) {
    restStartMs = gNow;    // start okna analizy
  }

  bool inRestWindow = (restStartMs != 0 && (gNow - restStartMs) < 2000UL);
  gIsAnalyzing = (bootAnalyzing || inRestWindow);

  bool endRestWindow = (restStartMs != 0 && (gNow - restStartMs) >= 2000UL);
  if (endRestWindow) {
    float vLoadAvg = (puffSamples > 0) ? (puffSumV / (float)puffSamples) : NAN;
    float iLoadAvg = (puffSamples > 0) ? (puffSumI / (float)puffSamples) : NAN;
    if (puffSamples > 0 && isfinite(vLoadAvg) && isfinite(iLoadAvg) && iLoadAvg > 0.05f && isfinite(V_rest)) {
      float rMeas = (V_rest - vLoadAvg) / iLoadAvg;
      if (isfinite(rMeas) && rMeas > 0.0f) {
        constexpr float ALPHA_R = 0.05f; // konserwatywna EMA
        gBattInternalRes += (rMeas - gBattInternalRes) * ALPHA_R;
        gBattInternalRes = clampFloat(gBattInternalRes, 0.0128f, 0.100f);
      }
    }
    puffSumV = puffSumI = 0.0f;
    puffSamples = 0;
    restStartMs = 0;
    gIsAnalyzing = bootAnalyzing;
  }

  // Wirtualne napięcie bez sagu
  bool voltageFresh = (gLastGoodMeasMs != 0 && (gNow - gLastGoodMeasMs) < 10000UL);
  float baseV = (voltageFresh && isfinite(rawV)) ? rawV : (isfinite(V_rest) ? V_rest : V_load);
  if (!isfinite(baseV)) baseV = 0.0f;
  gVirtualVoltage = baseV + currentA * gBattInternalRes;

  // SOC z krzywej OCV P50B – użyj najwyższego znanego napięcia (rest > virt)
  float socInputV = gVirtualVoltage;
  if (isfinite(V_rest) && (!isfinite(socInputV) || V_rest > socInputV)) {
    socInputV = V_rest;
  }
  float socInstant = voltageToSocP50B(socInputV);
  if (!isfinite(socInstant)) socInstant = SOC_slow;
  SOC_fast = socInstant;

  // UX filter – stanowy
  static float s_smoothedSoc = NAN;
  static uint32_t lastSocDrainMs = 0;
  static uint32_t s_idleHighSocStartMs = 0; // okno na potwierdzenie „za wysokiego” napięcia przy braku ładowarki
  static uint32_t s_highVoltSnapStartMs = 0; // snap do napięcia przy oczywiście pełnym ogniwie (niezależnie od detekcji ładowarki)
  if (!isfinite(s_smoothedSoc)) {
    if (isfinite(gSocSlow) && gSocSlow >= 0.0f && gSocSlow <= 100.0f) {
      s_smoothedSoc = gSocSlow;
    } else {
      s_smoothedSoc = isfinite(socInstant) ? socInstant : 100.0f;
    }
  }
  static bool prevSocRestReady = false;
  if (socRestReady && !prevSocRestReady && isfinite(SOC_slow)) {
    s_smoothedSoc = SOC_slow;
  }
  prevSocRestReady = socRestReady;

  if (!chargerNow) {
    gGaugeSocRaw = NAN;
  } else {
    float socGauge = NAN;
    if (max17043ReadSOC(socGauge) && isfinite(socGauge)) {
      gGaugeSocRaw = socGauge;
      SOC_MAX = gGaugeSocRaw; // tylko gdy mamy ważny odczyt z gauge
    } else {
      gGaugeSocRaw = NAN;
    }
  }
  bool heatingLoad      = loadActive || (currentA > 1.0f);
  bool restingNoLoad    = !heatingLoad && !gIsAnalyzing;
  bool highVoltageRest  = isfinite(V_rest) && V_rest >= 4.10f;
  bool highVoltageVirt  = isfinite(gVirtualVoltage) && gVirtualVoltage >= 4.08f;

  if (gIsAnalyzing) {
    // freeze – żadnych zmian podczas analizy
    s_idleHighSocStartMs = 0;
    s_highVoltSnapStartMs = 0;
    lastSocDrainMs = 0;
  } else if (chargerNow) {
    float diff = socInstant - s_smoothedSoc;
    if (fabsf(diff) > 5.0f) {
      s_smoothedSoc = socInstant; // snap
    } else {
      s_smoothedSoc += diff * 0.10f;
    }
    s_idleHighSocStartMs = 0;
    s_highVoltSnapStartMs = 0;
    lastSocDrainMs = 0;
  } else if (heatingLoad) {
    // Drenaż SOC pod obciążeniem liczony z energii (Wh) zamiast stałego "tiknięcia"
    if (lastSocDrainMs == 0) {
      lastSocDrainMs = gNow;
    }
    float dt_s = (gNow - lastSocDrainMs) * 0.001f;
    lastSocDrainMs = gNow;
    float drainW = measuredW;
    if (!isfinite(drainW)) {
      drainW = estimateBatteryPower();
    }
    if (!isfinite(drainW) || drainW < 0.0f) drainW = 0.0f;
    if (dt_s > 0.0f && drainW > 0.1f) {
      float dWh = drainW * dt_s / 3600.0f;
      float dSoc = (dWh / BATTERY_USABLE_WH_EST) * 100.0f;
      s_smoothedSoc -= dSoc;
    }
    s_idleHighSocStartMs = 0;
    s_highVoltSnapStartMs = 0;
  } else {
    lastSocDrainMs = 0;
    // IDLE – monotoniczne opadanie + wolne „doganianie” w górę gdy napięcie ewidentnie wysokie
    bool wantsIdleRise = isfinite(socInstant) && (socInstant - s_smoothedSoc) > 5.0f;
    if (wantsIdleRise) {
      if (s_idleHighSocStartMs == 0) s_idleHighSocStartMs = gNow;
    } else {
      s_idleHighSocStartMs = 0;
    }

    if (isfinite(socInstant) && socInstant < s_smoothedSoc) {
      s_smoothedSoc += (socInstant - s_smoothedSoc) * 0.05f;
    } else if (s_idleHighSocStartMs != 0 && (gNow - s_idleHighSocStartMs) >= 500UL) {
      // Brak ładowarki, brak obciążenia, a napięcie stabilnie wysokie → podciągaj SOC do napięcia
      float diff = socInstant - s_smoothedSoc;
      float alpha = 0.04f;
      if (diff > 25.0f) {
        alpha = 0.12f;
      } else if (diff > 15.0f) {
        alpha = 0.08f;
      } else if (diff > 8.0f) {
        alpha = 0.06f;
      }
      s_smoothedSoc += diff * alpha;
    }

    // Jeśli napięcie spoczynkowe jest naprawdę wysokie → natychmiast 100%
    if (restingNoLoad && isfinite(V_rest) && V_rest >= 4.15f) {
      s_smoothedSoc = 100.0f;
      s_idleHighSocStartMs = 0;
      s_highVoltSnapStartMs = 0;
    }

    // Hard override: jeśli napięcie jest wysokie, brak obciążenia i SOC mocno zaniżony – ustaw od razu
    if (isfinite(socInstant) &&
        (highVoltageRest || highVoltageVirt) &&
        (socInstant - s_smoothedSoc) > 5.0f) {
      s_smoothedSoc = socInstant;
#ifdef DEBUG_LOG
      Serial.printf("SOC SNAP: V=%.2fV virt=%.2fV -> %.1f%%\n",
                    V_rest, gVirtualVoltage, s_smoothedSoc);
#endif
      s_idleHighSocStartMs = 0;
      s_highVoltSnapStartMs = 0;
    }
    // w górę tylko po potwierdzeniu stabilnego wysokiego napięcia (ochrona przed phantom charge)
  }

  // Awaryjny snap do napięcia: pełne ogniwo (wysokie V), brak obciążenia i SOC wyraźnie zaniżony.
  // Działa także, gdy detekcja ładowarki zawiedzie (INA brak) – po ~0.8 s bez obciążenia zrównuje % z napięciem.
  bool needsHighVoltSnap = restingNoLoad &&
                           (highVoltageRest || highVoltageVirt) &&
                           isfinite(socInstant) &&
                           (socInstant - s_smoothedSoc) > 12.0f;
  if (needsHighVoltSnap) {
    if (s_highVoltSnapStartMs == 0) s_highVoltSnapStartMs = gNow;
    if (gNow - s_highVoltSnapStartMs >= 800UL) {
      s_smoothedSoc = socInstant;
      s_highVoltSnapStartMs = 0;
      s_idleHighSocStartMs = 0;
      static bool gaugeQuickstartDone = false;
      if (!gaugeQuickstartDone) {
        max17043QuickStart(); // odśwież algorytm gauge, gdy SOC ewidentnie zaniżony przy wysokim napięciu
        gaugeQuickstartDone = true;
      }
    }
  } else {
    s_highVoltSnapStartMs = 0;
  }

  // Integracja energii (Wh) na podstawie mocy z INA / estymacji
  if (lastEnergyUpdateMs == 0) lastEnergyUpdateMs = gNow;
  float dt_s = (gNow - lastEnergyUpdateMs) * 0.001f;
  lastEnergyUpdateMs = gNow;
  float energyW = signedW;
  if (!isfinite(energyW) && isfinite(measuredW)) {
    energyW = chargerNow ? measuredW : -measuredW;
  }
  if (isfinite(energyW) && fabsf(energyW) > 0.1f && dt_s > 0.0f) {
    float dWh = energyW * dt_s / 3600.0f;
    gEnergyLeft_Wh = clampFloat(gEnergyLeft_Wh + dWh, 0.0f, BATTERY_USABLE_WH_EST);
  }

  s_smoothedSoc = clampFloat(s_smoothedSoc, 0.0f, 100.0f);
  SOC_slow = s_smoothedSoc;
  gSocSlow = s_smoothedSoc;
  // SOC_MAX zostaje jako ostatni poprawny odczyt z gauge (jeśli był)

  // Korekta energii z SOC w spoczynku (usuwa dryf z NVS/estymacji)
  if (!chargerNow && restingNoLoad && !gIsAnalyzing && isfinite(SOC_slow)) {
    float targetWh = socToEnergyWh(SOC_slow);
    if (isfinite(targetWh)) {
      if (!isfinite(gEnergyLeft_Wh)) gEnergyLeft_Wh = targetWh;
      float diff = targetWh - gEnergyLeft_Wh;
      float absDiff = fabsf(diff);
      const float SNAP_WH = 4.0f; // ~25% pakietu
      float alpha = (absDiff > SNAP_WH) ? 0.20f : 0.05f;
      gEnergyLeft_Wh += diff * alpha;
      gEnergyLeft_Wh = clampFloat(gEnergyLeft_Wh, 0.0f, BATTERY_USABLE_WH_EST);
    }
  }

  // Średni koszt sesji z kontrolera (J -> Wh) + EMA
  float avgSessJ = gLastSessionOutputs.avgSessionEnergy_J;
  if (isfinite(avgSessJ) && avgSessJ > 50.0f) {
    float avgSessWh = avgSessJ / 3600.0f;
    avgSessWh = clampFloat(avgSessWh, SESSION_ENERGY_MIN_WH, SESSION_ENERGY_MAX_WH);
    gSessEnergyAvg_Wh += (avgSessWh - gSessEnergyAvg_Wh) * SESSION_ENERGY_ALPHA;
    gSessEnergyAvg_Wh = clampFloat(gSessEnergyAvg_Wh, SESSION_ENERGY_MIN_WH, SESSION_ENERGY_MAX_WH);
  } else {
    gSessEnergyAvg_Wh = clampFloat(gSessEnergyAvg_Wh, SESSION_ENERGY_MIN_WH, SESSION_ENERGY_MAX_WH);
  }

  recomputeSessionsLeft();

}
