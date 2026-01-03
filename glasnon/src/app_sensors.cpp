#include "app_sensors.h"

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <math.h>

#include <Adafruit_BMP280.h>
#ifdef ESP32
#include <SensorQMI8658.hpp>
#endif

#include "app_constants.h"
#include "app_debug.h"
#include "app_globals.h"
#include "app_input.h"
#include "app_state.h"
#include "app_utils.h"
#include "hw_pins.h"
#include "i2c_utils.h"
#include "error_log.h"

// ====================================================================
//  SENSORS
// ====================================================================

void max6675Init() {
  pinMode(MAX6675_CS, OUTPUT);
  pinMode(MAX6675_SO, INPUT);
  digitalWrite(MAX6675_CS, HIGH);
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

float max6675ReadCelsius() {
  // Odczyt 16-bit (SPI mode 0): [15:3] temp * 0.25C, bit2 = fault (otwarta termopara)
  // Uwaga: dzielimy magistralę SPI z TFT, dlatego używamy transakcji SPI zamiast bit-bangu.
  static const SPISettings MAX6675_SPI(2000000, MSBFIRST, SPI_MODE0);
  auto readRaw = []() -> uint16_t {
    digitalWrite(MAX6675_CS, LOW);
    delayMicroseconds(2);
    uint16_t v = SPI.transfer16(0x0000);
    digitalWrite(MAX6675_CS, HIGH);
    return v;
  };
  auto median3 = [](uint16_t a, uint16_t b, uint16_t c) -> uint16_t {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
  };

  SPI.beginTransaction(MAX6675_SPI);
  digitalWrite(TFT_CS, HIGH); // na wszelki wypadek odetnij TFT podczas odczytu MAX6675
  // 3 szybkie odczyty -> median redukuje sporadyczne "glitche" na SPI/EMI
  uint16_t v1 = readRaw();
  uint16_t v2 = readRaw();
  uint16_t v3 = readRaw();
  uint16_t v  = median3(v1, v2, v3);
  SPI.endTransaction();

  if (v & 0x4) {
    return NAN; // błąd czujnika / otwarta termopara
  }

  v >>= 3;
  return v * 0.25f;
}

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
  static bool pressureMissingLogged = false;
  gPressureSensorI2cAddr = 0;

  for (uint8_t addr : addresses) {
    if (bmp280Sensor.begin(addr)) {
      gPressureSensorI2cAddr = addr;
      bmp280Sensor.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,   // temperatura
        Adafruit_BMP280::SAMPLING_X16,  // ciśnienie
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_1
      );
      bmp280Ready = true;
      pressureMissingLogged = false;
      VDBG("BMP280 ready @ 0x%02X\n", addr);
      return true;
    }
  }

  bmp280Ready = false;
  if (!pressureMissingLogged) {
    errorLogAdd(ErrorCode::PressureSensorMissing, 0.0f, 0.0f);
      pressureMissingLogged = true;
    }
    VDBG("BMP280 not detected (0x76/0x77)\n");
    return false;
  }

bool initMotionSensor() {
  static bool motionMissingLogged = false;
  motionReady = false;
  bool ok = qmi.begin(Wire, QMI8658_L_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL) ||
            qmi.begin(Wire, QMI8658_H_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL);
  if (!ok) {
    if (!motionMissingLogged) {
      errorLogAdd(ErrorCode::MotionSensorMissing, 0.0f, 0.0f);
      motionMissingLogged = true;
    }
    Serial.println("[ERROR] Błąd: Nie znaleziono czujnika QMI8658. Wyłączam wake-on-motion.");
    return false;
  }
  motionMissingLogged = false;

  qmi.configAccelerometer(
    SensorQMI8658::ACC_RANGE_4G,
    SensorQMI8658::ACC_ODR_62_5Hz,
    SensorQMI8658::LPF_MODE_3
  );
  qmi.configGyroscope(
    SensorQMI8658::GYR_RANGE_256DPS,
    SensorQMI8658::GYR_ODR_56_05Hz,
    SensorQMI8658::LPF_MODE_3
  );
  qmi.enableGyroscope();
  qmi.enableAccelerometer();
  lastMotionTime = millis();
  prevAx = prevAy = prevAz = 0.0f;
  motionReady = true;
  VDBG("QMI8658 runtime OK (ACC 4g @62.5Hz LPF3, GYR 256dps @56.05Hz LPF3)\n");
  return true;
}

void updatePressureSensor() {
  if (!gDoStep) return;

  static uint32_t lastBmpRetryMs = 0;
  static uint8_t pressureFailCount = 0;
  static bool lastPressureFault = false;

  float samplePa = NAN;
  if (!readChamberPressurePa(samplePa) || !isfinite(samplePa)) {
    if (pressureFailCount < 255) pressureFailCount++;
    if (pressureFailCount >= 5) {
      gPressureFaultActive = true;
    }
    if (gPressureFaultActive && !lastPressureFault) {
      errorLogAdd(ErrorCode::PressureFault, pressureRawPa, gFlowNorm);
    }
    lastPressureFault = gPressureFaultActive;
    if ((gNow - lastBmpRetryMs) >= 1000UL) {
      lastBmpRetryMs = gNow;
      i2cRecoverBus(ErrorCode::I2cRecover_BMP280, gPressureSensorI2cAddr);
      if (initPressureSensor()) {
        pressureFailCount = 0;
        gPressureFaultActive = false;
      }
    }
    // Brak danych - powoli wygaszaj flowNorm i luzuj zaciąg.
    flowNormRaw = 0.0f;
    gFlowNorm   = gFlowNorm + FLOW_FILTER_ALPHA * (0.0f - gFlowNorm);
    lastPressureSampleMs = gNow; // traktuj brak próbki jako "odświeżone" by nie zadziałał stale-cut
    if (gPullDetected) {
      if (flowBelowThresholdSinceMs == 0) {
        flowBelowThresholdSinceMs = gNow;
      } else if (gNow - flowBelowThresholdSinceMs >= FLOW_RELEASE_HOLD_MS) {
        updatePullDebounce(false);
        if (!gPullDetected) {
          flowBelowThresholdSinceMs = 0;
        }
      }
    } else {
      flowBelowThresholdSinceMs = 0;
      pullCntOn = 0;
      pullCntOff = 0;
    }
    return;
  }

  pressureFailCount = 0;
  gPressureFaultActive = false;
  lastPressureFault = false;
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
  // Jeśli ciśnienie jest wyższe niż baseline o >1% pełnej skali przez 5 s w stanach pasywnych -> deep sleep
  static uint32_t pressureHighSinceMs = 0;
  // Wyłączone usypianie na bazie ciśnienia (było podatne na fałszywe triggery)
  (void)pressureHighSinceMs;
#endif

  bool pullNow = (gFlowNorm >= FLOW_DETECT_THRESHOLD);
  updatePullDebounce(pullNow);
  updateActivityFromSensors(gPullDetected, false); // aktualizuj aktywność na każdej próbce, wykryj zbocze wewnątrz

#ifdef DEBUG_LOG
  static uint32_t lastPressureLogMs = 0;
  if (gNow - lastPressureLogMs >= 250UL) {
    lastPressureLogMs = gNow;
    VDBG("FLOW: raw=%.1fPa base=%.1fPa flow=%.2f pull=%d\n",
        pressureRawPa,
        pressureBaselinePa,
        gFlowNorm,
        gPullDetected ? 1 : 0);
  }
#endif
}

float readTemperatureC(bool force) {
  static constexpr uint32_t MAX6675_MIN_SAMPLE_MS = 220;
  static uint32_t lastReadMs = 0;
  static float lastVal = NAN;
  static bool tempFaultLogged = false;
  uint32_t now = millis();

  // nie czytaj częściej niż co ~220 ms, chyba że wymuszone
  if (!force && (now - lastReadMs) < MAX6675_MIN_SAMPLE_MS) {
    return lastVal;
  }
  lastReadMs = now;

  float tC = max6675ReadCelsius();
  if (isnan(tC) || tC < -50.0f || tC > 600.0f) {
    if (gTempFaultCount < 255) gTempFaultCount++;
    if (!tempFaultLogged && gTempFaultCount >= TEMP_FAULT_MAX) {
      errorLogAdd(ErrorCode::TempFault, lastVal, (float)gTempFaultCount);
      tempFaultLogged = true;
    }
    return lastVal; // zostaw poprzednią wartość
  }
  gTempFaultCount = 0; // reset błędów na poprawnej próbce
  tempFaultLogged = false;

  // Minimalne wygładzanie: stabilniejszy HUD i mniej "pływający" PID, bez dużego laga.
  // Dla większych skoków (realna zmiana temperatury) reagujemy szybciej.
  if (!isfinite(lastVal)) {
    lastVal = tC;
  } else {
    float delta = tC - lastVal;
    // Delikatny debounce/histereza: ignoruj drobne wahania (np. kwantyzacja 0.25°C).
    // Gdy grzejemy, próg jest mniejszy (żeby nie spowalniać kontroli).
    const float deadbandC = heaterOn ? 0.25f : 0.50f;
    if (fabsf(delta) >= deadbandC) {
      float alpha = (fabsf(delta) >= 6.0f) ? 0.6f : 0.25f;
      lastVal += alpha * delta;
    }
  }

  lastTempSampleMs = now;
  return lastVal;
}
