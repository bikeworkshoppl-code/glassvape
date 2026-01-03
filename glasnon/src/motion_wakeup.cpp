#include "motion_wakeup.h"

#include <Wire.h>
#include <math.h>
#include "error_log.h"
#include "i2c_utils.h"

#ifdef ESP32
// Prosty debug lokalny
#define DEBUG_LOG 1
#ifdef DEBUG_LOG
#define MW_LOG(...) Serial.printf(__VA_ARGS__)
#else
#define MW_LOG(...)
#endif

// QMI8658 – podstawowe rejestry (wg. typowych breakoutów)
namespace mw {
static const uint8_t QMI_ADDR      = 0x6B; // QMI8658C na I2C 0x6B
static uint8_t gQmiAddr            = QMI_ADDR;
constexpr uint8_t REG_CHIP_ID      = 0x00;
constexpr uint8_t REG_CTRL1        = 0x02; // ctrl / INT push-pull
constexpr uint8_t REG_CTRL2        = 0x03; // power/odr accel
constexpr uint8_t REG_CTRL3        = 0x04; // power/odr gyro
constexpr uint8_t REG_CTRL5        = 0x06; // LPF enable
constexpr uint8_t REG_CTRL7        = 0x08; // enable bits (aEN)
constexpr uint8_t REG_CTRL9        = 0x0A; // command register (WRITE_WOM_SETTING)
constexpr uint8_t REG_CAL1_L       = 0x0B; // WoM threshold (1 mg / LSB)
constexpr uint8_t REG_CAL1_H       = 0x0C; // WoM INT/blanking config
constexpr uint8_t REG_STATUS1      = 0x2F; // STATUS1 – WoM flag, odczyt czyści INT
constexpr uint8_t REG_DATA_ACC     = 0x35; // 6 bajtów XYZ LSB/MSB
constexpr uint8_t REG_RESET        = 0x60; // soft reset
constexpr uint8_t CHIP_ID_EXPECTED = 0x05; // typowa wartość dla QMI8658

constexpr float   ACC_LSB_TO_MG       = 8000.0f / 32768.0f; // ±8 g -> mg
constexpr uint16_t DEFAULT_MOT_TH_MG  = 150;      // WoM fallback próg (mg)
constexpr uint16_t DEFAULT_MOT_DUR_MS = 200;      // domyślny czas (ms)

static bool imuReady = false;
static bool gLlInitDone = false;
static bool gMotionCalibNoisy = false;

static bool qmiWrite8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(gQmiAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool qmiReadBlock(uint8_t startReg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(gQmiAddr);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) {
    i2cRecoverBus(ErrorCode::I2cRecover_QMI8658, gQmiAddr);
    return false;
  }

  uint8_t n = Wire.requestFrom(int(gQmiAddr), int(len));
  if (n != len) {
    i2cRecoverBus(ErrorCode::I2cRecover_QMI8658, gQmiAddr);
    return false;
  }

  for (size_t i = 0; i < len; ++i) {
    buf[i] = Wire.read();
  }
  return true;
}

static bool qmiInitLowLevel() {
  uint8_t who = 0;
  if (!qmiReadBlock(REG_CHIP_ID, &who, 1)) {
    MW_LOG("QMI8658: WHO_AM_I read failed @0x%02X\n", gQmiAddr);
    return false;
  }
  if (who != CHIP_ID_EXPECTED) {
    MW_LOG("QMI8658: unexpected WHO_AM_I=0x%02X (exp=0x%02X)\n", who, CHIP_ID_EXPECTED);
  }

  if (!qmiWrite8(REG_RESET, 0xB0)) {
    MW_LOG("QMI8658: soft reset write failed\n");
    return false;
  }
  delay(20);

  bool ok = true;
  // CTRL1: SIM=0, ADDR_AI=1, BE=0, INT push-pull, SensorEnable=1
  ok &= qmiWrite8(REG_CTRL1, 0x48);
  ok &= qmiWrite8(REG_CTRL2, 0x23); // ACC ±8 g, ODR 1000 Hz
  ok &= qmiWrite8(REG_CTRL3, 0x53); // GYR ±512 dps, ODR 1000 Hz
  ok &= qmiWrite8(REG_CTRL5, 0x11); // LPF enable for acc+gyro
  ok &= qmiWrite8(REG_CTRL7, 0x03); // enable ACC+GYR

  if (!ok) {
    MW_LOG("QMI8658: low-level init config failed\n");
    return false;
  }

  MW_LOG("QMI8658: low-level init OK (who=0x%02X)\n", who);
  return true;
}

static bool ensureImuInit() {
  if (imuReady && gLlInitDone) return true;
  gLlInitDone = false;
  imuReady = qmiInitLowLevel();
  gLlInitDone = imuReady;
  return imuReady;
}

static bool qmiReadAccelMg(float &ax_mg, float &ay_mg, float &az_mg) {
  if (!ensureImuInit()) return false;

  uint8_t buf[12];
  if (!qmiReadBlock(REG_DATA_ACC, buf, sizeof(buf))) {
    MW_LOG("MOTION: accel block read failed\n");
    imuReady = false;
    gLlInitDone = false;
    return false;
  }

  int16_t ax = (int16_t)((buf[1] << 8) | buf[0]);
  int16_t ay = (int16_t)((buf[3] << 8) | buf[2]);
  int16_t az = (int16_t)((buf[5] << 8) | buf[4]);

  ax_mg = ax * ACC_LSB_TO_MG;
  ay_mg = ay * ACC_LSB_TO_MG;
  az_mg = az * ACC_LSB_TO_MG;

  MW_LOG("MOTION readAccel (ll): ax=%.1f ay=%.1f az=%.1f mg\n", ax_mg, ay_mg, az_mg);
  return true;
}

static uint8_t clampBlankingFromDuration(uint16_t durationMs) {
  uint8_t blanking = 4; // minimalny sensowny czas ciszy
  if (durationMs > 0) {
    uint32_t est = durationMs / 20;
    if (est == 0) est = 1;
    if (est > 8) est = 8; // zgodnie z poprzednią logiką
    blanking = uint8_t(est);
  }
  return blanking;
}

// Konfiguracja WoM (Wake-on-Motion) wg datasheet:
// - CAL1_L (0x0B): próg w mg (1 LSB = 1 mg)
// - CAL1_H (0x0C): [7:6]=00 → INT1, initial=0 (INT1 niski w spoczynku), [5:0]=blanking
// - CTRL9 (0x0A): 0x08 = WRITE_WOM_SETTING (ładuje CAL1_L/H)
// - STATUS1 (0x2F): odczyt czyści flagę WoM i ustawia INT1 w initial value
static bool imuConfigureWakeOnMotion(float threshold_mg, uint8_t blankingSamples) {
  if (!ensureImuInit()) return false;

  if (threshold_mg < 1.0f) threshold_mg = 1.0f;
  if (threshold_mg > 255.0f) threshold_mg = 255.0f;
  uint8_t thr = uint8_t(threshold_mg + 0.5f);
  uint8_t blank = blankingSamples & 0x3F;
  // bits 7:6 = 0b00 -> INT1, initial=0 (idle low, active high)
  uint8_t cal1h = (0b00 << 6) | blank;

  bool ok = true;
  ok &= qmiWrite8(REG_CAL1_L, thr);
  ok &= qmiWrite8(REG_CAL1_H, cal1h);
  ok &= qmiWrite8(REG_CTRL9, 0x08); // WRITE_WOM_SETTING

  if (!ok) {
    MW_LOG("QMI8658: WoM config failed (thr=%u blank=%u)\n", thr, cal1h);
    return false;
  }

  uint8_t cal1_l_rb = 0;
  uint8_t cal1_h_rb = 0;
  qmiReadBlock(REG_CAL1_L, &cal1_l_rb, 1);
  qmiReadBlock(REG_CAL1_H, &cal1_h_rb, 1);

  MW_LOG("QMI8658: WoM configured (thr=%u mg, blank=%u, CAL1_H=0x%02X)\n",
         thr, (unsigned)(cal1_h_rb & 0x3F), cal1_h_rb);
  return true;
}

static uint8_t imuClearInterrupt() {
  uint8_t status = 0xFF;
  if (qmiReadBlock(REG_STATUS1, &status, 1)) {
    MW_LOG("QMI8658: STATUS1=0x%02X (INT clear)\n", status);
  } else {
    MW_LOG("QMI8658: STATUS1 read failed (INT not cleared)\n");
  }
  return status;
}

// Kalibracja progu: próbkuj w spoczynku, licz średnią i max odchylenie
// Zwraca zawsze próg/duration (fallback do domyślnych przy dużym hałasie).
static void calibrateMotionThresholds(float &threshold_mg_out, uint16_t &duration_ms_out) {
  gMotionCalibNoisy = false;
  const uint32_t calibTimeMs = 600;      // krótsza kalibracja (~0.6 s)
  const uint32_t sampleIntervalMs = 20;  // 50 Hz
  uint32_t start = millis();
  float mean = 0.0f;
  float maxDev = 0.0f;
  uint32_t n = 0;

  while (millis() - start < calibTimeMs) {
    float ax, ay, az;
    if (qmiReadAccelMg(ax, ay, az)) {
      float mag = sqrtf(ax * ax + ay * ay + az * az);
      // aktualizuj mean online (prosty EMA)
      mean = (n == 0) ? mag : (0.95f * mean + 0.05f * mag);
      float dev = fabsf(mag - mean);
      if (dev > maxDev) maxDev = dev;
      ++n;
    }
    delay(sampleIntervalMs);
  }

  float noise = maxDev;
  if (noise < 10.0f) noise = 10.0f; // minimalna histereza 10 mg

  // Przy dużym hałasie lub mało próbek → domyślny wysoki próg/dur
  if (noise > 120.0f || n < 10) {
    gMotionCalibNoisy = true;
    threshold_mg_out = DEFAULT_MOT_TH_MG;
    duration_ms_out  = DEFAULT_MOT_DUR_MS;
    MW_LOG("Motion calib: noisy/low samples (n=%u, noise=%.1f mg) -> defaults th=%.0fmg dur=%ums\n",
           n, noise, threshold_mg_out, duration_ms_out);
    return;
  }

  // WoM próg bazujemy na szumie (delta), nie na mean: kilka razy noise, min 80 mg, max 255 mg
  float thr = 4.0f * noise;
  if (thr < 80.0f)  thr = 80.0f;
  if (thr > 255.0f) thr = 255.0f;

  threshold_mg_out = thr;
  duration_ms_out  = DEFAULT_MOT_DUR_MS;
  MW_LOG("Motion calib: mean=%.1f mg, noise=%.1f mg -> th=%.0f mg dur=%ums\n", mean, noise, threshold_mg_out, duration_ms_out);
}

static bool motionWakeWasCauseOfBootInternal() {
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  if (cause != ESP_SLEEP_WAKEUP_EXT1) return false;
  uint64_t status = esp_sleep_get_ext1_wakeup_status();
  return (status & (1ULL << PIN_MOTION_INT)) != 0;
}

} // namespace mw

using namespace mw;

// Public API implementations
bool motionWakeInit() {
  pinMode(PIN_MOTION_INT, INPUT_PULLDOWN);
  if (!ensureImuInit()) {
    MW_LOG("QMI8658: motionWakeInit -> init failed\n");
    return false;
  }
  return true;
}

bool motionWakeWasCauseOfBoot() {
  return motionWakeWasCauseOfBootInternal();
}

bool motionWakeCalibrateAndArm(bool goToDeepSleepAfter) {
  // WoM: INT1 idle LOW, event drives HIGH (EXT1 ANY_HIGH)
  pinMode(PIN_MOTION_INT, INPUT_PULLDOWN);

  if (!ensureImuInit()) {
    MW_LOG("QMI8658: imu init for WoM failed\n");
    return false;
  }
  float th = DEFAULT_MOT_TH_MG;
  uint16_t dur = DEFAULT_MOT_DUR_MS;
  calibrateMotionThresholds(th, dur);
  if (gMotionCalibNoisy) {
    MW_LOG("QMI8658: motion calibration detected activity (noisy), aborting deep sleep\n");
    return false;
  }

  uint8_t blanking = clampBlankingFromDuration(dur);

  if (!imuConfigureWakeOnMotion(th, blanking)) {
    MW_LOG("QMI8658: WoM config failed, aborting deep sleep arm\n");
    return false;
  }

  // Clear any pending WoM/INT before arming EXT1 to avoid immediate wake
  uint8_t status1 = imuClearInterrupt();
  (void)status1;
  delay(5);

  int intLevel = digitalRead(PIN_MOTION_INT);
  MW_LOG("QMI8658: INT1 (GPIO%d) before EXT1 arm = %d\n", PIN_MOTION_INT, intLevel);

  if (intLevel == HIGH) {
    MW_LOG("QMI8658: INT1 HIGH right after WoM+clear -> skip deep sleep arm to avoid immediate wake\n");
    return false;
  }

  esp_sleep_enable_ext1_wakeup(1ULL << PIN_MOTION_INT, ESP_EXT1_WAKEUP_ANY_HIGH);

  int intLevelAfter = digitalRead(PIN_MOTION_INT);
  MW_LOG("QMI8658: INT1 (GPIO%d) before deep sleep = %d\n", PIN_MOTION_INT, intLevelAfter);

  if (intLevelAfter == HIGH) {
    MW_LOG("QMI8658: INT1 HIGH after arming EXT1 -> abort deep sleep and disable EXT1 wake\n");
#ifdef ESP32
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT1);
#endif
    return false;
  }

  if (goToDeepSleepAfter) {
    MW_LOG("Entering deep sleep (WoM), INT1=GPIO%d, th=%.0fmg\n", PIN_MOTION_INT, th);
    esp_deep_sleep_start();
  }

  return true;
}

bool motionWakeDetect(float threshold_mg) {
  static bool  hasPrev = false;
  if (!imuReady) {
    hasPrev = false;
  }

  if (!ensureImuInit()) return false;

  float ax, ay, az;
  if (!qmiReadAccelMg(ax, ay, az)) return false;

  static float prevAx  = 0.0f;
  static float prevAy  = 0.0f;
  static float prevAz  = 0.0f;

  if (!hasPrev) {
    prevAx  = ax;
    prevAy  = ay;
    prevAz  = az;
    hasPrev = true;
    return false;
  }

  float dax = ax - prevAx;
  float day = ay - prevAy;
  float daz = az - prevAz;
  float dvec = sqrtf(dax * dax + day * day + daz * daz);
  MW_LOG("MOTION delta (ll driver) dax=%.1f day=%.1f daz=%.1f dVec=%.1f th=%.1f\n",
         dax, day, daz, dvec, threshold_mg);

  prevAx = ax;
  prevAy = ay;
  prevAz = az;

  bool active = (dvec >= threshold_mg);
  MW_LOG("MOTION decision (ll driver) dVec=%.1f >= th=%.1f -> %s\n",
         dvec, threshold_mg, active ? "ACTIVE" : "idle");
  return active;
}

#endif // ESP32
// BikeWorkshop - VLAPS ver. b@ta 1.01
