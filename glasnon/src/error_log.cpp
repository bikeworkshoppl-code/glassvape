#include "error_log.h"

#ifdef ESP32
#include <Preferences.h>
#endif

#include <Arduino.h>
#include <math.h>

#include "app_state.h"
#include "app_utils.h"
#include "nvs_crc.h"

namespace {

constexpr uint8_t ERRLOG_SIZE = 16;
constexpr uint32_t ERRLOG_VERSION = 1;
constexpr const char* ERRLOG_NAMESPACE = "err";
constexpr const char* ERRLOG_KEY = "err_blob";

struct ErrorLogEntry {
  uint32_t seq = 0;
  uint32_t ms = 0;
  uint8_t code = 0;
  uint8_t state = 0;
  float v1 = NAN;
  float v2 = NAN;
};

struct ErrorLogData {
  uint32_t version = ERRLOG_VERSION;
  uint32_t seq = 0;
  uint8_t head = 0;
  uint8_t count = 0;
  ErrorLogEntry entries[ERRLOG_SIZE];
  uint32_t crc32 = 0;
};

static ErrorLogData gErrData{};
static bool gErrLoaded = false;

static void resetErrData() {
  gErrData = ErrorLogData();
  gErrData.version = ERRLOG_VERSION;
  gErrData.seq = 0;
  gErrData.head = 0;
  gErrData.count = 0;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

static void loadErrData() {
  if (gErrLoaded) return;
  gErrLoaded = true;
#ifdef ESP32
  Preferences prefs;
  if (!prefs.begin(ERRLOG_NAMESPACE, true)) {
    resetErrData();
    return;
  }
  size_t blobLen = prefs.getBytesLength(ERRLOG_KEY);
  if (blobLen == sizeof(ErrorLogData)) {
    ErrorLogData tmp{};
    size_t got = prefs.getBytes(ERRLOG_KEY, &tmp, sizeof(tmp));
    if (got == sizeof(tmp) && tmp.version == ERRLOG_VERSION) {
      uint32_t crc = crc32_compute(reinterpret_cast<const uint8_t*>(&tmp),
                                   offsetof(ErrorLogData, crc32));
      if (crc == tmp.crc32) {
        gErrData = tmp;
        prefs.end();
        return;
      }
    }
  }
  prefs.end();
#endif
  resetErrData();
}

static void saveErrData() {
#ifdef ESP32
  Preferences prefs;
  if (!prefs.begin(ERRLOG_NAMESPACE, false)) return;
  gErrData.crc32 = crc32_compute(reinterpret_cast<const uint8_t*>(&gErrData),
                                 offsetof(ErrorLogData, crc32));
  prefs.putBytes(ERRLOG_KEY, &gErrData, sizeof(gErrData));
  prefs.end();
#endif
}

} // namespace

const char* errorCodeToString(ErrorCode code) {
  switch (code) {
    case ErrorCode::GaugeFault:     return "GAUGE_FAULT";
    case ErrorCode::PressureFault:  return "PRESSURE_FAULT";
    case ErrorCode::TempFault:      return "TEMP_FAULT";
    case ErrorCode::TempStale:      return "TEMP_STALE";
    case ErrorCode::PressureStale:  return "PRESS_STALE";
    case ErrorCode::TempHardCut:    return "TEMP_HARD_CUT";
    case ErrorCode::InaOvercurrent: return "INA_OVERCURRENT";
    case ErrorCode::LowVCut:        return "VLOAD_CUT";
    case ErrorCode::BatterySanity:  return "BAT_SANITY";
    case ErrorCode::GaugeMissing:   return "GAUGE_MISSING";
    case ErrorCode::PressureSensorMissing: return "PRESSURE_MISSING";
    case ErrorCode::MotionSensorMissing: return "MOTION_MISSING";
    case ErrorCode::HeaterInvalidState: return "HEATER_INVALID_STATE";
    case ErrorCode::HeaterDisableFail: return "HEATER_DISABLE_FAIL";
    case ErrorCode::LoopOverrun:    return "LOOP_OVERRUN";
    case ErrorCode::Ina260Missing: return "INA260_MISSING";
    case ErrorCode::I2cRecover_MAX17043: return "I2C_RECOVER_MAX17043";
    case ErrorCode::I2cRecover_BMP280: return "I2C_RECOVER_BMP280";
    case ErrorCode::I2cRecover_INA260: return "I2C_RECOVER_INA260";
    case ErrorCode::I2cRecover_QMI8658: return "I2C_RECOVER_QMI8658";
    default:                        return "UNKNOWN";
  }
}

void errorLogInit() {
  loadErrData();
}

void errorLogAdd(ErrorCode code, float v1, float v2) {
  loadErrData();
  ErrorLogEntry &e = gErrData.entries[gErrData.head];
  gErrData.seq++;
  e.seq = gErrData.seq;
  e.ms = (gNow != 0) ? gNow : millis();
  e.code = static_cast<uint8_t>(code);
  e.state = static_cast<uint8_t>(state);
  e.v1 = v1;
  e.v2 = v2;
  gErrData.head = (uint8_t)((gErrData.head + 1) % ERRLOG_SIZE);
  if (gErrData.count < ERRLOG_SIZE) {
    gErrData.count++;
  }
  saveErrData();
}

void errorLogDump() {
  loadErrData();
  if (gErrData.count == 0) {
    Serial.println("ERRLOG: empty");
    return;
  }
  Serial.printf("ERRLOG: count=%u seq=%lu\n", gErrData.count, (unsigned long)gErrData.seq);
  uint8_t start = (uint8_t)((gErrData.head + ERRLOG_SIZE - gErrData.count) % ERRLOG_SIZE);
  for (uint8_t i = 0; i < gErrData.count; ++i) {
    uint8_t idx = (uint8_t)((start + i) % ERRLOG_SIZE);
    const ErrorLogEntry &e = gErrData.entries[idx];
    State st = static_cast<State>(e.state);
    Serial.printf("#%lu t=%lums code=%s state=%s v1=%.3f v2=%.3f\n",
                  (unsigned long)e.seq,
                  (unsigned long)e.ms,
                  errorCodeToString(static_cast<ErrorCode>(e.code)),
                  stateToString(st),
                  e.v1,
                  e.v2);
  }
}

void errorLogClear() {
  resetErrData();
  saveErrData();
  Serial.println("ERRLOG: cleared");
}

bool errorLogGetLastCode(uint8_t &code) {
  loadErrData();
  if (gErrData.count == 0) return false;
  uint8_t lastIdx = (uint8_t)((gErrData.head + ERRLOG_SIZE - 1) % ERRLOG_SIZE);
  code = gErrData.entries[lastIdx].code;
  return (code != 0);
}
