#include "app_persistence.h"

#include <math.h>
#include "app_constants.h"
#include "app_globals.h"
#include "app_state.h"
#include "nvs_crc.h"

#ifdef ESP32
#include <Preferences.h>

static Preferences prefs;
constexpr const char* PREF_NAMESPACE = "cfg";
constexpr const char* PREF_KEY_CAVG  = "cavg";
constexpr const char* PREF_KEY_SCNT  = "scnt";
constexpr const char* PREF_KEY_CYC   = "cyc";
constexpr const char* PREF_KEY_AVG_DUR = "avg_dur";
constexpr const char* PREF_KEY_CFG_BLOB = "cfg_blob";
constexpr uint32_t NVS_CFG_VERSION = 1;

struct NvsConfigData {
  uint32_t version;
  float cavg;
  uint32_t sessionCount;
  float cycles;
  uint32_t crc32;
};

void loadCavgFromEEPROM() {
  if (!prefs.begin(PREF_NAMESPACE, true)) return;
  bool loaded = false;
  size_t blobLen = prefs.getBytesLength(PREF_KEY_CFG_BLOB);
  if (blobLen == sizeof(NvsConfigData)) {
    NvsConfigData data{};
    size_t got = prefs.getBytes(PREF_KEY_CFG_BLOB, &data, sizeof(data));
    if (got == sizeof(data) && data.version == NVS_CFG_VERSION) {
      uint32_t crc = crc32_compute(reinterpret_cast<const uint8_t*>(&data),
                                   offsetof(NvsConfigData, crc32));
      if (crc == data.crc32) {
        if (isfinite(data.cavg) && data.cavg >= C_MIN && data.cavg <= C_MAX) {
          C_avg = data.cavg;
        }
        gSessionCount = (data.sessionCount == 0) ? 1 : data.sessionCount;
        if (isfinite(data.cycles) && data.cycles >= 0.0f && data.cycles < 10000.0f) {
          gBatteryCycles = data.cycles;
        } else {
          gBatteryCycles = 4.0f;
        }
        loaded = true;
      }
    }
  }
  if (!loaded) {
    float savedCavg = prefs.getFloat(PREF_KEY_CAVG, NAN);
    uint32_t savedCnt = prefs.getUInt(PREF_KEY_SCNT, 1);
    float savedCycles = prefs.getFloat(PREF_KEY_CYC, NAN);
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
  float savedAvgDur = prefs.getFloat(PREF_KEY_AVG_DUR, NAN);
  if (isfinite(savedAvgDur) && savedAvgDur > 0.0f && savedAvgDur < 36000.0f) {
    gAvgSessionDuration_s = savedAvgDur;
  }
  prefs.end();
}

void saveCavgToEEPROM() {
  if (!prefs.begin(PREF_NAMESPACE, false)) return;
  NvsConfigData data{};
  data.version = NVS_CFG_VERSION;
  data.cavg = C_avg;
  data.sessionCount = gSessionCount;
  data.cycles = gBatteryCycles;
  data.crc32 = crc32_compute(reinterpret_cast<const uint8_t*>(&data),
                             offsetof(NvsConfigData, crc32));
  prefs.putBytes(PREF_KEY_CFG_BLOB, &data, sizeof(data));
  prefs.putFloat(PREF_KEY_CAVG, C_avg);
  prefs.putUInt(PREF_KEY_SCNT, gSessionCount);
  prefs.putFloat(PREF_KEY_CYC, gBatteryCycles);
  if (isfinite(gAvgSessionDuration_s) && gAvgSessionDuration_s > 0.0f) {
    prefs.putFloat(PREF_KEY_AVG_DUR, gAvgSessionDuration_s);
  } else {
    prefs.putFloat(PREF_KEY_AVG_DUR, -1.0f);
  }
  prefs.end();
}
#else
void loadCavgFromEEPROM() {}
void saveCavgToEEPROM() {}
#endif
// BikeWorkshop - VLAPS ver. b@ta 1.01
