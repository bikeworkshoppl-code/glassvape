#pragma once

#include <stdint.h>
#include "state_defs.h"

#ifdef ESP32
#include <SensorQMI8658.hpp>
extern bool gHudFlipRtc;
#endif
#include "neopixel_hud.h"

class Adafruit_BMP280;
extern bool gFanManualOverride;
extern uint32_t gFanOverrideUntilMs;

extern bool gFireButtonPressEvent;
extern bool gFireButtonHeldState;
extern bool gPendingSessionPersistence;
extern bool gPullDetected;
extern float gFlowNorm;
extern bool gPressureFaultActive;
extern volatile bool gPendingDeepSleep;
extern uint8_t gTempFaultCount;
extern bool gTempLogEnabled;
extern bool gGaugeFaultAllowHeat;

extern float gSessionTempTargetC;
extern int gSessionPullCount;
extern UsbSource gUsbSource;
extern float gUsbPowerLastW;
extern uint32_t gUsbLastSampleMs;
extern float gTtfSec;
extern float gPreheatProgressPx;
extern float gTtnsiSec;
extern NeoPixelMode gNeoPixelModeHud;

extern Adafruit_BMP280 bmp280Sensor;
extern bool bmp280Ready;
extern uint8_t gPressureSensorI2cAddr;
#ifdef ESP32
extern SensorQMI8658 qmi;
extern IMUdata qmiAcc;
extern IMUdata qmiGyro;
extern float prevAx;
extern float prevAy;
extern float prevAz;
extern bool motionReady;
#endif
extern uint32_t dbgLastHeartbeatMs;
extern unsigned long lastMotionTime;

extern float SOC_start_session;
extern float SOC_end_session;
extern uint32_t sessionStartMs;
extern float gLastSessionDuration_s;
extern float gAvgSessionDuration_s;
extern bool gSessionLearningActive;

extern bool gSoakDoneForPixel;
extern uint32_t gSoakStartMs;
extern uint32_t gPostPullSoakStartMs;

extern bool safetyCriticalError;

extern uint32_t lastLoopMs;
extern bool gWdtArmed;

extern uint32_t lastRestSampleMs;
extern uint32_t lowVCutStartMs;

extern bool fadeActive;
extern uint32_t fadeStartMs;
extern uint32_t fadeDurationMs;
extern float fadeStartPWM;
extern State fadeNextState;
extern bool fadeCallEndSession;

extern bool restSampleActive;
extern uint32_t restSampleEndMs;
extern float restSamplePrevPWM;

extern uint32_t lastUserActivityMs;
extern uint32_t lastTempSampleMs;
extern uint32_t lastPressureSampleMs;
extern bool gSessionPullSeen;
extern bool gUpsideLock;
extern uint32_t gFirstPullMs;
extern uint32_t preheatStartMs;

extern bool lowBattBlinkActive;
extern uint32_t lowBattBlinkStartMs;

extern uint32_t gSessionCount;
extern char gLastFinishCode;
extern uint8_t gFinishSleepCount;

extern uint32_t heatingStartMs;
extern uint32_t heatingOnStartMs;
extern uint32_t heatingOnAccumMs;
extern uint32_t lastHeaterOffMs;
extern bool socRestReady;

extern uint32_t lastPuffMs;
extern uint32_t lastMotionMs;

extern float pressureRawPa;
extern float pressureBaselinePa;
extern bool pressureBaselineReady;
extern float pressureBaselineSum;
extern uint8_t pressureBaselineCount;
extern uint32_t pressureBaselineLastMs;
extern float flowNormRaw;
extern uint32_t flowBelowThresholdSinceMs;
extern uint8_t pullCntOn;
extern uint8_t pullCntOff;

extern float gBatteryCycles;
// BikeWorkshop - VLAPS ver. b@ta 1.01
