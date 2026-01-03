#include "app_globals.h"

#include <math.h>

#include "app_constants.h"
#include "state_defs.h"
#include "neopixel_hud.h"

#include <Adafruit_BMP280.h>
#ifdef ESP32
#include <SensorQMI8658.hpp>
#include <esp_attr.h>
#endif

bool gFanManualOverride = false;
uint32_t gFanOverrideUntilMs = 0;

bool gFireButtonPressEvent = false;
bool gFireButtonHeldState = false;
bool gPendingSessionPersistence = false;
bool gPullDetected = false;
float gFlowNorm = 0.0f;
bool gPressureFaultActive = false;
volatile bool gPendingDeepSleep = false;
uint8_t gTempFaultCount = 0;
bool gTempLogEnabled = false;
bool gGaugeFaultAllowHeat = false;

float gSessionTempTargetC = SESSION_TEMP_TARGET_C;
int gSessionPullCount = 0;
UsbSource gUsbSource = UsbSource::NONE;
float gUsbPowerLastW = NAN;
uint32_t gUsbLastSampleMs = 0;
float gTtfSec = NAN;
float gPreheatProgressPx = 0.0f;
float gTtnsiSec = NAN;
NeoPixelMode gNeoPixelModeHud = NeoPixelMode::Off;

Adafruit_BMP280 bmp280Sensor;
bool bmp280Ready = false;
uint8_t gPressureSensorI2cAddr = 0;
#ifdef ESP32
SensorQMI8658 qmi;
IMUdata qmiAcc{};
IMUdata qmiGyro{};
float prevAx = 0.0f;
float prevAy = 0.0f;
float prevAz = 0.0f;
bool motionReady = false;
RTC_DATA_ATTR bool gHudFlipRtc = false;
#endif
uint32_t dbgLastHeartbeatMs = 0;
unsigned long lastMotionTime = 0;

float SOC_start_session = 0.0f;
float SOC_end_session = 0.0f;
uint32_t sessionStartMs = 0;
float gLastSessionDuration_s = NAN;
float gAvgSessionDuration_s = NAN;
bool gSessionLearningActive = false;

bool gSoakDoneForPixel = false;
uint32_t gSoakStartMs = 0;
uint32_t gPostPullSoakStartMs = 0;

bool safetyCriticalError = false;

uint32_t lastLoopMs = 0;
bool gWdtArmed = false;

uint32_t lastRestSampleMs = 0;
uint32_t lowVCutStartMs = 0;

bool fadeActive = false;
uint32_t fadeStartMs = 0;
uint32_t fadeDurationMs = 0;
float fadeStartPWM = 0.0f;
State fadeNextState = State::IDLE;
bool fadeCallEndSession = false;

bool restSampleActive = false;
uint32_t restSampleEndMs = 0;
float restSamplePrevPWM = 0.0f;

uint32_t lastUserActivityMs = 0;
uint32_t lastTempSampleMs = 0;
uint32_t lastPressureSampleMs = 0;
bool gSessionPullSeen = false;
bool gUpsideLock = false;
uint32_t gFirstPullMs = 0;
uint32_t preheatStartMs = 0;

bool lowBattBlinkActive = false;
uint32_t lowBattBlinkStartMs = 0;

uint32_t gSessionCount = 1;
#ifdef ESP32
RTC_DATA_ATTR char gLastFinishCode = 0;
RTC_DATA_ATTR uint8_t gFinishSleepCount = 0;
#else
char gLastFinishCode = 0;
uint8_t gFinishSleepCount = 0;
#endif

uint32_t heatingStartMs = 0;
uint32_t heatingOnStartMs = 0;
uint32_t heatingOnAccumMs = 0;
uint32_t lastHeaterOffMs = 0;
bool socRestReady = false;

uint32_t lastPuffMs = 0;
uint32_t lastMotionMs = 0;

float pressureRawPa = NAN;
float pressureBaselinePa = NAN;
bool pressureBaselineReady = false;
float pressureBaselineSum = 0.0f;
uint8_t pressureBaselineCount = 0;
uint32_t pressureBaselineLastMs = 0;
float flowNormRaw = 0.0f;
uint32_t flowBelowThresholdSinceMs = 0;
uint8_t pullCntOn = 0;
uint8_t pullCntOff = 0;

float gBatteryCycles = 4.0f;
// BikeWorkshop - VLAPS ver. b@ta 1.01
