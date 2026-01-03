#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <Wire.h>
#include "error_log.h"

#ifdef ESP32
#include <driver/rtc_io.h>
#include <esp_sleep.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#endif

#ifndef DEBUG_LOG
#define DEBUG_LOG
#endif

#ifdef DEBUG_LOG
void initDebugSerial();
#define DBG_INIT() initDebugSerial()
#define DBG(...) do { Serial.printf(__VA_ARGS__); Serial.flush(); } while (0)
#else
#define DBG_INIT()
#define DBG(...)
#endif

enum class State : uint8_t {
  IDLE,
  PREHEAT,
  SESSION,
  LOW_BATT,
  COOLDOWN,
  CHARGE,
  FAULT
};

extern State state;
const char* stateToString(State s);

extern uint32_t gNow;
extern bool gDoStep;
extern bool gPendingDeepSleep;

namespace ChargeHud {

enum class UsbIndicator : uint8_t {
  None,
  Pc,
  Charger
};

struct HudContext {
  float socPct                 = NAN;
  float voltage                = NAN;
  bool  charging               = false;
  bool  full                   = false;
  float currentA               = NAN;
  float powerW                 = NAN;
  float ttfSec                 = NAN;
  bool  pull                   = false;
  bool  isAnalyzing            = false;
  float readyTargetPct         = NAN;
  UsbIndicator usb             = UsbIndicator::None;
  int   sessionsLeft           = -1;
  float avgSessionDuration_s   = NAN;
  int   sessionsDone           = -1;
  int   pullElapsedSec         = -1;
  float batteryCycles          = NAN;
  float tempC                  = NAN;
  float ttnsiSec               = NAN;
};

bool init();
void update(const HudContext &ctx);
void setFlipped(bool flipped);
bool inaPresent();
bool latestIna(float &currentA, float &powerW);
void powerOff();

} // namespace ChargeHud

constexpr int BIKE_LOGO_W = 114;
constexpr int BIKE_LOGO_H = 114;
extern const uint16_t BIKE_LOGO[BIKE_LOGO_W * BIKE_LOGO_H] PROGMEM;

// Hardware config
constexpr uint8_t PIN_HEATER_PWM    = 5;
#ifdef ESP32
constexpr uint8_t  HEATER_PWM_CHANNEL  = 0;
constexpr uint32_t HEATER_PWM_FREQ_HZ  = 20000;
constexpr uint8_t  HEATER_PWM_RES_BITS = 8;
#endif

constexpr uint8_t PIN_FAN_PWM       = 8;
#ifdef ESP32
constexpr uint8_t  FAN_PWM_CHANNEL  = 1;
constexpr uint32_t FAN_PWM_FREQ_HZ  = 20000;
constexpr uint8_t  FAN_PWM_RES_BITS = 8;
#endif

constexpr uint8_t MAX6675_SCK = 36;
constexpr uint8_t MAX6675_CS  = 18;
constexpr uint8_t MAX6675_SO  = 37;

constexpr uint8_t PIN_BUTTON_START  = 0;

constexpr int PIN_I2C_SDA = 42;
constexpr int PIN_I2C_SCL = 41;

#ifdef ESP32
constexpr int PIN_MOTION_INT = 3;
constexpr int TFT_I2C_POWER   = 21;
constexpr int TFT_CS_PIN      = 7;
constexpr int TFT_BACKLIGHT   = 45;
constexpr int TFT_DC_PIN      = 39;
constexpr int TFT_RESET_PIN   = 40;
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
#endif

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif
constexpr uint8_t PIN_LED_STATUS = LED_BUILTIN;

constexpr uint32_t SLEEP_TIMEOUT_MS = 10000;

void updateTimebase();
void blockingWaitMs(uint32_t ms);
void requestDeepSleep();
bool canSafelySleep();
void i2cRecoverBus(ErrorCode code, uint8_t address);

bool initPressureSensor();
bool readChamberPressurePa(float &outPa);
void max6675Init();
float max6675ReadCelsius();
float readTemperatureC(bool force = false);

bool isMAX17043Connected();
bool max17043ReadVoltage(float &outVoltage);
bool max17043ReadSOC(float &outSoc);
bool max17043PowerOnReset();
bool max17043SetRcomp(uint8_t rcomp);
bool max17043SetSleep(bool enable);
void max17043QuickStart();

bool motionWakeInit();
bool motionWakeWasCauseOfBoot();
bool motionWakeCalibrateAndArm(bool goToDeepSleepAfter = false);
bool motionWakeDetect(float threshold_mg = 35.0f);

void updateMotionActivity();
#ifdef ESP32
void updateHudOrientation();
#endif

void updateUserInterface();
void wakeUpFromDeepSleep();
void goToDeepSleep();
// BikeWorkshop - VLAPS ver. b@ta 1.01
