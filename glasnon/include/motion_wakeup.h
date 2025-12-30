#pragma once

#include <Arduino.h>
#include "hw_pins.h"

#ifdef ESP32
#include <esp_sleep.h>
#endif

// RTC-capable pin for QMI8658 motion interrupt.
// See hw_pins.h (PIN_MOTION_INT).

// Public API
bool motionWakeInit();                                     // init I2C device + INT pin
bool motionWakeWasCauseOfBoot();                           // true jeśli wybudzenie przez ruch (EXT1)
bool motionWakeCalibrateAndArm(bool goToDeepSleepAfter = false);   // zwraca true jeśli WoM+EXT1 uzbrojone poprawnie
bool motionWakeDetect(float threshold_mg = 35.0f);         // szybkie sprawdzenie, czy wykryto ruch (polling, delta osi)
// BikeWorkshop - VLAPS ver. b@ta 1.01
