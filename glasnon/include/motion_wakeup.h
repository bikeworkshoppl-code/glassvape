#pragma once

#include <Arduino.h>

#ifdef ESP32
#include <esp_sleep.h>
#endif

// RTC-capable pin for QMI8658 motion interrupt.
// Dostosuj do swojego modułu; tutaj GPIO3 (RTC) jak na devkicie TS-ESP32-S3.
constexpr int PIN_MOTION_INT = 3;

// Public API
bool motionWakeInit();                                     // init I2C device + INT pin
bool motionWakeWasCauseOfBoot();                           // true jeśli wybudzenie przez ruch (EXT1)
bool motionWakeCalibrateAndArm(bool goToDeepSleepAfter = false);   // zwraca true jeśli WoM+EXT1 uzbrojone poprawnie
bool motionWakeDetect(float threshold_mg = 35.0f);         // szybkie sprawdzenie, czy wykryto ruch (polling, delta osi)
