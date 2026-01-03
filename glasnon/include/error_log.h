#pragma once

#include <stdint.h>

enum class ErrorCode : uint8_t {
  GaugeFault = 1,
  PressureFault = 2,
  TempFault = 3,
  TempStale = 4,
  PressureStale = 5,
  TempHardCut = 6,
  InaOvercurrent = 7,
  LowVCut = 8,
  BatterySanity = 9,
  GaugeMissing = 10,
  PressureSensorMissing = 11,
  MotionSensorMissing = 12,
  HeaterInvalidState = 13,
  HeaterDisableFail = 14,
  LoopOverrun = 15,
  Ina260Missing = 16,
  I2cRecover_MAX17043 = 17,
  I2cRecover_BMP280 = 18,
  I2cRecover_INA260 = 19,
  I2cRecover_QMI8658 = 20
};

void errorLogInit();
void errorLogAdd(ErrorCode code, float v1, float v2);
void errorLogDump();
void errorLogClear();
bool errorLogGetLastCode(uint8_t &code);
const char* errorCodeToString(ErrorCode code);
// BikeWorkshop - VLAPS ver. b@ta 1.01
