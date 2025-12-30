#pragma once

#include <stdint.h>

enum class ErrorCode : uint8_t {
  GaugeFault = 1,
  PressureFault,
  TempFault,
  TempStale,
  PressureStale,
  TempHardCut,
  InaOvercurrent,
  LowVCut,
  BatterySanity,
};

void errorLogInit();
void errorLogAdd(ErrorCode code, float v1, float v2);
void errorLogDump();
void errorLogClear();
const char* errorCodeToString(ErrorCode code);
// BikeWorkshop - VLAPS ver. b@ta 1.01
