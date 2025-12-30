#pragma once

#include <Arduino.h>

#ifdef DEBUG_LOG
void initDebugSerial();
#ifndef VDBG_INIT
#define VDBG_INIT() initDebugSerial()
#endif
// BikeWorkshop - VLAPS ver. b@ta 1.01
#ifndef VDBG
#define VDBG(...) do { Serial.printf(__VA_ARGS__); } while (0)
#endif
#else
#ifndef VDBG_INIT
#define VDBG_INIT()
#endif
#ifndef VDBG
#define VDBG(...)
#endif
#endif
