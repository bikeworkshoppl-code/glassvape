#pragma once

#include <Arduino.h>

#ifdef DEBUG_LOG
void initDebugSerial();
#ifndef VDBG_INIT
#define VDBG_INIT() initDebugSerial()
#endif
#ifndef VDBG
#define VDBG(...) do { Serial.printf(__VA_ARGS__); Serial.flush(); } while (0)
#endif
#else
#ifndef VDBG_INIT
#define VDBG_INIT()
#endif
#ifndef VDBG
#define VDBG(...)
#endif
#endif
