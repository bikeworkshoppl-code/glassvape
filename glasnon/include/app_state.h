#pragma once

#include <stdint.h>
#include "state_defs.h"
#include "SmartSessionController.h"

extern State state;
extern SessionOutputs gLastSessionOutputs;
extern SessionController sessionCtrl;

extern bool gDeepSleepAfterSession;

extern bool gDoStep;
extern uint32_t gNow;
extern uint32_t lastBatteryReadMs;

extern bool heaterOn;
extern float heaterPWM;
extern bool lowVCutActive;

extern float C_avg;
// BikeWorkshop - VLAPS ver. b@ta 1.01
