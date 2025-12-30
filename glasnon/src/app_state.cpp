#include "app_state.h"

State state = State::IDLE;
SessionOutputs gLastSessionOutputs;
SessionController sessionCtrl;

bool gDeepSleepAfterSession = false;

bool gDoStep = false;
uint32_t gNow = 0;
uint32_t lastBatteryReadMs = 0;

bool heaterOn = false;
float heaterPWM = 0.0f;
bool lowVCutActive = false;

float C_avg = 5.0f;
// BikeWorkshop - VLAPS ver. b@ta 1.01
