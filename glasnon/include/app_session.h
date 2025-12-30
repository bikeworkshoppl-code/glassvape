#pragma once

#include <stdint.h>

#include "state_defs.h"
#include "SmartSessionController.h"

void beginSessionLearning();
void endSessionLearning();
void updateSessionsLeft();
float sessionTargetTempC();
SessionInputs buildSessionInputs();
State mapVapeStateToLegacy(VapeState vapeState);
void applySmartSessionOutputs(const SessionOutputs &out);
void runSmartSessionController();
void startFadeOut(uint32_t durationMs, State nextState, bool endSessionOnFinish);
void updateFadeOut();
// BikeWorkshop - VLAPS ver. b@ta 1.01
