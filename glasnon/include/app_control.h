#pragma once

#include <stdint.h>
#include "state_defs.h"

void applyHeaterPWM(float pwm);
void safeStateTransition(State newState);
void blockingWaitMs(uint32_t ms);
// BikeWorkshop - VLAPS ver. b@ta 1.01
