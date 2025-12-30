#pragma once

#include <stdint.h>
#include "state_defs.h"

const char* stateToString(State s);
const char* usbSourceToString(uint8_t sRaw);
float clampFloat(float x, float lo, float hi);
// BikeWorkshop - VLAPS ver. b@ta 1.01
