#pragma once

#include <stdint.h>

void handleSerialCommands();
bool fireButtonEdge();
bool fireButtonIsHeld();
void updatePullDebounce(bool pullNow);
bool detectPull();
void updateActivityFromSensors(bool puffActive, bool motionActive);
void autoStartOnLongPull();
void resetPressureBaseline();
void updateMotionActivity();
void checkUpsideOrientation();
void readInputs();
// BikeWorkshop - VLAPS ver. b@ta 1.01
