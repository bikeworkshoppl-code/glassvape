#pragma once

bool sensorFaultFlag();
void updateUsbPowerDetection();
bool isChargerPresent();
bool isUsbPlugged();
bool isInCoolPhase();
bool isStateAllowedToHeat();
void maybeRestSampleWindow();
void sagAndVoltageProtection();
void updateSocRestRecalc();
void sanityCheckBattery();
void safetyCheck();
void enforceChargePriority();
// BikeWorkshop - VLAPS ver. b@ta 1.01
