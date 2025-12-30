#pragma once

#include <stdint.h>
#include <Preferences.h>

// Globalne zmienne baterii
extern float V_cell;
extern float V_rest;
extern float V_load;
extern float sag;
extern float gBatteryVoltage;
extern float gVirtualVoltage;
extern float gBattInternalRes;
extern float gGaugeSocRaw;
extern uint8_t max17043ErrorCount;
extern bool gaugeFaultActive;
extern bool batteryDataReady;
extern float C_avg; // średni koszt sesji w % (z vapglass.ino)

extern float SOC_MAX;
extern float SOC_slow;
extern float SOC_fast;
extern float gSocSlow;

extern const uint8_t MAX17043_I2C_ADDR;
extern const uint8_t MAX17043_ERROR_MAX;
extern const uint8_t MAX17043_RCOMP_TARGET;

// Progi wykorzystywane między modułami
extern const float V_FULL;
extern const float V_EMPTY_REST;
extern const float V_EMPTY_LOAD;
extern const float V_REST_LOW_ENTER;
extern const float SOC_LOW;
extern const float SOC_CRITICAL;
extern const float SOC_CRIT_ENTER;
extern const float R_COIL;

extern float gSessionsLeft;
extern bool  gIsAnalyzing;

// API baterii
float calculateSocFromVoltage(float v);
float voltageToSocP50B(float v);
bool isMAX17043Connected();
bool max17043ReadVoltage(float &outVoltage);
bool max17043ReadSOC(float &outSoc);
bool max17043PowerOnReset();
bool max17043SetRcomp(uint8_t rcomp);
bool max17043SetSleep(bool enable);
void max17043QuickStart();
void recordGaugeReadResult(bool success);
bool lowBattWarnFlag();
bool lowBattCutFlag();
float estimateBatteryCurrent();
float estimateBatteryPower();
void updateSmartBatteryManager();
void initBatteryPersistence();
void saveBatteryPersistence();
void resetBatteryEnergyState(bool useSoc);
// BikeWorkshop - VLAPS ver. b@ta 1.01
