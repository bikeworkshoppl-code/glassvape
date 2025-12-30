#pragma once

bool readChamberPressurePa(float &outPa);
bool initPressureSensor();
bool initMotionSensor();
void updatePressureSensor();
void max6675Init();
float max6675ReadCelsius();
float readTemperatureC(bool force = false);
