#pragma once

#include <stdint.h>

enum class State : uint8_t {
  IDLE,
  PREHEAT,
  SESSION,
  LOW_BATT,
  COOLDOWN,
  CHARGE,
  FAULT
};
// BikeWorkshop - VLAPS ver. b@ta 1.01

enum class UsbSource : uint8_t {
  NONE,
  PC,
  CHARGER
};
