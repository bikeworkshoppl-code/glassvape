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

enum class UsbSource : uint8_t {
  NONE,
  PC,
  CHARGER
};
