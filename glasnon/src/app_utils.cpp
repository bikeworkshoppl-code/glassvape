#include "app_utils.h"

float clampFloat(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

const char* stateToString(State s) {
  switch (s) {
    case State::IDLE:     return "IDLE";
    case State::PREHEAT:  return "PREHEAT";
    case State::SESSION:  return "SESSION";
    case State::LOW_BATT: return "LOW_BATT";
    case State::COOLDOWN: return "COOLDOWN";
    case State::CHARGE:   return "CHARGE";
    case State::FAULT:    return "FAULT";
    default:              return "UNKNOWN";
  }
}

const char* usbSourceToString(uint8_t sRaw) {
  UsbSource s = static_cast<UsbSource>(sRaw);
  switch (s) {
    case UsbSource::NONE:    return "NONE";
    case UsbSource::PC:      return "PC";
    case UsbSource::CHARGER: return "CHARGER";
    default:                 return "UNKNOWN";
  }
}
