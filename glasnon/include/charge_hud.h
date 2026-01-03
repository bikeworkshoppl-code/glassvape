#pragma once

#include <Arduino.h>

#include "neopixel_hud.h"

namespace ChargeHud {

enum class UsbIndicator : uint8_t {
  None,
  Pc,
  Charger
};

struct HudContext {
  float socPct                 = NAN;
  float voltage                = NAN;
  bool  charging               = false;
  bool  full                   = false;
  float currentA               = NAN;
  float powerW                 = NAN;
  float ttfSec                 = NAN;
  bool  pull                   = false;
  bool  isAnalyzing            = false;
  float readyTargetPct         = NAN;
  UsbIndicator usb             = UsbIndicator::None;
  int   sessionsLeft           = -1;
  float avgSessionDuration_s   = NAN;
  int   sessionsDone           = -1;
  int   pullElapsedSec         = -1;
  int   idleErrorCode          = -1;
  char  idleFinishCode         = 0;
  float batteryCycles          = NAN;
  float tempC                  = NAN;
  float ttnsiSec               = NAN;
  bool  inSession              = false;
  bool  inPreheat              = false;
  bool  inIdle                 = false;
  float flowNorm               = NAN;
  uint32_t pulldogRemainingMs  = 0;
  float preheatProgress        = NAN; // 0..1 (PREHEAT+SOAK)
  float sessionTargetTempC     = NAN; // lokalny cel temp w sesji
  NeoPixelMode neoMode         = NeoPixelMode::Off;
  float lastSessionDuration_s  = NAN;
  float lastSessionEnergy_J    = NAN;
  float accX                   = NAN;
  float accY                   = NAN;
  float accZ                   = NAN;
  float gyroX                  = NAN;
  float gyroY                  = NAN;
  float gyroZ                  = NAN;
};

// Inicjuje TFT (ST7789 240x135) + opcjonalnie INA260; zwraca true gdy TFT gotowe.
bool init(bool initialFlip = false);

// Główne wywołanie odświeżające HUD ładowania.
// - socPct: 0..100 (% z MAX17043 / Twojej logiki)
// - voltage: napięcie ogniwa (V)
// - charging: czy ładowarka podłączona
// - full: czy bateria ~pełna
// - currentA / powerW: opcjonalne; jeśli NaN, a INA260 jest dostępny, moduł sam odczyta prąd/moc
void update(const HudContext &ctx);

// Ustawia orientację ekranu (flipped = 180° względem domyślnej)
void setFlipped(bool flipped);
bool isFlipped();

// Czy INA260 została wykryta (tylko informacyjnie)
bool inaPresent();

// Ostatnie odczyty INA260 (jeśli dostępne); zwraca false gdy brak danych
bool latestIna(float &currentA, float &powerW);

// Gasi LCD/backlight i odcina zasilanie panelu (przy wejściu w deep sleep)
void powerOff();

} // namespace ChargeHud
// BikeWorkshop - VLAPS ver. b@ta 1.01
