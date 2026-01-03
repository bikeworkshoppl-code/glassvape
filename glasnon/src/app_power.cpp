#include "app_power.h"

#include <Arduino.h>
#include <Wire.h>

#include "app_constants.h"
#include "app_globals.h"
#include "app_persistence.h"
#include "app_state.h"
#include "app_utils.h"
#include "batterylog.h"
#include "hw_pins.h"
#include "neopixel_hud.h"

#ifdef ESP32
#include <SensorQMI8658.hpp>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>
#endif

// ====================================================================
//  POWER / SLEEP
// ====================================================================

#ifdef ESP32
// Piny do wyłączenia (RTC) w deep sleep - tylko 0..21
static const gpio_num_t kPinsToShutdownRtc[] = {
  (gpio_num_t)TFT_I2C_POWER,
  (gpio_num_t)TFT_CS_PIN,
  (gpio_num_t)GPIO_18, (gpio_num_t)GPIO_17, (gpio_num_t)GPIO_16, (gpio_num_t)GPIO_15,
  (gpio_num_t)GPIO_13, (gpio_num_t)GPIO_12, (gpio_num_t)GPIO_11,
  (gpio_num_t)GPIO_10, (gpio_num_t)GPIO_09, (gpio_num_t)GPIO_06,
  (gpio_num_t)GPIO_05, (gpio_num_t)GPIO_08, (gpio_num_t)GPIO_01,
};
static const int kNumPinsToShutdownRtc =
  sizeof(kPinsToShutdownRtc) / sizeof(kPinsToShutdownRtc[0]);

// Piny CPU (>21) do zgaszenia przed snem (LOW + INPUT_PULLDOWN)
static const gpio_num_t kPinsToShutdownCpu[] = {
  (gpio_num_t)TFT_BACKLIGHT,  // 45
  (gpio_num_t)PIN_I2C_SDA,    // 42
  (gpio_num_t)PIN_I2C_SCL,    // 41
  (gpio_num_t)TFT_DC_PIN,     // 39
  (gpio_num_t)TFT_RESET_PIN,  // 40
};
static const int kNumPinsToShutdownCpu =
  sizeof(kPinsToShutdownCpu) / sizeof(kPinsToShutdownCpu[0]);
#endif

void requestDeepSleep() {
  gPendingDeepSleep = true;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

bool canSafelySleep() {
  if (state == State::PREHEAT || state == State::SESSION || state == State::CHARGE) {
    return false;
  }
  return !heaterOn && (heaterPWM <= 0.0f);
}

void wakeUpFromDeepSleep() {
  Serial.println("\n[DEBUG] Przywracanie pinów po deep sleep");
  // Odblokuj i zresetuj BACKLIGHT po sleep (był zatrzaśnięty w LOW)
  gpio_hold_dis((gpio_num_t)TFT_BACKLIGHT);
  gpio_reset_pin((gpio_num_t)TFT_BACKLIGHT);
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, LOW); // start od zgaszonego

  for (int i = 0; i < kNumPinsToShutdownRtc; i++) {
    rtc_gpio_deinit(kPinsToShutdownRtc[i]);
  }
  // Zasilanie LCD (RTC piny)
  pinMode(TFT_I2C_POWER, OUTPUT);
  digitalWrite(TFT_I2C_POWER, HIGH);
  pinMode(TFT_CS_PIN, OUTPUT);
  digitalWrite(TFT_CS_PIN, HIGH);
  // Piny LCD (CPU)
  pinMode(TFT_DC_PIN, OUTPUT);
  digitalWrite(TFT_DC_PIN, HIGH);
  pinMode(TFT_RESET_PIN, OUTPUT);
  digitalWrite(TFT_RESET_PIN, HIGH);
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, LOW); // zostaw podświetlenie wygaszone do czasu pełnego rysowania
  Serial.println("[DEBUG] LCD power/DC/RST przywrócone (BL wciąż LOW)");
  neoPixelFlashWarm(); // krótki ciepły błysk po wybudzeniu
  neoPixelUpdate(millis(), 0.0f, 0); // pokaż błysk od razu
  delay(10);
}

void goToDeepSleep() {
  gPendingDeepSleep = false; // resetuj żądanie po obsłużeniu
  if (gLastFinishCode != 0) {
    if (gFinishSleepCount < 255) {
      gFinishSleepCount++;
    }
    if (gFinishSleepCount >= 2) {
      gLastFinishCode = 0;
      gFinishSleepCount = 0;
    }
  } else {
    gFinishSleepCount = 0;
  }
  // Logujemy bieżący stan i powód
  Serial.printf("\n[INFO] Brak ruchu. Deep Sleep... state=%s flow=%.2f pull=%d motionIdleMs=%lu\n",
                stateToString(state),
                gFlowNorm,
                gPullDetected ? 1 : 0,
                (unsigned long)(gNow - lastMotionMs));
  Serial.println("\n[INFO] Brak ruchu. Deep Sleep...");
  Serial.flush();
  delay(100);

#ifdef ESP32
  neoPixelSetMode(NeoPixelMode::Off);
  neoPixelPowerOffImmediate();
  Serial.println("[DEBUG] NeoPixel off before deep sleep");
#endif

  if (!qmi.begin(Wire, QMI8658_L_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL)) {
    qmi.begin(Wire, QMI8658_H_SLAVE_ADDRESS, PIN_I2C_SDA, PIN_I2C_SCL);
  }

  qmi.configWakeOnMotion(
    WOM_THRESHOLD_MG,
    SensorQMI8658::ACC_ODR_LOWPOWER_11Hz,
    SensorQMI8658::INTERRUPT_PIN_1,
    0
  );

  // Uśpij MAX17043, aby ograniczyć pobór ~50uA -> ~0.5uA podczas deep sleep
  max17043SetSleep(true);

  Wire.end();

  // CPU piny >21: LOW -> INPUT_PULLDOWN
  Serial.println("[DEBUG] Przełączanie pinów CPU (>21) na LOW/PULLDOWN.");
  // Totalne wygaszenie podświetlenia (TFT_BACKLIGHT): odpinamy PWM, wymuszamy LOW i zatrzaskujemy
  gpio_hold_dis((gpio_num_t)TFT_BACKLIGHT);            // pozwól na zmianę
  gpio_reset_pin((gpio_num_t)TFT_BACKLIGHT);           // odłącz LEDC/PWM
  gpio_set_direction((gpio_num_t)TFT_BACKLIGHT, GPIO_MODE_OUTPUT);
  gpio_set_pull_mode((gpio_num_t)TFT_BACKLIGHT, GPIO_PULLDOWN_ONLY);
  gpio_set_level((gpio_num_t)TFT_BACKLIGHT, 0);
  gpio_hold_en((gpio_num_t)TFT_BACKLIGHT);
  gpio_deep_sleep_hold_en(); // aktywuj trzymanie w deep sleep

  for (int i = 0; i < kNumPinsToShutdownCpu; i++) {
    gpio_num_t pin = kPinsToShutdownCpu[i];
    if (pin == (gpio_num_t)TFT_BACKLIGHT) continue; // BL już zrobiony
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    pinMode(pin, INPUT_PULLDOWN);
  }

  // RTC piny 0..21: RTC_OUTPUT LOW
  Serial.println("[DEBUG] Konfiguracja pinów RTC (0-21) na RTC_OUTPUT LOW.");
  for (int i = 0; i < kNumPinsToShutdownRtc; i++) {
    gpio_num_t pin = kPinsToShutdownRtc[i];
    rtc_gpio_init(pin);
    rtc_gpio_set_direction(pin, RTC_GPIO_MODE_OUTPUT_ONLY);
    rtc_gpio_set_level(pin, 0);
  }
  Serial.print("[DEBUG] ");
  Serial.print(kNumPinsToShutdownRtc);
  Serial.println(" pinów przełączonych na RTC LOW.");

  esp_sleep_enable_ext0_wakeup((gpio_num_t)QMI_INT1_PIN, 1);
  // Zapisz stan baterii/sesji przed uśpieniem
  if (gPendingSessionPersistence) {
    saveBatteryPersistence();
    saveCavgToEEPROM();
    gPendingSessionPersistence = false;
  } else {
    saveBatteryPersistence();
  }
  esp_deep_sleep_start();
}
