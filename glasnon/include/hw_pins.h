#pragma once

#include <Arduino.h>

// PWM for heater MOSFET
constexpr uint8_t PIN_HEATER_PWM = 5;
#ifdef ESP32
constexpr uint8_t  HEATER_PWM_CHANNEL  = 0;
constexpr uint32_t HEATER_PWM_FREQ_HZ  = 20000;
constexpr uint8_t  HEATER_PWM_RES_BITS = 8;
#endif

// Fan PWM (MOSFET) - D8
constexpr uint8_t PIN_FAN_PWM = 8;
#ifdef ESP32
constexpr uint8_t  FAN_PWM_CHANNEL  = 1;
constexpr uint32_t FAN_PWM_FREQ_HZ  = 20000;
constexpr uint8_t  FAN_PWM_RES_BITS = 8;
#endif

// MAX6675 (thermocouple)
constexpr uint8_t MAX6675_SCK = 36;
constexpr uint8_t MAX6675_CS  = 18;
constexpr uint8_t MAX6675_SO  = 37;

// Start/stop button (GPIO0 = BOOT on devkit, RTC for EXT0)
constexpr uint8_t PIN_BUTTON_START  = 0;

// I2C for sensors (ESP32-S3)
constexpr int PIN_I2C_SDA = 42;
constexpr int PIN_I2C_SCL = 41;

// Motion interrupt (QMI8658 INT1)
constexpr int PIN_MOTION_INT = 3;

// TFT pins for TS-ESP32-S3 (1.14" 240x135)
constexpr int TFT_SCLK = 36;
constexpr int TFT_MOSI = 35;
constexpr int TFT_CS   = 7;
constexpr int TFT_DC   = 39;
constexpr int TFT_RST  = 40;
constexpr int TFT_BL   = 45;
constexpr int TFT_PWR  = 21;

#ifdef ESP32
// Aliases used in power-down code
constexpr int TFT_I2C_POWER = TFT_PWR;
constexpr int TFT_CS_PIN    = TFT_CS;
constexpr int TFT_BACKLIGHT = TFT_BL;
constexpr int TFT_DC_PIN    = TFT_DC;
constexpr int TFT_RESET_PIN = TFT_RST;
constexpr int QMI_INT1_PIN  = PIN_MOTION_INT;

constexpr int GPIO_18 = 18;
constexpr int GPIO_17 = 17;
constexpr int GPIO_16 = 16;
constexpr int GPIO_15 = 15;
constexpr int GPIO_13 = 13;
constexpr int GPIO_12 = 12;
constexpr int GPIO_11 = 11;
constexpr int GPIO_10 = 10;
constexpr int GPIO_09 = 9;
constexpr int GPIO_06 = 6;
constexpr int GPIO_05 = 5;
constexpr int GPIO_08 = 8;
constexpr int GPIO_01 = 1;
#endif

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif
constexpr uint8_t PIN_LED_STATUS = LED_BUILTIN;
// BikeWorkshop - VLAPS ver. b@ta 1.01
