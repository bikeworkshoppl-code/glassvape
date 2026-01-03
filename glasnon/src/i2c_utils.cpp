#include "i2c_utils.h"

#include <Arduino.h>
#include <Wire.h>
#include "error_log.h"
#include "hw_pins.h"

void i2cRecoverBus(ErrorCode code, uint8_t address) {
  Wire.end();
#ifdef ESP32
  pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
  pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_I2C_SCL, HIGH);
  digitalWrite(PIN_I2C_SDA, HIGH);
  delayMicroseconds(5);
  for (uint8_t i = 0; i < 9; ++i) {
    digitalWrite(PIN_I2C_SCL, LOW);
    delayMicroseconds(5);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(5);
  }
  // STOP condition
  digitalWrite(PIN_I2C_SDA, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(5);
  digitalWrite(PIN_I2C_SDA, HIGH);
  delayMicroseconds(5);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setTimeOut(1000);
#else
  Wire.begin();
#endif
  errorLogAdd(code, (float)address, 0.0f);
}
// BikeWorkshop - VLAPS ver. b@ta 1.01
