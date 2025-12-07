#include <Arduino.h>
#include <Arduino_GFX_Library.h>

#define PIN_BL   21   // podświetlenie
#define PIN_CS   27   // CS ILI9488
#define PIN_DC   22   // DC/RS ILI9488
#define PIN_RST   4   // RST ILI9488

// Sprzętowe SPI VSPI: SCK=18, MOSI=23, MISO nieużywany (-1)
Arduino_DataBus *bus = new Arduino_ESP32SPI(PIN_DC, PIN_CS, 18, 23, -1 /*MISO=brak*/, VSPI);
Arduino_GFX *gfx = new Arduino_ILI9488(bus, PIN_RST, 1 /*rotacja*/, false /*IPS*/);

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BL, OUTPUT);
  digitalWrite(PIN_BL, HIGH);       // pełna jasność

  // start z bezpieczną prędkością 16 MHz
  if (!gfx->begin(16000000)) {
    Serial.println("gfx->begin() FAIL");
    while (1) delay(1000);
  }

  // szybki test pełnoekranowy
  gfx->fillScreen(RED);   delay(300);
  gfx->fillScreen(GREEN); delay(300);
  gfx->fillScreen(BLUE);  delay(300);
  gfx->fillScreen(BLACK);

  // pionowy gradient (wykryje „pionowe kreski”)
  for (int x = 0; x < gfx->width(); x++) {
    uint8_t r = (x * 255) / gfx->width();
    uint8_t b = 255 - r;
    gfx->drawFastVLine(x, 0, gfx->height(), gfx->color565(r, 0, b));
  }
  gfx->setCursor(10, 10);
  gfx->setTextSize(2);
  gfx->setTextColor(WHITE);
  gfx->print("Arduino_GFX ILI9488 @16MHz");
}

void loop() {}
