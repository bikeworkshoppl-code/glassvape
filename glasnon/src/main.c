#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_INA260.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <SPI.h>

#ifdef ESP32
#include <driver/rtc_io.h>
#include <esp_sleep.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#endif

#ifndef DEBUG_LOG
#define DEBUG_LOG
#endif

#ifdef DEBUG_LOG
void initDebugSerial();
#define DBG_INIT() initDebugSerial()
#define DBG(...) do { Serial.printf(__VA_ARGS__); Serial.flush(); } while (0)
#else
#define DBG_INIT()
#define DBG(...)
#endif

enum class State : uint8_t {
  IDLE,
  PREHEAT,
  SESSION,
  LOW_BATT,
  COOLDOWN,
  CHARGE,
  FAULT
};

const char* stateToString(State s);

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
  float batteryCycles          = NAN;
  float tempC                  = NAN;
  float ttnsiSec               = NAN;
};

bool init();
void update(const HudContext &ctx);
void setFlipped(bool flipped);
bool inaPresent();
bool latestIna(float &currentA, float &powerW);
void powerOff();

} // namespace ChargeHud

constexpr int BIKE_LOGO_W = 114;
constexpr int BIKE_LOGO_H = 114;
extern const uint16_t BIKE_LOGO[BIKE_LOGO_W * BIKE_LOGO_H] PROGMEM;

// Hardware config
constexpr uint8_t PIN_HEATER_PWM    = 5;
#ifdef ESP32
constexpr uint8_t  HEATER_PWM_CHANNEL  = 0;
constexpr uint32_t HEATER_PWM_FREQ_HZ  = 20000;
constexpr uint8_t  HEATER_PWM_RES_BITS = 8;
#endif

constexpr uint8_t PIN_FAN_PWM       = 8;
#ifdef ESP32
constexpr uint8_t  FAN_PWM_CHANNEL  = 1;
constexpr uint32_t FAN_PWM_FREQ_HZ  = 20000;
constexpr uint8_t  FAN_PWM_RES_BITS = 8;
#endif

constexpr uint8_t MAX6675_SCK = 36;
constexpr uint8_t MAX6675_CS  = 18;
constexpr uint8_t MAX6675_SO  = 37;

constexpr uint8_t PIN_BUTTON_START  = 0;
constexpr uint8_t PIN_CHARGER_SENSE = 15;

constexpr int PIN_I2C_SDA = 42;
constexpr int PIN_I2C_SCL = 41;

#ifdef ESP32
constexpr int PIN_MOTION_INT = 3;
constexpr int TFT_I2C_POWER   = 21;
constexpr int TFT_CS_PIN      = 7;
constexpr int TFT_BACKLIGHT   = 45;
constexpr int TFT_DC_PIN      = 39;
constexpr int TFT_RESET_PIN   = 40;
constexpr int GPIO_18         = 18;
constexpr int GPIO_17         = 17;
constexpr int GPIO_16         = 16;
constexpr int GPIO_15         = 15;
constexpr int GPIO_13         = 13;
constexpr int GPIO_12         = 12;
constexpr int GPIO_11         = 11;
constexpr int GPIO_10         = 10;
constexpr int GPIO_09         = 9;
constexpr int GPIO_06         = 6;
constexpr int GPIO_05         = 5;
constexpr int GPIO_08         = 8;
constexpr int GPIO_01         = 1;
#endif

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif
constexpr uint8_t PIN_LED_STATUS = LED_BUILTIN;

constexpr uint32_t SLEEP_TIMEOUT_MS = 10000;

State state = State::IDLE;

uint32_t gNow = 0;
bool gDoStep = false;
bool gPendingDeepSleep = false;

Adafruit_BMP280 bmp280Sensor;
static bool bmp280Ready = false;

#ifdef ESP32
const gpio_num_t PINS_TO_SHUTDOWN_RTC[] = {
  (gpio_num_t)TFT_I2C_POWER,
  (gpio_num_t)TFT_CS_PIN,
  (gpio_num_t)GPIO_18, (gpio_num_t)GPIO_17, (gpio_num_t)GPIO_16, (gpio_num_t)GPIO_15,
  (gpio_num_t)GPIO_13, (gpio_num_t)GPIO_12, (gpio_num_t)GPIO_11,
  (gpio_num_t)GPIO_10, (gpio_num_t)GPIO_09, (gpio_num_t)GPIO_06,
  (gpio_num_t)GPIO_05, (gpio_num_t)GPIO_08, (gpio_num_t)GPIO_01,
};
const int NUM_PINS_TO_SHUTDOWN_RTC = sizeof(PINS_TO_SHUTDOWN_RTC) / sizeof(PINS_TO_SHUTDOWN_RTC[0]);

const gpio_num_t PINS_TO_SHUTDOWN_CPU[] = {
  (gpio_num_t)TFT_BACKLIGHT,
  (gpio_num_t)PIN_I2C_SDA,
  (gpio_num_t)PIN_I2C_SCL,
  (gpio_num_t)TFT_DC_PIN,
  (gpio_num_t)TFT_RESET_PIN,
};
const int NUM_PINS_TO_SHUTDOWN_CPU = sizeof(PINS_TO_SHUTDOWN_CPU) / sizeof(PINS_TO_SHUTDOWN_CPU[0]);
#endif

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

#ifdef DEBUG_LOG
void initDebugSerial() {
  static bool dbgStarted = false;
  if (dbgStarted) return;
  Serial.begin(115200);
  delay(200);
  Serial.printf("DEBUG START @%lu ms\n", (unsigned long)millis());
  dbgStarted = true;
}
#endif

static constexpr uint32_t LOOP_INTERVAL_MS = 50;

void updateTimebase() {
  uint32_t now = millis();
  gNow = now;
  static uint32_t lastLoopMs = 0;
  if (now - lastLoopMs >= LOOP_INTERVAL_MS) {
    lastLoopMs = now;
    gDoStep = true;
  } else {
    gDoStep = false;
  }
}

void blockingWaitMs(uint32_t ms) {
  if (gDoStep) return;
  uint32_t start = millis();
  while (millis() - start < ms) {
#ifdef ESP32
    esp_task_wdt_reset();
#endif
    yield();
  }
}

void requestDeepSleep() {
  gPendingDeepSleep = true;
}

bool canSafelySleep() {
  return true;
}

// MAX17043 raw access
constexpr uint8_t MAX17043_I2C_ADDR = 0x36;

bool isMAX17043Connected() {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  return (Wire.endTransmission() == 0);
}

bool max17043ReadVoltage(float &outVoltage) {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x02); // VCELL
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t bytesReceived = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytesReceived < 2) {
    return false;
  }

  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  uint16_t raw = (uint16_t(msb) << 8) | lsb;
  uint16_t v12 = raw >> 4;
  float mv = v12 * 1.25f;
  outVoltage = mv / 1000.0f;
  return true;
}

bool max17043ReadSOC(float &outSoc) {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x04); // SOC
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t bytesReceived = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytesReceived < 2) {
    return false;
  }

  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  uint16_t raw = (uint16_t(msb) << 8) | lsb;
  outSoc = raw / 256.0f;
  return true;
}

bool max17043PowerOnReset() {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0xFE); // COMMAND
  Wire.write(0x54);
  Wire.write(0x00);
  return (Wire.endTransmission() == 0);
}

bool max17043SetRcomp(uint8_t rcomp) {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x0C); // CONFIG
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  uint8_t bytes = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytes < 2) {
    return false;
  }
  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  (void)msb;

  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x0C);
  Wire.write(rcomp);
  Wire.write(lsb);
  return (Wire.endTransmission() == 0);
}

bool max17043SetSleep(bool enable) {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x0C); // CONFIG
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  uint8_t bytes = Wire.requestFrom((int)MAX17043_I2C_ADDR, 2);
  if (bytes < 2) {
    return false;
  }
  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  if (enable) {
    msb |= 0x80;
  } else {
    msb &= ~0x80;
  }
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x0C);
  Wire.write(msb);
  Wire.write(lsb);
  return (Wire.endTransmission() == 0);
}

void max17043QuickStart() {
  Wire.beginTransmission(MAX17043_I2C_ADDR);
  Wire.write(0x06);
  Wire.write(0x40);
  Wire.write(0x00);
  Wire.endTransmission();
}

namespace ChargeHud {

// ====== Piny TFT dla TS-ESP32-S3 (1.14" 240x135) ===========
constexpr int TFT_SCLK = 36;
constexpr int TFT_MOSI = 35;
constexpr int TFT_CS   = 7;
constexpr int TFT_DC   = 39;
constexpr int TFT_RST  = 40;
constexpr int TFT_BL   = 45;
constexpr int TFT_PWR  = 21;

// UWAGA: I2C używa globalnych PIN_I2C_SDA/PIN_I2C_SCL

// Rotacja TFT (0..3) – dopasuj do orientacji obudowy
constexpr uint8_t TFT_ROTATION = 3; // 180° obrót (1->3)

// ====== Parametry baterii / ładowania ======================
constexpr float BAT_CAPACITY_mAh              = 5000.0f;  // zmień pod realną celę
constexpr float MIN_EFFECTIVE_CHARGE_POWER_W  = 0.5f;     // poniżej = N/A

// ====== Kolory / styl ======================================
constexpr uint16_t C_BG        = ST77XX_BLACK;
constexpr uint16_t C_FRM       = 0x2945;
constexpr uint16_t C_TXT       = 0xFFFF;
constexpr uint16_t C_PULL_OFF  = 0x07E0; // zielony
constexpr uint16_t C_PULL_ON   = 0xF800; // czerwony
// Barwy zbliżone do logo Arduino (turkus)
constexpr uint16_t C_USB_PC       = 0x063A; // jaśniejszy turkus (#00C8D7)
constexpr uint16_t C_USB_PC_DARK  = 0x036D; // ciemniejszy odcień (#006D71)
constexpr uint16_t C_USB_CHG      = 0xFFE0; // żółty
constexpr uint16_t C_USB_CHG_GLOW = 0xFD20; // ciemniejszy złoty

struct ColorStop {
  float pct;
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

constexpr ColorStop COLOR_STOPS[] = {
  {  0.0f, 168,   0,   0},
  { 10.0f, 255,   0,   0},
  { 30.0f, 255, 120,   0},
  { 50.0f, 255, 220,   0},
  { 70.0f, 120, 255,   0},
  { 85.0f,   0, 210,   0},
  {100.0f,   0, 160, 100}
};

static uint16_t rgbTo565(uint8_t r, uint8_t g, uint8_t b){
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

static uint16_t batteryColor(float pct){
  float c = constrain(pct, 0.0f, 100.0f);
  if (c <= COLOR_STOPS[0].pct){
    const auto &s = COLOR_STOPS[0];
    return rgbTo565(s.r, s.g, s.b);
  }
  constexpr size_t COUNT = sizeof(COLOR_STOPS)/sizeof(COLOR_STOPS[0]);
  for (size_t i = 0; i + 1 < COUNT; ++i){
    const auto &a = COLOR_STOPS[i];
    const auto &b = COLOR_STOPS[i+1];
    if (c <= b.pct){
      float span = b.pct - a.pct;
      float t = (span > 0.0001f) ? ((c - a.pct) / span) : 0.0f;
      uint8_t r  = (uint8_t)roundf(a.r + t * (b.r - a.r));
      uint8_t g  = (uint8_t)roundf(a.g + t * (b.g - a.g));
      uint8_t bl = (uint8_t)roundf(a.b + t * (b.b - a.b));
      return rgbTo565(r, g, bl);
    }
  }
  const auto &last = COLOR_STOPS[COUNT-1];
  return rgbTo565(last.r, last.g, last.b);
}

// ====== TFT i INA260 =======================================
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST);
Adafruit_INA260  ina260;
bool inaPresentFlag = false;
bool hudReady = false;
static bool hudFlipped = false;
static float lastInaCurrentA = NAN;
static float lastInaPowerW   = NAN;
static bool  lastInaValid    = false;
static float hudBatteryCycles = 0.0f;
static uint32_t lastInaRetryMs = 0;

static GFXcanvas16 hudCanvas(240, 135); // pełny bufor ekranu (240x135)
static bool hudNeedsRedraw = false;

// ====== Layout bands (inside frame) ========================
constexpr int CONTENT_PAD      = 4;   // zostaw ramkę w spokoju
constexpr int TOP_TEXT_CLEAR_W = 112; // obszar na duży %
constexpr int TOP_TEXT_CLEAR_H = 24;
constexpr int MID_BAND_Y       = 38;
constexpr int MID_BAND_H       = 40;
constexpr int BOTTOM_BAND_Y    = 86;  // tuż pod linią podziału (85)

// ====== Layout helpers =====================================
static void drawFrame();
static void drawTop(GFXcanvas16 &gfx, float pct, bool pull, float voltage);
static void drawVoltage(GFXcanvas16 &gfx, float v, float tempOrTtf, bool pull, float pct, bool charging);
static void drawBottom(GFXcanvas16 &gfx, float current_A, float power_W, int32_t t1_sec,
                       bool charging, bool full, float readyTargetPct, float socPct,
                       int sessionsLeft, float avgSessionDuration_s, int pullElapsedSec, float ttnsiSec);
static void drawBatteryIcon(int x, int y, int w, int h, float pct);
static void drawBatteryIconCanvas(GFXcanvas16 &gfx, int x, int y, int w, int h, float pct);
static void drawUsbIndicator(GFXcanvas16 &gfx, UsbIndicator usb);
static void drawSessionsInfo(GFXcanvas16 &gfx, int sessionsDone);
static int32_t estimateSecondsToFirstSession(float socPct, float power_W, float targetSocPct);
static void renderChargeHud(float socPct, float voltage, bool charging,
                            bool full, float current_A, float power_W,
                            int32_t t1_sec, float ttfSec, bool pull,
                            float readyTargetPct, UsbIndicator usb,
                            int sessionsLeft, float avgSessionDuration_s,
                            int sessionsDone, int pullElapsedSec, float tempC, float ttnsiSec);
static void applyRotation();
static void drawBootSplash();
static void drawLogo(GFXcanvas16 &gfx, bool rotate90 = true);
static bool initIna260();

// ===========================================================
static bool initIna260() {
  if (!ina260.begin(INA260_I2CADDR_DEFAULT, &Wire)) {
    lastInaValid = false;
    return false;
  }
  // Delikatne uśrednianie po stronie układu, żeby wyświetlane A/W były stabilniejsze
  ina260.setAveragingCount(INA260_COUNT_16);
  ina260.setCurrentConversionTime(INA260_TIME_1_1_ms);
  ina260.setVoltageConversionTime(INA260_TIME_1_1_ms);
  lastInaValid = false;
  return true;
}

// ===========================================================
bool init() {
  // Zasilanie TFT + podświetlenie
  pinMode(TFT_PWR, OUTPUT);
  digitalWrite(TFT_PWR, HIGH);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW); // start z wygaszonym BL, włączymy po narysowaniu pierwszej klatki

  // I2C (korzystamy z globalnego Wire skonfigurowanego w .ino)
  // INA260 (opcjonalnie)
  inaPresentFlag = initIna260();

  // SPI + TFT
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(135, 240);          // 1.14" 240x135
  tft.setRotation(TFT_ROTATION);
  tft.setTextWrap(false);
  tft.fillScreen(C_BG);
  drawBootSplash();            // rysuj splash do bufora + wyślij, ale bez BL
  digitalWrite(TFT_BL, HIGH);  // dopiero teraz podświetlenie – ekran już gotowy

  hudReady = true;
  hudNeedsRedraw = true;
  return true;
}

bool inaPresent() {
  return inaPresentFlag;
}

bool latestIna(float &currentA, float &powerW) {
  if (!inaPresentFlag || !lastInaValid) return false;
  currentA = lastInaCurrentA;
  powerW   = lastInaPowerW;
  return true;
}

void powerOff() {
  // Wyłącz podświetlenie w pierwszej kolejności
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW);

  // Jeśli HUD był zainicjalizowany – prześlij komendy SLEEP/DISPOFF
  if (hudReady) {
    tft.enableDisplay(false); // komenda DISPOFF
    // Brak setSleep w tej wersji biblioteki – samo DISPOFF + odcięcie PWR wystarczy
  }

  // Odłącz zasilanie panelu (jeśli sterowane osobnym pinem)
  pinMode(TFT_PWR, OUTPUT);
  digitalWrite(TFT_PWR, LOW);
}

static void applyRotation() {
  uint8_t rot = hudFlipped ? ((TFT_ROTATION + 2) % 4) : TFT_ROTATION;
  tft.setRotation(rot);
}

void setFlipped(bool flipped) {
  if (!hudReady) return;
  if (hudFlipped == flipped) return;
  hudFlipped = flipped;
  applyRotation();
  // Szybki flip bez ponownej kompozycji: wyślij bieżący bufor w nowej rotacji
  tft.drawRGBBitmap(0, 0, hudCanvas.getBuffer(), hudCanvas.width(), hudCanvas.height());
  hudNeedsRedraw = true;
}

void update(const HudContext &ctx) {
  if (!hudReady) return;

  hudBatteryCycles = ctx.batteryCycles;

  static uint32_t lastUpdateMs = 0;
  static float ttfDisplaySec   = NAN; // wygładzony TTF do wyświetlania
  static float ttnsiDisplaySec = NAN; // wygładzony TTNSI (+1 session) do wyświetlania
  uint32_t now = millis();
  if (hudNeedsRedraw) {
    lastUpdateMs = 0;      // wymuś natychmiastowe odświeżenie po flipie
    hudNeedsRedraw = false;
  } else if (now - lastUpdateMs < 200) {
    return; // odświeżanie ~5 Hz
  }
  lastUpdateMs = now;

  // Retry INA260 init cyklicznie jeśli nie złapało przy starcie (np. rail wstawał wolno)
  if (!inaPresentFlag) {
    const uint32_t INA_RETRY_MS = 500;
    if (now - lastInaRetryMs >= INA_RETRY_MS) {
      lastInaRetryMs = now;
      inaPresentFlag = initIna260();
    }
  }

  // Jeśli mamy INA260 i nie podano prądu/mocy – czytaj z czujnika
  float currentA = ctx.currentA;
  float powerW   = ctx.powerW;
  if (inaPresentFlag && (!isfinite(currentA) || !isfinite(powerW))) {
    float mA = ina260.readCurrent();
    float mW = ina260.readPower();
    currentA = mA / 1000.0f;
    powerW   = mW / 1000.0f;
  }
  if (inaPresentFlag && isfinite(currentA) && isfinite(powerW)) {
    // lekkie wygładzenie, żeby szpilki I2C/INA nie migały na HUD
    static float emaA = NAN;
    static float emaW = NAN;
    const float ALPHA = 0.3f;
    if (!isfinite(emaA) || !isfinite(emaW)) {
      emaA = currentA;
      emaW = powerW;
    } else {
      emaA += ALPHA * (currentA - emaA);
      emaW += ALPHA * (powerW - emaW);
    }
    currentA = emaA;
    powerW   = emaW;
    lastInaCurrentA = currentA;
    lastInaPowerW   = powerW;
    lastInaValid    = true;
  } else {
    lastInaValid = false;
    lastInaCurrentA = NAN;
    lastInaPowerW   = NAN;
  }

  // ETA – czas do „pierwszej sesji” na podstawie mocy ładowania
  int32_t t1_sec = -1;
  if (ctx.charging && !ctx.full && isfinite(powerW) &&
      powerW > MIN_EFFECTIVE_CHARGE_POWER_W && isfinite(ctx.readyTargetPct)) {
    t1_sec = estimateSecondsToFirstSession(ctx.socPct, powerW, ctx.readyTargetPct);
  } else if (ctx.full || (isfinite(ctx.readyTargetPct) && ctx.socPct >= ctx.readyTargetPct)) {
    t1_sec = 0;
  }

  // Wygładzanie TTF: lekkie uspokojenie sekund (większy deadband, łagodniejszy krok)
  float ttfForHud = NAN;
  if (ctx.charging && isfinite(ctx.ttfSec) && ctx.ttfSec > 0.0f) {
    if (!isfinite(ttfDisplaySec)) {
      ttfDisplaySec = ctx.ttfSec;
    } else {
      float diff = ctx.ttfSec - ttfDisplaySec;
      const float SNAP_THRESH = 30.0f; // duża zmiana – pokaż od razu
      const float DEADBAND    = 5.0f;  // odfiltruj drobne wahania
      if (fabsf(diff) >= SNAP_THRESH) {
        ttfDisplaySec = ctx.ttfSec;
      } else if (fabsf(diff) > DEADBAND) {
        ttfDisplaySec += diff * 0.25f; // łagodniejsze dobieganie
      }
    }
    ttfForHud = ttfDisplaySec;
  } else {
    ttfDisplaySec = NAN;
  }

  // Wygładzanie TTNSI (czas do kolejnej pełnej sesji) – ten sam lżejszy filtr
  float ttnsiForHud = NAN;
  if (ctx.charging && isfinite(ctx.ttnsiSec) && ctx.ttnsiSec > 0.0f) {
    if (!isfinite(ttnsiDisplaySec)) {
      ttnsiDisplaySec = ctx.ttnsiSec;
    } else {
      float diff = ctx.ttnsiSec - ttnsiDisplaySec;
      const float SNAP_THRESH = 30.0f;
      const float DEADBAND    = 5.0f;
      if (fabsf(diff) >= SNAP_THRESH) {
        ttnsiDisplaySec = ctx.ttnsiSec;
      } else if (fabsf(diff) > DEADBAND) {
        ttnsiDisplaySec += diff * 0.25f;
      }
    }
    ttnsiForHud = ttnsiDisplaySec;
  } else {
    ttnsiDisplaySec = NAN;
  }

  renderChargeHud(ctx.socPct, ctx.voltage, ctx.charging, ctx.full,
                  currentA, powerW, t1_sec, ttfForHud, ctx.pull,
                  ctx.readyTargetPct, ctx.usb, ctx.sessionsLeft,
                  ctx.avgSessionDuration_s, ctx.sessionsDone,
                  ctx.pullElapsedSec, ctx.tempC, ttnsiForHud);
}

// ===========================================================
// RENDERING
// ===========================================================
static void drawFrame() {
  hudCanvas.drawRoundRect(0, 0, hudCanvas.width(), hudCanvas.height(), 6, C_FRM);
  hudCanvas.drawLine(0, 32, hudCanvas.width(), 32, C_FRM);
  hudCanvas.drawLine(0, 85, hudCanvas.width(), 85, C_FRM);
}

static void drawBatteryIcon(int x, int y, int w, int h, float pct) {
  // Wyczyszczenie wnętrza, żeby „cofnąć” wypełnienie gdy SOC spada
  tft.fillRect(x, y, w + 6, h, C_BG); // +6 na konektor

  uint16_t col = batteryColor(pct);
  tft.drawRect(x, y, w, h, C_FRM);
  tft.drawRect(x + w, y + (h/3), 4, h/3, C_FRM); // „konektor”

  int fillW = (int)((w - 4) * (constrain(pct, 0.0f, 100.0f) / 100.0f));
  tft.fillRect(x + 2, y + 2, max(fillW,0), h - 4, col);
}

static void drawBatteryIconCanvas(GFXcanvas16 &gfx, int x, int y, int w, int h, float pct) {
  gfx.fillRect(x, y, w + 6, h, C_BG);
  uint16_t col = batteryColor(pct);
  gfx.drawRect(x, y, w, h, C_FRM);
  gfx.drawRect(x + w, y + (h/3), 4, h/3, C_FRM);
  int fillW = (int)((w - 4) * (constrain(pct, 0.0f, 100.0f) / 100.0f));
  gfx.fillRect(x + 2, y + 2, max(fillW,0), h - 4, col);

  // Napis "cycle: x.x" na środku baterii
  float shownCycles = hudBatteryCycles;
  if (shownCycles < 0.0f) shownCycles = 0.0f;
  if (shownCycles > 9999.9f) shownCycles = 9999.9f;

  char buf[24];
  snprintf(buf, sizeof(buf), "cycle: %.1f", shownCycles);

  gfx.setFont(NULL);
  gfx.setTextSize(1);

  int16_t x1, y1;
  uint16_t wTxt, hTxt;
  gfx.getTextBounds(buf, 0, 0, &x1, &y1, &wTxt, &hTxt);

  // Wyśrodkuj w prostokącie baterii; lekko do góry dla lepszej czytelności
  int16_t textX = x + (w - (int)wTxt) / 2;
  int16_t textY = y + (h + hTxt) / 2 - 8; // jeszcze wyżej

  // Czarny kontur 2 px
  gfx.setTextColor(C_BG);
  gfx.setCursor(textX - 1, textY);
  gfx.print(buf);
  gfx.setCursor(textX + 1, textY);
  gfx.print(buf);
  gfx.setCursor(textX, textY - 1);
  gfx.print(buf);
  gfx.setCursor(textX, textY + 1);
  gfx.print(buf);
  // druga warstwa konturu
  gfx.setCursor(textX - 2, textY);
  gfx.print(buf);
  gfx.setCursor(textX + 2, textY);
  gfx.print(buf);
  gfx.setCursor(textX, textY - 2);
  gfx.print(buf);
  gfx.setCursor(textX, textY + 2);
  gfx.print(buf);

  // Właściwy biały tekst
  gfx.setTextColor(C_TXT);
  gfx.setCursor(textX, textY);
  gfx.print(buf);
}

static void drawTop(GFXcanvas16 &gfx, float pct, bool pull, float voltage) {
  gfx.setFont(&FreeSans9pt7b);
  uint16_t colPct = batteryColor(pct);
  gfx.setTextColor(colPct, C_BG);

  char bufPct[16];
  snprintf(bufPct, sizeof(bufPct), "%3.0f%%", pct);

  char bufV[16];
  snprintf(bufV, sizeof(bufV), "%.2f V", voltage);

  // Wysokość referencyjna na bazie "100%"
  int16_t x1, y1;
  uint16_t wCommon, hCommon;
  gfx.getTextBounds("100%", 0, 0, &x1, &y1, &wCommon, &hCommon);
  int16_t yBase = CONTENT_PAD + (TOP_TEXT_CLEAR_H - hCommon) / 2 - y1;

  // % na lewo (zawsze, bez klepsydry)
  int16_t xPct = CONTENT_PAD;
  gfx.setCursor(xPct, yBase);
  gfx.print(bufPct);

  // Napięcie w stałej pozycji, żeby nie skakało
  int16_t xV = xPct + 55;
  gfx.setCursor(xV, yBase);
  gfx.print(bufV);

  // ikona baterii po prawej
  drawBatteryIconCanvas(gfx, 120, 6, 104, 20, pct);
}

// Wspólna funkcja: jeśli charging=true, interpretujemy tempOrTtf jako czas; w przeciwnym razie jako temp
static void drawVoltage(GFXcanvas16 &gfx, float v, float tempOrTtf, bool pull, float pct, bool charging) {
  (void)v;
  (void)pct;

  // kółko pull po lewej w środkowym pasie
  const int radius = 10;
  int16_t cy = MID_BAND_Y + (MID_BAND_H / 2);
  const int usbBlockPad = CONTENT_PAD;
  int16_t cx = usbBlockPad + radius;
  gfx.fillCircle(cx, cy, radius, pull ? C_PULL_ON : C_PULL_OFF);

  gfx.setTextColor(C_TXT);

  if (charging) {
    // Tekst TTF w centrum
    char bufNum[16];
    if (isfinite(tempOrTtf) && tempOrTtf > 0.0f) {
      int totalSec = (int)(tempOrTtf + 0.5f);
      int hours = totalSec / 3600;
      int minutes = (totalSec % 3600) / 60;
      if (hours > 0) {
        snprintf(bufNum, sizeof(bufNum), "%dh %02dm", hours, minutes);
      } else {
        if (minutes < 1) minutes = 1;
        snprintf(bufNum, sizeof(bufNum), "%d min", minutes);
      }
    } else {
      snprintf(bufNum, sizeof(bufNum), "--");
    }

    const char* label = "TTF";
    gfx.setFont(&FreeSans12pt7b);
    int16_t x1, y1; uint16_t wNum, hNum;
    gfx.getTextBounds(bufNum, 0, 0, &x1, &y1, &wNum, &hNum);

    gfx.setFont(&FreeSans9pt7b);
    int16_t lx1, ly1; uint16_t lw, lh;
    gfx.getTextBounds(label, 0, 0, &lx1, &ly1, &lw, &lh);

    const int labelGap = 6;
    uint16_t totalW = wNum + labelGap + lw;
    int16_t xStart = (hudCanvas.width() - (int)totalW) / 2;
    int16_t yBase  = MID_BAND_Y + (MID_BAND_H - hNum) / 2 - y1 - 5;

    gfx.setFont(&FreeSans12pt7b);
    gfx.setCursor(xStart, yBase);
    gfx.print(bufNum);

    gfx.setFont(&FreeSans9pt7b);
    gfx.setCursor(xStart + wNum + labelGap, yBase + 2);
    gfx.print(label);
  } else {
    // Tekst temp w centrum
    char bufNum[16];
    if (isfinite(tempOrTtf)) {
      snprintf(bufNum, sizeof(bufNum), "%.0fC", tempOrTtf);
    } else {
      snprintf(bufNum, sizeof(bufNum), "--");
    }

    const char* label = "TEMP";
    gfx.setFont(&FreeSans12pt7b);
    int16_t x1, y1; uint16_t wNum, hNum;
    gfx.getTextBounds(bufNum, 0, 0, &x1, &y1, &wNum, &hNum);

    gfx.setFont(&FreeSans9pt7b);
    int16_t lx1, ly1; uint16_t lw, lh;
    gfx.getTextBounds(label, 0, 0, &lx1, &ly1, &lw, &lh);

    const int labelGap = 6;
    uint16_t totalW = wNum + labelGap + lw;
    int16_t xStart = (hudCanvas.width() - (int)totalW) / 2;
    int16_t yBase  = MID_BAND_Y + (MID_BAND_H - hNum) / 2 - y1 - 5;

    gfx.setFont(&FreeSans12pt7b);
    gfx.setCursor(xStart, yBase);
    gfx.print(bufNum);

    gfx.setFont(&FreeSans9pt7b);
    gfx.setCursor(xStart + wNum + labelGap, yBase + 2);
    gfx.print(label);
  }
}

static void drawBottom(GFXcanvas16 &gfx, float current_A, float power_W, int32_t t1_sec,
                       bool charging, bool full, float readyTargetPct, float socPct,
                       int sessionsLeft, float avgSessionDuration_s, int pullElapsedSec, float ttnsiSec) {
  gfx.setFont(&FreeSans9pt7b);
  gfx.setTextColor(C_TXT, C_BG);

  int16_t x1, y1; uint16_t w, h;
  gfx.getTextBounds("0.0A", 0, 0, &x1, &y1, &w, &h);
  int16_t yBase = BOTTOM_BAND_Y + (hudCanvas.height() - BOTTOM_BAND_Y - h) / 2 - y1 - 2;

  char buf1[24];
  if (isfinite(current_A)) {
    snprintf(buf1, sizeof(buf1), "%.2fA", current_A);
  } else {
    snprintf(buf1, sizeof(buf1), "--A");
  }

  char buf2[24];
  if (isfinite(power_W)) {
    snprintf(buf2, sizeof(buf2), "%.2fW", power_W);
  } else {
    snprintf(buf2, sizeof(buf2), "--W");
  }

  gfx.setCursor(CONTENT_PAD, yBase);
  gfx.print(buf1);
  gfx.setCursor(CONTENT_PAD + 60, yBase);
  gfx.print(buf2);

  // Czas do pierwszej sesji
  if (charging) {
    gfx.setCursor(140, yBase);
    if (t1_sec >= 0) {
      int minutes = (t1_sec + 30) / 60;
      snprintf(buf2, sizeof(buf2), "T1 %dm", minutes);
    } else {
      snprintf(buf2, sizeof(buf2), "T1 --");
    }
    gfx.print(buf2);
  }

  (void)full;
  (void)readyTargetPct;
  (void)socPct;
  (void)sessionsLeft;
  (void)avgSessionDuration_s;
  (void)pullElapsedSec;
  (void)ttnsiSec;
}

static void drawUsbIndicator(GFXcanvas16 &gfx, UsbIndicator usb) {
  if (usb == UsbIndicator::None) return;

  const int x = 200;
  const int y = 40;
  const int w = 30;
  const int h = 18;

  if (usb == UsbIndicator::Pc) {
    gfx.fillRoundRect(x, y, w, h, 3, C_USB_PC_DARK);
    gfx.drawRoundRect(x, y, w, h, 3, C_USB_PC);
  } else {
    gfx.fillRoundRect(x, y, w, h, 3, C_USB_CHG_GLOW);
    gfx.drawRoundRect(x, y, w, h, 3, C_USB_CHG);
  }
}

static void drawSessionsInfo(GFXcanvas16 &gfx, int sessionsDone) {
  if (sessionsDone < 0) return;

  char buf[20];
  snprintf(buf, sizeof(buf), "S:%d", sessionsDone);

  gfx.setFont(&FreeSans9pt7b);
  gfx.setTextColor(C_TXT, C_BG);
  gfx.setCursor(4, 18);
  gfx.print(buf);
}

static int32_t estimateSecondsToFirstSession(float socPct, float power_W, float targetSocPct) {
  if (!isfinite(socPct) || !isfinite(power_W) || !isfinite(targetSocPct)) return -1;
  if (power_W <= 0.0f) return -1;

  float delta = targetSocPct - socPct;
  if (delta <= 0.0f) return 0;

  float energyWh = (delta / 100.0f) * (BAT_CAPACITY_mAh / 1000.0f) * 3.7f;
  float seconds = (energyWh / power_W) * 3600.0f;
  if (!isfinite(seconds)) return -1;
  return (int32_t)seconds;
}

static void renderChargeHud(float socPct, float voltage, bool charging,
                            bool full, float current_A, float power_W,
                            int32_t t1_sec, float ttfSec, bool pull,
                            float readyTargetPct, UsbIndicator usb,
                            int sessionsLeft, float avgSessionDuration_s,
                            int sessionsDone, int pullElapsedSec, float tempC, float ttnsiSec) {
  hudCanvas.fillScreen(C_BG);
  drawFrame();
  drawTop(hudCanvas, socPct, pull, voltage);
  if (charging) {
    drawVoltage(hudCanvas, voltage, ttfSec, pull, socPct, true);
  } else {
    drawVoltage(hudCanvas, voltage, tempC, pull, socPct, false);
  }
  drawBottom(hudCanvas, current_A, power_W, t1_sec, charging, full, readyTargetPct, socPct,
             sessionsLeft, avgSessionDuration_s, pullElapsedSec, ttnsiSec);
  drawSessionsInfo(hudCanvas, sessionsDone);
  drawUsbIndicator(hudCanvas, usb);
  tft.drawRGBBitmap(0, 0, hudCanvas.getBuffer(), hudCanvas.width(), hudCanvas.height());
}

static void drawBootSplash() {
  hudCanvas.fillScreen(C_BG);
  drawLogo(hudCanvas, false); // sam logo, bez ramek i bez rotacji
  tft.drawRGBBitmap(0, 0, hudCanvas.getBuffer(), hudCanvas.width(), hudCanvas.height());
}

static void drawLogo(GFXcanvas16 &gfx, bool rotate90) {
  const int w = BIKE_LOGO_W;
  const int h = BIKE_LOGO_H;
  // Przy obrocie 90° kwadrat zostaje kwadratem, więc centrowanie jest identyczne
  int x0 = (gfx.width() - h) / 2;
  int y0 = (gfx.height() - w) / 2;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      uint16_t c = pgm_read_word(&BIKE_LOGO[y * w + x]);
      if (c == 0x0000) continue; // traktuj czarne jako przezroczyste
      int dx = x;
      int dy = y;
      if (rotate90) {
        dx = h - 1 - y;
        dy = x;
      }
      gfx.drawPixel(x0 + dx, y0 + dy, c);
    }
  }
}

} // namespace ChargeHud

#ifdef ESP32
// Prosty debug lokalny
#ifdef DEBUG_LOG
#define MW_LOG(...) Serial.printf(__VA_ARGS__)
#else
#define MW_LOG(...)
#endif

// QMI8658 – podstawowe rejestry (wg. typowych breakoutów)
namespace mw {
static const uint8_t QMI_ADDR      = 0x6B; // QMI8658C na I2C 0x6B
static uint8_t gQmiAddr            = QMI_ADDR;
constexpr uint8_t REG_CHIP_ID      = 0x00;
constexpr uint8_t REG_CTRL1        = 0x02; // ctrl / INT push-pull
constexpr uint8_t REG_CTRL2        = 0x03; // power/odr accel
constexpr uint8_t REG_CTRL3        = 0x04; // power/odr gyro
constexpr uint8_t REG_CTRL5        = 0x06; // LPF enable
constexpr uint8_t REG_CTRL7        = 0x08; // enable bits (aEN)
constexpr uint8_t REG_CTRL9        = 0x0A; // command register (WRITE_WOM_SETTING)
constexpr uint8_t REG_CAL1_L       = 0x0B; // WoM threshold (1 mg / LSB)
constexpr uint8_t REG_CAL1_H       = 0x0C; // WoM INT/blanking config
constexpr uint8_t REG_STATUS1      = 0x2F; // STATUS1 – WoM flag, odczyt czyści INT
constexpr uint8_t REG_DATA_ACC     = 0x35; // 6 bajtów XYZ LSB/MSB
constexpr uint8_t REG_RESET        = 0x60; // soft reset
constexpr uint8_t CHIP_ID_EXPECTED = 0x05; // typowa wartość dla QMI8658

constexpr float   ACC_LSB_TO_MG       = 8000.0f / 32768.0f; // ±8 g -> mg
constexpr uint16_t DEFAULT_MOT_TH_MG  = 150;      // WoM fallback próg (mg)
constexpr uint16_t DEFAULT_MOT_DUR_MS = 200;      // domyślny czas (ms)

static bool imuReady = false;
static bool gLlInitDone = false;
static bool gMotionCalibNoisy = false;

static bool qmiWrite8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(gQmiAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool qmiReadBlock(uint8_t startReg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(gQmiAddr);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t n = Wire.requestFrom(int(gQmiAddr), int(len));
  if (n != len) return false;

  for (size_t i = 0; i < len; ++i) {
    buf[i] = Wire.read();
  }
  return true;
}

static bool qmiInitLowLevel() {
  uint8_t who = 0;
  if (!qmiReadBlock(REG_CHIP_ID, &who, 1)) {
    MW_LOG("QMI8658: WHO_AM_I read failed @0x%02X\n", gQmiAddr);
    return false;
  }
  if (who != CHIP_ID_EXPECTED) {
    MW_LOG("QMI8658: unexpected WHO_AM_I=0x%02X (exp=0x%02X)\n", who, CHIP_ID_EXPECTED);
  }

  if (!qmiWrite8(REG_RESET, 0xB0)) {
    MW_LOG("QMI8658: soft reset write failed\n");
    return false;
  }
  delay(20);

  bool ok = true;
  // CTRL1: SIM=0, ADDR_AI=1, BE=0, INT push-pull, SensorEnable=1
  ok &= qmiWrite8(REG_CTRL1, 0x48);
  ok &= qmiWrite8(REG_CTRL2, 0x23); // ACC ±8 g, ODR 1000 Hz
  ok &= qmiWrite8(REG_CTRL3, 0x53); // GYR ±512 dps, ODR 1000 Hz
  ok &= qmiWrite8(REG_CTRL5, 0x11); // LPF enable for acc+gyro
  ok &= qmiWrite8(REG_CTRL7, 0x03); // enable ACC+GYR

  if (!ok) {
    MW_LOG("QMI8658: low-level init config failed\n");
    return false;
  }

  MW_LOG("QMI8658: low-level init OK (who=0x%02X)\n", who);
  return true;
}

static bool ensureImuInit() {
  if (imuReady && gLlInitDone) return true;
  gLlInitDone = false;
  imuReady = qmiInitLowLevel();
  gLlInitDone = imuReady;
  return imuReady;
}

static bool qmiReadAccelMg(float &ax_mg, float &ay_mg, float &az_mg) {
  if (!ensureImuInit()) return false;

  uint8_t buf[12];
  if (!qmiReadBlock(REG_DATA_ACC, buf, sizeof(buf))) {
    MW_LOG("MOTION: accel block read failed\n");
    imuReady = false;
    gLlInitDone = false;
    return false;
  }

  int16_t ax = (int16_t)((buf[1] << 8) | buf[0]);
  int16_t ay = (int16_t)((buf[3] << 8) | buf[2]);
  int16_t az = (int16_t)((buf[5] << 8) | buf[4]);

  ax_mg = ax * ACC_LSB_TO_MG;
  ay_mg = ay * ACC_LSB_TO_MG;
  az_mg = az * ACC_LSB_TO_MG;

  MW_LOG("MOTION readAccel (ll): ax=%.1f ay=%.1f az=%.1f mg\n", ax_mg, ay_mg, az_mg);
  return true;
}

static uint8_t clampBlankingFromDuration(uint16_t durationMs) {
  uint8_t blanking = 4; // minimalny sensowny czas ciszy
  if (durationMs > 0) {
    uint32_t est = durationMs / 20;
    if (est == 0) est = 1;
    if (est > 8) est = 8; // zgodnie z poprzednią logiką
    blanking = uint8_t(est);
  }
  return blanking;
}

// Konfiguracja WoM (Wake-on-Motion) wg datasheet:
// - CAL1_L (0x0B): próg w mg (1 LSB = 1 mg)
// - CAL1_H (0x0C): [7:6]=00 → INT1, initial=0 (INT1 niski w spoczynku), [5:0]=blanking
// - CTRL9 (0x0A): 0x08 = WRITE_WOM_SETTING (ładuje CAL1_L/H)
// - STATUS1 (0x2F): odczyt czyści flagę WoM i ustawia INT1 w initial value
static bool imuConfigureWakeOnMotion(float threshold_mg, uint8_t blankingSamples) {
  if (!ensureImuInit()) return false;

  if (threshold_mg < 1.0f) threshold_mg = 1.0f;
  if (threshold_mg > 255.0f) threshold_mg = 255.0f;
  uint8_t thr = uint8_t(threshold_mg + 0.5f);
  uint8_t blank = blankingSamples & 0x3F;
  // bits 7:6 = 0b00 -> INT1, initial=0 (idle low, active high)
  uint8_t cal1h = (0b00 << 6) | blank;

  bool ok = true;
  ok &= qmiWrite8(REG_CAL1_L, thr);
  ok &= qmiWrite8(REG_CAL1_H, cal1h);
  ok &= qmiWrite8(REG_CTRL9, 0x08); // WRITE_WOM_SETTING

  if (!ok) {
    MW_LOG("QMI8658: WoM config failed (thr=%u blank=%u)\n", thr, cal1h);
    return false;
  }

  uint8_t cal1_l_rb = 0;
  uint8_t cal1_h_rb = 0;
  qmiReadBlock(REG_CAL1_L, &cal1_l_rb, 1);
  qmiReadBlock(REG_CAL1_H, &cal1_h_rb, 1);

  MW_LOG("QMI8658: WoM configured (thr=%u mg, blank=%u, CAL1_H=0x%02X)\n",
         thr, (unsigned)(cal1_h_rb & 0x3F), cal1_h_rb);
  return true;
}

static uint8_t imuClearInterrupt() {
  uint8_t status = 0xFF;
  if (qmiReadBlock(REG_STATUS1, &status, 1)) {
    MW_LOG("QMI8658: STATUS1=0x%02X (INT clear)\n", status);
  } else {
    MW_LOG("QMI8658: STATUS1 read failed (INT not cleared)\n");
  }
  return status;
}

// Kalibracja progu: próbkuj w spoczynku, licz średnią i max odchylenie
// Zwraca zawsze próg/duration (fallback do domyślnych przy dużym hałasie).
static void calibrateMotionThresholds(float &threshold_mg_out, uint16_t &duration_ms_out) {
  gMotionCalibNoisy = false;
  const uint32_t calibTimeMs = 600;      // krótsza kalibracja (~0.6 s)
  const uint32_t sampleIntervalMs = 20;  // 50 Hz
  uint32_t start = millis();
  float mean = 0.0f;
  float maxDev = 0.0f;
  uint32_t n = 0;

  while (millis() - start < calibTimeMs) {
    float ax, ay, az;
    if (qmiReadAccelMg(ax, ay, az)) {
      float mag = sqrtf(ax * ax + ay * ay + az * az);
      // aktualizuj mean online (prosty EMA)
      mean = (n == 0) ? mag : (0.95f * mean + 0.05f * mag);
      float dev = fabsf(mag - mean);
      if (dev > maxDev) maxDev = dev;
      ++n;
    }
    delay(sampleIntervalMs);
  }

  float noise = maxDev;
  if (noise < 10.0f) noise = 10.0f; // minimalna histereza 10 mg

  // Przy dużym hałasie lub mało próbek → domyślny wysoki próg/dur
  if (noise > 120.0f || n < 10) {
    gMotionCalibNoisy = true;
    threshold_mg_out = DEFAULT_MOT_TH_MG;
    duration_ms_out  = DEFAULT_MOT_DUR_MS;
    MW_LOG("Motion calib: noisy/low samples (n=%u, noise=%.1f mg) -> defaults th=%.0fmg dur=%ums\n",
           n, noise, threshold_mg_out, duration_ms_out);
    return;
  }

  // WoM próg bazujemy na szumie (delta), nie na mean: kilka razy noise, min 80 mg, max 255 mg
  float thr = 4.0f * noise;
  if (thr < 80.0f)  thr = 80.0f;
  if (thr > 255.0f) thr = 255.0f;

  threshold_mg_out = thr;
  duration_ms_out  = DEFAULT_MOT_DUR_MS;
  MW_LOG("Motion calib: mean=%.1f mg, noise=%.1f mg -> th=%.0f mg dur=%ums\n", mean, noise, threshold_mg_out, duration_ms_out);
}

static bool motionWakeWasCauseOfBootInternal() {
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  if (cause != ESP_SLEEP_WAKEUP_EXT1) return false;
  uint64_t status = esp_sleep_get_ext1_wakeup_status();
  return (status & (1ULL << PIN_MOTION_INT)) != 0;
}

} // namespace mw

using namespace mw;

// Public API implementations
bool motionWakeInit() {
  pinMode(PIN_MOTION_INT, INPUT_PULLDOWN);
  if (!ensureImuInit()) {
    MW_LOG("QMI8658: motionWakeInit -> init failed\n");
    return false;
  }
  return true;
}

bool motionWakeWasCauseOfBoot() {
  return motionWakeWasCauseOfBootInternal();
}

bool motionWakeCalibrateAndArm(bool goToDeepSleepAfter) {
  // WoM: INT1 idle LOW, event drives HIGH (EXT1 ANY_HIGH)
  pinMode(PIN_MOTION_INT, INPUT_PULLDOWN);

  if (!ensureImuInit()) {
    MW_LOG("QMI8658: imu init for WoM failed\n");
    return false;
  }
  float th = DEFAULT_MOT_TH_MG;
  uint16_t dur = DEFAULT_MOT_DUR_MS;
  calibrateMotionThresholds(th, dur);
  if (gMotionCalibNoisy) {
    MW_LOG("QMI8658: motion calibration detected activity (noisy), aborting deep sleep\n");
    return false;
  }

  uint8_t blanking = clampBlankingFromDuration(dur);

  if (!imuConfigureWakeOnMotion(th, blanking)) {
    MW_LOG("QMI8658: WoM config failed, aborting deep sleep arm\n");
    return false;
  }

  // Clear any pending WoM/INT before arming EXT1 to avoid immediate wake
  uint8_t status1 = imuClearInterrupt();
  (void)status1;
  delay(5);

  int intLevel = digitalRead(PIN_MOTION_INT);
  MW_LOG("QMI8658: INT1 (GPIO%d) before EXT1 arm = %d\n", PIN_MOTION_INT, intLevel);

  if (intLevel == HIGH) {
    MW_LOG("QMI8658: INT1 HIGH right after WoM+clear -> skip deep sleep arm to avoid immediate wake\n");
    return false;
  }

  esp_sleep_enable_ext1_wakeup(1ULL << PIN_MOTION_INT, ESP_EXT1_WAKEUP_ANY_HIGH);

  int intLevelAfter = digitalRead(PIN_MOTION_INT);
  MW_LOG("QMI8658: INT1 (GPIO%d) before deep sleep = %d\n", PIN_MOTION_INT, intLevelAfter);

  if (intLevelAfter == HIGH) {
    MW_LOG("QMI8658: INT1 HIGH after arming EXT1 -> abort deep sleep and disable EXT1 wake\n");
#ifdef ESP32
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT1);
#endif
    return false;
  }

  if (goToDeepSleepAfter) {
    MW_LOG("Entering deep sleep (WoM), INT1=GPIO%d, th=%.0fmg\n", PIN_MOTION_INT, th);
    esp_deep_sleep_start();
  }

  return true;
}

bool motionWakeDetect(float threshold_mg) {
  static bool  hasPrev = false;
  if (!imuReady) {
    hasPrev = false;
  }

  if (!ensureImuInit()) return false;

  float ax, ay, az;
  if (!qmiReadAccelMg(ax, ay, az)) return false;

  static float prevAx  = 0.0f;
  static float prevAy  = 0.0f;
  static float prevAz  = 0.0f;

  if (!hasPrev) {
    prevAx  = ax;
    prevAy  = ay;
    prevAz  = az;
    hasPrev = true;
    return false;
  }

  float dax = ax - prevAx;
  float day = ay - prevAy;
  float daz = az - prevAz;
  float dvec = sqrtf(dax * dax + day * day + daz * daz);
  MW_LOG("MOTION delta (ll driver) dax=%.1f day=%.1f daz=%.1f dVec=%.1f th=%.1f\n",
         dax, day, daz, dvec, threshold_mg);

  prevAx = ax;
  prevAy = ay;
  prevAz = az;

  bool active = (dvec >= threshold_mg);
  MW_LOG("MOTION decision (ll driver) dVec=%.1f >= th=%.1f -> %s\n",
         dvec, threshold_mg, active ? "ACTIVE" : "idle");
  return active;
}

#endif // ESP32

bool initPressureSensor() {
  const uint8_t addresses[] = {0x76, 0x77};

  for (uint8_t addr : addresses) {
    if (bmp280Sensor.begin(addr)) {
      bmp280Sensor.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,
        Adafruit_BMP280::SAMPLING_X16,
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_1
      );
      bmp280Ready = true;
      DBG("BMP280 ready @ 0x%02X\n", addr);
      return true;
    }
  }

  bmp280Ready = false;
  DBG("BMP280 not detected (0x76/0x77)\n");
  return false;
}

bool readChamberPressurePa(float &outPa) {
  if (!bmp280Ready) return false;
  float pressurePa = bmp280Sensor.readPressure();
  if (!isfinite(pressurePa) || pressurePa <= 0.0f) return false;
  outPa = pressurePa;
  return true;
}

void max6675Init() {
  pinMode(MAX6675_SCK, OUTPUT);
  pinMode(MAX6675_CS, OUTPUT);
  pinMode(MAX6675_SO, INPUT);
  digitalWrite(MAX6675_CS, HIGH);
  digitalWrite(MAX6675_SCK, LOW);
}

float max6675ReadCelsius() {
  digitalWrite(MAX6675_CS, LOW);
  delayMicroseconds(2);
  uint16_t v = 0;
  for (int i = 15; i >= 0; --i) {
    digitalWrite(MAX6675_SCK, HIGH);
    delayMicroseconds(2);
    v <<= 1;
    v |= (digitalRead(MAX6675_SO) & 0x1);
    digitalWrite(MAX6675_SCK, LOW);
    delayMicroseconds(2);
  }
  digitalWrite(MAX6675_CS, HIGH);

  if (v & 0x4) {
    return NAN;
  }

  v >>= 3;
  return v * 0.25f;
}

float readTemperatureC(bool force) {
  static uint32_t lastReadMs = 0;
  static float lastVal = NAN;
  uint32_t now = millis();

  if (!force && (now - lastReadMs) < 200) {
    return lastVal;
  }
  lastReadMs = now;

  float tC = max6675ReadCelsius();
  if (isnan(tC) || tC < -50.0f || tC > 600.0f) {
    return lastVal;
  }

  lastVal = tC;
  return tC;
}

void updateMotionActivity() {
  if (!gDoStep) return;
#ifdef ESP32
  static uint32_t lastMotionMs = 0;
  bool motion = motionWakeDetect();
  if (motion) {
    lastMotionMs = gNow;
  }
  if (lastMotionMs == 0) lastMotionMs = gNow;

  if ((gNow - lastMotionMs) > SLEEP_TIMEOUT_MS) {
    requestDeepSleep();
  }
#endif
}

#ifdef ESP32
void updateHudOrientation() {
  // No IMU orientation in the minimal HW-only skeleton.
}
#endif

void updateUserInterface() {
  if (!gDoStep) return;

  ChargeHud::HudContext hud{};
  static bool gaugeChecked = false;
  static bool gaugeOk = false;
  if (!gaugeChecked) {
    gaugeOk = isMAX17043Connected();
    gaugeChecked = true;
  }

  if (gaugeOk) {
    float v = NAN;
    float soc = NAN;
    if (max17043ReadVoltage(v)) hud.voltage = v;
    if (max17043ReadSOC(soc)) hud.socPct = soc;
  }

  hud.charging = (digitalRead(PIN_CHARGER_SENSE) == HIGH);
  hud.full = isfinite(hud.socPct) && (hud.socPct >= 99.0f);
  hud.tempC = readTemperatureC();
  if (hud.charging) {
    hud.usb = ChargeHud::UsbIndicator::Charger;
  }

  ChargeHud::update(hud);
}

void wakeUpFromDeepSleep() {
#ifdef ESP32
  Serial.println("\n[DEBUG] Restore pins after deep sleep");
  gpio_hold_dis((gpio_num_t)TFT_BACKLIGHT);
  gpio_reset_pin((gpio_num_t)TFT_BACKLIGHT);
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, LOW);

  for (int i = 0; i < NUM_PINS_TO_SHUTDOWN_RTC; i++) {
    rtc_gpio_deinit(PINS_TO_SHUTDOWN_RTC[i]);
  }
  pinMode(TFT_I2C_POWER, OUTPUT);
  digitalWrite(TFT_I2C_POWER, HIGH);
  pinMode(TFT_CS_PIN, OUTPUT);
  digitalWrite(TFT_CS_PIN, HIGH);
  pinMode(TFT_DC_PIN, OUTPUT);
  digitalWrite(TFT_DC_PIN, HIGH);
  pinMode(TFT_RESET_PIN, OUTPUT);
  digitalWrite(TFT_RESET_PIN, HIGH);
  pinMode(TFT_BACKLIGHT, OUTPUT);
  digitalWrite(TFT_BACKLIGHT, LOW);
  Serial.println("[DEBUG] LCD power/DC/RST restored");
#endif
}

void goToDeepSleep() {
#ifdef ESP32
  gPendingDeepSleep = false;

  DBG("\n[INFO] Deep sleep requested\n");
  ChargeHud::powerOff();

  bool womOk = motionWakeCalibrateAndArm(false);
  if (!womOk) {
    DBG("[WARN] WoM not armed, skip deep sleep\n");
    return;
  }

  max17043SetSleep(true);
  Wire.end();

  Serial.println("[DEBUG] Config CPU pins to LOW/PULLDOWN");
  gpio_hold_dis((gpio_num_t)TFT_BACKLIGHT);
  gpio_reset_pin((gpio_num_t)TFT_BACKLIGHT);
  gpio_set_direction((gpio_num_t)TFT_BACKLIGHT, GPIO_MODE_OUTPUT);
  gpio_set_pull_mode((gpio_num_t)TFT_BACKLIGHT, GPIO_PULLDOWN_ONLY);
  gpio_set_level((gpio_num_t)TFT_BACKLIGHT, 0);
  gpio_hold_en((gpio_num_t)TFT_BACKLIGHT);
  gpio_deep_sleep_hold_en();

  for (int i = 0; i < NUM_PINS_TO_SHUTDOWN_CPU; i++) {
    gpio_num_t pin = PINS_TO_SHUTDOWN_CPU[i];
    if (pin == (gpio_num_t)TFT_BACKLIGHT) continue;
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    pinMode(pin, INPUT_PULLDOWN);
  }

  Serial.println("[DEBUG] Config RTC pins (0-21) to RTC_OUTPUT LOW");
  for (int i = 0; i < NUM_PINS_TO_SHUTDOWN_RTC; i++) {
    gpio_num_t pin = PINS_TO_SHUTDOWN_RTC[i];
    rtc_gpio_init(pin);
    rtc_gpio_set_direction(pin, RTC_GPIO_MODE_OUTPUT_ONLY);
    rtc_gpio_set_level(pin, 0);
  }

  esp_deep_sleep_start();
#endif
}

void setup() {
  DBG_INIT();

  pinMode(PIN_HEATER_PWM, OUTPUT);
  pinMode(PIN_BUTTON_START, INPUT_PULLUP);
  pinMode(PIN_CHARGER_SENSE, INPUT);
  pinMode(PIN_LED_STATUS, OUTPUT);
#ifdef ESP32
  pinMode(PIN_FAN_PWM, OUTPUT);
  digitalWrite(PIN_FAN_PWM, LOW);
#endif

  digitalWrite(PIN_LED_STATUS, LOW);

#ifdef ESP32
  ledcAttachChannel(PIN_HEATER_PWM, HEATER_PWM_FREQ_HZ, HEATER_PWM_RES_BITS, HEATER_PWM_CHANNEL);
  ledcWriteChannel(HEATER_PWM_CHANNEL, 0);
#else
  analogWrite(PIN_HEATER_PWM, 0);
#endif

#ifdef ESP32
  blockingWaitMs(20);
#endif

  DBG("Boot...\n");
#ifdef ESP32
  wakeUpFromDeepSleep();
#endif

#ifdef ESP32
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setTimeOut(1000);
#else
  Wire.begin();
#endif

  initPressureSensor();
  max6675Init();
  motionWakeInit();
  ChargeHud::init();

  if (isMAX17043Connected()) {
    max17043PowerOnReset();
    blockingWaitMs(200);
    max17043QuickStart();
  }

  gNow = millis();
  gDoStep = false;

  digitalWrite(PIN_LED_STATUS, HIGH);
  blockingWaitMs(50);
  digitalWrite(PIN_LED_STATUS, LOW);

  DBG("Setup OK. State %s\n", stateToString(state));
}

void loop() {
  updateTimebase();
  updateMotionActivity();
  updateHudOrientation();
  updateUserInterface();

#ifdef ESP32
  if (gPendingDeepSleep && canSafelySleep()) {
    goToDeepSleep();
  }
#endif
}
