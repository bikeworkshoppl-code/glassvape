#include "charge_hud.h"

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_INA260.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <Fonts/FreeSans18pt7b.h>
#include <string.h>
#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include "logo.h"
#include "app_constants.h"
#include "i2c_utils.h"
#include "error_log.h"
#include "hw_pins.h"

namespace ChargeHud {

// ====== Pins for TS-ESP32-S3 (1.14" 240x135) ===============
// Pins live in hw_pins.h (TFT_* and PIN_I2C_*).

// Rotacja TFT (0..3) – dopasuj do orientacji obudowy
constexpr uint8_t TFT_ROTATION = 3; // 180° obrót (1->3)

// ====== Parametry baterii / ładowania ======================
constexpr float BAT_CAPACITY_mAh              = 5000.0f;  // zmień pod realną celę
constexpr float MIN_EFFECTIVE_CHARGE_POWER_W  = 0.5f;     // poniżej = N/A

// ====== SPI (TFT) ==========================================
constexpr uint32_t TFT_SPI_HZ = 40000000UL; // 40 MHz; jeśli pojawią się artefakty, obniż (np. 24000000)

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
constexpr uint8_t HUD_RUBY_R = 224;
constexpr uint8_t HUD_RUBY_G = 0;
constexpr uint8_t HUD_RUBY_B = 35;
constexpr uint8_t HUD_BASE_R = 205; // kremowo-mleczny zieleń (A)
constexpr uint8_t HUD_BASE_G = 226;
constexpr uint8_t HUD_BASE_B = 198;
constexpr uint8_t HUD_MAX_BR = 200;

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

static inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static inline bool uiPullFromFlow(float flowNorm, bool pullDetected) {
  if (isfinite(flowNorm)) {
    return flowNorm >= FLOW_DETECT_THRESHOLD;
  }
  return pullDetected;
}

static void scaleColor(uint8_t &r, uint8_t &g, uint8_t &b, float scale) {
  scale = clampf(scale, 0.0f, 1.0f);
  r = (uint8_t)roundf(r * scale);
  g = (uint8_t)roundf(g * scale);
  b = (uint8_t)roundf(b * scale);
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
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);
Adafruit_INA260  ina260;
bool inaPresentFlag = false;
bool hudReady = false;
static bool hudFlipped = false;
static float lastInaCurrentA = NAN;
static float lastInaPowerW   = NAN;
static bool  lastInaValid    = false;
static float hudBatteryCycles = 0.0f;
static uint32_t lastInaRetryMs = 0;

constexpr int HUD_W = 240;
constexpr int HUD_H = 135;
static GFXcanvas16 hudCanvas(HUD_W, HUD_H); // pełny bufor ekranu (240x135)
static bool hudNeedsRedraw = false;

// ====== Layout bands (inside frame) ========================
constexpr int CONTENT_PAD      = 4;   // zostaw ramkę w spokoju
constexpr int TOP_TEXT_CLEAR_W = 112; // obszar na duży %
constexpr int TOP_TEXT_CLEAR_H = 24;
constexpr int MID_BAND_Y       = 38;
constexpr int MID_BAND_H       = 40;
constexpr int BOTTOM_BAND_Y    = 86;  // tuż pod linią podziału (85)
constexpr int TOP_BAND_Y       = 1;
constexpr int TOP_BAND_H       = 31;
constexpr int KALEI_FRAME_INSET = 3;
constexpr int KALEI_GAP        = 0;
constexpr int KALEI_SEGMENTS   = 8;
constexpr float KALEI_BRIGHT_BOOST = 1.30f;
constexpr float KALEI_IDLE_BRIGHT_BOOST = 1.45f;
constexpr float KALEI_SPEC_FACTOR = 0.22f;
constexpr float KALEI_ZOOM_MAX = 0.012f;
constexpr float KALEI_EDGE_DARK_MAX = 0.10f;
constexpr float KALEI_CENTER_LIFT = 0.08f;
constexpr float KALEI_TILT_BASE = 0.45f;
constexpr float KALEI_TILT_RESP = 0.04f;
constexpr float KALEI_TILT_LIMIT = 0.55f;
constexpr float KALEI_SHEAR_MAX = 0.08f;
constexpr float KALEI_LIGHT_BASE = 0.88f;
constexpr float KALEI_LIGHT_GAIN = 0.20f;
constexpr float KALEI_LIGHT_DIR_X = -0.60f;
constexpr float KALEI_LIGHT_DIR_Y = -0.42f;
constexpr int KALEI_CACHE_X0   = KALEI_FRAME_INSET;
constexpr int KALEI_CACHE_Y0   = TOP_BAND_Y + TOP_BAND_H + KALEI_FRAME_INSET;
constexpr int KALEI_CACHE_W    = HUD_W - (2 * KALEI_FRAME_INSET);
constexpr int KALEI_CACHE_H    = (BOTTOM_BAND_Y - 1) - KALEI_FRAME_INSET - KALEI_CACHE_Y0 + 1;
static GFXcanvas16 sKaleiCache(KALEI_CACHE_W, KALEI_CACHE_H);
static bool sKaleiCacheValid = false;
static uint32_t sKaleiCacheSeed = 0;
constexpr int SIN_LUT_BITS   = 12; // 4096 entries
constexpr int SIN_LUT_SIZE   = 1 << SIN_LUT_BITS;
constexpr int SIN_LUT_MASK   = SIN_LUT_SIZE - 1;
constexpr int SIN_LUT_QUARTER = SIN_LUT_SIZE / 4;
constexpr float TWO_PI_F     = 2.0f * PI;
constexpr float SIN_LUT_SCALE = (float)SIN_LUT_SIZE / TWO_PI_F;
constexpr float KALEI_R_MAX  = 1.4f;
constexpr float KALEI_R_SCALE = 65535.0f / KALEI_R_MAX;
constexpr float KALEI_R_INV  = KALEI_R_MAX / 65535.0f;
constexpr int KALEI_PIXELS   = KALEI_CACHE_W * KALEI_CACHE_H;
static float sSinLut[SIN_LUT_SIZE];
static bool sSinLutReady = false;
static uint16_t sKaleiAngleIdx[KALEI_PIXELS];
static uint16_t sKaleiRNorm[KALEI_PIXELS];
static bool sKaleiLutReady = false;
static int sKaleiLutX0 = 0;
static int sKaleiLutY0 = 0;

// ====== Layout helpers =====================================
static void drawFrame();
static void drawTop(GFXcanvas16 &gfx, float pct, bool pull, float voltage);
static void drawTopRibbon(GFXcanvas16 &gfx, bool pullDetected, float flowNorm,
                          bool inSession, bool inPreheat, NeoPixelMode neoMode,
                          uint32_t pulldogRemainingMs, float preheatProgress,
                          float tempC, float sessionTargetTempC);
static void drawVoltage(GFXcanvas16 &gfx, float v, float tempOrTtf, bool pull, float pct, bool charging,
                        int leftReservedW);
static void drawSessionDoneBadge(GFXcanvas16 &gfx, int x, int y, const char *countText);
static void drawUsbIndicator(GFXcanvas16 &gfx, UsbIndicator usb, int x, int y);
static int drawIdleKaleidoscope(GFXcanvas16 &gfx,
                                float accX, float accY, float accZ,
                                float gyroX, float gyroY, float gyroZ,
                                uint32_t nowMs, int sessionsDone,
                                float lastSessionDuration_s, float lastSessionEnergy_J,
                                char finishCode, bool animate);
static void drawBottom(GFXcanvas16 &gfx, float current_A, float power_W, int32_t t1_sec,
                       bool charging, bool full, float readyTargetPct, float socPct,
                       int sessionsDone, int sessionsLeft, float avgSessionDuration_s, int pullElapsedSec,
                       int idleErrorCode, char idleFinishCode, float ttnsiSec, UsbIndicator usb);
static void drawBatteryIcon(int x, int y, int w, int h, float pct);
static void drawBatteryIconCanvas(GFXcanvas16 &gfx, int x, int y, int w, int h, float pct);
static int32_t estimateSecondsToFirstSession(float socPct, float power_W, float targetSocPct);
static void renderChargeHud(float socPct, float voltage, bool charging,
                            bool full, float current_A, float power_W,
                            int32_t t1_sec, float ttfSec, bool pull,
                            float readyTargetPct, UsbIndicator usb,
                            int sessionsLeft, float avgSessionDuration_s,
                            int sessionsDone, int pullElapsedSec, int idleErrorCode,
                            char idleFinishCode, float tempC, float ttnsiSec, float preheatProgress,
                            float sessionTargetTempC, bool inSession, bool inPreheat,
                            bool inIdle, float accX, float accY, float accZ,
                            float gyroX, float gyroY, float gyroZ,
                            float lastSessionDuration_s, float lastSessionEnergy_J,
                            float flowNorm, NeoPixelMode neoMode, uint32_t pulldogRemainingMs);
static void applyRotation();
static void drawBootSplash();
static void drawLogo(GFXcanvas16 &gfx, bool rotate90 = true);
static bool initIna260();

// ===========================================================
static bool initIna260() {
  if (!ina260.begin(INA260_I2CADDR_DEFAULT, &Wire)) {
    i2cRecoverBus(ErrorCode::I2cRecover_INA260, INA260_I2CADDR_DEFAULT);
    if (!ina260.begin(INA260_I2CADDR_DEFAULT, &Wire)) {
      lastInaValid = false;
      errorLogAdd(ErrorCode::Ina260Missing, (float)INA260_I2CADDR_DEFAULT, 0.0f);
      return false;
    }
  }
  // Delikatne uśrednianie po stronie układu, żeby wyświetlane A/W były stabilniejsze
  ina260.setAveragingCount(INA260_COUNT_16);
  ina260.setCurrentConversionTime(INA260_TIME_1_1_ms);
  ina260.setVoltageConversionTime(INA260_TIME_1_1_ms);
  lastInaValid = false;
  return true;
}

// ===========================================================
bool init(bool initialFlip) {
  // Zasilanie TFT + podświetlenie
  pinMode(TFT_PWR, OUTPUT);
  digitalWrite(TFT_PWR, HIGH);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW); // start z wygaszonym BL, włączymy po narysowaniu pierwszej klatki

  // I2C (korzystamy z globalnego Wire skonfigurowanego w .ino)
  // INA260 (opcjonalnie)
  inaPresentFlag = initIna260();

  // SPI + TFT
  // Uwaga: współdzielimy magistralę SPI z MAX6675 (MISO=MAX6675_SO).
  SPI.begin(TFT_SCLK, MAX6675_SO, TFT_MOSI, TFT_CS);
  tft.init(135, 240);          // 1.14" 240x135
  tft.setSPISpeed(TFT_SPI_HZ);
  hudFlipped = initialFlip;
  applyRotation();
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

bool isFlipped() {
  return hudFlipped;
}

void update(const HudContext &ctx) {
  if (!hudReady) return;

  hudBatteryCycles = ctx.batteryCycles;

  static uint32_t lastUpdateMs = 0;
  static float ttfDisplaySec   = NAN; // wygładzony TTF do wyświetlania
  static float ttnsiDisplaySec = NAN; // wygładzony TTNSI (+1 session) do wyświetlania
  static bool lastUiPull       = false;
  uint32_t now = millis();
  uint32_t minIntervalMs = 200UL;
  if (ctx.inSession || ctx.inPreheat) {
    minIntervalMs = 50UL;
  } else if (ctx.inIdle) {
    minIntervalMs = 60UL;
  }
  bool uiPull = uiPullFromFlow(ctx.flowNorm, ctx.pull);
  bool pullChanged = (uiPull != lastUiPull);
  if (hudNeedsRedraw || pullChanged) {
    lastUpdateMs = 0;      // wymuś natychmiastowe odświeżenie po flipie/pullu
    hudNeedsRedraw = false;
  } else if (now - lastUpdateMs < minIntervalMs) {
    return; // odświeżanie ~5 Hz (szybciej w sesji/preheat)
  }
  lastUpdateMs = now;
  lastUiPull = uiPull;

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
    const float ALPHA = 0.15f;
    const float DEAD_A = 0.02f;
    const float DEAD_W = 0.10f;
    if (!isfinite(emaA) || !isfinite(emaW)) {
      emaA = currentA;
      emaW = powerW;
    } else {
      float deltaA = currentA - emaA;
      float deltaW = powerW - emaW;
      if (fabsf(deltaA) >= DEAD_A) {
        emaA += ALPHA * deltaA;
      }
      if (fabsf(deltaW) >= DEAD_W) {
        emaW += ALPHA * deltaW;
      }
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

  // HUD-only: delikatne odszumianie temperatury (bez wplywu na sterowanie)
  static float tempEma = NAN;
  float tempForHud = ctx.tempC;
  if (isfinite(tempForHud)) {
    if (!isfinite(tempEma)) {
      tempEma = tempForHud;
    } else {
      float delta = tempForHud - tempEma;
      float alpha = (fabsf(delta) >= 5.0f) ? 0.5f : 0.2f;
      tempEma += alpha * delta;
    }
    tempForHud = tempEma;
  } else {
    tempEma = NAN;
  }

  renderChargeHud(ctx.socPct, ctx.voltage, ctx.charging, ctx.full,
                  currentA, powerW, t1_sec, ttfForHud, uiPull,
                  ctx.readyTargetPct, ctx.usb, ctx.sessionsLeft,
                  ctx.avgSessionDuration_s, ctx.sessionsDone,
                  ctx.pullElapsedSec, ctx.idleErrorCode, ctx.idleFinishCode,
                  tempForHud, ttnsiForHud, ctx.preheatProgress,
                  ctx.sessionTargetTempC, ctx.inSession, ctx.inPreheat,
                  ctx.inIdle, ctx.accX, ctx.accY, ctx.accZ,
                  ctx.gyroX, ctx.gyroY, ctx.gyroZ,
                  ctx.lastSessionDuration_s, ctx.lastSessionEnergy_J,
                  ctx.flowNorm, ctx.neoMode, ctx.pulldogRemainingMs);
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

static uint8_t lerpU8(uint8_t a, uint8_t b, float t) {
  t = clampf(t, 0.0f, 1.0f);
  return (uint8_t)roundf((float)a + ((float)b - (float)a) * t);
}

static inline float triWave(float x) {
  float f = x - floorf(x);
  return 1.0f - fabsf(f * 2.0f - 1.0f);
}

static void ensureSinLut() {
  if (sSinLutReady) return;
  for (int i = 0; i < SIN_LUT_SIZE; ++i) {
    sSinLut[i] = sinf((TWO_PI_F * (float)i) / (float)SIN_LUT_SIZE);
  }
  sSinLutReady = true;
}

static inline float fastSin(float angle) {
  float idxF = angle * SIN_LUT_SCALE;
  int idx = (int)idxF;
  if (idxF < 0.0f && idxF != (float)idx) {
    idx -= 1;
  }
  float frac = idxF - (float)idx;
  int i0 = idx & SIN_LUT_MASK;
  int i1 = (i0 + 1) & SIN_LUT_MASK;
  return sSinLut[i0] + (sSinLut[i1] - sSinLut[i0]) * frac;
}

static bool ensureKaleiLut(int x0, int y0, int w, int h) {
  if (w != KALEI_CACHE_W || h != KALEI_CACHE_H) return false;
  if (sKaleiLutReady && x0 == sKaleiLutX0 && y0 == sKaleiLutY0) return true;

  ensureSinLut();
  float radiusX = (float)(w - 6) * 0.5f;
  float radiusY = (float)(h - 6) * 0.5f;
  float cx = (float)(x0 + w / 2);
  float cy = (float)(y0 + h / 2);
  int idx = 0;
  for (int y = 0; y < h; ++y) {
    float dy = ((float)(y0 + y) - cy) / radiusY;
    for (int x = 0; x < w; ++x) {
      float dx = ((float)(x0 + x) - cx) / radiusX;
      float r = sqrtf(dx * dx + dy * dy);
      if (r > KALEI_R_MAX) r = KALEI_R_MAX;

      float ang = atan2f(dy, dx);
      if (ang < 0.0f) ang += TWO_PI_F;
      int aIdx = (int)lroundf(ang * SIN_LUT_SCALE);
      aIdx &= SIN_LUT_MASK;

      uint32_t rScaled = (uint32_t)lroundf(r * KALEI_R_SCALE);
      if (rScaled > 65535U) rScaled = 65535U;
      sKaleiAngleIdx[idx] = (uint16_t)aIdx;
      sKaleiRNorm[idx] = (uint16_t)rScaled;
      idx++;
    }
  }
  sKaleiLutReady = true;
  sKaleiLutX0 = x0;
  sKaleiLutY0 = y0;
  return true;
}

static uint16_t seedOutlineColor(uint32_t seed) {
  if (seed == 0) {
    return rgbTo565(HUD_RUBY_R, HUD_RUBY_G, HUD_RUBY_B);
  }
  uint8_t s0 = (uint8_t)(seed & 0xFF);
  uint8_t s1 = (uint8_t)((seed >> 8) & 0xFF);
  float hue = ((float)(s0 ^ s1) / 255.0f) * (2.0f * PI);
  float rF = 0.5f + 0.5f * sinf(hue);
  float gF = 0.5f + 0.5f * sinf(hue + 2.094f);
  float bF = 0.5f + 0.5f * sinf(hue + 4.188f);
  uint8_t r = (uint8_t)roundf(255.0f * rF);
  uint8_t g = (uint8_t)roundf(255.0f * gF);
  uint8_t b = (uint8_t)roundf(255.0f * bF);
  scaleColor(r, g, b, (float)HUD_MAX_BR / 255.0f);
  return rgbTo565(r, g, b);
}

static void applySoftShadow(GFXcanvas16 &gfx, int x, int y, int w, int h,
                            int margin, float maxDarken, float maxBoost) {
  if (w <= 0 || h <= 0 || margin <= 0) return;
  if (maxDarken <= 0.0f && maxBoost <= 0.0f) return;
  int x0 = max(0, x - margin);
  int y0 = max(0, y - margin);
  int x1 = min((int)gfx.width() - 1, x + w - 1 + margin);
  int y1 = min((int)gfx.height() - 1, y + h - 1 + margin);
  if (x0 > x1 || y0 > y1) return;

  float invMargin = 1.0f / (float)margin;
  uint16_t *buf = gfx.getBuffer();
  int bufW = gfx.width();

  for (int yy = y0; yy <= y1; ++yy) {
    int dy = 0;
    if (yy < y) dy = y - yy;
    else if (yy > (y + h - 1)) dy = yy - (y + h - 1);
    for (int xx = x0; xx <= x1; ++xx) {
      int dx = 0;
      if (xx < x) dx = x - xx;
      else if (xx > (x + w - 1)) dx = xx - (x + w - 1);
      float dist = sqrtf((float)(dx * dx + dy * dy));
      float t = clampf(dist * invMargin, 0.0f, 1.0f);
      float fall = 1.0f - t;
      float darken = maxDarken * (fall * fall);
      float edge = clampf((t - 0.55f) / 0.45f, 0.0f, 1.0f);
      edge = edge * edge * (3.0f - 2.0f * edge);
      float boost = maxBoost * edge;
      if (darken <= 0.001f && boost <= 0.001f) continue;
      float jitter = (((xx + yy) & 1) ? 0.003f : -0.003f);
      float scale = clampf(1.0f - darken + boost + jitter, 0.70f, 1.08f);

      uint16_t c = buf[yy * bufW + xx];
      uint16_t r = (c >> 11) & 0x1F;
      uint16_t g = (c >> 5) & 0x3F;
      uint16_t b = c & 0x1F;
      r = (uint16_t)roundf((float)r * scale);
      g = (uint16_t)roundf((float)g * scale);
      b = (uint16_t)roundf((float)b * scale);
      buf[yy * bufW + xx] = (r << 11) | (g << 5) | b;
    }
  }
}

static void blendRgb(uint8_t ar, uint8_t ag, uint8_t ab,
                     uint8_t br, uint8_t bg, uint8_t bb,
                     float t,
                     uint8_t &outR, uint8_t &outG, uint8_t &outB) {
  outR = lerpU8(ar, br, t);
  outG = lerpU8(ag, bg, t);
  outB = lerpU8(ab, bb, t);
}

static void fillBandGradient(GFXcanvas16 &gfx, int x0, int y0, int w, int h,
                             uint8_t r, uint8_t g, uint8_t b) {
  if (w <= 0 || h <= 0) return;
  for (int y = 0; y < h; ++y) {
    float t = (h > 1) ? ((float)y / (float)(h - 1)) : 0.0f; // 0 (top) .. 1 (bottom)
    // "Glass": jaśniej u góry + wąski połysk w górnej 1/3
    float shade = 0.62f + 0.38f * powf(1.0f - t, 0.45f);
    float band  = 1.0f - fabsf((t - 0.18f) / 0.18f); // trójkąt 0..1..0
    if (band < 0.0f) band = 0.0f;
    shade += 0.12f * band;
    shade = clampf(shade, 0.0f, 1.0f);
    uint8_t rr = (uint8_t)roundf(r * shade);
    uint8_t gg = (uint8_t)roundf(g * shade);
    uint8_t bb = (uint8_t)roundf(b * shade);
    gfx.drawFastHLine(x0, y0 + y, w, rgbTo565(rr, gg, bb));
  }
}

struct KaleidoState {
  bool active = false;
  uint32_t seedBase = 0;
  float phase = 0.0f;
  float phaseFlow = 0.0f;
  float phaseColor = 0.0f;
  uint32_t lastUpdateMs = 0;
  float axE = 0.0f;
  float ayE = 0.0f;
  float azE = 0.0f;
  float gyroE = 0.0f;
  float gxE = 0.0f;
  float gyE = 0.0f;
  float gzE = 0.0f;
  float gyroSignedE = 0.0f;
  float axPrevE = 0.0f;
  float ayPrevE = 0.0f;
  float azPrevE = 0.0f;
  float accDeltaE = 0.0f;
  uint32_t lastMotionMs = 0;
  bool seedHoldValid = false;
  float motAE = 0.5f;
  float motBE = 0.5f;
  float motCE = 0.5f;
  float zoomE = 0.0f;
  float edgeDarkE = 0.0f;
  float driftE = 0.0f;
  uint32_t driftState = 0;
};

static KaleidoState sKaleido;

static inline uint32_t mixSeed(uint32_t seed, uint32_t v) {
  seed ^= v + 0x9e3779b9U + (seed << 6) + (seed >> 2);
  return seed;
}

static inline uint32_t seedFromFloat(float v, float scale) {
  if (!isfinite(v)) return 0U;
  int32_t iv = (int32_t)roundf(v * scale);
  return (uint32_t)iv;
}

static uint32_t buildKaleidoSeed(int sessionsDone, float lastSessionDuration_s,
                                 float lastSessionEnergy_J, char finishCode) {
  uint32_t seed = 0xA5C3E2F1U;
  uint32_t s = (sessionsDone >= 0) ? (uint32_t)sessionsDone : 0U;
  uint32_t dur = isfinite(lastSessionDuration_s) ? (uint32_t)roundf(lastSessionDuration_s * 10.0f) : 0U;
  uint32_t en = isfinite(lastSessionEnergy_J) ? (uint32_t)roundf(lastSessionEnergy_J) : 0U;
  uint32_t fc = (finishCode != 0) ? (uint32_t)finishCode : 0U;
  seed = mixSeed(seed, s);
  seed = mixSeed(seed, dur);
  seed = mixSeed(seed, en);
  seed = mixSeed(seed, fc);
  return seed;
}

static inline uint32_t xorshift32(uint32_t &state) {
  state ^= state << 13;
  state ^= state >> 17;
  state ^= state << 5;
  return state;
}

static inline float rand01(uint32_t &state) {
  return (float)(xorshift32(state) & 0xFFFF) / 65535.0f;
}

static void drawGlassGlint(GFXcanvas16 &gfx, int x0, int y0, int w, int h,
                           uint8_t r, uint8_t g, uint8_t b,
                           float flow, uint32_t nowMs) {
  if (w < 10 || h < 3) return;

  float periodMs = 2600.0f - 1400.0f * flow; // wolniej = bardziej premium
  if (periodMs < 900.0f) periodMs = 900.0f;
  float phase = fmodf((float)nowMs / periodMs, 1.0f);
  float t = 0.5f - 0.5f * cosf(2.0f * PI * phase);

  int glintW = max(10, w / 10);
  if (glintW > w) glintW = w;
  int gx = x0 + (int)((w - glintW) * t);
  int gxMin = x0;
  int gxMax = x0 + w - glintW;
  if (gx < gxMin) gx = gxMin;
  if (gx > gxMax) gx = gxMax;

  int edgeW = max(2, glintW / 5);
  int midW = glintW - 2 * edgeW;
  if (midW < 1) {
    midW = 1;
    edgeW = (glintW - midW) / 2;
  }

  uint8_t midR, midG, midB;
  uint8_t edgeR, edgeG, edgeB;
  blendRgb(r, g, b, 255, 255, 255, 0.55f, midR, midG, midB);
  blendRgb(r, g, b, 255, 255, 255, 0.28f, edgeR, edgeG, edgeB);

  gfx.fillRect(gx, y0, edgeW, h, rgbTo565(edgeR, edgeG, edgeB));
  gfx.fillRect(gx + edgeW, y0, midW, h, rgbTo565(midR, midG, midB));
  gfx.fillRect(gx + edgeW + midW, y0, edgeW, h, rgbTo565(edgeR, edgeG, edgeB));
}

struct RibbonSpark {
  uint32_t startMs = 0;
  uint32_t endMs   = 0;
  int16_t  x       = 0;
  int16_t  y       = 0;
  uint8_t  r       = 1;
};

static void drawPullSparks(GFXcanvas16 &gfx, int x0, int y0, int w, int h,
                           float flow, uint32_t nowMs) {
  static RibbonSpark sparks[4];
  static uint32_t nextSparkMs = 0;

  // Spawn rate zależny od flow (premium: mało, ale żyje)
  if (nextSparkMs == 0 || nowMs >= nextSparkMs) {
    uint32_t basePeriodMs = (uint32_t)roundf(420.0f - 320.0f * flow); // ~2.4..10 Hz
    if (basePeriodMs < 70UL) basePeriodMs = 70UL;
    uint32_t jitter = basePeriodMs / 2UL;
    uint32_t nextMs = basePeriodMs;
    if (jitter > 0) nextMs = basePeriodMs - (jitter / 2UL) + (uint32_t)random(0, jitter + 1);
    nextSparkMs = nowMs + nextMs;

    // znajdź wolny slot
    int slot = 0;
    for (int i = 0; i < (int)(sizeof(sparks) / sizeof(sparks[0])); ++i) {
      if (nowMs >= sparks[i].endMs) { slot = i; break; }
    }

    uint32_t durMs = (uint32_t)roundf(120.0f - 60.0f * flow);
    if (durMs < 45UL) durMs = 45UL;
    if (durMs > 140UL) durMs = 140UL;

    sparks[slot].startMs = nowMs;
    sparks[slot].endMs   = nowMs + durMs;
    sparks[slot].x       = (int16_t)(x0 + (int)random(0, max(1, w)));
    sparks[slot].y       = (int16_t)(y0 + (int)random(0, max(1, h)));
    sparks[slot].r       = (uint8_t)(1 + (uint8_t)random(0, 2)); // 1..2
  }

  // Render sparks (ruby + biały core)
  for (int i = 0; i < (int)(sizeof(sparks) / sizeof(sparks[0])); ++i) {
    const RibbonSpark &s = sparks[i];
    if (nowMs < s.startMs || nowMs >= s.endMs) continue;

    float t = (float)(nowMs - s.startMs) / (float)(s.endMs - s.startMs);
    float wave = sinf(PI * t); // 0..1..0
    float intensity = wave * (0.35f + 0.65f * flow);
    if (intensity < 0.08f) continue; // nie rysuj czarnych "pyłków" na bieli

    uint8_t rubyR = HUD_RUBY_R, rubyG = HUD_RUBY_G, rubyB = HUD_RUBY_B;
    float ringScale = (0.35f + 0.35f * flow) * intensity; // max ~0.7
    scaleColor(rubyR, rubyG, rubyB, ringScale);

    uint8_t core = (uint8_t)roundf(210.0f + 45.0f * intensity); // 210..255
    uint8_t hotR = core, hotG = core, hotB = core;

    int cx = s.x;
    int cy = s.y;
    int rad = (int)s.r;
    for (int dy = -rad; dy <= rad; ++dy) {
      for (int dx = -rad; dx <= rad; ++dx) {
        int man = abs(dx) + abs(dy);
        if (man > rad) continue;
        int px = cx + dx;
        int py = cy + dy;
        if (px < x0 || px >= (x0 + w) || py < y0 || py >= (y0 + h)) continue;
        bool core = (man == 0);
        gfx.drawPixel(px, py, core ? rgbTo565(hotR, hotG, hotB) : rgbTo565(rubyR, rubyG, rubyB));
      }
    }
  }
}

static void drawPullFlowStreaks(GFXcanvas16 &gfx, int x0, int y0, int w, int h,
                                float flow, uint32_t nowMs) {
  if (w < 6 || h < 3) return;
  float f = clampf(flow, 0.0f, 1.0f);
  int streakCount = 1 + (f > 0.35f) + (f > 0.70f);
  int streakW = (f > 0.60f) ? 3 : 2;
  float speed = 0.10f + 0.35f * f; // px/ms
  float span = (float)(w + streakW);
  float base = fmodf(nowMs * speed, span);
  float spacing = (streakCount > 0) ? ((float)w / (float)streakCount) : (float)w;
  float tint = 0.08f + 0.22f * f; // delikatny rubin przy większym flow
  float br = 0.7f + 0.3f * f;
  uint8_t coreR, coreG, coreB;
  blendRgb(255, 255, 255, HUD_RUBY_R, HUD_RUBY_G, HUD_RUBY_B, tint, coreR, coreG, coreB);
  coreR = (uint8_t)roundf(coreR * br);
  coreG = (uint8_t)roundf(coreG * br);
  coreB = (uint8_t)roundf(coreB * br);
  uint8_t edgeR = (uint8_t)roundf(coreR * 0.85f);
  uint8_t edgeG = (uint8_t)roundf(coreG * 0.85f);
  uint8_t edgeB = (uint8_t)roundf(coreB * 0.85f);

  for (int i = 0; i < streakCount; ++i) {
    float pos = fmodf(base + (float)i * spacing, span);
    int x = x0 + (int)pos - streakW;
    for (int dx = 0; dx < streakW; ++dx) {
      int xx = x + dx;
      if (xx < x0 || xx >= (x0 + w)) continue;
      bool isCore = (dx == (streakW / 2));
      uint8_t rr = isCore ? coreR : edgeR;
      uint8_t gg = isCore ? coreG : edgeG;
      uint8_t bb = isCore ? coreB : edgeB;
      gfx.drawFastVLine(xx, y0, h, rgbTo565(rr, gg, bb));
    }
  }
}

static void drawTopRibbon(GFXcanvas16 &gfx, bool pullDetected, float flowNorm,
                          bool inSession, bool inPreheat, NeoPixelMode neoMode,
                          uint32_t pulldogRemainingMs, float preheatProgress,
                          float tempC, float sessionTargetTempC) {
  uint32_t nowMs = millis();
  float flow = isfinite(flowNorm) ? clampf(flowNorm, 0.0f, 1.0f) : 0.0f;
  float baseScale = (float)HUD_MAX_BR / 255.0f;

  const int frame = 2;
  const int x0 = 0;
  const int y0 = TOP_BAND_Y;
  const int w = gfx.width();
  const int h = TOP_BAND_H;
  gfx.fillRect(x0, y0, w, h, C_BG); // czarna ramka zostaje
  int ix = x0 + frame;
  int iy = y0 + frame;
  int iw = w - frame * 2;
  int ih = h - frame * 2;
  if (iw <= 0 || ih <= 0) return;

  // PULL: preheat pozostaje "biały + iskry"; w sesji robimy płynne przejście
  bool pullActive = pullDetected && (inSession || inPreheat);
  bool sessionPull = pullDetected && inSession;
  static float pullWhiteBlend = 0.0f;
  static uint32_t pullBlendLastMs = 0;
  if (!inSession) {
    pullWhiteBlend = 0.0f;
    pullBlendLastMs = nowMs;
  } else {
    uint32_t dtMs = (pullBlendLastMs == 0) ? 0 : (nowMs - pullBlendLastMs);
    pullBlendLastMs = nowMs;
    constexpr uint32_t PULL_FADE_IN_MS = 150;
    constexpr uint32_t PULL_FADE_OUT_MS = 500;
    if (sessionPull) {
      float step = (PULL_FADE_IN_MS > 0) ? ((float)dtMs / (float)PULL_FADE_IN_MS) : 1.0f;
      pullWhiteBlend = clampf(pullWhiteBlend + step, 0.0f, 1.0f);
    } else {
      float step = (PULL_FADE_OUT_MS > 0) ? ((float)dtMs / (float)PULL_FADE_OUT_MS) : 1.0f;
      pullWhiteBlend = clampf(pullWhiteBlend - step, 0.0f, 1.0f);
    }
  }

  if (pullActive && inPreheat) {
    fillBandGradient(gfx, ix, iy, iw, ih, 240, 240, 240);
    drawGlassGlint(gfx, ix, iy, iw, ih, 240, 240, 240, flow, nowMs);
    drawPullFlowStreaks(gfx, ix, iy, iw, ih, flow, nowMs);
    return;
  }

  // Reset filtrów po wyjściu ze stanów
  static float preheatProgEma = NAN;
  static float readyEma = NAN;
  if (!inPreheat) preheatProgEma = NAN;
  if (!inSession) readyEma = NAN;

  if (inPreheat) {
    // PREHEAT + SOAK: progress bar (ognisty/rubinowy)
    float p = isfinite(preheatProgress) ? clampf(preheatProgress, 0.0f, 1.0f) : 0.0f;
    if (!isfinite(preheatProgEma)) {
      preheatProgEma = p;
    } else {
      preheatProgEma += 0.22f * (p - preheatProgEma);
    }
    p = clampf(preheatProgEma, 0.0f, 1.0f);

    int fillW = (int)roundf((float)iw * p);
    if (fillW < 0) fillW = 0;
    if (fillW > iw) fillW = iw;

    uint8_t fillR = HUD_RUBY_R, fillG = HUD_RUBY_G, fillB = HUD_RUBY_B;
    uint8_t emberR = 255, emberG = 60, emberB = 0;
    float hotT = powf(p, 1.4f);
    blendRgb(fillR, fillG, fillB, emberR, emberG, emberB, 0.35f * hotT, fillR, fillG, fillB);
    scaleColor(fillR, fillG, fillB, baseScale);

    uint8_t bgR = fillR, bgG = fillG, bgB = fillB;
    scaleColor(bgR, bgG, bgB, 0.16f);
    fillBandGradient(gfx, ix, iy, iw, ih, bgR, bgG, bgB);

    if (fillW > 0) {
      fillBandGradient(gfx, ix, iy, fillW, ih, fillR, fillG, fillB);
      // gorąca krawędź (leading edge)
      int hw = min(10, fillW);
      int hx = ix + fillW - hw;
      if (hw > 0) {
        uint8_t edgeR = 255, edgeG = 140, edgeB = 20;
        scaleColor(edgeR, edgeG, edgeB, baseScale * 0.95f);
        fillBandGradient(gfx, hx, iy, hw, ih, edgeR, edgeG, edgeB);
      }
      drawGlassGlint(gfx, ix, iy, fillW, ih, fillR, fillG, fillB, flow, nowMs);
    }
    return;
  }

  // SESSION: pulldog progress (maleje) + kolor = dochodzenie do temp (NeoPixel green -> rubin)
  float frac = (pulldogRemainingMs > 0)
                   ? ((float)pulldogRemainingMs / (float)PULLDOG_DURATION_MS)
                   : 0.0f;
  frac = clampf(frac, 0.0f, 1.0f);
  int fillW = (int)roundf((float)iw * frac);
  if (fillW < 0) fillW = 0;
  if (fillW > iw) fillW = iw;

  // Mapowanie "jak NeoPixel": target-8C => green (dogrzewanie), target-1C => rubin (ready)
  float readyT = NAN; // 0..1 (0=green, 1=ruby)
  if (isfinite(tempC) && isfinite(sessionTargetTempC)) {
    constexpr float READY_MARGIN_LO = 8.0f;
    constexpr float READY_MARGIN_HI = 1.0f;
    float lo = sessionTargetTempC - READY_MARGIN_LO;
    float hi = sessionTargetTempC - READY_MARGIN_HI;
    float denom = hi - lo;
    if (denom < 0.5f) denom = 0.5f;
    readyT = clampf((tempC - lo) / denom, 0.0f, 1.0f);
  } else {
    if (neoMode == NeoPixelMode::SessionGreen) readyT = 0.0f;
    else if (neoMode == NeoPixelMode::SoakToFirstPullRuby) readyT = 1.0f;
    else readyT = 0.5f;
  }
  if (!isfinite(readyEma)) {
    readyEma = readyT;
  } else {
    readyEma += 0.18f * (readyT - readyEma);
  }
  readyT = clampf(readyEma, 0.0f, 1.0f);

  uint8_t greenR = 0, greenG = 255, greenB = 0;
  uint8_t rubyR = HUD_RUBY_R, rubyG = HUD_RUBY_G, rubyB = HUD_RUBY_B;
  uint8_t fillR, fillG, fillB;
  blendRgb(greenR, greenG, greenB, rubyR, rubyG, rubyB, readyT, fillR, fillG, fillB);

  // Ostrzeżenie pulldoga: ostatnie 4 s – delikatnie "podbić" rubin (bez agresji)
  if (pulldogRemainingMs > 0 && pulldogRemainingMs <= 4000UL) {
    constexpr uint32_t PERIOD_MS = 650;
    float phase = fmodf((float)nowMs / (float)PERIOD_MS, 1.0f);
    float wave  = 0.5f * (1.0f + sinf(2.0f * PI * phase)); // 0..1
    float tint  = 0.15f + 0.25f * wave;                    // 0.15..0.40
    blendRgb(fillR, fillG, fillB, rubyR, rubyG, rubyB, tint, fillR, fillG, fillB);
  }

  scaleColor(fillR, fillG, fillB, baseScale);
  if (pullWhiteBlend > 0.0f) {
    blendRgb(fillR, fillG, fillB, 240, 240, 240, pullWhiteBlend, fillR, fillG, fillB);
  }
  uint8_t bgR = fillR, bgG = fillG, bgB = fillB;
  scaleColor(bgR, bgG, bgB, 0.14f);
  fillBandGradient(gfx, ix, iy, iw, ih, bgR, bgG, bgB);

  if (fillW > 0) {
    fillBandGradient(gfx, ix, iy, fillW, ih, fillR, fillG, fillB);
    // subtelna krawędź
    int hw = min(8, fillW);
    int hx = ix + fillW - hw;
    if (hw > 0) {
      uint8_t edgeR, edgeG, edgeB;
      blendRgb(fillR, fillG, fillB, 255, 255, 255, 0.35f, edgeR, edgeG, edgeB);
      fillBandGradient(gfx, hx, iy, hw, ih, edgeR, edgeG, edgeB);
    }
    drawGlassGlint(gfx, ix, iy, fillW, ih, fillR, fillG, fillB, flow, nowMs);
  }
  if (sessionPull) {
    drawPullSparks(gfx, ix, iy, iw, ih, flow, nowMs);
  }
}

// Wspólna funkcja: jeśli charging=true, interpretujemy tempOrTtf jako czas; w przeciwnym razie jako temp
static void drawVoltage(GFXcanvas16 &gfx, float v, float tempOrTtf, bool pull, float pct, bool charging,
                        int leftReservedW) {
  (void)v;
  (void)pct;

  (void)pull;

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
    int16_t xStart = (gfx.width() - (int)totalW) / 2;
    int16_t yBase  = MID_BAND_Y + (MID_BAND_H - hNum) / 2 - y1 - 5;

    gfx.setFont(&FreeSans12pt7b);
    gfx.setCursor(xStart, yBase);
    gfx.print(bufNum);

    gfx.setFont(&FreeSans9pt7b);
    gfx.setCursor(xStart + wNum + labelGap, yBase);
    gfx.print(label);
  } else {
    // Wyświetlanie temperatury jak wcześniej
    float tempC = tempOrTtf;
    char bufNum[12];
    if (isfinite(tempC)) {
      snprintf(bufNum, sizeof(bufNum), "%.0f", tempC);
    } else {
      snprintf(bufNum, sizeof(bufNum), "--");
    }

    const GFXfont *numFont = &FreeSans18pt7b;
    gfx.setFont(numFont);
    int16_t x1, y1;
    uint16_t wNum, hNum;
    gfx.getTextBounds(bufNum, 0, 0, &x1, &y1, &wNum, &hNum);

    const int gapSpace = 4;
    const int degR = 3;
    const int degDia = (degR * 2) + 1;
    const int degGap = 2;
    const GFXfont *cFont = &FreeSans12pt7b;
    int16_t cX1, cY1;
    uint16_t cW, cH;
    gfx.setFont(cFont);
    gfx.setTextSize(1);
    gfx.getTextBounds("C", 0, 0, &cX1, &cY1, &cW, &cH);
    uint16_t unitW = (uint16_t)(degDia + degGap + cW);
    uint16_t totalW = wNum + gapSpace + unitW;
    int availWFull = gfx.width() - (2 * CONTENT_PAD);
    if (totalW > availWFull) {
      numFont = &FreeSans12pt7b;
      gfx.setFont(numFont);
      gfx.getTextBounds(bufNum, 0, 0, &x1, &y1, &wNum, &hNum);
      unitW = (uint16_t)(degDia + degGap + cW);
      totalW = wNum + gapSpace + unitW;
    }

    int availW = gfx.width() - leftReservedW;
    if (availW < (int)totalW) {
      leftReservedW = 0;
      availW = gfx.width();
    }
    int16_t xStart = leftReservedW + (availW - (int)totalW) / 2;
    if (leftReservedW > 0) {
      const int tempBias = 18;
      xStart -= tempBias;
      int minX = leftReservedW + 2;
      if (xStart < minX) xStart = minX;
    }
    int16_t yBase  = MID_BAND_Y + (MID_BAND_H - hNum) / 2 - y1;

    int16_t numLeft = xStart + x1;
    int16_t numTop = yBase + y1;
    int16_t numRight = numLeft + (int16_t)wNum;
    int16_t numBottom = numTop + (int16_t)hNum;

    // Sufiks: symbol stopni + "C" z czcionki.
    int16_t xDeg = numRight + gapSpace;
    int16_t xC = xDeg + degDia + degGap - cX1 + 1;
    int16_t degCenterY = numTop + degR + 1;
    int16_t degTop = degCenterY - degR;
    int16_t degBottom = degCenterY + degR;
    int16_t yC = numBottom - (cY1 + (int16_t)cH - 1) - 1;
    int16_t cTop = yC + cY1;
    int16_t cBottom = cTop + (int16_t)cH - 1;
    int16_t cLeft = xC + cX1;
    int16_t cRight = cLeft + (int16_t)cW;
    int16_t groupLeft = min(numLeft, min(xDeg, cLeft));
    int16_t groupRight = max(numRight, max((int16_t)(xDeg + degDia), cRight));
    int16_t groupTop = min(numTop, min(cTop, degTop));
    int16_t groupBottom = max(numBottom, max(cBottom, degBottom));
    int shadowW = groupRight - groupLeft;
    int shadowH = groupBottom - groupTop;
    applySoftShadow(gfx, groupLeft, groupTop, shadowW, shadowH, 14, 0.42f, 0.08f);

    uint16_t outline = seedOutlineColor(sKaleido.seedBase);
    gfx.setFont(numFont);
    gfx.setTextColor(outline, C_BG);
    gfx.setCursor(xStart - 1, yBase);
    gfx.print(bufNum);
    gfx.setCursor(xStart + 1, yBase);
    gfx.print(bufNum);
    gfx.setCursor(xStart, yBase - 1);
    gfx.print(bufNum);
    gfx.setCursor(xStart, yBase + 1);
    gfx.print(bufNum);

    gfx.setTextColor(C_TXT, C_BG);
    gfx.setCursor(xStart, yBase);
    gfx.print(bufNum);

    gfx.drawCircle(xDeg + degR + 1, degCenterY, degR, C_TXT);
    gfx.setFont(cFont);
    gfx.setTextSize(1);
    gfx.setTextColor(C_TXT);
    gfx.setCursor(xC, yC);
    gfx.print("C");
    gfx.setTextColor(C_TXT, C_BG);
    gfx.setFont(numFont);
  }
}

static int drawIdleKaleidoscope(GFXcanvas16 &gfx,
                                float accX, float accY, float accZ,
                                float gyroX, float gyroY, float gyroZ,
                                uint32_t nowMs, int sessionsDone,
                                float lastSessionDuration_s, float lastSessionEnergy_J,
                                char finishCode, bool animate) {
  const int frameInset = KALEI_FRAME_INSET;
  const int bandTop = TOP_BAND_Y + TOP_BAND_H;
  const int bandBottom = BOTTOM_BAND_Y - 1;
  int x0 = frameInset;
  int w = (int)gfx.width() - (2 * frameInset);
  int y0 = bandTop + frameInset;
  int h = bandBottom - frameInset - y0 + 1;
  if (w <= 0 || h <= 0) return 0;
  int leftReservedW = x0 + w + KALEI_GAP;

  uint32_t seedBase = buildKaleidoSeed(sessionsDone, lastSessionDuration_s, lastSessionEnergy_J, finishCode);
  if (!animate && sKaleiCacheValid && sKaleiCacheSeed == seedBase &&
      x0 == KALEI_CACHE_X0 && y0 == KALEI_CACHE_Y0 &&
      w == KALEI_CACHE_W && h == KALEI_CACHE_H) {
    gfx.drawRGBBitmap(x0, y0, sKaleiCache.getBuffer(), w, h);
    gfx.drawRoundRect(x0 - 1, y0 - 1, w + 2, h + 2, 2, C_FRM);
    return leftReservedW;
  }
  bool reset = (!sKaleido.active || sKaleido.seedBase != seedBase);
  float dt = 0.0f;
  if (!reset && sKaleido.lastUpdateMs != 0 && nowMs >= sKaleido.lastUpdateMs) {
    dt = (float)(nowMs - sKaleido.lastUpdateMs) * 0.001f;
    if (dt > 0.08f) dt = 0.08f;
  }
  if (reset) {
    sKaleido.active = true;
    sKaleido.seedBase = seedBase;
    sKaleido.phase = 0.0f;
    sKaleido.phaseFlow = 0.0f;
    sKaleido.phaseColor = 0.0f;
    sKaleido.seedHoldValid = false;
    sKaleido.lastMotionMs = nowMs;
    sKaleido.zoomE = 0.0f;
    sKaleido.edgeDarkE = 0.0f;
    sKaleido.driftState = seedBase ^ 0xA53C9B4DU;
    sKaleido.driftE = 0.0f;
  }
  sKaleido.lastUpdateMs = nowMs;

  float ax = isfinite(accX) ? accX : (reset ? 0.0f : sKaleido.axE);
  float ay = isfinite(accY) ? accY : (reset ? 0.0f : sKaleido.ayE);
  float az = isfinite(accZ) ? accZ : (reset ? 0.0f : sKaleido.azE);
  float gx = isfinite(gyroX) ? gyroX : (reset ? 0.0f : sKaleido.gxE);
  float gy = isfinite(gyroY) ? gyroY : (reset ? 0.0f : sKaleido.gyE);
  float gz = isfinite(gyroZ) ? gyroZ : (reset ? 0.0f : sKaleido.gzE);
  float gyroMag = sqrtf(gx * gx + gy * gy + gz * gz);
  const float ALPHA = 0.32f;
  if (reset) {
    sKaleido.axE = ax;
    sKaleido.ayE = ay;
    sKaleido.azE = az;
    sKaleido.gyroE = gyroMag;
    sKaleido.gxE = gx;
    sKaleido.gyE = gy;
    sKaleido.gzE = gz;
    sKaleido.axPrevE = ax;
    sKaleido.ayPrevE = ay;
    sKaleido.azPrevE = az;
    sKaleido.accDeltaE = 0.0f;
  } else if (animate) {
    sKaleido.axE += ALPHA * (ax - sKaleido.axE);
    sKaleido.ayE += ALPHA * (ay - sKaleido.ayE);
    sKaleido.azE += ALPHA * (az - sKaleido.azE);
    sKaleido.gyroE += ALPHA * (gyroMag - sKaleido.gyroE);
    sKaleido.gxE += ALPHA * (gx - sKaleido.gxE);
    sKaleido.gyE += ALPHA * (gy - sKaleido.gyE);
    sKaleido.gzE += ALPHA * (gz - sKaleido.gzE);
  }
  ax = sKaleido.axE;
  ay = sKaleido.ayE;
  az = sKaleido.azE;
  gx = sKaleido.gxE;
  gy = sKaleido.gyE;
  gz = sKaleido.gzE;
  gyroMag = sKaleido.gyroE;
  float accDeltaRaw = 0.0f;
  if (animate) {
    accDeltaRaw = fabsf(ax - sKaleido.axPrevE);
    float accDeltaY = fabsf(ay - sKaleido.ayPrevE);
    float accDeltaZ = fabsf(az - sKaleido.azPrevE);
    if (accDeltaY > accDeltaRaw) accDeltaRaw = accDeltaY;
    if (accDeltaZ > accDeltaRaw) accDeltaRaw = accDeltaZ;
    sKaleido.axPrevE = ax;
    sKaleido.ayPrevE = ay;
    sKaleido.azPrevE = az;
    const float ALPHA_DELTA = 0.22f;
    if (reset) {
      sKaleido.accDeltaE = accDeltaRaw;
    } else {
      sKaleido.accDeltaE += ALPHA_DELTA * (accDeltaRaw - sKaleido.accDeltaE);
    }
  } else {
    sKaleido.axPrevE = ax;
    sKaleido.ayPrevE = ay;
    sKaleido.azPrevE = az;
    sKaleido.accDeltaE = 0.0f;
  }
  float accDelta = sKaleido.accDeltaE;

  const float GYRO_STILL_DPS = 3.8f;
  const float ACC_DELTA_STILL_G = 0.011f;
  bool moving = false;
  if (animate) {
    moving = (gyroMag > GYRO_STILL_DPS) || (accDelta > ACC_DELTA_STILL_G);
    if (moving) {
      sKaleido.lastMotionMs = nowMs;
    }
  }
  bool still = (!animate) || (nowMs - sKaleido.lastMotionMs) > 100UL;
  if (still) {
    dt = 0.0f;
  }
  float accTilt = (fabsf(ax) + fabsf(az)) * 0.5f;

  float motionN = clampf((gyroMag + accTilt * 125.0f) / 165.0f, 0.0f, 1.0f);
  motionN = motionN * (0.90f + 0.10f * motionN);
  float zoomTarget = (animate && !still) ? (KALEI_ZOOM_MAX * motionN) : 0.0f;
  float edgeDarkTarget = (animate && !still) ? (KALEI_EDGE_DARK_MAX * motionN) : 0.0f;
  float zoomAlpha = 0.05f + 0.10f * motionN;
  float edgeAlpha = 0.04f + 0.08f * motionN;
  sKaleido.zoomE += zoomAlpha * (zoomTarget - sKaleido.zoomE);
  sKaleido.edgeDarkE += edgeAlpha * (edgeDarkTarget - sKaleido.edgeDarkE);
  if (sKaleido.zoomE < 0.0f) sKaleido.zoomE = 0.0f;
  if (sKaleido.zoomE > KALEI_ZOOM_MAX) sKaleido.zoomE = KALEI_ZOOM_MAX;
  if (sKaleido.edgeDarkE < 0.0f) sKaleido.edgeDarkE = 0.0f;
  if (sKaleido.edgeDarkE > KALEI_EDGE_DARK_MAX) sKaleido.edgeDarkE = KALEI_EDGE_DARK_MAX;
  const float DEG2RAD = (float)(PI / 180.0f);
  float gyroRad = gyroMag * DEG2RAD;
  float gyroSigned = sKaleido.gzE;
  float absG = fabsf(gyroSigned);
  float absX = fabsf(sKaleido.gxE);
  float absY = fabsf(sKaleido.gyE);
  if (absX > absG) { gyroSigned = sKaleido.gxE; absG = absX; }
  if (absY > absG) { gyroSigned = sKaleido.gyE; }
  if (reset) {
    sKaleido.gyroSignedE = gyroSigned;
  } else if (animate) {
    float gAlpha = 0.10f + 0.20f * motionN;
    sKaleido.gyroSignedE += gAlpha * (gyroSigned - sKaleido.gyroSignedE);
  }
  gyroSigned = sKaleido.gyroSignedE;
  float rotVel = gyroSigned * DEG2RAD;
  float flowVel = gyroRad * 0.55f + accDelta * 1.6f;
  float colorVel = gyroRad * 0.28f + accDelta * 1.0f;
  if (animate && dt > 0.0f) {
    sKaleido.driftState = xorshift32(sKaleido.driftState);
    float n = ((float)(sKaleido.driftState & 0xFFFF) / 65535.0f) - 0.5f;
    float driftSpeed = (0.00012f + 0.00030f * motionN);
    sKaleido.driftE += n * driftSpeed;
  }
  sKaleido.driftE *= 0.9985f;
  if (sKaleido.driftE > 0.25f) sKaleido.driftE = 0.25f;
  if (sKaleido.driftE < -0.25f) sKaleido.driftE = -0.25f;
  sKaleido.phase += rotVel * dt;
  sKaleido.phaseFlow += flowVel * dt;
  sKaleido.phaseColor += colorVel * dt;
  if (sKaleido.phase > TWO_PI_F || sKaleido.phase < -TWO_PI_F) {
    sKaleido.phase = fmodf(sKaleido.phase, TWO_PI_F);
  }
  if (sKaleido.phaseFlow > TWO_PI_F || sKaleido.phaseFlow < -TWO_PI_F) {
    sKaleido.phaseFlow = fmodf(sKaleido.phaseFlow, TWO_PI_F);
  }
  if (sKaleido.phaseColor > TWO_PI_F || sKaleido.phaseColor < -TWO_PI_F) {
    sKaleido.phaseColor = fmodf(sKaleido.phaseColor, TWO_PI_F);
  }
  float tRot = sKaleido.phase;
  float tFlow = sKaleido.phaseFlow + sKaleido.driftE;
  float tColor = sKaleido.phaseColor + sKaleido.driftE * 0.6f;

  uint32_t seedStatic = seedBase;
  float seedA = (float)((seedStatic >> 0) & 0xFF) / 255.0f;
  float seedB = (float)((seedStatic >> 8) & 0xFF) / 255.0f;
  float seedC = (float)((seedStatic >> 16) & 0xFF) / 255.0f;
  float seedD = (float)((seedStatic >> 24) & 0xFF) / 255.0f;
  if (reset || !sKaleido.seedHoldValid) {
    sKaleido.motAE = seedA;
    sKaleido.motBE = seedB;
    sKaleido.motCE = seedC;
    sKaleido.seedHoldValid = true;
  } else if (animate && !still) {
    float axN = clampf(ax, -0.6f, 0.6f) * 0.5f + 0.5f;
    float ayN = clampf(ay, -0.6f, 0.6f) * 0.5f + 0.5f;
    float gzN = clampf(gyroSigned / 120.0f, -1.0f, 1.0f) * 0.5f + 0.5f;
    float waveA = 0.5f + 0.5f * sinf(tFlow * 0.35f + seedA * TWO_PI_F);
    float waveB = 0.5f + 0.5f * sinf(tFlow * 0.42f + seedB * TWO_PI_F);
    float waveC = 0.5f + 0.5f * sinf(tFlow * 0.28f + seedC * TWO_PI_F);
    float motTargetA = clampf(0.55f * seedA + 0.35f * axN + 0.10f * waveA, 0.0f, 1.0f);
    float motTargetB = clampf(0.55f * seedB + 0.35f * ayN + 0.10f * waveB, 0.0f, 1.0f);
    float motTargetC = clampf(0.55f * seedC + 0.35f * gzN + 0.10f * waveC, 0.0f, 1.0f);
    float motAlpha = 0.04f + 0.10f * motionN;
    sKaleido.motAE += motAlpha * (motTargetA - sKaleido.motAE);
    sKaleido.motBE += motAlpha * (motTargetB - sKaleido.motBE);
    sKaleido.motCE += motAlpha * (motTargetC - sKaleido.motCE);
  }
  float motA = sKaleido.motAE;
  float motB = sKaleido.motBE;
  float motC = sKaleido.motCE;

  float radiusX = (float)(w - 6) * 0.5f;
  float radiusY = (float)(h - 6) * 0.5f;

  float cx = (float)(x0 + w / 2);
  float cy = (float)(y0 + h / 2);
  float offX = clampf(ax, -0.6f, 0.6f) * 2.4f;
  float offY = clampf(az, -0.6f, 0.6f) * 2.4f;
  float offUx = (radiusX > 0.0001f) ? (offX / radiusX) : 0.0f;
  float offUy = (radiusY > 0.0001f) ? (offY / radiusY) : 0.0f;
  float cxShifted = cx + offX;
  float cyShifted = cy + offY;
  bool useLut = ensureKaleiLut(x0, y0, w, h);
  float motion = clampf(accTilt + (gyroMag / 300.0f), 0.0f, 1.0f);
  float pulse = 0.65f + 0.35f * sinf(tFlow * 1.2f + accTilt * 1.7f);
  float baseScale = (float)HUD_MAX_BR / 255.0f;
  float brScale = baseScale * (0.60f + 0.40f * motion) * (0.85f + 0.15f * pulse);
  if (animate) {
    brScale *= KALEI_IDLE_BRIGHT_BOOST;
  }
  float zoom = sKaleido.zoomE;
  float edgeDark = sKaleido.edgeDarkE;
  float tiltFactor = 1.0f;
  float tiltX = clampf(clampf(ax, -0.6f, 0.6f) * KALEI_TILT_RESP,
                       -KALEI_TILT_LIMIT, KALEI_TILT_LIMIT) * tiltFactor;
  float tiltY = clampf(clampf(az, -0.6f, 0.6f) * KALEI_TILT_RESP + KALEI_TILT_BASE,
                       -KALEI_TILT_LIMIT, KALEI_TILT_LIMIT) * tiltFactor;
  float shear = clampf(tiltX * 0.6f, -KALEI_SHEAR_MAX, KALEI_SHEAR_MAX);
  float lightDirX = KALEI_LIGHT_DIR_X;
  float lightDirY = KALEI_LIGHT_DIR_Y;
  float lightLen = sqrtf(lightDirX * lightDirX + lightDirY * lightDirY);
  if (lightLen > 0.001f) {
    lightDirX /= lightLen;
    lightDirY /= lightLen;
  }
  float uvScale = 0.70f - 0.08f * zoom;
  if (uvScale < 0.58f) uvScale = 0.58f;
  float uvInvBase = (uvScale > 0.0001f) ? (1.0f / uvScale) : 0.0f;

  const int segments = KALEI_SEGMENTS;
  const float kTwoPi = 2.0f * PI;
  float segAngle = kTwoPi / (float)segments;
  float hueShift = seedD * kTwoPi;
  tRot *= (0.60f + 0.55f * seedA);
  tFlow *= (0.90f + 0.50f * seedB);
  tColor *= (0.35f + 0.25f * seedC);

  float freq1 = 1.8f + 2.2f * seedA;
  float freq2 = 1.6f + 2.0f * seedB;
  float freq3 = 2.0f + 2.6f * seedC;
  float warpAmp = 0.025f + 0.035f * motionN;
  warpAmp += (motB - 0.5f) * 0.006f;
  if (warpAmp < 0.015f) warpAmp = 0.015f;
  float rotOffset = (motA - 0.5f) * (segAngle * 0.10f);

  uint16_t *buf = gfx.getBuffer();
  int stride = gfx.width();
  int bufH = gfx.height();
  bool direct = (buf != nullptr && x0 >= 0 && y0 >= 0 &&
                 (x0 + w) <= stride && (y0 + h) <= bufH);

  if (useLut) {
    const int segSpan = SIN_LUT_SIZE / segments;
    const int tRotIdx = (int)lroundf(tRot * SIN_LUT_SCALE);
    const int rotOffsetIdx = (int)lroundf(rotOffset * SIN_LUT_SCALE);
    if (direct) {
      int idx = 0;
      for (int y = 0; y < h; ++y) {
        uint16_t *row = buf + (y0 + y) * stride + x0;
        for (int x = 0; x < w; ++x, ++idx) {
          float r = (float)sKaleiRNorm[idx] * KALEI_R_INV;
          float rUse = r * (1.0f - zoom);
          if (rUse > KALEI_R_MAX) rUse = KALEI_R_MAX;
          int angIdx = (int)sKaleiAngleIdx[idx] + tRotIdx + rotOffsetIdx;
          angIdx &= SIN_LUT_MASK;
          int seg = (angIdx * segments) / SIN_LUT_SIZE;
          int localIdx = angIdx - seg * segSpan;
          if (seg & 1) {
            localIdx = segSpan - localIdx;
          }
          int aIdx = localIdx & SIN_LUT_MASK;

          float u = rUse * sSinLut[(aIdx + SIN_LUT_QUARTER) & SIN_LUT_MASK] - offUx;
          float v = rUse * sSinLut[aIdx] - offUy;
          u *= uvScale;
          v *= uvScale;
          float warp = warpAmp * fastSin((u * 4.0f + v * 3.0f) * PI + tFlow + seedC * kTwoPi);
          u += warp;
          v -= warp * (0.55f + 0.35f * seedB);
          float persp = 1.0f + tiltY * v;
          if (persp < 0.70f) persp = 0.70f;
          float uTilt = u * (1.0f + tiltX * v);
          float vTilt = v * persp;
          u = uTilt + shear * vTilt;
          v = vTilt;

          float cellX = triWave(u * freq1 + seedA * 1.7f + motC * 0.4f);
          float cellY = triWave(v * freq2 + seedB * 1.7f);
          float cell = cellX * cellY;
          float shard = triWave((u - v) * freq3 + tFlow + seedC * 2.4f);
          float mix = 0.65f * cell + 0.35f * shard;
          mix = clampf(mix, 0.0f, 1.0f);
          float sharp = mix * mix * (3.0f - 2.0f * mix);
          float edge = 1.0f - fabsf(sharp * 2.0f - 1.0f);
          float spec = edge * edge * edge * KALEI_SPEC_FACTOR;

          int edgeIdx = localIdx;
          if (edgeIdx > (segSpan - edgeIdx)) edgeIdx = segSpan - edgeIdx;
          float seam = 0.0f;
          float seamN = ((float)edgeIdx / (float)segSpan) / 0.08f;
          if (seamN < 1.0f) seam = (1.0f - seamN) * 0.015f;

          float hue = hueShift + mix * 5.6f + rUse * 2.2f + tColor;
          float rF = 0.5f + 0.5f * fastSin(hue);
          float gF = 0.5f + 0.5f * fastSin(hue + 2.094f);
          float bF = 0.5f + 0.5f * fastSin(hue + 4.188f);
          float radial = 1.0f - clampf(rUse, 0.0f, 1.0f);
          float radialPow = radial * radial;
          float centerFade = clampf((rUse - 0.14f) * 1.6f, 0.0f, 1.0f);
          spec *= centerFade;
          spec *= (0.85f + 0.15f * motionN);
          float mid = 1.0f - fabsf(radial - 0.45f) * 2.0f;
          if (mid < 0.0f) mid = 0.0f;
          float invLen = (rUse > 0.001f) ? (uvInvBase / rUse) : 0.0f;
          float nx = u * invLen;
          float ny = v * invLen;
          float light = KALEI_LIGHT_BASE + KALEI_LIGHT_GAIN * (nx * lightDirX + ny * lightDirY);
          light = clampf(light, 0.65f, 1.35f);
          float vignette = (0.80f + 0.20f * radial);
          float edgeFactor = 1.0f - edgeDark * (1.0f - radial);
          vignette *= edgeFactor;
          float centerDip = 1.0f - KALEI_CENTER_LIFT * radialPow;
          float midLift = 1.0f + (KALEI_CENTER_LIFT * 0.7f) * mid;
          float br = brScale * (0.40f + 0.60f * sharp);
          br *= (0.90f + 0.10f * mix);
          br *= vignette;
          br *= centerDip * midLift;
          br *= (1.0f + spec + seam);
          br *= light;
          br *= KALEI_BRIGHT_BOOST;

          uint8_t rU = (uint8_t)roundf(255.0f * rF);
          uint8_t gU = (uint8_t)roundf(255.0f * gF);
          uint8_t bU = (uint8_t)roundf(255.0f * bF);
          scaleColor(rU, gU, bU, br);
          row[x] = rgbTo565(rU, gU, bU);
        }
      }
    } else {
      int idx = 0;
      for (int y = 0; y < h; ++y) {
        int py = y0 + y;
        for (int x = 0; x < w; ++x, ++idx) {
          float r = (float)sKaleiRNorm[idx] * KALEI_R_INV;
          float rUse = r * (1.0f - zoom);
          if (rUse > KALEI_R_MAX) rUse = KALEI_R_MAX;
          int angIdx = (int)sKaleiAngleIdx[idx] + tRotIdx + rotOffsetIdx;
          angIdx &= SIN_LUT_MASK;
          int seg = (angIdx * segments) / SIN_LUT_SIZE;
          int localIdx = angIdx - seg * segSpan;
          if (seg & 1) {
            localIdx = segSpan - localIdx;
          }
          int aIdx = localIdx & SIN_LUT_MASK;

          float u = rUse * sSinLut[(aIdx + SIN_LUT_QUARTER) & SIN_LUT_MASK] - offUx;
          float v = rUse * sSinLut[aIdx] - offUy;
          u *= uvScale;
          v *= uvScale;
          float warp = warpAmp * fastSin((u * 4.0f + v * 3.0f) * PI + tFlow + seedC * kTwoPi);
          u += warp;
          v -= warp * (0.55f + 0.35f * seedB);
          float persp = 1.0f + tiltY * v;
          if (persp < 0.70f) persp = 0.70f;
          float uTilt = u * (1.0f + tiltX * v);
          float vTilt = v * persp;
          u = uTilt + shear * vTilt;
          v = vTilt;

          float cellX = triWave(u * freq1 + seedA * 1.7f + motC * 0.4f);
          float cellY = triWave(v * freq2 + seedB * 1.7f);
          float cell = cellX * cellY;
          float shard = triWave((u - v) * freq3 + tFlow + seedC * 2.4f);
          float mix = 0.65f * cell + 0.35f * shard;
          mix = clampf(mix, 0.0f, 1.0f);
          float sharp = mix * mix * (3.0f - 2.0f * mix);
          float edge = 1.0f - fabsf(sharp * 2.0f - 1.0f);
          float spec = edge * edge * edge * KALEI_SPEC_FACTOR;

          int edgeIdx = localIdx;
          if (edgeIdx > (segSpan - edgeIdx)) edgeIdx = segSpan - edgeIdx;
          float seam = 0.0f;
          float seamN = ((float)edgeIdx / (float)segSpan) / 0.08f;
          if (seamN < 1.0f) seam = (1.0f - seamN) * 0.015f;

          float hue = hueShift + mix * 5.6f + rUse * 2.2f + tColor;
          float rF = 0.5f + 0.5f * fastSin(hue);
          float gF = 0.5f + 0.5f * fastSin(hue + 2.094f);
          float bF = 0.5f + 0.5f * fastSin(hue + 4.188f);
          float radial = 1.0f - clampf(rUse, 0.0f, 1.0f);
          float radialPow = radial * radial;
          float centerFade = clampf((rUse - 0.14f) * 1.6f, 0.0f, 1.0f);
          spec *= centerFade;
          spec *= (0.85f + 0.15f * motionN);
          float mid = 1.0f - fabsf(radial - 0.45f) * 2.0f;
          if (mid < 0.0f) mid = 0.0f;
          float invLen = (rUse > 0.001f) ? (uvInvBase / rUse) : 0.0f;
          float nx = u * invLen;
          float ny = v * invLen;
          float light = KALEI_LIGHT_BASE + KALEI_LIGHT_GAIN * (nx * lightDirX + ny * lightDirY);
          light = clampf(light, 0.65f, 1.35f);
          float vignette = (0.80f + 0.20f * radial);
          float edgeFactor = 1.0f - edgeDark * (1.0f - radial);
          vignette *= edgeFactor;
          float centerDip = 1.0f - KALEI_CENTER_LIFT * radialPow;
          float midLift = 1.0f + (KALEI_CENTER_LIFT * 0.7f) * mid;
          float br = brScale * (0.40f + 0.60f * sharp);
          br *= (0.90f + 0.10f * mix);
          br *= vignette;
          br *= centerDip * midLift;
          br *= (1.0f + spec + seam);
          br *= light;
          br *= KALEI_BRIGHT_BOOST;

          uint8_t rU = (uint8_t)roundf(255.0f * rF);
          uint8_t gU = (uint8_t)roundf(255.0f * gF);
          uint8_t bU = (uint8_t)roundf(255.0f * bF);
          scaleColor(rU, gU, bU, br);
          gfx.drawPixel(x0 + x, py, rgbTo565(rU, gU, bU));
        }
      }
    }
  } else {
    if (direct) {
      for (int y = 0; y < h; ++y) {
        int py = y0 + y;
        float dy = ((float)py - cyShifted) / radiusY;
        uint16_t *row = buf + (y0 + y) * stride + x0;
        for (int x = 0; x < w; ++x) {
          int px = x0 + x;
          float dx = ((float)px - cxShifted) / radiusX;
          float r = sqrtf(dx * dx + dy * dy);
          if (r > 1.4f) r = 1.4f;
          float rUse = r * (1.0f - zoom);
          if (rUse > 1.4f) rUse = 1.4f;

          float ang = atan2f(dy, dx) + tRot + rotOffset;
          if (ang < 0.0f) ang += kTwoPi;
          if (ang >= kTwoPi) ang -= kTwoPi;
          int seg = (int)(ang / segAngle);
          float a = ang - (float)seg * segAngle;
          if (seg & 1) {
            a = segAngle - a;
          }

          float u = rUse * cosf(a);
          float v = rUse * sinf(a);
          u *= uvScale;
          v *= uvScale;
          float warp = warpAmp * sinf((u * 4.0f + v * 3.0f) * PI + tFlow + seedC * kTwoPi);
          u += warp;
          v -= warp * (0.55f + 0.35f * seedB);
          float persp = 1.0f + tiltY * v;
          if (persp < 0.70f) persp = 0.70f;
          float uTilt = u * (1.0f + tiltX * v);
          float vTilt = v * persp;
          u = uTilt + shear * vTilt;
          v = vTilt;

          float cellX = triWave(u * freq1 + seedA * 1.7f + motC * 0.4f);
          float cellY = triWave(v * freq2 + seedB * 1.7f);
          float cell = cellX * cellY;
          float shard = triWave((u - v) * freq3 + tFlow + seedC * 2.4f);
          float mix = 0.65f * cell + 0.35f * shard;
          mix = clampf(mix, 0.0f, 1.0f);
          float sharp = mix * mix * (3.0f - 2.0f * mix);
          float edge = 1.0f - fabsf(sharp * 2.0f - 1.0f);
          float spec = edge * edge * edge * KALEI_SPEC_FACTOR;

          float edgeAngle = a;
          if (edgeAngle > (segAngle - edgeAngle)) edgeAngle = segAngle - edgeAngle;
          float seam = 0.0f;
          float seamN = edgeAngle / (segAngle * 0.08f);
          if (seamN < 1.0f) seam = (1.0f - seamN) * 0.015f;

          float hue = hueShift + mix * 5.6f + rUse * 2.2f + tColor;
          float rF = 0.5f + 0.5f * sinf(hue);
          float gF = 0.5f + 0.5f * sinf(hue + 2.094f);
          float bF = 0.5f + 0.5f * sinf(hue + 4.188f);
          float radial = 1.0f - clampf(rUse, 0.0f, 1.0f);
          float radialPow = radial * radial;
          float centerFade = clampf((rUse - 0.14f) * 1.6f, 0.0f, 1.0f);
          spec *= centerFade;
          spec *= (0.85f + 0.15f * motionN);
          float mid = 1.0f - fabsf(radial - 0.45f) * 2.0f;
          if (mid < 0.0f) mid = 0.0f;
          float invLen = (rUse > 0.001f) ? (uvInvBase / rUse) : 0.0f;
          float nx = u * invLen;
          float ny = v * invLen;
          float light = KALEI_LIGHT_BASE + KALEI_LIGHT_GAIN * (nx * lightDirX + ny * lightDirY);
          light = clampf(light, 0.65f, 1.35f);
          float vignette = (0.80f + 0.20f * radial);
          float edgeFactor = 1.0f - edgeDark * (1.0f - radial);
          vignette *= edgeFactor;
          float centerDip = 1.0f - KALEI_CENTER_LIFT * radialPow;
          float midLift = 1.0f + (KALEI_CENTER_LIFT * 0.7f) * mid;
          float br = brScale * (0.40f + 0.60f * sharp);
          br *= (0.90f + 0.10f * mix);
          br *= vignette;
          br *= centerDip * midLift;
          br *= (1.0f + spec + seam);
          br *= light;
          br *= KALEI_BRIGHT_BOOST;

          uint8_t rU = (uint8_t)roundf(255.0f * rF);
          uint8_t gU = (uint8_t)roundf(255.0f * gF);
          uint8_t bU = (uint8_t)roundf(255.0f * bF);
          scaleColor(rU, gU, bU, br);
          row[x] = rgbTo565(rU, gU, bU);
        }
      }
    } else {
      for (int y = y0; y < (y0 + h); ++y) {
        float dy = ((float)y - cyShifted) / radiusY;
        for (int x = x0; x < (x0 + w); ++x) {
          float dx = ((float)x - cxShifted) / radiusX;
          float r = sqrtf(dx * dx + dy * dy);
          if (r > 1.4f) r = 1.4f;
          float rUse = r * (1.0f - zoom);
          if (rUse > 1.4f) rUse = 1.4f;

          float ang = atan2f(dy, dx) + tRot + rotOffset;
          if (ang < 0.0f) ang += kTwoPi;
          if (ang >= kTwoPi) ang -= kTwoPi;
          int seg = (int)(ang / segAngle);
          float a = ang - (float)seg * segAngle;
          if (seg & 1) {
            a = segAngle - a;
          }

          float u = rUse * cosf(a);
          float v = rUse * sinf(a);
          u *= uvScale;
          v *= uvScale;
          float warp = warpAmp * sinf((u * 4.0f + v * 3.0f) * PI + tFlow + seedC * kTwoPi);
          u += warp;
          v -= warp * (0.55f + 0.35f * seedB);
          float persp = 1.0f + tiltY * v;
          if (persp < 0.70f) persp = 0.70f;
          float uTilt = u * (1.0f + tiltX * v);
          float vTilt = v * persp;
          u = uTilt + shear * vTilt;
          v = vTilt;

          float cellX = triWave(u * freq1 + seedA * 1.7f + motC * 0.4f);
          float cellY = triWave(v * freq2 + seedB * 1.7f);
          float cell = cellX * cellY;
          float shard = triWave((u - v) * freq3 + tFlow + seedC * 2.4f);
          float mix = 0.65f * cell + 0.35f * shard;
          mix = clampf(mix, 0.0f, 1.0f);
          float sharp = mix * mix * (3.0f - 2.0f * mix);
          float edge = 1.0f - fabsf(sharp * 2.0f - 1.0f);
          float spec = edge * edge * edge * KALEI_SPEC_FACTOR;

          float edgeAngle = a;
          if (edgeAngle > (segAngle - edgeAngle)) edgeAngle = segAngle - edgeAngle;
          float seam = 0.0f;
          float seamN = edgeAngle / (segAngle * 0.08f);
          if (seamN < 1.0f) seam = (1.0f - seamN) * 0.015f;

          float hue = hueShift + mix * 5.6f + rUse * 2.2f + tColor;
          float rF = 0.5f + 0.5f * sinf(hue);
          float gF = 0.5f + 0.5f * sinf(hue + 2.094f);
          float bF = 0.5f + 0.5f * sinf(hue + 4.188f);
          float radial = 1.0f - clampf(rUse, 0.0f, 1.0f);
          float radialPow = radial * radial;
          float centerFade = clampf((rUse - 0.14f) * 1.6f, 0.0f, 1.0f);
          spec *= centerFade;
          spec *= (0.85f + 0.15f * motionN);
          float mid = 1.0f - fabsf(radial - 0.45f) * 2.0f;
          if (mid < 0.0f) mid = 0.0f;
          float invLen = (rUse > 0.001f) ? (uvInvBase / rUse) : 0.0f;
          float nx = u * invLen;
          float ny = v * invLen;
          float light = KALEI_LIGHT_BASE + KALEI_LIGHT_GAIN * (nx * lightDirX + ny * lightDirY);
          light = clampf(light, 0.65f, 1.35f);
          float vignette = (0.80f + 0.20f * radial);
          float edgeFactor = 1.0f - edgeDark * (1.0f - radial);
          vignette *= edgeFactor;
          float centerDip = 1.0f - KALEI_CENTER_LIFT * radialPow;
          float midLift = 1.0f + (KALEI_CENTER_LIFT * 0.7f) * mid;
          float br = brScale * (0.40f + 0.60f * sharp);
          br *= (0.90f + 0.10f * mix);
          br *= vignette;
          br *= centerDip * midLift;
          br *= (1.0f + spec + seam);
          br *= light;
          br *= KALEI_BRIGHT_BOOST;

          uint8_t rU = (uint8_t)roundf(255.0f * rF);
          uint8_t gU = (uint8_t)roundf(255.0f * gF);
          uint8_t bU = (uint8_t)roundf(255.0f * bF);
          scaleColor(rU, gU, bU, br);
          gfx.drawPixel(x, y, rgbTo565(rU, gU, bU));
        }
      }
    }
  }

  gfx.drawRoundRect(x0 - 1, y0 - 1, w + 2, h + 2, 2, C_FRM);
  if (!animate && x0 == KALEI_CACHE_X0 && y0 == KALEI_CACHE_Y0 &&
      w == KALEI_CACHE_W && h == KALEI_CACHE_H) {
    uint16_t *src = gfx.getBuffer();
    uint16_t *dst = sKaleiCache.getBuffer();
    const int srcW = gfx.width();
    for (int y = 0; y < h; ++y) {
      const uint16_t *srcRow = src + (y0 + y) * srcW + x0;
      uint16_t *dstRow = dst + y * w;
      memcpy(dstRow, srcRow, (size_t)w * sizeof(uint16_t));
    }
    sKaleiCacheSeed = seedBase;
    sKaleiCacheValid = true;
  }
  return leftReservedW;
}

static void drawBottom(GFXcanvas16 &gfx, float current_A, float power_W, int32_t t1_sec,
                       bool charging, bool full, float readyTargetPct, float socPct,
                       int sessionsDone, int sessionsLeft, float avgSessionDuration_s, int pullElapsedSec,
                       int idleErrorCode, char idleFinishCode, float ttnsiSec, UsbIndicator usb) {
  gfx.setFont(&FreeSans9pt7b);

  char l1[40];
  bool negDir = false;
  bool valuesValid = isfinite(current_A) && isfinite(power_W);
  if (valuesValid) {
    float dispA = fabsf(current_A);
    float dispW = fabsf(power_W);
    snprintf(l1, sizeof(l1), "A=%.2f  W=%.2f", dispA, dispW);
    // domyślnie kolory po znaku prądu/mocy
    negDir = (current_A < 0.0f) || (power_W < 0.0f);
  } else {
    snprintf(l1, sizeof(l1), "A/W: N/A");
  }
  // Ładowarka zawsze wymusza czerwony (nawet jeśli czujnik odwraca znak)
  if (charging) {
    negDir = true;
  }

  const char *l2Prefix = "SESSION";
  char l2Suffix[20];
  if (sessionsLeft >= 0) {
    snprintf(l2Suffix, sizeof(l2Suffix), "LEFT: %d", sessionsLeft);
  } else {
    snprintf(l2Suffix, sizeof(l2Suffix), "LEFT: N/A");
  }
  char l2Text[40];
  snprintf(l2Text, sizeof(l2Text), "%s %s", l2Prefix, l2Suffix);
  char doneBuf[12] = {0};
  bool showDone = (sessionsDone >= 0);
  if (showDone) {
    snprintf(doneBuf, sizeof(doneBuf), "%d", sessionsDone);
  }
  const bool showSessionBadge = showDone;
  char errText[8] = {0};
  char finishText[8] = {0};
  bool showError = (idleErrorCode > 0);
  bool showFinish = (!showError && idleFinishCode != 0);
  if (showError) {
    snprintf(errText, sizeof(errText), "E%02d", idleErrorCode);
  } else if (showFinish) {
    snprintf(finishText, sizeof(finishText), "F-%c", idleFinishCode);
  }
  char l2Right[16] = {0};
  if (!showError && !showFinish) {
    if (charging && isfinite(ttnsiSec) && ttnsiSec > 0.0f) {
      int totalSec = (int)(ttnsiSec + 0.5f);
      snprintf(l2Right, sizeof(l2Right), "+1 %ds", max(totalSec, 1));
    } else if (pullElapsedSec >= 0) {
      if (pullElapsedSec >= 60) {
        int m = pullElapsedSec / 60;
        int s = pullElapsedSec % 60;
        snprintf(l2Right, sizeof(l2Right), "+%d:%02d", m, s);
      } else {
        snprintf(l2Right, sizeof(l2Right), "+%ds", pullElapsedSec);
      }
    }
  }

  // Wyraźny kolor linii A/W: tło lekko zabarwione + tekst w mocnym kolorze
  uint16_t bgLine = C_BG;
  uint16_t fgLine = C_TXT;
  if (valuesValid) {
    if (negDir) {
      bgLine = 0x0320; // delikatne zielone tło
      fgLine = 0x07E0; // jasny zielony tekst
    } else {
      bgLine = 0x6000; // delikatne czerwone tło
      fgLine = 0xFCA0; // jasny czerwony tekst
    }
  }

  // Oblicz rozmiar tekstu, żeby tło nie wchodziło na SESSION LEFT
  int16_t x1, y1;
  uint16_t w1, h1;
  gfx.getTextBounds(l1, 0, 0, &x1, &y1, &w1, &h1);
  const int pad = 3;
  const int line1Y = BOTTOM_BAND_Y + 18; // baseline dla A/W
  int rectY = line1Y + y1 - pad;
  int rectH = h1 + 2 * pad;
  if (usb != UsbIndicator::None || showSessionBadge) {
    constexpr int kUsbBadgeH = 16;
    if (rectH < kUsbBadgeH) {
      int diff = kUsbBadgeH - rectH;
      rectY -= diff / 2;
      rectH = kUsbBadgeH;
    }
  }
  if (rectY < 0) rectY = 0;

  gfx.fillRect(2, rectY, gfx.width() - 4, rectH, bgLine);
  gfx.setTextColor(fgLine, bgLine);
  gfx.setCursor(10, line1Y);
  gfx.print(l1);
  if (usb != UsbIndicator::None || showSessionBadge) {
    constexpr int kIconW = 34;
    constexpr int kIconH = 16;
    const int iconPadRight = 8;
    int iconX = gfx.width() - iconPadRight - kIconW;
    int iconY = rectY + (rectH - kIconH) / 2;
    if (usb != UsbIndicator::None) {
      drawUsbIndicator(gfx, usb, iconX, iconY);
    } else {
      drawSessionDoneBadge(gfx, iconX, iconY, doneBuf);
    }
  }

  // Linia z SESSION LEFT poniżej, tło neutralne
  int16_t tmpX, y2;
  uint16_t w2, h2;
  gfx.getTextBounds(l2Text, 0, 0, &tmpX, &y2, &w2, &h2);
  (void)tmpX;
  int16_t xRight, yRight; uint16_t wRight = 0, hRight = 0;
  if (showError || showFinish) {
    const char* tagText = showError ? errText : finishText;
    gfx.getTextBounds(tagText, 0, 0, &xRight, &yRight, &wRight, &hRight);
    h2 = max(h2, hRight);
  } else if (l2Right[0]) {
    // Monospace w standardowym rozmiarze, by zgrać wysokość z SESSION LEFT
    gfx.setFont(NULL);
    gfx.setTextSize(1);
    gfx.getTextBounds(l2Right, 0, 0, &xRight, &yRight, &wRight, &hRight);
    gfx.setFont(&FreeSans9pt7b); // wróć do głównej czcionki dla reszty
    gfx.setTextSize(1);
    h2 = max(h2, hRight); // uwzględnij wysokość dodatkowego tekstu
  }
  const int line2Y = line1Y + h1 + 8; // odstęp żeby tła się nie nachodziły
  int rectY2 = line2Y + y2 - pad;
  int rectH2 = h2 + 2 * pad;
  gfx.fillRect(2, rectY2, gfx.width() - 4, rectH2, C_BG);
  // Kolor SESSION LEFT zależny od wartości
  uint16_t mainCol = C_TXT;
  uint16_t outlineCol = C_TXT;
  if (sessionsLeft >= 0) {
    if (sessionsLeft >= 5) {
      mainCol = 0x07E0; // zielony
      outlineCol = 0x03A0; // ciemniejszy zielony
    } else if (sessionsLeft >= 3) {
      mainCol = 0xFD20; // pomarańcz
      outlineCol = 0xCA00; // ciemniejszy pomarańcz
    } else {
      mainCol = 0xF800; // czerwony
      outlineCol = 0x7800; // ciemniejszy czerwony
    }
  }
  const int baseX = 10;
  int textX = baseX;

  gfx.setTextColor(outlineCol, C_BG);
  auto drawSessionLeft = [&](int16_t x, int16_t y) {
    gfx.setCursor(x, y);
    gfx.print(l2Text);
  };

  drawSessionLeft(textX - 1, line2Y);
  drawSessionLeft(textX + 1, line2Y);
  drawSessionLeft(textX, line2Y - 1);
  drawSessionLeft(textX, line2Y + 1);

  gfx.setTextColor(mainCol, C_BG);
  drawSessionLeft(textX, line2Y);
  if (showError || showFinish) {
    const char* tagText = showError ? errText : finishText;
    int leftEdge = textX + (int)w2 + 10;
    int rightEdge = gfx.width() - 10;
    int availW = rightEdge - leftEdge;
    int xErr = (availW > (int)wRight) ? (leftEdge + (availW - (int)wRight) / 2)
                                      : (rightEdge - (int)wRight);
    if (xErr < leftEdge) xErr = leftEdge;
    gfx.setTextColor(C_TXT, C_BG);
    gfx.setCursor(xErr, line2Y);
    gfx.print(tagText);
  } else if (l2Right[0]) {
    int16_t xRightDraw = gfx.width() - (int)wRight - 10;
    gfx.setTextColor(C_TXT, C_BG);
    gfx.setFont(NULL);
    gfx.setTextSize(1);
    gfx.setCursor(xRightDraw, line2Y - 5); // lekko w górę (2 px wyżej niż wcześniej)
    gfx.print(l2Right);
    gfx.setFont(&FreeSans9pt7b); // przywróć czcionkę główną
    gfx.setTextSize(1);
  }
}

static void drawSessionDoneBadge(GFXcanvas16 &gfx, int x, int y, const char *countText) {
  constexpr int kW = 34;
  constexpr int kH = 16;
  const uint16_t outer = C_FRM;
  const uint16_t inner = C_BG;
  gfx.fillRoundRect(x, y, kW, kH, 5, outer);
  gfx.fillRoundRect(x + 1, y + 1, kW - 2, kH - 2, 4, inner);

  const int markW = 8;
  const int markH = 6;
  const int markGap = 2;

  gfx.setFont(NULL);
  gfx.setTextSize(1);
  int16_t x1, y1;
  uint16_t wTxt, hTxt;
  gfx.getTextBounds(countText, 0, 0, &x1, &y1, &wTxt, &hTxt);

  int totalW = markW + markGap + (int)wTxt;
  int baseX = x + (kW - totalW) / 2;
  int markX = baseX;
  int markY = y + (kH - markH) / 2;

  uint16_t col = C_TXT;
  gfx.drawLine(markX, markY + 3, markX + 2, markY + 5, col);
  gfx.drawLine(markX + 2, markY + 5, markX + 6, markY, col);
  gfx.drawLine(markX + 1, markY + 3, markX + 3, markY + 5, col);
  gfx.drawLine(markX + 3, markY + 5, markX + 7, markY, col);

  int16_t textX = baseX + markW + markGap - x1;
  int16_t textY = y + (kH - (int)hTxt) / 2 - y1;
  gfx.setTextColor(col, inner);
  gfx.setCursor(textX, textY);
  gfx.print(countText);

  gfx.setFont(&FreeSans9pt7b);
  gfx.setTextSize(1);
}

static void drawUsbIndicator(GFXcanvas16 &gfx, UsbIndicator usb, int x, int y) {
  if (usb == UsbIndicator::None) return;
  constexpr int kW = 34;
  constexpr int kH = 16;
  const char* label = (usb == UsbIndicator::Pc) ? "PC" : "CHG";
  uint16_t outer = (usb == UsbIndicator::Pc) ? C_USB_PC_DARK : C_USB_CHG_GLOW;
  uint16_t inner = (usb == UsbIndicator::Pc) ? C_USB_PC : C_USB_CHG;

  gfx.fillRoundRect(x, y, kW, kH, 5, outer);
  gfx.fillRoundRect(x + 1, y + 1, kW - 2, kH - 2, 4, inner);

  gfx.setFont(NULL);
  gfx.setTextSize(1);
  gfx.setTextColor(C_BG, inner);
  int16_t x1, y1;
  uint16_t wTxt, hTxt;
  gfx.getTextBounds(label, 0, 0, &x1, &y1, &wTxt, &hTxt);
  int16_t tx = x + (kW - (int)wTxt) / 2 - x1;
  int16_t ty = y + (kH - (int)hTxt) / 2 - y1;
  gfx.setCursor(tx, ty);
  gfx.print(label);

  gfx.setFont(&FreeSans9pt7b);
  gfx.setTextSize(1);
}

static int32_t estimateSecondsToFirstSession(float socPct, float power_W, float targetSocPct) {
  // pobór energii do podbicia SOC do SOC_TARGET_FIRST_SESSION
  float targetDeltaPct = max(0.0f, targetSocPct - socPct);
  // Wh potrzebne = (mAh * Vnominal / 1000) * (delta%/100)
  float needed_Wh = (BAT_CAPACITY_mAh * 0.001f * 3.7f) * (targetDeltaPct / 100.0f);
  if (power_W <= 0.01f) return -1;
  float hours = needed_Wh / power_W;
  int32_t sec = (int32_t)(hours * 3600.0f + 0.5f);
  if (sec < 0) sec = 0;
  return sec;
}

static void renderChargeHud(float socPct, float voltage, bool charging,
                            bool full, float current_A, float power_W,
                            int32_t t1_sec, float ttfSec, bool pull,
                            float readyTargetPct, UsbIndicator usb,
                            int sessionsLeft, float avgSessionDuration_s,
                            int sessionsDone, int pullElapsedSec, int idleErrorCode,
                            char idleFinishCode, float tempC, float ttnsiSec, float preheatProgress,
                            float sessionTargetTempC, bool inSession, bool inPreheat,
                            bool inIdle, float accX, float accY, float accZ,
                            float gyroX, float gyroY, float gyroZ,
                            float lastSessionDuration_s, float lastSessionEnergy_J,
                            float flowNorm, NeoPixelMode neoMode, uint32_t pulldogRemainingMs) {
  hudCanvas.fillScreen(C_BG);
  drawFrame();
  uint32_t nowMs = millis();
  static bool lastActive = false;
  static uint32_t nextSocOverlayMs = 0;
  static uint32_t socOverlayUntilMs = 0;
  bool active = (inSession || inPreheat);
  if (active) {
    if (!lastActive) {
      socOverlayUntilMs = nowMs + 2000UL;
      nextSocOverlayMs = nowMs + 15000UL;
    } else if (nextSocOverlayMs != 0 && nowMs >= nextSocOverlayMs) {
      socOverlayUntilMs = nowMs + 2000UL;
      nextSocOverlayMs = nowMs + 15000UL;
    }
  } else {
    socOverlayUntilMs = 0;
    nextSocOverlayMs = 0;
  }
  lastActive = active;

  if (inSession || inPreheat) {
    drawTopRibbon(hudCanvas, pull, flowNorm, inSession, inPreheat, neoMode,
                  pulldogRemainingMs, preheatProgress, tempC, sessionTargetTempC);
  } else {
    drawTop(hudCanvas, socPct, pull, voltage);
  }
  int leftReservedW = 0;
  if (inIdle || inSession || inPreheat) {
    leftReservedW = drawIdleKaleidoscope(hudCanvas, accX, accY, accZ,
                                         gyroX, gyroY, gyroZ, nowMs, sessionsDone,
                                         lastSessionDuration_s, lastSessionEnergy_J, idleFinishCode, inIdle);
  }
  // w trybie charge pokazujemy TTF, poza charge – temperaturę (tylko preheat/sesja)
  if (charging) {
    drawVoltage(hudCanvas, voltage, ttfSec, pull, socPct, true, 0);
  } else if (inSession || inPreheat) {
    drawVoltage(hudCanvas, voltage, tempC, pull, socPct, false, leftReservedW);
  }
  drawBottom(hudCanvas, current_A, power_W, t1_sec, charging, full, readyTargetPct, socPct,
             sessionsDone, sessionsLeft, avgSessionDuration_s, pullElapsedSec,
             idleErrorCode, idleFinishCode, ttnsiSec, usb);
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
// BikeWorkshop - VLAPS ver. b@ta 1.01
