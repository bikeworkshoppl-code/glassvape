// New implementation: Arduino + Adafruit_ST7789
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <esp_rom_sys.h>
#include <cstdio>
#include <cmath>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_bt.h>

#define TFT_W 135
#define TFT_H 240

// --- Pins (match previous wiring) ---
#define TFT_SCLK 18
#define TFT_MOSI 23
#define TFT_CS   15
#define TFT_RST  4
#define TFT_DC   2
#define TFT_BL   32

// --- Fan control ---
// Hardware notes:
// - Do NOT drive the fan directly from the ESP32 GPIO. Use a low-side logic
//   N-channel MOSFET (logic-level gate) or an NPN transistor with a flyback
//   protection and proper base/gate resistor.
// - Example wiring (low-side MOSFET):
//   FAN + -> 3.3V
//   FAN - -> MOSFET DRAIN
//   MOSFET SOURCE -> GND
//   MOSFET GATE -> GPIO19 (through 100..220R resistor), add 100k pulldown on gate
//   Add a 100uF decoupling capacitor across 3.3V and GND near the fan.
// - If you want constant-power fan, connect directly to 3.3V (no GPIO control),
//   but then you cannot turn it off from software.
#define FAN_PIN 19
#define FAN_PWM_CHANNEL 0
#define FAN_PWM_FREQ 25000  // Hz, LEDC PWM frequency
#define FAN_PWM_RESOLUTION 8 // bits (0-255)

// --- Boot / user button ---
// WARNING: GPIO0 is a strapping/boot-mode pin. Holding it LOW during reset
// will put the ESP32 into the serial bootloader. Use a pull-up and avoid
// wiring that holds it low on reset unless you intend to program the device.
#define BUTTON_PIN 0

// Using SHT85 via I2C instead of DHT22
#define SHT85_ADDRESS 0x44

#include <Wire.h>
#include <SHT85.h>

#include <Preferences.h>
#include <time.h>

SHT85 sht(SHT85_ADDRESS);

// Preferences (NVS) for persistent storage across deep-sleep and power cycles
static Preferences prefs;

// Create TFT instance (CS, DC, RST)

Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

// offscreen canvas to avoid flicker (draw everything to RAM then push to display)
static GFXcanvas16 *canvas = nullptr;
// automatic deep-sleep request flag (set by timer callback)
static volatile bool auto_sleep_requested = false;

// --- RTC-stored history (survives deep sleep) ---
RTC_DATA_ATTR static float rtc_last_t = NAN;
RTC_DATA_ATTR static float rtc_last_h = NAN;
RTC_DATA_ATTR static float rtc_prev_t = NAN;
RTC_DATA_ATTR static float rtc_prev_h = NAN;
RTC_DATA_ATTR static uint8_t rtc_has_values = 0;

// Current averaged values updated by sensor task (used before sleeping)
static volatile float g_t_avg = NAN;
static volatile float g_h_avg = NAN;

// --- Fan helper ---
static void set_fan(uint8_t pwm) {
    if (pwm > 255) pwm = 255;
    ledcWrite(FAN_PWM_CHANNEL, pwm);
    Serial.printf("Fan PWM set to %u\n", (unsigned)pwm);
}

// Fan state bookkeeping
static uint8_t g_fan_pwm = 0; // current PWM (0..255)
static bool g_fan_on = false;

static void toggle_fan() {
    if (g_fan_on) {
        set_fan(0);
        g_fan_on = false;
    } else {
        // restore to a reasonable default if currently 0
        uint8_t restore = (g_fan_pwm > 0) ? g_fan_pwm : 200;
        set_fan(restore);
        g_fan_on = true;
    }
}

static void auto_sleep_cb(void *arg) {
    (void)arg;
    auto_sleep_requested = true;
}

// (moved below draw_card to ensure dependencies are defined)

// SHT85 will be used for temperature & humidity via I2C.

// --- Simple color definitions (16-bit) ---
static const uint16_t COLOR_BG    = 0x0000; // black
static const uint16_t COLOR_CARD  = 0x3186; // muted slate
static const uint16_t COLOR_ACCENT= 0x07FF; // cyan
static const uint16_t COLOR_TEXT  = 0x8410; // gray

// --- Simple draw_card using Adafruit_GFX primitives (no heavy fonts) ---
static void draw_card(GFXcanvas16 &c, int x, int y, int w, int h, const char *title, float value, const char *unit, uint16_t text_color, const char *sideText = nullptr, const char *topRight = nullptr) {
    c.fillRect(x, y, w, h, COLOR_CARD);
    c.drawRect(x, y, w, h, COLOR_ACCENT);

    c.setTextColor(text_color, COLOR_CARD);
    // title (smaller as requested)
    c.setTextSize(1);
    c.setCursor(x + 8, y + 8);
    c.print(title);
    // slight bold/shadow
    c.setCursor(x + 9, y + 8);
    c.print(title);

    // optional small right-aligned text on the same title line (e.g. Last: ...)
    if (topRight) {
        int16_t tbx, tby;
        uint16_t ttw, tth;
        c.setTextSize(1);
        c.getTextBounds(topRight, 0, 0, &tbx, &tby, &ttw, &tth);
        int rx = x + w - 8 - ttw;
        if (rx <= x + 8) rx = x + 8;
        c.setCursor(rx, y + 8);
        c.print(topRight);
        c.setCursor(rx + 1, y + 8);
        c.print(topRight);
    }

    char valueStr[32];
    snprintf(valueStr, sizeof(valueStr), "%.1f %s", value, unit);

    // choose the largest text size that allows value and optional sideText to fit
    int availW = w - 16;
    int chosenSize = 1;
    int16_t bx, by;
    uint16_t tw, th;
    // measure title height to avoid overlapping it
    int16_t tbx, tby;
    uint16_t ttw, tth;
    c.getTextBounds(title, 0, 0, &tbx, &tby, &ttw, &tth);

    const int spacing = 8; // spacing between main value and side text
    for (int ts = 4; ts >= 1; --ts) {
        c.setTextSize(ts);
        c.getTextBounds(valueStr, 0, 0, &bx, &by, &tw, &th);
        uint16_t sideW = 0;
        if (sideText) {
            int16_t sbx, sby;
            uint16_t stw, sth;
            c.getTextBounds(sideText, 0, 0, &sbx, &sby, &stw, &sth);
            sideW = stw;
        }
        int totalW = (int)tw + (sideText ? (spacing + sideW) : 0);
        if (totalW <= availW) {
            chosenSize = ts;
            break;
        }
    }
    c.setTextSize(chosenSize);
    // re-measure to get final width/height
    c.getTextBounds(valueStr, 0, 0, &bx, &by, &tw, &th);
    uint16_t sideW = 0, sideH = 0;
    if (sideText) {
        int16_t sbx, sby;
        c.getTextBounds(sideText, 0, 0, &sbx, &sby, &sideW, &sideH);
    }

    // center the value horizontally and vertically in the area below the title
    int content_top = y + 8 + tth + 4;
    int content_h = (y + h - 8) - content_top;
    // if we have a side text, treat value+side as one group and center them together
    int16_t text_x, text_y;
    if (sideText) {
        int totalW = tw + spacing + sideW;
        int groupX = x + (w - totalW) / 2;
        text_x = groupX;
        int16_t side_x = groupX + tw + spacing;
        text_y = content_top + (content_h - th) / 2;
        c.setCursor(text_x, text_y);
        c.print(valueStr);
        c.setCursor(text_x + 1, text_y);
        c.print(valueStr);
        // draw side text (same size)
        c.setCursor(side_x, text_y);
        c.print(sideText);
        c.setCursor(side_x + 1, text_y);
        c.print(sideText);
    } else {
        text_x = x + (w - tw) / 2;
        text_y = content_top + (content_h - th) / 2;
        c.setCursor(text_x, text_y);
        c.print(valueStr);
        // bold effect for numeric value
        c.setCursor(text_x + 1, text_y);
        c.print(valueStr);
    }
}

// Draw stored last/previous readings on the display (uses canvas if available)
static void display_history_on_lcd(const char *elapsedStr = nullptr) {
    if (!canvas) {
        // direct draw fallback
        tft.fillScreen(COLOR_BG);
        tft.setTextColor(COLOR_TEXT, COLOR_BG);
        tft.setTextSize(3);
        tft.setCursor(8, 12);
        if (!rtc_has_values) {
            tft.print("No history");
            return;
        }
        char buf[64];
        snprintf(buf, sizeof(buf), "Last: %.1fC  %.1f%%", rtc_last_t, rtc_last_h);
        tft.setCursor(8, 40);
        tft.print(buf);
        snprintf(buf, sizeof(buf), "Prev: %.1fC  %.1f%%", rtc_prev_t, rtc_prev_h);
        tft.setCursor(8, 80);
        tft.print(buf);
    } else {
        canvas->fillScreen(COLOR_BG);
        if (!rtc_has_values) {
            canvas->setTextColor(COLOR_TEXT, COLOR_BG);
            canvas->setTextSize(2);
            canvas->setCursor(8, 12);
            canvas->print("No history");
            tft.drawRGBBitmap(0, 0, (uint16_t *)canvas->getBuffer(), TFT_W, TFT_H);
            return;
        }
        // draw two small cards for Last and Prev
        draw_card(*canvas, 6, 20, 120, 80, "Last", rtc_last_t, "C", COLOR_TEXT, nullptr);
        draw_card(*canvas, 6, 120, 120, 80, "Prev", rtc_prev_t, "C", COLOR_TEXT, nullptr);
        // additionally print humidity values on right side
        canvas->setTextColor(COLOR_TEXT, COLOR_BG);
        canvas->setTextSize(2);
        char hb[32];
        snprintf(hb, sizeof(hb), "H: %.1f%%", rtc_last_h);
        canvas->setCursor(140, 48);
        canvas->print(hb);
        snprintf(hb, sizeof(hb), "H: %.1f%%", rtc_prev_h);
        canvas->setCursor(140, 144);
        canvas->print(hb);
        // elapsed time (if available) - draw at top-right
        if (elapsedStr) {
            canvas->setTextSize(2);
            int ex = TFT_W - 8 - (strlen(elapsedStr) * 6 * 2);
            if (ex < 140) ex = 140;
            canvas->setCursor(ex, 12);
            canvas->print(elapsedStr);
            canvas->setCursor(ex + 1, 12);
            canvas->print(elapsedStr);
        }
        tft.drawRGBBitmap(0, 0, (uint16_t *)canvas->getBuffer(), TFT_W, TFT_H);
    }
}

// --- Task to read DHT and update display ---
void dht_lcd_task(void *pvParameters) {
    float h_raw = 0.0f;
    float t_raw = 0.0f;
    float h_avg = 0.0f;
    float t_avg = 0.0f;
    bool  has_avg = false;

    for (;;) {
        // Read sensor via SHT85 (I2C)
        bool ok = true;
        // sht.read() updates internal values
        sht.read();
        t_raw = sht.getTemperature();
        h_raw = sht.getHumidity();

        if (isnan(t_raw) || isnan(h_raw)) {
            Serial.println("Failed to read from SHT85 sensor!");
            ok = false;
        }

        if (ok) {
            const float alpha = 0.3f;
            if (!has_avg) {
                h_avg = h_raw;
                t_avg = t_raw;
                has_avg = true;
            } else {
                h_avg = h_avg * (1.0f - alpha) + h_raw * alpha;
                t_avg = t_avg * (1.0f - alpha) + t_raw * alpha;
            }

            // publish current averages to global RTC-accessible vars (volatile)
            g_h_avg = h_avg;
            g_t_avg = t_avg;

            Serial.printf("Humidity(avg): %.1f%%, Temperature(avg): %.1fC\n", h_avg, t_avg);

            // draw everything offscreen to avoid flicker
            if (canvas) {
                GFXcanvas16 &c = *canvas;
                c.fillScreen(COLOR_BG);
                c.setTextColor(COLOR_TEXT, COLOR_BG);

                // helper to rysować wycentrowaną linię tekstu
                auto drawCenteredLine = [&](const char *text, int y, int maxSize) {
                    int16_t bx, by;
                    uint16_t tw, th;
                    int chosenSize = maxSize;
                    for (int s = maxSize; s >= 1; --s) {
                        c.setTextSize(s);
                        c.getTextBounds(text, 0, 0, &bx, &by, &tw, &th);
                        if (tw <= TFT_W - 10) {
                            chosenSize = s;
                            break;
                        }
                    }
                    c.setTextSize(chosenSize);
                    c.getTextBounds(text, 0, 0, &bx, &by, &tw, &th);
                    int x = (TFT_W - (int)tw) / 2;
                    if (x < 0) x = 0;
                    c.setCursor(x, y);
                    c.print(text);
                };

                char line[32];

                // duża temperatura na górze
                snprintf(line, sizeof(line), "T: %.1fC", t_avg);
                drawCenteredLine(line, 70, 3);

                // wilgotność niżej, trochę mniejsza
                snprintf(line, sizeof(line), "H: %.1f%%", h_avg);
                drawCenteredLine(line, 150, 2);

                // ostatni zapisany pomiar sprzed deep sleepa – mała linia na dole
                if (rtc_has_values) {
                    snprintf(line, sizeof(line), "Last: %.1fC %.1f%%", rtc_last_t, rtc_last_h);
                    drawCenteredLine(line, 210, 1);
                }

                // push full framebuffer do wyświetlacza
                tft.drawRGBBitmap(0, 0, (uint16_t *)c.getBuffer(), TFT_W, TFT_H);
            } else {
                // fallback to direct drawing
                tft.fillScreen(COLOR_BG);
                // use a simple direct draw if canvas not available
                // Temperature card
                int cx = 8, cy = 24, cw = 120, ch = 80;
                tft.fillRect(cx, cy, cw, ch, COLOR_CARD);
                tft.drawRect(cx, cy, cw, ch, COLOR_ACCENT);
                tft.setTextColor(COLOR_TEXT, COLOR_CARD);
                // title
                tft.setTextSize(2);
                tft.setCursor(cx + 8, cy + 8);
                tft.print("Temp:");
                tft.setCursor(cx + 9, cy + 8);
                tft.print("Temp:");
                // numeric value centered in remaining area; show side last value if available
                char vs[32];
                snprintf(vs, sizeof(vs), "%.1f C", t_avg);
                int availW = cw - 16;
                int chosen = 1;
                int16_t bx, by;
                uint16_t tw, th;
                // side text
                char sideTempBuf[32];
                const char *sideTempPtr = nullptr;
                if (rtc_has_values) {
                    snprintf(sideTempBuf, sizeof(sideTempBuf), "%.1fC", rtc_last_t);
                    sideTempPtr = sideTempBuf;
                }
                for (int ts = 3; ts >= 1; --ts) {
                    tft.setTextSize(ts);
                    tft.getTextBounds(vs, 0, 0, &bx, &by, &tw, &th);
                    uint16_t sideW = 0;
                    if (sideTempPtr) {
                        int16_t sbx, sby;
                        uint16_t stw, sth;
                        tft.getTextBounds(sideTempPtr, 0, 0, &sbx, &sby, &stw, &sth);
                        sideW = stw;
                    }
                    int totalW = (int)tw + (sideTempPtr ? (8 + sideW) : 0);
                    if (totalW <= availW) {
                        chosen = ts;
                        break;
                    }
                }
                tft.setTextSize(chosen);
                tft.getTextBounds(vs, 0, 0, &bx, &by, &tw, &th);
                // measure title height
                int16_t tbx, tby;
                uint16_t ttw, tth;
                tft.setTextSize(2);
                tft.getTextBounds("Temp:", 0, 0, &tbx, &tby, &ttw, &tth);
                int content_top = cy + 8 + tth + 4;
                int content_h = (cy + ch - 8) - content_top;
                int tx;
                int ty = content_top + (content_h - th) / 2;
                if (sideTempPtr) {
                    int16_t sbx, sby;
                    uint16_t stw, sth;
                    tft.getTextBounds(sideTempPtr, 0, 0, &sbx, &sby, &stw, &sth);
                    int totalW = tw + 8 + stw;
                    int groupX = cx + (cw - totalW) / 2;
                    tx = groupX;
                    int side_x = groupX + tw + 8;
                    tft.setCursor(tx, ty);
                    tft.print(vs);
                    tft.setCursor(tx + 1, ty);
                    tft.print(vs);
                    tft.setCursor(side_x, ty);
                    tft.print(sideTempPtr);
                    tft.setCursor(side_x + 1, ty);
                    tft.print(sideTempPtr);
                } else {
                    tx = cx + (cw - tw) / 2;
                    tft.setCursor(tx, ty);
                    tft.print(vs);
                    tft.setCursor(tx + 1, ty);
                    tft.print(vs);
                }

                // Humidity card
                cx = 8; cy = 120; cw = 120; ch = 80;
                tft.fillRect(cx, cy, cw, ch, COLOR_CARD);
                tft.drawRect(cx, cy, cw, ch, COLOR_ACCENT);
                tft.setTextSize(2);
                tft.setCursor(cx + 8, cy + 8);
                tft.print("Hum:");
                tft.setCursor(cx + 9, cy + 8);
                tft.print("Hum:");
                snprintf(vs, sizeof(vs), "%.1f %%", h_avg);
                chosen = 1;
                for (int ts = 3; ts >= 1; --ts) {
                    tft.setTextSize(ts);
                    tft.getTextBounds(vs, 0, 0, &bx, &by, &tw, &th);
                    uint16_t sideW = 0;
                    if (rtc_has_values) {
                        char tmp[32];
                        snprintf(tmp, sizeof(tmp), "%.1f%%", rtc_last_h);
                        int16_t sbx, sby;
                        uint16_t stw, sth;
                        tft.getTextBounds(tmp, 0, 0, &sbx, &sby, &stw, &sth);
                        sideW = stw;
                    }
                    if ((int)(tw + (rtc_has_values ? (8 + sideW) : 0)) <= availW) {
                        chosen = ts;
                        break;
                    }
                }
                tft.setTextSize(chosen);
                tft.getTextBounds(vs, 0, 0, &bx, &by, &tw, &th);
                // measure title height
                tft.setTextSize(2);
                tft.getTextBounds("Hum:", 0, 0, &tbx, &tby, &ttw, &tth);
                content_top = cy + 8 + tth + 4;
                content_h = (cy + ch - 8) - content_top;
                tx = cx;
                ty = content_top + (content_h - th) / 2;
                if (rtc_has_values) {
                    char sideBuf[32];
                    snprintf(sideBuf, sizeof(sideBuf), "%.1f%%", rtc_last_h);
                    int16_t sbx, sby;
                    uint16_t stw, sth;
                    tft.getTextBounds(sideBuf, 0, 0, &sbx, &sby, &stw, &sth);
                    int totalW = tw + 8 + stw;
                    int groupX = cx + (cw - totalW) / 2;
                    tx = groupX;
                    int side_x = groupX + tw + 8;
                    tft.setCursor(tx, ty);
                    tft.print(vs);
                    tft.setCursor(tx + 1, ty);
                    tft.print(vs);
                    tft.setCursor(side_x, ty);
                    tft.print(sideBuf);
                    tft.setCursor(side_x + 1, ty);
                    tft.print(sideBuf);
                } else {
                    tx = cx + (cw - tw) / 2;
                    tft.setCursor(tx, ty);
                    tft.print(vs);
                    tft.setCursor(tx + 1, ty);
                    tft.print(vs);
                }
            }

            // wait 500 ms between updates (sensor read + display refresh)
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        // ensure a 500 ms cadence even on read failure
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void setup() {
    Serial.begin(115200);
    delay(20);

    // If we were woken by the RTC timer, perform a short fan pulse and go back to sleep.
    esp_sleep_wakeup_cause_t wake_reason = esp_sleep_get_wakeup_cause();
    if (wake_reason == ESP_SLEEP_WAKEUP_TIMER) {
        Serial.println("Woke from deep-sleep timer: pulsing fan");
        // Minimal fan init (avoid heavy display/sensor init on brief wake)
        pinMode(FAN_PIN, OUTPUT);
        ledcSetup(FAN_PWM_CHANNEL, FAN_PWM_FREQ, FAN_PWM_RESOLUTION);
        ledcAttachPin(FAN_PIN, FAN_PWM_CHANNEL);
        // Pulse fan at PWM 200 for 15 seconds
        ledcWrite(FAN_PWM_CHANNEL, 200);
        delay(15000);
        ledcWrite(FAN_PWM_CHANNEL, 0);
        Serial.println("Fan pulse complete, returning to deep sleep");
        // Re-arm timer wakeup for next 4 hours and sleep
        esp_sleep_enable_timer_wakeup(14400ULL * 1000ULL * 1000ULL); // 4h
        delay(10);
        esp_deep_sleep_start();
        // does not return
    }


    // Initialize SPI pins (use VSPI default pins but set MOSI/SCLK via SPIClass)
    SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);

    // Initialize display
    tft.init(TFT_W, TFT_H); // width, height for ST7789
    // rotate 180 degrees
    tft.setRotation(2);
    tft.fillScreen(COLOR_BG);

    // show a short loading/progress bar so startup feels snappier
    // (short animation covering initialization time)
    auto show_loading = [&]() {
        tft.fillScreen(COLOR_BG);
        tft.setTextColor(COLOR_TEXT, COLOR_BG);
        tft.setTextSize(2);
        tft.setCursor(8, 12);
        tft.print("Loading...");

        int barX = 16;
        int barY = TFT_H - 32;
        int barW = TFT_W - 32;
        int barH = 12;
        tft.drawRect(barX - 1, barY - 1, barW + 2, barH + 2, COLOR_ACCENT);
        const int steps = 20;
        for (int i = 0; i <= steps; ++i) {
            int w = (barW * i) / steps;
            tft.fillRect(barX, barY, w, barH, COLOR_ACCENT);
            delay(10); // short step -> total ~200ms
        }
        delay(40);
    };
    show_loading();

    // Initialize I2C and SHT85 sensor
    Wire.begin();
    Wire.setClock(100000);
    sht.begin();

    // create offscreen canvas in RAM
    canvas = new GFXcanvas16(TFT_W, TFT_H);
    if (!canvas) {
        Serial.println("Warning: failed to allocate canvas framebuffer");
    }

    // Backlight pin
    pinMode(TFT_BL, OUTPUT);
    analogWrite(TFT_BL, 255);

    // --- Fan PWM initialization ---
    // Note: hardware MUST use a MOSFET/transistor as described above.
    pinMode(FAN_PIN, OUTPUT);
    // Configure LEDC PWM on selected channel
    ledcSetup(FAN_PWM_CHANNEL, FAN_PWM_FREQ, FAN_PWM_RESOLUTION);
    ledcAttachPin(FAN_PIN, FAN_PWM_CHANNEL);
    // Ensure fan is off at start
    ledcWrite(FAN_PWM_CHANNEL, 0);
    g_fan_pwm = 0;
    g_fan_on = false;

    // Button (GPIO0) for toggling fan on/off
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    // Read persisted history from NVS (Preferences) if present and display it
    prefs.begin("sloik", true);
    float p_last_t = prefs.getFloat("last_t", NAN);
    float p_last_h = prefs.getFloat("last_h", NAN);
    float p_prev_t = prefs.getFloat("prev_t", NAN);
    float p_prev_h = prefs.getFloat("prev_h", NAN);
    uint8_t p_has = prefs.getUChar("has", 0);
    prefs.end();
    if (p_has) {
        rtc_last_t = p_last_t;
        rtc_last_h = p_last_h;
        rtc_prev_t = p_prev_t;
        rtc_prev_h = p_prev_h;
        rtc_has_values = 1;
        Serial.printf("Loaded history from NVS: last=%.1fC %.1f%%, prev=%.1fC %.1f%%\n", rtc_last_t, rtc_last_h, rtc_prev_t, rtc_prev_h);
    } else {
        Serial.println("No persisted history in NVS");
    }

    // Do NOT display full history before sensor has read — user requested
    // to avoid showing history on boot. We'll show only the last value later
    // from the regular display update task.
    delay(1200);

    // Start sensor/display task
    xTaskCreate(dht_lcd_task, "SENSOR_LCD_Task", 4096, NULL, 5, NULL);

    // Start a one-shot esp_timer to request deep-sleep after 30 seconds
    esp_timer_create_args_t once_args;
    once_args.callback = &auto_sleep_cb;
    once_args.arg = NULL;
    once_args.name = "auto_sleep_once";
    esp_timer_handle_t once_timer = NULL;
    esp_timer_create(&once_args, &once_timer);
    // 30 seconds -> microseconds
    esp_timer_start_once(once_timer, 30ULL * 1000ULL * 1000ULL);
}

// Prepare device for a permanent deep sleep. This will disable peripherals,
// turn off display/backlight and call esp_deep_sleep_start(). Only an external
// reset or power-cycle will restart the MCU (no wakeup sources enabled).
static void go_deep_sleep_forever() {
    Serial.println("Preparing deep sleep (peripherals off, no wake sources)...");

    // Persist the latest averaged readings into RTC memory so they survive deep sleep.
    if (!isnan(g_t_avg) && !isnan(g_h_avg)) {
        if (rtc_has_values) {
            rtc_prev_t = rtc_last_t;
            rtc_prev_h = rtc_last_h;
        }
        rtc_last_t = g_t_avg;
        rtc_last_h = g_h_avg;
        rtc_has_values = 1;
        Serial.printf("Saved history to RTC vars: last=%.1fC %.1f%%, prev=%.1fC %.1f%%\n", rtc_last_t, rtc_last_h, rtc_prev_t, rtc_prev_h);

        // Also persist to NVS (Preferences) to survive power-cycles and be extra robust
        prefs.begin("sloik", false);
        prefs.putFloat("last_t", rtc_last_t);
        prefs.putFloat("last_h", rtc_last_h);
        prefs.putFloat("prev_t", rtc_prev_t);
        prefs.putFloat("prev_h", rtc_prev_h);
        prefs.putUChar("has", rtc_has_values);
        // store wall-clock timestamp if available so we can show elapsed time on next boot
        time_t now = time(NULL);
        if (now > 1000000000) {
            prefs.putString("last_sleep", String((unsigned long)now));
        } else {
            prefs.putString("last_sleep", String((unsigned long)0));
        }
        prefs.end();
        Serial.println("Saved history to NVS (Preferences)");
    } else {
        Serial.println("No valid current averages to save to RTC/NVS.");
    }

    // Turn off display graphics and backlight
    tft.fillScreen(0);
    // ensure backlight off; analogWrite used elsewhere in code
    analogWrite(TFT_BL, 0);
    // Turn off fan (stop PWM) before shutting peripherals
    ledcWrite(FAN_PWM_CHANNEL, 0);
    digitalWrite(FAN_PIN, LOW);
    delay(20);

    // Attempt to shut down peripherals
    // End SPI bus
    SPI.end();

    // Disable WiFi (if present)
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    esp_wifi_stop();

    // Disable Bluetooth controller
    esp_bt_controller_disable();

    // Enable timer wakeup: wake after 4 hours to perform periodic fan pulse
    esp_sleep_enable_timer_wakeup(14400ULL * 1000ULL * 1000ULL); // 4h

    Serial.println("Entering deep sleep now. Only reset will restart.");
    delay(10);
    esp_deep_sleep_start();

    // esp_deep_sleep_start() does not return
}

void loop() {
    // If timer flagged requested deep sleep, perform it from main context
    if (auto_sleep_requested) {
        Serial.println("Auto deep-sleep timer expired (30 seconds)");
        go_deep_sleep_forever();
    }

    // listen for serial commands (sleep, fan control)
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        if (cmd.equalsIgnoreCase("sleep") || cmd.equalsIgnoreCase("deep")) {
            go_deep_sleep_forever();
        } else if (cmd.startsWith("FAN") || cmd.startsWith("fan")) {
            String arg = cmd.substring(3);
            arg.trim();
            if (arg.length() == 0) {
                Serial.println("Usage: FAN <0-255> | FAN ON | FAN OFF");
            } else if (arg.equalsIgnoreCase("ON")) {
                set_fan(255);
            } else if (arg.equalsIgnoreCase("OFF")) {
                set_fan(0);
            } else {
                int val = arg.toInt();
                if (val < 0) val = 0;
                if (val > 255) val = 255;
                set_fan((uint8_t)val);
            }
        }
    }
    // Poll button (simple debounce)
    static int last_button_state = HIGH;
    static uint32_t last_debounce_ms = 0;
    int raw = digitalRead(BUTTON_PIN);
    uint32_t now = millis();
    if (raw != last_button_state) {
        // reset debounce timer
        last_debounce_ms = now;
        last_button_state = raw;
    } else if ((now - last_debounce_ms) > 50) {
        // stable state for >50ms
        static int last_stable = HIGH;
        if (raw == LOW && last_stable == HIGH) {
            // button pressed (active low) -> toggle fan
            Serial.println("Button pressed: toggling fan");
            toggle_fan();
        }
        last_stable = raw;
    }

    delay(200);
}
