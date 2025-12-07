#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_rom_sys.h>
#include <esp_sleep.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <LovyanGFX.h>
#include <lgfx/v1/panel/Panel_ST7789.hpp>
#include <cstdio>

// --- DHT22 Configuration ---
#define DHTPIN GPIO_NUM_25 // DHT data pin, changed from 4 to avoid conflict with LCD RST
static const char *DHT_TAG = "DHT";

static bool wait_for_state(int expected_level, uint32_t timeout_us) {
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(DHTPIN) != expected_level) {
        if ((esp_timer_get_time() - start) > timeout_us) {
            return false;
        }
    }
    return true;
}

static bool read_dht22(float *humidity, float *temperature) {
    gpio_set_direction(DHTPIN, GPIO_MODE_OUTPUT);
    gpio_set_level(DHTPIN, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    gpio_set_level(DHTPIN, 0);
    esp_rom_delay_us(1100);
    gpio_set_level(DHTPIN, 1);
    esp_rom_delay_us(30);
    gpio_set_direction(DHTPIN, GPIO_MODE_INPUT);

    if (!wait_for_state(0, 100)) return false;
    if (!wait_for_state(1, 100)) return false;

    uint8_t data[5] = {0};

    for (int i = 0; i < 40; ++i) {
        if (!wait_for_state(0, 70)) return false;
        if (!wait_for_state(1, 90)) return false;
        int64_t start = esp_timer_get_time();
        if (!wait_for_state(0, 90)) return false;
        int64_t pulse = esp_timer_get_time() - start;

        data[i / 8] <<= 1;
        if (pulse > 50) {
            data[i / 8] |= 1;
        }
    }

    uint8_t checksum = (data[0] + data[1] + data[2] + data[3]) & 0xFF;
    if (checksum != data[4]) {
        ESP_LOGE(DHT_TAG, "Checksum mismatch");
        return false;
    }

    uint16_t raw_humidity = (data[0] << 8) | data[1];
    uint16_t raw_temperature = ((data[2] & 0x7F) << 8) | data[3];
    bool negative = data[2] & 0x80;

    *humidity = raw_humidity / 10.0f;
    float temp = raw_temperature / 10.0f;
    *temperature = negative ? -temp : temp;
    return true;
}

// --- LovyanGFX Configuration for ST7789V ---
// You may need to adjust these pin numbers based on your specific board wiring
class LGFX : public lgfx::LGFX_Device
{
  lgfx::Panel_ST7789 _panel_instance;
  lgfx::Bus_SPI     _bus_instance;
  lgfx::Light_PWM   _light_instance;

public:
  LGFX(void)
  {
    { // Set up the SPI bus configuration
      auto cfg = _bus_instance.config();
      cfg.spi_host = SPI2_HOST;      // Use SPI2 (HSPI)
      cfg.spi_mode = 0;             // SPI mode (0 or 3)
      cfg.freq_write = 12000000;     // SPI clock frequency for writing (12MHz)
      cfg.freq_read = 12000000;      // SPI clock frequency for reading
      cfg.spi_3wire  = false;        // Use 4-wire SPI (DC pin is wired)
      cfg.dma_channel = SPI_DMA_CH_AUTO; // Use auto DMA channel
      cfg.pin_sclk = 18;             // SPI SCK pin
      cfg.pin_mosi = 23;             // SPI MOSI pin
      cfg.pin_miso = -1;             // SPI MISO pin (not used for display output)
      cfg.pin_dc   = 2;              // SPI DC (Data/Command) pin
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }

    { // Set up the display panel configuration
      auto cfg = _panel_instance.config();

      cfg.pin_cs        = 15;    // Chip Select pin
      cfg.pin_rst       = 4;     // Reset pin
      cfg.pin_busy      = -1;    // Busy pin (not used)

      // Display width and height (user specified 135x240, check if it's portrait or landscape)
      cfg.panel_width   = 135;
      cfg.panel_height  = 240;
      cfg.offset_x      = 52; // Offset for 135x240 on 240x320 ST7789 (often centered)
      cfg.offset_y      = 40; // Offset for 135x240 on 240x320 ST7789 (often centered)

      _panel_instance.config(cfg);
    }

    { // Backlight control (PWM)
      auto cfg = _light_instance.config();
      cfg.pin_bl = 32;
      cfg.freq = 5000;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }

    setPanel(&_panel_instance);
  }
};

LGFX lcd;
lgfx::LGFX_Sprite canvas(&lcd);
// Uwaga: wyświetlacz ST7789 w tej konfiguracji ma odwrócone kolory,
// dlatego cyfrowa wartość 0xFFFF daje fizycznie czarne tło.
static const uint16_t COLOR_BG    = 0xFFFF; // fizycznie czarne tło (inverted panel)
static const uint16_t COLOR_CARD  = 0x3186; // muted slate
static const uint16_t COLOR_ACCENT= TFT_CYAN;
static const uint16_t COLOR_TEXT  = 0x8410; // szary tekst
static const uint16_t COLOR_MUTED = 0x8410; // fizycznie szary tekst przy odwróconych kolorach

// --- Draw card function ---
void draw_card(lgfx::LGFX_Sprite &canvas, int x, int y, int w, int h, const char *title, float value, const char *unit, uint16_t text_color, bool is_temperature) {
    canvas.fillRoundRect(x, y, w, h, 4, COLOR_CARD);
    canvas.drawRoundRect(x, y, w, h, 4, COLOR_ACCENT);

    canvas.setFont(&fonts::FreeSansBold9pt7b);
    canvas.setTextColor(text_color, COLOR_CARD);
    canvas.setTextDatum(lgfx::textdatum_t::top_left);
    canvas.setCursor(x + 8, y + 8);
    canvas.print(title);

    // Use a slightly smaller font to ensure value fits inside the card
    canvas.setFont(&fonts::FreeSansBold12pt7b);
    canvas.setTextColor(text_color, COLOR_CARD);
    canvas.setTextDatum(lgfx::textdatum_t::bottom_left);
    canvas.setCursor(x + 8, y + h - 8);
    char valueStr[32];
    std::snprintf(valueStr, sizeof(valueStr), "%.1f %s", value, unit);
    canvas.print(valueStr);
}


// --- Task to read DHT22 and update LCD ---
void dht_lcd_task(void *pvParameters) {
    float h_raw = 0.0f;
    float t_raw = 0.0f;
    float h_avg = 0.0f;
    float t_avg = 0.0f;
    bool  has_avg = false;

    while (true) {
        if (!read_dht22(&h_raw, &t_raw)) {
            ESP_LOGE(DHT_TAG, "Failed to read from DHT sensor!");
        } else {
            // Wygładzanie odczytu – prosta średnia wykładnicza
            const float alpha = 0.3f; // 0..1, im mniejsze, tym większe wygładzenie
            if (!has_avg) {
                h_avg = h_raw;
                t_avg = t_raw;
                has_avg = true;
            } else {
                h_avg = h_avg * (1.0f - alpha) + h_raw * alpha;
                t_avg = t_avg * (1.0f - alpha) + t_raw * alpha;
            }

            ESP_LOGI(DHT_TAG, "Humidity(avg): %.1f%%, Temperature(avg): %.1fC", h_avg, t_avg);

            // Prosty ekran: tylko temperatura i wilgotność,
            // większa czcionka, szary tekst na ciemnym tle
            const uint16_t bg = COLOR_BG;     // ciemne tło
            const uint16_t fg = COLOR_MUTED;  // szary tekst

                canvas.fillScreen(bg);
                canvas.setTextSize(1);
    
                // Draw temperature and humidity cards
                draw_card(canvas, 10, 30, 115, 80, "Temperature", t_avg, "C", fg, true);
                draw_card(canvas, 10, 130, 115, 80, "Humidity", h_avg, "%", fg, false);
    
                canvas.pushSprite(0, 0);
                vTaskDelay(pdMS_TO_TICKS(2000)); // Update every 2 seconds
            }
            vTaskDelay(pdMS_TO_TICKS(500)); // Delay between sensor reads
        }
    }
    
    extern "C" void app_main(void) {
        lcd.init();
        lcd.setRotation(0);
        canvas.setColorDepth(16);
        canvas.createSprite(lcd.width(), lcd.height());
        canvas.setFont(&fonts::FreeSansBold9pt7b);
    canvas.setTextDatum(lgfx::textdatum_t::middle_center);
    ESP_LOGI("LCD", "LCD initialized");

    // Ładna animacja ładowania ~2 sekundy
    const int frames = 20;
    const int cx = canvas.width() / 2;
    const int cy = canvas.height() / 2;
    const int barWidth  = canvas.width() - 40;
    const int barHeight = 10;
    const int barX = (canvas.width()  - barWidth)  / 2;
    const int barY = cy + 20;

    for (int i = 0; i < frames; ++i) {
        canvas.fillScreen(COLOR_BG);
        canvas.setTextColor(COLOR_MUTED, COLOR_BG);
        canvas.setFont(&fonts::FreeSansBold9pt7b);
        canvas.drawString("Loading...", cx, cy - 10);

        // ramka paska
        canvas.drawRoundRect(barX, barY, barWidth, barHeight, 3, COLOR_MUTED);
        // wypełnienie postępu
        int filled = (barWidth - 4) * (i + 1) / frames;
        canvas.fillRoundRect(barX + 2, barY + 2, filled, barHeight - 4, 2, COLOR_MUTED);

        canvas.pushSprite(0, 0);
        vTaskDelay(pdMS_TO_TICKS(100)); // ~100 ms na klatkę => ~2 s
    }

    // Create the task for DHT and LCD updates
    xTaskCreate(dht_lcd_task, "DHT_LCD_Task", 4096, NULL, 5, NULL);

    // Po uruchomieniu urządzenie działa ~60s, potem bardzo głęboki deep sleep.
    // Wybudzenie tylko przez reset / zasilanie.
    vTaskDelay(pdMS_TO_TICKS(60000));  // 60 sekund świecenia ekranu
    ESP_LOGI("POWER", "Koniec 60s, przejście w deep sleep");
    lcd.setBrightness(0);              // zgaś podświetlenie przed uśpieniem
    esp_deep_sleep_start();            // brak skonfigurowanych wybudzeń -> tylko reset
}
