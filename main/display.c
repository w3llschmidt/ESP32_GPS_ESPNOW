    #include "display.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "DISPLAY";

// Heltec Wireless Tracker v1.1 pins
#define TFT_BL_GPIO     21
#define TFT_CS_GPIO     38
#define TFT_DC_GPIO     40
#define TFT_RST_GPIO    39
#define TFT_SCLK_GPIO   41
#define TFT_MOSI_GPIO   42

// Panel: 160x80, aber interner Speicher hat 26 Zeilen "oben"
#define TFT_WIDTH     160
#define TFT_HEIGHT     80
#define X_OFFSET        1
#define Y_OFFSET       26

// ST7735 Commands
#define ST7735_SWRESET  0x01
#define ST7735_SLPOUT   0x11
#define ST7735_DISPON   0x29
#define ST7735_CASET    0x2A
#define ST7735_RASET    0x2B
#define ST7735_RAMWR    0x2C
#define ST7735_COLMOD   0x3A
#define ST7735_MADCTL   0x36
#define ST7735_INVON    0x21

static spi_device_handle_t tft;

// ----------- small helpers -----------
static inline void tft_dc(int level)
{
    gpio_set_level(TFT_DC_GPIO, level);
}

static void tft_cmd(uint8_t cmd)
{
    tft_dc(0);
    spi_transaction_t t = {
        .length = 8,
        .tx_buffer = &cmd,
    };
    spi_device_transmit(tft, &t);
}

static void tft_data(const uint8_t *data, size_t len)
{
    if (!len) return;
    tft_dc(1);
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = data,
    };
    spi_device_transmit(tft, &t);
}

static void tft_set_addr_window(uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    uint16_t x0 = x + X_OFFSET;
    uint16_t x1 = x + w - 1 + X_OFFSET;
    uint16_t y0 = y + Y_OFFSET;
    uint16_t y1 = y + h - 1 + Y_OFFSET;

    uint8_t caset[4] = { x0 >> 8, x0 & 0xFF, x1 >> 8, x1 & 0xFF };
    uint8_t raset[4] = { y0 >> 8, y0 & 0xFF, y1 >> 8, y1 & 0xFF };

    tft_cmd(ST7735_CASET); tft_data(caset, 4);
    tft_cmd(ST7735_RASET); tft_data(raset, 4);
    tft_cmd(ST7735_RAMWR);
}

static void tft_write16_rep(uint16_t color, size_t count)
{
    uint8_t hi = color >> 8, lo = color & 0xFF;
    uint8_t buf[256];
    for (size_t i = 0; i < sizeof(buf); i += 2) {
        buf[i] = hi; buf[i+1] = lo;
    }
    tft_dc(1);
    while (count) {
        size_t n = count;
        size_t maxpix = sizeof(buf)/2;
        if (n > maxpix) n = maxpix;
        spi_transaction_t t = {
            .length = n * 16,
            .tx_buffer = buf,
        };
        spi_device_transmit(tft, &t);
        count -= n;
    }
}

static void tft_reset(void)
{
    gpio_set_level(TFT_RST_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(TFT_RST_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
}

// =============================================
//               DISPLAY INIT
// =============================================
void display_init(void)
{
    // ---------------- GPIO (ohne BL!) ----------------
    gpio_config_t io = {
        .pin_bit_mask = (1ULL<<TFT_DC_GPIO) |
                        (1ULL<<TFT_CS_GPIO) |
                        (1ULL<<TFT_RST_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io);

    gpio_set_level(TFT_CS_GPIO, 1);

    // ---------------- BACKLIGHT via PWM ----------------
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .duty_resolution  = LEDC_TIMER_8_BIT,
        .timer_num        = LEDC_TIMER_0,
        .freq_hz          = 5000,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = LEDC_CHANNEL_0,
        .timer_sel      = LEDC_TIMER_0,
        .gpio_num       = TFT_BL_GPIO,
        .duty           = 255,    // volle Helligkeit
        .hpoint         = 0,
        .intr_type      = LEDC_INTR_DISABLE
    };
    ledc_channel_config(&ledc_channel);

    // ---------------- SPI BUS ----------------
    spi_bus_config_t buscfg = {
        .mosi_io_num = TFT_MOSI_GPIO,
        .miso_io_num = -1,
        .sclk_io_num = TFT_SCLK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = TFT_WIDTH * TFT_HEIGHT * 2 + 8,
    };
    spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);

    spi_device_interface_config_t devcfg = {
        .mode = 0,
        .clock_speed_hz = 40 * 1000 * 1000,
        .spics_io_num = TFT_CS_GPIO,
        .queue_size = 4,
    };
    spi_bus_add_device(SPI2_HOST, &devcfg, &tft);

    // ---------------- Display Init ----------------
    tft_reset();

    tft_cmd(ST7735_SWRESET); vTaskDelay(pdMS_TO_TICKS(150));
    tft_cmd(ST7735_SLPOUT);  vTaskDelay(pdMS_TO_TICKS(120));

    uint8_t colmod = 0x55; // RGB565
    tft_cmd(ST7735_COLMOD); tft_data(&colmod, 1); vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t madctl = 0xA8; // MY | MV | BGR
    tft_cmd(ST7735_MADCTL); tft_data(&madctl, 1);

    tft_cmd(ST7735_INVON); vTaskDelay(pdMS_TO_TICKS(10));
    tft_cmd(ST7735_DISPON); vTaskDelay(pdMS_TO_TICKS(100));

    display_fill(0x0000);

    ESP_LOGI(TAG, "display init done (Heltec 160x80)");
}

// =============================================
//               BACKLIGHT
// =============================================
void display_set_brightness(uint8_t b)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, b);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

void display_set_brightness_percent(uint8_t percent)
{
    if (percent > 100) percent = 100;
    uint8_t duty = (percent * 255) / 100;
    display_set_brightness(duty);
}

// =============================================
//               GFX FUNCTIONS
// =============================================
void display_fill(uint16_t color)
{
    tft_set_addr_window(0, 0, TFT_WIDTH, TFT_HEIGHT);
    tft_write16_rep(color, TFT_WIDTH * TFT_HEIGHT);
}

// ------------- FONT --------------
static const uint8_t font5x7[][5] = {
    /* ... unverändert ... */
};

// skaliert einen 5x7-Char um factor=2 → ~10x14
static void draw_char_big(int x, int y, char c, uint16_t fg, uint16_t bg)
{
    if (c < 32 || c > 90) c = '?';
    const uint8_t *glyph = font5x7[c - 32];
    const int scale = 2;
    const int w = 5;
    const int h = 7;
    const int out_w = w * scale;
    const int out_h = h * scale;

    for (int row = 0; row < h; ++row) {
        for (int col = 0; col < w; ++col) {
            uint16_t color = (glyph[col] & (1 << row)) ? fg : bg;
            tft_set_addr_window(x + col*scale, y + row*scale, scale, scale);
            tft_write16_rep(color, scale * scale);
        }
    }
    tft_set_addr_window(x + out_w, y, 1, out_h);
    tft_write16_rep(bg, out_h);
}

void display_draw_line(int x, int y, const char *text)
{
    uint16_t fg = 0xFFFF;
    uint16_t bg = 0x0000;
    const int char_step = 5 * 2 + 1;
    while (*text && x < (TFT_WIDTH - char_step)) {
        draw_char_big(x, y, *text, fg, bg);
        x += char_step;
        text++;
    }
}
