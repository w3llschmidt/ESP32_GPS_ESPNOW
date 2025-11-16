// gnss.c

#include "gnss.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"

static const char *TAG = "GNSS";

// Heltec Wireless Tracker v1.1 Pins
#define GNSS_VEXT_GPIO_V11   3
#define GNSS_VEXT_GPIO_V10   37
#define GNSS_RST_GPIO        35

#define GNSS_UART_NUM        UART_NUM_1
#define GNSS_UART_TX_PIN     34
#define GNSS_UART_RX_PIN     33
#define GNSS_BAUD_RATE       115200

static gnss_fix_cb_t s_fix_cb = NULL;

static volatile uint32_t s_last_nmea_tick = 0;  // oben global

uint32_t gnss_get_last_nmea_tick(void)
{
    return s_last_nmea_tick;
}

// ---------------------------------------------------------

static bool nmea_coord_to_deg(const char *nmea, char hemi, double *out)
{
    if (!nmea || !*nmea || !out) return false;

    const char *dot = strchr(nmea, '.');
    if (!dot) return false;

    int len_before_dot = dot - nmea;
    int deg_len = (len_before_dot > 4) ? 3 : 2;

    char deg_buf[4] = {0};
    memcpy(deg_buf, nmea, deg_len);
    int deg = atoi(deg_buf);

    double minutes = atof(nmea + deg_len);
    double val = deg + minutes / 60.0;

    if (hemi == 'S' || hemi == 'W')
        val = -val;

    *out = val;
    return true;
}

static bool parse_rmc_line(char *line, double *out_lat, double *out_lon)
{
    // akzeptiere $GNRMC, $GPRMC
    if (strncmp(line, "$GNRMC", 6) != 0 &&
        strncmp(line, "$GPRMC", 6) != 0) {
        return false;
    }

    char *fields[16] = {0};
    int idx = 0;
    char *p = line;
    while (p && idx < 16) {
        fields[idx++] = p;
        char *comma = strchr(p, ',');
        if (!comma) break;
        *comma = 0;
        p = comma + 1;
    }
    if (idx < 7) return false;

    // Feld 2 = Status
    if (!fields[2] || fields[2][0] != 'A')
        return false;

    const char *lat_str  = fields[3];
    const char *lat_hemi = fields[4];
    const char *lon_str  = fields[5];
    const char *lon_hemi = fields[6];

    double lat, lon;
    if (!nmea_coord_to_deg(lat_str, lat_hemi ? lat_hemi[0] : 'N', &lat))
        return false;
    if (!nmea_coord_to_deg(lon_str, lon_hemi ? lon_hemi[0] : 'E', &lon))
        return false;

    *out_lat = lat;
    *out_lon = lon;
    return true;
}

static void gnss_power_on(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GNSS_VEXT_GPIO_V11) |
                        (1ULL << GNSS_VEXT_GPIO_V10) |
                        (1ULL << GNSS_RST_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    // beide möglichen Vext-Pfade an
    gpio_set_level(GNSS_VEXT_GPIO_V11, 1);
    gpio_set_level(GNSS_VEXT_GPIO_V10, 1);

    // kurzer Reset
    gpio_set_level(GNSS_RST_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(GNSS_RST_GPIO, 1);

    vTaskDelay(pdMS_TO_TICKS(500));
}

static void gnss_uart_init(void)
{
    uart_config_t uart_config = {
        .baud_rate = GNSS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(GNSS_UART_NUM, 4096, 0, 0, NULL, 0);
    uart_param_config(GNSS_UART_NUM, &uart_config);
    uart_set_pin(GNSS_UART_NUM,
                 GNSS_UART_TX_PIN,
                 GNSS_UART_RX_PIN,
                 UART_PIN_NO_CHANGE,
                 UART_PIN_NO_CHANGE);
}

static void gnss_task(void *arg)
{
    uint8_t buf[512];

    while (1) {
        int len = uart_read_bytes(GNSS_UART_NUM, buf, sizeof(buf) - 1, pdMS_TO_TICKS(1000));
        if (len > 0) {
            buf[len] = 0;

            // NEU: merken, dass überhaupt GNSS spricht
            s_last_nmea_tick = xTaskGetTickCount();

            // Debug:
            printf("%s", (char*)buf);

            // nur die erste Zeile betrachten
            char *line = (char*)buf;
            char *cr = strchr(line, '\r'); if (cr) *cr = 0;
            char *lf = strchr(line, '\n'); if (lf) *lf = 0;

            double lat, lon;
            if (parse_rmc_line(line, &lat, &lon)) {
                if (s_fix_cb) {
                    gnss_fix_t fix = { .lat = lat, .lon = lon };
                    s_fix_cb(&fix);
                }
            }
        }
    }
}

void gnss_init(gnss_fix_cb_t cb)
{
    s_fix_cb = cb;
    gnss_power_on();
    gnss_uart_init();
    s_last_nmea_tick = xTaskGetTickCount();   // beim Start nicht "NO GNSS" zeigen
    xTaskCreate(gnss_task, "gnss_task", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "GNSS init done");
}
