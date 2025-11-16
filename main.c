/*

https://resource.heltec.cn/download/Wireless_Tracker
https://docs.heltec.org/en/node/esp32/wireless_tracker/index.html#

*/

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"

static const char *TAG = "GNSS";

// Versuche beide HW-Stände abzudecken:
#define GNSS_VEXT_GPIO_V11   3    // V1.1 laut Heltec-Doku: Vext Ctrl -> TFT + GNSS
#define GNSS_VEXT_GPIO_V10   37   // V1.0 laut Community/SE-Thread: VGNSS_Ctrl auf 37 :contentReference[oaicite:3]{index=3}
#define GNSS_RST_GPIO        35   // GNSS_RST laut Datenblatt V1.1 :contentReference[oaicite:4]{index=4}

#define GNSS_UART_NUM        UART_NUM_1

#define GNSS_UART_TX_PIN  34    // ESP -> GNSS
#define GNSS_UART_RX_PIN  33    // ESP <- GNSS  (WICHTIG!)

#define GNSS_BAUD_RATE       115200


static void gnss_power_on(void)
{
    // GPIO 3 (V1.1)
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GNSS_VEXT_GPIO_V11) | (1ULL << GNSS_VEXT_GPIO_V10) | (1ULL << GNSS_RST_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    // erst mal alles aus
    gpio_set_level(GNSS_VEXT_GPIO_V11, 0);
    gpio_set_level(GNSS_VEXT_GPIO_V10, 0);
    gpio_set_level(GNSS_RST_GPIO, 1);   // RST high halten

    // beide möglichen Power-Pins an
    gpio_set_level(GNSS_VEXT_GPIO_V11, 1);
    gpio_set_level(GNSS_VEXT_GPIO_V10, 1);

    // zur Sicherheit: GNSS einmal kurz resetten
    gpio_set_level(GNSS_RST_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(GNSS_RST_GPIO, 1);

    // Modul hochkommen lassen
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
    ESP_ERROR_CHECK(uart_driver_install(GNSS_UART_NUM, 4096, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GNSS_UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(GNSS_UART_NUM,
                                 GNSS_UART_TX_PIN,
                                 GNSS_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
}

static void gnss_read_task(void *arg)
{
    uint8_t buf[512];
    while (1) {
        int len = uart_read_bytes(GNSS_UART_NUM, buf, sizeof(buf) - 1, pdMS_TO_TICKS(1000));
        if (len > 0) {
            buf[len] = 0;
            printf("%s", (char *)buf);
        } else {
            // alle paar Sekunden mal was sagen, damit man sieht: Task lebt
            static int counter = 0;
            if (++counter >= 5) {
                ESP_LOGW("GNSS", "keine Daten von GNSS...");
                counter = 0;
            }
        }
    }
}

void app_main(void)
{
    gnss_power_on();
    gnss_uart_init();

    ESP_LOGI(TAG, "GNSS UART ready, waiting for NMEA...");
    xTaskCreate(gnss_read_task, "gnss_read_task", 4096, NULL, 5, NULL);
}

