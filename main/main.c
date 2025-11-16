// main.c — GNSS -> ESPNOW (Unified 25B Frame, Status via "last NMEA")

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "nvs_flash.h"

#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_mac.h"

#include "gnss.h"     // muss gnss_get_last_nmea_tick() exportieren
#include "display.h"

#define SVC_GPS  { 'G','P','S',' ' } // genau 4 Byte: char svc[4];

static const char *TAG = "APP";

// 5 s ohne irgendein NMEA -> "NO GNSS"
#define GNSS_TIMEOUT_MS      5000
// solange kein Fix -> alle 2 s ein 0/0-Frame senden
#define ESPNOW_HEARTBEAT_MS  2000

// letzter gültiger Fix (für Anzeige)
static gnss_fix_t   s_last_fix = {0};
static bool         s_have_fix = false;
static SemaphoreHandle_t s_fix_mutex = NULL;

// Broadcast-Adresse
static uint8_t broadcast_addr[6] = {0xFF,0xFF,0xFF,0xFF,0xFF};

// unsere Device-ID aus MAC
static uint32_t g_dev_id = 0;

// =====================================================
// Unified ESPNOW Frame
// =====================================================
#pragma pack(push,1)
typedef struct {
    uint32_t dev_id;   // 4B: FNV32(MAC)
    char     svc[4];   // 4B: "GPS ", "FAN ", ...
    int8_t   dbm;      // 1B: 0 wenn unbekannt
    float    f1;       // 4B
    float    f2;       // 4B
    float    f3;       // 4B
    float    f4;       // 4B
} espnow_frame_t;
#pragma pack(pop)
_Static_assert(sizeof(espnow_frame_t) == 25, "espnow_frame_t must be 25 bytes");

// =====================================================
// Utils
// =====================================================
static uint32_t fnv1a32(const uint8_t *d, size_t n)
{
    uint32_t h = 0x811C9DC5u;
    for (size_t i = 0; i < n; i++) {
        h ^= d[i];
        h *= 16777619u;
    }
    return h;
}

// =====================================================
// Display helpers
// =====================================================
static void display_status_no_gnss(void)
{
    display_draw_line(0, 0, "NO GNSS");
}

static void display_status_rx(void)
{
    static const char sp[] = { '*', 'O', '+', '0' };
    static int idx = 0;
    char line[20];
    snprintf(line, sizeof(line), "GNSS RX %c", sp[idx]);
    display_draw_line(0, 0, line);
    idx = (idx + 1) & 0x03;
}

static void display_position(const gnss_fix_t *fix)
{
    char l1[24], l2[24];
    snprintf(l1, sizeof(l1), "LAT %.6f", fix->lat);
    snprintf(l2, sizeof(l2), "LON %.6f", fix->lon);
    display_draw_line(0, 20, l1);
    display_draw_line(0, 40, l2);
}

// =====================================================
// ESPNOW
// =====================================================
static void espnow_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    (void)mac_addr;
    if (status != ESP_NOW_SEND_SUCCESS) {
        ESP_LOGW(TAG, "esp-now send failed: %d", status);
    }
}

static void wifi_espnow_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    // fix auf Kanal 1 (passt zu deinem Linux-Sniffer)
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, broadcast_addr, 6);
    peer.ifidx   = WIFI_IF_STA;
    peer.channel = 1;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    ESP_LOGI(TAG, "WiFi/ESP-NOW ready");
}

// =====================================================
// GNSS callback (nur bei gültigem RMC → Fix)
// =====================================================
static void on_gnss_fix(const gnss_fix_t *fix)
{
    // 1) Display: Status bleibt "GNSS RX ..." – die Status-Task macht das jetzt
    display_position(fix);

    // 2) merken
    if (xSemaphoreTake(s_fix_mutex, portMAX_DELAY) == pdTRUE) {
        s_last_fix = *fix;
        s_have_fix = true;
        xSemaphoreGive(s_fix_mutex);
    }

    // 3) Frame raussenden
    espnow_frame_t pkt = {
        .dev_id = g_dev_id,
        .svc    = SVC_GPS,
        .dbm    = 0,
        .f1     = (float)fix->lat,
        .f2     = (float)fix->lon,
        .f3     = 0.0f,
        .f4     = 0.0f,
    };
    esp_now_send(broadcast_addr, (uint8_t*)&pkt, sizeof(pkt));
}

// =====================================================
// Task: GNSS-Status (nur: kommen überhaupt NMEA-Daten?)
// =====================================================
static void gnss_status_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(500));

        uint32_t now_ticks  = xTaskGetTickCount();
        uint32_t last_nmea  = gnss_get_last_nmea_tick();   // kommt aus gnss.c

        // Wenn der GNSS-Treiber seit >5s NICHTS mehr gesehen hat → NO GNSS
        if ((now_ticks - last_nmea) * portTICK_PERIOD_MS > GNSS_TIMEOUT_MS) {
            display_status_no_gnss();
        } else {
            // GNSS redet → animierten Status anzeigen
            display_status_rx();
        }
    }
}

// =====================================================
// Task: Heartbeat (solange kein Fix → 0/0 senden)
// =====================================================
static void espnow_heartbeat_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(ESPNOW_HEARTBEAT_MS));
        if (!s_have_fix) {
            espnow_frame_t pkt = {
                .dev_id = g_dev_id,
                .svc    = SVC_GPS,
                .dbm    = 0,
                .f1     = 0.0f,
                .f2     = 0.0f,
                .f3     = 0.0f,
                .f4     = 0.0f,
            };
            esp_now_send(broadcast_addr, (uint8_t*)&pkt, sizeof(pkt));
        }
    }
}

// =====================================================
// app_main
// =====================================================
void app_main(void)
{
    // 1) NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    // 2) WiFi/ESPNOW zuerst
    wifi_espnow_init();

    // 3) Device-ID aus MAC ableiten
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    g_dev_id = fnv1a32(mac, 6);
    ESP_LOGI(TAG, "Device ID: 0x%08X  MAC=%02X:%02X:%02X:%02X:%02X:%02X",
             (unsigned)g_dev_id,
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    // 4) Mutex für letzte Position
    s_fix_mutex = xSemaphoreCreateMutex();

    // 5) GNSS starten (macht Power + UART + Task)
    gnss_init(on_gnss_fix);

    // 6) Display NACH GNSS init (damit unsere Pins „gewinnen“)
    display_init();
    display_set_brightness_percent(50);
    display_fill(0x0000);
    display_status_no_gnss();   // Startzustand

    // 7) Tasks
    xTaskCreate(gnss_status_task,      "gnss_status_task",   2048, NULL, 3, NULL);
    xTaskCreate(espnow_heartbeat_task, "espnow_hb",          2048, NULL, 3, NULL);

    ESP_LOGI(TAG, "system up");
}
