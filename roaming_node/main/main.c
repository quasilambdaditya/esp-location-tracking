#include <string.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "lwip/ip4_addr.h"

#define WIFI_CHANNEL            1
#define DEVICE_ID               0x01

#define FTM_AP_SSID             "ftm-roaming-01"
#define FTM_AP_PASSWORD         ""
#define FTM_AP_MAX_CONN         4

#define BEACON_INTERVAL_MS      1000
#define TX_POWER_LEVEL          8

static const uint8_t BROADCAST_ADDR[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

static const char *TAG = "ROAMING";

typedef struct __attribute__((packed)) {
    uint8_t  device_id;
    uint32_t sequence;
    uint32_t uptime_ms;
    int8_t   tx_power_dbm;
    uint8_t  checksum; 
} beacon_packet_t;

_Static_assert(sizeof(beacon_packet_t) == 11, "Beacon packet size mismatch");

static uint32_t s_sequence   = 0;
static EventGroupHandle_t s_send_eg;
#define SEND_DONE_BIT BIT0

static uint8_t compute_checksum(const beacon_packet_t *pkt)
{
    const uint8_t *b = (const uint8_t *)pkt;
    uint8_t chk = 0;
    for (size_t i = 0; i < sizeof(beacon_packet_t) - 1; i++) chk ^= b[i];
    return chk;
}

static void espnow_send_cb(const esp_now_send_info_t *info,
                            esp_now_send_status_t status)
{
    BaseType_t hp = pdFALSE;
    xEventGroupSetBitsFromISR(s_send_eg, SEND_DONE_BIT, &hp);
    if (hp) portYIELD_FROM_ISR();

    if (status != ESP_NOW_SEND_SUCCESS)
        ESP_LOGW(TAG, "ESP-NOW send failed");
}

/* ── WiFi init ────────────────────────────────────────────────────── */
/*
 * APSTA mode:
 *   AP  → FTM responder (fixed nodes initiate FTM to this AP)
 *   STA → idle / can be used for OTA or debug; inherits WIFI_CHANNEL
 *
 * Both interfaces share the same physical radio and therefore the same
 * channel. Setting the AP channel pins the STA to that channel too.
 */
static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // Only create the AP interface
    esp_netif_t* ap_netif = esp_netif_create_default_wifi_ap();

    // Set IP for the Roaming AP
    esp_netif_ip_info_t ip_info;
    IP4_ADDR(&ip_info.ip, 192, 168, 6, 1);
    IP4_ADDR(&ip_info.gw, 192, 168, 6, 1);
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);

    esp_netif_dhcps_stop(ap_netif);
    esp_netif_set_ip_info(ap_netif, &ip_info);
    esp_netif_dhcps_start(ap_netif);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    /* CLEAN AP CONFIG */
    wifi_config_t ap_cfg = {
        .ap = {
            .ssid           = FTM_AP_SSID,
            .ssid_len       = sizeof(FTM_AP_SSID) - 1,
            .channel        = WIFI_CHANNEL,
            .password       = FTM_AP_PASSWORD,
            .max_connection = 4,
            .authmode       = WIFI_AUTH_OPEN,
            .ftm_responder  = true,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP)); 
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));

    ESP_ERROR_CHECK(esp_wifi_start());

    esp_wifi_set_ps(WIFI_PS_NONE);

    ESP_LOGI(TAG, "AP MAC: 80:65:99:E9:CE:0F"); 
    ESP_LOGI(TAG, "FTM responder SSID: %s channel: %d (AP-ONLY)", FTM_AP_SSID, WIFI_CHANNEL);
}

static void espnow_init(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));

    esp_now_peer_info_t peer = {
        .channel = WIFI_CHANNEL,
        .ifidx   = WIFI_IF_AP,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, BROADCAST_ADDR, 6);
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    ESP_LOGI(TAG, "ESP-NOW beacon initialised on ch%d (AP interface)", WIFI_CHANNEL);
}

#define TASK_CORE 0

static void beacon_task(void *pv)
{
    ESP_LOGI(TAG, "Beacon task started  interval=%dms  ch=%d",
             BEACON_INTERVAL_MS, WIFI_CHANNEL);

    TickType_t last_wake = xTaskGetTickCount();

    while(1) {
        beacon_packet_t pkt = {
            .device_id    = DEVICE_ID,
            .sequence     = s_sequence++,
            .uptime_ms    = (uint32_t)(esp_timer_get_time() / 1000ULL),
            .tx_power_dbm = (int8_t)(TX_POWER_LEVEL / 4),
        };
        pkt.checksum = compute_checksum(&pkt);

        xEventGroupClearBits(s_send_eg, SEND_DONE_BIT);

        esp_err_t ret = esp_now_send(BROADCAST_ADDR,
                                     (const uint8_t *)&pkt, sizeof(pkt));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_now_send: %s", esp_err_to_name(ret));
        } else {
            xEventGroupWaitBits(s_send_eg, SEND_DONE_BIT,
                                pdTRUE, pdTRUE, pdMS_TO_TICKS(50));
            ESP_LOGD(TAG, "Beacon #%lu sent", (unsigned long)pkt.sequence);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BEACON_INTERVAL_MS));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "========== Roaming Node %d Booting ==========", DEVICE_ID);

    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);

    s_send_eg = xEventGroupCreate();
    configASSERT(s_send_eg);

    wifi_init();
    espnow_init();

    xTaskCreatePinnedToCore(
        beacon_task, "beacon",
        4096, NULL,
        5,          // medium-high priority
        NULL,
        TASK_CORE
    );

    ESP_LOGI(TAG, "========== Roaming Node %d Ready ==========", DEVICE_ID);
    ESP_LOGI(TAG, "FTM responder: active  |  Beacon: %dms interval", BEACON_INTERVAL_MS);

}
