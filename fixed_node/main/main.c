/*
 * fixed_node/main.c
 * =================
 *   WIFI_MODE_APSTA:
 *     STA → connected to Pi AP on WIFI_CHANNEL for MQTT transport
 *     AP  → hidden, 0-client, WIFI_CHANNEL — anchors ESP-NOW and FTM
 *           to the correct channel even when STA is roaming/reconnecting
 *
 *   The roaming node's FTM responder AP is also on WIFI_CHANNEL.
 *   The fixed node STA performs FTM against that AP by BSSID.
 *   This means BOTH the MQTT STA link and FTM ranging happen on the
 *   same channel — guaranteed alignment.
 *
 * FTM flow
 *   1. ftm_task scans for the roaming node AP once on startup,
 *      then periodically calls esp_wifi_ftm_initiate_session().
 *   2. IDF driver exchanges FTM frames; WIFI_EVENT_FTM_REPORT fires.
 *   3. ftm_event_handler() reads the RTT / distance from the report,
 *      applies the Kalman filter, and enqueues an ftm_report_t.
 *   4. mqtt_publish_task (Core 0) drains both queues (RSSI + FTM) and
 *      publishes JSON to the Pi broker.
 */

#include <string.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"

#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "lwip/ip4_addr.h"

#include "node_config.h"
#include "rssi_filter.h"
#include "ftm_filter.h"
#include "mqtt_reporter.h"

static const char *TAG = "FIXED";

typedef struct __attribute__((packed)) {
    uint8_t  device_id;
    uint32_t sequence;
    uint32_t uptime_ms;
    int8_t   tx_power_dbm;
    uint8_t  checksum;
} beacon_packet_t;

_Static_assert(sizeof(beacon_packet_t) == 11, "Beacon packet size mismatch");

static EventGroupHandle_t s_wifi_eg;
static EventGroupHandle_t s_ftm_eg;
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_FAIL_BIT       BIT1
#define FTM_DONE_BIT        BIT0

static QueueHandle_t  s_rssi_queue = NULL;
static QueueHandle_t  s_ftm_queue  = NULL;

static rssi_kalman_t  s_rssi_kf;
static ftm_kalman_t   s_ftm_kf;

static int  s_wifi_retry = 0;

static uint8_t s_roaming_bssid[6] = ROAMING_NODE_BSSID;

static uint8_t compute_checksum(const beacon_packet_t *pkt)
{
    const uint8_t *b = (const uint8_t *)pkt;
    uint8_t chk = 0;
    for (size_t i = 0; i < sizeof(beacon_packet_t) - 1; i++) chk ^= b[i];
    return chk;
}

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info,
                            const uint8_t *data, int data_len)
{
    if (data_len != sizeof(beacon_packet_t)) return;
    const beacon_packet_t *pkt = (const beacon_packet_t *)data;
    if (compute_checksum(pkt) != pkt->checksum) {
        ESP_LOGW(TAG, "RSSI beacon checksum fail seq=%lu",
                 (unsigned long)pkt->sequence);
        return;
    }

    int8_t rssi_raw = recv_info->rx_ctrl->rssi;
    if (rssi_raw < RSSI_MIN_DBM || rssi_raw > RSSI_MAX_DBM) return;

    float rssi_smooth = rssi_kalman_update(&s_rssi_kf, (float)rssi_raw);

    rssi_report_t report = {
        .node_id      = NODE_ID,
        .node_x       = NODE_X,
        .node_y       = NODE_Y,
        .device_id    = pkt->device_id,
        .sequence     = pkt->sequence,
        .rssi_raw     = rssi_raw,
        .rssi_smooth  = rssi_smooth,
        .ts_ms        = (uint32_t)(esp_timer_get_time() / 1000ULL),
    };

    BaseType_t hp = pdFALSE;
    if (xQueueSendFromISR(s_rssi_queue, &report, &hp) != pdTRUE)
        ESP_LOGW(TAG, "RSSI queue full — drop seq=%lu",
                 (unsigned long)pkt->sequence);
    if (hp) portYIELD_FROM_ISR();
}

static void ftm_event_handler(void *arg, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    if (base != WIFI_EVENT || event_id != WIFI_EVENT_FTM_REPORT) return;

    wifi_event_ftm_report_t *report =
        (wifi_event_ftm_report_t *)event_data;

    BaseType_t hp = pdFALSE;
    xEventGroupSetBitsFromISR(s_ftm_eg, FTM_DONE_BIT, &hp);
    if (hp) portYIELD_FROM_ISR();

    if (report->status != FTM_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "FTM session failed (status=%d)", report->status);
        return;
    }

    float rtt_s   = (float)report->rtt_est * 1e-12f;
    float dist_m  = rtt_s * 3e8f / 2.0f;

    if (dist_m < 0.1f || dist_m > FTM_MAX_DISTANCE_M) {
        ESP_LOGW(TAG, "FTM distance %.2fm out of range — discarding", dist_m);
        return;
    }

    float dist_smooth = ftm_kalman_update(&s_ftm_kf, dist_m);

    ftm_report_t ftm = {
        .node_id       = NODE_ID,
        .node_x        = NODE_X,
        .node_y        = NODE_Y,
        .device_id     = DEVICE_ID_TARGET,
        .rtt_ps        = report->rtt_est,
        .dist_raw_m    = dist_m,
        .dist_smooth_m = dist_smooth,
        .num_frames    = report->ftm_report_num_entries,
        .ts_ms         = (uint32_t)(esp_timer_get_time() / 1000ULL),
    };

    if (xQueueSendFromISR(s_ftm_queue, &ftm, &hp) != pdTRUE)
        ESP_LOGW(TAG, "FTM queue full — dropping measurement");
    if (hp) portYIELD_FROM_ISR();

    ESP_LOGI(TAG, "FTM: RTT=%lluPs → raw=%.2fm smooth=%.2fm (%d frames)",
             (unsigned long long)report->rtt_est, dist_m, dist_smooth,
             report->ftm_report_num_entries);
}

/* ── FTM scan helper ──────────────────────────────────────────────── */
/*
 * FTM initiator requires the target AP to exist in the scan
 * cache before esp_wifi_ftm_initiate_session() is called.
 * Without a prior scan, the driver returns NO_RESPONSE (status=3)
 * even when the responder is physically present.
 *
 * Returns true if the roaming node SSID was found, false otherwise.
 */
static bool ftm_scan_for_responder(void)
{
    wifi_scan_config_t scan_cfg = {
        .ssid        = (uint8_t *)FTM_RESPONDER_SSID,
        .channel     = WIFI_CHANNEL,
        .show_hidden = false,
        .scan_type   = WIFI_SCAN_TYPE_ACTIVE,
    };

    esp_err_t err = esp_wifi_scan_start(&scan_cfg, true); // blocking
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Scan failed: %s", esp_err_to_name(err));
        return false;
    }

    uint16_t count = 0;
    esp_wifi_scan_get_ap_num(&count);
    if (count == 0) {
        ESP_LOGW(TAG, "Scan found 0 APs — roaming node not visible");
        return false;
    }

    wifi_ap_record_t *records = calloc(count, sizeof(wifi_ap_record_t));
    if (!records) return false;

    esp_wifi_scan_get_ap_records(&count, records);

    bool found = false;
    for (uint16_t i = 0; i < count; i++) {
        ESP_LOGI(TAG, "  Scan[%d] SSID=%-20s RSSI=%d BSSID=%02X:%02X:%02X:%02X:%02X:%02X",
                 i, records[i].ssid, records[i].rssi,
                 records[i].bssid[0], records[i].bssid[1], records[i].bssid[2],
                 records[i].bssid[3], records[i].bssid[4], records[i].bssid[5]);

        if (strcmp((char *)records[i].ssid, FTM_RESPONDER_SSID) == 0) {
            found = true;
            ESP_LOGI(TAG, "Roaming node found  RSSI=%d dBm", records[i].rssi);
        }
    }

    free(records);

    if (!found)
        ESP_LOGW(TAG, "Roaming node SSID '%s' not found in scan", FTM_RESPONDER_SSID);

    return found;
}


#define FTM_RESCAN_INTERVAL     10   // re-scan every N sessions

static void ftm_task(void *pv)
{
    ESP_LOGI(TAG, "FTM initiator task started  interval=%dms", FTM_INTERVAL_MS);

    xEventGroupWaitBits(s_wifi_eg, WIFI_CONNECTED_BIT,
                        pdFALSE, pdTRUE, portMAX_DELAY);

    /* Initial scan — must succeed before first FTM session */
    ESP_LOGI(TAG, "FTM: scanning for responder SSID '%s'...", FTM_RESPONDER_SSID);
    int scan_attempts = 0;
    while (!ftm_scan_for_responder()) {
        scan_attempts++;
        ESP_LOGW(TAG, "FTM: responder not found (attempt %d) — retrying in 2s",
                 scan_attempts);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    ESP_LOGI(TAG, "FTM: responder in cache — starting sessions");

    TickType_t last_wake = xTaskGetTickCount();
    int session_count = 0;

    while (1) {
        // Periodic re-scan to refresh cache
        if (session_count > 0 && (session_count % FTM_RESCAN_INTERVAL) == 0) {
            ESP_LOGI(TAG, "FTM: periodic re-scan (session %d)", session_count);
            ftm_scan_for_responder();
        }

        wifi_ftm_initiator_cfg_t ftm_cfg = {
            .resp_mac = ROAMING_NODE_BSSID, 
            .channel = 1,
            .frm_count = FTM_FRAME_COUNT,
            .burst_period = FTM_BURST_PERIOD_MS,
        };
        memcpy(ftm_cfg.resp_mac, s_roaming_bssid, 6);

        xEventGroupClearBits(s_ftm_eg, FTM_DONE_BIT);

        esp_err_t ret = esp_wifi_ftm_initiate_session(&ftm_cfg);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "ftm_initiate_session: %s", esp_err_to_name(ret));
        } else {
            EventBits_t bits = xEventGroupWaitBits(
                s_ftm_eg, FTM_DONE_BIT,
                pdTRUE, pdTRUE,
                pdMS_TO_TICKS(FTM_TIMEOUT_MS));
            if (!(bits & FTM_DONE_BIT))
                ESP_LOGW(TAG, "FTM session timed out");
        }

        session_count++;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(FTM_INTERVAL_MS));
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t base,
                                int32_t event_id, void *event_data)
{
    if (base == WIFI_EVENT) {
        switch (event_id) {
        case WIFI_EVENT_STA_START:
            ESP_LOGI(TAG, "STA started → connecting to Pi AP '%s'", WIFI_SSID);
            esp_wifi_connect();
            break;

        case WIFI_EVENT_STA_DISCONNECTED:
            if (s_wifi_retry < WIFI_MAX_RETRY) {
                ESP_LOGW(TAG, "Disconnected — retry %d/%d",
                         ++s_wifi_retry, WIFI_MAX_RETRY);
                esp_wifi_connect();
            } else {
                ESP_LOGE(TAG, "Max retries reached — restarting");
                esp_restart();
            }
            xEventGroupClearBits(s_wifi_eg, WIFI_CONNECTED_BIT);
            break;

        default:
            break;
        }
    } else if (base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&ev->ip_info.ip));
        s_wifi_retry = 0;
        xEventGroupSetBits(s_wifi_eg, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init(void)
{
    s_wifi_eg = xEventGroupCreate();
    configASSERT(s_wifi_eg);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    // Move the ESP32 AP to 192.168.5.x  
    esp_netif_t *ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    esp_netif_ip_info_t ip_info;
    IP4_ADDR(&ip_info.ip,      192, 168, 5, 1);
    IP4_ADDR(&ip_info.gw,      192, 168, 5, 1);
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);
    esp_netif_dhcps_stop(ap_netif);
    esp_netif_set_ip_info(ap_netif, &ip_info);
    esp_netif_dhcps_start(ap_netif);
    ESP_LOGI(TAG, "ESP32 AP IP set to 192.168.5.1");

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, WIFI_EVENT_FTM_REPORT, ftm_event_handler, NULL, NULL));

    wifi_config_t sta_cfg = {
        .sta = {
            .ssid               = WIFI_SSID,
            .password           = WIFI_PASSWORD,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid           = "ftm-anchor-internal",
            .channel        = WIFI_CHANNEL,
            .password       = "",
            .max_connection = 0,
            .authmode       = WIFI_AUTH_OPEN,
            .ssid_hidden    = 1,
            .ftm_responder  = false,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP,  &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    esp_wifi_set_ps(WIFI_PS_NONE); 
    ESP_LOGI(TAG, "WiFi Power Save disabled for FTM stability.");

    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_eg, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE, pdFALSE, portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "WiFi ready  STA→Pi AP  AP-anchor ch%d", WIFI_CHANNEL);
    } else {
        ESP_LOGE(TAG, "Failed to connect to Pi AP — restarting");
        esp_restart();
    }
}

static void espnow_init(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
    ESP_LOGI(TAG, "ESP-NOW RSSI sniffer active  ch%d", WIFI_CHANNEL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Fixed Node %d  Pos=(%.1f, %.1f)m ===",
             NODE_ID, (double)NODE_X, (double)NODE_Y);

    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);

    s_ftm_eg = xEventGroupCreate();
    configASSERT(s_ftm_eg);

    rssi_kalman_init(&s_rssi_kf,
                     KALMAN_RSSI_INITIAL, KALMAN_RSSI_PROC_VAR, KALMAN_RSSI_MEAS_VAR);
    ftm_kalman_init(&s_ftm_kf,
                    FTM_KALMAN_INITIAL_DIST, FTM_KALMAN_PROC_VAR, FTM_KALMAN_MEAS_VAR);

    wifi_init();

    ESP_ERROR_CHECK(mqtt_reporter_init(&s_rssi_queue, &s_ftm_queue));

    espnow_init();

    xTaskCreatePinnedToCore(
        ftm_task, "ftm_init",
        6144, NULL,
        6,
        NULL,
        0
    );

    ESP_LOGI(TAG, "--- Fixed Node %d Ready (MQTT Disabled) ---", NODE_ID);


    // Just loop forever doing nothing so the task doesn't end
    while(1) { vTaskDelay(portMAX_DELAY); }
}
