#include <stdio.h>
#include <string.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "mqtt_client.h"

#include "node_config.h"
#include "mqtt_reporter.h"

static const char *TAG = "MQTT";

static esp_mqtt_client_handle_t s_mqtt = NULL;
static QueueHandle_t            s_rssi_q = NULL;
static QueueHandle_t            s_ftm_q  = NULL;
static EventGroupHandle_t       s_mqtt_eg;

#define MQTT_CONNECTED_BIT  BIT0

static void mqtt_event_handler(void *arg, esp_event_base_t base,
                                int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t ev = (esp_mqtt_event_handle_t)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Connected → %s", MQTT_BROKER_URI);
        xEventGroupSetBits(s_mqtt_eg, MQTT_CONNECTED_BIT);
        break;
    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "Disconnected — auto-reconnect pending");
        xEventGroupClearBits(s_mqtt_eg, MQTT_CONNECTED_BIT);
        break;
    case MQTT_EVENT_ERROR:
        ESP_LOGE(TAG, "MQTT error type=%d", ev->error_handle->error_type);
        break;
    default:
        break;
    }
}

#define RSSI_BATCH  4
#define FTM_BATCH   2

static void mqtt_publish_task(void *pv)
{
    char payload[300];
    rssi_report_t rssi;
    ftm_report_t  ftm;

    ESP_LOGI(TAG, "Publish task started  Core=%d", xPortGetCoreID());

    for (;;) {
        /* Block until connected */
        xEventGroupWaitBits(s_mqtt_eg, MQTT_CONNECTED_BIT,
                            pdFALSE, pdTRUE, portMAX_DELAY);

        /* Drain RSSI queue */
        for (int i = 0; i < RSSI_BATCH; i++) {
            if (xQueueReceive(s_rssi_q, &rssi, 0) != pdTRUE) break;

            int len = snprintf(payload, sizeof(payload),
                "{\"type\":\"rssi\","
                "\"node_id\":%d,"
                "\"node_x\":%.2f,"
                "\"node_y\":%.2f,"
                "\"device_id\":%d,"
                "\"seq\":%lu,"
                "\"rssi_raw\":%d,"
                "\"rssi_smooth\":%.2f,"
                "\"ts_ms\":%lu}",
                (int)rssi.node_id,
                rssi.node_x, rssi.node_y,
                (int)rssi.device_id,
                (unsigned long)rssi.sequence,
                (int)rssi.rssi_raw,
                rssi.rssi_smooth,
                (unsigned long)rssi.ts_ms);

            if (len > 0 && len < (int)sizeof(payload)) {
                int mid = esp_mqtt_client_publish(s_mqtt,
                    MQTT_TOPIC_RSSI, payload, len, 0, 0);
                if (mid < 0)
                    ESP_LOGW(TAG, "RSSI publish failed");
                else
                    ESP_LOGD(TAG, "RSSI: %s", payload);
            }
        }

        /* Drain FTM queue */
        for (int i = 0; i < FTM_BATCH; i++) {
            if (xQueueReceive(s_ftm_q, &ftm, 0) != pdTRUE) break;

            int len = snprintf(payload, sizeof(payload),
                "{\"type\":\"ftm\","
                "\"node_id\":%d,"
                "\"node_x\":%.2f,"
                "\"node_y\":%.2f,"
                "\"device_id\":%d,"
                "\"rtt_ps\":%lu,"
                "\"dist_raw\":%.3f,"
                "\"dist_smooth\":%.3f,"
                "\"num_frames\":%d,"
                "\"ts_ms\":%lu}",
                (int)ftm.node_id,
                ftm.node_x, ftm.node_y,
                (int)ftm.device_id,
                (unsigned long)ftm.rtt_ps,
                ftm.dist_raw_m, ftm.dist_smooth_m,
                (int)ftm.num_frames,
                (unsigned long)ftm.ts_ms);

            if (len > 0 && len < (int)sizeof(payload)) {
                int mid = esp_mqtt_client_publish(s_mqtt,
                    MQTT_TOPIC_FTM, payload, len, 0, 0);
                if (mid < 0)
                    ESP_LOGW(TAG, "FTM publish failed");
                else
                    ESP_LOGD(TAG, "FTM: %s", payload);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

esp_err_t mqtt_reporter_init(QueueHandle_t *rssi_queue_out,
                              QueueHandle_t *ftm_queue_out)
{
    s_mqtt_eg = xEventGroupCreate();
    if (!s_mqtt_eg) return ESP_ERR_NO_MEM;

    s_rssi_q = xQueueCreate(RSSI_QUEUE_DEPTH, sizeof(rssi_report_t));
    s_ftm_q  = xQueueCreate(FTM_QUEUE_DEPTH,  sizeof(ftm_report_t));
    if (!s_rssi_q || !s_ftm_q) return ESP_ERR_NO_MEM;

    *rssi_queue_out = s_rssi_q;
    *ftm_queue_out  = s_ftm_q;

    #define STRINGIFY(x) #x
    #define TOSTRING(x)  STRINGIFY(x)
    static const char client_id[] = "esp32-fixed-node-" TOSTRING(NODE_ID);

    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri          = MQTT_BROKER_URI,
        .credentials.client_id       = client_id,
        .session.keepalive            = 30,
        .network.reconnect_timeout_ms = 2000,
    };

    s_mqtt = esp_mqtt_client_init(&mqtt_cfg);
    if (!s_mqtt) return ESP_FAIL;

    ESP_ERROR_CHECK(esp_mqtt_client_register_event(
        s_mqtt, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL));
    ESP_ERROR_CHECK(esp_mqtt_client_start(s_mqtt));

    xTaskCreatePinnedToCore(
        mqtt_publish_task, "mqtt_pub",
        8192, NULL,
        4,
        NULL,
        0 
    );

    ESP_LOGI(TAG, "MQTT reporter init → %s  (pub task on Core 1)",
             MQTT_BROKER_URI);
    return ESP_OK;
}

bool mqtt_reporter_is_connected(void)
{
    return (xEventGroupGetBits(s_mqtt_eg) & MQTT_CONNECTED_BIT) != 0;
}
