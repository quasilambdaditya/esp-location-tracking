#pragma once
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_err.h"

typedef struct {
    uint8_t  node_id;
    float    node_x;
    float    node_y;
    uint8_t  device_id;
    uint32_t sequence;
    int8_t   rssi_raw;
    float    rssi_smooth;
    uint32_t ts_ms;
} rssi_report_t;

typedef struct {
    uint8_t  node_id;
    float    node_x;
    float    node_y;
    uint8_t  device_id;
    uint32_t rtt_ps;          // raw RTT in picoseconds
    float    dist_raw_m;      // distance from RTT (unfiltered)
    float    dist_smooth_m;   // Kalman-filtered distance
    uint8_t  num_frames;      // FTM frames used in this measurement
    uint32_t ts_ms;
} ftm_report_t;

esp_err_t mqtt_reporter_init(QueueHandle_t *rssi_queue_out,
                              QueueHandle_t *ftm_queue_out);

bool mqtt_reporter_is_connected(void);
