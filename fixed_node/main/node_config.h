#pragma once
#include <stdbool.h>

#define NODE_ID     0       
#define NODE_X      0.0f
#define NODE_Y      0.0f

#define WIFI_CHANNEL    1

#define WIFI_SSID       "esp32-location-net"
#define WIFI_PASSWORD   "locationmesh123"
#define WIFI_MAX_RETRY  10

#define MQTT_BROKER_URI     "mqtt://192.168.4.1:1883"
#define MQTT_TOPIC_RSSI     "location/rssi"
#define MQTT_TOPIC_FTM      "location/ftm"
#define MQTT_CLIENT_ID      "esp32-fixed-" #NODE_ID

#define ROAMING_NODE_BSSID      {0x80, 0x65, 0x99, 0xE9, 0xCE, 0x0F} 
#define FTM_RESPONDER_SSID      "ftm-roaming-01"                                                                    
#define DEVICE_ID_TARGET        0x01    // device_id in beacon packets

#define FTM_FRAME_COUNT         16


#define FTM_BURST_PERIOD_MS     2  // time between each burst og 16 frames, 2 -> 200ms

/*
 * FTM_INTERVAL_MS: how often this node initiates a new FTM session.
 *   With 4 fixed nodes, stagger by NODE_ID * STAGGER_MS to avoid
 *   collisions on the air.  E.g. node 0 → 0ms, node 1 → 250ms, etc.
 */
#define FTM_INTERVAL_MS         (1000 + NODE_ID * 250)

#define FTM_TIMEOUT_MS          2000

#define FTM_MAX_DISTANCE_M      30.0f  // distances larger than this are garbage

#define FTM_KALMAN_INITIAL_DIST     2.0f    // initial estimate
#define FTM_KALMAN_PROC_VAR         0.1f    // how fast distance can change 
#define FTM_KALMAN_MEAS_VAR         0.25f   // FTM measurement noise ~0.5 std dev

#define KALMAN_RSSI_INITIAL         -70.0f
#define KALMAN_RSSI_PROC_VAR        0.5f
#define KALMAN_RSSI_MEAS_VAR        9.0f    // ~3 dBm std dev
#define RSSI_MIN_DBM                -100
#define RSSI_MAX_DBM                -20

#define FILTER_BY_MAC               false

#define RSSI_QUEUE_DEPTH            32
#define FTM_QUEUE_DEPTH             16
