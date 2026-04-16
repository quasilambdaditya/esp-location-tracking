#pragma once
#include <stdint.h>

typedef struct {
    float x;   // State estimate (RSSI in dBm)
    float P;   // Estimate covariance
    float Q;   // Process noise variance
    float R;   // Measurement noise variance
} rssi_kalman_t;

void rssi_kalman_init(rssi_kalman_t *kf,
                      float initial_rssi,
                      float process_var,
                      float measure_var);

float rssi_kalman_update(rssi_kalman_t *kf, float measurement);

void rssi_kalman_reset(rssi_kalman_t *kf, float rssi);
