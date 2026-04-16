/*
 * fixed_node/ftm_filter.h
 * =======================
 * Scalar Kalman filter for FTM-derived distance measurements.
 * Mirrors the RSSI Kalman in rssi_filter.h but applied to metres.
 */

#pragma once
#include <stdint.h>

typedef struct {
    float x;   // State estimate (distance in metres)
    float P;   // Estimate covariance
    float Q;   // Process noise variance (m²)
    float R;   // Measurement noise variance (m²)
} ftm_kalman_t;

void  ftm_kalman_init(ftm_kalman_t *kf,
                      float initial_dist_m,
                      float process_var,
                      float measure_var);

float ftm_kalman_update(ftm_kalman_t *kf, float measurement_m);

void  ftm_kalman_reset(ftm_kalman_t *kf, float dist_m);
