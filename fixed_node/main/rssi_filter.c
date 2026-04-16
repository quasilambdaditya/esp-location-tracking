#include "rssi_filter.h"

void rssi_kalman_init(rssi_kalman_t *kf,
                      float initial_rssi,
                      float process_var,
                      float measure_var)
{
    kf->x = initial_rssi;
    kf->P = 10.0f;          // Initial uncertainty — high until first updates
    kf->Q = process_var;
    kf->R = measure_var;
}

float rssi_kalman_update(rssi_kalman_t *kf, float measurement)
{
    // Predict step
    float P_pred = kf->P + kf->Q;

    // Kalman gain
    float K = P_pred / (P_pred + kf->R);

    // Update step
    kf->x = kf->x + K * (measurement - kf->x);
    kf->P = (1.0f - K) * P_pred;

    return kf->x;
}

void rssi_kalman_reset(rssi_kalman_t *kf, float rssi)
{
    kf->x = rssi;
    kf->P = 10.0f;
}
