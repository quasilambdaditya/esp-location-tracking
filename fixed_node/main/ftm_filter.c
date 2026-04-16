#include "ftm_filter.h"

void ftm_kalman_init(ftm_kalman_t *kf,
                     float initial_dist_m,
                     float process_var,
                     float measure_var)
{
    kf->x = initial_dist_m;
    kf->P = 5.0f;       // Initial uncertainty — relaxed for first few measurements
    kf->Q = process_var;
    kf->R = measure_var;
}

float ftm_kalman_update(ftm_kalman_t *kf, float measurement_m)
{
    float P_pred = kf->P + kf->Q;

    /* Kalman gain */
    float K = P_pred / (P_pred + kf->R);

    kf->x = kf->x + K * (measurement_m - kf->x);
    kf->P = (1.0f - K) * P_pred;

    return kf->x;
}

void ftm_kalman_reset(ftm_kalman_t *kf, float dist_m)
{
    kf->x = dist_m;
    kf->P = 5.0f;
}
