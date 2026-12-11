/**
 * @file imu_attitude.c
 * @brief O(1) scalar 2-state discrete Kalman filter with accelerometer norm-gating
 *        for linear acceleration artifact rejection on ESP32-S3 hardware FPU.
 */

#include "imu_attitude.h"
#include <math.h>

void imu_kalman_init(imu_kalman_1d_t *kf)
{
    kf->angle_deg = 0.0f;
    kf->gyro_bias_dps = 0.0f;
    kf->P[0][0] = 1.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 1.0f;
}

float imu_kalman_update(
    imu_kalman_1d_t *kf,
    float gyro_rate_dps,
    float accel_angle_deg,
    float accel_norm_g,
    float dt_sec)
{
    /* 1. Time Update (A-priori State & Covariance Prediction) */
    const float unbiased_rate = gyro_rate_dps - kf->gyro_bias_dps;
    kf->angle_deg += dt_sec * unbiased_rate;

    kf->P[0][0] += dt_sec * (dt_sec * kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + IMU_KF_Q_ANGLE);
    kf->P[0][1] -= dt_sec * kf->P[1][1];
    kf->P[1][0] -= dt_sec * kf->P[1][1];
    kf->P[1][1] += IMU_KF_Q_BIAS * dt_sec;

    /* 2. Norm-Gated Measurement Noise Inflation under Transient Motion Artifacts */
    const float norm_dev = fabsf(accel_norm_g - 1.0f);
    float r_eff = IMU_KF_R_MEASURE;
    if (norm_dev > IMU_KF_ARTIFACT_GATE_G) {
        const float scaled = norm_dev / 0.10f;
        r_eff = IMU_KF_R_MEASURE * (1.0f + IMU_KF_ARTIFACT_R_SCALE * scaled * scaled);
    }

    /* 3. Measurement Update (Kalman Gain & Innovation Correction) */
    const float s_cov = kf->P[0][0] + r_eff;
    const float k0 = kf->P[0][0] / s_cov;
    const float k1 = kf->P[1][0] / s_cov;

    const float innovation = accel_angle_deg - kf->angle_deg;
    kf->angle_deg += k0 * innovation;
    kf->gyro_bias_dps += k1 * innovation;

    const float p00_prev = kf->P[0][0];
    const float p01_prev = kf->P[0][1];
    kf->P[0][0] -= k0 * p00_prev;
    kf->P[0][1] -= k0 * p01_prev;
    kf->P[1][0] -= k1 * p00_prev;
    kf->P[1][1] -= k1 * p01_prev;

    return kf->angle_deg;
}
