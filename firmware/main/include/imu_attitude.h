/**
 * @file imu_attitude.h
 * @brief Lightweight single-precision 2-state Kalman & norm-gated complementary attitude estimators
 *        for resource-constrained ESP32-S3 wearable nodes.
 */

#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include <stdint.h>
#include "filter_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float angle_deg;      /* Estimated tilt angle (deg) */
    float gyro_bias_dps;  /* Online estimated gyroscope zero-rate bias (deg/s) */
    float P[2][2];        /* 2x2 error covariance matrix */
} imu_kalman_1d_t;

typedef struct {
    float pitch_deg;
    float roll_deg;
    float est_bias_pitch_dps;
    float est_bias_roll_dps;
    float accel_norm_g;
} imu_attitude_state_t;

void imu_kalman_init(imu_kalman_1d_t *kf);

float imu_kalman_update(
    imu_kalman_1d_t *kf,
    float gyro_rate_dps,
    float accel_angle_deg,
    float accel_norm_g,
    float dt_sec
);

#ifdef __cplusplus
}
#endif

#endif /* IMU_ATTITUDE_H */
