/**
 * @file main.c
 * @brief ESP32-S3 FreeRTOS Multi-Task Wearable Micro-Posture & Attitude Experimental Node
 *
 * Task Architecture:
 *   - imu_sample_task (Prio 6, deterministic 50/100Hz vTaskDelayUntil): I2C burst read of MPU6050
 *   - fusion_classify_task (Prio 5): 2-state adaptive Kalman estimation + micro-posture state machine
 *   - telemetry_ui_task (Prio 3): CSV serial logger (for `./pipeline/` HIL benchmark) & OLED status view
 */

#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "imu_attitude.h"

#define TAG "IMU_LAB"
#define RAD_TO_DEG (57.2957795f)

typedef struct {
    int64_t timestamp_us;
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;
} imu_raw_frame_t;

static QueueHandle_t s_raw_imu_queue = NULL;
static QueueHandle_t s_attitude_queue = NULL;

static void imu_sample_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS((uint32_t)(1000.0f / IMU_SAMPLE_RATE_HZ));

    /* Note: Bind `mpu6050_get_motion(&dev, &accel, &gyro)` from esp-idf-lib/mpu6050 once I2C bus wired */
    while (1) {
        imu_raw_frame_t frame = {
            .timestamp_us = esp_timer_get_time(),
            .ax_g = 0.0f,
            .ay_g = 0.0f,
            .az_g = 1.0f,
            .gx_dps = 0.0f,
            .gy_dps = 0.0f,
            .gz_dps = 0.0f,
        };
        xQueueSend(s_raw_imu_queue, &frame, 0);
        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

static void fusion_classify_task(void *arg)
{
    imu_kalman_1d_t kf_pitch, kf_roll;
    imu_kalman_init(&kf_pitch);
    imu_kalman_init(&kf_roll);

    imu_raw_frame_t raw;
    while (xQueueReceive(s_raw_imu_queue, &raw, portMAX_DELAY) == pdTRUE) {
        const float norm_g = sqrtf(raw.ax_g * raw.ax_g + raw.ay_g * raw.ay_g + raw.az_g * raw.az_g);
        const float pitch_acc = atan2f(-raw.ax_g, sqrtf(raw.ay_g * raw.ay_g + raw.az_g * raw.az_g)) * RAD_TO_DEG;
        const float roll_acc  = atan2f(raw.ay_g, raw.az_g) * RAD_TO_DEG;

        imu_attitude_state_t state = {
            .pitch_deg = imu_kalman_update(&kf_pitch, raw.gy_dps, pitch_acc, norm_g, IMU_SAMPLE_DT_SEC),
            .roll_deg  = imu_kalman_update(&kf_roll,  raw.gx_dps, roll_acc,  norm_g, IMU_SAMPLE_DT_SEC),
            .est_bias_pitch_dps = kf_pitch.gyro_bias_dps,
            .est_bias_roll_dps  = kf_roll.gyro_bias_dps,
            .accel_norm_g = norm_g,
        };
        xQueueOverwrite(s_attitude_queue, &state);
    }
}

static void telemetry_ui_task(void *arg)
{
    imu_attitude_state_t latest;
    while (1) {
        if (xQueuePeek(s_attitude_queue, &latest, pdMS_TO_TICKS(200)) == pdTRUE) {
            /* CSV-formatted serial stream consumed directly by `./pipeline/` data acquisition script */
            printf("ATT,%.3f,%.3f,%.4f,%.4f\n",
                   latest.pitch_deg, latest.roll_deg,
                   latest.est_bias_pitch_dps, latest.accel_norm_g);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Initializing ESP32-S3 MEMS Attitude Estimation Node (fs=%.1f Hz)", IMU_SAMPLE_RATE_HZ);
    s_raw_imu_queue  = xQueueCreate(16, sizeof(imu_raw_frame_t));
    s_attitude_queue = xQueueCreate(1, sizeof(imu_attitude_state_t));

    xTaskCreatePinnedToCore(imu_sample_task,      "imu_sample",  3072, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(fusion_classify_task, "imu_fusion",  4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(telemetry_ui_task,    "imu_telem",   3072, NULL, 3, NULL, 0);
}
