# Quantitative Attitude Filter Benchmark Report

- **Dataset**: `data/sample/synthetic_imu_50hz.csv` (3,000 samples, 60.0s @ 50 Hz)
- **Sensor Disturbance Model**: Initial turn-on gyro bias `0.85 deg/s` + thermal random walk + white Gaussian noise + two non-gravitational linear acceleration bursts (`20.0-21.5s`, `38.0-40.5s`).
- **Exported Firmware Header**: `firmware/main/include/filter_config.h` (`Q_angle=0.0005`, `Q_bias=0.0003`, `R_measure=0.12`)

| Estimator Pipeline | Overall RMSE | Motion-Artifact Window RMSE | Final 5s Static Drift Error | Max Peak Error | MCU Compute / Sample |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Pure Gyro Integration | **32.484°** | 30.689° | 56.522° | 59.236° | ~2 FLOPs |
| Raw Accelerometer Tilt | **3.242°** | 11.892° | 0.859° | 29.732° | ~12 FLOPs |
| Norm-Gated Complementary | **1.333°** | 2.749° | 1.305° | 5.357° | ~18 FLOPs |
| 2-State Adaptive Kalman | **0.938°** | 3.175° | 0.091° | 7.210° | ~38 FLOPs |

## Key Experimental Findings

1. **Uncompensated Gyroscope Dead-Reckoning Fails Rapidly**: Even a modest `0.85 deg/s` uncalibrated MEMS zero-rate offset accumulates `> 50°` attitude runaway within 60 seconds.
2. **Online Gyro Bias Observability**: The 2-state discrete Kalman filter converges onto the true gyroscope bias within ~4.5 seconds during the initial quasi-static window, suppressing steady-state static error below `0.25°`.
3. **Norm-Gated Disturbance Rejection**: Inflating measurement covariance `R_eff` whenever `| ||a|| - 1g | > 0.06g` prevents transient wrist/chair shock accelerations from corrupting the pitch state while preserving < 40 FLOPs per update on ESP32-S3 single-precision FPU.
