# AGENTS.md — Engineering Architecture & Collaboration Guidelines

## 1. Project Positioning

`esp32s3-imu-attitude-lab` is an undergraduate research & engineering repository (Central South University, School of Automation) investigating **adaptive sensor fusion, online gyroscope bias estimation, and lightweight micro-posture classification** on resource-constrained wearable MCUs (**ESP32-S3 + FreeRTOS + MPU6050**), coupled with an automated **Python + LLM API research data pipeline**.

## 2. Open-Source Ecosystem Survey & Selection Rationale

Before designing the simulation and firmware stack, mature open-source solutions were evaluated:

| Layer | Candidate Open-Source Projects | License & Footprint | Adoption / Custom Design Decision |
| :--- | :--- | :--- | :--- |
| **ESP-IDF Hardware Drivers** | [`UncleRus/esp-idf-lib`](https://github.com/UncleRus/esp-idf-lib) (`i2cdev` + `mpu6050`) vs. raw `driver/i2c_master` | ISC / MIT, lightweight C components via ESP Component Registry | **Adopted (`idf_component.yml`)**: Battle-tested register abstraction for MPU6050 without heavy vendor DMP binary blobs. |
| **Embedded AHRS / Attitude Fusion** | [`xioTechnologies/Fusion`](https://github.com/xioTechnologies/Fusion) (Madgwick AHRS in C) vs. Custom 2-State Scalar Kalman (`imu_attitude.c`) | MIT, zero dynamic allocation | **Hybrid Reference**: `xioTechnologies/Fusion` serves as the 6-DOF quaternion AHRS reference; a custom `O(1)` 2-state scalar Kalman filter (`~38 FLOPs/sample`) with accelerometer norm-gating is implemented to study explicit 1D pitch/roll gyro-bias observability and `R_eff` covariance inflation under transient motion artifacts. |
| **Python Offline AHRS & Simulation** | [`Mayitzin/ahrs`](https://github.com/Mayitzin/ahrs) (PyPI `ahrs`) vs. Zero-dependency reference evaluator (`pipeline/eval_filters.py`) | MIT | **Complementary**: `ahrs` is listed in `requirements.txt` for extended EKF/Madgwick cross-checking, while `simulate_imu.py` and `eval_filters.py` remain runnable on pure Python 3 stdlib for deterministic CI reproducibility. |

## 3. Repository Structure

```text
esp32s3-imu-attitude-lab/
├── data/sample/synthetic_imu_50hz.csv   # Reproducible 50Hz 6-DOF MEMS noise + drift benchmark dataset
├── docs/figures/filter_benchmark.svg    # Auto-generated 2-panel vector benchmark chart
├── pipeline/
│   ├── simulate_imu.py                  # Physics-based MEMS bias random-walk & motion-artifact generator
│   ├── eval_filters.py                  # Filter evaluator, SVG plotter & C header (`filter_config.h`) exporter
│   ├── step_agent_tune.py               # Stepwise LLM-assisted diagnosis & closed-loop parameter tuning script
│   └── benchmark_report.md              # Auto-generated quantitative evaluation table
└── firmware/
    ├── CMakeLists.txt                   # ESP-IDF v5.x project entry
    ├── idf_component.yml                # Declares `esp-idf-lib/mpu6050` & `esp-idf-lib/i2cdev`
    └── main/
        ├── include/filter_config.h      # Auto-exported filter hyperparameters from `./pipeline/`
        ├── include/imu_attitude.h       # Embedded filter state & API declarations
        ├── imu_attitude.c               # Single-precision FPU 2-state adaptive Kalman implementation
        └── main.c                       # FreeRTOS decoupled tasks (Sample / Fusion / Telemetry)
```

## 4. Verification & Reproducibility Commands

Run the end-to-end simulation, evaluation, SVG chart rendering, and C header export from repository root:

```bash
python pipeline/simulate_imu.py
python pipeline/eval_filters.py
python pipeline/step_agent_tune.py --dry-run
```

For ESP-IDF firmware builds (requires ESP-IDF >= v5.1):

```bash
cd firmware
idf.py set-target esp32s3
idf.py build
```
