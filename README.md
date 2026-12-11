# ESP32-S3 Wearable MEMS IMU Attitude & Micro-Posture Lab

> **资源受限端侧（ESP32-S3 + FreeRTOS）下低成本 MEMS 惯性传感器自适应滤波与人体微姿态状态估计实验平台**  
> *Adaptive Sensor Fusion, Online Gyroscope Bias Tracking & Automated LLM-Assisted Calibration Pipeline for Low-Power Wearable Nodes*

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Platform: ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3%20(ESP--IDF%20v5.x)-red.svg)](firmware/)
[![RTOS: FreeRTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20Multi--Task-green.svg)](firmware/main/main.c)
[![Pipeline: Python 3](https://img.shields.io/badge/Simulation%20%26%20Pipeline-Python%203.10+-yellow.svg)](pipeline/)

---

## 1. 研究背景与核心科学问题 (Motivation & Problem Statement)

在低功耗可穿戴人体姿态监测终端中，以 **MPU6050** 为代表的百元内消费级 MEMS 惯性测量单元（6-DOF IMU）存在两类典型物理退化：
1. **陀螺仪零偏温漂（Zero-Rate Offset & Thermal Random Walk）**：未校准初始零偏（通常 `0.5°/s ~ 2.0°/s`）与随温度慢变的随机游走会导致纯角速度积分在 1 分钟内发散超过 `50°`；
2. **非重力运动加速度伪影（Linear Acceleration Artifacts）**：人体起坐冲击、桌面敲击或肢体摆动引入瞬态线性加速度（$\|\mathbf{a}\| \neq 1g$），直接污染基于重力矢量投影的加速度计倾角观测。

本课题聚焦于 **MCU 算力（< 10 ms 端侧延迟、< 32 KB RAM）与微安/毫安级休眠功耗约束** 下，探索**范数门控自适应卡尔曼滤波（Norm-Gated 2-State Kalman Filter）**与**自动化实验数据分析闭环（Python 仿真寻优 → 自动生成端侧 C 头文件 `filter_config.h` → 串口硬件在环验证）**。

---

## 2. 预研数值仿真基线与定量评测 (Pre-Study Simulation Benchmark)

在硬件多工况大规模采样前，仓库构建了符合 MPU6050 数据手册噪声特性的 60 秒多姿态测试集（[`data/sample/synthetic_imu_50hz.csv`](data/sample/synthetic_imu_50hz.csv)，50 Hz 共 3,000 帧，涵盖静坐、前倾驼背保持、动态摆动、后仰静置，以及 `20.0–21.5s` 和 `38.0–40.5s` 两段强线性运动加速度冲击伪影）：

![ESP32-S3 MEMS IMU Attitude Filter Benchmark](docs/figures/filter_benchmark.svg)

### 定量误差与端侧算力开销对比（由 `pipeline/eval_filters.py` 实测生成）

| 状态估计管线 (Estimator) | 全程姿态 RMSE | 运动伪影窗口 RMSE | 末段 5s 静态稳态误差 | 最大峰值误差 | 单步端侧计算量 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Pure Gyro Integration**（纯陀螺仪积分） | `32.484°` | `30.689°` | `56.522°` | `59.236°` | ~2 FLOPs |
| **Raw Accelerometer Tilt**（纯加速度计倾角） | `3.242°` | `11.892°` | `0.859°` | `29.732°` | ~12 FLOPs |
| **Norm-Gated Complementary**（范数门控互补滤波） | `1.333°` | `2.749°` | `1.305°` | `5.357°` | ~18 FLOPs |
| **2-State Adaptive Kalman**（双状态自适应卡尔曼） | **`0.938°`** | `3.175°` | **`0.091°`** | `7.210°` | ~38 FLOPs |

> **关键结论**：双状态卡尔曼滤波器通过联合估计姿态角与陀螺仪零偏 $\mathbf{x}_k = [\theta_k, b_{g,k}]^\top$，在开机前 4.5 秒准静态窗口内即可在线收敛真实零偏，将稳态漂移压低至 **`0.091°`**（相比固定互补滤波降低一个数量级），且每次更新仅需约 **38 次单精度浮点运算**，非常适合在 ESP32-S3 硬件 FPU 上高主频或降频实时运行。

---

## 3. 系统架构与自动化科研管线 (System Architecture)

```text
+-----------------------------------------------------------------------------------+
|                    ESP32-S3 Wearable Node (FreeRTOS / ESP-IDF)                    |
|                                                                                   |
|  [MPU6050 6-Axis IMU] --(I2C 400kHz)--> [imu_sample_task (Prio 6, 50/100Hz)]      |
|           |                                        | (FreeRTOS Queue)             |
|  [24MHz Logic Analyzer]                            v                              |
|  (PulseView I2C Trace)                 [fusion_classify_task (Prio 5)]            |
|                                        (2-State Kalman + filter_config.h)         |
|                                                    |                              |
|                                                    v                              |
|                                        [telemetry_ui_task (Prio 3)]               |
|                                        (0.96" OLED + BLE Notify + UART CSV)       |
+----------------------------------------------------|------------------------------+
                                                     | UART Raw / Attitude CSV Logs
                                                     v
+-----------------------------------------------------------------------------------+
|               Host Automated Research Pipeline (./pipeline/ + LLM Agent)          |
|                                                                                   |
|  ./data/raw/*.csv  --->  eval_filters.py  --->  docs/figures/filter_benchmark.svg |
|  PulseView PNG     --->  step_agent_tune.py ->  firmware/.../filter_config.h      |
+-----------------------------------------------------------------------------------+
```

---

## 4. 硬件实验平台与开源复用选型 (Hardware Testbed & Open-Source Stack)

### 硬件组成清单 (Hardware BOM)
- **主控 MCU**：`ESP32-S3-DevKitC`（双核 Xtensa LX7 @ 240 MHz，带单精度 FPU、BLE 5.0 与 Light Sleep 低功耗管理）
- **惯性传感**：`MPU6050` 六轴 MEMS 传感器模块（I2C 接口，三轴加速度计 + 三轴陀螺仪）
- **状态交互与信号诊断**：`0.96 寸 SSD1306 I2C OLED` + 微动按键 + `24MHz 8 通道 USB 逻辑分析仪`（PulseView 时序抓取与异常诊断）

### 开源生态检索与技术选型
- **底层外设驱动**：通过 ESP Component Manager 复用成熟开源组件 [`UncleRus/esp-idf-lib`](https://github.com/UncleRus/esp-idf-lib)（`i2cdev` + `mpu6050`），避免依赖闭源 DMP 二进制库，保证寄存器采样周期完全透明可控；
- **姿态融合参考**：参考 [`xioTechnologies/Fusion`](https://github.com/xioTechnologies/Fusion) 与 Python [`Mayitzin/ahrs`](https://github.com/Mayitzin/ahrs) 开源姿态库设计基准对照，并针对 1D/2D 躯干倾角零偏可观性自研零动态内存分配的 `imu_attitude.c` 轻量级滤波器。

---

## 5. 四阶段实验推进路线 (Experimental Roadmap)

- [x] **Phase 0 — 物理噪声建模与数值仿真基线**：完成陀螺仪随机游走温漂 + 运动加速度伪影合成器（`simulate_imu.py`）、四种姿态估计算法评测与 C 头文件自动导出链路（`eval_filters.py`），搭建分步迭代自动化诊断调参脚本骨架（`step_agent_tune.py`）。
- [ ] **Phase 1 — 外设驱动联调与逻辑分析仪时序核验**：完成 ESP-IDF 下 MPU6050 确定性周期采样、SSD1306 OLED 实时倾角显示及 24MHz 逻辑分析仪 I2C 波形校验。
- [ ] **Phase 2 — FreeRTOS 多任务解耦与多工况数据集构建**：打通串口 CSV 高速采集，构建 6 类典型日常静动态微姿态（端坐、前倾驼背、侧倾、后仰、起立过渡、桌面干扰）600+ 组实测时序数据集并脱敏开源。
- [ ] **Phase 3 — 自动化闭环参数寻优与轻量分类部署**：利用多模态大模型 API 批量诊断异常段、分步迭代滤波/阈值分类参数并自动回写 `filter_config.h` 上板实测。
- [ ] **Phase 4 — BLE 遥测与低功耗优化**：引入动态调频（DFS）与 FreeRTOS Tickless Idle / Light Sleep 静止唤醒机制，完成待机与工作电流对比测试。

---

## 6. 快速复现指南 (Quick Start)

无需任何第三方库（纯 Python 3.10+ 标准库即可直接运行完整仿真与出图管线）：

```bash
# 1. 生成 50Hz 带温漂与运动冲击伪影的 6-DOF IMU 测试集 (3000 帧)
python pipeline/simulate_imu.py

# 2. 运行四种滤波器对比评测，自动生成 SVG 矢量图、评测报告与端侧 C 参数头文件
python pipeline/eval_filters.py

# 3. 提取数据集噪声统计特征（配置 LLM_API_KEY 与兼容接口地址后可执行自动化诊断与分步调参）
python pipeline/step_agent_tune.py --dry-run
```

端侧 ESP-IDF 固件编译（需安装 ESP-IDF v5.1+）：

```bash
cd firmware
idf.py set-target esp32s3
idf.py build
```

---

## License & Acknowledgements

Released under the [MIT License](LICENSE). Maintained by **Huanzhi** (School of Automation, Central South University).
