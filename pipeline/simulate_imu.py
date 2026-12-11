#!/usr/bin/env python3
"""
simulate_imu.py — Synthetic 6-DOF MEMS IMU Signal Generator (MPU6050 Noise Profile)

Models realistic wearable micro-posture trajectories (upright sitting, forward slouching,
lateral tilt, sit-to-stand transient, and desk-vibration acceleration artifacts) corrupted by:
  1. Gyroscope initial turn-on bias + slow random-walk thermal drift (deg/s)
  2. Gyroscope & accelerometer white Gaussian measurement noise (MPU6050 datasheet specs)
  3. Non-gravitational linear acceleration bursts (motion artifacts that corrupt pure accel tilt)

Zero external runtime dependency required (pure Python 3 standard library).
Outputs CSV to: data/sample/synthetic_imu_50hz.csv
"""

from __future__ import annotations

import csv
import math
import pathlib
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class ImuNoiseConfig:
    fs_hz: float = 50.0
    duration_s: float = 60.0
    seed: int = 202612
    # MPU6050 typical low-cost MEMS parameters
    gyro_init_bias_dps: float = 0.85       # Initial uncalibrated zero-rate offset (deg/s)
    gyro_rw_sigma_dps: float = 0.006       # Random-walk thermal bias drift step per sample
    gyro_white_sigma_dps: float = 0.18     # Band-limited white noise @ 50Hz DLPF (deg/s)
    accel_white_sigma_g: float = 0.018     # White Gaussian noise on accelerometer (g)


def true_posture_profile(t: float) -> tuple[float, float, str]:
    """
    Returns (true_pitch_deg, true_pitch_rate_dps, posture_label) at timestamp t (seconds).
    Smooth C1 piecewise micro-posture trajectory representing wearable torso/wrist states:
      - [0, 10s):   Static upright baseline (0 deg)
      - [10, 15s):  Smooth lean forward into slouching posture (0 -> +24 deg)
      - [15, 28s):  Sustained forward slouch (+24 deg with subtle respiratory micro-oscillation)
      - [28, 33s):  Return to upright posture (+24 -> 0 deg)
      - [33, 46s):  Dynamic postural sway / active desk work (damped multi-sine +-18 deg)
      - [46, 52s):  Reclined rest posture (0 -> -14 deg)
      - [52, 60s):  Static reclined hold (-14 deg)
    """
    if t < 10.0:
        return 0.4 * math.sin(2.0 * math.pi * 0.25 * t), 0.4 * 2.0 * math.pi * 0.25 * math.cos(2.0 * math.pi * 0.25 * t), "upright_static"
    elif t < 15.0:
        u = (t - 10.0) / 5.0
        angle = 24.0 * 0.5 * (1.0 - math.cos(math.pi * u))
        rate = 24.0 * 0.5 * math.pi / 5.0 * math.sin(math.pi * u)
        return angle, rate, "transition_forward"
    elif t < 28.0:
        resp = 0.8 * math.sin(2.0 * math.pi * 0.22 * (t - 15.0))
        resp_rate = 0.8 * 2.0 * math.pi * 0.22 * math.cos(2.0 * math.pi * 0.22 * (t - 15.0))
        return 24.0 + resp, resp_rate, "slouch_hold"
    elif t < 33.0:
        u = (t - 28.0) / 5.0
        angle = 24.0 * 0.5 * (1.0 + math.cos(math.pi * u))
        rate = -24.0 * 0.5 * math.pi / 5.0 * math.sin(math.pi * u)
        return angle, rate, "transition_recover"
    elif t < 46.0:
        tau = t - 33.0
        w1 = 2.0 * math.pi * 0.35
        w2 = 2.0 * math.pi * 0.80
        angle = 14.0 * math.sin(w1 * tau) + 4.5 * math.sin(w2 * tau)
        rate = 14.0 * w1 * math.cos(w1 * tau) + 4.5 * w2 * math.cos(w2 * tau)
        return angle, rate, "dynamic_sway"
    elif t < 52.0:
        u = (t - 46.0) / 6.0
        angle = -14.0 * 0.5 * (1.0 - math.cos(math.pi * u))
        rate = -14.0 * 0.5 * math.pi / 6.0 * math.sin(math.pi * u)
        return angle, rate, "transition_recline"
    else:
        return -14.0, 0.0, "recline_static"


def linear_motion_artifact_g(t: float, rng: random.Random) -> tuple[float, float]:
    """
    Injects non-gravitational transient linear acceleration bursts (e.g., abrupt chair/wrist impact
    at t in [20, 21.5]s and [38, 40.5]s) to stress-test accelerometer-heavy filters.
    """
    if 20.0 <= t <= 21.5:
        env = math.sin(math.pi * (t - 20.0) / 1.5)
        return 0.32 * env * math.sin(2.0 * math.pi * 4.5 * t) + rng.gauss(0.0, 0.04), 0.18 * env
    if 38.0 <= t <= 40.5:
        env = math.sin(math.pi * (t - 38.0) / 2.5)
        return 0.42 * env * math.cos(2.0 * math.pi * 3.8 * t) + rng.gauss(0.0, 0.05), -0.22 * env
    return 0.0, 0.0


def generate_dataset(out_csv: pathlib.Path, cfg: ImuNoiseConfig = ImuNoiseConfig()) -> list[dict]:
    rng = random.Random(cfg.seed)
    dt = 1.0 / cfg.fs_hz
    n_samples = int(cfg.duration_s * cfg.fs_hz)

    gyro_bias = cfg.gyro_init_bias_dps
    rows: list[dict] = []

    for k in range(n_samples):
        t = k * dt
        true_pitch_deg, true_rate_dps, label = true_posture_profile(t)
        pitch_rad = math.radians(true_pitch_deg)

        # Thermal random-walk drift on gyroscope bias
        gyro_bias += rng.gauss(0.0, cfg.gyro_rw_sigma_dps) + 0.004 * dt

        # Measured gyroscope Y-axis (pitch rate in deg/s)
        gy_dps = true_rate_dps + gyro_bias + rng.gauss(0.0, cfg.gyro_white_sigma_dps)
        gx_dps = rng.gauss(-0.12, cfg.gyro_white_sigma_dps)
        gz_dps = rng.gauss(0.08, cfg.gyro_white_sigma_dps)

        # Gravity projection + transient linear acceleration disturbance + white noise
        art_x, art_z = linear_motion_artifact_g(t, rng)
        ax_g = -math.sin(pitch_rad) + art_x + rng.gauss(0.0, cfg.accel_white_sigma_g)
        ay_g = rng.gauss(0.0, cfg.accel_white_sigma_g)
        az_g = math.cos(pitch_rad) + art_z + rng.gauss(0.0, cfg.accel_white_sigma_g)

        rows.append(
            {
                "timestamp_s": f"{t:.4f}",
                "ax_g": f"{ax_g:.5f}",
                "ay_g": f"{ay_g:.5f}",
                "az_g": f"{az_g:.5f}",
                "gx_dps": f"{gx_dps:.5f}",
                "gy_dps": f"{gy_dps:.5f}",
                "gz_dps": f"{gz_dps:.5f}",
                "true_pitch_deg": f"{true_pitch_deg:.4f}",
                "true_gyro_bias_dps": f"{gyro_bias:.4f}",
                "posture_label": label,
            }
        )

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    return rows


if __name__ == "__main__":
    repo_root = pathlib.Path(__file__).resolve().parents[1]
    target = repo_root / "data" / "sample" / "synthetic_imu_50hz.csv"
    dataset = generate_dataset(target)
    print(f"[simulate_imu] Generated {len(dataset)} samples @ 50Hz -> {target}")
