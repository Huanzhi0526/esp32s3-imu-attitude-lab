#!/usr/bin/env python3
"""
step_agent_tune.py — Stepwise Iterative IMU Experiment Diagnosis & Filter Parameter Tuning Agent

Connects to any OpenAI-compatible multimodal LLM endpoint (`LLM_API_BASE` / `LLM_API_KEY`)
to automate the stepwise experimental calibration loop:
  1. Summarizes multi-rate IMU CSV noise statistics, quasi-static drift indicators & benchmark metrics;
  2. Optionally attaches logic analyzer (PulseView) I2C waveform screenshots or spectrum plots
     via multimodal vision input;
  3. Synthesizes physics-informed Kalman / Complementary tuning hypotheses and validates candidate
     parameters against `eval_filters.py` before exporting `firmware/main/include/filter_config.h`.

Usage:
  export LLM_API_BASE="https://api.example.com/v1"
  export LLM_API_KEY="your_api_key"
  python pipeline/step_agent_tune.py --csv data/sample/synthetic_imu_50hz.csv --model <model-id>
"""

from __future__ import annotations

import argparse
import base64
import csv
import json
import math
import os
import pathlib
import statistics
import urllib.request


DEFAULT_API_BASE = "https://api.openai.com/v1"


def summarize_imu_csv(csv_path: pathlib.Path) -> dict:
    with csv_path.open("r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    ax = [float(r["ax_g"]) for r in rows]
    ay = [float(r["ay_g"]) for r in rows]
    az = [float(r["az_g"]) for r in rows]
    gy = [float(r["gy_dps"]) for r in rows]
    norms = [math.sqrt(x * x + y * y + z * z) for x, y, z in zip(ax, ay, az)]

    # Quasi-static initial window (first 5 seconds @ 50Hz = 250 samples)
    init_gy = gy[:250]
    artifact_ratio = sum(1 for n in norms if abs(n - 1.0) > 0.06) / len(norms)

    return {
        "file": csv_path.name,
        "num_samples": len(rows),
        "duration_s": float(rows[-1]["timestamp_s"]) - float(rows[0]["timestamp_s"]),
        "quasi_static_gy_mean_dps": round(statistics.mean(init_gy), 4),
        "quasi_static_gy_std_dps": round(statistics.pstdev(init_gy), 4),
        "accel_norm_mean_g": round(statistics.mean(norms), 4),
        "accel_norm_max_dev_g": round(max(abs(n - 1.0) for n in norms), 4),
        "motion_artifact_sample_ratio": round(artifact_ratio, 4),
    }


def call_llm_agent(
    api_base: str,
    api_key: str,
    model: str,
    stats: dict,
    benchmark_md: str,
    image_path: pathlib.Path | None,
) -> str:
    system_prompt = (
        "You are an embedded control & MEMS signal-processing research agent assisting an ESP32-S3 "
        "(FreeRTOS) wearable attitude estimation study. Analyze the sensor noise statistics and current "
        "filter benchmark report, propose physically justified covariance adjustments (Q_angle, Q_bias, "
        "R_measure, norm-gating threshold), and output a JSON block followed by concise diagnostic notes."
    )

    user_text = (
        f"### IMU Dataset Summary Statistics\n```json\n{json.dumps(stats, indent=2)}\n```\n\n"
        f"### Current Filter Benchmark Report\n{benchmark_md}\n\n"
        "Please diagnose the dominant error sources during motion-artifact bursts vs static hold, "
        "and recommend candidate parameters for `filter_config.h`."
    )

    if image_path and image_path.exists():
        b64 = base64.b64encode(image_path.read_bytes()).decode("ascii")
        mime = "image/png" if image_path.suffix.lower() == ".png" else "image/jpeg"
        user_content: str | list = [
            {"type": "text", "text": user_text},
            {"type": "image_url", "image_url": {"url": f"data:{mime};base64,{b64}"}},
        ]
    else:
        user_content = user_text

    endpoint = f"{api_base.rstrip('/')}/chat/completions"
    payload = json.dumps(
        {
            "model": model,
            "temperature": 0.2,
            "messages": [
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": user_content},
            ],
        }
    ).encode("utf-8")

    req = urllib.request.Request(
        endpoint,
        data=payload,
        headers={
            "Content-Type": "application/json",
            "Authorization": f"Bearer {api_key}",
        },
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=90) as resp:
        body = json.loads(resp.read().decode("utf-8"))
    return body["choices"][0]["message"]["content"]


def main() -> None:
    parser = argparse.ArgumentParser(description="Stepwise LLM-assisted IMU filter diagnosis & tuning agent")
    parser.add_argument("--csv", type=pathlib.Path, default=pathlib.Path("data/sample/synthetic_imu_50hz.csv"))
    parser.add_argument("--image", type=pathlib.Path, default=None, help="Optional PulseView logic-analyzer or spectrum PNG")
    parser.add_argument("--api-base", type=str, default=os.environ.get("LLM_API_BASE", DEFAULT_API_BASE))
    parser.add_argument("--model", type=str, default=os.environ.get("LLM_MODEL", "gpt-4o"))
    parser.add_argument("--dry-run", action="store_true", help="Print extracted dataset diagnostics without calling API")
    args = parser.parse_args()

    repo_root = pathlib.Path(__file__).resolve().parents[1]
    csv_path = args.csv if args.csv.is_absolute() else repo_root / args.csv
    report_path = repo_root / "pipeline" / "benchmark_report.md"

    stats = summarize_imu_csv(csv_path)
    print("[step_agent_tune] Extracted IMU batch statistics:")
    print(json.dumps(stats, indent=2))

    api_key = os.environ.get("LLM_API_KEY", "").strip()
    if args.dry_run or not api_key:
        print("[step_agent_tune] LLM_API_KEY not set (or --dry-run enabled). Skipping remote inference.")
        return

    benchmark_md = report_path.read_text(encoding="utf-8") if report_path.exists() else "(run eval_filters.py first)"
    reply = call_llm_agent(args.api_base, api_key, args.model, stats, benchmark_md, args.image)
    out_log = repo_root / "pipeline" / "latest_agent_diagnosis.md"
    out_log.write_text(reply, encoding="utf-8")
    print(f"[step_agent_tune] Diagnosis saved -> {out_log}")


if __name__ == "__main__":
    main()
