#!/usr/bin/env python3
"""Compare current deck horizontal velocity sources and simple fixed fusion on frozen development bags.

Ground Truth is used only for offline scoring. The online controller is not modified.
The raw deck GNSS velocity is world ENU and is converted to local NED as [North, East]=[y, x].

The fixed fusion candidate is

    v_fused = alpha * v_gnss + (1 - alpha) * v_aruco_kf

with one global alpha selected from the pre-registered grid. The candidate must be fresh,
use the same alpha for all development episodes, improve the worst episode P95 by at least
20% relative to the ArUco KF, and achieve worst episode P95 <= 0.20 m/s before any online
shadow integration is allowed.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from evaluate_deck_motion_shadow import load_ros_modules

GNSS_TOPIC = "/deck/gps/velocity"
KF_TOPIC = "/landing/estimated_deck_odometry"
PAIR_TOLERANCE_S = 0.12
ALPHA_GRID = (0.0, 0.25, 0.5, 0.75, 1.0)
MINIMUM_COVERAGE = 0.95
MINIMUM_WORST_P95_IMPROVEMENT_FRACTION = 0.20
MAXIMUM_WORST_P95_MPS = 0.20


@dataclass(frozen=True)
class TimedVector2:
    time_s: float
    x: float
    y: float


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def nearest(samples: Sequence[TimedVector2], time_s: float) -> TimedVector2 | None:
    if not samples:
        return None
    times = [sample.time_s for sample in samples]
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda candidate: abs(times[candidate] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def load_velocity_topics(bag_path: Path, states: Sequence[tuple[float, str]]) -> tuple[list[TimedVector2], list[TimedVector2]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    missing = {GNSS_TOPIC, KF_TOPIC} - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in (GNSS_TOPIC, KF_TOPIC)}
    gnss: list[TimedVector2] = []
    kf: list[TimedVector2] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == GNSS_TOPIC:
            # Simulator publishes world ENU [East, North, Up].
            x = float(message.twist.linear.y)
            y = float(message.twist.linear.x)
        else:
            x = float(message.twist.twist.linear.x)
            y = float(message.twist.twist.linear.y)
        if math.isfinite(x) and math.isfinite(y):
            sample = TimedVector2(time_s, x, y)
            (gnss if topic == GNSS_TOPIC else kf).append(sample)
    gnss.sort(key=lambda sample: sample.time_s)
    kf.sort(key=lambda sample: sample.time_s)
    return gnss, kf


def evaluate_episode(bag_path: Path) -> dict[str, Any]:
    deck_truth, _, states = load_episode(bag_path)
    gnss, kf = load_velocity_topics(bag_path, states)
    if not gnss or not kf:
        raise RuntimeError("no WAIT_LANDING_WINDOW GNSS/KF velocity samples")

    kf_errors: list[float] = []
    gnss_errors: list[float] = []
    fusion_errors = {alpha: [] for alpha in ALPHA_GRID}
    paired_count = 0
    for gnss_sample in gnss:
        kf_sample = nearest(kf, gnss_sample.time_s)
        truth = interpolate_deck(deck_truth, gnss_sample.time_s)
        if kf_sample is None or truth is None:
            continue
        paired_count += 1
        kf_error = math.hypot(kf_sample.x - truth.velocity_x, kf_sample.y - truth.velocity_y)
        gnss_error = math.hypot(gnss_sample.x - truth.velocity_x, gnss_sample.y - truth.velocity_y)
        kf_errors.append(kf_error)
        gnss_errors.append(gnss_error)
        for alpha in ALPHA_GRID:
            fused_x = alpha * gnss_sample.x + (1.0 - alpha) * kf_sample.x
            fused_y = alpha * gnss_sample.y + (1.0 - alpha) * kf_sample.y
            fusion_errors[alpha].append(
                math.hypot(fused_x - truth.velocity_x, fused_y - truth.velocity_y)
            )

    coverage = paired_count / len(gnss) if gnss else 0.0
    return {
        "bag": str(bag_path),
        "gnss_sample_count": len(gnss),
        "paired_sample_count": paired_count,
        "paired_coverage": coverage,
        "aruco_kf_error_mps": summary(kf_errors),
        "raw_gnss_error_mps": summary(gnss_errors),
        "fusion": {
            f"{alpha:.2f}": {
                "alpha_gnss": alpha,
                "error_mps": summary(fusion_errors[alpha]),
            }
            for alpha in ALPHA_GRID
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]

    baseline_worst_p95 = max(float(ep["aruco_kf_error_mps"]["p95"]) for ep in episodes)
    table = []
    for alpha in ALPHA_GRID:
        key = f"{alpha:.2f}"
        worst_p95 = max(float(ep["fusion"][key]["error_mps"]["p95"]) for ep in episodes)
        coverage_ok = all(float(ep["paired_coverage"]) >= MINIMUM_COVERAGE for ep in episodes)
        improvement = (baseline_worst_p95 - worst_p95) / baseline_worst_p95
        table.append(
            {
                "alpha_gnss": alpha,
                "worst_episode_p95_mps": worst_p95,
                "improvement_fraction_vs_aruco_kf": improvement,
                "coverage_gate_passed": coverage_ok,
                "p95_limit_passed": worst_p95 <= MAXIMUM_WORST_P95_MPS,
                "improvement_gate_passed": improvement >= MINIMUM_WORST_P95_IMPROVEMENT_FRACTION,
            }
        )
    eligible = [
        row for row in table
        if row["coverage_gate_passed"] and row["p95_limit_passed"] and row["improvement_gate_passed"]
    ]
    selected = min(eligible, key=lambda row: (row["worst_episode_p95_mps"], row["alpha_gnss"])) if eligible else None
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "gnss_sensor_profile": {
            "publish_rate_hz": 5.0,
            "velocity_noise_std_mps": 0.1,
            "latency_ms": 100.0,
        },
        "pre_registered_rule": {
            "alpha_grid": list(ALPHA_GRID),
            "minimum_paired_coverage": MINIMUM_COVERAGE,
            "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT_FRACTION,
            "maximum_worst_p95_mps": MAXIMUM_WORST_P95_MPS,
            "selection": "minimize worst development-episode P95 among eligible global alpha values; lower alpha breaks ties",
        },
        "episodes": episodes,
        "baseline_worst_episode_p95_mps": baseline_worst_p95,
        "candidate_table": table,
        "selected_alpha_gnss": selected["alpha_gnss"] if selected else None,
        "selected_worst_episode_p95_mps": selected["worst_episode_p95_mps"] if selected else None,
        "supported": selected is not None,
    }
    result["conclusion"] = (
        "GNSS_ARUCO_CURRENT_VELOCITY_FUSION_SUPPORTED"
        if result["supported"]
        else "GNSS_ARUCO_CURRENT_VELOCITY_FUSION_NOT_SUPPORTED"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["supported"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
