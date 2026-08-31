#!/usr/bin/env python3
"""Select and validate a scalar attenuation for Relative MPC deck-acceleration disturbance.

Ground Truth is used offline only. The candidate keeps the existing estimator and only
scales its horizontal acceleration before it enters the Relative MPC disturbance model.
Selection uses combined_s1 + rigid_body_motion_s1; seeds 2/3 are fixed held-out checks.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state, load_episode
from analyze_readiness_break_mechanisms import gt_deck_acceleration
from evaluate_deck_motion_shadow import load_ros_modules

ESTIMATED_ACCEL_TOPIC = "/landing/estimated_deck_acceleration"
PAIR_TOLERANCE_S = 0.06
MINIMUM_SCALE = 0.25
MAXIMUM_SCALE = 1.0
ROUNDING_STEP = 0.05
MINIMUM_HELDOUT_WORST_P95_IMPROVEMENT = 0.15


@dataclass(frozen=True)
class Sample:
    time_s: float
    est_x: float
    est_y: float
    gt_x: float
    gt_y: float


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return float(ordered[lower])
    weight = position - lower
    return float(ordered[lower] * (1.0 - weight) + ordered[upper] * weight)


def metric(samples: Sequence[Sample], scale: float) -> dict[str, float | int | None]:
    errors = [
        math.hypot(scale * item.est_x - item.gt_x, scale * item.est_y - item.gt_y)
        for item in samples
    ]
    if not errors:
        return {"count": 0, "rmse": None, "mean": None, "p95": None, "max": None}
    return {
        "count": len(errors),
        "rmse": math.sqrt(sum(value * value for value in errors) / len(errors)),
        "mean": sum(errors) / len(errors),
        "p95": percentile(errors, 0.95),
        "max": max(errors),
    }


def load_samples(bag: Path) -> list[Sample]:
    deck, _, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if ESTIMATED_ACCEL_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {ESTIMATED_ACCEL_TOPIC}")
    message_type = get_message(topic_types[ESTIMATED_ACCEL_TOPIC])
    samples: list[Sample] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != ESTIMATED_ACCEL_TOPIC:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_type)
        est_x = float(message.twist.linear.x)
        est_y = float(message.twist.linear.y)
        gt = gt_deck_acceleration(deck, time_s)
        if gt is None or not all(math.isfinite(value) for value in (est_x, est_y, *gt)):
            continue
        samples.append(Sample(time_s, est_x, est_y, gt[0], gt[1]))
    if not samples:
        raise RuntimeError(f"{bag}: no paired acceleration samples")
    return samples


def select_scale(samples: Sequence[Sample]) -> tuple[float, float]:
    denominator = sum(item.est_x * item.est_x + item.est_y * item.est_y for item in samples)
    if denominator <= 1.0e-12:
        raise RuntimeError("development estimated acceleration has zero energy")
    raw = sum(item.est_x * item.gt_x + item.est_y * item.gt_y for item in samples) / denominator
    clipped = min(MAXIMUM_SCALE, max(MINIMUM_SCALE, raw))
    rounded = round(clipped / ROUNDING_STEP) * ROUNDING_STEP
    rounded = min(MAXIMUM_SCALE, max(MINIMUM_SCALE, rounded))
    return raw, rounded


def episode_name(path: Path) -> str:
    parent = path.parent.name if path.name == "bag" else path.name
    return parent


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    entries = [(path, load_samples(path)) for path in args.bags]
    development = [
        sample
        for path, samples in entries
        if episode_name(path) in {"combined_s1", "rigid_body_motion_s1"}
        for sample in samples
    ]
    if not development:
        raise RuntimeError("development set must contain combined_s1 and/or rigid_body_motion_s1")
    raw_scale, selected_scale = select_scale(development)

    episodes: list[dict[str, Any]] = []
    for path, samples in entries:
        baseline = metric(samples, 1.0)
        candidate = metric(samples, selected_scale)
        baseline_p95 = float(baseline["p95"])
        candidate_p95 = float(candidate["p95"])
        episodes.append({
            "bag": str(path),
            "episode": episode_name(path),
            "sample_count": len(samples),
            "baseline_scale_1_error_mps2": baseline,
            "candidate_error_mps2": candidate,
            "p95_improvement_fraction": (baseline_p95 - candidate_p95) / baseline_p95,
            "held_out": episode_name(path) not in {"combined_s1", "rigid_body_motion_s1"},
        })

    heldout = [item for item in episodes if item["held_out"]]
    if not heldout:
        raise RuntimeError("held-out seeds 2/3 are required for this analysis")
    baseline_heldout_worst = max(float(item["baseline_scale_1_error_mps2"]["p95"]) for item in heldout)
    candidate_heldout_worst = max(float(item["candidate_error_mps2"]["p95"]) for item in heldout)
    improvement = (baseline_heldout_worst - candidate_heldout_worst) / baseline_heldout_worst
    all_heldout_improve = all(float(item["p95_improvement_fraction"]) > 0.0 for item in heldout)
    supported = (
        selected_scale < 1.0
        and all_heldout_improve
        and improvement >= MINIMUM_HELDOUT_WORST_P95_IMPROVEMENT
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline selection/validation only",
        "selection": {
            "development_episodes": ["combined_s1", "rigid_body_motion_s1"],
            "raw_least_squares_scale": raw_scale,
            "selected_scale": selected_scale,
            "rounding_step": ROUNDING_STEP,
            "allowed_range": [MINIMUM_SCALE, MAXIMUM_SCALE],
        },
        "pre_registered_gate": {
            "heldout_seeds": [2, 3],
            "minimum_heldout_worst_p95_improvement_fraction": MINIMUM_HELDOUT_WORST_P95_IMPROVEMENT,
            "all_heldout_episode_p95_must_improve": True,
        },
        "episodes": episodes,
        "heldout": {
            "baseline_worst_p95_mps2": baseline_heldout_worst,
            "candidate_worst_p95_mps2": candidate_heldout_worst,
            "worst_p95_improvement_fraction": improvement,
            "all_episode_p95_improve": all_heldout_improve,
        },
        "supported": supported,
        "conclusion": (
            "DECK_ACCELERATION_DISTURBANCE_SCALE_SUPPORTED"
            if supported else "DECK_ACCELERATION_DISTURBANCE_SCALE_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
