#!/usr/bin/env python3
"""Compare online current deck-acceleration sources against offline Ground Truth.

Ground Truth is evaluation-only. Candidate sources are already available online:
- /landing/estimated_deck_acceleration (current MPC source)
- tau=0 acceleration from /landing/deck_motion_shadow/trajectory
No controller behavior is changed by this analysis.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import WAIT_STATE, interpolate_deck, latest_state, load_episode, percentile
from evaluate_deck_motion_shadow import load_ros_modules

CURRENT_TOPIC = "/landing/estimated_deck_acceleration"
TRAJECTORY_TOPIC = "/landing/deck_motion_shadow/trajectory"
PAIR_TOLERANCE_S = 0.035
GT_HALF_WINDOW_S = 0.05
MIN_IMPROVEMENT_FRACTION = 0.20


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


def nearest(samples: Sequence[TimedVector2], times: Sequence[float], time_s: float) -> TimedVector2 | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda idx: abs(times[idx] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def gt_accel(deck: Sequence[Any], time_s: float) -> tuple[float, float] | None:
    before = interpolate_deck(deck, time_s - GT_HALF_WINDOW_S)
    after = interpolate_deck(deck, time_s + GT_HALF_WINDOW_S)
    if before is None or after is None:
        return None
    span = 2.0 * GT_HALF_WINDOW_S
    return ((after.velocity_x - before.velocity_x) / span, (after.velocity_y - before.velocity_y) / span)


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, _, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="sqlite3"), ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {CURRENT_TOPIC, TRAJECTORY_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    current: list[TimedVector2] = []
    deck_motion: list[TimedVector2] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        msg = deserialize_message(serialized, message_types[topic])
        if topic == CURRENT_TOPIC:
            x = float(msg.twist.linear.x)
            y = float(msg.twist.linear.y)
            if math.isfinite(x) and math.isfinite(y):
                current.append(TimedVector2(time_s, x, y))
        else:
            if not msg.points:
                continue
            point = msg.points[0]
            if not point.accelerations:
                continue
            acc = point.accelerations[0].linear
            x = float(acc.x)
            y = float(acc.y)
            if math.isfinite(x) and math.isfinite(y):
                deck_motion.append(TimedVector2(time_s, x, y))

    current.sort(key=lambda sample: sample.time_s)
    deck_motion.sort(key=lambda sample: sample.time_s)
    current_times = [sample.time_s for sample in current]
    motion_times = [sample.time_s for sample in deck_motion]

    current_errors: list[float] = []
    motion_errors: list[float] = []
    current_cosines: list[float] = []
    motion_cosines: list[float] = []
    paired = 0
    # Evaluate on the denser current-source timestamps, pairing both online sources causally by receipt time.
    for sample in current:
        motion = nearest(deck_motion, motion_times, sample.time_s)
        truth = gt_accel(deck, sample.time_s)
        if motion is None or truth is None:
            continue
        paired += 1
        gt_norm = math.hypot(*truth)
        for source, errors, cosines in (
            (sample, current_errors, current_cosines),
            (motion, motion_errors, motion_cosines),
        ):
            errors.append(math.hypot(source.x - truth[0], source.y - truth[1]))
            source_norm = math.hypot(source.x, source.y)
            if gt_norm > 1.0e-9 and source_norm > 1.0e-9:
                cosine = (source.x * truth[0] + source.y * truth[1]) / (source_norm * gt_norm)
                cosines.append(max(-1.0, min(1.0, cosine)))

    return {
        "bag": str(bag),
        "paired_wait_samples": paired,
        "current_mpc_source_error_mps2": summary(current_errors),
        "deck_motion_tau0_source_error_mps2": summary(motion_errors),
        "current_mpc_source_direction_cosine": summary(current_cosines),
        "deck_motion_tau0_source_direction_cosine": summary(motion_cosines),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    baseline_worst = max(float(ep["current_mpc_source_error_mps2"]["p95"]) for ep in episodes)
    candidate_worst = max(float(ep["deck_motion_tau0_source_error_mps2"]["p95"]) for ep in episodes)
    improvement = (baseline_worst - candidate_worst) / baseline_worst
    baseline_min_direction = min(float(ep["current_mpc_source_direction_cosine"]["mean"]) for ep in episodes)
    candidate_min_direction = min(float(ep["deck_motion_tau0_source_direction_cosine"]["mean"]) for ep in episodes)
    supported = improvement >= MIN_IMPROVEMENT_FRACTION and candidate_min_direction >= baseline_min_direction
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnostic only",
        "minimum_p95_improvement_fraction": MIN_IMPROVEMENT_FRACTION,
        "episodes": episodes,
        "baseline_worst_episode_p95_mps2": baseline_worst,
        "candidate_worst_episode_p95_mps2": candidate_worst,
        "improvement_fraction": improvement,
        "baseline_min_episode_mean_direction_cosine": baseline_min_direction,
        "candidate_min_episode_mean_direction_cosine": candidate_min_direction,
        "supported": supported,
        "conclusion": "DECK_MOTION_TAU0_ACCELERATION_SUPPORTED" if supported else "DECK_MOTION_TAU0_ACCELERATION_NOT_SUPPORTED",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 2


if __name__ == "__main__":
    raise SystemExit(main())
