#!/usr/bin/env python3
"""Validate a causal velocity proxy from successive B1 future-position candidates.

Ground Truth is offline only.  The candidate is never fed to production control here.
For each valid WAIT_LANDING_WINDOW B1 decision at time t, a trailing linear fit over
candidate absolute XY positions estimates d p_candidate / dt.  Because each candidate
represents deck position at t + tau_ref, this slope is compared with deck GT velocity at
t + tau_ref.  The existing TargetStateEstimator current velocity is scored against the
same future GT velocity as the production feedforward baseline.

Pre-registered development windows: 0.10, 0.15, 0.20, 0.30, 0.40, 0.50 s.
A candidate is supportable only when every episode has >=95% coverage, the global worst
P95 <=0.20 m/s, and the global worst P95 improves >=20% versus the current-KF baseline.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from evaluate_deck_motion_shadow import GROUND_TRUTH_TOPIC, load_ros_modules, stamp_seconds
from evaluate_prediction_informed_reference_shadow import (
    DECISION_TOPIC,
    ReferenceDecision,
    parse_decision,
)

ESTIMATED_DECK_TOPIC = "/landing/estimated_deck_odometry"
WINDOWS_S = (0.10, 0.15, 0.20, 0.30, 0.40, 0.50)
MIN_SAMPLES = 3
MIN_COVERAGE = 0.95
MAX_WORST_P95_MPS = 0.20
MIN_WORST_P95_IMPROVEMENT = 0.20
PAIR_TOLERANCE_S = 0.035


@dataclass(frozen=True)
class TimedVelocity2:
    time_s: float
    vx: float
    vy: float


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


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def nearest_velocity(
    samples: Sequence[TimedVelocity2], times: Sequence[float], time_s: float
) -> TimedVelocity2 | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def interpolate_velocity(
    samples: Sequence[TimedVelocity2], times: Sequence[float], time_s: float
) -> TimedVelocity2 | None:
    if not samples or time_s < times[0] or time_s > times[-1]:
        return None
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(times[upper] - time_s) <= 1.0e-6:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    return TimedVelocity2(
        time_s,
        before.vx + ratio * (after.vx - before.vx),
        before.vy + ratio * (after.vy - before.vy),
    )


def causal_slope(history: Sequence[ReferenceDecision], end_index: int, window_s: float) -> tuple[float, float] | None:
    end = history[end_index]
    start_time = end.evaluation_time_s - window_s
    samples: list[ReferenceDecision] = []
    index = end_index
    while index >= 0:
        decision = history[index]
        if decision.evaluation_time_s < start_time:
            break
        if decision.candidate_valid and decision.in_wait_landing_window:
            samples.append(decision)
        index -= 1
    if len(samples) < MIN_SAMPLES:
        return None
    samples.reverse()
    times = np.asarray([item.evaluation_time_s - end.evaluation_time_s for item in samples])
    if float(times[-1] - times[0]) < 0.5 * window_s:
        return None
    design = np.column_stack((times, np.ones_like(times)))
    x = np.asarray([item.candidate_x for item in samples])
    y = np.asarray([item.candidate_y for item in samples])
    vx = float(np.linalg.lstsq(design, x, rcond=None)[0][0])
    vy = float(np.linalg.lstsq(design, y, rcond=None)[0][0])
    if not math.isfinite(vx) or not math.isfinite(vy):
        return None
    return vx, vy


def load_sources(
    bag_path: Path,
) -> tuple[list[ReferenceDecision], list[TimedVelocity2], list[TimedVelocity2]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {DECISION_TOPIC, ESTIMATED_DECK_TOPIC, GROUND_TRUTH_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}
    decisions: list[ReferenceDecision] = []
    kf: list[TimedVelocity2] = []
    truth: list[TimedVelocity2] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == DECISION_TOPIC:
            decision = parse_decision(message.data)
            if decision.in_wait_landing_window:
                decisions.append(decision)
        elif topic == ESTIMATED_DECK_TOPIC:
            time_s = stamp_seconds(message.header.stamp)
            vx = float(message.twist.twist.linear.x)
            vy = float(message.twist.twist.linear.y)
            if math.isfinite(time_s) and math.isfinite(vx) and math.isfinite(vy):
                kf.append(TimedVelocity2(time_s, vx, vy))
        else:
            time_s = stamp_seconds(message.header.stamp)
            twist = message.twist.twist.linear
            # Gazebo Ground Truth is ENU; controller horizontal convention is NED.
            vx = float(twist.y)
            vy = float(twist.x)
            if math.isfinite(time_s) and math.isfinite(vx) and math.isfinite(vy):
                truth.append(TimedVelocity2(time_s, vx, vy))
    decisions.sort(key=lambda item: item.evaluation_time_s)
    kf.sort(key=lambda item: item.time_s)
    truth.sort(key=lambda item: item.time_s)
    return decisions, kf, truth


def evaluate_episode(bag_path: Path) -> dict[str, Any]:
    decisions, kf, truth = load_sources(bag_path)
    if not decisions:
        raise RuntimeError("no WAIT prediction-informed-reference decisions")
    kf_times = [item.time_s for item in kf]
    truth_times = [item.time_s for item in truth]

    baseline_errors: list[float] = []
    window_errors: dict[float, list[float]] = {window: [] for window in WINDOWS_S}
    eligible = 0
    for index, decision in enumerate(decisions):
        if not decision.candidate_valid:
            continue
        future_time = decision.evaluation_time_s + decision.selected_relative_time_s
        future_truth = interpolate_velocity(truth, truth_times, future_time)
        if future_truth is None:
            continue
        eligible += 1
        baseline = nearest_velocity(kf, kf_times, decision.evaluation_time_s)
        if baseline is not None:
            baseline_errors.append(
                math.hypot(baseline.vx - future_truth.vx, baseline.vy - future_truth.vy)
            )
        for window in WINDOWS_S:
            velocity = causal_slope(decisions, index, window)
            if velocity is None:
                continue
            window_errors[window].append(
                math.hypot(velocity[0] - future_truth.vx, velocity[1] - future_truth.vy)
            )

    if eligible == 0 or not baseline_errors:
        raise RuntimeError("no candidate samples could be paired to future Ground Truth")
    return {
        "bag": str(bag_path),
        "eligible_future_samples": eligible,
        "current_kf_vs_future_gt_mps": summary(baseline_errors),
        "windows": [
            {
                "window_s": window,
                "coverage": len(window_errors[window]) / eligible,
                "error_mps": summary(window_errors[window]),
            }
            for window in WINDOWS_S
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    baseline_worst = max(float(item["current_kf_vs_future_gt_mps"]["p95"]) for item in episodes)

    candidates: list[dict[str, Any]] = []
    for window in WINDOWS_S:
        per_episode = [
            next(item for item in episode["windows"] if item["window_s"] == window)
            for episode in episodes
        ]
        worst_p95 = max(float(item["error_mps"]["p95"]) for item in per_episode)
        minimum_coverage = min(float(item["coverage"]) for item in per_episode)
        improvement = (baseline_worst - worst_p95) / baseline_worst
        passed = (
            minimum_coverage >= MIN_COVERAGE
            and worst_p95 <= MAX_WORST_P95_MPS
            and improvement >= MIN_WORST_P95_IMPROVEMENT
        )
        candidates.append(
            {
                "window_s": window,
                "minimum_episode_coverage": minimum_coverage,
                "worst_episode_p95_mps": worst_p95,
                "worst_p95_improvement_vs_current_kf": improvement,
                "passed": passed,
            }
        )

    passing = [item for item in candidates if item["passed"]]
    selected = min(passing, key=lambda item: (item["worst_episode_p95_mps"], item["window_s"])) if passing else None
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline validation only",
        "causality": "trailing-only fit of already-published B1 future-position candidates",
        "pre_registered_windows_s": list(WINDOWS_S),
        "acceptance": {
            "minimum_episode_coverage": MIN_COVERAGE,
            "maximum_worst_episode_p95_mps": MAX_WORST_P95_MPS,
            "minimum_worst_p95_improvement_vs_current_kf": MIN_WORST_P95_IMPROVEMENT,
        },
        "current_kf_worst_future_velocity_p95_mps": baseline_worst,
        "episodes": episodes,
        "candidate_summary": candidates,
        "selected_candidate": selected,
        "conclusion": "SUPPORTED" if selected is not None else "TEMPORAL_FUTURE_POSITION_VELOCITY_NOT_SUPPORTED",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if selected is not None else 2


if __name__ == "__main__":
    raise SystemExit(main())
