#!/usr/bin/env python3
"""Score short-horizon velocity proxies derived only from trusted future position samples.

The candidate does not consume DeckMotionEstimator future velocity state. Instead it uses
(r(t+tau)-r(t))/tau from the published `uav_origin_ned` position trajectory. Because the
trajectory origin is frozen at publish time, the relative-position difference is the
predicted deck displacement in local NED.

Pre-registered development rule:
- tau grid: {0.05, 0.10, 0.15, 0.20, 0.25} s;
- each dynamic episode must have >=95% valid coverage;
- select one global tau minimizing worst-episode P95 current deck-velocity error;
- selected worst-episode P95 must be <=0.15 m/s;
- selected worst-episode P95 must improve >=20% over the production TargetKF velocity
  scored on the same trajectory publish times.

Ground Truth is used offline only.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state
from evaluate_deck_motion_shadow import (
    GROUND_TRUTH_TOPIC,
    LANDING_STATE_TOPIC,
    TRAJECTORY_TOPIC,
    duration_seconds,
    finite,
    load_ros_modules,
    stamp_seconds,
)

ESTIMATED_DECK_TOPIC = "/landing/estimated_deck_odometry"
TAU_GRID_S = (0.05, 0.10, 0.15, 0.20, 0.25)
MIN_COVERAGE = 0.95
MAX_WORST_P95_MPS = 0.15
MIN_IMPROVEMENT = 0.20
TIME_TOLERANCE_S = 1.0e-6


@dataclass(frozen=True)
class TimedVelocity2:
    time_s: float
    vx: float
    vy: float


@dataclass(frozen=True)
class TrajectorySample:
    receipt_time_s: float
    publish_time_s: float
    points_xy: dict[float, tuple[float, float]]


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
        return {"count": 0, "rmse": None, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def interpolate_velocity(samples: Sequence[TimedVelocity2], time_s: float) -> TimedVelocity2 | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= TIME_TOLERANCE_S:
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


def load_episode(bag: Path) -> tuple[
    list[TimedVelocity2], list[TimedVelocity2], list[TrajectorySample], list[tuple[float, str]]
]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {
        GROUND_TRUTH_TOPIC,
        ESTIMATED_DECK_TOPIC,
        TRAJECTORY_TOPIC,
        LANDING_STATE_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    truth: list[TimedVelocity2] = []
    estimates: list[TimedVelocity2] = []
    trajectories: list[TrajectorySample] = []
    states: list[tuple[float, str]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        receipt_time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == GROUND_TRUTH_TOPIC:
            velocity = message.twist.twist.linear
            values = (float(velocity.y), float(velocity.x))
            if finite(values):
                truth.append(TimedVelocity2(stamp_seconds(message.header.stamp), *values))
        elif topic == ESTIMATED_DECK_TOPIC:
            velocity = message.twist.twist.linear
            values = (float(velocity.x), float(velocity.y))
            if finite(values):
                estimates.append(TimedVelocity2(stamp_seconds(message.header.stamp), *values))
        elif topic == LANDING_STATE_TOPIC:
            states.append((receipt_time_s, str(message.data)))
        else:
            if message.header.frame_id != "uav_origin_ned":
                continue
            points_xy: dict[float, tuple[float, float]] = {}
            valid = True
            for point in message.points:
                if len(point.transforms) != 1:
                    valid = False
                    break
                tau = round(duration_seconds(point.time_from_start), 6)
                transform = point.transforms[0]
                values = (float(transform.translation.x), float(transform.translation.y))
                if not finite(values):
                    valid = False
                    break
                points_xy[tau] = values
            if valid:
                trajectories.append(
                    TrajectorySample(
                        receipt_time_s=receipt_time_s,
                        publish_time_s=stamp_seconds(message.header.stamp),
                        points_xy=points_xy,
                    )
                )

    truth.sort(key=lambda item: item.time_s)
    estimates.sort(key=lambda item: item.time_s)
    trajectories.sort(key=lambda item: item.receipt_time_s)
    states.sort()
    return truth, estimates, trajectories, states


def evaluate_episode(bag: Path) -> dict[str, Any]:
    truth, estimates, trajectories, states = load_episode(bag)
    active = [
        item for item in trajectories
        if latest_state(states, item.receipt_time_s) == WAIT_STATE
    ]
    if not active:
        raise RuntimeError(f"{bag}: no WAIT_LANDING_WINDOW trajectories")

    baseline_errors: list[float] = []
    candidate_errors: dict[float, list[float]] = {tau: [] for tau in TAU_GRID_S}
    candidate_attempts = {tau: 0 for tau in TAU_GRID_S}
    candidate_valid = {tau: 0 for tau in TAU_GRID_S}

    for trajectory in active:
        gt = interpolate_velocity(truth, trajectory.publish_time_s)
        estimate = interpolate_velocity(estimates, trajectory.publish_time_s)
        if gt is None:
            continue
        if estimate is not None:
            baseline_errors.append(math.hypot(estimate.vx - gt.vx, estimate.vy - gt.vy))

        origin = trajectory.points_xy.get(0.0)
        if origin is None:
            continue
        for tau in TAU_GRID_S:
            candidate_attempts[tau] += 1
            point = trajectory.points_xy.get(round(tau, 6))
            if point is None:
                continue
            proxy_vx = (point[0] - origin[0]) / tau
            proxy_vy = (point[1] - origin[1]) / tau
            if not finite((proxy_vx, proxy_vy)):
                continue
            candidate_errors[tau].append(math.hypot(proxy_vx - gt.vx, proxy_vy - gt.vy))
            candidate_valid[tau] += 1

    baseline = summary(baseline_errors)
    results: dict[str, Any] = {}
    for tau in TAU_GRID_S:
        attempts = candidate_attempts[tau]
        valid = candidate_valid[tau]
        results[f"{tau:.2f}"] = {
            "tau_s": tau,
            "attempted": attempts,
            "valid": valid,
            "coverage": valid / attempts if attempts else 0.0,
            "current_velocity_error_mps": summary(candidate_errors[tau]),
        }
    return {
        "bag": str(bag),
        "wait_trajectory_count": len(active),
        "production_target_kf_current_velocity_error_mps": baseline,
        "candidate_results": results,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    episodes = [evaluate_episode(path) for path in args.bags]
    baseline_p95_values = [
        float(item["production_target_kf_current_velocity_error_mps"]["p95"])
        for item in episodes
        if item["production_target_kf_current_velocity_error_mps"]["p95"] is not None
    ]
    if len(baseline_p95_values) != len(episodes):
        raise RuntimeError("baseline TargetKF could not be scored for every episode")
    baseline_worst = max(baseline_p95_values)

    table: list[dict[str, Any]] = []
    for tau in TAU_GRID_S:
        key = f"{tau:.2f}"
        p95_values = [
            float(item["candidate_results"][key]["current_velocity_error_mps"]["p95"])
            for item in episodes
            if item["candidate_results"][key]["current_velocity_error_mps"]["p95"] is not None
        ]
        coverage_passed = all(
            float(item["candidate_results"][key]["coverage"]) >= MIN_COVERAGE
            for item in episodes
        )
        worst = max(p95_values) if len(p95_values) == len(episodes) else math.inf
        improvement = (baseline_worst - worst) / baseline_worst if math.isfinite(worst) else None
        table.append(
            {
                "tau_s": tau,
                "coverage_gate_passed": coverage_passed,
                "worst_episode_p95_mps": worst if math.isfinite(worst) else None,
                "improvement_fraction_vs_target_kf": improvement,
            }
        )

    eligible = [row for row in table if row["coverage_gate_passed"]]
    selected = min(
        eligible,
        key=lambda row: (float(row["worst_episode_p95_mps"]), float(row["tau_s"])),
    ) if eligible else None
    supported = bool(
        selected is not None
        and float(selected["worst_episode_p95_mps"]) <= MAX_WORST_P95_MPS
        and float(selected["improvement_fraction_vs_target_kf"]) >= MIN_IMPROVEMENT
    )

    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "candidate_semantics": "short-horizon finite difference of trusted future position trajectory; no future velocity state used",
        "pre_registered_rule": {
            "tau_grid_s": list(TAU_GRID_S),
            "minimum_coverage": MIN_COVERAGE,
            "maximum_worst_episode_p95_mps": MAX_WORST_P95_MPS,
            "minimum_improvement_fraction_vs_target_kf": MIN_IMPROVEMENT,
            "selection": "minimize worst-episode P95; lower tau breaks ties",
        },
        "episodes": episodes,
        "baseline_target_kf_worst_episode_p95_mps": baseline_worst,
        "candidate_table": table,
        "selected_tau_s": None if selected is None else selected["tau_s"],
        "selected_worst_episode_p95_mps": None if selected is None else selected["worst_episode_p95_mps"],
        "selected_improvement_fraction_vs_target_kf": None if selected is None else selected["improvement_fraction_vs_target_kf"],
        "supported": supported,
        "conclusion": (
            "POSITION_TRAJECTORY_VELOCITY_PROXY_SUPPORTED"
            if supported else "POSITION_TRAJECTORY_VELOCITY_PROXY_NOT_SUPPORTED"
        ),
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
