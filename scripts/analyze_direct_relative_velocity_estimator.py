#!/usr/bin/env python3
"""Evaluate a direct visual relative-velocity estimator on frozen dynamic bags.

The candidate differentiates the already frame-aligned DeckMotionEstimator input
`relative_position = p_deck - p_uav` directly, instead of estimating absolute deck
velocity and subtracting UAV velocity afterwards. Ground Truth is used offline only.

Pre-registered candidate:
- trailing quadratic least-squares fit on relative_position_xy;
- window grid {0.15, 0.20, 0.30, 0.40, 0.50, 0.60} s;
- minimum 6 real visual samples;
- one global window across all dynamic seeds;
- per-episode coverage >= 0.95;
- global worst P95 <= 0.20 m/s;
- global worst P95 improves >= 20% versus the production TargetKF-relative baseline.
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

from analyze_target_state_estimator_process_noise import (
    PROVENANCE_TOPIC as TARGET_PROVENANCE_TOPIC,
    ReplayRecord,
)
from evaluate_deck_motion_shadow import finite, load_ros_modules, stamp_seconds
from replay_deck_motion_estimator import (
    LANDING_STATE_TOPIC,
    UPDATE_INPUT_TOPIC,
    EstimatorInputRecord,
    latest_landing_state,
    parse_estimator_input_provenance,
)

DECK_GT_TOPIC = "/simulation/deck/ground_truth"
UAV_GT_TOPIC = "/simulation/uav/ground_truth_pose"
WAIT_STATE = "WAIT_LANDING_WINDOW"
WINDOWS_S = (0.15, 0.20, 0.30, 0.40, 0.50, 0.60)
MINIMUM_SAMPLES = 6
MINIMUM_COVERAGE = 0.95
MAXIMUM_WORST_P95_MPS = 0.20
MINIMUM_WORST_P95_IMPROVEMENT = 0.20
SAMPLE_PAIR_TOLERANCE_S = 1.0e-6


@dataclass(frozen=True)
class TruthVelocity:
    time_s: float
    vx: float
    vy: float


@dataclass(frozen=True)
class TruthPosition:
    time_s: float
    x: float
    y: float


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return float(ordered[lower])
    fraction = position - lower
    return float(ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction)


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


def finite_difference_velocity(samples: Sequence[TruthPosition]) -> list[TruthVelocity]:
    unique = {sample.time_s: sample for sample in samples}
    ordered = [unique[time_s] for time_s in sorted(unique)]
    result: list[TruthVelocity] = []
    for index, sample in enumerate(ordered):
        lower = ordered[max(0, index - 1)]
        upper = ordered[min(len(ordered) - 1, index + 1)]
        dt_s = upper.time_s - lower.time_s
        if dt_s <= 0.0:
            continue
        result.append(
            TruthVelocity(
                sample.time_s,
                (upper.x - lower.x) / dt_s,
                (upper.y - lower.y) / dt_s,
            )
        )
    return result


def interpolate_velocity(samples: Sequence[TruthVelocity], time_s: float) -> TruthVelocity | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= SAMPLE_PAIR_TOLERANCE_S:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    return TruthVelocity(
        time_s,
        before.vx + ratio * (after.vx - before.vx),
        before.vy + ratio * (after.vy - before.vy),
    )


def nearest_target_record(
    records: Sequence[ReplayRecord], times: Sequence[float], time_s: float
) -> ReplayRecord | None:
    if not records:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(records):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    if abs(times[best] - time_s) > SAMPLE_PAIR_TOLERANCE_S:
        return None
    return records[best]


def trailing_quadratic_velocity(
    records: Sequence[EstimatorInputRecord], end_index: int, window_s: float
) -> tuple[float, float] | None:
    end = records[end_index]
    minimum_time = end.sample_time_s - window_s
    samples: list[EstimatorInputRecord] = []
    index = end_index
    while index >= 0:
        record = records[index]
        if record.sample_time_s < minimum_time:
            break
        samples.append(record)
        index -= 1
    if len(samples) < MINIMUM_SAMPLES:
        return None
    samples.reverse()
    span = samples[-1].sample_time_s - samples[0].sample_time_s
    if span < 0.75 * window_s:
        return None
    times = np.asarray([sample.sample_time_s - end.sample_time_s for sample in samples])
    design = np.column_stack((np.ones_like(times), times, 0.5 * times * times))
    measurements = np.asarray([[sample.relative_position[0], sample.relative_position[1]] for sample in samples])
    coefficients, _, _, _ = np.linalg.lstsq(design, measurements, rcond=None)
    velocity = coefficients[1, :]
    if not np.isfinite(velocity).all():
        return None
    return float(velocity[0]), float(velocity[1])


def parse_target_provenance(values: Sequence[float]) -> ReplayRecord:
    data = [float(value) for value in values]
    if len(data) != 14 or not finite(data):
        raise RuntimeError("invalid target-estimator provenance schema")
    sequence = int(round(data[0]))
    status = int(round(data[6]))
    return ReplayRecord(
        sequence=sequence,
        receipt_time_s=data[1],
        sample_time_s=data[2],
        measurement=np.asarray(data[3:6], dtype=float),
        recorded_status=status,
        recorded_estimate_valid=bool(round(data[7])),
        recorded_position=np.asarray(data[8:11], dtype=float),
        recorded_velocity=np.asarray(data[11:14], dtype=float),
    )


def load_bag(
    bag_path: Path,
) -> tuple[
    list[EstimatorInputRecord], list[ReplayRecord], list[TruthVelocity], list[TruthVelocity]
]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {
        UPDATE_INPUT_TOPIC,
        TARGET_PROVENANCE_TOPIC,
        LANDING_STATE_TOPIC,
        DECK_GT_TOPIC,
        UAV_GT_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required direct-relative-velocity topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    estimator_inputs: list[EstimatorInputRecord] = []
    target_records: list[ReplayRecord] = []
    landing_states: list[tuple[float, str]] = []
    deck_truth: list[TruthVelocity] = []
    uav_truth_positions: list[TruthPosition] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        bag_time_s = timestamp_ns * 1.0e-9
        if topic == UPDATE_INPUT_TOPIC:
            estimator_inputs.append(
                parse_estimator_input_provenance([float(value) for value in message.data], bag_time_s)
            )
        elif topic == TARGET_PROVENANCE_TOPIC:
            target_records.append(parse_target_provenance(message.data))
        elif topic == LANDING_STATE_TOPIC:
            landing_states.append((bag_time_s, str(message.data)))
        elif topic == DECK_GT_TOPIC:
            velocity = message.twist.twist.linear
            values = (float(velocity.x), float(velocity.y), float(velocity.z))
            if not finite(values):
                continue
            deck_truth.append(
                TruthVelocity(
                    stamp_seconds(message.header.stamp),
                    float(velocity.y),
                    float(velocity.x),
                )
            )
        else:
            # /simulation/uav/ground_truth_pose intentionally publishes pose only;
            # its twist is zero by design.  Convert world ENU pose to horizontal NED
            # (north=y_enu, east=x_enu), then use the same central finite-difference
            # convention as evaluate_deck_motion_shadow.py.
            position = message.pose.pose.position
            values = (float(position.x), float(position.y), float(position.z))
            if not finite(values):
                continue
            uav_truth_positions.append(
                TruthPosition(
                    stamp_seconds(message.header.stamp),
                    float(position.y),
                    float(position.x),
                )
            )

    estimator_inputs.sort(key=lambda item: item.sample_time_s)
    target_records.sort(key=lambda item: item.sample_time_s)
    landing_states.sort()
    deck_truth.sort(key=lambda item: item.time_s)
    uav_truth = finite_difference_velocity(uav_truth_positions)

    estimator_inputs = [
        record
        for record in estimator_inputs
        if latest_landing_state(landing_states, record.bag_time_s) == WAIT_STATE
    ]
    if not estimator_inputs or not target_records or not deck_truth or not uav_truth:
        raise RuntimeError("no usable WAIT direct-relative-velocity data")
    return estimator_inputs, target_records, deck_truth, uav_truth


def evaluate_episode(bag_path: Path) -> dict[str, Any]:
    inputs, target_records, deck_truth, uav_truth = load_bag(bag_path)
    target_times = [record.sample_time_s for record in target_records]
    baseline_errors: list[float] = []
    candidate_errors: dict[float, list[float]] = {window: [] for window in WINDOWS_S}
    eligible = 0

    for index, record in enumerate(inputs):
        deck = interpolate_velocity(deck_truth, record.sample_time_s)
        uav = interpolate_velocity(uav_truth, record.sample_time_s)
        target = nearest_target_record(target_records, target_times, record.sample_time_s)
        if deck is None or uav is None or target is None or not target.recorded_estimate_valid:
            continue
        true_vx = deck.vx - uav.vx
        true_vy = deck.vy - uav.vy
        baseline_vx = float(target.recorded_velocity[0]) - float(record.uav_velocity_ned_mps[0])
        baseline_vy = float(target.recorded_velocity[1]) - float(record.uav_velocity_ned_mps[1])
        baseline_errors.append(math.hypot(baseline_vx - true_vx, baseline_vy - true_vy))
        eligible += 1
        for window in WINDOWS_S:
            candidate = trailing_quadratic_velocity(inputs, index, window)
            if candidate is None:
                continue
            candidate_errors[window].append(
                math.hypot(candidate[0] - true_vx, candidate[1] - true_vy)
            )

    if eligible == 0 or not baseline_errors:
        raise RuntimeError("no baseline relative-velocity samples paired to Ground Truth")
    return {
        "bag": str(bag_path),
        "eligible_sample_count": eligible,
        "production_relative_velocity_error_mps": summary(baseline_errors),
        "windows": [
            {
                "window_s": window,
                "coverage": len(candidate_errors[window]) / eligible,
                "direct_relative_velocity_error_mps": summary(candidate_errors[window]),
            }
            for window in WINDOWS_S
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(bag) for bag in args.bags]

    baseline_worst = max(
        float(episode["production_relative_velocity_error_mps"]["p95"])
        for episode in episodes
    )
    candidates: list[dict[str, Any]] = []
    for window in WINDOWS_S:
        per_episode = [
            next(item for item in episode["windows"] if item["window_s"] == window)
            for episode in episodes
        ]
        minimum_coverage = min(float(item["coverage"]) for item in per_episode)
        p95_values = [item["direct_relative_velocity_error_mps"]["p95"] for item in per_episode]
        worst_p95 = (
            max(float(value) for value in p95_values if value is not None)
            if all(value is not None for value in p95_values)
            else None
        )
        improvement = (
            (baseline_worst - worst_p95) / baseline_worst
            if worst_p95 is not None
            else None
        )
        passed = (
            minimum_coverage >= MINIMUM_COVERAGE
            and worst_p95 is not None
            and worst_p95 <= MAXIMUM_WORST_P95_MPS
            and improvement is not None
            and improvement >= MINIMUM_WORST_P95_IMPROVEMENT
        )
        candidates.append(
            {
                "window_s": window,
                "minimum_episode_coverage": minimum_coverage,
                "worst_episode_p95_mps": worst_p95,
                "worst_p95_improvement_vs_production": improvement,
                "passed": passed,
            }
        )

    passing = [candidate for candidate in candidates if candidate["passed"]]
    selected = min(
        passing,
        key=lambda item: (item["worst_episode_p95_mps"], item["window_s"]),
    ) if passing else None
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline selection only",
        "candidate": "trailing quadratic derivative of frame-aligned visual deck-uav relative position",
        "window_grid_s": list(WINDOWS_S),
        "minimum_fit_samples": MINIMUM_SAMPLES,
        "pre_registered_gates": {
            "minimum_episode_coverage": MINIMUM_COVERAGE,
            "maximum_worst_p95_mps": MAXIMUM_WORST_P95_MPS,
            "minimum_worst_p95_improvement_vs_production": MINIMUM_WORST_P95_IMPROVEMENT,
        },
        "production_worst_relative_velocity_p95_mps": baseline_worst,
        "episodes": episodes,
        "candidate_table": candidates,
        "selected_candidate": selected,
        "supported": selected is not None,
    }
    result["conclusion"] = (
        "DIRECT_VISUAL_RELATIVE_VELOCITY_SUPPORTED"
        if result["supported"]
        else "DIRECT_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["supported"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
