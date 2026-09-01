#!/usr/bin/env python3
"""Qualify the causal runtime 0.20 s deck-acceleration forecast for readiness control.

This evaluator reads exactly the two frozen seed1 active-control bags. The forecast is
constructed only from /landing/deck_motion_shadow/trajectory messages that were already
published when the corresponding control sample was available. Ground Truth is used only
for offline forecast scoring, full-future cohort reconstruction, and actual-vs-forecast
shared-control-set feasibility.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_break_local_dynamics import physical_acceleration
from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_deck_motion_shadow import (
    TRAJECTORY_TOPIC,
    duration_seconds,
    finite,
    load_ros_modules,
    stamp_seconds,
)
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
    solve_xy_shared_feasibility,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    DT_S,
    EXPECTED_EPISODES,
    HORIZON_STEPS,
    INNER_CONSERVATIVE,
    episode_name,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

PREVIEW_HORIZON_S = 0.20
PREVIEW_OFFSETS_S = (0.00, 0.05, 0.10, 0.15)
TRAJECTORY_BAG_FUTURE_TOLERANCE_S = 0.001
TRAJECTORY_ORIGIN_FUTURE_TOLERANCE_S = 1.0e-6
POINT_TIME_TOLERANCE_S = 0.026
MIN_CAUSAL_AVAILABILITY = 0.95
MIN_SHARED_FRACTION = 0.80
NUMERIC_TOLERANCE = 1.0e-9

SUPPORTED = "ONLINE_0P20S_ACCELERATION_FORECAST_SUPPORTED_FOR_SHADOW_SEQUENCE_DESIGN"
PROVENANCE_NOT_SUPPORTED = "ONLINE_0P20S_ACCELERATION_FORECAST_PROVENANCE_NOT_SUPPORTED"
OVERLAP_NOT_SUPPORTED = "ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED"


@dataclass(frozen=True)
class TrajectoryPoint:
    relative_time_s: float
    acceleration_n_mps2: float
    acceleration_e_mps2: float


@dataclass(frozen=True)
class RuntimeTrajectory:
    bag_time_s: float
    origin_time_s: float
    points: tuple[TrajectoryPoint, ...]


@dataclass(frozen=True)
class ForecastSelection:
    trajectory: RuntimeTrajectory
    accelerations_xy: tuple[tuple[float, float], ...]


def percentile(values: Sequence[float], probability: float) -> float | None:
    clean = sorted(float(value) for value in values if math.isfinite(float(value)))
    if not clean:
        return None
    position = probability * (len(clean) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return clean[lower]
    weight = position - lower
    return clean[lower] * (1.0 - weight) + clean[upper] * weight


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return {"count": 0, "mean": None, "rmse": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(clean),
        "mean": sum(clean) / len(clean),
        "rmse": math.sqrt(sum(value * value for value in clean) / len(clean)),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
        "max": max(clean),
    }


def validate_paths(paths: Sequence[Path]) -> None:
    names = [episode_name(path) for path in paths]
    if len(paths) != len(EXPECTED_EPISODES) or frozenset(names) != EXPECTED_EPISODES:
        raise ValueError(f"bags must be exactly {sorted(EXPECTED_EPISODES)}")
    if len({str(path.resolve()) for path in paths}) != len(paths):
        raise ValueError("bags must be unique")


def parse_runtime_trajectories(bag: Path) -> tuple[list[RuntimeTrajectory], int]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if TRAJECTORY_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {TRAJECTORY_TOPIC}")
    message_type = get_message(topic_types[TRAJECTORY_TOPIC])
    output: list[RuntimeTrajectory] = []
    invalid = 0
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != TRAJECTORY_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        if message.header.frame_id != "uav_origin_ned" or message.joint_names != ["deck_landing_up"]:
            invalid += 1
            continue
        bag_time_s = timestamp_ns * 1.0e-9
        origin_time_s = stamp_seconds(message.header.stamp)
        points: list[TrajectoryPoint] = []
        valid_message = math.isfinite(bag_time_s) and math.isfinite(origin_time_s)
        for point in message.points:
            if len(point.accelerations) != 1:
                valid_message = False
                break
            relative_time_s = duration_seconds(point.time_from_start)
            acceleration = point.accelerations[0].linear
            values = (
                relative_time_s,
                float(acceleration.x),
                float(acceleration.y),
            )
            if not finite(values):
                valid_message = False
                break
            points.append(TrajectoryPoint(*values))
        if not valid_message or not points:
            invalid += 1
            continue
        points.sort(key=lambda item: item.relative_time_s)
        output.append(RuntimeTrajectory(bag_time_s, origin_time_s, tuple(points)))
    output.sort(key=lambda item: item.bag_time_s)
    return output, invalid


def point_acceleration_at_target(
    trajectory: RuntimeTrajectory, target_time_s: float
) -> tuple[float, float] | None:
    desired_relative = target_time_s - trajectory.origin_time_s
    if desired_relative < -POINT_TIME_TOLERANCE_S:
        return None
    times = [item.relative_time_s for item in trajectory.points]
    index = bisect.bisect_left(times, desired_relative)
    candidates: list[int] = []
    if index < len(times):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda item: abs(times[item] - desired_relative))
    if abs(times[best] - desired_relative) > POINT_TIME_TOLERANCE_S:
        return None
    point = trajectory.points[best]
    values = (point.acceleration_n_mps2, point.acceleration_e_mps2)
    return values if finite(values) else None


def select_causal_forecast(
    trajectories: Sequence[RuntimeTrajectory],
    control_bag_time_s: float,
    control_query_time_s: float,
) -> ForecastSelection | None:
    """Select the latest already-published trajectory and sample the next 0.20 s."""
    if not trajectories:
        return None
    bag_times = [item.bag_time_s for item in trajectories]
    upper = bisect.bisect_right(
        bag_times, control_bag_time_s + TRAJECTORY_BAG_FUTURE_TOLERANCE_S
    )
    for index in range(upper - 1, -1, -1):
        trajectory = trajectories[index]
        if trajectory.origin_time_s > control_query_time_s + TRAJECTORY_ORIGIN_FUTURE_TOLERANCE_S:
            continue
        accelerations: list[tuple[float, float]] = []
        valid = True
        for offset_s in PREVIEW_OFFSETS_S:
            acceleration = point_acceleration_at_target(
                trajectory, control_query_time_s + offset_s
            )
            if acceleration is None:
                valid = False
                break
            accelerations.append(acceleration)
        if valid:
            return ForecastSelection(trajectory, tuple(accelerations))
    return None


def forecast_to_one_second(
    preview_accelerations_xy: Sequence[tuple[float, float]],
) -> list[tuple[float, float]]:
    if len(preview_accelerations_xy) != len(PREVIEW_OFFSETS_S):
        raise ValueError("forecast requires exactly 0/0.05/0.10/0.15 s preview samples")
    if not all(finite(item) for item in preview_accelerations_xy):
        raise ValueError("forecast acceleration must be finite")
    output = list(preview_accelerations_xy)
    output.extend([preview_accelerations_xy[-1]] * (HORIZON_STEPS - len(output)))
    if len(output) != HORIZON_STEPS:
        raise AssertionError("forecast horizon construction mismatch")
    return output


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_NOT_SUPPORTED
    if all(float(item["shared_fraction_of_full_future"]) >= MIN_SHARED_FRACTION for item in episodes):
        return SUPPORTED
    return OVERLAP_NOT_SUPPORTED


def evaluate_episode(bag: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    trajectories, invalid_trajectory_messages = parse_runtime_trajectories(bag)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_count = 0
    forecast_available_count = 0
    shared_count = 0
    nonfinite_forecast_count = 0
    future_published_usage_count = 0
    record_pair_failures = 0
    future_disturbance_coverage_failures = 0
    trajectory_bag_ages: list[float] = []
    trajectory_origin_ages: list[float] = []
    errors_by_offset: dict[float, list[float]] = {offset: [] for offset in PREVIEW_OFFSETS_S}
    pooled_errors: list[float] = []
    varying_forecast_count = 0

    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            record_pair_failures += 1
            continue
        actual = future_deck_acceleration(physical_deck, sample.time_s)
        if actual is None:
            future_disturbance_coverage_failures += 1
            continue
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        actual_result = solve_xy_feasibility(sample, previous_control, actual, INNER_CONSERVATIVE)
        if not bool(actual_result["feasible"]):
            continue
        full_future_count += 1

        control_query_time_s = record.value("query_time_s")
        selection = select_causal_forecast(trajectories, sample.time_s, control_query_time_s)
        if selection is None:
            continue
        forecast_available_count += 1
        if selection.trajectory.bag_time_s > sample.time_s + TRAJECTORY_BAG_FUTURE_TOLERANCE_S:
            future_published_usage_count += 1
        if selection.trajectory.origin_time_s > control_query_time_s + TRAJECTORY_ORIGIN_FUTURE_TOLERANCE_S:
            future_published_usage_count += 1
        trajectory_bag_ages.append(sample.time_s - selection.trajectory.bag_time_s)
        trajectory_origin_ages.append(control_query_time_s - selection.trajectory.origin_time_s)

        preview = selection.accelerations_xy
        if not all(finite(item) for item in preview):
            nonfinite_forecast_count += 1
            continue
        if any(
            math.hypot(item[0] - preview[0][0], item[1] - preview[0][1]) > NUMERIC_TOLERANCE
            for item in preview[1:]
        ):
            varying_forecast_count += 1

        for offset_s, predicted in zip(PREVIEW_OFFSETS_S, preview):
            truth = physical_acceleration(physical_deck, sample.time_s + offset_s)
            if truth is None or not finite(truth):
                continue
            error = math.hypot(predicted[0] - truth[0], predicted[1] - truth[1])
            errors_by_offset[offset_s].append(error)
            pooled_errors.append(error)

        forecast = forecast_to_one_second(preview)
        if solve_xy_shared_feasibility(sample, previous_control, actual, forecast):
            shared_count += 1

    expected_count = EXPECTED_FULL_FUTURE_COUNTS[episode_name(bag)]
    availability_fraction = forecast_available_count / full_future_count if full_future_count else 0.0
    shared_fraction = shared_count / full_future_count if full_future_count else 0.0
    return {
        "bag": str(bag),
        "episode": episode_name(bag),
        "sample_count": len(samples),
        "runtime_trajectory_message_count": len(trajectories),
        "invalid_runtime_trajectory_message_count": invalid_trajectory_messages,
        "record_pair_failure_count": record_pair_failures,
        "future_disturbance_coverage_failure_count": future_disturbance_coverage_failures,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": expected_count,
        "causal_forecast_available_count": forecast_available_count,
        "causal_forecast_availability_fraction": availability_fraction,
        "future_published_trajectory_usage_count": future_published_usage_count,
        "nonfinite_forecast_count": nonfinite_forecast_count,
        "trajectory_bag_age_s": summary(trajectory_bag_ages),
        "trajectory_origin_age_s": summary(trajectory_origin_ages),
        "acceleration_vector_error_mps2_by_offset": {
            f"{offset_s:.2f}": summary(errors_by_offset[offset_s])
            for offset_s in PREVIEW_OFFSETS_S
        },
        "pooled_acceleration_vector_error_mps2": summary(pooled_errors),
        "varying_preview_forecast_count": varying_forecast_count,
        "varying_preview_forecast_fraction": (
            varying_forecast_count / forecast_available_count if forecast_available_count else 0.0
        ),
        "shared_feasible_count": shared_count,
        "shared_fraction_of_full_future": shared_fraction,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs=2, type=Path)
    args = parser.parse_args()
    validate_paths(args.bags)

    episodes = [evaluate_episode(path) for path in args.bags]
    provenance_ok = all(
        int(item["full_future_inner_count"]) == int(item["expected_full_future_inner_count"])
        and float(item["causal_forecast_availability_fraction"]) >= MIN_CAUSAL_AVAILABILITY
        and int(item["future_published_trajectory_usage_count"]) == 0
        and int(item["nonfinite_forecast_count"]) == 0
        for item in episodes
    )
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline forecast scoring and actual-vs-online shared-control-set qualification only",
        "new_sitl_run": False,
        "runtime_forecast_source": TRAJECTORY_TOPIC,
        "preview_horizon_s": PREVIEW_HORIZON_S,
        "preview_offsets_s": list(PREVIEW_OFFSETS_S),
        "forecast_semantics": "latest causal runtime trajectory; absolute control-query targets at 0/0.05/0.10/0.15 s; then ZOH to 1.0 s",
        "episodes": episodes,
        "gate": {
            "full_future_cohort_expected": EXPECTED_FULL_FUTURE_COUNTS,
            "minimum_causal_availability": MIN_CAUSAL_AVAILABILITY,
            "minimum_shared_fraction": MIN_SHARED_FRACTION,
            "provenance_pass": provenance_ok,
        },
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
