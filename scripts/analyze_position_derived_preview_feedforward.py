#!/usr/bin/env python3
"""Validate a position-derived preview average-velocity feedforward on frozen Bags."""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import (
    GROUND_TRUTH_TOPIC,
    LOCAL_POSITION_TOPIC,
    TRAJECTORY_TOPIC,
    WORLD_ORIGIN,
    duration_seconds,
    finite,
    load_ros_modules,
    stamp_seconds,
)
from evaluate_horizontal_tracking import GeodeticPosition, world_enu_to_local_ned

LOOKAHEAD_S = 0.45
VELOCITY_P95_BUDGET_MPS = 0.15
MIN_VALID_COVERAGE = 0.95
TIME_TOLERANCE_S = 1.0e-6


@dataclass(frozen=True)
class TimedPosition3:
    time_s: float
    position: tuple[float, float, float]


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


def interpolate_position(
    samples: Sequence[TimedPosition3], time_s: float
) -> TimedPosition3 | None:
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
    return TimedPosition3(
        time_s,
        tuple(
            before.position[i] + ratio * (after.position[i] - before.position[i])
            for i in range(3)
        ),
    )


def episode_name_from_bag(bag: Path) -> str:
    return bag.parent.name if bag.name == "bag" else bag.name


def scenario_from_episode(episode: str) -> str:
    if "_s" not in episode:
        raise ValueError(f"cannot infer scenario from episode name: {episode}")
    return episode.rsplit("_s", 1)[0]


def load_episode(bag: Path) -> dict[str, Any]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {GROUND_TRUTH_TOPIC, LOCAL_POSITION_TOPIC, TRAJECTORY_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    raw_truth: list[tuple[float, tuple[float, float, float]]] = []
    local_positions: list[Any] = []
    trajectories: list[Any] = []
    invalid_ground_truth = 0
    invalid_trajectory = 0
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == GROUND_TRUTH_TOPIC:
            position = message.pose.pose.position
            values = (float(position.x), float(position.y), float(position.z))
            if finite(values):
                raw_truth.append((stamp_seconds(message.header.stamp), values))
            else:
                invalid_ground_truth += 1
        elif topic == LOCAL_POSITION_TOPIC:
            if finite((message.ref_lat, message.ref_lon, message.ref_alt)):
                local_positions.append(message)
        elif topic == TRAJECTORY_TOPIC:
            if (
                message.header.frame_id == "uav_origin_ned"
                and message.joint_names == ["deck_landing_up"]
            ):
                trajectories.append(message)
            else:
                invalid_trajectory += 1

    reference = next(
        (
            message for message in local_positions
            if bool(message.xy_global) and bool(message.z_global)
        ),
        None,
    )
    if reference is None:
        raise RuntimeError(f"{bag}: no valid PX4 local geodetic reference")
    local_origin = GeodeticPosition(
        float(reference.ref_lat), float(reference.ref_lon), float(reference.ref_alt)
    )
    deck_truth = sorted(
        (
            TimedPosition3(
                time_s,
                tuple(
                    float(value)
                    for value in world_enu_to_local_ned(position, WORLD_ORIGIN, local_origin)
                ),
            )
            for time_s, position in raw_truth
        ),
        key=lambda item: item.time_s,
    )

    errors: list[float] = []
    attempted = 0
    valid = 0
    future_boundary_exclusions = 0
    interpolation_failures = 0
    missing_required_points = 0
    nonfinite_preview = 0

    for trajectory in trajectories:
        attempted += 1
        points_by_time: dict[float, Any] = {}
        trajectory_invalid = False
        for point in trajectory.points:
            relative_time_s = round(duration_seconds(point.time_from_start), 6)
            if len(point.transforms) != 1:
                trajectory_invalid = True
                break
            transform = point.transforms[0]
            values = (
                transform.translation.x,
                transform.translation.y,
                transform.translation.z,
            )
            if not finite(values):
                trajectory_invalid = True
                break
            points_by_time[relative_time_s] = transform
        if trajectory_invalid:
            invalid_trajectory += 1
            continue
        point0 = points_by_time.get(0.0)
        point_tau = points_by_time.get(LOOKAHEAD_S)
        if point0 is None or point_tau is None:
            missing_required_points += 1
            continue
        predicted_preview = (
            (point_tau.translation.x - point0.translation.x) / LOOKAHEAD_S,
            (point_tau.translation.y - point0.translation.y) / LOOKAHEAD_S,
        )
        if not finite(predicted_preview):
            nonfinite_preview += 1
            continue

        publish_time_s = stamp_seconds(trajectory.header.stamp)
        current_truth = interpolate_position(deck_truth, publish_time_s)
        future_truth = interpolate_position(deck_truth, publish_time_s + LOOKAHEAD_S)
        if current_truth is None or future_truth is None:
            if deck_truth and publish_time_s + LOOKAHEAD_S > deck_truth[-1].time_s:
                future_boundary_exclusions += 1
            else:
                interpolation_failures += 1
            continue
        truth_preview = (
            (future_truth.position[0] - current_truth.position[0]) / LOOKAHEAD_S,
            (future_truth.position[1] - current_truth.position[1]) / LOOKAHEAD_S,
        )
        error = math.hypot(
            predicted_preview[0] - truth_preview[0],
            predicted_preview[1] - truth_preview[1],
        )
        if not math.isfinite(error):
            nonfinite_preview += 1
            continue
        errors.append(error)
        valid += 1

    coverage = valid / attempted if attempted else 0.0
    metrics = summary(errors)
    p95 = metrics["p95"]
    passed = (
        attempted > 0
        and coverage >= MIN_VALID_COVERAGE
        and p95 is not None
        and p95 <= VELOCITY_P95_BUDGET_MPS
        and invalid_ground_truth == 0
        and invalid_trajectory == 0
        and interpolation_failures == 0
        and missing_required_points == 0
        and nonfinite_preview == 0
    )
    episode = episode_name_from_bag(bag)
    return {
        "episode": episode,
        "scenario": scenario_from_episode(episode),
        "bag": str(bag),
        "attempted": attempted,
        "valid": valid,
        "valid_coverage": coverage,
        "preview_velocity_error_mps": metrics,
        "_error_samples_mps": errors,
        "exclusions": {
            "future_boundary": future_boundary_exclusions,
            "ground_truth_interpolation_failure": interpolation_failures,
            "invalid_ground_truth": invalid_ground_truth,
            "invalid_trajectory": invalid_trajectory,
            "missing_required_points": missing_required_points,
            "nonfinite_preview": nonfinite_preview,
        },
        "passed": passed,
    }


def aggregate(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    scenarios: dict[str, list[dict[str, Any]]] = {}
    matrix_errors: list[float] = []
    for episode in episodes:
        scenarios.setdefault(str(episode["scenario"]), []).append(episode)
        matrix_errors.extend(float(value) for value in episode["_error_samples_mps"])

    scenario_results: dict[str, Any] = {}
    for scenario, rows in scenarios.items():
        pooled_errors = [
            float(value)
            for row in rows
            for value in row["_error_samples_mps"]
        ]
        episode_p95_values = [
            float(row["preview_velocity_error_mps"]["p95"])
            for row in rows
            if row["preview_velocity_error_mps"]["p95"] is not None
        ]
        pooled_summary = summary(pooled_errors)
        pooled_p95 = pooled_summary["p95"]
        worst_episode_p95 = max(episode_p95_values) if episode_p95_values else None
        scenario_results[scenario] = {
            "episode_count": len(rows),
            "episode_pass_count": sum(bool(row["passed"]) for row in rows),
            "pooled_preview_velocity_error_mps": pooled_summary,
            "worst_episode_p95_mps": worst_episode_p95,
            "passed": (
                len(rows) == 3
                and all(bool(row["passed"]) for row in rows)
                and pooled_p95 is not None
                and pooled_p95 <= VELOCITY_P95_BUDGET_MPS
            ),
        }

    matrix_summary = summary(matrix_errors)
    matrix_p95 = matrix_summary["p95"]
    matrix_worst_episode_p95 = max(
        (
            float(row["preview_velocity_error_mps"]["p95"])
            for row in episodes
            if row["preview_velocity_error_mps"]["p95"] is not None
        ),
        default=None,
    )
    all_scenarios = {"static", "rollpitch", "combined", "rigid_body_motion"}
    matrix_passed = (
        len(episodes) == 12
        and set(scenario_results) == all_scenarios
        and all(result["passed"] for result in scenario_results.values())
        and matrix_p95 is not None
        and matrix_p95 <= VELOCITY_P95_BUDGET_MPS
    )
    public_episodes = [
        {key: value for key, value in episode.items() if key != "_error_samples_mps"}
        for episode in episodes
    ]
    return {
        "schema_version": 1,
        "method": "position_derived_preview_average_velocity",
        "lookahead_s": LOOKAHEAD_S,
        "velocity_p95_budget_mps": VELOCITY_P95_BUDGET_MPS,
        "minimum_valid_coverage": MIN_VALID_COVERAGE,
        "episodes": public_episodes,
        "scenarios": scenario_results,
        "matrix": {
            "episode_count": len(episodes),
            "episode_pass_count": sum(bool(row["passed"]) for row in episodes),
            "pooled_preview_velocity_error_mps": matrix_summary,
            "worst_episode_p95_mps": matrix_worst_episode_p95,
            "passed": matrix_passed,
        },
        "status": "POSITION_DERIVED_PREVIEW_FF_SUPPORTED" if matrix_passed else "POSITION_DERIVED_PREVIEW_FF_NOT_SUPPORTED",
        "ground_truth_usage": "offline scoring only",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()
    if len(args.bags) != 12:
        parser.error("exactly 12 frozen episode Bags are required")
    result = aggregate([load_episode(bag) for bag in args.bags])
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0 if result["matrix"]["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
