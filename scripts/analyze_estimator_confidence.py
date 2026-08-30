#!/usr/bin/env python3
"""在 frozen strict replay 上验证 DeckMotionEstimator covariance 的误差排序能力。"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import statistics
import subprocess
from typing import Any, Optional, Sequence

from evaluate_deck_motion_shadow import (
    DEFAULT_UAV_MODEL_NAME,
    GROUND_TRUTH_TOPIC,
    LOCAL_POSITION_TOPIC,
    PREDICTION_HORIZON_S,
    Q_BODY_DECK,
    Q_NED_ENU,
    RigidState,
    UAV_GROUND_TRUTH_TOPIC,
    WORLD_ORIGIN,
    derivative_truth,
    duration_seconds,
    finite,
    interpolate_truth,
    load_ros_modules,
    normalize_quaternion,
    normalize_quaternion_or_none,
    prediction_truth,
    quaternion_multiply,
    quaternion_rotate,
    stamp_seconds,
    state_errors,
    vector_difference,
    vector_norm,
    with_finite_difference_velocity,
)
from evaluate_horizontal_tracking import GeodeticPosition, world_enu_to_local_ned
from replay_deck_motion_estimator import (
    TRAJECTORY_TOPIC,
    build_replay_input,
    compare_replay,
    compare_timing_provenance,
    load_episode_inputs,
    parse_replay_output,
)

EXPECTED_SCENARIOS = ("static", "rollpitch", "combined", "rigid_body_motion")
DYNAMIC_SCENARIOS = ("rollpitch", "combined", "rigid_body_motion")
COVARIANCE_SYMMETRY_TOLERANCE = 1.0e-10
COVARIANCE_NEGATIVE_ZERO_TOLERANCE = 1.0e-12
PAIR_TOLERANCE_S = 1.0e-9

TRANSLATION_ERROR_KEYS = (
    "acceleration_error_mps2",
    "future_horizontal_position_error_m",
    "future_vertical_position_error_m",
    "future_linear_velocity_vector_error_mps",
    "future_horizontal_velocity_error_mps",
    "future_vertical_velocity_error_mps",
)
ROTATION_ERROR_KEYS = (
    "angular_acceleration_error_radps2",
    "future_normal_error_deg",
    "future_yaw_error_deg",
    "future_angular_velocity_vector_error_radps",
)


@dataclass(frozen=True)
class CovarianceRecord:
    index: int
    valid: bool
    sample_time_s: Optional[float]
    translation: Optional[tuple[float, ...]]
    rotation: Optional[tuple[float, ...]]


@dataclass(frozen=True)
class FutureRecord:
    index: int
    bag_time_s: float
    publish_time_s: float
    target_time_s: float
    state: RigidState


@dataclass(frozen=True)
class ConfidenceSample:
    episode: str
    scenario: str
    seed: int
    trajectory_index: int
    estimator_sample_time_s: float
    publish_time_s: float
    target_time_s: float
    translation_uncertainty_mps2: float
    rotation_uncertainty_radps2: float
    translation_std_x_mps2: float
    translation_std_y_mps2: float
    translation_std_z_mps2: float
    rotation_std_x_radps2: float
    rotation_std_y_radps2: float
    rotation_std_z_radps2: float
    estimated_acceleration_x_mps2: float
    estimated_acceleration_y_mps2: float
    estimated_acceleration_z_mps2: float
    truth_acceleration_x_mps2: float
    truth_acceleration_y_mps2: float
    truth_acceleration_z_mps2: float
    acceleration_error_mps2: float
    estimated_angular_acceleration_x_radps2: float
    estimated_angular_acceleration_y_radps2: float
    estimated_angular_acceleration_z_radps2: float
    truth_angular_acceleration_x_radps2: float
    truth_angular_acceleration_y_radps2: float
    truth_angular_acceleration_z_radps2: float
    angular_acceleration_error_radps2: float
    future_horizontal_position_error_m: float
    future_vertical_position_error_m: float
    future_linear_velocity_vector_error_mps: float
    future_horizontal_velocity_error_mps: float
    future_vertical_velocity_error_mps: float
    future_normal_error_deg: float
    future_yaw_error_deg: float
    future_angular_velocity_vector_error_radps: float


def scenario_seed(episode: str) -> tuple[str, int]:
    if "_s" not in episode:
        raise ValueError(f"invalid episode name: {episode}")
    scenario, seed_text = episode.rsplit("_s", 1)
    return scenario, int(seed_text)


def percentile(values: Sequence[float], probability: float) -> Optional[float]:
    clean = sorted(value for value in values if math.isfinite(value))
    if not clean:
        return None
    position = probability * (len(clean) - 1)
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return clean[lower]
    return clean[lower] + (position - lower) * (clean[upper] - clean[lower])


def value_summary(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [value for value in values if math.isfinite(value)]
    if not clean:
        return {
            "count": 0, "min": None, "mean": None, "median": None,
            "p90": None, "p95": None, "max": None,
        }
    return {
        "count": len(clean),
        "min": min(clean),
        "mean": sum(clean) / len(clean),
        "median": percentile(clean, 0.50),
        "p90": percentile(clean, 0.90),
        "p95": percentile(clean, 0.95),
        "max": max(clean),
    }


def pearson(a: Sequence[float], b: Sequence[float]) -> Optional[float]:
    pairs = [(x, y) for x, y in zip(a, b) if math.isfinite(x) and math.isfinite(y)]
    if len(pairs) < 2:
        return None
    xs, ys = zip(*pairs)
    mean_x = sum(xs) / len(xs)
    mean_y = sum(ys) / len(ys)
    dx = [value - mean_x for value in xs]
    dy = [value - mean_y for value in ys]
    denominator = math.sqrt(sum(value * value for value in dx) * sum(value * value for value in dy))
    if denominator <= 1.0e-15:
        return None
    return sum(x * y for x, y in zip(dx, dy)) / denominator


def average_ranks(values: Sequence[float]) -> list[float]:
    order = sorted(range(len(values)), key=lambda index: (values[index], index))
    ranks = [0.0] * len(values)
    start = 0
    while start < len(order):
        end = start + 1
        while end < len(order) and values[order[end]] == values[order[start]]:
            end += 1
        average = 0.5 * ((start + 1) + end)
        for position in range(start, end):
            ranks[order[position]] = average
        start = end
    return ranks


def spearman(a: Sequence[float], b: Sequence[float]) -> Optional[float]:
    pairs = [(x, y) for x, y in zip(a, b) if math.isfinite(x) and math.isfinite(y)]
    if len(pairs) < 2:
        return None
    xs, ys = zip(*pairs)
    return pearson(average_ranks(xs), average_ranks(ys))


def validate_covariance_block(
    values: Sequence[float],
) -> tuple[Optional[tuple[float, ...]], Optional[str], bool]:
    if len(values) != 9 or not all(math.isfinite(value) for value in values):
        return None, "nonfinite_or_wrong_size", False
    for row in range(3):
        for column in range(3):
            if abs(values[3 * row + column] - values[3 * column + row]) > COVARIANCE_SYMMETRY_TOLERANCE:
                return None, "nonsymmetric", False
    normalized = list(values)
    handled_negative_zero = False
    for diagonal_index in (0, 4, 8):
        value = normalized[diagonal_index]
        if value < -COVARIANCE_NEGATIVE_ZERO_TOLERANCE:
            return None, "negative_diagonal", False
        if value < 0.0:
            normalized[diagonal_index] = 0.0
            handled_negative_zero = True
    trace = normalized[0] + normalized[4] + normalized[8]
    if not math.isfinite(trace) or trace < 0.0:
        return None, "invalid_trace", handled_negative_zero
    return tuple(normalized), None, handled_negative_zero


def trace_uncertainty(values: Sequence[float]) -> float:
    normalized, reason, _ = validate_covariance_block(values)
    if normalized is None:
        raise ValueError(f"invalid covariance: {reason}")
    return math.sqrt(normalized[0] + normalized[4] + normalized[8])


def inject_covariance_queries(replay_input: str) -> str:
    lines: list[str] = []
    for line in replay_input.splitlines():
        lines.append(line)
        if line.startswith("PREDICT "):
            fields = line.split()
            lines.append(f"COVARIANCE {fields[1]}")
    return "\n".join(lines) + "\n"


def parse_covariance_output(text: str) -> dict[int, CovarianceRecord]:
    records: dict[int, CovarianceRecord] = {}
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields or fields[0] != "C":
            continue
        index = int(fields[1])
        valid = fields[2] == "1"
        if not valid:
            records[index] = CovarianceRecord(index, False, None, None, None)
            continue
        values = [float(value) for value in fields[3:]]
        if len(values) != 19:
            raise RuntimeError(f"unexpected covariance field count for {index}: {len(values)}")
        records[index] = CovarianceRecord(
            index=index,
            valid=True,
            sample_time_s=values[0],
            translation=tuple(values[1:10]),
            rotation=tuple(values[10:19]),
        )
    return records


def run_covariance_replay(
    episode_dir: Path, executable: Path
) -> tuple[dict[str, Any], dict[int, CovarianceRecord], dict[str, Any]]:
    inputs = load_episode_inputs(episode_dir / "bag", require_provenance=True)
    replay_input = build_replay_input(episode_dir, inputs, require_provenance=True)
    completed = subprocess.run(
        [str(executable)],
        input=inject_covariance_queries(replay_input),
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(f"confidence replay failed for {episode_dir.name}: {completed.stderr.strip()}")
    predictions, _updates, timings = parse_replay_output(completed.stdout)
    equivalence, _frames = compare_replay(inputs["trajectories"], predictions)
    timing_metrics = compare_timing_provenance(inputs["odometry_timing"], timings)
    ordering_metrics = inputs.get("estimator_event_ordering")
    equivalence["timing_provenance_pass"] = bool(timing_metrics["pass"])
    equivalence["estimator_event_ordering_pass"] = bool(
        ordering_metrics is not None and ordering_metrics["pass"]
    )
    equivalence["strict_equivalence_pass"] = bool(
        equivalence["strict_equivalence_pass"]
        and equivalence["timing_provenance_pass"]
        and equivalence["estimator_event_ordering_pass"]
    )
    if not equivalence["strict_equivalence_pass"]:
        raise RuntimeError(f"strict replay regression in {episode_dir.name}")
    covariance = parse_covariance_output(completed.stdout)
    return inputs, covariance, equivalence


def load_truth_and_future(
    bag_path: Path, uav_model_name: str = DEFAULT_UAV_MODEL_NAME
) -> tuple[list[RigidState], list[RigidState], list[FutureRecord], dict[str, int]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC, LOCAL_POSITION_TOPIC, TRAJECTORY_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag missing confidence scoring topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    deck_world: list[RigidState] = []
    uav_world: list[RigidState] = []
    local_positions: list[Any] = []
    raw_future: list[tuple[float, float, Any]] = []
    counts = {"invalid_ground_truth": 0, "invalid_future_trajectory": 0}

    while reader.has_next():
        topic, serialized, bag_timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        bag_time_s = bag_timestamp_ns * 1.0e-9
        if topic == GROUND_TRUTH_TOPIC:
            pose = message.pose.pose
            twist = message.twist.twist
            q_enu_body = normalize_quaternion_or_none(
                (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
            )
            values = (
                pose.position.x, pose.position.y, pose.position.z,
                twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z,
            )
            if q_enu_body is None or not finite(values):
                counts["invalid_ground_truth"] += 1
                continue
            q_ned_body = normalize_quaternion(quaternion_multiply(Q_NED_ENU, q_enu_body))
            deck_world.append(
                RigidState(
                    stamp_seconds(message.header.stamp),
                    (pose.position.x, pose.position.y, pose.position.z),
                    normalize_quaternion(quaternion_multiply(q_ned_body, Q_BODY_DECK)),
                    (twist.linear.y, twist.linear.x, -twist.linear.z),
                    quaternion_rotate(q_ned_body, (twist.angular.x, twist.angular.y, twist.angular.z)),
                )
            )
        elif topic == UAV_GROUND_TRUTH_TOPIC:
            if message.child_frame_id != uav_model_name + "/base_link":
                continue
            pose = message.pose.pose
            q_enu_body = normalize_quaternion_or_none(
                (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
            )
            values = (pose.position.x, pose.position.y, pose.position.z)
            if q_enu_body is None or not finite(values):
                counts["invalid_ground_truth"] += 1
                continue
            uav_world.append(
                RigidState(
                    stamp_seconds(message.header.stamp),
                    values,
                    normalize_quaternion(quaternion_multiply(Q_NED_ENU, q_enu_body)),
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 0.0),
                )
            )
        elif topic == LOCAL_POSITION_TOPIC:
            local_positions.append(message)
        elif topic == TRAJECTORY_TOPIC:
            future = None
            for point in message.points:
                if abs(duration_seconds(point.time_from_start) - PREDICTION_HORIZON_S) <= 1.0e-9:
                    future = point
                    break
            if (
                future is None or len(future.transforms) != 1
                or len(future.velocities) != 1 or len(future.accelerations) != 1
            ):
                counts["invalid_future_trajectory"] += 1
                continue
            raw_future.append((bag_time_s, stamp_seconds(message.header.stamp), future))

    reference = next(
        (
            message for message in local_positions
            if bool(message.xy_global) and bool(message.z_global)
            and finite((message.ref_lat, message.ref_lon, message.ref_alt))
        ),
        None,
    )
    if reference is None:
        raise RuntimeError("no valid PX4 local geodetic reference for confidence scoring")
    local_origin = GeodeticPosition(float(reference.ref_lat), float(reference.ref_lon), float(reference.ref_alt))

    def to_local_ned(sample: RigidState) -> RigidState:
        return RigidState(
            sample.time_s,
            world_enu_to_local_ned(sample.position, WORLD_ORIGIN, local_origin),
            sample.orientation,
            sample.linear_velocity,
            sample.angular_velocity,
        )

    deck_truth = sorted((to_local_ned(sample) for sample in deck_world), key=lambda sample: sample.time_s)
    uav_truth = with_finite_difference_velocity([to_local_ned(sample) for sample in uav_world])
    raw_future.sort(key=lambda item: item[0])
    futures: list[FutureRecord] = []
    for index, (bag_time_s, publish_time_s, point) in enumerate(raw_future):
        transform = point.transforms[0]
        velocity = point.velocities[0]
        values = (
            transform.translation.x, transform.translation.y, transform.translation.z,
            transform.rotation.w, transform.rotation.x, transform.rotation.y, transform.rotation.z,
            velocity.linear.x, velocity.linear.y, velocity.linear.z,
            velocity.angular.x, velocity.angular.y, velocity.angular.z,
        )
        orientation = normalize_quaternion_or_none(values[3:7])
        if orientation is None or not finite(values):
            counts["invalid_future_trajectory"] += 1
            continue
        target_time_s = publish_time_s + PREDICTION_HORIZON_S
        futures.append(
            FutureRecord(
                index=index,
                bag_time_s=bag_time_s,
                publish_time_s=publish_time_s,
                target_time_s=target_time_s,
                state=RigidState(
                    target_time_s,
                    tuple(values[0:3]),  # type: ignore[arg-type]
                    orientation,
                    tuple(values[7:10]),  # type: ignore[arg-type]
                    tuple(values[10:13]),  # type: ignore[arg-type]
                ),
            )
        )
    return deck_truth, uav_truth, futures, counts


def score_episode(
    episode_dir: Path, executable: Path
) -> tuple[list[ConfidenceSample], dict[str, int], dict[str, Any]]:
    inputs, covariance, equivalence = run_covariance_replay(episode_dir, executable)
    deck_truth, uav_truth, futures, load_counts = load_truth_and_future(episode_dir / "bag")
    trajectories = inputs["trajectories"]
    if len(futures) != len(trajectories):
        raise RuntimeError(
            f"future/origin count mismatch in {episode_dir.name}: {len(futures)} != {len(trajectories)}"
        )
    future_by_index = {item.index: item for item in futures}
    scenario, seed = scenario_seed(episode_dir.name)
    exclusions = {
        "future_ground_truth_out_of_bounds": 0,
        "ground_truth_interpolation_unavailable": 0,
        "covariance_invalid": 0,
        "strict_pairing_missing": 0,
        "numerical_negative_zero_handled": 0,
        **load_counts,
    }
    samples: list[ConfidenceSample] = []

    for trajectory in trajectories:
        cov = covariance.get(trajectory.index)
        future = future_by_index.get(trajectory.index)
        if cov is None or not cov.valid or cov.sample_time_s is None or future is None:
            exclusions["strict_pairing_missing"] += 1
            continue
        if (
            abs(cov.sample_time_s - trajectory.sample_time_s) > 1.0e-6
            or abs(future.bag_time_s - trajectory.bag_time_s) > PAIR_TOLERANCE_S
            or abs(future.publish_time_s - trajectory.publish_time_s) > PAIR_TOLERANCE_S
        ):
            exclusions["strict_pairing_missing"] += 1
            continue
        translation_cov, translation_reason, translation_handled = validate_covariance_block(cov.translation or ())
        rotation_cov, rotation_reason, rotation_handled = validate_covariance_block(cov.rotation or ())
        if translation_handled or rotation_handled:
            exclusions["numerical_negative_zero_handled"] += 1
        if translation_cov is None or rotation_cov is None:
            exclusions["covariance_invalid"] += 1
            continue

        deck_future = interpolate_truth(deck_truth, future.target_time_s)
        uav_origin = interpolate_truth(uav_truth, trajectory.publish_time_s)
        if deck_future is None:
            if deck_truth and future.target_time_s > deck_truth[-1].time_s:
                exclusions["future_ground_truth_out_of_bounds"] += 1
            else:
                exclusions["ground_truth_interpolation_unavailable"] += 1
            continue
        derivatives = derivative_truth(deck_truth, trajectory.publish_time_s)
        if uav_origin is None or derivatives is None:
            exclusions["ground_truth_interpolation_unavailable"] += 1
            continue

        aligned_future = prediction_truth(deck_future, uav_origin)
        future_errors = state_errors(future.state, aligned_future)
        truth_acceleration = tuple(float(value) for value in derivatives[0])
        truth_angular_acceleration = tuple(float(value) for value in derivatives[1])
        acceleration_error = vector_norm(vector_difference(trajectory.linear_acceleration, truth_acceleration))
        angular_acceleration_error = vector_norm(
            vector_difference(trajectory.angular_acceleration, truth_angular_acceleration)
        )
        linear_velocity_error = vector_difference(
            future.state.linear_velocity, aligned_future.linear_velocity
        )
        angular_velocity_error = vector_difference(
            future.state.angular_velocity, aligned_future.angular_velocity
        )

        samples.append(
            ConfidenceSample(
                episode=episode_dir.name,
                scenario=scenario,
                seed=seed,
                trajectory_index=trajectory.index,
                estimator_sample_time_s=trajectory.sample_time_s,
                publish_time_s=trajectory.publish_time_s,
                target_time_s=future.target_time_s,
                translation_uncertainty_mps2=trace_uncertainty(translation_cov),
                rotation_uncertainty_radps2=trace_uncertainty(rotation_cov),
                translation_std_x_mps2=math.sqrt(translation_cov[0]),
                translation_std_y_mps2=math.sqrt(translation_cov[4]),
                translation_std_z_mps2=math.sqrt(translation_cov[8]),
                rotation_std_x_radps2=math.sqrt(rotation_cov[0]),
                rotation_std_y_radps2=math.sqrt(rotation_cov[4]),
                rotation_std_z_radps2=math.sqrt(rotation_cov[8]),
                estimated_acceleration_x_mps2=trajectory.linear_acceleration[0],
                estimated_acceleration_y_mps2=trajectory.linear_acceleration[1],
                estimated_acceleration_z_mps2=trajectory.linear_acceleration[2],
                truth_acceleration_x_mps2=truth_acceleration[0],
                truth_acceleration_y_mps2=truth_acceleration[1],
                truth_acceleration_z_mps2=truth_acceleration[2],
                acceleration_error_mps2=acceleration_error,
                estimated_angular_acceleration_x_radps2=trajectory.angular_acceleration[0],
                estimated_angular_acceleration_y_radps2=trajectory.angular_acceleration[1],
                estimated_angular_acceleration_z_radps2=trajectory.angular_acceleration[2],
                truth_angular_acceleration_x_radps2=truth_angular_acceleration[0],
                truth_angular_acceleration_y_radps2=truth_angular_acceleration[1],
                truth_angular_acceleration_z_radps2=truth_angular_acceleration[2],
                angular_acceleration_error_radps2=angular_acceleration_error,
                future_horizontal_position_error_m=float(future_errors["horizontal_position_m"]),
                future_vertical_position_error_m=float(future_errors["vertical_position_m"]),
                future_linear_velocity_vector_error_mps=vector_norm(linear_velocity_error),
                future_horizontal_velocity_error_mps=float(future_errors["horizontal_velocity_mps"]),
                future_vertical_velocity_error_mps=float(future_errors["vertical_velocity_mps"]),
                future_normal_error_deg=float(future_errors["normal_deg"]),
                future_yaw_error_deg=float(future_errors["yaw_deg"]),
                future_angular_velocity_vector_error_radps=vector_norm(angular_velocity_error),
            )
        )
    return samples, exclusions, equivalence


def correlation_metrics(
    samples: Sequence[ConfidenceSample], uncertainty_key: str, error_key: str
) -> dict[str, Any]:
    uncertainty = [float(getattr(sample, uncertainty_key)) for sample in samples]
    error = [float(getattr(sample, error_key)) for sample in samples]
    pearson_value = pearson(uncertainty, error)
    spearman_value = spearman(uncertainty, error)
    reason = None
    if pearson_value is None or spearman_value is None:
        reason = "uncertainty_or_error_variance_near_zero_or_insufficient_samples"
    return {
        "sample_count": len(samples),
        "pearson": pearson_value,
        "spearman": spearman_value,
        "not_defined_reason": reason,
    }


def grouped_correlations(
    samples: Sequence[ConfidenceSample], uncertainty_key: str, error_keys: Sequence[str]
) -> dict[str, Any]:
    return {
        key: correlation_metrics(samples, uncertainty_key, key)
        for key in error_keys
    }


def quintile_assignments(
    samples: Sequence[ConfidenceSample], uncertainty_key: str
) -> tuple[list[int], list[dict[str, Any]]]:
    n = len(samples)
    if n == 0:
        return [], []
    order = sorted(
        range(n),
        key=lambda index: (float(getattr(samples[index], uncertainty_key)), index),
    )
    assignments = [0] * n
    groups: list[list[int]] = [[] for _ in range(5)]
    for rank, sample_index in enumerate(order):
        quintile = min(4, (rank * 5) // n)
        assignments[sample_index] = quintile + 1
        groups[quintile].append(sample_index)
    thresholds = []
    for quintile, indices in enumerate(groups, start=1):
        values = [float(getattr(samples[index], uncertainty_key)) for index in indices]
        thresholds.append(
            {
                "quintile": f"Q{quintile}",
                "sample_count": len(values),
                "min": min(values) if values else None,
                "max": max(values) if values else None,
            }
        )
    return assignments, thresholds


def quintile_metrics(
    samples: Sequence[ConfidenceSample], uncertainty_key: str, error_keys: Sequence[str]
) -> dict[str, Any]:
    assignments, thresholds = quintile_assignments(samples, uncertainty_key)
    bins = []
    for quintile in range(1, 6):
        group = [sample for sample, assignment in zip(samples, assignments) if assignment == quintile]
        bins.append(
            {
                "quintile": f"Q{quintile}",
                "sample_count": len(group),
                "uncertainty": value_summary(
                    [float(getattr(sample, uncertainty_key)) for sample in group]
                ),
                "errors": {
                    key: value_summary([float(getattr(sample, key)) for sample in group])
                    for key in error_keys
                },
            }
        )
    return {"thresholds": thresholds, "bins": bins}


def tail_capture_metrics(
    samples: Sequence[ConfidenceSample], uncertainty_key: str, error_keys: Sequence[str]
) -> dict[str, Any]:
    assignments, _ = quintile_assignments(samples, uncertainty_key)
    q5 = {index for index, assignment in enumerate(assignments) if assignment == 5}
    result: dict[str, Any] = {}
    for key in error_keys:
        errors = [float(getattr(sample, key)) for sample in samples]
        item: dict[str, Any] = {}
        for label, probability in (("p90", 0.90), ("p95", 0.95)):
            threshold = percentile(errors, probability)
            tail = {index for index, error in enumerate(errors) if threshold is not None and error >= threshold}
            capture = len(tail & q5) / len(tail) if tail else None
            item[label] = {
                "threshold": threshold,
                "tail_sample_count": len(tail),
                "q5_capture": capture,
                "capture_lift": capture / 0.20 if capture is not None else None,
            }
        result[key] = item
    return result


def channel_statistics(
    samples: Sequence[ConfidenceSample], uncertainty_key: str, error_keys: Sequence[str]
) -> dict[str, Any]:
    dynamic = [sample for sample in samples if sample.scenario in DYNAMIC_SCENARIOS]
    per_scenario = {
        scenario: grouped_correlations(
            [sample for sample in samples if sample.scenario == scenario], uncertainty_key, error_keys
        )
        for scenario in EXPECTED_SCENARIOS
    }
    per_episode = {
        episode: grouped_correlations(
            [sample for sample in samples if sample.episode == episode], uncertainty_key, error_keys
        )
        for episode in sorted({sample.episode for sample in samples})
    }
    return {
        "pooled": grouped_correlations(samples, uncertainty_key, error_keys),
        "dynamic_only": grouped_correlations(dynamic, uncertainty_key, error_keys),
        "per_scenario": per_scenario,
        "per_episode": per_episode,
        "quintiles": quintile_metrics(samples, uncertainty_key, error_keys),
        "tail_capture": tail_capture_metrics(samples, uncertainty_key, error_keys),
    }


def _metric(result: dict[str, Any], group: str, key: str, field: str) -> Optional[float]:
    value = result[group][key][field]
    return None if value is None else float(value)


def classify_channel(
    result: dict[str, Any], direct_key: str, future_keys: Sequence[str]
) -> tuple[str, dict[str, Any]]:
    """使用预注册的保守排序门；混合证据统一进入 Diagnostic-Extension-Required。"""

    pooled_direct = _metric(result, "pooled", direct_key, "spearman")
    dynamic_direct = _metric(result, "dynamic_only", direct_key, "spearman")
    dynamic_scenario_values = [
        result["per_scenario"][scenario][direct_key]["spearman"] for scenario in DYNAMIC_SCENARIOS
    ]
    positive_dynamic_scenarios = sum(
        value is not None and float(value) >= 0.10 for value in dynamic_scenario_values
    )
    bins = result["quintiles"]["bins"]
    q1 = bins[0]["errors"][direct_key]["median"]
    q5 = bins[-1]["errors"][direct_key]["median"]
    q_trend = q1 is not None and q5 is not None and (
        (q1 <= 1.0e-15 and q5 > q1) or q5 >= 1.10 * q1
    )
    direct_tail = result["tail_capture"][direct_key]
    tail_supported = all(
        direct_tail[label]["capture_lift"] is not None
        and float(direct_tail[label]["capture_lift"]) >= 1.20
        for label in ("p90", "p95")
    )

    future_supported = []
    future_rejected = []
    for key in future_keys:
        pooled = _metric(result, "pooled", key, "spearman")
        dynamic = _metric(result, "dynamic_only", key, "spearman")
        p90_lift = result["tail_capture"][key]["p90"]["capture_lift"]
        future_supported.append(
            pooled is not None and pooled >= 0.15
            and dynamic is not None and dynamic >= 0.10
            and p90_lift is not None and float(p90_lift) >= 1.10
        )
        future_rejected.append(
            (pooled is None or abs(pooled) < 0.10)
            and (dynamic is None or abs(dynamic) < 0.10)
            and (p90_lift is None or float(p90_lift) <= 1.10)
        )

    supported = (
        pooled_direct is not None and pooled_direct >= 0.20
        and dynamic_direct is not None and dynamic_direct >= 0.15
        and positive_dynamic_scenarios >= 2
        and q_trend and tail_supported
        and sum(future_supported) >= max(1, math.ceil(len(future_keys) / 2))
    )
    rejected = (
        (pooled_direct is None or abs(pooled_direct) < 0.10)
        and (dynamic_direct is None or abs(dynamic_direct) < 0.10)
        and positive_dynamic_scenarios == 0
        and not q_trend
        and all(
            direct_tail[label]["capture_lift"] is None
            or float(direct_tail[label]["capture_lift"]) <= 1.10
            for label in ("p90", "p95")
        )
        and all(future_rejected)
    )
    classification = (
        "Confidence-Supported" if supported
        else "Confidence-Rejected" if rejected
        else "Diagnostic-Extension-Required"
    )
    evidence = {
        "rule_version": "frozen_marine_4x3_v1",
        "pooled_direct_spearman": pooled_direct,
        "dynamic_direct_spearman": dynamic_direct,
        "dynamic_scenarios_with_direct_spearman_ge_0_10": positive_dynamic_scenarios,
        "q1_to_q5_direct_median_ge_10pct": q_trend,
        "direct_p90_p95_capture_lift_ge_1_20": tail_supported,
        "future_targets_meeting_substantive_sorting_gate": sum(future_supported),
        "future_target_count": len(future_keys),
    }
    return classification, evidence


def aggregate_exclusions(per_episode: dict[str, dict[str, int]]) -> dict[str, int]:
    keys = sorted({key for counts in per_episode.values() for key in counts})
    return {key: sum(counts.get(key, 0) for counts in per_episode.values()) for key in keys}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_outputs(
    output_dir: Path,
    dataset_dir: Path,
    samples: Sequence[ConfidenceSample],
    exclusions: dict[str, int],
    per_episode_exclusions: dict[str, dict[str, int]],
    replay_equivalence: dict[str, Any],
    generation_commit: str,
    freeze_commit: str,
) -> dict[str, Any]:
    if output_dir.exists():
        raise FileExistsError(f"refusing to overwrite existing confidence output: {output_dir}")
    output_dir.mkdir(parents=True)
    translation = channel_statistics(
        samples, "translation_uncertainty_mps2", TRANSLATION_ERROR_KEYS
    )
    rotation = channel_statistics(
        samples, "rotation_uncertainty_radps2", ROTATION_ERROR_KEYS
    )
    translation_classification, translation_gate = classify_channel(
        translation, "acceleration_error_mps2", TRANSLATION_ERROR_KEYS[1:]
    )
    rotation_classification, rotation_gate = classify_channel(
        rotation, "angular_acceleration_error_radps2", ROTATION_ERROR_KEYS[1:]
    )

    csv_path = output_dir / "confidence_samples.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(asdict(samples[0]).keys()) if samples else [])
        if samples:
            writer.writeheader()
            writer.writerows(asdict(sample) for sample in samples)

    result: dict[str, Any] = {
        "dataset_directory": str(dataset_dir),
        "dataset_generation_commit": generation_commit,
        "dataset_freeze_commit": freeze_commit,
        "analysis_commit_if_available": None,
        "prediction_horizon_s": PREDICTION_HORIZON_S,
        "primary_uncertainty_definition": {
            "translation": "sqrt(trace(DeckMotionEstimate.translation_covariance[6:9,6:9])) [m/s^2]",
            "rotation": "sqrt(trace(DeckMotionEstimate.rotation_covariance[6:9,6:9])) [rad/s^2]",
        },
        "classification_rule": {
            "version": "frozen_marine_4x3_v1",
            "supported": "direct Spearman pooled>=0.20, dynamic>=0.15, >=2 dynamic scenarios>=0.10; Q5 direct median>=1.10*Q1 (or rises from zero); direct P90/P95 lift>=1.20; >=half future targets pooled>=0.15, dynamic>=0.10, P90 lift>=1.10",
            "rejected": "direct pooled/dynamic |Spearman|<0.10, zero dynamic scenarios>=0.10, no Q1->Q5 10% rise, direct tail lift<=1.10, and every future target lacks |Spearman|>=0.10 and P90 lift>1.10",
            "otherwise": "Diagnostic-Extension-Required",
        },
        "sample_counts": {
            "valid": len(samples),
            "per_episode": {
                episode: sum(sample.episode == episode for sample in samples)
                for episode in sorted(per_episode_exclusions)
            },
        },
        "exclusion_counts": exclusions,
        "per_episode_exclusion_counts": per_episode_exclusions,
        "strict_replay_equivalence": replay_equivalence,
        "translation": translation,
        "rotation": rotation,
        "conclusion": {
            "translation": translation_classification,
            "rotation": rotation_classification,
            "translation_gate_evidence": translation_gate,
            "rotation_gate_evidence": rotation_gate,
            "shared_confidence_law": "NOT_FROZEN",
            "translation_trusted_horizon": "NOT_FROZEN",
            "rotation_trusted_horizon": "NOT_FROZEN",
            "invalid_semantics": "covariance invalid => fail-closed diagnostic exclusion; production use NOT_IMPLEMENTED",
            "stale_semantics": "NOT_FROZEN",
            "low_confidence_semantics": "NOT_FROZEN",
        },
    }
    json_path = output_dir / "confidence_validation.json"
    json_path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    evidence_path = output_dir / "confidence_evidence.sha256"
    evidence_lines = [
        f"{sha256_file(json_path)}  {json_path.name}",
        f"{sha256_file(csv_path)}  {csv_path.name}",
    ]
    evidence_path.write_text("\n".join(evidence_lines) + "\n", encoding="utf-8")
    result["evidence_sha256"] = {
        json_path.name: sha256_file(json_path),
        csv_path.name: sha256_file(csv_path),
        evidence_path.name: sha256_file(evidence_path),
    }
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--matrix-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--replay-executable",
        type=Path,
        default=Path(
            "install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/"
            "deck_motion_estimator_replay"
        ),
    )
    parser.add_argument("--dataset-generation-commit", required=True)
    parser.add_argument("--dataset-freeze-commit", required=True)
    args = parser.parse_args()
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    expected = [
        f"{scenario}_s{seed}" for scenario in EXPECTED_SCENARIOS for seed in (1, 2, 3)
    ]
    missing = [episode for episode in expected if not (args.matrix_dir / episode / "bag").is_dir()]
    if missing:
        raise SystemExit("frozen matrix incomplete: " + ", ".join(missing))

    all_samples: list[ConfidenceSample] = []
    per_episode_exclusions: dict[str, dict[str, int]] = {}
    replay_equivalence: dict[str, Any] = {}
    for episode in expected:
        samples, exclusions, equivalence = score_episode(
            args.matrix_dir / episode, args.replay_executable
        )
        all_samples.extend(samples)
        per_episode_exclusions[episode] = exclusions
        replay_equivalence[episode] = {
            "paired_origin_count": equivalence["paired_origin_count"],
            "production_origin_count": equivalence["production_origin_count"],
            "timing_provenance_pass": equivalence["timing_provenance_pass"],
            "estimator_event_ordering_pass": equivalence["estimator_event_ordering_pass"],
            "strict_equivalence_pass": equivalence["strict_equivalence_pass"],
        }

    exclusions = aggregate_exclusions(per_episode_exclusions)
    result = write_outputs(
        args.output_dir,
        args.matrix_dir,
        all_samples,
        exclusions,
        per_episode_exclusions,
        replay_equivalence,
        args.dataset_generation_commit,
        args.dataset_freeze_commit,
    )
    print(json.dumps({
        "valid_samples": result["sample_counts"]["valid"],
        "exclusions": result["exclusion_counts"],
        "translation": result["conclusion"]["translation"],
        "rotation": result["conclusion"]["rotation"],
        "evidence_sha256": result["evidence_sha256"],
    }, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
