#!/usr/bin/env python3
"""Offline Phase-B calibration for recorded production 6DoF deck predictions.

Ground Truth is read only in this evaluator.  Candidate prediction means are the
recorded production trajectories; the C++ replay is used only to recover the
same-origin estimator covariance/provenance without changing estimator state.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
import statistics
import subprocess
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Iterable, Mapping, Sequence

import numpy as np
import yaml

from evaluate_deck_motion_shadow import (
    DEFAULT_UAV_MODEL_NAME,
    GROUND_TRUTH_TOPIC,
    LOCAL_POSITION_TOPIC,
    Q_BODY_DECK,
    Q_NED_ENU,
    TRAJECTORY_TOPIC,
    UAV_GROUND_TRUTH_TOPIC,
    WORLD_ORIGIN,
    GeodeticPosition,
    RigidState,
    duration_seconds,
    finite,
    interpolate_truth,
    load_ros_modules,
    normalize_quaternion,
    normalize_quaternion_or_none,
    quaternion_multiply,
    quaternion_rotate,
    stamp_seconds,
    with_finite_difference_velocity,
    world_enu_to_local_ned,
)
from replay_deck_motion_estimator import (
    build_replay_input,
    compare_replay,
    compare_timing_provenance,
    load_episode_inputs,
    parse_replay_output,
)

ALPHA = 0.05
NOMINAL_COVERAGE = 1.0 - ALPHA
CHI2_3_95 = 7.814727903251179
MATRIX_COVERAGE_GATE = 0.95
SCENARIO_COVERAGE_GATE = 0.93
VALID_COVERAGE_GATE = 0.95
PHASE_B_FINAL_SEED_MINIMUM = 50000
SCENARIO_INDEX = {
    "static": 0,
    "rollpitch": 5,
    "combined": 6,
    "rigid_body_motion": 7,
}
SPLIT_BASE = {"design": 30000, "heldout": 40000}
SUPPORT_POINTS_BODY_FRD = (
    (-0.125, -0.132, 0.227),
    (0.125, -0.132, 0.227),
    (-0.125, 0.132, 0.227),
    (0.125, 0.132, 0.227),
)
QUANTITIES = (
    "center_position_m",
    "contact_reference_position_m",
    "orientation_geodesic_rad",
    "normal_angle_rad",
    "linear_velocity_mps",
    "angular_velocity_radps",
    "contact_point_position_m",
    "contact_point_velocity_mps",
    "contact_normal_velocity_mps",
    "contact_tangential_velocity_mps",
)
VECTOR_QUANTITIES = {
    "center_position_m",
    "orientation_geodesic_rad",
    "linear_velocity_mps",
    "angular_velocity_radps",
}
REQUIRED_BAG_TOPICS = {
    GROUND_TRUTH_TOPIC,
    UAV_GROUND_TRUTH_TOPIC,
    LOCAL_POSITION_TOPIC,
    TRAJECTORY_TOPIC,
    "/landing/deck_motion_shadow/replay_provenance/odometry_timing",
    "/landing/deck_motion_shadow/replay_provenance/update_input",
    "/landing/deck_motion_shadow/replay_provenance/trajectory_origin",
}


@dataclass(frozen=True)
class StateCovarianceRecord:
    index: int
    valid: bool
    sample_time_s: float | None
    translation: tuple[float, ...] | None
    rotation: tuple[float, ...] | None


@dataclass(frozen=True)
class HorizonSample:
    episode: str
    scenario: str
    seed: int
    origin_index: int
    prediction_origin_s: float
    observation_time_s: float
    prediction_age_s: float
    horizon_s: float
    status: str
    scores: dict[str, float]
    vectors: dict[str, tuple[float, float, float]]
    covariance_bounds: dict[str, float]


def parse_episode_name(name: str) -> tuple[str, int]:
    match = re.fullmatch(r"(.+)_s([0-9]+)(?:_(?:baseline|shadow|control))?", name)
    if match is None:
        raise ValueError(f"cannot parse scenario/seed from episode name: {name}")
    return match.group(1), int(match.group(2))


def expected_formal_seed(scenario: str, replicate: int, split: str) -> int:
    if split not in SPLIT_BASE:
        raise ValueError(f"unsupported split: {split}")
    if scenario not in SCENARIO_INDEX:
        raise ValueError(f"scenario has no Phase-B index: {scenario}")
    if replicate < 1 or replicate > 20:
        raise ValueError("replicate must be in 1..20")
    return SPLIT_BASE[split] + 100 * SCENARIO_INDEX[scenario] + replicate


def validate_phase_b_seed(seed: int, split: str, scenario: str | None = None) -> int:
    if seed >= PHASE_B_FINAL_SEED_MINIMUM:
        raise ValueError("Phase B refuses final 50000+ controller-evaluation seeds")
    if split not in SPLIT_BASE:
        raise ValueError(f"unsupported split: {split}")
    base = SPLIT_BASE[split]
    valid: list[tuple[str, int]] = []
    scenarios = (scenario,) if scenario is not None else tuple(SCENARIO_INDEX)
    for candidate_scenario in scenarios:
        if candidate_scenario not in SCENARIO_INDEX:
            continue
        prefix = base + 100 * SCENARIO_INDEX[candidate_scenario]
        replicate = seed - prefix
        if 1 <= replicate <= 20:
            valid.append((candidate_scenario, replicate))
    if len(valid) != 1:
        raise ValueError(f"seed {seed} is not in the frozen Phase-B {split} namespace")
    return valid[0][1]


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(float(value) for value in values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def empirical_quantile_bound(scores: Sequence[float], probability: float = NOMINAL_COVERAGE) -> float:
    value = percentile(scores, probability)
    if value is None:
        raise ValueError("cannot calibrate empirical bound from empty scores")
    return float(value)


def conformal_bound(scores: Sequence[float], alpha: float = ALPHA) -> float:
    if not scores:
        raise ValueError("cannot calibrate conformal bound from empty scores")
    ordered = sorted(float(value) for value in scores)
    rank = int(math.ceil((len(ordered) + 1) * (1.0 - alpha)))
    rank = min(max(rank, 1), len(ordered))
    return ordered[rank - 1]


def normalize_quaternion_tuple(q: Sequence[float]) -> tuple[float, float, float, float]:
    if len(q) != 4 or not all(math.isfinite(float(value)) for value in q):
        raise ValueError("invalid quaternion")
    norm = math.sqrt(sum(float(value) * float(value) for value in q))
    if norm <= 1.0e-12:
        raise ValueError("invalid quaternion norm")
    return tuple(float(value) / norm for value in q)  # type: ignore[return-value]


def quaternion_conjugate(q: Sequence[float]) -> tuple[float, float, float, float]:
    w, x, y, z = normalize_quaternion_tuple(q)
    return (w, -x, -y, -z)


def so3_error_vector(
    predicted_wxyz: Sequence[float], truth_wxyz: Sequence[float]
) -> tuple[float, float, float]:
    predicted = normalize_quaternion_tuple(predicted_wxyz)
    truth = normalize_quaternion_tuple(truth_wxyz)
    error = normalize_quaternion_tuple(quaternion_multiply(quaternion_conjugate(predicted), truth))
    if error[0] < 0.0:
        error = tuple(-value for value in error)  # type: ignore[assignment]
    vector_norm = math.sqrt(error[1] ** 2 + error[2] ** 2 + error[3] ** 2)
    if vector_norm <= 1.0e-12:
        return (2.0 * error[1], 2.0 * error[2], 2.0 * error[3])
    angle = 2.0 * math.atan2(vector_norm, max(error[0], 0.0))
    scale = angle / vector_norm
    return (scale * error[1], scale * error[2], scale * error[3])


def so3_geodesic_error(predicted_wxyz: Sequence[float], truth_wxyz: Sequence[float]) -> float:
    vector = so3_error_vector(predicted_wxyz, truth_wxyz)
    return math.sqrt(sum(value * value for value in vector))


def normal_angle_error(predicted_wxyz: Sequence[float], truth_wxyz: Sequence[float]) -> float:
    predicted = quaternion_rotate(normalize_quaternion_tuple(predicted_wxyz), (0.0, 0.0, 1.0))
    truth = quaternion_rotate(normalize_quaternion_tuple(truth_wxyz), (0.0, 0.0, 1.0))
    dot = sum(a * b for a, b in zip(predicted, truth))
    return math.acos(max(-1.0, min(1.0, dot)))


def vector_add(a: Sequence[float], b: Sequence[float]) -> tuple[float, float, float]:
    return tuple(float(a[index]) + float(b[index]) for index in range(3))  # type: ignore[return-value]


def vector_subtract(a: Sequence[float], b: Sequence[float]) -> tuple[float, float, float]:
    return tuple(float(a[index]) - float(b[index]) for index in range(3))  # type: ignore[return-value]


def vector_norm(a: Sequence[float]) -> float:
    return math.sqrt(sum(float(value) * float(value) for value in a))


def vector_cross(a: Sequence[float], b: Sequence[float]) -> tuple[float, float, float]:
    return (
        float(a[1]) * float(b[2]) - float(a[2]) * float(b[1]),
        float(a[2]) * float(b[0]) - float(a[0]) * float(b[2]),
        float(a[0]) * float(b[1]) - float(a[1]) * float(b[0]),
    )


def canonical_support_points_deck() -> tuple[tuple[float, float, float], ...]:
    # R_D^{B,*}=diag(1,-1,-1), then project the ideal landing supports to z=0.
    return tuple((point[0], -point[1], 0.0) for point in SUPPORT_POINTS_BODY_FRD)


def support_point_states(state: Any) -> list[dict[str, tuple[float, float, float]]]:
    output = []
    for point_deck in canonical_support_points_deck():
        arm_ned = quaternion_rotate(normalize_quaternion_tuple(state.orientation), point_deck)
        position = vector_add(state.position, arm_ned)
        velocity = vector_add(state.linear_velocity, vector_cross(state.angular_velocity, arm_ned))
        output.append({"position": position, "velocity": velocity})
    return output


def constant_acceleration_transition(dt_s: float) -> np.ndarray:
    transition = np.eye(9, dtype=float)
    identity = np.eye(3, dtype=float)
    transition[0:3, 3:6] = dt_s * identity
    transition[0:3, 6:9] = 0.5 * dt_s * dt_s * identity
    transition[3:6, 6:9] = dt_s * identity
    return transition


def constant_acceleration_process_covariance(dt_s: float, jerk_std: float) -> np.ndarray:
    covariance = np.zeros((9, 9), dtype=float)
    q = jerk_std * jerk_std
    dt2 = dt_s * dt_s
    dt3 = dt2 * dt_s
    dt4 = dt3 * dt_s
    dt5 = dt4 * dt_s
    block = (
        (dt5 / 20.0, dt4 / 8.0, dt3 / 6.0),
        (dt4 / 8.0, dt3 / 3.0, dt2 / 2.0),
        (dt3 / 6.0, dt2 / 2.0, dt_s),
    )
    identity = np.eye(3, dtype=float)
    for row in range(3):
        for column in range(3):
            covariance[3 * row:3 * row + 3, 3 * column:3 * column + 3] = (
                q * block[row][column] * identity
            )
    return covariance


def propagate_ca_covariance(
    covariance: Sequence[Sequence[float]], dt_s: float, jerk_std: float
) -> list[list[float]]:
    if not math.isfinite(dt_s) or dt_s < 0.0:
        raise ValueError("covariance propagation dt must be nonnegative")
    matrix = np.asarray(covariance, dtype=float)
    if matrix.shape != (9, 9) or not np.isfinite(matrix).all():
        raise ValueError("covariance must be finite 9x9")
    transition = constant_acceleration_transition(dt_s)
    propagated = transition @ matrix @ transition.T + constant_acceleration_process_covariance(
        dt_s, jerk_std
    )
    propagated = 0.5 * (propagated + propagated.T)
    return propagated.tolist()


def covariance_radius(covariance: np.ndarray) -> float:
    symmetric = 0.5 * (covariance + covariance.T)
    eigenvalues = np.linalg.eigvalsh(symmetric)
    maximum = float(np.max(eigenvalues))
    if not math.isfinite(maximum) or maximum < -1.0e-10:
        raise ValueError("invalid covariance eigenvalue")
    return math.sqrt(CHI2_3_95 * max(0.0, maximum))


def covariance_bounds_for_state(
    translation_covariance: Sequence[Sequence[float]],
    rotation_covariance: Sequence[Sequence[float]],
    predicted_angular_velocity: Sequence[float],
) -> dict[str, float]:
    translation = np.asarray(translation_covariance, dtype=float)
    rotation = np.asarray(rotation_covariance, dtype=float)
    position = covariance_radius(translation[0:3, 0:3])
    linear_velocity = covariance_radius(translation[3:6, 3:6])
    orientation = covariance_radius(rotation[0:3, 0:3])
    angular_velocity = covariance_radius(rotation[3:6, 3:6])
    max_arm = max(vector_norm(point) for point in canonical_support_points_deck())
    contact_position = position + max_arm * orientation
    contact_velocity = (
        linear_velocity
        + max_arm * angular_velocity
        + vector_norm(predicted_angular_velocity) * max_arm * orientation
    )
    return {
        "center_position_m": position,
        "contact_reference_position_m": position,
        "orientation_geodesic_rad": orientation,
        "normal_angle_rad": orientation,
        "linear_velocity_mps": linear_velocity,
        "angular_velocity_radps": angular_velocity,
        "contact_point_position_m": contact_position,
        "contact_point_velocity_mps": contact_velocity,
        "contact_normal_velocity_mps": contact_velocity,
        "contact_tangential_velocity_mps": contact_velocity,
    }


def inject_state_covariance_queries(replay_input: str) -> str:
    lines: list[str] = []
    for line in replay_input.splitlines():
        lines.append(line)
        if line.startswith("PREDICT "):
            fields = line.split()
            lines.append(f"STATE_COVARIANCE {fields[1]}")
    return "\n".join(lines) + "\n"


def parse_state_covariance_output(text: str) -> dict[int, StateCovarianceRecord]:
    records: dict[int, StateCovarianceRecord] = {}
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields or fields[0] != "V":
            continue
        index = int(fields[1])
        valid = fields[2] == "1"
        if not valid:
            records[index] = StateCovarianceRecord(index, False, None, None, None)
            continue
        values = [float(value) for value in fields[3:]]
        if len(values) != 163:
            raise RuntimeError(
                f"unexpected full covariance field count for origin {index}: {len(values)}"
            )
        records[index] = StateCovarianceRecord(
            index=index,
            valid=True,
            sample_time_s=values[0],
            translation=tuple(values[1:82]),
            rotation=tuple(values[82:163]),
        )
    return records


def run_state_covariance_replay(
    episode_dir: Path, executable: Path
) -> tuple[dict[int, StateCovarianceRecord], dict[str, Any]]:
    inputs = load_episode_inputs(episode_dir / "bag", require_provenance=True)
    replay_input = build_replay_input(episode_dir, inputs, require_provenance=True)
    completed = subprocess.run(
        [str(executable)],
        input=inject_state_covariance_queries(replay_input),
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"state covariance replay failed for {episode_dir.name}: {completed.stderr.strip()}"
        )
    predictions, _updates, timings = parse_replay_output(completed.stdout)
    equivalence, _frames = compare_replay(inputs["trajectories"], predictions)
    timing = compare_timing_provenance(inputs["odometry_timing"], timings)
    ordering = inputs.get("estimator_event_ordering")
    strict = bool(
        equivalence["strict_equivalence_pass"]
        and timing["pass"]
        and ordering is not None
        and ordering["pass"]
    )
    if not strict:
        raise RuntimeError(f"strict replay regression in {episode_dir.name}")
    covariance = parse_state_covariance_output(completed.stdout)
    missing = sorted(
        origin.index for origin in inputs["trajectories"] if origin.index not in covariance
    )
    if missing:
        raise RuntimeError(f"missing state covariance queries: {missing[:10]}")
    return covariance, {
        "paired_origin_count": equivalence["paired_origin_count"],
        "production_origin_count": equivalence["production_origin_count"],
        "timing_provenance_pass": bool(timing["pass"]),
        "event_ordering_pass": bool(ordering is not None and ordering["pass"]),
        "strict_equivalence_pass": strict,
    }


def load_jerk_parameters(controller_config: Path) -> tuple[float, float]:
    config = yaml.safe_load(controller_config.read_text(encoding="utf-8"))
    parameters = config["px4_aruco_landing_node"]["ros__parameters"]
    return (
        float(parameters["deck_motion_shadow.linear_jerk_std_mps3"]),
        float(parameters["deck_motion_shadow.angular_jerk_std_radps3"]),
    )


def load_episode_truth_and_trajectories(
    episode_dir: Path,
) -> tuple[list[RigidState], list[RigidState], list[tuple[float, float, Any]], dict[str, int]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    bag_path = episode_dir / "bag"
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    missing = REQUIRED_BAG_TOPICS - topic_types.keys()
    if missing:
        raise RuntimeError(f"{episode_dir.name}: missing required topics {sorted(missing)}")
    message_types = {
        topic: get_message(topic_types[topic])
        for topic in (GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC, LOCAL_POSITION_TOPIC, TRAJECTORY_TOPIC)
    }
    deck_world: list[RigidState] = []
    uav_world: list[RigidState] = []
    local_positions: list[Any] = []
    trajectories: list[tuple[float, float, Any]] = []
    counts = {"invalid_ground_truth": 0, "invalid_trajectory_origin": 0}
    while reader.has_next():
        topic, serialized, bag_timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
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
            if message.child_frame_id != DEFAULT_UAV_MODEL_NAME + "/base_link":
                continue
            pose = message.pose.pose
            q_enu_body = normalize_quaternion_or_none(
                (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
            )
            if q_enu_body is None or not finite((pose.position.x, pose.position.y, pose.position.z)):
                counts["invalid_ground_truth"] += 1
                continue
            uav_world.append(
                RigidState(
                    stamp_seconds(message.header.stamp),
                    (pose.position.x, pose.position.y, pose.position.z),
                    normalize_quaternion(quaternion_multiply(Q_NED_ENU, q_enu_body)),
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 0.0),
                )
            )
        elif topic == LOCAL_POSITION_TOPIC:
            local_positions.append(message)
        elif topic == TRAJECTORY_TOPIC:
            if message.header.frame_id != "uav_origin_ned" or message.joint_names != ["deck_landing_up"]:
                counts["invalid_trajectory_origin"] += 1
                continue
            trajectories.append(
                (bag_timestamp_ns * 1.0e-9, stamp_seconds(message.header.stamp), message)
            )
    reference = next(
        (
            message for message in local_positions
            if bool(message.xy_global) and bool(message.z_global)
            and finite((message.ref_lat, message.ref_lon, message.ref_alt))
        ),
        None,
    )
    if reference is None:
        raise RuntimeError(f"{episode_dir.name}: no valid PX4 local reference")
    local_origin = GeodeticPosition(
        float(reference.ref_lat), float(reference.ref_lon), float(reference.ref_alt)
    )

    def to_local_ned(sample: RigidState) -> RigidState:
        return RigidState(
            sample.time_s,
            world_enu_to_local_ned(sample.position, WORLD_ORIGIN, local_origin),
            sample.orientation,
            sample.linear_velocity,
            sample.angular_velocity,
        )

    deck_truth = sorted((to_local_ned(sample) for sample in deck_world), key=lambda item: item.time_s)
    uav_truth = with_finite_difference_velocity([to_local_ned(sample) for sample in uav_world])
    trajectories.sort(key=lambda item: item[0])
    return deck_truth, uav_truth, trajectories, counts


def score_episode(
    episode_dir: Path,
    executable: Path,
    split: str,
    maximum_calibrated_age_s: float | None,
) -> tuple[list[HorizonSample], dict[float, int], dict[str, Any]]:
    scenario, seed = parse_episode_name(episode_dir.name)
    if split == "development":
        if seed not in (1, 2, 3):
            raise ValueError("development audit is restricted to historical Marine seed 1/2/3")
        replicate = seed
    else:
        replicate = validate_phase_b_seed(seed, split, scenario)
    covariance_records, replay_metrics = run_state_covariance_replay(episode_dir, executable)
    deck_truth, uav_truth, trajectories, counts = load_episode_truth_and_trajectories(episode_dir)
    linear_jerk, angular_jerk = load_jerk_parameters(episode_dir / "controller_config.yaml")
    samples: list[HorizonSample] = []
    attempted: dict[float, int] = defaultdict(int)
    exclusions: dict[str, int] = defaultdict(int)
    origin_ages: list[float] = []

    for origin_index, (_bag_time_s, publish_time_s, trajectory) in enumerate(trajectories):
        covariance = covariance_records.get(origin_index)
        if covariance is None or not covariance.valid or covariance.sample_time_s is None:
            exclusions["covariance_origin_invalid"] += len(trajectory.points)
            continue
        if covariance.translation is None or covariance.rotation is None:
            exclusions["covariance_origin_invalid"] += len(trajectory.points)
            continue
        prediction_age_s = publish_time_s - covariance.sample_time_s
        if not math.isfinite(prediction_age_s) or prediction_age_s < -1.0e-9:
            exclusions["prediction_age_invalid"] += len(trajectory.points)
            continue
        prediction_age_s = max(0.0, prediction_age_s)
        origin_ages.append(prediction_age_s)
        uav_origin = interpolate_truth(uav_truth, publish_time_s)
        if uav_origin is None:
            exclusions["uav_origin_gt_unavailable"] += len(trajectory.points)
            continue
        translation_origin = np.asarray(covariance.translation, dtype=float).reshape((9, 9))
        rotation_origin = np.asarray(covariance.rotation, dtype=float).reshape((9, 9))
        if not np.isfinite(translation_origin).all() or not np.isfinite(rotation_origin).all():
            exclusions["covariance_nonfinite"] += len(trajectory.points)
            continue

        for point in trajectory.points:
            horizon_s = round(duration_seconds(point.time_from_start), 6)
            attempted[horizon_s] += 1
            if len(point.transforms) != 1 or len(point.velocities) != 1:
                exclusions["trajectory_shape_invalid"] += 1
                continue
            transform = point.transforms[0]
            velocity = point.velocities[0]
            predicted_orientation = normalize_quaternion_or_none(
                (
                    transform.rotation.w,
                    transform.rotation.x,
                    transform.rotation.y,
                    transform.rotation.z,
                )
            )
            predicted_values = (
                transform.translation.x, transform.translation.y, transform.translation.z,
                velocity.linear.x, velocity.linear.y, velocity.linear.z,
                velocity.angular.x, velocity.angular.y, velocity.angular.z,
            )
            if predicted_orientation is None or not finite(predicted_values):
                exclusions["prediction_invalid"] += 1
                continue
            target_time_s = publish_time_s + horizon_s
            deck_future = interpolate_truth(deck_truth, target_time_s)
            if deck_future is None:
                exclusions["future_gt_unavailable"] += 1
                continue
            truth_position = vector_subtract(deck_future.position, uav_origin.position)
            predicted = SimpleNamespace(
                position=(transform.translation.x, transform.translation.y, transform.translation.z),
                orientation=predicted_orientation,
                linear_velocity=(velocity.linear.x, velocity.linear.y, velocity.linear.z),
                angular_velocity=(velocity.angular.x, velocity.angular.y, velocity.angular.z),
            )
            truth = SimpleNamespace(
                position=truth_position,
                orientation=deck_future.orientation,
                linear_velocity=deck_future.linear_velocity,
                angular_velocity=deck_future.angular_velocity,
            )
            delta_position = vector_subtract(predicted.position, truth.position)
            delta_velocity = vector_subtract(predicted.linear_velocity, truth.linear_velocity)
            delta_omega = vector_subtract(predicted.angular_velocity, truth.angular_velocity)
            rotation_vector = so3_error_vector(predicted.orientation, truth.orientation)
            predicted_supports = support_point_states(predicted)
            truth_supports = support_point_states(truth)
            contact_position_errors: list[float] = []
            contact_velocity_errors: list[float] = []
            normal_velocity_errors: list[float] = []
            tangential_velocity_errors: list[float] = []
            predicted_deck_inverse = quaternion_conjugate(predicted.orientation)
            for predicted_support, truth_support in zip(predicted_supports, truth_supports):
                delta_contact_position = vector_subtract(
                    predicted_support["position"], truth_support["position"]
                )
                delta_contact_velocity = vector_subtract(
                    predicted_support["velocity"], truth_support["velocity"]
                )
                delta_contact_velocity_deck = quaternion_rotate(
                    predicted_deck_inverse, delta_contact_velocity
                )
                contact_position_errors.append(vector_norm(delta_contact_position))
                contact_velocity_errors.append(vector_norm(delta_contact_velocity))
                normal_velocity_errors.append(abs(delta_contact_velocity_deck[2]))
                tangential_velocity_errors.append(
                    math.hypot(delta_contact_velocity_deck[0], delta_contact_velocity_deck[1])
                )
            scores = {
                "center_position_m": vector_norm(delta_position),
                "contact_reference_position_m": vector_norm(delta_position),
                "orientation_geodesic_rad": vector_norm(rotation_vector),
                "normal_angle_rad": normal_angle_error(predicted.orientation, truth.orientation),
                "linear_velocity_mps": vector_norm(delta_velocity),
                "angular_velocity_radps": vector_norm(delta_omega),
                "contact_point_position_m": max(contact_position_errors),
                "contact_point_velocity_mps": max(contact_velocity_errors),
                "contact_normal_velocity_mps": max(normal_velocity_errors),
                "contact_tangential_velocity_mps": max(tangential_velocity_errors),
            }
            total_dt_s = prediction_age_s + horizon_s
            propagated_translation = np.asarray(
                propagate_ca_covariance(translation_origin, total_dt_s, linear_jerk), dtype=float
            )
            propagated_rotation = np.asarray(
                propagate_ca_covariance(rotation_origin, total_dt_s, angular_jerk), dtype=float
            )
            covariance_bounds = covariance_bounds_for_state(
                propagated_translation,
                propagated_rotation,
                predicted.angular_velocity,
            )
            status = "VALID"
            if maximum_calibrated_age_s is not None and prediction_age_s > maximum_calibrated_age_s:
                status = "STALE"
                exclusions["stale"] += 1
            samples.append(
                HorizonSample(
                    episode=episode_dir.name,
                    scenario=scenario,
                    seed=seed,
                    origin_index=origin_index,
                    prediction_origin_s=publish_time_s,
                    observation_time_s=covariance.sample_time_s,
                    prediction_age_s=prediction_age_s,
                    horizon_s=horizon_s,
                    status=status,
                    scores=scores,
                    vectors={
                        "center_position_m": delta_position,
                        "orientation_geodesic_rad": rotation_vector,
                        "linear_velocity_mps": delta_velocity,
                        "angular_velocity_radps": delta_omega,
                    },
                    covariance_bounds=covariance_bounds,
                )
            )
    provenance = {
        "scenario": scenario,
        "seed": seed,
        "replicate": replicate,
        "split": split,
        "attempted_by_horizon": {f"{key:.6f}": value for key, value in sorted(attempted.items())},
        "exclusions": dict(sorted(exclusions.items())),
        "source_counts": counts,
        "replay": replay_metrics,
        "origin_age_count": len(origin_ages),
        "origin_age_p99_s": percentile(origin_ages, 0.99),
        "origin_age_max_s": max(origin_ages) if origin_ages else None,
    }
    return samples, dict(attempted), provenance


def discover_episode_dirs(dataset_roots: Sequence[Path], split: str) -> list[Path]:
    episodes: list[Path] = []
    seen: set[Path] = set()
    for root in dataset_roots:
        if not root.is_dir():
            raise FileNotFoundError(root)
        candidates = [root] if (root / "bag" / "metadata.yaml").exists() else list(root.iterdir())
        for candidate in candidates:
            if not candidate.is_dir() or not (candidate / "bag" / "metadata.yaml").exists():
                continue
            scenario, seed = parse_episode_name(candidate.name)
            if split == "development":
                if seed not in (1, 2, 3):
                    continue
            else:
                validate_phase_b_seed(seed, split, scenario)
            resolved = candidate.resolve()
            if resolved not in seen:
                episodes.append(candidate)
                seen.add(resolved)
    episodes.sort(key=lambda path: (SCENARIO_INDEX[parse_episode_name(path.name)[0]], parse_episode_name(path.name)[1]))
    if not episodes:
        raise RuntimeError("no Phase-B episodes discovered")
    return episodes


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def episode_evidence(episode_dir: Path) -> dict[str, Any]:
    files = [episode_dir / "manifest.json", episode_dir / "bag" / "metadata.yaml"]
    files.extend(sorted((episode_dir / "bag").glob("*.db3")))
    evidence = {str(path.relative_to(episode_dir)): sha256_file(path) for path in files if path.is_file()}
    digest = hashlib.sha256(
        json.dumps(evidence, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    scenario, seed = parse_episode_name(episode_dir.name)
    manifest = json.loads((episode_dir / "manifest.json").read_text(encoding="utf-8"))
    return {
        "episode": episode_dir.name,
        "scenario": scenario,
        "seed": seed,
        "capture_git_commit": manifest.get("git_commit"),
        "capture_git_dirty": manifest.get("git_dirty"),
        "success": manifest.get("success"),
        "evaluation_passed": manifest.get("evaluation_passed"),
        "file_sha256": evidence,
        "episode_sha256": digest,
    }


def dataset_evidence(episodes: Sequence[Path]) -> dict[str, Any]:
    evidence = [episode_evidence(episode) for episode in episodes]
    canonical = json.dumps(evidence, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return {"episodes": evidence, "dataset_sha256": hashlib.sha256(canonical.encode("utf-8")).hexdigest()}


def canonical_evidence_hash(value: Any) -> str:
    """Hash canonical offline metadata; consistency is not a signature or calibration proof."""
    text = json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def validate_dataset_registry(
    registry: Mapping[str, Any], dataset: Mapping[str, Any], split: str,
    design_dataset: Mapping[str, Any] | None = None,
) -> str:
    """Reject declared reuse/content overlap before scoring; never read bags or promote H.

    Registry usage is externally maintained. New bytes from recoding/cropping, undeclared
    shared captures and falsely declared UNUSED still require independent acquisition audit.
    """
    def require(condition: bool, reason: str) -> None:
        if not condition:
            raise ValueError("dataset registry: " + reason)

    def identity(record: Mapping[str, Any]) -> dict[str, Any]:
        keys = ("episode", "scenario", "seed", "file_sha256", "episode_sha256")
        require(all(key in record for key in keys), "missing episode identity")
        item = {key: record[key] for key in keys}
        require(type(item["seed"]) is int, "seed must be an integer")
        require(item["scenario"] in SCENARIO_INDEX, "unknown scenario")
        require(parse_episode_name(item["episode"]) == (item["scenario"], item["seed"]), "episode identity mismatch")
        files = item["file_sha256"]
        require(isinstance(files, dict), "file hashes must be a map")
        require({"manifest.json", "bag/metadata.yaml"} <= files.keys(), "missing source metadata hashes")
        require(all(isinstance(h, str) and re.fullmatch(r"[0-9a-f]{64}", h) for h in files.values()), "invalid file SHA")
        require(any(re.fullmatch(r"bag/[^/]+\.db3", name) for name in files), "missing raw db3 SHA")
        expected = hashlib.sha256(json.dumps(files, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()
        require(item["episode_sha256"] == expected, "episode file-map hash mismatch")
        return item

    def checked_dataset(value: Mapping[str, Any]) -> list[dict[str, Any]]:
        require(isinstance(value.get("episodes"), list) and bool(value["episodes"]), "empty dataset")
        require(value.get("dataset_sha256") == canonical_evidence_hash(value["episodes"]), "dataset hash mismatch")
        items = [identity(item) for item in value["episodes"]]
        require(len({item["episode"] for item in items}) == len(items), "duplicate selected episode")
        return items

    require(split in {"development", "design", "heldout"}, "unknown requested split")
    require(registry.get("schema") == "prediction_calibration_dataset_registry_v1", "unsupported schema")
    body = {key: value for key, value in registry.items() if key != "registry_sha256"}
    require(registry.get("registry_sha256") == canonical_evidence_hash(body), "registry hash mismatch")
    require(isinstance(registry.get("episodes"), list), "missing records")
    records: dict[str, tuple[str, str, dict[str, Any]]] = {}
    raw_files: dict[str, str] = {}
    roles: set[str] = set()
    for entry in registry["episodes"]:
        role, usage = entry.get("split"), entry.get("usage")
        require(role in {"development", "design", "heldout"}, "unknown registered split")
        allowed_usage = {"DEVELOPMENT"} if role == "development" else {"UNUSED", role.upper() + "_USED"}
        require(usage in allowed_usage, "invalid usage declaration")
        item = identity(entry)
        if role == "development":
            require(item["seed"] in (1, 2, 3), "historical development namespace mismatch")
        else:
            validate_phase_b_seed(item["seed"], role, item["scenario"])
        require(item["episode"] not in records, "duplicate episode")
        for name, digest in item["file_sha256"].items():
            if re.fullmatch(r"bag/[^/]+\.db3", name):
                require(digest not in raw_files, "raw db3 content reused: " + item["episode"])
                raw_files[digest] = item["episode"]
        records[item["episode"]] = (role, usage, item)
        roles.add(role)
    require({"development", "design"} <= roles, "development/design records required")
    require(split in roles, "requested split not registered")
    selected = checked_dataset(dataset)
    for item in selected:
        require(item["episode"] in records, "unregistered episode")
        role, usage, registered = records[item["episode"]]
        require(role == split and item == registered, "selected identity/split mismatch")
        require(split == "development" or usage == "UNUSED", "formal episode already used")
    if split == "heldout":
        require(design_dataset is not None, "calibration lacks original design dataset evidence")
        for item in checked_dataset(design_dataset):
            require(item["episode"] in records, "design artifact episode unregistered")
            role, _, registered = records[item["episode"]]
            require(role == "design" and item == registered, "design artifact identity mismatch")
    return str(registry["registry_sha256"])


def score_statistics(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return {
            "count": 0, "bias": None, "rmse": None, "p50": None, "p90": None,
            "p95": None, "p99": None, "max": None,
        }
    return {
        "count": len(values),
        "bias": statistics.fmean(values),
        "rmse": math.sqrt(statistics.fmean(value * value for value in values)),
        "p50": percentile(values, 0.50),
        "p90": percentile(values, 0.90),
        "p95": percentile(values, 0.95),
        "p99": percentile(values, 0.99),
        "max": max(values),
    }


def build_horizon_summary(
    samples: Sequence[HorizonSample], attempted_by_episode: Mapping[str, Mapping[float, int]]
) -> dict[str, Any]:
    grouped: dict[tuple[str, float], list[HorizonSample]] = defaultdict(list)
    for sample in samples:
        for quantity in QUANTITIES:
            grouped[(quantity, sample.horizon_s)].append(sample)
    output: dict[str, Any] = {quantity: {} for quantity in QUANTITIES}
    for (quantity, horizon), group in sorted(grouped.items()):
        valid = [sample for sample in group if sample.status == "VALID"]
        attempted = sum(values.get(horizon, 0) for values in attempted_by_episode.values())
        values = [sample.scores[quantity] for sample in valid]
        by_scenario: dict[str, Any] = {}
        by_episode: dict[str, Any] = {}
        for scenario in sorted({sample.scenario for sample in group}):
            scenario_samples = [sample for sample in valid if sample.scenario == scenario]
            scenario_attempted = sum(
                attempted_by_episode[episode].get(horizon, 0)
                for episode in attempted_by_episode
                if parse_episode_name(episode)[0] == scenario
            )
            by_scenario[scenario] = {
                "attempted": scenario_attempted,
                "valid": len(scenario_samples),
                "valid_coverage": len(scenario_samples) / scenario_attempted if scenario_attempted else 0.0,
                **score_statistics([sample.scores[quantity] for sample in scenario_samples]),
            }
        for episode in sorted({sample.episode for sample in group}):
            episode_samples = [sample for sample in valid if sample.episode == episode]
            episode_attempted = attempted_by_episode[episode].get(horizon, 0)
            by_episode[episode] = {
                "attempted": episode_attempted,
                "valid": len(episode_samples),
                "valid_coverage": len(episode_samples) / episode_attempted if episode_attempted else 0.0,
                **score_statistics([sample.scores[quantity] for sample in episode_samples]),
            }
        worst_episode = max(
            by_episode,
            key=lambda key: -1.0 if by_episode[key]["rmse"] is None else by_episode[key]["rmse"],
        ) if by_episode else None
        worst_scenario = max(
            by_scenario,
            key=lambda key: -1.0 if by_scenario[key]["rmse"] is None else by_scenario[key]["rmse"],
        ) if by_scenario else None
        vectors = [sample.vectors[quantity] for sample in valid if quantity in sample.vectors]
        signed_bias = None
        if vectors:
            signed_bias = [statistics.fmean(vector[axis] for vector in vectors) for axis in range(3)]
        output[quantity][f"{horizon:.6f}"] = {
            "attempted": attempted,
            "valid": len(valid),
            "valid_coverage": len(valid) / attempted if attempted else 0.0,
            **score_statistics(values),
            "signed_bias_xyz": signed_bias,
            "worst_episode": worst_episode,
            "worst_scenario": worst_scenario,
            "scenarios": by_scenario,
            "episodes": by_episode,
        }
    return output


def calibrate_design(
    samples: Sequence[HorizonSample], dataset: dict[str, Any], registry_sha256: str | None = None,
) -> dict[str, Any]:
    valid = [sample for sample in samples if sample.status == "VALID"]
    ages = [sample.prediction_age_s for sample in valid]
    maximum_age = percentile(ages, 0.99)
    if maximum_age is None:
        raise RuntimeError("design set has no valid prediction ages")
    bounds: dict[str, Any] = {quantity: {} for quantity in QUANTITIES}
    horizons = sorted({sample.horizon_s for sample in valid})
    for quantity in QUANTITIES:
        for horizon in horizons:
            scores = [
                sample.scores[quantity] for sample in valid
                if sample.horizon_s == horizon
            ]
            if not scores:
                continue
            bounds[quantity][f"{horizon:.6f}"] = {
                "sample_count": len(scores),
                "empirical_p95": empirical_quantile_bound(scores),
                "split_conformal_95": conformal_bound(scores),
            }
    artifact: dict[str, Any] = {
        "schema": "prediction_uncertainty_calibration_v2",
        "design_dataset": json.loads(json.dumps(dataset)),
        "dataset_registry_sha256": registry_sha256,
        "primary_representation": "split_conformal_horizon_scalar_bound",
        "coverage_semantics": "CALIBRATED_EMPIRICAL_MARGINAL_ORIGIN_COVERAGE",
        "alpha": ALPHA,
        "nominal_coverage": NOMINAL_COVERAGE,
        "maximum_calibrated_prediction_age_s": maximum_age,
        "trusted_horizon_gates": {
            "valid_coverage": VALID_COVERAGE_GATE,
            "matrix_bound_coverage": MATRIX_COVERAGE_GATE,
            "scenario_bound_coverage": SCENARIO_COVERAGE_GATE,
            "contiguous": True,
        },
        "dataset_sha256": dataset["dataset_sha256"],
        "dataset_episodes": [item["episode"] for item in dataset["episodes"]],
        "bounds": bounds,
        "final_seed_namespace_used": False,
    }
    canonical = json.dumps(artifact, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    artifact["artifact_sha256"] = hashlib.sha256(canonical.encode("utf-8")).hexdigest()
    return artifact


def bound_coverage(
    samples: Sequence[HorizonSample], quantity: str, bound: float | None = None,
    covariance: bool = False,
) -> dict[str, Any]:
    valid = [sample for sample in samples if sample.status == "VALID"]
    if covariance:
        covered = [
            sample.scores[quantity] <= sample.covariance_bounds[quantity] for sample in valid
        ]
        widths = [sample.covariance_bounds[quantity] for sample in valid]
    else:
        if bound is None:
            raise ValueError("fixed bound required")
        covered = [sample.scores[quantity] <= bound for sample in valid]
        widths = [bound for _ in valid]
    scenario_coverages: dict[str, float] = {}
    for scenario in sorted({sample.scenario for sample in valid}):
        scenario_samples = [sample for sample in valid if sample.scenario == scenario]
        if covariance:
            scenario_coverages[scenario] = statistics.fmean(
                sample.scores[quantity] <= sample.covariance_bounds[quantity]
                for sample in scenario_samples
            )
        else:
            scenario_coverages[scenario] = statistics.fmean(
                sample.scores[quantity] <= float(bound) for sample in scenario_samples
            )
    return {
        "sample_count": len(valid),
        "coverage": statistics.fmean(covered) if covered else 0.0,
        "tail_violations": sum(not value for value in covered),
        "median_bound": percentile(widths, 0.50),
        "p95_bound": percentile(widths, 0.95),
        "scenario_coverages": scenario_coverages,
    }


def compare_representations(
    samples: Sequence[HorizonSample], attempted_by_episode: Mapping[str, Mapping[float, int]],
    artifact: Mapping[str, Any],
) -> dict[str, Any]:
    output: dict[str, Any] = {quantity: {} for quantity in QUANTITIES}
    for quantity in QUANTITIES:
        for horizon_text, bounds in artifact["bounds"][quantity].items():
            horizon = float(horizon_text)
            group = [sample for sample in samples if abs(sample.horizon_s - horizon) <= 1.0e-9]
            attempted = sum(values.get(horizon, 0) for values in attempted_by_episode.values())
            valid_count = sum(sample.status == "VALID" for sample in group)
            entry = {
                "attempted": attempted,
                "valid": valid_count,
                "valid_coverage": valid_count / attempted if attempted else 0.0,
                "existing_covariance_nominal95": bound_coverage(group, quantity, covariance=True),
                "empirical_p95": bound_coverage(
                    group, quantity, bound=float(bounds["empirical_p95"])
                ),
                "split_conformal_95": bound_coverage(
                    group, quantity, bound=float(bounds["split_conformal_95"])
                ),
            }
            output[quantity][horizon_text] = entry
    return output


def trusted_horizon_from_coverage(rows: Sequence[Mapping[str, Any]]) -> float | None:
    trusted: float | None = None
    contiguous = True
    for row in sorted(rows, key=lambda item: float(item["horizon_s"])):
        valid_coverage = float(row.get("valid_coverage", 1.0))
        matrix_coverage = float(row["matrix_coverage"])
        scenario_coverages = [float(value) for value in row["scenario_coverages"]]
        passed = (
            valid_coverage >= VALID_COVERAGE_GATE
            and matrix_coverage >= MATRIX_COVERAGE_GATE
            and bool(scenario_coverages)
            and min(scenario_coverages) >= SCENARIO_COVERAGE_GATE
        )
        if contiguous and passed:
            trusted = float(row["horizon_s"])
        else:
            contiguous = False
    return trusted


def freeze_trusted_horizons(comparison: Mapping[str, Any]) -> dict[str, Any]:
    output: dict[str, Any] = {}
    for quantity in QUANTITIES:
        rows = []
        for horizon_text, entry in comparison[quantity].items():
            conformal = entry["split_conformal_95"]
            rows.append({
                "horizon_s": float(horizon_text),
                "valid_coverage": float(entry["valid_coverage"]),
                "matrix_coverage": float(conformal["coverage"]),
                "scenario_coverages": list(conformal["scenario_coverages"].values()),
            })
        trusted = trusted_horizon_from_coverage(rows)
        output[quantity] = {
            "status": "CALIBRATED" if trusted is not None else "NOT_CALIBRATED",
            "trusted_horizon_s": trusted if trusted is not None else 0.0,
            "representation": "split_conformal_horizon_scalar_bound",
            "nominal_coverage": NOMINAL_COVERAGE,
            "coverage_semantics": "CALIBRATED_EMPIRICAL_MARGINAL_ORIGIN_COVERAGE",
        }
    return output


def ground_truth_leakage_audit(workspace: Path) -> dict[str, Any]:
    production_roots = [
        workspace / "src" / "aruco_precision_landing_cpp" / "src",
        workspace / "src" / "aruco_precision_landing_cpp" / "include",
        workspace / "src" / "aruco_precision_landing_cpp" / "config",
    ]
    forbidden = ("/simulation/deck/ground_truth", "/simulation/uav/ground_truth")
    hits: list[dict[str, Any]] = []
    for root in production_roots:
        for path in root.rglob("*"):
            if not path.is_file():
                continue
            try:
                text = path.read_text(encoding="utf-8")
            except UnicodeDecodeError:
                continue
            for line_number, line in enumerate(text.splitlines(), start=1):
                for pattern in forbidden:
                    if pattern in line:
                        hits.append({
                            "path": str(path.relative_to(workspace)),
                            "line": line_number,
                            "pattern": pattern,
                        })
    return {
        "production_ground_truth_dependency_count": len(hits),
        "production_hits": hits,
        "offline_evaluator_ground_truth_topics": [GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC],
        "pass": len(hits) == 0,
    }


def write_samples_csv(path: Path, samples: Sequence[HorizonSample]) -> None:
    fields = [
        "episode", "scenario", "seed", "origin_index", "prediction_origin_s",
        "observation_time_s", "prediction_age_s", "horizon_s", "status",
    ] + list(QUANTITIES)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for sample in samples:
            row = {
                "episode": sample.episode,
                "scenario": sample.scenario,
                "seed": sample.seed,
                "origin_index": sample.origin_index,
                "prediction_origin_s": sample.prediction_origin_s,
                "observation_time_s": sample.observation_time_s,
                "prediction_age_s": sample.prediction_age_s,
                "horizon_s": sample.horizon_s,
                "status": sample.status,
            }
            row.update(sample.scores)
            writer.writerow(row)


def write_horizon_csv(path: Path, summary: Mapping[str, Any]) -> None:
    fields = [
        "quantity", "horizon_s", "attempted", "valid", "valid_coverage", "bias", "rmse",
        "p50", "p90", "p95", "p99", "max", "worst_episode", "worst_scenario",
    ]
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for quantity in QUANTITIES:
            for horizon, entry in summary[quantity].items():
                writer.writerow({key: entry.get(key) for key in fields} | {
                    "quantity": quantity, "horizon_s": horizon,
                })


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("development", "design", "heldout"), required=True)
    parser.add_argument("--dataset-root", type=Path, nargs="+", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--replay-executable", type=Path,
        default=Path(
            "install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/"
            "deck_motion_estimator_replay"
        ),
    )
    parser.add_argument("--calibration-artifact", type=Path)
    parser.add_argument("--dataset-registry", type=Path)
    parser.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parent.parent)
    args = parser.parse_args()
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")
    if args.mode == "heldout" and args.calibration_artifact is None:
        parser.error("heldout mode requires --calibration-artifact")
    if args.mode in {"development", "design"} and args.calibration_artifact is not None:
        parser.error(f"{args.mode} mode must not consume a pre-existing calibration artifact")
    if args.mode != "development" and args.dataset_registry is None:
        parser.error("design/heldout require --dataset-registry before scoring")
    artifact: dict[str, Any] | None = None
    maximum_age: float | None = None
    if args.mode == "heldout":
        artifact = json.loads(args.calibration_artifact.read_text(encoding="utf-8"))
        if artifact.get("schema") != "prediction_uncertainty_calibration_v2" or not re.fullmatch(
            r"[0-9a-f]{64}", str(artifact.get("dataset_registry_sha256", "")),
        ):
            raise ValueError("heldout calibration lacks SHA-backed registry evidence")
        body = {key: value for key, value in artifact.items() if key != "artifact_sha256"}
        if artifact.get("artifact_sha256") != canonical_evidence_hash(body):
            raise ValueError("heldout calibration artifact hash mismatch")
        maximum_age = float(artifact["maximum_calibrated_prediction_age_s"])

    episodes = discover_episode_dirs(args.dataset_root, args.mode)
    dataset = dataset_evidence(episodes)
    registry_sha256 = None
    if args.dataset_registry is not None:
        registry = json.loads(args.dataset_registry.read_text(encoding="utf-8"))
        registry_sha256 = validate_dataset_registry(
            registry, dataset, args.mode, artifact.get("design_dataset") if artifact else None,
        )
    args.output_dir.mkdir(parents=True, exist_ok=False)
    all_samples: list[HorizonSample] = []
    attempted_by_episode: dict[str, dict[float, int]] = {}
    per_episode: dict[str, Any] = {}
    for episode in episodes:
        samples, attempted, provenance = score_episode(
            episode, args.replay_executable, args.mode, maximum_age
        )
        all_samples.extend(samples)
        attempted_by_episode[episode.name] = attempted
        per_episode[episode.name] = provenance

    if registry_sha256 is not None and dataset_evidence(episodes) != dataset:
        raise RuntimeError("registered dataset changed during scoring; no calibration output")
    horizon_summary = build_horizon_summary(all_samples, attempted_by_episode)
    leakage = ground_truth_leakage_audit(args.workspace)
    if not leakage["pass"]:
        raise RuntimeError("Ground Truth dependency found in production source/config")
    write_samples_csv(args.output_dir / "residual_samples.csv", all_samples)
    write_horizon_csv(args.output_dir / "horizon_summary.csv", horizon_summary)
    (args.output_dir / "horizon_summary.json").write_text(
        json.dumps(horizon_summary, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    (args.output_dir / "leakage_audit.json").write_text(
        json.dumps(leakage, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
        encoding="utf-8",
    )

    result: dict[str, Any] = {
        "schema": "prediction_uncertainty_calibration_evaluation_v1",
        "mode": args.mode,
        "dataset": dataset,
        "dataset_registry_sha256": registry_sha256,
        "episode_count": len(episodes),
        "sample_count": len(all_samples),
        "status_counts": {
            status: sum(sample.status == status for sample in all_samples)
            for status in sorted({sample.status for sample in all_samples})
        },
        "per_episode": per_episode,
        "ground_truth_leakage": leakage,
        "final_seed_namespace_used": False,
    }
    if args.mode == "design":
        artifact = calibrate_design(all_samples, dataset, registry_sha256)
        artifact_path = args.output_dir / "calibration_artifact.json"
        artifact_path.write_text(
            json.dumps(artifact, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        result["calibration_artifact_sha256"] = artifact["artifact_sha256"]
        result["maximum_calibrated_prediction_age_s"] = artifact[
            "maximum_calibrated_prediction_age_s"
        ]
    elif args.mode == "heldout":
        assert artifact is not None
        comparison = compare_representations(all_samples, attempted_by_episode, artifact)
        trusted = freeze_trusted_horizons(comparison)
        (args.output_dir / "representation_comparison.json").write_text(
            json.dumps(comparison, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        (args.output_dir / "trusted_horizons.json").write_text(
            json.dumps(trusted, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        result["calibration_artifact_sha256"] = artifact["artifact_sha256"]
        result["calibration_dataset_sha256"] = artifact["dataset_sha256"]
        result["trusted_horizons"] = trusted
        result["representation_comparison_file"] = "representation_comparison.json"
    if registry_sha256 is not None:
        receipt = {"schema": "prediction_dataset_use_receipt_v1", "split": args.mode,
                   "registry_sha256": registry_sha256, "dataset": dataset,
                   "scored": True, "registry_usage_update_required": True,
                   "runtime_qualified": False}
        (args.output_dir / "dataset_use_receipt.json").write_text(
            json.dumps(receipt, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8",
        )
    (args.output_dir / "summary.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({
        "mode": args.mode,
        "episodes": len(episodes),
        "samples": len(all_samples),
        "dataset_sha256": dataset["dataset_sha256"],
        "trusted_horizons": result.get("trusted_horizons"),
    }, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
