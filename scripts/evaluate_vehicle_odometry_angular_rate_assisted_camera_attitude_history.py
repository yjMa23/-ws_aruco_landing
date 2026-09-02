#!/usr/bin/env python3
"""Qualify PX4 body-rate-assisted historical camera attitude for the frozen CA endpoint source."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
    replace_camera_pose,
)
from diagnose_vehicle_odometry_translational_motion_source_consistency import (
    _insert_mapping,
    _parse_timing_mapping,
)
from diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle import (
    BASELINE_EXPECTED_RMSE_MPS,
    BASELINE_REPRODUCTION_TOLERANCE_MPS,
    RuntimeWindow,
    generate_b0_runtime_windows,
    score_branch,
    solve_runtime_windows,
)
from evaluate_constant_acceleration_joint_image_space_endpoint_velocity import (
    BEST_LAG_GATE_S,
    COVERAGE_GATE,
    REPROJECTION_P95_GATE_PX,
    VELOCITY_P95_GATE_MPS,
    VELOCITY_RMSE_GATE_MPS,
)
from evaluate_deck_motion_shadow import load_ros_modules, resolve_bag_uri
from evaluate_raw_image_multiframe_planar_board_twist import (
    load_deck_truth,
    load_static_config,
    numeric_summary,
    quaternion_to_rotation_matrix,
)
from evaluate_joint_image_space_planar_board_pose_twist import so3_exp
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC, VEHICLE_ODOMETRY_TOPIC

WINDOW_S = 0.15
SOURCE_COVERAGE_GATE = 0.99
SOURCE_RMSE_RATIO_GATE = 0.75
ANCHOR_MISMATCH_GATE_RAD = 1.0e-12
TIME_TOLERANCE_S = 1.0e-12
VALUE_TOLERANCE = 1.0e-9

BASELINE_MISMATCH = "VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_BASELINE_PROVENANCE_MISMATCH"
SOURCE_NOT_SUPPORTED = "VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED"
SOURCE_SUPPORTED_CA_FAILED = (
    "VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED"
)
SUPPORTED = "VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SUPPORTED_FOR_HELDOUT_QUALIFICATION"

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class MappedAngularRateSample:
    sample_time_s: float
    sample_timestamp_us: int
    angular_velocity_body_frd_radps: Vector3
    reset_counter: int


def _finite_vector(values: Sequence[float]) -> bool:
    return len(values) == 3 and all(math.isfinite(float(value)) for value in values)


def _rotation_geodesic(first: np.ndarray, second: np.ndarray) -> float:
    delta = np.asarray(first, dtype=np.float64).reshape(3, 3).T @ np.asarray(
        second, dtype=np.float64
    ).reshape(3, 3)
    cosine = min(1.0, max(-1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.acos(cosine)


def deduplicate_angular_rate_samples(
    samples: Sequence[MappedAngularRateSample],
) -> list[MappedAngularRateSample]:
    ordered = sorted(samples, key=lambda item: (item.sample_time_s, item.sample_timestamp_us))
    result: list[MappedAngularRateSample] = []
    for sample in ordered:
        if not result or abs(sample.sample_time_s - result[-1].sample_time_s) > TIME_TOLERANCE_S:
            result.append(sample)
            continue
        previous = result[-1]
        if previous.reset_counter != sample.reset_counter or any(
            abs(a - b) > VALUE_TOLERANCE
            for a, b in zip(
                previous.angular_velocity_body_frd_radps,
                sample.angular_velocity_body_frd_radps,
            )
        ):
            raise ValueError("conflicting angular-rate values at duplicate mapped sample time")
    return result


def load_mapped_angular_rate_support(episode_root: Path) -> dict[str, Any]:
    """Load body-FRD angular rate using the existing odometry timing provenance parser."""
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {VEHICLE_ODOMETRY_TOPIC, ODOMETRY_TIMING_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing VehicleOdometry provenance topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}
    odom_type = message_types[VEHICLE_ODOMETRY_TOPIC]
    pose_frame_ned = int(getattr(odom_type, "POSE_FRAME_NED"))
    velocity_frame_body_frd = int(getattr(odom_type, "VELOCITY_FRAME_BODY_FRD"))

    timing_mapping: dict[int, float] = {}
    raw: list[tuple[int, int, Vector3, int]] = []
    timing_count = 0
    timing_inserted_count = 0
    pose_frame_distribution: dict[int, int] = {}
    reset_counter_distribution: dict[int, int] = {}
    nonfinite_angular_rate_count = 0
    nonfinite_quaternion_count = 0

    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == ODOMETRY_TIMING_TOPIC:
            timing_count += 1
            sample_timestamp_us, sample_time_s, history_inserted = _parse_timing_mapping(message.data)
            if history_inserted:
                timing_inserted_count += 1
                _insert_mapping(timing_mapping, sample_timestamp_us, sample_time_s)
            continue

        sample_timestamp_us = int(message.timestamp_sample or message.timestamp)
        pose_frame = int(message.pose_frame)
        angular_rate = tuple(float(value) for value in message.angular_velocity)
        reset_counter = int(message.reset_counter)
        pose_frame_distribution[pose_frame] = pose_frame_distribution.get(pose_frame, 0) + 1
        reset_counter_distribution[reset_counter] = reset_counter_distribution.get(reset_counter, 0) + 1
        if not _finite_vector(angular_rate):
            nonfinite_angular_rate_count += 1
        quaternion = tuple(float(value) for value in message.q)
        if len(quaternion) != 4 or not all(math.isfinite(value) for value in quaternion):
            nonfinite_quaternion_count += 1
        raw.append((sample_timestamp_us, pose_frame, angular_rate, reset_counter))

    mapped: list[MappedAngularRateSample] = []
    unmapped = 0
    invalid_pose_frame = 0
    for sample_timestamp_us, pose_frame, angular_rate, reset_counter in raw:
        mapped_time = timing_mapping.get(sample_timestamp_us)
        if mapped_time is None:
            unmapped += 1
            continue
        if pose_frame != pose_frame_ned:
            invalid_pose_frame += 1
            continue
        if not _finite_vector(angular_rate):
            continue
        mapped.append(
            MappedAngularRateSample(
                mapped_time,
                sample_timestamp_us,
                angular_rate,
                reset_counter,
            )
        )
    deduplicated = deduplicate_angular_rate_samples(mapped)
    return {
        "samples": deduplicated,
        "raw_vehicle_odometry_count": len(raw),
        "raw_odometry_timing_count": timing_count,
        "history_inserted_timing_count": timing_inserted_count,
        "mapped_sample_timestamp_count": len(timing_mapping),
        "mapped_angular_rate_count": len(deduplicated),
        "unmapped_vehicle_odometry_count": unmapped,
        "invalid_pose_frame_count": invalid_pose_frame,
        "nonfinite_quaternion_count": nonfinite_quaternion_count,
        "nonfinite_angular_rate_count": nonfinite_angular_rate_count,
        "pose_frame_ned_constant": pose_frame_ned,
        "velocity_frame_body_frd_constant": velocity_frame_body_frd,
        "angular_rate_frame_semantics": "VehicleOdometry.angular_velocity is body-fixed FRD rad/s",
        "pose_frame_distribution": {str(key): value for key, value in sorted(pose_frame_distribution.items())},
        "reset_counter_distribution": {
            str(key): value for key, value in sorted(reset_counter_distribution.items())
        },
    }


def interpolate_body_rate(
    samples: Sequence[MappedAngularRateSample], time_s: float
) -> tuple[np.ndarray, int] | None:
    if not samples or time_s < samples[0].sample_time_s or time_s > samples[-1].sample_time_s:
        return None
    times = [sample.sample_time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].sample_time_s - time_s) <= TIME_TOLERANCE_S:
        sample = samples[upper]
        return np.asarray(sample.angular_velocity_body_frd_radps, dtype=np.float64), sample.reset_counter
    if upper <= 0 or upper >= len(samples):
        return None
    first = samples[upper - 1]
    second = samples[upper]
    if first.reset_counter != second.reset_counter:
        return None
    span = second.sample_time_s - first.sample_time_s
    if span <= 0.0:
        return None
    ratio = (time_s - first.sample_time_s) / span
    first_value = np.asarray(first.angular_velocity_body_frd_radps, dtype=np.float64)
    second_value = np.asarray(second.angular_velocity_body_frd_radps, dtype=np.float64)
    value = first_value + ratio * (second_value - first_value)
    return value, first.reset_counter


def integration_knots(
    samples: Sequence[MappedAngularRateSample], start_s: float, end_s: float
) -> list[float]:
    knots = [start_s]
    knots.extend(sample.sample_time_s for sample in samples if start_s < sample.sample_time_s < end_s)
    knots.append(end_s)
    return sorted(set(knots))


def integrate_body_attitude_backward(
    samples: Sequence[MappedAngularRateSample],
    start_s: float,
    end_s: float,
    rotation_ned_body_at_end: np.ndarray,
) -> np.ndarray | None:
    """Integrate R_NB backward using right-multiplicative midpoint increments."""
    if end_s < start_s - TIME_TOLERANCE_S:
        return None
    endpoint = np.asarray(rotation_ned_body_at_end, dtype=np.float64).reshape(3, 3)
    if abs(end_s - start_s) <= TIME_TOLERANCE_S:
        return endpoint.copy() if interpolate_body_rate(samples, end_s) is not None else None
    knots = integration_knots(samples, start_s, end_s)
    start_support = interpolate_body_rate(samples, start_s)
    end_support = interpolate_body_rate(samples, end_s)
    if start_support is None or end_support is None or start_support[1] != end_support[1]:
        return None
    rotation = endpoint.copy()
    for lower, upper in reversed(list(zip(knots, knots[1:]))):
        midpoint = 0.5 * (lower + upper)
        support = interpolate_body_rate(samples, midpoint)
        if support is None or support[1] != end_support[1]:
            return None
        omega = support[0]
        dt = upper - lower
        rotation = rotation @ so3_exp(-omega * dt)
        if not np.all(np.isfinite(rotation)):
            return None
    return rotation


def reconstruct_r0_window(
    item: RuntimeWindow,
    samples: Sequence[MappedAngularRateSample],
    camera_orientation_wxyz: Sequence[float],
) -> RuntimeWindow | None:
    if not item.frames:
        return None
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation_wxyz)
    current = item.frames[-1]
    rotation_ned_body_current = current.rotation_ned_camera @ rotation_body_camera.T
    rebuilt = []
    for frame in item.frames:
        rotation_ned_body = integrate_body_attitude_backward(
            samples,
            frame.sample_time_s,
            current.sample_time_s,
            rotation_ned_body_current,
        )
        if rotation_ned_body is None:
            return None
        rotation_ned_camera = rotation_ned_body @ rotation_body_camera
        rebuilt.append(replace_camera_pose(frame, frame.camera_position_ned, rotation_ned_camera))
    if _rotation_geodesic(rebuilt[-1].rotation_ned_camera, current.rotation_ned_camera) > ANCHOR_MISMATCH_GATE_RAD:
        return None
    return RuntimeWindow(item.sample_time_s, tuple(rebuilt))


def generate_runtime_families(episode_root: Path) -> dict[str, Any]:
    """Generate P0/R0 complete runtime families before any Ground Truth access."""
    p0 = generate_b0_runtime_windows(episode_root)
    angular_support = load_mapped_angular_rate_support(episode_root)
    samples: list[MappedAngularRateSample] = angular_support["samples"]
    _calibrations, _max_rmse, _translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    p0_windows: list[RuntimeWindow] = []
    r0_windows: list[RuntimeWindow] = []
    support_failure_count = 0
    for item in p0["windows"]:
        rebuilt = reconstruct_r0_window(item, samples, camera_orientation)
        if rebuilt is None:
            support_failure_count += 1
            continue
        p0_windows.append(item)
        r0_windows.append(rebuilt)
    return {
        "episode": str(episode_root),
        "eligible_origin_count": int(p0["runtime_window_count"]),
        "p0_origin_count": len(p0_windows),
        "r0_origin_count": len(r0_windows),
        "r0_coverage": len(r0_windows) / int(p0["runtime_window_count"])
        if int(p0["runtime_window_count"])
        else 0.0,
        "support_failure_count": support_failure_count,
        "angular_rate_provenance": {
            key: value for key, value in angular_support.items() if key != "samples"
        },
        "p0_runtime_provenance": {key: value for key, value in p0.items() if key != "windows"},
        "p0_windows": p0_windows,
        "r0_windows": r0_windows,
    }


def _relative_rotation_error(
    previous: np.ndarray,
    current: np.ndarray,
    gt_previous: np.ndarray,
    gt_current: np.ndarray,
) -> float:
    estimate_increment = previous.T @ current
    truth_increment = gt_previous.T @ gt_current
    return _rotation_geodesic(estimate_increment, truth_increment)


def score_relative_attitude_source(
    families: dict[str, Any],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    p0_pooled: list[float] = []
    r0_pooled: list[float] = []
    p0_oldest: list[float] = []
    r0_oldest: list[float] = []
    anchor_mismatch: list[float] = []
    gt_missing_origin_count = 0
    common_origin_count = 0

    for p0_item, r0_item in zip(families["p0_windows"], families["r0_windows"]):
        current_time = p0_item.frames[-1].sample_time_s
        current_truth = interpolate_ground_truth_pose(uav_truth, current_time)
        if current_truth is None:
            gt_missing_origin_count += 1
            continue
        _current_gt_position, current_gt_rotation = ground_truth_camera_pose(
            current_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        per_origin_p0: list[float] = []
        per_origin_r0: list[float] = []
        origin_valid = True
        for p0_frame, r0_frame in zip(p0_item.frames[:-1], r0_item.frames[:-1]):
            historical_truth = interpolate_ground_truth_pose(uav_truth, p0_frame.sample_time_s)
            if historical_truth is None:
                origin_valid = False
                break
            _gt_position, gt_rotation = ground_truth_camera_pose(
                historical_truth, camera_translation_frd_m, camera_orientation_wxyz
            )
            per_origin_p0.append(
                _relative_rotation_error(
                    p0_frame.rotation_ned_camera,
                    p0_item.frames[-1].rotation_ned_camera,
                    gt_rotation,
                    current_gt_rotation,
                )
            )
            per_origin_r0.append(
                _relative_rotation_error(
                    r0_frame.rotation_ned_camera,
                    r0_item.frames[-1].rotation_ned_camera,
                    gt_rotation,
                    current_gt_rotation,
                )
            )
        if not origin_valid or not per_origin_p0:
            gt_missing_origin_count += 1
            continue
        common_origin_count += 1
        p0_pooled.extend(per_origin_p0)
        r0_pooled.extend(per_origin_r0)
        p0_oldest.append(per_origin_p0[0])
        r0_oldest.append(per_origin_r0[0])
        anchor_mismatch.append(
            _rotation_geodesic(
                p0_item.frames[-1].rotation_ned_camera,
                r0_item.frames[-1].rotation_ned_camera,
            )
        )

    p0_pooled_summary = numeric_summary(p0_pooled)
    r0_pooled_summary = numeric_summary(r0_pooled)
    p0_oldest_summary = numeric_summary(p0_oldest)
    r0_oldest_summary = numeric_summary(r0_oldest)
    anchor_summary = numeric_summary(anchor_mismatch)
    pooled_ratio = (
        float(r0_pooled_summary["rmse"]) / float(p0_pooled_summary["rmse"])
        if p0_pooled_summary["rmse"] not in (None, 0.0) and r0_pooled_summary["rmse"] is not None
        else None
    )
    oldest_ratio = (
        float(r0_oldest_summary["rmse"]) / float(p0_oldest_summary["rmse"])
        if p0_oldest_summary["rmse"] not in (None, 0.0) and r0_oldest_summary["rmse"] is not None
        else None
    )
    gates = source_gates(
        families["r0_coverage"],
        families["support_failure_count"],
        families["angular_rate_provenance"]["nonfinite_angular_rate_count"],
        anchor_summary["max"],
        pooled_ratio,
        r0_pooled_summary["p95"],
        p0_pooled_summary["p95"],
        oldest_ratio,
    )
    return {
        "common_origin_count": common_origin_count,
        "gt_missing_origin_count": gt_missing_origin_count,
        "p0_pooled_relative_rotation_error_rad": p0_pooled_summary,
        "r0_pooled_relative_rotation_error_rad": r0_pooled_summary,
        "p0_oldest_relative_rotation_error_rad": p0_oldest_summary,
        "r0_oldest_relative_rotation_error_rad": r0_oldest_summary,
        "current_anchor_mismatch_rad": anchor_summary,
        "r0_to_p0_pooled_rmse_ratio": pooled_ratio,
        "r0_to_p0_oldest_rmse_ratio": oldest_ratio,
        "gates": gates,
        "passed": all(gates.values()),
    }


def source_gates(
    coverage: float,
    support_failure_count: int,
    nonfinite_angular_rate_count: int,
    anchor_max_rad: float | None,
    pooled_rmse_ratio: float | None,
    r0_pooled_p95_rad: float | None,
    p0_pooled_p95_rad: float | None,
    oldest_rmse_ratio: float | None,
) -> dict[str, bool]:
    return {
        "coverage": coverage >= SOURCE_COVERAGE_GATE - 1.0e-12,
        "angular_rate_support": support_failure_count == 0,
        "nonfinite": nonfinite_angular_rate_count == 0,
        "current_anchor": anchor_max_rad is not None
        and anchor_max_rad <= ANCHOR_MISMATCH_GATE_RAD + 1.0e-15,
        "pooled_rmse_ratio": pooled_rmse_ratio is not None
        and pooled_rmse_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
        "pooled_p95": r0_pooled_p95_rad is not None
        and p0_pooled_p95_rad is not None
        and r0_pooled_p95_rad <= p0_pooled_p95_rad + 1.0e-12,
        "oldest_rmse_ratio": oldest_rmse_ratio is not None
        and oldest_rmse_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
    }


def baseline_provenance_pass(rmse_mps: float | None) -> bool:
    return bool(
        rmse_mps is not None
        and abs(float(rmse_mps) - BASELINE_EXPECTED_RMSE_MPS)
        <= BASELINE_REPRODUCTION_TOLERANCE_MPS + 1.0e-12
    )


def classify(baseline_pass: bool, source_pass: bool, ca_pass: bool) -> str:
    if not baseline_pass:
        return BASELINE_MISMATCH
    if not source_pass:
        return SOURCE_NOT_SUPPORTED
    if not ca_pass:
        return SOURCE_SUPPORTED_CA_FAILED
    return SUPPORTED


def evaluate(episode_root: Path, *, max_workers: int | None = None) -> dict[str, Any]:
    # Complete runtime P0/R0 families are generated before any Ground Truth loader is called.
    families = generate_runtime_families(episode_root)

    deck_truth = load_deck_truth(episode_root)
    p0_candidates, p0_solver_failures = solve_runtime_windows(
        families["p0_windows"], max_workers=max_workers
    )
    p0_score = score_branch(
        p0_candidates,
        deck_truth,
        int(families["eligible_origin_count"]),
        window_insufficient_count=0,
        camera_trajectory_unavailable_count=int(families["support_failure_count"]),
        oracle_support_missing_count=0,
        solver_failure_count=p0_solver_failures,
    )
    baseline_pass = baseline_provenance_pass(p0_score["horizontal_endpoint_velocity_rmse_mps"])

    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "ca_window_s": WINDOW_S,
            "source_coverage_gate": SOURCE_COVERAGE_GATE,
            "source_rmse_ratio_gate": SOURCE_RMSE_RATIO_GATE,
            "anchor_mismatch_gate_rad": ANCHOR_MISMATCH_GATE_RAD,
            "baseline_expected_rmse_mps": BASELINE_EXPECTED_RMSE_MPS,
            "baseline_reproduction_tolerance_mps": BASELINE_REPRODUCTION_TOLERANCE_MPS,
            "ca_coverage_gate": COVERAGE_GATE,
            "ca_velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "ca_velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "ca_best_lag_gate_s": BEST_LAG_GATE_S,
            "ca_reprojection_p95_gate_px": REPROJECTION_P95_GATE_PX,
        },
        "runtime_source": {
            key: value for key, value in families.items() if key not in ("p0_windows", "r0_windows")
        },
        "p0_ca_score": p0_score,
        "p0_provenance_reproduction_pass": baseline_pass,
        "relative_attitude_source_score": None,
        "r0_ca_score": None,
        "held_out_accessed": False,
        "ground_truth_usage": (
            "P0/R0 runtime histories are generated without Ground Truth; GT is loaded only afterward "
            "for offline relative-attitude and endpoint-velocity scoring"
        ),
    }
    if not baseline_pass:
        result["conclusion"] = BASELINE_MISMATCH
        return result

    _deck_pose_gt, uav_pose_gt = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    source_score = score_relative_attitude_source(
        families, uav_pose_gt, camera_translation, camera_orientation
    )
    result["relative_attitude_source_score"] = source_score
    if not source_score["passed"]:
        result["conclusion"] = SOURCE_NOT_SUPPORTED
        return result

    r0_candidates, r0_solver_failures = solve_runtime_windows(
        families["r0_windows"], max_workers=max_workers
    )
    r0_score = score_branch(
        r0_candidates,
        deck_truth,
        int(families["eligible_origin_count"]),
        window_insufficient_count=0,
        camera_trajectory_unavailable_count=int(families["support_failure_count"]),
        oracle_support_missing_count=0,
        solver_failure_count=r0_solver_failures,
    )
    result["r0_ca_score"] = r0_score
    result["conclusion"] = classify(baseline_pass, True, bool(r0_score["passed"]))
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] == BASELINE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
