#!/usr/bin/env python3
"""Qualify VehicleAttitude historical relative camera attitude for the frozen CA endpoint source."""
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
    camera_relative_init,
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
    RuntimeWindow,
    generate_b0_runtime_windows,
    score_branch,
    solve_runtime_windows,
)
from evaluate_deck_motion_shadow import load_ros_modules, resolve_bag_uri
from evaluate_raw_image_multiframe_planar_board_twist import (
    load_deck_truth,
    load_static_config,
    numeric_summary,
    quaternion_to_rotation_matrix,
    slerp_wxyz,
)
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC

VEHICLE_ATTITUDE_TOPIC = "/fmu/out/vehicle_attitude"
WINDOW_S = 0.15
SOURCE_COVERAGE_GATE = 0.99
SOURCE_RMSE_RATIO_GATE = 0.75
ANCHOR_MISMATCH_GATE_RAD = 1.0e-7
TIME_TOLERANCE_S = 1.0e-12
VALUE_TOLERANCE = 1.0e-9

PROVENANCE_MISMATCH = "VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH"
SOURCE_NOT_SUPPORTED = "VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED"
SOURCE_SUPPORTED_CA_FAILED = (
    "VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED"
)
SUPPORTED = "VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION"


@dataclass(frozen=True)
class TimingPair:
    sample_timestamp_us: int
    sample_time_s: float


@dataclass(frozen=True)
class MappedVehicleAttitudeSample:
    sample_time_s: float
    sample_timestamp_us: int
    orientation_wxyz: tuple[float, float, float, float]
    reset_counter: int


def rotation_geodesic(first: np.ndarray, second: np.ndarray) -> float:
    delta = np.asarray(first, dtype=np.float64).reshape(3, 3).T @ np.asarray(
        second, dtype=np.float64
    ).reshape(3, 3)
    cosine = min(1.0, max(-1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.acos(cosine)


def map_px4_sample_time_causally(
    sample_timestamp_us: int,
    timing_pairs: Sequence[TimingPair],
) -> float | None:
    if sample_timestamp_us <= 0 or not timing_pairs:
        return None
    timestamps = [item.sample_timestamp_us for item in timing_pairs]
    index = bisect.bisect_right(timestamps, sample_timestamp_us) - 1
    if index < 0:
        return None
    anchor = timing_pairs[index]
    return anchor.sample_time_s + (sample_timestamp_us - anchor.sample_timestamp_us) * 1.0e-6


def deduplicate_attitude_samples(
    samples: Sequence[MappedVehicleAttitudeSample],
) -> list[MappedVehicleAttitudeSample]:
    ordered = sorted(samples, key=lambda item: (item.sample_time_s, item.sample_timestamp_us))
    result: list[MappedVehicleAttitudeSample] = []
    for sample in ordered:
        if not result or abs(sample.sample_time_s - result[-1].sample_time_s) > TIME_TOLERANCE_S:
            result.append(sample)
            continue
        previous = result[-1]
        first = np.asarray(previous.orientation_wxyz, dtype=np.float64)
        second = np.asarray(sample.orientation_wxyz, dtype=np.float64)
        if float(np.dot(first, second)) < 0.0:
            second = -second
        if previous.reset_counter != sample.reset_counter or np.max(np.abs(first - second)) > VALUE_TOLERANCE:
            raise ValueError("conflicting VehicleAttitude values at duplicate mapped sample time")
    return result


def load_mapped_vehicle_attitude_support(episode_root: Path) -> dict[str, Any]:
    """Load and causally map VehicleAttitude without any Ground Truth dependency."""
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {VEHICLE_ATTITUDE_TOPIC, ODOMETRY_TIMING_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing VehicleAttitude qualification topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    timing_mapping: dict[int, float] = {}
    raw_attitudes: list[tuple[int, tuple[float, float, float, float], int]] = []
    timing_count = 0
    timing_inserted_count = 0
    raw_count = 0
    nonpositive_timestamp_count = 0
    nonfinite_quaternion_count = 0
    invalid_quaternion_count = 0
    reset_counter_distribution: dict[int, int] = {}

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

        raw_count += 1
        sample_timestamp_us = int(message.timestamp_sample or message.timestamp)
        if sample_timestamp_us <= 0:
            nonpositive_timestamp_count += 1
        quaternion = tuple(float(value) for value in message.q)
        reset_counter = int(message.quat_reset_counter)
        reset_counter_distribution[reset_counter] = reset_counter_distribution.get(reset_counter, 0) + 1
        if len(quaternion) != 4 or not all(math.isfinite(value) for value in quaternion):
            nonfinite_quaternion_count += 1
            continue
        norm = math.sqrt(sum(value * value for value in quaternion))
        if not math.isfinite(norm) or norm <= 1.0e-12:
            invalid_quaternion_count += 1
            continue
        normalized = tuple(value / norm for value in quaternion)
        raw_attitudes.append((sample_timestamp_us, normalized, reset_counter))

    timing_pairs = [TimingPair(timestamp, sample_time) for timestamp, sample_time in sorted(timing_mapping.items())]
    mapped: list[MappedVehicleAttitudeSample] = []
    before_timing_support_count = 0
    for sample_timestamp_us, quaternion, reset_counter in raw_attitudes:
        sample_time_s = map_px4_sample_time_causally(sample_timestamp_us, timing_pairs)
        if sample_time_s is None:
            before_timing_support_count += 1
            continue
        mapped.append(
            MappedVehicleAttitudeSample(
                sample_time_s,
                sample_timestamp_us,
                quaternion,
                reset_counter,
            )
        )
    deduplicated = deduplicate_attitude_samples(mapped)
    monotonicity_violations = sum(
        1
        for first, second in zip(deduplicated, deduplicated[1:])
        if second.sample_time_s <= first.sample_time_s
    )
    periods = [
        second.sample_time_s - first.sample_time_s
        for first, second in zip(deduplicated, deduplicated[1:])
        if second.sample_time_s > first.sample_time_s
    ]
    period_summary = numeric_summary(periods)
    approximate_rate_hz = None
    if period_summary["p50"] is not None and float(period_summary["p50"]) > 0.0:
        approximate_rate_hz = 1.0 / float(period_summary["p50"])
    valid_timestamp_coverage = (
        (raw_count - nonpositive_timestamp_count) / raw_count if raw_count else 0.0
    )
    valid_quaternion_coverage = (
        (raw_count - nonfinite_quaternion_count - invalid_quaternion_count) / raw_count
        if raw_count
        else 0.0
    )
    return {
        "samples": deduplicated,
        "raw_vehicle_attitude_count": raw_count,
        "raw_odometry_timing_count": timing_count,
        "history_inserted_timing_count": timing_inserted_count,
        "timing_mapping_count": len(timing_pairs),
        "mapped_vehicle_attitude_count": len(deduplicated),
        "before_timing_support_count": before_timing_support_count,
        "nonpositive_timestamp_count": nonpositive_timestamp_count,
        "nonfinite_quaternion_count": nonfinite_quaternion_count,
        "invalid_quaternion_count": invalid_quaternion_count,
        "valid_timestamp_coverage": valid_timestamp_coverage,
        "valid_quaternion_coverage": valid_quaternion_coverage,
        "mapped_sample_time_monotonicity_violation_count": monotonicity_violations,
        "sample_period_s": period_summary,
        "approximate_rate_hz": approximate_rate_hz,
        "reset_counter_distribution": {
            str(key): value for key, value in sorted(reset_counter_distribution.items())
        },
        "time_mapping_semantics": "latest accepted odometry timing mapping at or before attitude timestamp + PX4 microsecond delta",
        "frame_semantics": "VehicleAttitude.q is Hamilton wxyz FRD body -> NED earth",
    }


def interpolate_vehicle_attitude(
    samples: Sequence[MappedVehicleAttitudeSample],
    query_time_s: float,
) -> tuple[np.ndarray, int] | None:
    if not samples or query_time_s < samples[0].sample_time_s or query_time_s > samples[-1].sample_time_s:
        return None
    times = [sample.sample_time_s for sample in samples]
    upper = bisect.bisect_left(times, query_time_s)
    if upper < len(samples) and abs(samples[upper].sample_time_s - query_time_s) <= TIME_TOLERANCE_S:
        sample = samples[upper]
        return quaternion_to_rotation_matrix(sample.orientation_wxyz), sample.reset_counter
    if upper <= 0 or upper >= len(samples):
        return None
    first = samples[upper - 1]
    second = samples[upper]
    if first.reset_counter != second.reset_counter:
        return None
    span = second.sample_time_s - first.sample_time_s
    if span <= 0.0:
        return None
    fraction = (query_time_s - first.sample_time_s) / span
    quaternion = slerp_wxyz(first.orientation_wxyz, second.orientation_wxyz, fraction)
    rotation = quaternion_to_rotation_matrix(quaternion)
    if not np.all(np.isfinite(rotation)):
        return None
    return rotation, first.reset_counter


def build_v1_window(
    item: RuntimeWindow,
    samples: Sequence[MappedVehicleAttitudeSample],
    rotation_body_camera: np.ndarray,
) -> tuple[RuntimeWindow | None, str | None]:
    if not item.frames:
        return None, "empty_window"
    vehicle_camera_rotations: list[np.ndarray] = []
    reset_counter: int | None = None
    for frame in item.frames:
        support = interpolate_vehicle_attitude(samples, frame.sample_time_s)
        if support is None:
            return None, "attitude_support_unavailable"
        rotation_ned_body, current_reset_counter = support
        if reset_counter is None:
            reset_counter = current_reset_counter
        elif current_reset_counter != reset_counter:
            return None, "reset_crossing"
        vehicle_camera_rotations.append(rotation_ned_body @ rotation_body_camera)

    production_current = item.frames[-1].rotation_ned_camera
    vehicle_current = vehicle_camera_rotations[-1]
    rebuilt = []
    for frame, vehicle_rotation in zip(item.frames, vehicle_camera_rotations):
        rotation = production_current @ vehicle_current.T @ vehicle_rotation
        rebuilt.append(replace_camera_pose(frame, frame.camera_position_ned, rotation))
    return RuntimeWindow(item.sample_time_s, tuple(rebuilt)), None


def runtime_families(episode_root: Path) -> dict[str, Any]:
    """Generate complete P0/V1 runtime families before any Ground Truth access."""
    p0 = generate_b0_runtime_windows(episode_root)
    attitude = load_mapped_vehicle_attitude_support(episode_root)
    _calibrations, _max_rmse, _camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation)
    p0_windows: list[RuntimeWindow] = []
    v1_windows: list[RuntimeWindow] = []
    support_unavailable_count = 0
    reset_crossing_count = 0
    for item in p0["windows"]:
        rebuilt, reason = build_v1_window(item, attitude["samples"], rotation_body_camera)
        if rebuilt is None:
            if reason == "reset_crossing":
                reset_crossing_count += 1
            else:
                support_unavailable_count += 1
            continue
        p0_windows.append(item)
        v1_windows.append(rebuilt)
    eligible = int(p0["runtime_window_count"])
    return {
        "episode": str(episode_root),
        "eligible_runtime_window_count": eligible,
        "p0_origin_count": len(p0_windows),
        "v1_origin_count": len(v1_windows),
        "v1_origin_coverage": len(v1_windows) / eligible if eligible else 0.0,
        "attitude_support_unavailable_origin_count": support_unavailable_count,
        "reset_crossing_origin_count": reset_crossing_count,
        "vehicle_attitude_provenance": {
            key: value for key, value in attitude.items() if key != "samples"
        },
        "p0_runtime_provenance": {key: value for key, value in p0.items() if key != "windows"},
        "p0_windows": p0_windows,
        "v1_windows": v1_windows,
    }


def score_relative_attitude_source(
    families: dict[str, Any],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    p0_pooled: list[float] = []
    v1_pooled: list[float] = []
    p0_oldest: list[float] = []
    v1_oldest: list[float] = []
    anchor_mismatch: list[float] = []
    camera_position_mutation_count = 0
    raw_pixel_mutation_count = 0
    camera_relative_init_mutation_count = 0
    gt_missing_origin_count = 0

    for p0_item, v1_item in zip(families["p0_windows"], families["v1_windows"]):
        current_truth = interpolate_ground_truth_pose(uav_truth, p0_item.frames[-1].sample_time_s)
        if current_truth is None:
            gt_missing_origin_count += 1
            continue
        _current_gt_position, current_gt_rotation = ground_truth_camera_pose(
            current_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        per_origin_p0: list[float] = []
        per_origin_v1: list[float] = []
        valid = True
        for p0_frame, v1_frame in zip(p0_item.frames[:-1], v1_item.frames[:-1]):
            historical_truth = interpolate_ground_truth_pose(uav_truth, p0_frame.sample_time_s)
            if historical_truth is None:
                valid = False
                break
            _gt_position, gt_rotation = ground_truth_camera_pose(
                historical_truth, camera_translation_frd_m, camera_orientation_wxyz
            )
            gt_relative = gt_rotation.T @ current_gt_rotation
            per_origin_p0.append(
                rotation_geodesic(
                    p0_frame.rotation_ned_camera.T @ p0_item.frames[-1].rotation_ned_camera,
                    gt_relative,
                )
            )
            per_origin_v1.append(
                rotation_geodesic(
                    v1_frame.rotation_ned_camera.T @ v1_item.frames[-1].rotation_ned_camera,
                    gt_relative,
                )
            )
        if not valid or not per_origin_p0:
            gt_missing_origin_count += 1
            continue
        p0_pooled.extend(per_origin_p0)
        v1_pooled.extend(per_origin_v1)
        p0_oldest.append(per_origin_p0[0])
        v1_oldest.append(per_origin_v1[0])
        anchor_mismatch.append(
            rotation_geodesic(
                p0_item.frames[-1].rotation_ned_camera,
                v1_item.frames[-1].rotation_ned_camera,
            )
        )
        for p0_frame, v1_frame in zip(p0_item.frames, v1_item.frames):
            if not np.array_equal(p0_frame.camera_position_ned, v1_frame.camera_position_ned):
                camera_position_mutation_count += 1
            if not np.array_equal(p0_frame.image_points_px, v1_frame.image_points_px):
                raw_pixel_mutation_count += 1
            p0_init_position, p0_init_rotation = camera_relative_init(p0_frame)
            v1_init_position, v1_init_rotation = camera_relative_init(v1_frame)
            if (
                np.linalg.norm(p0_init_position - v1_init_position) > 1.0e-10
                or rotation_geodesic(p0_init_rotation, v1_init_rotation) > ANCHOR_MISMATCH_GATE_RAD
            ):
                camera_relative_init_mutation_count += 1

    p0_pooled_summary = numeric_summary(p0_pooled)
    v1_pooled_summary = numeric_summary(v1_pooled)
    p0_oldest_summary = numeric_summary(p0_oldest)
    v1_oldest_summary = numeric_summary(v1_oldest)
    anchor_summary = numeric_summary(anchor_mismatch)
    pooled_ratio = (
        float(v1_pooled_summary["rmse"]) / float(p0_pooled_summary["rmse"])
        if p0_pooled_summary["rmse"] not in (None, 0.0) and v1_pooled_summary["rmse"] is not None
        else None
    )
    oldest_ratio = (
        float(v1_oldest_summary["rmse"]) / float(p0_oldest_summary["rmse"])
        if p0_oldest_summary["rmse"] not in (None, 0.0) and v1_oldest_summary["rmse"] is not None
        else None
    )
    provenance = families["vehicle_attitude_provenance"]
    gates = source_gates(
        families["v1_origin_coverage"],
        gt_missing_origin_count,
        provenance["valid_timestamp_coverage"],
        provenance["valid_quaternion_coverage"],
        families["reset_crossing_origin_count"],
        anchor_summary["max"],
        camera_position_mutation_count + raw_pixel_mutation_count + camera_relative_init_mutation_count,
        pooled_ratio,
        v1_pooled_summary["p95"],
        p0_pooled_summary["p95"],
        oldest_ratio,
    )
    return {
        "gt_common_origin_count": len(p0_oldest),
        "gt_missing_origin_count": gt_missing_origin_count,
        "p0_pooled_relative_rotation_error_rad": p0_pooled_summary,
        "v1_pooled_relative_rotation_error_rad": v1_pooled_summary,
        "p0_oldest_relative_rotation_error_rad": p0_oldest_summary,
        "v1_oldest_relative_rotation_error_rad": v1_oldest_summary,
        "v1_to_p0_pooled_rmse_ratio": pooled_ratio,
        "v1_to_p0_oldest_rmse_ratio": oldest_ratio,
        "current_anchor_mismatch_rad": anchor_summary,
        "camera_position_mutation_count": camera_position_mutation_count,
        "raw_pixel_mutation_count": raw_pixel_mutation_count,
        "camera_relative_init_mutation_count": camera_relative_init_mutation_count,
        "gates": gates,
        "passed": all(gates.values()),
    }


def source_gates(
    coverage: float,
    gt_missing_origin_count: int,
    timestamp_coverage: float,
    quaternion_coverage: float,
    reset_crossing_count: int,
    anchor_max_rad: float | None,
    nonattitude_mutation_count: int,
    pooled_rmse_ratio: float | None,
    v1_pooled_p95: float | None,
    p0_pooled_p95: float | None,
    oldest_rmse_ratio: float | None,
) -> dict[str, bool]:
    return {
        "runtime_coverage": coverage >= SOURCE_COVERAGE_GATE - 1.0e-12,
        "gt_common_support": gt_missing_origin_count == 0,
        "timestamp_validity": timestamp_coverage >= 1.0 - 1.0e-12,
        "quaternion_validity": quaternion_coverage >= 1.0 - 1.0e-12,
        "reset_crossing": reset_crossing_count == 0,
        "current_anchor": anchor_max_rad is not None and anchor_max_rad <= ANCHOR_MISMATCH_GATE_RAD,
        "nonattitude_invariants": nonattitude_mutation_count == 0,
        "pooled_rmse_ratio": pooled_rmse_ratio is not None
        and pooled_rmse_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
        "pooled_p95": v1_pooled_p95 is not None
        and p0_pooled_p95 is not None
        and v1_pooled_p95 <= p0_pooled_p95 + 1.0e-12,
        "oldest_rmse_ratio": oldest_rmse_ratio is not None
        and oldest_rmse_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
    }


def classify(provenance_pass: bool, source_pass: bool, ca_pass: bool) -> str:
    if not provenance_pass:
        return PROVENANCE_MISMATCH
    if not source_pass:
        return SOURCE_NOT_SUPPORTED
    if not ca_pass:
        return SOURCE_SUPPORTED_CA_FAILED
    return SUPPORTED


def evaluate(episode_root: Path, *, max_workers: int | None = None) -> dict[str, Any]:
    families = runtime_families(episode_root)
    provenance = families["vehicle_attitude_provenance"]
    provenance_pass = bool(
        families["eligible_runtime_window_count"] > 0
        and provenance["raw_vehicle_attitude_count"] > 0
        and provenance["mapped_vehicle_attitude_count"] > 0
        and provenance["mapped_sample_time_monotonicity_violation_count"] == 0
        and provenance["valid_timestamp_coverage"] >= 1.0 - 1.0e-12
        and provenance["valid_quaternion_coverage"] >= 1.0 - 1.0e-12
    )
    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "ca_window_s": WINDOW_S,
            "source_coverage_gate": SOURCE_COVERAGE_GATE,
            "source_rmse_ratio_gate": SOURCE_RMSE_RATIO_GATE,
            "anchor_mismatch_gate_rad": ANCHOR_MISMATCH_GATE_RAD,
            "time_mapping": "latest-prior odometry timing anchor plus PX4 microsecond delta",
        },
        "runtime_source": {
            key: value for key, value in families.items() if key not in ("p0_windows", "v1_windows")
        },
        "provenance_pass": provenance_pass,
        "relative_attitude_source_score": None,
        "v1_ca_score": None,
        "held_out_accessed": False,
        "ground_truth_usage": (
            "P0/V1 runtime histories are fully generated before physical GT is loaded; "
            "GT is used only for offline relative-attitude and endpoint-velocity scoring"
        ),
        "sensor_combined_used_by_candidate": False,
    }
    if not provenance_pass:
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    _deck_pose_gt, uav_pose_gt = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    source_score = score_relative_attitude_source(
        families,
        uav_pose_gt,
        camera_translation,
        camera_orientation,
    )
    result["relative_attitude_source_score"] = source_score
    if not source_score["passed"]:
        result["conclusion"] = SOURCE_NOT_SUPPORTED
        return result

    deck_truth = load_deck_truth(episode_root)
    candidates, solver_failures = solve_runtime_windows(families["v1_windows"], max_workers=max_workers)
    ca_score = score_branch(
        candidates,
        deck_truth,
        int(families["v1_origin_count"]),
        window_insufficient_count=0,
        camera_trajectory_unavailable_count=0,
        oracle_support_missing_count=0,
        solver_failure_count=solver_failures,
    )
    result["v1_ca_score"] = ca_score
    result["conclusion"] = classify(True, True, bool(ca_score["passed"]))
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
