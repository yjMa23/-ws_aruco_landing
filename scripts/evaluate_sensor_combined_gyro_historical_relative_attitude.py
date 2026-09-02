#!/usr/bin/env python3
"""Qualify SensorCombined gyro as a historical relative camera-attitude source."""
from __future__ import annotations

import argparse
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
)
from evaluate_deck_motion_shadow import load_ros_modules, resolve_bag_uri
from evaluate_joint_image_space_planar_board_pose_twist import so3_exp
from evaluate_raw_image_multiframe_planar_board_twist import (
    load_static_config,
    numeric_summary,
    quaternion_to_rotation_matrix,
)
from evaluate_vehicle_attitude_historical_relative_attitude_ca import (
    TimingPair,
    map_px4_sample_time_causally,
    rotation_geodesic,
)
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC

SENSOR_COMBINED_TOPIC = "/fmu/out/sensor_combined"
SOURCE_COVERAGE_GATE = 0.99
SOURCE_RMSE_RATIO_GATE = 0.75
ANCHOR_MISMATCH_GATE_RAD = 1.0e-7
INTERVAL_TOLERANCE_S = 2.0e-6
TIME_TOLERANCE_S = 1.0e-12
VALUE_TOLERANCE = 1.0e-9

PROVENANCE_MISMATCH = "SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH"
SOURCE_NOT_SUPPORTED = "SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED"
SUPPORTED = "SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_DESIGN_QUALIFICATION"


@dataclass(frozen=True)
class MappedGyroInterval:
    start_time_s: float
    end_time_s: float
    sample_timestamp_us: int
    omega_body_frd_radps: tuple[float, float, float]
    gyro_integral_dt_s: float
    calibration_count: int


def _finite_vector(values: Sequence[float]) -> bool:
    return len(values) == 3 and all(math.isfinite(float(value)) for value in values)


def deduplicate_gyro_intervals(intervals: Sequence[MappedGyroInterval]) -> list[MappedGyroInterval]:
    ordered = sorted(intervals, key=lambda item: (item.end_time_s, item.sample_timestamp_us))
    result: list[MappedGyroInterval] = []
    for item in ordered:
        if not result or abs(item.end_time_s - result[-1].end_time_s) > TIME_TOLERANCE_S:
            result.append(item)
            continue
        previous = result[-1]
        if (
            previous.calibration_count != item.calibration_count
            or abs(previous.gyro_integral_dt_s - item.gyro_integral_dt_s) > VALUE_TOLERANCE
            or any(
                abs(a - b) > VALUE_TOLERANCE
                for a, b in zip(previous.omega_body_frd_radps, item.omega_body_frd_radps)
            )
        ):
            raise ValueError("conflicting SensorCombined gyro interval at duplicate mapped sample time")
    return result


def load_mapped_sensor_combined_gyro(episode_root: Path) -> dict[str, Any]:
    """Load and causally map SensorCombined gyro intervals without Ground Truth."""
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {SENSOR_COMBINED_TOPIC, ODOMETRY_TIMING_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing SensorCombined qualification topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    timing_mapping: dict[int, float] = {}
    raw: list[tuple[int, tuple[float, float, float], int, int, int]] = []
    timing_count = 0
    timing_inserted_count = 0
    raw_count = 0
    nonpositive_timestamp_count = 0
    nonfinite_gyro_count = 0
    invalid_integral_dt_count = 0
    clipping_count = 0
    calibration_distribution: dict[int, int] = {}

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
        sample_timestamp_us = int(message.timestamp)
        gyro = tuple(float(value) for value in message.gyro_rad)
        integral_dt_us = int(message.gyro_integral_dt)
        clipping = int(message.gyro_clipping)
        calibration_count = int(message.gyro_calibration_count)
        calibration_distribution[calibration_count] = calibration_distribution.get(calibration_count, 0) + 1
        if sample_timestamp_us <= 0:
            nonpositive_timestamp_count += 1
        if not _finite_vector(gyro):
            nonfinite_gyro_count += 1
        if integral_dt_us <= 0:
            invalid_integral_dt_count += 1
        if clipping != 0:
            clipping_count += 1
        raw.append((sample_timestamp_us, gyro, integral_dt_us, clipping, calibration_count))

    timing_pairs = [TimingPair(timestamp, sample_time) for timestamp, sample_time in sorted(timing_mapping.items())]
    mapped: list[MappedGyroInterval] = []
    before_timing_support_count = 0
    for sample_timestamp_us, gyro, integral_dt_us, clipping, calibration_count in raw:
        if sample_timestamp_us <= 0 or not _finite_vector(gyro) or integral_dt_us <= 0 or clipping != 0:
            continue
        end_time_s = map_px4_sample_time_causally(sample_timestamp_us, timing_pairs)
        if end_time_s is None:
            before_timing_support_count += 1
            continue
        dt_s = integral_dt_us * 1.0e-6
        mapped.append(
            MappedGyroInterval(
                end_time_s - dt_s,
                end_time_s,
                sample_timestamp_us,
                gyro,
                dt_s,
                calibration_count,
            )
        )
    intervals = deduplicate_gyro_intervals(mapped)
    monotonicity_violations = sum(
        1 for first, second in zip(intervals, intervals[1:]) if second.end_time_s <= first.end_time_s
    )
    end_periods = [
        second.end_time_s - first.end_time_s
        for first, second in zip(intervals, intervals[1:])
        if second.end_time_s > first.end_time_s
    ]
    dt_values = [item.gyro_integral_dt_s for item in intervals]
    finite_coverage = (raw_count - nonfinite_gyro_count) / raw_count if raw_count else 0.0
    timestamp_coverage = (raw_count - nonpositive_timestamp_count) / raw_count if raw_count else 0.0
    return {
        "intervals": intervals,
        "raw_sensor_combined_count": raw_count,
        "raw_odometry_timing_count": timing_count,
        "history_inserted_timing_count": timing_inserted_count,
        "timing_mapping_count": len(timing_pairs),
        "mapped_gyro_interval_count": len(intervals),
        "before_timing_support_count": before_timing_support_count,
        "nonpositive_timestamp_count": nonpositive_timestamp_count,
        "nonfinite_gyro_count": nonfinite_gyro_count,
        "invalid_integral_dt_count": invalid_integral_dt_count,
        "gyro_clipping_count": clipping_count,
        "valid_timestamp_coverage": timestamp_coverage,
        "finite_gyro_coverage": finite_coverage,
        "mapped_sample_time_monotonicity_violation_count": monotonicity_violations,
        "sample_period_s": numeric_summary(end_periods),
        "gyro_integral_dt_s": numeric_summary(dt_values),
        "calibration_count_distribution": {
            str(key): value for key, value in sorted(calibration_distribution.items())
        },
        "time_mapping_semantics": "latest-prior odometry timing anchor plus PX4 microsecond delta",
        "gyro_semantics": "average FRD-body angular rate over preceding gyro_integral_dt",
    }


def integrate_gyro_history_backward(
    intervals: Sequence[MappedGyroInterval],
    start_s: float,
    end_s: float,
    rotation_ned_body_at_end: np.ndarray,
) -> tuple[np.ndarray | None, str | None]:
    if end_s < start_s - TIME_TOLERANCE_S:
        return None, "invalid_query"
    rotation_end = np.asarray(rotation_ned_body_at_end, dtype=np.float64).reshape(3, 3)
    if abs(end_s - start_s) <= TIME_TOLERANCE_S:
        return rotation_end.copy(), None
    relevant = [
        item
        for item in intervals
        if item.end_time_s > start_s + TIME_TOLERANCE_S
        and item.start_time_s < end_s - TIME_TOLERANCE_S
    ]
    if not relevant:
        return None, "support_gap"
    relevant.sort(key=lambda item: (item.start_time_s, item.end_time_s))

    cursor = start_s
    segments: list[tuple[float, np.ndarray, int]] = []
    calibration_count: int | None = None
    for item in relevant:
        if item.end_time_s <= cursor + TIME_TOLERANCE_S:
            continue
        if item.start_time_s > cursor + INTERVAL_TOLERANCE_S:
            return None, "support_gap"
        if calibration_count is None:
            calibration_count = item.calibration_count
        elif item.calibration_count != calibration_count:
            return None, "calibration_change"
        segment_end = min(end_s, item.end_time_s)
        if segment_end <= cursor + TIME_TOLERANCE_S:
            continue
        dt = segment_end - cursor
        segments.append((dt, np.asarray(item.omega_body_frd_radps, dtype=np.float64), item.calibration_count))
        cursor = segment_end
        if cursor >= end_s - INTERVAL_TOLERANCE_S:
            break
    if cursor < end_s - INTERVAL_TOLERANCE_S:
        return None, "support_gap"

    rotation = rotation_end.copy()
    for dt, omega, _calibration in reversed(segments):
        rotation = rotation @ so3_exp(-omega * dt)
        if not np.all(np.isfinite(rotation)):
            return None, "nonfinite_rotation"
    return rotation, None


def build_g1_window(
    item: RuntimeWindow,
    intervals: Sequence[MappedGyroInterval],
    rotation_body_camera: np.ndarray,
) -> tuple[RuntimeWindow | None, str | None]:
    if not item.frames:
        return None, "empty_window"
    production_current_camera = item.frames[-1].rotation_ned_camera
    production_current_body = production_current_camera @ rotation_body_camera.T
    rebuilt = []
    for frame in item.frames[:-1]:
        rotation_body, reason = integrate_gyro_history_backward(
            intervals,
            frame.sample_time_s,
            item.frames[-1].sample_time_s,
            production_current_body,
        )
        if rotation_body is None:
            return None, reason
        rebuilt.append(
            replace_camera_pose(
                frame,
                frame.camera_position_ned,
                rotation_body @ rotation_body_camera,
            )
        )
    rebuilt.append(replace_camera_pose(item.frames[-1], item.frames[-1].camera_position_ned, production_current_camera))
    return RuntimeWindow(item.sample_time_s, tuple(rebuilt)), None


def runtime_families(episode_root: Path) -> dict[str, Any]:
    """Generate P0/G1 runtime histories before any physical GT access."""
    p0 = generate_b0_runtime_windows(episode_root)
    gyro = load_mapped_sensor_combined_gyro(episode_root)
    _calibrations, _max_rmse, _camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation)
    p0_windows: list[RuntimeWindow] = []
    g1_windows: list[RuntimeWindow] = []
    support_gap_count = 0
    calibration_change_count = 0
    other_failure_count = 0
    for item in p0["windows"]:
        rebuilt, reason = build_g1_window(item, gyro["intervals"], rotation_body_camera)
        if rebuilt is None:
            if reason == "support_gap":
                support_gap_count += 1
            elif reason == "calibration_change":
                calibration_change_count += 1
            else:
                other_failure_count += 1
            continue
        p0_windows.append(item)
        g1_windows.append(rebuilt)
    eligible = int(p0["runtime_window_count"])
    return {
        "episode": str(episode_root),
        "eligible_runtime_window_count": eligible,
        "p0_origin_count": len(p0_windows),
        "g1_origin_count": len(g1_windows),
        "g1_origin_coverage": len(g1_windows) / eligible if eligible else 0.0,
        "support_gap_rejected_origin_count": support_gap_count,
        "calibration_change_rejected_origin_count": calibration_change_count,
        "other_rejected_origin_count": other_failure_count,
        "sensor_combined_provenance": {key: value for key, value in gyro.items() if key != "intervals"},
        "p0_runtime_provenance": {key: value for key, value in p0.items() if key != "windows"},
        "p0_windows": p0_windows,
        "g1_windows": g1_windows,
    }


def score_source(
    families: dict[str, Any],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    p0_pooled: list[float] = []
    g1_pooled: list[float] = []
    p0_oldest: list[float] = []
    g1_oldest: list[float] = []
    anchor_mismatch: list[float] = []
    camera_position_mutation_count = 0
    raw_pixel_mutation_count = 0
    camera_relative_init_mutation_count = 0
    gt_missing_origin_count = 0

    for p0_item, g1_item in zip(families["p0_windows"], families["g1_windows"]):
        current_truth = interpolate_ground_truth_pose(uav_truth, p0_item.frames[-1].sample_time_s)
        if current_truth is None:
            gt_missing_origin_count += 1
            continue
        _position, current_gt_rotation = ground_truth_camera_pose(
            current_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        per_p0: list[float] = []
        per_g1: list[float] = []
        valid = True
        for p0_frame, g1_frame in zip(p0_item.frames[:-1], g1_item.frames[:-1]):
            historical_truth = interpolate_ground_truth_pose(uav_truth, p0_frame.sample_time_s)
            if historical_truth is None:
                valid = False
                break
            _gt_position, gt_rotation = ground_truth_camera_pose(
                historical_truth, camera_translation_frd_m, camera_orientation_wxyz
            )
            truth_relative = gt_rotation.T @ current_gt_rotation
            per_p0.append(
                rotation_geodesic(
                    p0_frame.rotation_ned_camera.T @ p0_item.frames[-1].rotation_ned_camera,
                    truth_relative,
                )
            )
            per_g1.append(
                rotation_geodesic(
                    g1_frame.rotation_ned_camera.T @ g1_item.frames[-1].rotation_ned_camera,
                    truth_relative,
                )
            )
        if not valid or not per_p0:
            gt_missing_origin_count += 1
            continue
        p0_pooled.extend(per_p0)
        g1_pooled.extend(per_g1)
        p0_oldest.append(per_p0[0])
        g1_oldest.append(per_g1[0])
        anchor_mismatch.append(
            rotation_geodesic(p0_item.frames[-1].rotation_ned_camera, g1_item.frames[-1].rotation_ned_camera)
        )
        for p0_frame, g1_frame in zip(p0_item.frames, g1_item.frames):
            if not np.array_equal(p0_frame.camera_position_ned, g1_frame.camera_position_ned):
                camera_position_mutation_count += 1
            if not np.array_equal(p0_frame.image_points_px, g1_frame.image_points_px):
                raw_pixel_mutation_count += 1
            p0_init_position, p0_init_rotation = camera_relative_init(p0_frame)
            g1_init_position, g1_init_rotation = camera_relative_init(g1_frame)
            if (
                np.linalg.norm(p0_init_position - g1_init_position) > 1.0e-10
                or rotation_geodesic(p0_init_rotation, g1_init_rotation) > ANCHOR_MISMATCH_GATE_RAD
            ):
                camera_relative_init_mutation_count += 1

    p0_pool_summary = numeric_summary(p0_pooled)
    g1_pool_summary = numeric_summary(g1_pooled)
    p0_oldest_summary = numeric_summary(p0_oldest)
    g1_oldest_summary = numeric_summary(g1_oldest)
    anchor_summary = numeric_summary(anchor_mismatch)
    pooled_ratio = (
        float(g1_pool_summary["rmse"]) / float(p0_pool_summary["rmse"])
        if p0_pool_summary["rmse"] not in (None, 0.0) and g1_pool_summary["rmse"] is not None
        else None
    )
    oldest_ratio = (
        float(g1_oldest_summary["rmse"]) / float(p0_oldest_summary["rmse"])
        if p0_oldest_summary["rmse"] not in (None, 0.0) and g1_oldest_summary["rmse"] is not None
        else None
    )
    provenance = families["sensor_combined_provenance"]
    mutation_count = camera_position_mutation_count + raw_pixel_mutation_count + camera_relative_init_mutation_count
    gates = source_gates(
        families["g1_origin_coverage"],
        gt_missing_origin_count,
        provenance["valid_timestamp_coverage"],
        provenance["finite_gyro_coverage"],
        provenance["gyro_clipping_count"],
        provenance["invalid_integral_dt_count"],
        provenance["mapped_sample_time_monotonicity_violation_count"],
        families["calibration_change_rejected_origin_count"],
        families["support_gap_rejected_origin_count"],
        anchor_summary["max"],
        mutation_count,
        pooled_ratio,
        g1_pool_summary["p95"],
        p0_pool_summary["p95"],
        oldest_ratio,
    )
    return {
        "gt_common_origin_count": len(p0_oldest),
        "gt_missing_origin_count": gt_missing_origin_count,
        "p0_pooled_relative_rotation_error_rad": p0_pool_summary,
        "g1_pooled_relative_rotation_error_rad": g1_pool_summary,
        "p0_oldest_relative_rotation_error_rad": p0_oldest_summary,
        "g1_oldest_relative_rotation_error_rad": g1_oldest_summary,
        "g1_to_p0_pooled_rmse_ratio": pooled_ratio,
        "g1_to_p0_oldest_rmse_ratio": oldest_ratio,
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
    finite_gyro_coverage: float,
    clipping_count: int,
    invalid_integral_dt_count: int,
    monotonicity_violation_count: int,
    calibration_change_count: int,
    support_gap_count: int,
    anchor_max_rad: float | None,
    mutation_count: int,
    pooled_ratio: float | None,
    g1_p95: float | None,
    p0_p95: float | None,
    oldest_ratio: float | None,
) -> dict[str, bool]:
    return {
        "runtime_coverage": coverage >= SOURCE_COVERAGE_GATE - 1.0e-12,
        "gt_common_support": gt_missing_origin_count == 0,
        "timestamp_validity": timestamp_coverage >= 1.0 - 1.0e-12,
        "finite_gyro": finite_gyro_coverage >= 1.0 - 1.0e-12,
        "gyro_clipping": clipping_count == 0,
        "gyro_integral_dt": invalid_integral_dt_count == 0,
        "mapped_time_monotonic": monotonicity_violation_count == 0,
        "calibration_change": calibration_change_count == 0,
        "support_gap": support_gap_count == 0,
        "current_anchor": anchor_max_rad is not None and anchor_max_rad <= ANCHOR_MISMATCH_GATE_RAD,
        "nonattitude_invariants": mutation_count == 0,
        "pooled_rmse_ratio": pooled_ratio is not None and pooled_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
        "pooled_p95": g1_p95 is not None and p0_p95 is not None and g1_p95 <= p0_p95 + 1.0e-12,
        "oldest_rmse_ratio": oldest_ratio is not None and oldest_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
    }


def classify(provenance_pass: bool, source_pass: bool) -> str:
    if not provenance_pass:
        return PROVENANCE_MISMATCH
    if not source_pass:
        return SOURCE_NOT_SUPPORTED
    return SUPPORTED


def runtime_provenance_pass(families: dict[str, Any]) -> bool:
    provenance = families["sensor_combined_provenance"]
    return bool(
        families["eligible_runtime_window_count"] > 0
        and provenance["raw_sensor_combined_count"] > 0
        and provenance["mapped_gyro_interval_count"] > 0
        and provenance["valid_timestamp_coverage"] >= 1.0 - 1.0e-12
        and provenance["finite_gyro_coverage"] >= 1.0 - 1.0e-12
        and provenance["gyro_clipping_count"] == 0
        and provenance["invalid_integral_dt_count"] == 0
        and provenance["mapped_sample_time_monotonicity_violation_count"] == 0
        and families["g1_origin_coverage"] >= SOURCE_COVERAGE_GATE - 1.0e-12
        and families["support_gap_rejected_origin_count"] == 0
        and families["calibration_change_rejected_origin_count"] == 0
        and families["other_rejected_origin_count"] == 0
    )


def evaluate(episode_root: Path) -> dict[str, Any]:
    families = runtime_families(episode_root)
    provenance_pass = runtime_provenance_pass(families)
    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "source_coverage_gate": SOURCE_COVERAGE_GATE,
            "source_rmse_ratio_gate": SOURCE_RMSE_RATIO_GATE,
            "anchor_mismatch_gate_rad": ANCHOR_MISMATCH_GATE_RAD,
            "interval_tolerance_s": INTERVAL_TOLERANCE_S,
            "integration": "right-multiplicative backward Exp(-omega*dt) over recorded gyro intervals",
        },
        "runtime_source": {
            key: value for key, value in families.items() if key not in ("p0_windows", "g1_windows")
        },
        "provenance_pass": provenance_pass,
        "relative_attitude_source_score": None,
        "ca_solver_accessed": False,
        "held_out_accessed": False,
        "ground_truth_usage": (
            "P0/G1 runtime histories are fully generated before physical GT is loaded; "
            "GT is used only for offline historical-relative-attitude scoring"
        ),
    }
    if not provenance_pass:
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    _deck_pose_gt, uav_pose_gt = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    score = score_source(families, uav_pose_gt, camera_translation, camera_orientation)
    result["relative_attitude_source_score"] = score
    result["conclusion"] = classify(True, bool(score["passed"]))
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
