#!/usr/bin/env python3
"""Qualify SensorCombined gyro relative attitude with integration entirely in PX4 native time."""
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
from diagnose_sensor_combined_gyro_image_time_consistency import (
    FLOAT_INTERVAL_TOLERANCE_US,
    SENSOR_COMBINED_TOPIC,
    TimingAnchor,
    deduplicate_timing_anchors,
    map_ros_query_to_px4_timestamp,
)
from diagnose_vehicle_odometry_translational_motion_source_consistency import _parse_timing_mapping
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
from evaluate_vehicle_attitude_historical_relative_attitude_ca import rotation_geodesic
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC

SOURCE_COVERAGE_GATE = 0.99
SOURCE_RMSE_RATIO_GATE = 0.75
ANCHOR_MISMATCH_GATE_RAD = 1.0e-7

PROVENANCE_MISMATCH = "SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH"
SOURCE_NOT_SUPPORTED = "SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED"
SUPPORTED = "SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_QUALIFICATION"


@dataclass(frozen=True)
class NativeGyroSample:
    start_us: float
    end_us: float
    omega_body_frd_radps: tuple[float, float, float]
    integral_dt_us: int
    calibration_count: int


def _finite_vector(values: Sequence[float]) -> bool:
    return len(values) == 3 and all(math.isfinite(float(value)) for value in values)


def load_native_gyro_support(episode_root: Path) -> dict[str, Any]:
    """Load causal timing anchors and native SensorCombined gyro samples without physical GT."""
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
        raise RuntimeError("bag is missing native gyro qualification topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    anchors_raw: list[TimingAnchor] = []
    samples: list[NativeGyroSample] = []
    raw_timing_count = 0
    history_inserted_count = 0
    raw_sensor_count = 0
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
            raw_timing_count += 1
            timestamp_us, mapped_time_s, history_inserted = _parse_timing_mapping(message.data)
            if history_inserted:
                history_inserted_count += 1
                anchors_raw.append(TimingAnchor(timestamp_us, mapped_time_s))
            continue

        raw_sensor_count += 1
        timestamp_us = int(message.timestamp)
        integral_dt_us = int(message.gyro_integral_dt)
        omega = tuple(float(value) for value in message.gyro_rad)
        clipping = int(message.gyro_clipping)
        calibration = int(message.gyro_calibration_count)
        calibration_distribution[calibration] = calibration_distribution.get(calibration, 0) + 1
        if timestamp_us <= 0:
            nonpositive_timestamp_count += 1
        if not _finite_vector(omega):
            nonfinite_gyro_count += 1
        if integral_dt_us <= 0:
            invalid_integral_dt_count += 1
        if clipping != 0:
            clipping_count += 1
        if timestamp_us <= 0 or integral_dt_us <= 0 or not _finite_vector(omega) or clipping != 0:
            continue
        samples.append(
            NativeGyroSample(
                float(timestamp_us - integral_dt_us),
                float(timestamp_us),
                omega,
                integral_dt_us,
                calibration,
            )
        )

    anchors = deduplicate_timing_anchors(anchors_raw)
    samples.sort(key=lambda item: (item.end_us, item.start_us))
    native_timestamp_violations = sum(
        1 for first, second in zip(samples, samples[1:]) if second.end_us <= first.end_us
    )
    return {
        "anchors": anchors,
        "samples": samples,
        "raw_odometry_timing_count": raw_timing_count,
        "history_inserted_timing_count": history_inserted_count,
        "timing_anchor_count": len(anchors),
        "raw_sensor_combined_count": raw_sensor_count,
        "native_gyro_sample_count": len(samples),
        "nonpositive_timestamp_count": nonpositive_timestamp_count,
        "nonfinite_gyro_count": nonfinite_gyro_count,
        "invalid_integral_dt_count": invalid_integral_dt_count,
        "gyro_clipping_count": clipping_count,
        "native_timestamp_monotonicity_violation_count": native_timestamp_violations,
        "valid_timestamp_coverage": (
            (raw_sensor_count - nonpositive_timestamp_count) / raw_sensor_count if raw_sensor_count else 0.0
        ),
        "finite_gyro_coverage": (
            (raw_sensor_count - nonfinite_gyro_count) / raw_sensor_count if raw_sensor_count else 0.0
        ),
        "calibration_count_distribution": {
            str(key): value for key, value in sorted(calibration_distribution.items())
        },
    }


def native_integration_segments(
    samples: Sequence[NativeGyroSample],
    start_us: float,
    end_us: float,
) -> tuple[list[tuple[float, np.ndarray]] | None, str | None]:
    if not math.isfinite(start_us) or not math.isfinite(end_us) or end_us < start_us:
        return None, "invalid_query"
    if end_us - start_us <= FLOAT_INTERVAL_TOLERANCE_US:
        return [], None
    relevant = [
        item
        for item in samples
        if item.end_us > start_us - FLOAT_INTERVAL_TOLERANCE_US
        and item.start_us < end_us + FLOAT_INTERVAL_TOLERANCE_US
    ]
    if not relevant:
        return None, "support_gap"
    calibration: int | None = None
    cursor = start_us
    segments: list[tuple[float, np.ndarray]] = []
    for item in relevant:
        if item.end_us <= cursor + FLOAT_INTERVAL_TOLERANCE_US:
            continue
        if item.start_us > cursor + FLOAT_INTERVAL_TOLERANCE_US:
            return None, "support_gap"
        if calibration is None:
            calibration = item.calibration_count
        elif item.calibration_count != calibration:
            return None, "calibration_change"
        segment_start = max(cursor, item.start_us)
        segment_end = min(end_us, item.end_us)
        if segment_end > segment_start:
            segments.append(
                ((segment_end - segment_start) * 1.0e-6, np.asarray(item.omega_body_frd_radps, dtype=np.float64))
            )
            cursor = max(cursor, segment_end)
        if cursor >= end_us - FLOAT_INTERVAL_TOLERANCE_US:
            return segments, None
    return None, "support_gap"


def integrate_native_gyro_backward(
    samples: Sequence[NativeGyroSample],
    start_us: float,
    end_us: float,
    rotation_ned_body_at_end: np.ndarray,
) -> tuple[np.ndarray | None, str | None]:
    segments, reason = native_integration_segments(samples, start_us, end_us)
    if segments is None:
        return None, reason
    rotation = np.asarray(rotation_ned_body_at_end, dtype=np.float64).reshape(3, 3).copy()
    for dt_s, omega in reversed(segments):
        rotation = rotation @ so3_exp(-omega * dt_s)
        if not np.all(np.isfinite(rotation)):
            return None, "nonfinite_rotation"
    return rotation, None


def build_g2_window(
    item: RuntimeWindow,
    anchors: Sequence[TimingAnchor],
    samples: Sequence[NativeGyroSample],
    rotation_body_camera: np.ndarray,
) -> tuple[RuntimeWindow | None, str | None, int]:
    if not item.frames:
        return None, "empty_window", 0
    query_native_us: list[float] = []
    mapped_query_count = 0
    for frame in item.frames:
        mapped = map_ros_query_to_px4_timestamp(frame.sample_time_s, anchors)
        if mapped is None:
            return None, "mapping_failure", mapped_query_count
        query_us, _anchor_index = mapped
        if not math.isfinite(query_us) or query_us <= 0:
            return None, "mapping_failure", mapped_query_count
        query_native_us.append(query_us)
        mapped_query_count += 1
    if any(second < first for first, second in zip(query_native_us, query_native_us[1:])):
        return None, "mapping_failure", mapped_query_count

    current_camera = item.frames[-1].rotation_ned_camera
    current_body = current_camera @ rotation_body_camera.T
    rebuilt = []
    for frame, query_us in zip(item.frames[:-1], query_native_us[:-1]):
        historical_body, reason = integrate_native_gyro_backward(
            samples,
            query_us,
            query_native_us[-1],
            current_body,
        )
        if historical_body is None:
            return None, reason, mapped_query_count
        rebuilt.append(
            replace_camera_pose(
                frame,
                frame.camera_position_ned,
                historical_body @ rotation_body_camera,
            )
        )
    rebuilt.append(
        replace_camera_pose(item.frames[-1], item.frames[-1].camera_position_ned, current_camera)
    )
    return RuntimeWindow(item.sample_time_s, tuple(rebuilt)), None, mapped_query_count


def runtime_families(episode_root: Path) -> dict[str, Any]:
    """Construct complete P0/G2 runtime histories before any physical Ground Truth access."""
    p0 = generate_b0_runtime_windows(episode_root)
    gyro = load_native_gyro_support(episode_root)
    _calibrations, _max_rmse, _camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation)
    p0_windows: list[RuntimeWindow] = []
    g2_windows: list[RuntimeWindow] = []
    mapping_failure_count = 0
    support_gap_count = 0
    calibration_change_count = 0
    nonfinite_count = 0
    other_count = 0
    total_frame_queries = sum(len(item.frames) for item in p0["windows"])
    mapped_frame_queries = 0

    for item in p0["windows"]:
        rebuilt, reason, mapped_count = build_g2_window(
            item,
            gyro["anchors"],
            gyro["samples"],
            rotation_body_camera,
        )
        mapped_frame_queries += mapped_count
        if rebuilt is None:
            if reason == "mapping_failure":
                mapping_failure_count += 1
            elif reason == "support_gap":
                support_gap_count += 1
            elif reason == "calibration_change":
                calibration_change_count += 1
            elif reason == "nonfinite_rotation":
                nonfinite_count += 1
            else:
                other_count += 1
            continue
        p0_windows.append(item)
        g2_windows.append(rebuilt)

    eligible = int(p0["runtime_window_count"])
    return {
        "episode": str(episode_root),
        "eligible_runtime_window_count": eligible,
        "p0_origin_count": len(p0_windows),
        "g2_origin_count": len(g2_windows),
        "g2_origin_coverage": len(g2_windows) / eligible if eligible else 0.0,
        "total_frame_query_count": total_frame_queries,
        "mapped_frame_query_count": mapped_frame_queries,
        "query_mapping_coverage": mapped_frame_queries / total_frame_queries if total_frame_queries else 0.0,
        "mapping_failure_origin_count": mapping_failure_count,
        "support_gap_rejected_origin_count": support_gap_count,
        "calibration_change_rejected_origin_count": calibration_change_count,
        "nonfinite_rejected_origin_count": nonfinite_count,
        "other_rejected_origin_count": other_count,
        "native_gyro_provenance": {key: value for key, value in gyro.items() if key not in ("anchors", "samples")},
        "p0_runtime_provenance": {key: value for key, value in p0.items() if key != "windows"},
        "p0_windows": p0_windows,
        "g2_windows": g2_windows,
    }


def score_source(
    families: dict[str, Any],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    p0_pool: list[float] = []
    g2_pool: list[float] = []
    p0_oldest: list[float] = []
    g2_oldest: list[float] = []
    anchor_errors: list[float] = []
    gt_missing = 0
    camera_position_mutation_count = 0
    raw_pixel_mutation_count = 0
    relative_init_mutation_count = 0

    for p0_item, g2_item in zip(families["p0_windows"], families["g2_windows"]):
        current_truth = interpolate_ground_truth_pose(uav_truth, p0_item.frames[-1].sample_time_s)
        if current_truth is None:
            gt_missing += 1
            continue
        _gt_pos_current, gt_rot_current = ground_truth_camera_pose(
            current_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        per_p0: list[float] = []
        per_g2: list[float] = []
        valid = True
        for p0_frame, g2_frame in zip(p0_item.frames[:-1], g2_item.frames[:-1]):
            historical_truth = interpolate_ground_truth_pose(uav_truth, p0_frame.sample_time_s)
            if historical_truth is None:
                valid = False
                break
            _gt_pos, gt_rot = ground_truth_camera_pose(
                historical_truth, camera_translation_frd_m, camera_orientation_wxyz
            )
            gt_relative = gt_rot.T @ gt_rot_current
            p0_relative = p0_frame.rotation_ned_camera.T @ p0_item.frames[-1].rotation_ned_camera
            g2_relative = g2_frame.rotation_ned_camera.T @ g2_item.frames[-1].rotation_ned_camera
            per_p0.append(rotation_geodesic(p0_relative, gt_relative))
            per_g2.append(rotation_geodesic(g2_relative, gt_relative))
            if not np.array_equal(p0_frame.camera_position_ned, g2_frame.camera_position_ned):
                camera_position_mutation_count += 1
            if not np.array_equal(p0_frame.image_points_px, g2_frame.image_points_px):
                raw_pixel_mutation_count += 1
            p0_init_pos, p0_init_rot = camera_relative_init(p0_frame)
            g2_init_pos, g2_init_rot = camera_relative_init(g2_frame)
            if float(np.linalg.norm(p0_init_pos - g2_init_pos)) > 1.0e-12 or rotation_geodesic(p0_init_rot, g2_init_rot) > 1.0e-7:
                relative_init_mutation_count += 1
        if not valid or not per_p0:
            gt_missing += 1
            continue
        p0_pool.extend(per_p0)
        g2_pool.extend(per_g2)
        p0_oldest.append(per_p0[0])
        g2_oldest.append(per_g2[0])
        anchor_errors.append(
            rotation_geodesic(
                p0_item.frames[-1].rotation_ned_camera,
                g2_item.frames[-1].rotation_ned_camera,
            )
        )

    p0_pool_summary = numeric_summary(p0_pool)
    g2_pool_summary = numeric_summary(g2_pool)
    p0_oldest_summary = numeric_summary(p0_oldest)
    g2_oldest_summary = numeric_summary(g2_oldest)
    anchor_summary = numeric_summary(anchor_errors)
    pooled_ratio = (
        float(g2_pool_summary["rmse"]) / float(p0_pool_summary["rmse"])
        if p0_pool_summary["rmse"] not in (None, 0.0) and g2_pool_summary["rmse"] is not None
        else None
    )
    oldest_ratio = (
        float(g2_oldest_summary["rmse"]) / float(p0_oldest_summary["rmse"])
        if p0_oldest_summary["rmse"] not in (None, 0.0) and g2_oldest_summary["rmse"] is not None
        else None
    )
    mutation_count = camera_position_mutation_count + raw_pixel_mutation_count + relative_init_mutation_count
    gates = source_gates(
        families["g2_origin_coverage"],
        families["query_mapping_coverage"],
        gt_missing,
        anchor_summary["max"],
        mutation_count,
        pooled_ratio,
        g2_pool_summary["p95"],
        p0_pool_summary["p95"],
        oldest_ratio,
    )
    return {
        "gt_common_origin_count": len(p0_oldest),
        "gt_missing_origin_count": gt_missing,
        "p0_pooled_relative_rotation_error_rad": p0_pool_summary,
        "g2_pooled_relative_rotation_error_rad": g2_pool_summary,
        "p0_oldest_relative_rotation_error_rad": p0_oldest_summary,
        "g2_oldest_relative_rotation_error_rad": g2_oldest_summary,
        "g2_to_p0_pooled_rmse_ratio": pooled_ratio,
        "g2_to_p0_oldest_rmse_ratio": oldest_ratio,
        "current_anchor_mismatch_rad": anchor_summary,
        "camera_position_mutation_count": camera_position_mutation_count,
        "raw_pixel_mutation_count": raw_pixel_mutation_count,
        "camera_relative_init_mutation_count": relative_init_mutation_count,
        "gates": gates,
        "passed": all(gates.values()),
    }


def source_gates(
    runtime_coverage: float,
    query_mapping_coverage: float,
    gt_missing_count: int,
    anchor_max_rad: float | None,
    mutation_count: int,
    pooled_ratio: float | None,
    g2_p95: float | None,
    p0_p95: float | None,
    oldest_ratio: float | None,
) -> dict[str, bool]:
    return {
        "runtime_coverage": runtime_coverage >= SOURCE_COVERAGE_GATE - 1.0e-12,
        "query_mapping_coverage": query_mapping_coverage >= SOURCE_COVERAGE_GATE - 1.0e-12,
        "gt_common_support": gt_missing_count == 0,
        "current_anchor": anchor_max_rad is not None and anchor_max_rad <= ANCHOR_MISMATCH_GATE_RAD,
        "nonattitude_invariants": mutation_count == 0,
        "pooled_rmse_ratio": pooled_ratio is not None and pooled_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
        "pooled_p95": g2_p95 is not None and p0_p95 is not None and g2_p95 <= p0_p95 + 1.0e-12,
        "oldest_rmse_ratio": oldest_ratio is not None and oldest_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
    }


def runtime_provenance_pass(families: dict[str, Any]) -> bool:
    provenance = families["native_gyro_provenance"]
    return bool(
        families["eligible_runtime_window_count"] > 0
        and families["g2_origin_coverage"] >= SOURCE_COVERAGE_GATE - 1.0e-12
        and families["query_mapping_coverage"] >= SOURCE_COVERAGE_GATE - 1.0e-12
        and families["mapping_failure_origin_count"] == 0
        and families["calibration_change_rejected_origin_count"] == 0
        and families["nonfinite_rejected_origin_count"] == 0
        and provenance["valid_timestamp_coverage"] >= 1.0 - 1.0e-12
        and provenance["finite_gyro_coverage"] >= 1.0 - 1.0e-12
        and provenance["gyro_clipping_count"] == 0
        and provenance["invalid_integral_dt_count"] == 0
        and provenance["native_timestamp_monotonicity_violation_count"] == 0
    )


def classify(provenance_pass: bool, source_pass: bool) -> str:
    if not provenance_pass:
        return PROVENANCE_MISMATCH
    if not source_pass:
        return SOURCE_NOT_SUPPORTED
    return SUPPORTED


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
            "native_interval_tolerance_us": FLOAT_INTERVAL_TOLERANCE_US,
            "integration": "right-multiplicative backward Exp(-omega*dt) entirely in PX4 native time",
        },
        "runtime_source": {
            key: value for key, value in families.items() if key not in ("p0_windows", "g2_windows")
        },
        "provenance_pass": provenance_pass,
        "relative_attitude_source_score": None,
        "ca_solver_accessed": False,
        "held_out_accessed": False,
        "ground_truth_usage": (
            "P0/G2 runtime histories and rejection reasons are complete before physical GT is loaded; "
            "GT is used only for offline relative-attitude scoring"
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
