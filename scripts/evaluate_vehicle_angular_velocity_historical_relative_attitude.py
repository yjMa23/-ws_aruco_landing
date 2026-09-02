#!/usr/bin/env python3
"""Qualify PX4 VehicleAngularVelocity as a historical relative-attitude source."""
from __future__ import annotations

import argparse
from bisect import bisect_right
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
from validate_raw_visual_sensor_input_contract import evaluate_episode as evaluate_raw_sensor_input

VEHICLE_ANGULAR_VELOCITY_TOPIC = "/fmu/out/vehicle_angular_velocity"
SOURCE_COVERAGE_GATE = 0.99
QUERY_MAPPING_GATE = 1.0
SOURCE_RMSE_RATIO_GATE = 0.75
ANCHOR_MISMATCH_GATE_RAD = 1.0e-9
MIN_SOURCE_RATE_HZ = 100.0
MAX_P95_PERIOD_S = 0.010
MAX_SAMPLE_GAP_S = 0.020

BASELINE_FAILED = "VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_BASELINE_GATE_FAILED"
SOURCE_CONTRACT_FAILED = "VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED"
PROVENANCE_MISMATCH = "VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH"
SOURCE_NOT_SUPPORTED = "VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED"
SUPPORTED = "VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_QUALIFICATION"


@dataclass(frozen=True)
class AngularRateSample:
    timestamp_us: float
    omega_body_frd_radps: tuple[float, float, float]


def _finite_vector(values: Sequence[float]) -> bool:
    return len(values) == 3 and all(math.isfinite(float(value)) for value in values)


def _percentile(values: Sequence[float], fraction: float) -> float | None:
    if not values:
        return None
    return float(np.percentile(np.asarray(values, dtype=np.float64), fraction * 100.0))


def baseline_capture_gates(episode_root: Path) -> dict[str, Any]:
    manifest = json.loads((episode_root / "manifest.json").read_text(encoding="utf-8"))
    raw_contract = evaluate_raw_sensor_input(episode_root)
    gates = {
        "episode_success": bool(manifest.get("success")),
        "evaluation_passed": bool(manifest.get("evaluation_passed")),
        "safety_passed": bool(manifest.get("safety_passed")),
        "planar_board_passed": bool(manifest.get("planar_board_passed")),
        "dynamic_gt_false_open_passed": bool(manifest.get("dynamic_landing_window_truth_gate_passed")),
        "git_clean": manifest.get("git_dirty") is False,
        "fixed_lag_shadow_disabled": manifest.get("fixed_lag_innovation_mpc_shadow_enabled") is False,
        "fixed_lag_authority_disabled": manifest.get("fixed_lag_innovation_mpc_control_authority_enabled") is False,
        "raw_sensor_input_contract": raw_contract.get("conclusion") == "RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS",
    }
    return {"gates": gates, "passed": all(gates.values()), "raw_sensor_input": raw_contract}


def load_rate_support(episode_root: Path) -> dict[str, Any]:
    """Load runtime timing anchors and VehicleAngularVelocity without physical Ground Truth."""
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {VEHICLE_ANGULAR_VELOCITY_TOPIC, ODOMETRY_TIMING_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing VehicleAngularVelocity qualification topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    anchors_raw: list[TimingAnchor] = []
    samples: list[AngularRateSample] = []
    raw_rate_count = 0
    raw_timing_count = 0
    history_inserted_count = 0
    nonpositive_timestamp_count = 0
    nonfinite_rate_count = 0
    nonfinite_derivative_count = 0
    timestamp_sequence: list[int] = []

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

        raw_rate_count += 1
        timestamp_us = int(message.timestamp_sample)
        omega = tuple(float(value) for value in message.xyz)
        derivative = tuple(float(value) for value in message.xyz_derivative)
        if timestamp_us <= 0:
            nonpositive_timestamp_count += 1
        else:
            timestamp_sequence.append(timestamp_us)
        if not _finite_vector(omega):
            nonfinite_rate_count += 1
        if not _finite_vector(derivative):
            nonfinite_derivative_count += 1
        if timestamp_us > 0 and _finite_vector(omega):
            samples.append(AngularRateSample(float(timestamp_us), omega))

    anchors = deduplicate_timing_anchors(anchors_raw)
    monotonicity_violations = sum(
        1 for first, second in zip(timestamp_sequence, timestamp_sequence[1:]) if second <= first
    )
    positive_periods_s = [
        (second - first) * 1.0e-6
        for first, second in zip(timestamp_sequence, timestamp_sequence[1:])
        if second > first
    ]
    p50_period_s = _percentile(positive_periods_s, 0.50)
    p95_period_s = _percentile(positive_periods_s, 0.95)
    max_period_s = max(positive_periods_s) if positive_periods_s else None
    rate_hz = 1.0 / p50_period_s if p50_period_s is not None and p50_period_s > 0.0 else None
    timestamp_coverage = (
        (raw_rate_count - nonpositive_timestamp_count) / raw_rate_count if raw_rate_count else 0.0
    )
    finite_rate_coverage = (
        (raw_rate_count - nonfinite_rate_count) / raw_rate_count if raw_rate_count else 0.0
    )
    finite_derivative_coverage = (
        (raw_rate_count - nonfinite_derivative_count) / raw_rate_count if raw_rate_count else 0.0
    )
    acquisition_gates = {
        "messages_present": raw_rate_count > 0,
        "timestamp_coverage": timestamp_coverage >= 1.0 - 1.0e-12,
        "timestamp_monotonic": monotonicity_violations == 0,
        "finite_rate": finite_rate_coverage >= 1.0 - 1.0e-12,
        "source_rate": rate_hz is not None and rate_hz >= MIN_SOURCE_RATE_HZ - 1.0e-12,
        "p95_period": p95_period_s is not None and p95_period_s <= MAX_P95_PERIOD_S + 1.0e-12,
        "max_period": max_period_s is not None and max_period_s <= MAX_SAMPLE_GAP_S + 1.0e-12,
    }
    return {
        "anchors": anchors,
        "samples": samples,
        "raw_odometry_timing_count": raw_timing_count,
        "history_inserted_timing_count": history_inserted_count,
        "timing_anchor_count": len(anchors),
        "raw_vehicle_angular_velocity_count": raw_rate_count,
        "accepted_rate_sample_count": len(samples),
        "valid_timestamp_coverage": timestamp_coverage,
        "finite_rate_coverage": finite_rate_coverage,
        "finite_derivative_coverage": finite_derivative_coverage,
        "nonpositive_timestamp_count": nonpositive_timestamp_count,
        "nonfinite_rate_count": nonfinite_rate_count,
        "nonfinite_derivative_count": nonfinite_derivative_count,
        "sample_time_monotonicity_violation_count": monotonicity_violations,
        "sample_period_p50_s": p50_period_s,
        "sample_period_p95_s": p95_period_s,
        "sample_period_max_s": max_period_s,
        "approximate_rate_hz": rate_hz,
        "frame_semantics": "bias-corrected angular velocity about FRD body XYZ axes in rad/s",
        "acquisition_gates": acquisition_gates,
        "acquisition_passed": all(acquisition_gates.values()),
    }


def zoh_integration_segments(
    samples: Sequence[AngularRateSample], start_us: float, end_us: float
) -> tuple[list[tuple[float, np.ndarray]] | None, str | None]:
    if not math.isfinite(start_us) or not math.isfinite(end_us) or end_us < start_us:
        return None, "invalid_query"
    if end_us <= start_us:
        return [], None
    if not samples:
        return None, "support_gap"
    times = [sample.timestamp_us for sample in samples]
    index = bisect_right(times, start_us) - 1
    if index < 0:
        return None, "support_gap"
    if start_us - times[index] > MAX_SAMPLE_GAP_S * 1.0e6 + 1.0e-6:
        return None, "support_gap"

    cursor = start_us
    segments: list[tuple[float, np.ndarray]] = []
    while cursor < end_us - 1.0e-6:
        current = samples[index]
        next_time = times[index + 1] if index + 1 < len(samples) else None
        if next_time is None:
            if end_us - current.timestamp_us > MAX_SAMPLE_GAP_S * 1.0e6 + 1.0e-6:
                return None, "support_gap"
            segment_end = end_us
        else:
            if next_time <= current.timestamp_us:
                return None, "nonmonotonic_source"
            if next_time - current.timestamp_us > MAX_SAMPLE_GAP_S * 1.0e6 + 1.0e-6:
                if end_us > next_time:
                    return None, "support_gap"
                if end_us - current.timestamp_us > MAX_SAMPLE_GAP_S * 1.0e6 + 1.0e-6:
                    return None, "support_gap"
            segment_end = min(end_us, next_time)
        if segment_end <= cursor:
            return None, "nonmonotonic_source"
        segments.append(
            ((segment_end - cursor) * 1.0e-6, np.asarray(current.omega_body_frd_radps, dtype=np.float64))
        )
        cursor = segment_end
        if cursor >= end_us - 1.0e-6:
            break
        index += 1
        if index >= len(samples):
            return None, "support_gap"
    return segments, None


def integrate_rate_backward(
    samples: Sequence[AngularRateSample],
    start_us: float,
    end_us: float,
    rotation_ned_body_at_end: np.ndarray,
) -> tuple[np.ndarray | None, str | None]:
    segments, reason = zoh_integration_segments(samples, start_us, end_us)
    if segments is None:
        return None, reason
    rotation = np.asarray(rotation_ned_body_at_end, dtype=np.float64).reshape(3, 3).copy()
    for dt_s, omega in reversed(segments):
        rotation = rotation @ so3_exp(-omega * dt_s)
        if not np.all(np.isfinite(rotation)):
            return None, "nonfinite_rotation"
    return rotation, None


def build_candidate_window(
    item: RuntimeWindow,
    anchors: Sequence[TimingAnchor],
    samples: Sequence[AngularRateSample],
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
        historical_body, reason = integrate_rate_backward(
            samples, query_us, query_native_us[-1], current_body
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
    rebuilt.append(replace_camera_pose(item.frames[-1], item.frames[-1].camera_position_ned, current_camera))
    return RuntimeWindow(item.sample_time_s, tuple(rebuilt)), None, mapped_query_count


def runtime_families(episode_root: Path) -> dict[str, Any]:
    """Construct P0/candidate runtime histories before any physical Ground Truth access."""
    p0 = generate_b0_runtime_windows(episode_root)
    rate = load_rate_support(episode_root)
    _calibrations, _max_rmse, _camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation)
    p0_windows: list[RuntimeWindow] = []
    candidate_windows: list[RuntimeWindow] = []
    mapping_failure_count = 0
    support_gap_count = 0
    nonfinite_count = 0
    nonmonotonic_count = 0
    other_count = 0
    total_frame_queries = sum(len(item.frames) for item in p0["windows"])
    mapped_frame_queries = 0

    for item in p0["windows"]:
        rebuilt, reason, mapped_count = build_candidate_window(
            item, rate["anchors"], rate["samples"], rotation_body_camera
        )
        mapped_frame_queries += mapped_count
        if rebuilt is None:
            if reason == "mapping_failure":
                mapping_failure_count += 1
            elif reason == "support_gap":
                support_gap_count += 1
            elif reason == "nonfinite_rotation":
                nonfinite_count += 1
            elif reason == "nonmonotonic_source":
                nonmonotonic_count += 1
            else:
                other_count += 1
            continue
        p0_windows.append(item)
        candidate_windows.append(rebuilt)

    eligible = int(p0["runtime_window_count"])
    return {
        "episode": str(episode_root),
        "eligible_runtime_window_count": eligible,
        "p0_origin_count": len(p0_windows),
        "candidate_origin_count": len(candidate_windows),
        "candidate_origin_coverage": len(candidate_windows) / eligible if eligible else 0.0,
        "total_frame_query_count": total_frame_queries,
        "mapped_frame_query_count": mapped_frame_queries,
        "query_mapping_coverage": mapped_frame_queries / total_frame_queries if total_frame_queries else 0.0,
        "mapping_failure_origin_count": mapping_failure_count,
        "support_gap_rejected_origin_count": support_gap_count,
        "nonfinite_rejected_origin_count": nonfinite_count,
        "nonmonotonic_rejected_origin_count": nonmonotonic_count,
        "other_rejected_origin_count": other_count,
        "vehicle_angular_velocity_provenance": {
            key: value for key, value in rate.items() if key not in ("anchors", "samples")
        },
        "p0_runtime_provenance": {key: value for key, value in p0.items() if key != "windows"},
        "p0_windows": p0_windows,
        "candidate_windows": candidate_windows,
    }


def source_gates(
    runtime_coverage: float,
    query_mapping_coverage: float,
    gt_missing_count: int,
    anchor_max_rad: float | None,
    mutation_count: int,
    pooled_ratio: float | None,
    candidate_p95: float | None,
    p0_p95: float | None,
    oldest_ratio: float | None,
) -> dict[str, bool]:
    return {
        "runtime_coverage": runtime_coverage >= SOURCE_COVERAGE_GATE - 1.0e-12,
        "query_mapping_coverage": query_mapping_coverage >= QUERY_MAPPING_GATE - 1.0e-12,
        "gt_common_support": gt_missing_count == 0,
        "current_anchor": anchor_max_rad is not None and anchor_max_rad <= ANCHOR_MISMATCH_GATE_RAD,
        "nonattitude_invariants": mutation_count == 0,
        "pooled_rmse_ratio": pooled_ratio is not None and pooled_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
        "pooled_p95": candidate_p95 is not None and p0_p95 is not None and candidate_p95 <= p0_p95 + 1.0e-12,
        "oldest_rmse_ratio": oldest_ratio is not None and oldest_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
    }


def score_source(
    families: dict[str, Any],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    p0_pool: list[float] = []
    candidate_pool: list[float] = []
    p0_oldest: list[float] = []
    candidate_oldest: list[float] = []
    anchor_errors: list[float] = []
    gt_missing = 0
    camera_position_mutation_count = 0
    raw_pixel_mutation_count = 0
    relative_init_mutation_count = 0

    for p0_item, candidate_item in zip(families["p0_windows"], families["candidate_windows"]):
        current_truth = interpolate_ground_truth_pose(uav_truth, p0_item.frames[-1].sample_time_s)
        if current_truth is None:
            gt_missing += 1
            continue
        _gt_pos_current, gt_rot_current = ground_truth_camera_pose(
            current_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        per_p0: list[float] = []
        per_candidate: list[float] = []
        valid = True
        for p0_frame, candidate_frame in zip(p0_item.frames[:-1], candidate_item.frames[:-1]):
            historical_truth = interpolate_ground_truth_pose(uav_truth, p0_frame.sample_time_s)
            if historical_truth is None:
                valid = False
                break
            _gt_pos, gt_rot = ground_truth_camera_pose(
                historical_truth, camera_translation_frd_m, camera_orientation_wxyz
            )
            gt_relative = gt_rot.T @ gt_rot_current
            p0_relative = p0_frame.rotation_ned_camera.T @ p0_item.frames[-1].rotation_ned_camera
            candidate_relative = (
                candidate_frame.rotation_ned_camera.T @ candidate_item.frames[-1].rotation_ned_camera
            )
            per_p0.append(rotation_geodesic(p0_relative, gt_relative))
            per_candidate.append(rotation_geodesic(candidate_relative, gt_relative))
            if not np.array_equal(p0_frame.camera_position_ned, candidate_frame.camera_position_ned):
                camera_position_mutation_count += 1
            if not np.array_equal(p0_frame.image_points_px, candidate_frame.image_points_px):
                raw_pixel_mutation_count += 1
            p0_init_pos, p0_init_rot = camera_relative_init(p0_frame)
            candidate_init_pos, candidate_init_rot = camera_relative_init(candidate_frame)
            if (
                float(np.linalg.norm(p0_init_pos - candidate_init_pos)) > 1.0e-12
                or rotation_geodesic(p0_init_rot, candidate_init_rot) > 1.0e-7
            ):
                relative_init_mutation_count += 1
        if not valid or not per_p0:
            gt_missing += 1
            continue
        p0_pool.extend(per_p0)
        candidate_pool.extend(per_candidate)
        p0_oldest.append(per_p0[0])
        candidate_oldest.append(per_candidate[0])
        anchor_errors.append(
            rotation_geodesic(
                p0_item.frames[-1].rotation_ned_camera,
                candidate_item.frames[-1].rotation_ned_camera,
            )
        )

    p0_pool_summary = numeric_summary(p0_pool)
    candidate_pool_summary = numeric_summary(candidate_pool)
    p0_oldest_summary = numeric_summary(p0_oldest)
    candidate_oldest_summary = numeric_summary(candidate_oldest)
    anchor_summary = numeric_summary(anchor_errors)
    pooled_ratio = (
        float(candidate_pool_summary["rmse"]) / float(p0_pool_summary["rmse"])
        if p0_pool_summary["rmse"] not in (None, 0.0) and candidate_pool_summary["rmse"] is not None
        else None
    )
    oldest_ratio = (
        float(candidate_oldest_summary["rmse"]) / float(p0_oldest_summary["rmse"])
        if p0_oldest_summary["rmse"] not in (None, 0.0) and candidate_oldest_summary["rmse"] is not None
        else None
    )
    mutation_count = camera_position_mutation_count + raw_pixel_mutation_count + relative_init_mutation_count
    gates = source_gates(
        families["candidate_origin_coverage"],
        families["query_mapping_coverage"],
        gt_missing,
        anchor_summary["max"],
        mutation_count,
        pooled_ratio,
        candidate_pool_summary["p95"],
        p0_pool_summary["p95"],
        oldest_ratio,
    )
    return {
        "gt_common_origin_count": len(p0_oldest),
        "gt_missing_origin_count": gt_missing,
        "p0_pooled_relative_rotation_error_rad": p0_pool_summary,
        "candidate_pooled_relative_rotation_error_rad": candidate_pool_summary,
        "p0_oldest_relative_rotation_error_rad": p0_oldest_summary,
        "candidate_oldest_relative_rotation_error_rad": candidate_oldest_summary,
        "candidate_to_p0_pooled_rmse_ratio": pooled_ratio,
        "candidate_to_p0_oldest_rmse_ratio": oldest_ratio,
        "current_anchor_mismatch_rad": anchor_summary,
        "camera_position_mutation_count": camera_position_mutation_count,
        "raw_pixel_mutation_count": raw_pixel_mutation_count,
        "camera_relative_init_mutation_count": relative_init_mutation_count,
        "gates": gates,
        "passed": all(gates.values()),
    }


def runtime_provenance_pass(families: dict[str, Any]) -> bool:
    provenance = families["vehicle_angular_velocity_provenance"]
    return bool(
        provenance["acquisition_passed"]
        and families["eligible_runtime_window_count"] > 0
        and families["candidate_origin_coverage"] >= SOURCE_COVERAGE_GATE - 1.0e-12
        and families["query_mapping_coverage"] >= QUERY_MAPPING_GATE - 1.0e-12
        and families["mapping_failure_origin_count"] == 0
        and families["nonfinite_rejected_origin_count"] == 0
        and families["nonmonotonic_rejected_origin_count"] == 0
    )


def classify(baseline_pass: bool, acquisition_pass: bool, provenance_pass: bool, source_pass: bool) -> str:
    if not baseline_pass:
        return BASELINE_FAILED
    if not acquisition_pass:
        return SOURCE_CONTRACT_FAILED
    if not provenance_pass:
        return PROVENANCE_MISMATCH
    if not source_pass:
        return SOURCE_NOT_SUPPORTED
    return SUPPORTED


def evaluate(episode_root: Path) -> dict[str, Any]:
    baseline = baseline_capture_gates(episode_root)
    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "window_s": 0.15,
            "source_coverage_gate": SOURCE_COVERAGE_GATE,
            "query_mapping_gate": QUERY_MAPPING_GATE,
            "source_rmse_ratio_gate": SOURCE_RMSE_RATIO_GATE,
            "anchor_mismatch_gate_rad": ANCHOR_MISMATCH_GATE_RAD,
            "minimum_source_rate_hz": MIN_SOURCE_RATE_HZ,
            "maximum_p95_period_s": MAX_P95_PERIOD_S,
            "maximum_sample_gap_s": MAX_SAMPLE_GAP_S,
            "time_mapping": "latest-prior image/query time -> PX4 native sample time",
            "integration": "causal latest-prior ZOH body-FRD rate, right-multiplicative backward Exp(-omega*dt)",
        },
        "baseline_capture": baseline,
        "runtime_source": None,
        "provenance_pass": False,
        "relative_attitude_source_score": None,
        "ca_solver_accessed": False,
        "held_out_accessed": False,
        "ground_truth_usage": "runtime families and rejection reasons are complete before physical GT is loaded; GT is used only for offline relative-attitude scoring",
    }
    if not baseline["passed"]:
        result["conclusion"] = BASELINE_FAILED
        return result

    families = runtime_families(episode_root)
    provenance = families["vehicle_angular_velocity_provenance"]
    acquisition_pass = bool(provenance["acquisition_passed"])
    result["runtime_source"] = {
        key: value for key, value in families.items() if key not in ("p0_windows", "candidate_windows")
    }
    provenance_pass = runtime_provenance_pass(families)
    result["provenance_pass"] = provenance_pass
    if not acquisition_pass:
        result["conclusion"] = SOURCE_CONTRACT_FAILED
        return result
    if not provenance_pass:
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    _deck_pose_gt, uav_pose_gt = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    score = score_source(families, uav_pose_gt, camera_translation, camera_orientation)
    result["relative_attitude_source_score"] = score
    result["conclusion"] = classify(True, True, True, bool(score["passed"]))
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] in {BASELINE_FAILED, SOURCE_CONTRACT_FAILED, PROVENANCE_MISMATCH} else 0


if __name__ == "__main__":
    raise SystemExit(main())
