#!/usr/bin/env python3
"""Audit causal current-image UAV/camera linear-velocity sources on frozen design data."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as oracle
from diagnose_joint_visual_twist_error_source_oracle import gazebo_uav_orientation_to_ned_frd
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import evaluate_tracked_board_optical_flow_deck_velocity as baseline
from evaluate_deck_motion_shadow import (
    normalize_quaternion_or_none,
    quaternion_rotate,
    quaternion_slerp,
    stamp_seconds,
)
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC

GT_TOPIC = "/simulation/uav/ground_truth_pose"
VLP_TOPIC = "/fmu/out/vehicle_local_position_v1"
PHYSICAL_FRAME_LINEAR_RMSE_GATE_MPS = 0.05
PHYSICAL_FRAME_LINEAR_RATIO_GATE = 0.50
PHYSICAL_FRAME_ANGULAR_RMSE_GATE_RADPS = 0.05
PHYSICAL_COVERAGE_GATE = 0.99
RUNTIME_COVERAGE_GATE = 0.99
VLP_MAPPER_COVERAGE_GATE = 0.99
MATERIAL_RATIO_GATE = 0.80
MATERIAL_DECREASE_GATE_MPS = 0.02
TIME_TOLERANCE_S = 1.0e-12

PHYSICAL_ORACLE_INSUFFICIENT = "CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT"
RUNTIME_SOURCE_NOT_AVAILABLE = "CURRENT_CAMERA_LINEAR_VELOCITY_RUNTIME_SOURCE_NOT_AVAILABLE"
VLP_MATERIAL_IMPROVEMENT = "VEHICLE_LOCAL_POSITION_CURRENT_LINEAR_VELOCITY_SOURCE_MATERIAL_IMPROVEMENT"
RECORDED_SOURCES_LIMITED = "CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED"

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


@dataclass(frozen=True)
class MapperState:
    receipt_ns: int
    filtered_offset_s: float


@dataclass(frozen=True)
class RawVlpSample:
    receipt_ns: int
    timestamp_sample_us: int
    velocity_ned_mps: Vector3
    v_xy_valid: bool
    v_z_valid: bool
    vxy_reset_counter: int
    vz_reset_counter: int


@dataclass(frozen=True)
class VlpSample:
    sample_time_s: float
    effective_release_ns: int
    velocity_ned_mps: Vector3
    vxy_reset_counter: int
    vz_reset_counter: int


@dataclass(frozen=True)
class GtSample:
    sample_time_s: float
    position_ned_m: Vector3
    orientation_ned_frd_wxyz: Quaternion
    body_velocity_ned_mps: Vector3
    world_hyp_velocity_ned_mps: Vector3
    angular_velocity_body_frd_radps: Vector3


@dataclass(frozen=True)
class SourcePoint:
    sample_time_s: float
    camera_velocity_ned_mps: Vector3
    body_velocity_ned_mps: Vector3
    source_age_s: float


def _finite(values: Sequence[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def enu_to_ned(values: Sequence[float]) -> np.ndarray:
    x, y, z = (float(value) for value in values)
    return np.asarray((y, x, -z), dtype=np.float64)


def flu_to_frd(values: Sequence[float]) -> np.ndarray:
    x, y, z = (float(value) for value in values)
    return np.asarray((x, -y, -z), dtype=np.float64)


def body_flu_linear_to_ned(q_enu_body_wxyz: Sequence[float], velocity_flu: Sequence[float]) -> np.ndarray:
    velocity_enu = quaternion_rotate(q_enu_body_wxyz, velocity_flu)
    return enu_to_ned(velocity_enu)


def orientation_enu_flu_to_ned_frd(q_enu_body_wxyz: Sequence[float]) -> Quaternion:
    return gazebo_uav_orientation_to_ned_frd(q_enu_body_wxyz)


def so3_log(rotation: np.ndarray) -> np.ndarray:
    value = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    cosine = min(1.0, max(-1.0, (float(np.trace(value)) - 1.0) * 0.5))
    angle = math.acos(cosine)
    vee = np.asarray(
        (value[2, 1] - value[1, 2], value[0, 2] - value[2, 0], value[1, 0] - value[0, 1]),
        dtype=np.float64,
    ) * 0.5
    if angle <= 1.0e-8:
        return vee
    sine = math.sin(angle)
    if abs(sine) <= 1.0e-12:
        raise ValueError("SO(3) logarithm is singular")
    return vee * (angle / sine)


def latest_prior_mapper_state(states: Sequence[MapperState], receipt_ns: int) -> MapperState | None:
    if not states:
        return None
    ordered = sorted(states, key=lambda item: item.receipt_ns)
    receipts = [item.receipt_ns for item in ordered]
    index = bisect.bisect_right(receipts, int(receipt_ns)) - 1
    return None if index < 0 else ordered[index]


def map_vlp_sample(raw: RawVlpSample, states: Sequence[MapperState]) -> VlpSample | None:
    if (
        raw.timestamp_sample_us <= 0
        or not raw.v_xy_valid
        or not _finite(raw.velocity_ned_mps)
    ):
        return None
    mapper = latest_prior_mapper_state(states, raw.receipt_ns)
    if mapper is None:
        return None
    sample_time_s = raw.timestamp_sample_us * 1.0e-6 + mapper.filtered_offset_s
    if not math.isfinite(sample_time_s) or sample_time_s <= 0.0:
        return None
    return VlpSample(
        sample_time_s,
        raw.receipt_ns,
        raw.velocity_ned_mps,
        raw.vxy_reset_counter,
        raw.vz_reset_counter,
    )


def select_latest_vlp(
    samples: Sequence[VlpSample], current_time_s: float, current_release_ns: int
) -> VlpSample | None:
    eligible = [
        item
        for item in samples
        if item.effective_release_ns <= current_release_ns
        and item.sample_time_s <= current_time_s + TIME_TOLERANCE_S
    ]
    if not eligible:
        return None
    return max(eligible, key=lambda item: (item.sample_time_s, -item.effective_release_ns))


def material_improvement(candidate_rmse: float | None, baseline_rmse: float | None) -> bool:
    if candidate_rmse is None or baseline_rmse is None or baseline_rmse <= 0.0:
        return False
    return (
        candidate_rmse / baseline_rmse <= MATERIAL_RATIO_GATE
        and baseline_rmse - candidate_rmse >= MATERIAL_DECREASE_GATE_MPS
    )


def physical_oracle_gate(frame_validation: dict[str, Any], physical_coverage: float) -> bool:
    return bool(frame_validation.get("passed", False)) and physical_coverage >= PHYSICAL_COVERAGE_GATE


def _parse_mapper_state(values: Sequence[float], receipt_ns: int) -> MapperState | None:
    fields = [float(value) for value in values]
    if len(fields) == 13:
        sample_timestamp_us = int(round(fields[2]))
        sample_time_s = fields[4]
    elif len(fields) == 6:
        sample_timestamp_us = int(round(fields[1]))
        sample_time_s = fields[3]
    else:
        return None
    if sample_timestamp_us <= 0 or not math.isfinite(sample_time_s):
        return None
    offset = sample_time_s - sample_timestamp_us * 1.0e-6
    if not math.isfinite(offset):
        return None
    return MapperState(int(receipt_ns), offset)


def _deduplicate_mapper_states(states: Sequence[MapperState]) -> list[MapperState]:
    ordered = sorted(states, key=lambda item: item.receipt_ns)
    result: list[MapperState] = []
    for item in ordered:
        if result and item.receipt_ns == result[-1].receipt_ns:
            result[-1] = item
        else:
            result.append(item)
    return result


def _deduplicate_vlp(samples: Sequence[VlpSample]) -> list[VlpSample]:
    ordered = sorted(samples, key=lambda item: (item.sample_time_s, item.effective_release_ns))
    result: list[VlpSample] = []
    for item in ordered:
        if result and abs(item.sample_time_s - result[-1].sample_time_s) <= TIME_TOLERANCE_S:
            previous = result[-1]
            if any(abs(a - b) > 1.0e-9 for a, b in zip(previous.velocity_ned_mps, item.velocity_ned_mps)):
                raise RuntimeError("conflicting duplicate VehicleLocalPosition velocity")
            if item.effective_release_ns < previous.effective_release_ns:
                result[-1] = item
        else:
            result.append(item)
    return result


def load_gt_vlp_mapper_support(episode_root: Path, gt_topic: str = GT_TOPIC) -> dict[str, Any]:
    bag_path = baseline.resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = baseline.load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {gt_topic, VLP_TOPIC, ODOMETRY_TIMING_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing current linear-velocity audit topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    gt: list[GtSample] = []
    raw_vlp: list[RawVlpSample] = []
    mapper_states: list[MapperState] = []
    counts = {
        "gt_raw_count": 0,
        "gt_invalid_count": 0,
        "gt_zero_linear_twist_count": 0,
        "gt_zero_angular_twist_count": 0,
        "vlp_raw_count": 0,
        "vlp_valid_xy_count": 0,
        "vlp_invalid_finite_count": 0,
        "timing_raw_count": 0,
        "timing_mapper_state_count": 0,
    }
    gt_frame_distribution: dict[str, int] = {}
    gt_child_distribution: dict[str, int] = {}

    while reader.has_next():
        topic, serialized, receipt_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == ODOMETRY_TIMING_TOPIC:
            counts["timing_raw_count"] += 1
            state = _parse_mapper_state(message.data, int(receipt_ns))
            if state is not None:
                counts["timing_mapper_state_count"] += 1
                mapper_states.append(state)
            continue
        if topic == VLP_TOPIC:
            counts["vlp_raw_count"] += 1
            velocity = tuple(float(value) for value in (message.vx, message.vy, message.vz))
            valid_xy = bool(message.v_xy_valid)
            if valid_xy:
                counts["vlp_valid_xy_count"] += 1
            if not _finite(velocity):
                counts["vlp_invalid_finite_count"] += 1
            raw_vlp.append(
                RawVlpSample(
                    int(receipt_ns),
                    int(message.timestamp_sample or message.timestamp),
                    velocity,  # type: ignore[arg-type]
                    valid_xy,
                    bool(message.v_z_valid),
                    int(message.vxy_reset_counter),
                    int(message.vz_reset_counter),
                )
            )
            continue

        counts["gt_raw_count"] += 1
        gt_frame_distribution[message.header.frame_id] = gt_frame_distribution.get(message.header.frame_id, 0) + 1
        gt_child_distribution[message.child_frame_id] = gt_child_distribution.get(message.child_frame_id, 0) + 1
        pose = message.pose.pose
        twist = message.twist.twist
        q_enu_body = normalize_quaternion_or_none(
            (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
        )
        position_enu = (float(pose.position.x), float(pose.position.y), float(pose.position.z))
        linear_raw = (float(twist.linear.x), float(twist.linear.y), float(twist.linear.z))
        angular_raw = (float(twist.angular.x), float(twist.angular.y), float(twist.angular.z))
        if q_enu_body is None or not _finite((*position_enu, *linear_raw, *angular_raw)):
            counts["gt_invalid_count"] += 1
            continue
        if float(np.linalg.norm(linear_raw)) <= 1.0e-12:
            counts["gt_zero_linear_twist_count"] += 1
        if float(np.linalg.norm(angular_raw)) <= 1.0e-12:
            counts["gt_zero_angular_twist_count"] += 1
        orientation_ned_frd = orientation_enu_flu_to_ned_frd(q_enu_body)
        gt.append(
            GtSample(
                stamp_seconds(message.header.stamp),
                tuple(float(value) for value in enu_to_ned(position_enu)),  # type: ignore[arg-type]
                orientation_ned_frd,
                tuple(float(value) for value in body_flu_linear_to_ned(q_enu_body, linear_raw)),  # type: ignore[arg-type]
                tuple(float(value) for value in enu_to_ned(linear_raw)),  # type: ignore[arg-type]
                tuple(float(value) for value in flu_to_frd(angular_raw)),  # type: ignore[arg-type]
            )
        )

    gt.sort(key=lambda item: item.sample_time_s)
    mapper_states = _deduplicate_mapper_states(mapper_states)
    mapped_vlp = [item for raw in raw_vlp if (item := map_vlp_sample(raw, mapper_states)) is not None]
    mapped_vlp = _deduplicate_vlp(mapped_vlp)
    valid_vlp_denominator = sum(
        1 for item in raw_vlp if item.timestamp_sample_us > 0 and item.v_xy_valid and _finite(item.velocity_ned_mps)
    )
    mapper_coverage = len(mapped_vlp) / valid_vlp_denominator if valid_vlp_denominator else 0.0
    counts["vlp_mapped_count"] = len(mapped_vlp)
    counts["vlp_mapping_denominator"] = valid_vlp_denominator
    return {
        "gt": gt,
        "vlp": mapped_vlp,
        "mapper_states": mapper_states,
        "mapper_coverage": mapper_coverage,
        "counts": counts,
        "gt_frame_distribution": gt_frame_distribution,
        "gt_child_distribution": gt_child_distribution,
    }


def _rmse(values: Sequence[float]) -> float | None:
    if not values:
        return None
    array = np.asarray(values, dtype=np.float64)
    return float(math.sqrt(float(np.mean(array * array))))


def validate_gt_twist_frame(samples: Sequence[GtSample]) -> dict[str, Any]:
    body_errors: list[float] = []
    world_errors: list[float] = []
    angular_errors: list[float] = []
    spans: list[float] = []
    for index in range(1, len(samples) - 1):
        previous = samples[index - 1]
        current = samples[index]
        following = samples[index + 1]
        dt = following.sample_time_s - previous.sample_time_s
        if dt <= 0.0:
            continue
        spans.append(dt)
        fd_velocity = (
            np.asarray(following.position_ned_m, dtype=np.float64)
            - np.asarray(previous.position_ned_m, dtype=np.float64)
        ) / dt
        body_errors.append(
            float(np.linalg.norm(np.asarray(current.body_velocity_ned_mps[:2]) - fd_velocity[:2]))
        )
        world_errors.append(
            float(np.linalg.norm(np.asarray(current.world_hyp_velocity_ned_mps[:2]) - fd_velocity[:2]))
        )
        try:
            rotation_previous = quaternion_to_rotation_matrix(previous.orientation_ned_frd_wxyz)
            rotation_following = quaternion_to_rotation_matrix(following.orientation_ned_frd_wxyz)
            omega_fd_body = so3_log(rotation_previous.T @ rotation_following) / dt
            angular_errors.append(
                float(
                    np.linalg.norm(
                        np.asarray(current.angular_velocity_body_frd_radps, dtype=np.float64)
                        - omega_fd_body
                    )
                )
            )
        except ValueError:
            continue
    body_rmse = _rmse(body_errors)
    world_rmse = _rmse(world_errors)
    angular_rmse = _rmse(angular_errors)
    ratio = body_rmse / world_rmse if body_rmse is not None and world_rmse not in (None, 0.0) else None
    passed = (
        body_rmse is not None
        and world_rmse is not None
        and angular_rmse is not None
        and body_rmse <= PHYSICAL_FRAME_LINEAR_RMSE_GATE_MPS
        and ratio is not None
        and ratio <= PHYSICAL_FRAME_LINEAR_RATIO_GATE
        and angular_rmse <= PHYSICAL_FRAME_ANGULAR_RMSE_GATE_RADPS
    )
    return {
        "body_hypothesis_horizontal_error_mps": baseline.numeric_summary(body_errors),
        "world_hypothesis_horizontal_error_mps": baseline.numeric_summary(world_errors),
        "body_vs_world_rmse_ratio": ratio,
        "angular_body_error_radps": baseline.numeric_summary(angular_errors),
        "central_difference_span_s": baseline.numeric_summary(spans),
        "passed": passed,
    }


def _interpolate_gt(samples: Sequence[GtSample], time_s: float) -> GtSample | None:
    if not samples or time_s < samples[0].sample_time_s or time_s > samples[-1].sample_time_s:
        return None
    times = [item.sample_time_s for item in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].sample_time_s - time_s) <= TIME_TOLERANCE_S:
        return samples[upper]
    if upper <= 0 or upper >= len(samples):
        return None
    first = samples[upper - 1]
    second = samples[upper]
    span = second.sample_time_s - first.sample_time_s
    if span <= 0.0:
        return None
    ratio = (time_s - first.sample_time_s) / span

    def lerp(first_values: Sequence[float], second_values: Sequence[float]) -> Vector3:
        return tuple(
            float(a) + ratio * (float(b) - float(a)) for a, b in zip(first_values, second_values)
        )  # type: ignore[return-value]

    orientation = quaternion_slerp(
        first.orientation_ned_frd_wxyz, second.orientation_ned_frd_wxyz, ratio
    )
    return GtSample(
        time_s,
        lerp(first.position_ned_m, second.position_ned_m),
        orientation,
        lerp(first.body_velocity_ned_mps, second.body_velocity_ned_mps),
        lerp(first.world_hyp_velocity_ned_mps, second.world_hyp_velocity_ned_mps),
        lerp(first.angular_velocity_body_frd_radps, second.angular_velocity_body_frd_radps),
    )


def _camera_velocity_from_gt(sample: GtSample, camera_translation_frd_m: Sequence[float]) -> np.ndarray:
    rotation_ned_body = quaternion_to_rotation_matrix(sample.orientation_ned_frd_wxyz)
    omega_body = np.asarray(sample.angular_velocity_body_frd_radps, dtype=np.float64)
    return np.asarray(sample.body_velocity_ned_mps, dtype=np.float64) + rotation_ned_body @ np.cross(
        omega_body, np.asarray(camera_translation_frd_m, dtype=np.float64)
    )


def _camera_velocity_from_vlp_and_odom(
    vlp: VlpSample,
    odom: instant.MotionSample,
    camera_translation_frd_m: Sequence[float],
) -> np.ndarray:
    return np.asarray(vlp.velocity_ned_mps, dtype=np.float64) + np.asarray(
        odom.rotation_ned_body, dtype=np.float64
    ) @ np.cross(
        np.asarray(odom.angular_velocity_body_frd_radps, dtype=np.float64),
        np.asarray(camera_translation_frd_m, dtype=np.float64),
    )


def _score_points(
    points: Sequence[SourcePoint],
    gt: Sequence[GtSample],
    camera_translation_frd_m: Sequence[float],
    baseline_count: int,
) -> dict[str, Any]:
    errors: list[float] = []
    body_errors: list[float] = []
    for point in points:
        physical = _interpolate_gt(gt, point.sample_time_s)
        if physical is None:
            continue
        physical_camera = _camera_velocity_from_gt(physical, camera_translation_frd_m)
        errors.append(
            float(
                np.linalg.norm(
                    np.asarray(point.camera_velocity_ned_mps[:2], dtype=np.float64)
                    - physical_camera[:2]
                )
            )
        )
        body_errors.append(
            float(
                np.linalg.norm(
                    np.asarray(point.body_velocity_ned_mps[:2], dtype=np.float64)
                    - np.asarray(physical.body_velocity_ned_mps[:2], dtype=np.float64)
                )
            )
        )
    rmse = _rmse(errors)
    p95 = baseline.percentile(errors, 0.95) if errors else None
    lag_scores: dict[str, float | None] = {}
    best_lag: float | None = None
    best_lag_rmse: float | None = None
    for lag in baseline.LAG_GRID_S:
        lag_errors: list[float] = []
        for point in points:
            physical = _interpolate_gt(gt, point.sample_time_s + lag)
            if physical is None:
                continue
            physical_camera = _camera_velocity_from_gt(physical, camera_translation_frd_m)
            lag_errors.append(
                float(
                    np.linalg.norm(
                        np.asarray(point.camera_velocity_ned_mps[:2], dtype=np.float64)
                        - physical_camera[:2]
                    )
                )
            )
        lag_rmse = _rmse(lag_errors)
        lag_scores[f"{lag:+.2f}"] = lag_rmse
        if lag_rmse is not None and (best_lag_rmse is None or lag_rmse < best_lag_rmse):
            best_lag = lag
            best_lag_rmse = lag_rmse
    blocks: list[dict[str, Any]] = []
    if len(errors) >= baseline.CHRONOLOGICAL_BLOCK_COUNT:
        for block_index, indices in enumerate(
            np.array_split(np.arange(len(errors)), baseline.CHRONOLOGICAL_BLOCK_COUNT)
        ):
            values = [errors[int(index)] for index in indices]
            blocks.append(
                {
                    "block": block_index,
                    "count": len(values),
                    "rmse_mps": _rmse(values),
                    "p95_mps": baseline.percentile(values, 0.95) if values else None,
                }
            )
    worst = max(
        (float(item["rmse_mps"]) for item in blocks if item["rmse_mps"] is not None),
        default=None,
    )
    return {
        "candidate_count": len(points),
        "coverage_ratio": len(points) / baseline_count if baseline_count else 0.0,
        "camera_horizontal_error_mps": baseline.numeric_summary(errors),
        "camera_horizontal_rmse_mps": rmse,
        "camera_horizontal_p95_mps": p95,
        "body_horizontal_error_mps": baseline.numeric_summary(body_errors),
        "body_horizontal_rmse_mps": _rmse(body_errors),
        "source_age_s": baseline.numeric_summary([item.source_age_s for item in points]),
        "lag_rmse_mps": lag_scores,
        "best_lag_s": best_lag,
        "best_lag_rmse_mps": best_lag_rmse,
        "chronological_blocks": blocks,
        "worst_block_rmse_mps": worst,
    }


def _period_summary(times: Sequence[float]) -> dict[str, Any]:
    ordered = sorted(float(value) for value in times)
    periods = [second - first for first, second in zip(ordered, ordered[1:]) if second > first]
    summary = baseline.numeric_summary(periods)
    median = summary.get("p50")
    summary["approx_rate_hz"] = 1.0 / float(median) if median not in (None, 0.0) else None
    return summary


def evaluate(episode_root: Path, gt_topic: str = GT_TOPIC) -> dict[str, Any]:
    runtime = oracle.generate_oracle_origins(episode_root)
    origins: list[oracle.OracleOrigin] = runtime["origins"]
    motion_support = instant.load_motion_release_support(episode_root)
    odom_samples: list[instant.MotionSample] = motion_support["samples"]
    image_receipts: dict[int, int] = motion_support["image_receipts"]
    audit = load_gt_vlp_mapper_support(episode_root, gt_topic)
    gt: list[GtSample] = audit["gt"]
    vlp_samples: list[VlpSample] = audit["vlp"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    frame_validation = validate_gt_twist_frame(gt)
    physical_origin_count = sum(1 for origin in origins if _interpolate_gt(gt, origin.current_time_s) is not None)
    physical_coverage = physical_origin_count / len(origins) if origins else 0.0
    physical_ok = physical_oracle_gate(frame_validation, physical_coverage)
    if not physical_ok:
        mapper_offsets = [item.filtered_offset_s for item in audit["mapper_states"]]
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "held_out_accessed": False,
            "runtime_source_accuracy_scored": False,
            "runtime_source_accuracy_stop_reason": "physical oracle validation failed",
            "frozen_gates": {
                "physical_frame_linear_rmse_gate_mps": PHYSICAL_FRAME_LINEAR_RMSE_GATE_MPS,
                "physical_frame_linear_ratio_gate": PHYSICAL_FRAME_LINEAR_RATIO_GATE,
                "physical_frame_angular_rmse_gate_radps": PHYSICAL_FRAME_ANGULAR_RMSE_GATE_RADPS,
                "physical_coverage_gate": PHYSICAL_COVERAGE_GATE,
                "runtime_coverage_gate": RUNTIME_COVERAGE_GATE,
                "vlp_mapper_coverage_gate": VLP_MAPPER_COVERAGE_GATE,
                "material_ratio_gate": MATERIAL_RATIO_GATE,
                "material_decrease_gate_mps": MATERIAL_DECREASE_GATE_MPS,
            },
            "runtime_origin_count": len(origins),
            "physical_origin_count": physical_origin_count,
            "physical_coverage": physical_coverage,
            "physical_frame_validation": frame_validation,
            "gt_provenance": {
                "topic": gt_topic,
                "counts": audit["counts"],
                "frame_distribution": audit["gt_frame_distribution"],
                "child_frame_distribution": audit["gt_child_distribution"],
                "sample_period_s": _period_summary([item.sample_time_s for item in gt]),
            },
            "mapper_provenance": {
                "coverage": audit["mapper_coverage"],
                "filtered_offset_s": baseline.numeric_summary(mapper_offsets),
            },
            "vehicle_odometry": {
                "score": None,
                "source_period_s": _period_summary([item.sample_time_s for item in odom_samples]),
            },
            "vehicle_local_position": {
                "score": None,
                "source_period_s": _period_summary([item.sample_time_s for item in vlp_samples]),
                "mapper_coverage": audit["mapper_coverage"],
                "material_improvement_vs_vehicle_odometry": None,
            },
            "conclusion": PHYSICAL_ORACLE_INSUFFICIENT,
        }

    odom_points: list[SourcePoint] = []
    vlp_points: list[SourcePoint] = []
    missing_receipt = 0
    missing_odom = 0
    missing_vlp = 0
    for origin in origins:
        receipt = image_receipts.get(instant._time_key(origin.current_time_s))
        if receipt is None:
            missing_receipt += 1
            continue
        odom, diagnostics = instant.select_latest_causal_motion_sample(
            odom_samples, origin.current_time_s, receipt
        )
        if odom is None:
            missing_odom += 1
            continue
        odom_twist = instant.camera_twist_from_motion(odom, camera_translation, rotation_body_camera)
        odom_points.append(
            SourcePoint(
                origin.current_time_s,
                tuple(float(value) for value in odom_twist.camera_velocity_ned_mps),  # type: ignore[arg-type]
                odom.velocity_ned_mps,
                float(diagnostics["selected_age_s"]),
            )
        )
        vlp = select_latest_vlp(vlp_samples, origin.current_time_s, receipt)
        if vlp is None:
            missing_vlp += 1
            continue
        vlp_camera = _camera_velocity_from_vlp_and_odom(vlp, odom, camera_translation)
        vlp_points.append(
            SourcePoint(
                origin.current_time_s,
                tuple(float(value) for value in vlp_camera),  # type: ignore[arg-type]
                vlp.velocity_ned_mps,
                origin.current_time_s - vlp.sample_time_s,
            )
        )

    odom_score = _score_points(odom_points, gt, camera_translation, len(origins))
    vlp_score = _score_points(vlp_points, gt, camera_translation, len(origins))
    vlp_mapping_ok = float(audit["mapper_coverage"]) >= VLP_MAPPER_COVERAGE_GATE
    odom_runtime_ok = float(odom_score["coverage_ratio"]) >= RUNTIME_COVERAGE_GATE
    vlp_runtime_ok = float(vlp_score["coverage_ratio"]) >= RUNTIME_COVERAGE_GATE and vlp_mapping_ok
    vlp_material = material_improvement(
        vlp_score.get("camera_horizontal_rmse_mps"), odom_score.get("camera_horizontal_rmse_mps")
    )
    if not physical_ok:
        conclusion = PHYSICAL_ORACLE_INSUFFICIENT
    elif not odom_runtime_ok:
        conclusion = RUNTIME_SOURCE_NOT_AVAILABLE
    elif vlp_runtime_ok and vlp_material:
        conclusion = VLP_MATERIAL_IMPROVEMENT
    else:
        conclusion = RECORDED_SOURCES_LIMITED

    mapper_offsets = [item.filtered_offset_s for item in audit["mapper_states"]]
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "frozen_gates": {
            "physical_frame_linear_rmse_gate_mps": PHYSICAL_FRAME_LINEAR_RMSE_GATE_MPS,
            "physical_frame_linear_ratio_gate": PHYSICAL_FRAME_LINEAR_RATIO_GATE,
            "physical_frame_angular_rmse_gate_radps": PHYSICAL_FRAME_ANGULAR_RMSE_GATE_RADPS,
            "physical_coverage_gate": PHYSICAL_COVERAGE_GATE,
            "runtime_coverage_gate": RUNTIME_COVERAGE_GATE,
            "vlp_mapper_coverage_gate": VLP_MAPPER_COVERAGE_GATE,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": MATERIAL_DECREASE_GATE_MPS,
        },
        "runtime_origin_count": len(origins),
        "physical_origin_count": physical_origin_count,
        "physical_coverage": physical_coverage,
        "physical_frame_validation": frame_validation,
        "gt_provenance": {
            "topic": gt_topic,
            "counts": audit["counts"],
            "frame_distribution": audit["gt_frame_distribution"],
            "child_frame_distribution": audit["gt_child_distribution"],
            "sample_period_s": _period_summary([item.sample_time_s for item in gt]),
        },
        "mapper_provenance": {
            "coverage": audit["mapper_coverage"],
            "filtered_offset_s": baseline.numeric_summary(mapper_offsets),
        },
        "vehicle_odometry": {
            "score": odom_score,
            "source_period_s": _period_summary([item.sample_time_s for item in odom_samples]),
        },
        "vehicle_local_position": {
            "score": vlp_score,
            "source_period_s": _period_summary([item.sample_time_s for item in vlp_samples]),
            "mapper_coverage": audit["mapper_coverage"],
            "material_improvement_vs_vehicle_odometry": vlp_material,
        },
        "failure_counts": {
            "missing_image_receipt": missing_receipt,
            "missing_vehicle_odometry": missing_odom,
            "missing_vehicle_local_position": missing_vlp,
        },
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Audit causal current-image camera linear velocity sources.")
    parser.add_argument("episode", type=Path)
    parser.add_argument(
        "--gt-topic",
        default=GT_TOPIC,
        help="Ground-Truth odometry topic used only for offline physical scoring",
    )
    args = parser.parse_args()
    result = evaluate(args.episode, gt_topic=args.gt_topic)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
