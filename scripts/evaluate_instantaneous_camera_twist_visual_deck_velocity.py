#!/usr/bin/env python3
"""Qualify adjacent-frame Board velocity with instantaneous runtime camera-twist compensation."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as oracle
import evaluate_tracked_board_optical_flow_deck_velocity as baseline
from diagnose_vehicle_odometry_translational_motion_source_consistency import _parse_timing_mapping
from evaluate_deck_motion_shadow import normalize_quaternion_or_none, resolve_bag_uri, stamp_seconds
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC, VEHICLE_ODOMETRY_TOPIC

MAX_MOTION_AGE_S = 0.024
TIME_TOLERANCE_S = 1.0e-12
VALUE_TOLERANCE = 1.0e-9
COVERAGE_GATE = 0.99
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
BEST_ABS_LAG_GATE_S = 0.05
PIXEL_P95_GATE_PX = 2.0
WORST_BLOCK_RMSE_GATE_MPS = 0.12
POSE_FRAME_NED = 1
VELOCITY_FRAME_NED = 1

DESIGN_SUPPORTED = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_SUPPORTED_FOR_HELDOUT"
DESIGN_NOT_SUPPORTED = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED"
PROVENANCE_MISMATCH = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_PROVENANCE_MISMATCH"

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class MotionSample:
    sample_time_s: float
    effective_release_ns: int
    rotation_ned_body: np.ndarray
    velocity_ned_mps: Vector3
    angular_velocity_body_frd_radps: Vector3
    pose_frame: int
    velocity_frame: int
    reset_counter: int
    quality: int


@dataclass(frozen=True)
class CameraTwist:
    rotation_ned_camera: np.ndarray
    camera_velocity_ned_mps: np.ndarray
    angular_velocity_camera_radps: np.ndarray


@dataclass(frozen=True)
class RelativeDeckTwist:
    relative_linear_velocity_camera_mps: np.ndarray
    angular_velocity_deck_camera_radps: np.ndarray
    matrix_rank: int
    scaled_condition_number: float


@dataclass(frozen=True)
class _RawMotion:
    sample_timestamp_us: int
    receipt_ns: int
    rotation_ned_body: np.ndarray | None
    velocity_ned_mps: Vector3
    angular_velocity_body_frd_radps: Vector3
    pose_frame: int
    velocity_frame: int
    reset_counter: int
    quality: int


def _time_key(time_s: float) -> int:
    return int(round(float(time_s) * 1.0e9))


def _finite3(values: Sequence[float]) -> bool:
    return len(values) == 3 and all(math.isfinite(float(value)) for value in values)


def _valid_rotation(rotation: np.ndarray) -> bool:
    value = np.asarray(rotation, dtype=np.float64)
    if value.shape != (3, 3) or not np.all(np.isfinite(value)):
        return False
    return float(np.linalg.norm(value.T @ value - np.eye(3))) <= 1.0e-6 and abs(float(np.linalg.det(value)) - 1.0) <= 1.0e-6


def normalized_projection(point: Sequence[float]) -> np.ndarray:
    return baseline.normalized_projection(point)


def projection_jacobian(point: Sequence[float]) -> np.ndarray:
    return baseline.projection_jacobian(point)


def select_latest_causal_motion_sample(
    samples: Sequence[MotionSample], current_time_s: float, current_release_ns: int
) -> tuple[MotionSample | None, dict[str, int | float | None]]:
    eligible: list[MotionSample] = []
    future_receipt = 0
    future_sample = 0
    invalid = 0
    for item in samples:
        if item.effective_release_ns > current_release_ns:
            future_receipt += 1
            continue
        if item.sample_time_s > current_time_s + TIME_TOLERANCE_S:
            future_sample += 1
            continue
        if (
            item.pose_frame != POSE_FRAME_NED
            or item.velocity_frame != VELOCITY_FRAME_NED
            or not _valid_rotation(item.rotation_ned_body)
            or not _finite3(item.velocity_ned_mps)
            or not _finite3(item.angular_velocity_body_frd_radps)
        ):
            invalid += 1
            continue
        eligible.append(item)
    if not eligible:
        return None, {
            "future_receipt_rejected_count": future_receipt,
            "future_sample_time_rejected_count": future_sample,
            "invalid_rejected_count": invalid,
            "selected_age_s": None,
        }
    selected = max(eligible, key=lambda item: (item.sample_time_s, -item.effective_release_ns))
    age = current_time_s - selected.sample_time_s
    if age < -TIME_TOLERANCE_S or age > MAX_MOTION_AGE_S + TIME_TOLERANCE_S:
        return None, {
            "future_receipt_rejected_count": future_receipt,
            "future_sample_time_rejected_count": future_sample,
            "invalid_rejected_count": invalid,
            "selected_age_s": age,
        }
    return selected, {
        "future_receipt_rejected_count": future_receipt,
        "future_sample_time_rejected_count": future_sample,
        "invalid_rejected_count": invalid,
        "selected_age_s": age,
    }


def camera_twist_from_motion(
    sample: MotionSample,
    camera_translation_frd_m: Sequence[float],
    rotation_body_camera: np.ndarray,
) -> CameraTwist:
    rotation_ned_body = np.asarray(sample.rotation_ned_body, dtype=np.float64).reshape(3, 3)
    rotation_body_camera = np.asarray(rotation_body_camera, dtype=np.float64).reshape(3, 3)
    rotation_ned_camera = rotation_ned_body @ rotation_body_camera
    omega_body = np.asarray(sample.angular_velocity_body_frd_radps, dtype=np.float64).reshape(3)
    translation_body_camera = np.asarray(camera_translation_frd_m, dtype=np.float64).reshape(3)
    velocity_body_origin_ned = np.asarray(sample.velocity_ned_mps, dtype=np.float64).reshape(3)
    camera_velocity_ned = velocity_body_origin_ned + rotation_ned_body @ np.cross(
        omega_body, translation_body_camera
    )
    omega_camera = rotation_body_camera.T @ omega_body
    if not all(np.all(np.isfinite(value)) for value in (rotation_ned_camera, camera_velocity_ned, omega_camera)):
        raise ValueError("nonfinite instantaneous camera twist")
    return CameraTwist(rotation_ned_camera, camera_velocity_ned, omega_camera)


def build_instantaneous_twist_system(
    current_points_camera: Sequence[np.ndarray],
    board_origin_camera: Sequence[float],
    previous_normalized_points: Sequence[np.ndarray],
    current_normalized_points: Sequence[np.ndarray],
    dt_s: float,
    camera_angular_velocity_camera: Sequence[float],
) -> tuple[np.ndarray, np.ndarray] | None:
    count = len(current_points_camera)
    if count < 3 or len(previous_normalized_points) != count or len(current_normalized_points) != count:
        return None
    if not baseline.valid_pair_dt(dt_s):
        return None
    origin = np.asarray(board_origin_camera, dtype=np.float64).reshape(3)
    omega_camera = np.asarray(camera_angular_velocity_camera, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(origin)) or not np.all(np.isfinite(omega_camera)):
        return None
    a_blocks: list[np.ndarray] = []
    b_blocks: list[np.ndarray] = []
    for point_raw, q_previous_raw, q_current_raw in zip(
        current_points_camera, previous_normalized_points, current_normalized_points
    ):
        point = np.asarray(point_raw, dtype=np.float64).reshape(3)
        q_previous = np.asarray(q_previous_raw, dtype=np.float64).reshape(2)
        q_current = np.asarray(q_current_raw, dtype=np.float64).reshape(2)
        if not np.all(np.isfinite(point)) or not np.all(np.isfinite(q_previous)) or not np.all(np.isfinite(q_current)):
            return None
        try:
            jacobian = projection_jacobian(point)
        except ValueError:
            return None
        lever = point - origin
        q_dot = (q_current - q_previous) / dt_s
        a_blocks.append(jacobian @ np.hstack((np.eye(3), -baseline.skew_matrix(lever))))
        b_blocks.append(q_dot + jacobian @ np.cross(omega_camera, point))
    matrix = np.vstack(a_blocks)
    vector = np.concatenate(b_blocks)
    if not np.all(np.isfinite(matrix)) or not np.all(np.isfinite(vector)):
        return None
    return matrix, vector


def solve_relative_deck_twist(matrix: np.ndarray, vector: np.ndarray) -> RelativeDeckTwist | None:
    matrix = np.asarray(matrix, dtype=np.float64)
    vector = np.asarray(vector, dtype=np.float64)
    rank = int(np.linalg.matrix_rank(matrix))
    if rank != 6:
        return None
    condition = baseline.scaled_condition_number(matrix)
    if not math.isfinite(condition) or condition > baseline.MAX_SCALED_CONDITION:
        return None
    try:
        state, _residuals, solved_rank, _singular = np.linalg.lstsq(matrix, vector, rcond=None)
    except np.linalg.LinAlgError:
        return None
    if int(solved_rank) != 6 or state.shape != (6,) or not np.all(np.isfinite(state)):
        return None
    return RelativeDeckTwist(state[:3], state[3:], rank, condition)


def recover_deck_velocity_ned(
    relative_linear_velocity_camera_mps: Sequence[float],
    rotation_ned_camera: np.ndarray,
    camera_velocity_ned_mps: Sequence[float],
) -> np.ndarray:
    value = np.asarray(camera_velocity_ned_mps, dtype=np.float64).reshape(3) + np.asarray(
        rotation_ned_camera, dtype=np.float64
    ).reshape(3, 3) @ np.asarray(relative_linear_velocity_camera_mps, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(value)):
        raise ValueError("nonfinite deck velocity")
    return value


def _deduplicate_motion_samples(samples: Sequence[MotionSample]) -> list[MotionSample]:
    ordered = sorted(samples, key=lambda item: (item.sample_time_s, item.effective_release_ns))
    result: list[MotionSample] = []
    for item in ordered:
        if not result or abs(item.sample_time_s - result[-1].sample_time_s) > TIME_TOLERANCE_S:
            result.append(item)
            continue
        previous = result[-1]
        if (
            previous.pose_frame != item.pose_frame
            or previous.velocity_frame != item.velocity_frame
            or previous.reset_counter != item.reset_counter
            or float(np.linalg.norm(previous.rotation_ned_body - item.rotation_ned_body)) > VALUE_TOLERANCE
            or any(abs(a - b) > VALUE_TOLERANCE for a, b in zip(previous.velocity_ned_mps, item.velocity_ned_mps))
            or any(abs(a - b) > VALUE_TOLERANCE for a, b in zip(previous.angular_velocity_body_frd_radps, item.angular_velocity_body_frd_radps))
        ):
            raise RuntimeError("conflicting duplicate instantaneous VehicleOdometry sample")
        if item.effective_release_ns < previous.effective_release_ns:
            result[-1] = item
    return result


def load_motion_release_support(episode_root: Path) -> dict[str, Any]:
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = baseline.load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {VEHICLE_ODOMETRY_TOPIC, ODOMETRY_TIMING_TOPIC, baseline.RAW_IMAGE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing instantaneous camera-twist source topics: " + ", ".join(sorted(missing)))
    types = {topic: get_message(topic_types[topic]) for topic in required}
    odom_type = types[VEHICLE_ODOMETRY_TOPIC]
    pose_frame_ned = int(getattr(odom_type, "POSE_FRAME_NED"))
    velocity_frame_ned = int(getattr(odom_type, "VELOCITY_FRAME_NED"))

    raw: list[tuple[int, int, np.ndarray | None, Vector3, Vector3, int, int, int, int]] = []
    timing: dict[int, tuple[float, int]] = {}
    image_receipts: dict[int, int] = {}
    counts = {
        "raw_vehicle_odometry_count": 0,
        "timing_record_count": 0,
        "history_inserted_timing_count": 0,
        "raw_image_count": 0,
        "missing_timing_map_count": 0,
        "invalid_quaternion_count": 0,
        "mapped_motion_sample_count": 0,
        "pose_frame_ned_constant": pose_frame_ned,
        "velocity_frame_ned_constant": velocity_frame_ned,
    }

    while reader.has_next():
        topic, serialized, receipt_ns = reader.read_next()
        if topic not in types:
            continue
        message = deserialize_message(serialized, types[topic])
        if topic == baseline.RAW_IMAGE_TOPIC:
            counts["raw_image_count"] += 1
            key = _time_key(stamp_seconds(message.header.stamp))
            previous = image_receipts.get(key)
            image_receipts[key] = int(receipt_ns) if previous is None else min(previous, int(receipt_ns))
            continue
        if topic == ODOMETRY_TIMING_TOPIC:
            counts["timing_record_count"] += 1
            timestamp_us, sample_time_s, inserted = _parse_timing_mapping(message.data)
            if not inserted:
                continue
            counts["history_inserted_timing_count"] += 1
            previous = timing.get(timestamp_us)
            if previous is not None and abs(previous[0] - sample_time_s) > 1.0e-9:
                raise RuntimeError("conflicting instantaneous motion timing mapping")
            if previous is None or int(receipt_ns) < previous[1]:
                timing[timestamp_us] = (sample_time_s, int(receipt_ns))
            continue

        counts["raw_vehicle_odometry_count"] += 1
        timestamp_us = int(message.timestamp_sample or message.timestamp)
        q = normalize_quaternion_or_none(tuple(float(value) for value in message.q))
        rotation = None if q is None else quaternion_to_rotation_matrix(q)
        if rotation is None:
            counts["invalid_quaternion_count"] += 1
        raw.append(
            (
                timestamp_us,
                int(receipt_ns),
                rotation,
                tuple(float(value) for value in message.velocity),
                tuple(float(value) for value in message.angular_velocity),
                int(message.pose_frame),
                int(message.velocity_frame),
                int(message.reset_counter),
                int(message.quality),
            )
        )

    samples: list[MotionSample] = []
    for timestamp_us, receipt_ns, rotation, velocity, angular, pose_frame, velocity_frame, reset, quality in raw:
        mapped = timing.get(timestamp_us)
        if mapped is None:
            counts["missing_timing_map_count"] += 1
            continue
        if rotation is None:
            continue
        samples.append(
            MotionSample(
                mapped[0],
                max(receipt_ns, mapped[1]),
                rotation,
                velocity,
                angular,
                pose_frame,
                velocity_frame,
                reset,
                quality,
            )
        )
    samples = _deduplicate_motion_samples(samples)
    counts["mapped_motion_sample_count"] = len(samples)
    return {"samples": samples, "image_receipts": image_receipts, "provenance": counts}


def _pixel_equivalent_residuals(
    origin: oracle.OracleOrigin,
    solve: RelativeDeckTwist,
    camera_twist: CameraTwist,
    current_normalized: Sequence[np.ndarray],
) -> tuple[float, ...] | None:
    dt_s = origin.current_time_s - origin.previous_time_s
    fx = float(origin.current_info.camera_matrix[0, 0])
    fy = float(origin.current_info.camera_matrix[1, 1])
    board_origin = origin.current_pose.tvec_camera_deck.reshape(3)
    residuals: list[float] = []
    for point_raw, previous_raw, current_raw in zip(
        origin.current_points_camera, origin.b0_previous_normalized, current_normalized
    ):
        point = np.asarray(point_raw, dtype=np.float64).reshape(3)
        previous = np.asarray(previous_raw, dtype=np.float64).reshape(2)
        current = np.asarray(current_raw, dtype=np.float64).reshape(2)
        lever = point - board_origin
        point_dot = (
            solve.relative_linear_velocity_camera_mps
            + np.cross(solve.angular_velocity_deck_camera_radps, lever)
            - np.cross(camera_twist.angular_velocity_camera_radps, point)
        )
        try:
            q_dot = projection_jacobian(point) @ point_dot
        except ValueError:
            return None
        predicted_previous = current - dt_s * q_dot
        delta = predicted_previous - previous
        residual = math.hypot(fx * float(delta[0]), fy * float(delta[1]))
        if not math.isfinite(residual):
            return None
        residuals.append(residual)
    return tuple(residuals)


def generate_candidate_source(episode_root: Path) -> dict[str, Any]:
    runtime = oracle.generate_oracle_origins(episode_root)
    origins: list[oracle.OracleOrigin] = runtime["origins"]
    support = load_motion_release_support(episode_root)
    samples: list[MotionSample] = support["samples"]
    receipts: dict[int, int] = support["image_receipts"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    candidates: list[baseline.VelocityCandidate] = []
    ages: list[float] = []
    future_receipt_rejected = 0
    future_sample_rejected = 0
    failure_counts = {
        "missing_image_receipt": 0,
        "motion_sample": 0,
        "camera_twist": 0,
        "twist_solve": 0,
        "pixel_residual": 0,
        "nonfinite_output": 0,
    }

    for origin in origins:
        receipt = receipts.get(_time_key(origin.current_time_s))
        if receipt is None:
            failure_counts["missing_image_receipt"] += 1
            continue
        motion, diagnostics = select_latest_causal_motion_sample(samples, origin.current_time_s, receipt)
        future_receipt_rejected += int(diagnostics["future_receipt_rejected_count"])
        future_sample_rejected += int(diagnostics["future_sample_time_rejected_count"])
        if motion is None:
            failure_counts["motion_sample"] += 1
            continue
        age = float(diagnostics["selected_age_s"])
        ages.append(age)
        try:
            camera_twist = camera_twist_from_motion(motion, camera_translation, rotation_body_camera)
        except ValueError:
            failure_counts["camera_twist"] += 1
            continue

        current_normalized = [normalized_projection(item) for item in origin.current_points_camera]
        system = build_instantaneous_twist_system(
            origin.current_points_camera,
            origin.current_pose.tvec_camera_deck.reshape(3),
            origin.b0_previous_normalized,
            current_normalized,
            origin.current_time_s - origin.previous_time_s,
            camera_twist.angular_velocity_camera_radps,
        )
        if system is None:
            failure_counts["twist_solve"] += 1
            continue
        solve = solve_relative_deck_twist(*system)
        if solve is None:
            failure_counts["twist_solve"] += 1
            continue
        try:
            deck_velocity = recover_deck_velocity_ned(
                solve.relative_linear_velocity_camera_mps,
                camera_twist.rotation_ned_camera,
                camera_twist.camera_velocity_ned_mps,
            )
        except ValueError:
            failure_counts["nonfinite_output"] += 1
            continue
        deck_omega_ned = camera_twist.rotation_ned_camera @ solve.angular_velocity_deck_camera_radps
        if not np.all(np.isfinite(deck_omega_ned)):
            failure_counts["nonfinite_output"] += 1
            continue
        residuals = _pixel_equivalent_residuals(origin, solve, camera_twist, current_normalized)
        if residuals is None:
            failure_counts["pixel_residual"] += 1
            continue
        candidates.append(
            baseline.VelocityCandidate(
                origin.current_time_s,
                origin.current_time_s,
                tuple(float(value) for value in deck_velocity),
                tuple(float(value) for value in deck_omega_ned),
                len(origin.tracks),
                len({item.marker_id for item in origin.tracks}),
                solve.matrix_rank,
                solve.scaled_condition_number,
                tuple(item.forward_backward_error_px for item in origin.tracks),
                residuals,
            )
        )

    return {
        "episode": str(episode_root),
        "eligible_origin_count": len(origins),
        "candidate_origin_count": len(candidates),
        "candidate_coverage": len(candidates) / len(origins) if origins else 0.0,
        "future_image_usage_count": 0,
        "future_odometry_usage_count": 0,
        "future_receipt_usage_count": 0,
        "future_sample_time_usage_count": 0,
        "future_receipt_rejected_reference_count": future_receipt_rejected,
        "future_sample_time_rejected_reference_count": future_sample_rejected,
        "motion_sample_age_s": baseline.numeric_summary(ages),
        "max_motion_sample_age_s": max(ages) if ages else None,
        "failure_counts": failure_counts,
        "motion_source_provenance": support["provenance"],
        "candidates": candidates,
    }


def design_gates(source: dict[str, Any], score: dict[str, Any]) -> dict[str, bool]:
    pixel_p95 = score.get("exact_pixel_residual_px", {}).get("p95")
    return {
        "coverage": float(source["candidate_coverage"]) >= COVERAGE_GATE,
        "future_receipt_usage": int(source["future_receipt_usage_count"]) == 0,
        "future_sample_time_usage": int(source["future_sample_time_usage_count"]) == 0,
        "motion_sample_age": source.get("max_motion_sample_age_s") is not None
        and float(source["max_motion_sample_age_s"]) <= MAX_MOTION_AGE_S + TIME_TOLERANCE_S,
        "horizontal_velocity_rmse": score.get("horizontal_velocity_rmse_mps") is not None
        and float(score["horizontal_velocity_rmse_mps"]) <= VELOCITY_RMSE_GATE_MPS,
        "horizontal_velocity_p95": score.get("horizontal_velocity_p95_mps") is not None
        and float(score["horizontal_velocity_p95_mps"]) <= VELOCITY_P95_GATE_MPS,
        "best_lag": score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"])) <= BEST_ABS_LAG_GATE_S,
        "pixel_residual_p95": pixel_p95 is not None and float(pixel_p95) <= PIXEL_P95_GATE_PX,
        "chronological_blocks": int(score.get("evaluable_block_count", 0)) == baseline.CHRONOLOGICAL_BLOCK_COUNT,
        "worst_block_rmse": score.get("worst_block_rmse_mps") is not None
        and float(score["worst_block_rmse_mps"]) <= WORST_BLOCK_RMSE_GATE_MPS,
    }


def serializable_source(source: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in source.items() if key != "candidates"}


def evaluate_design(design_root: Path) -> dict[str, Any]:
    source = generate_candidate_source(design_root)
    # Ground Truth is deliberately loaded only after the complete runtime candidate sequence is frozen.
    truth = baseline.load_deck_truth(design_root)
    score = baseline.score_source(source, truth)
    gates = design_gates(source, score)
    passed = all(gates.values())
    return {
        "passed": passed,
        "conclusion": DESIGN_SUPPORTED if passed else DESIGN_NOT_SUPPORTED,
        "ground_truth_accessed": True,
        "source": serializable_source(source),
        "score": score,
        "gates": gates,
    }


def evaluate(design_root: Path, held_out_root: Path | None = None) -> dict[str, Any]:
    design = evaluate_design(design_root)
    passed = bool(design.get("passed", False))
    conclusion = str(design.get("conclusion", DESIGN_NOT_SUPPORTED))
    return {
        "schema_version": 1,
        "frozen_parameters": {
            "max_motion_age_s": MAX_MOTION_AGE_S,
            "candidate_sample_time": "current image",
            "motion_selection": "latest-prior same VehicleOdometry record",
            "camera_twist": "same-record NED body velocity + body-FRD angular rate + frozen lever arm",
            "coverage_gate": COVERAGE_GATE,
            "velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "best_abs_lag_gate_s": BEST_ABS_LAG_GATE_S,
            "worst_block_rmse_gate_mps": WORST_BLOCK_RMSE_GATE_MPS,
            "production_modified": False,
        },
        "design": design,
        "held_out_accessed_for_promotion": False,
        "held_out_access_blocked_by_stage": held_out_root is not None and not passed,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Qualify instantaneous camera-twist compensated visual deck velocity.")
    parser.add_argument("design", type=Path)
    args = parser.parse_args()
    result = evaluate(args.design)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["conclusion"] == DESIGN_SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
