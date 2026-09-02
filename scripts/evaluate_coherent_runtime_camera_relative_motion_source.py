#!/usr/bin/env python3
"""Qualify coherent VehicleOdometry v+omega camera relative motion for tracked Board velocity."""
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
import evaluate_tracked_board_optical_flow_deck_velocity as baseline
from diagnose_vehicle_odometry_translational_motion_source_consistency import _parse_timing_mapping
from evaluate_deck_motion_shadow import resolve_bag_uri, stamp_seconds
from evaluate_joint_image_space_planar_board_pose_twist import so3_exp
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC, VEHICLE_ODOMETRY_TOPIC

MAX_SUPPORT_GAP_S = 0.024
TIME_TOLERANCE_S = 1.0e-12
VALUE_TOLERANCE = 1.0e-9
CAMERA_COVERAGE_GATE = 0.99
CAMERA_RMSE_GATE_MPS = 0.08
CAMERA_P95_GATE_MPS = 0.14
CAMERA_RATIO_GATE = 0.70
ANCHOR_POSITION_TOLERANCE_M = 1.0e-12
ANCHOR_ROTATION_TOLERANCE_RAD = 1.0e-12

DESIGN_SUPPORTED = "COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_SUPPORTED_FOR_HELDOUT"
DESIGN_NOT_SUPPORTED = "COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED"
PROVENANCE_MISMATCH = "COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_PROVENANCE_MISMATCH"

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class MotionSample:
    sample_time_s: float
    sample_timestamp_us: int
    effective_release_ns: int
    velocity_ned_mps: Vector3
    angular_velocity_body_frd_radps: Vector3
    reset_counter: int
    quality: int


@dataclass(frozen=True)
class BodyPose:
    position_ned: np.ndarray
    rotation_ned_body: np.ndarray


@dataclass(frozen=True)
class _RawMotion:
    sample_timestamp_us: int
    receipt_ns: int
    pose_frame: int
    velocity_frame: int
    velocity_ned_mps: Vector3
    angular_velocity_body_frd_radps: Vector3
    reset_counter: int
    quality: int


def _finite3(values: Sequence[float]) -> bool:
    return len(values) == 3 and all(math.isfinite(float(value)) for value in values)


def _rotation_error(first: np.ndarray, second: np.ndarray) -> float:
    delta = np.asarray(first, dtype=np.float64).reshape(3, 3).T @ np.asarray(second, dtype=np.float64).reshape(3, 3)
    cosine = min(1.0, max(-1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.acos(cosine)


def _time_key(time_s: float) -> int:
    return int(round(float(time_s) * 1.0e9))


def causal_motion_samples(
    samples: Sequence[MotionSample], current_time_s: float, current_release_ns: int
) -> tuple[list[MotionSample], dict[str, int]]:
    selected: list[MotionSample] = []
    future_receipt = 0
    future_sample = 0
    for sample in samples:
        if sample.effective_release_ns > current_release_ns:
            future_receipt += 1
            continue
        if sample.sample_time_s > current_time_s + TIME_TOLERANCE_S:
            future_sample += 1
            continue
        selected.append(sample)
    return selected, {
        "future_receipt_rejected_count": future_receipt,
        "future_sample_time_rejected_count": future_sample,
    }


def _interpolate_between(first: MotionSample, second: MotionSample, time_s: float) -> MotionSample | None:
    if first.reset_counter != second.reset_counter:
        return None
    span = second.sample_time_s - first.sample_time_s
    if span <= 0.0 or time_s < first.sample_time_s - TIME_TOLERANCE_S or time_s > second.sample_time_s + TIME_TOLERANCE_S:
        return None
    ratio = (time_s - first.sample_time_s) / span
    velocity = tuple(
        first.velocity_ned_mps[index] + ratio * (second.velocity_ned_mps[index] - first.velocity_ned_mps[index])
        for index in range(3)
    )
    angular = tuple(
        first.angular_velocity_body_frd_radps[index]
        + ratio * (second.angular_velocity_body_frd_radps[index] - first.angular_velocity_body_frd_radps[index])
        for index in range(3)
    )
    return MotionSample(
        time_s,
        first.sample_timestamp_us,
        max(first.effective_release_ns, second.effective_release_ns),
        velocity,  # type: ignore[arg-type]
        angular,  # type: ignore[arg-type]
        first.reset_counter,
        min(first.quality, second.quality),
    )


def _integration_knots(
    selected: Sequence[MotionSample], start_s: float, end_s: float
) -> tuple[list[MotionSample] | None, str | None]:
    ordered = sorted(selected, key=lambda item: (item.sample_time_s, item.sample_timestamp_us))
    if not ordered or end_s <= start_s:
        return None, "boundary_support"
    times = [item.sample_time_s for item in ordered]
    prior_index = bisect.bisect_right(times, start_s + TIME_TOLERANCE_S) - 1
    if prior_index < 0:
        return None, "boundary_support"
    prior = ordered[prior_index]
    inside = [item for item in ordered if start_s + TIME_TOLERANCE_S < item.sample_time_s <= end_s + TIME_TOLERANCE_S]
    support = [prior] + inside
    reset = support[0].reset_counter
    if any(item.reset_counter != reset for item in support):
        return None, "reset_cross"

    actual_times = [item.sample_time_s for item in support]
    for first, second in zip(actual_times, actual_times[1:]):
        if second - first > MAX_SUPPORT_GAP_S + TIME_TOLERANCE_S:
            return None, "support_gap"
    if end_s - actual_times[-1] > MAX_SUPPORT_GAP_S + TIME_TOLERANCE_S:
        return None, "support_gap"

    if abs(prior.sample_time_s - start_s) <= TIME_TOLERANCE_S:
        start = MotionSample(start_s, prior.sample_timestamp_us, prior.effective_release_ns, prior.velocity_ned_mps,
                             prior.angular_velocity_body_frd_radps, prior.reset_counter, prior.quality)
    elif inside:
        if inside[0].sample_time_s - prior.sample_time_s > MAX_SUPPORT_GAP_S + TIME_TOLERANCE_S:
            return None, "support_gap"
        start = _interpolate_between(prior, inside[0], start_s)
        if start is None:
            return None, "boundary_support"
    else:
        start = MotionSample(start_s, prior.sample_timestamp_us, prior.effective_release_ns, prior.velocity_ned_mps,
                             prior.angular_velocity_body_frd_radps, prior.reset_counter, prior.quality)

    knots: list[MotionSample] = [start]
    knots.extend(item for item in inside if item.sample_time_s < end_s - TIME_TOLERANCE_S)
    exact_end = next((item for item in reversed(inside) if abs(item.sample_time_s - end_s) <= TIME_TOLERANCE_S), None)
    if exact_end is not None:
        end = MotionSample(end_s, exact_end.sample_timestamp_us, exact_end.effective_release_ns, exact_end.velocity_ned_mps,
                           exact_end.angular_velocity_body_frd_radps, exact_end.reset_counter, exact_end.quality)
    else:
        latest = inside[-1] if inside else prior
        end = MotionSample(end_s, latest.sample_timestamp_us, latest.effective_release_ns, latest.velocity_ned_mps,
                           latest.angular_velocity_body_frd_radps, latest.reset_counter, latest.quality)
    if end.reset_counter != reset:
        return None, "reset_cross"
    knots.append(end)
    if any(second.sample_time_s - first.sample_time_s <= 0.0 for first, second in zip(knots, knots[1:])):
        return None, "integration"
    return knots, None


def integrate_body_interval_with_reason(
    samples: Sequence[MotionSample],
    start_s: float,
    end_s: float,
    current_release_ns: int,
    current_position_ned: Sequence[float],
    current_rotation_ned_body: np.ndarray,
) -> tuple[BodyPose | None, str | None, dict[str, int]]:
    selected, causal_diagnostics = causal_motion_samples(samples, end_s, current_release_ns)
    knots, reason = _integration_knots(selected, start_s, end_s)
    if knots is None:
        return None, reason, causal_diagnostics

    displacement = np.zeros(3, dtype=np.float64)
    for first, second in zip(knots, knots[1:]):
        dt = second.sample_time_s - first.sample_time_s
        displacement += 0.5 * (
            np.asarray(first.velocity_ned_mps, dtype=np.float64)
            + np.asarray(second.velocity_ned_mps, dtype=np.float64)
        ) * dt

    rotation = np.asarray(current_rotation_ned_body, dtype=np.float64).reshape(3, 3).copy()
    for first, second in reversed(list(zip(knots, knots[1:]))):
        dt = second.sample_time_s - first.sample_time_s
        omega_mid = 0.5 * (
            np.asarray(first.angular_velocity_body_frd_radps, dtype=np.float64)
            + np.asarray(second.angular_velocity_body_frd_radps, dtype=np.float64)
        )
        rotation = rotation @ so3_exp(-omega_mid * dt)
        if not np.all(np.isfinite(rotation)):
            return None, "integration", causal_diagnostics

    position = np.asarray(current_position_ned, dtype=np.float64).reshape(3) - displacement
    if not np.all(np.isfinite(position)):
        return None, "integration", causal_diagnostics
    return BodyPose(position, rotation), None, causal_diagnostics


def integrate_body_interval(
    samples: Sequence[MotionSample],
    start_s: float,
    end_s: float,
    current_release_ns: int,
    current_position_ned: Sequence[float],
    current_rotation_ned_body: np.ndarray,
) -> BodyPose | None:
    return integrate_body_interval_with_reason(
        samples, start_s, end_s, current_release_ns, current_position_ned, current_rotation_ned_body
    )[0]


def compose_camera_pose_from_body(
    body_pose: BodyPose,
    camera_translation_frd_m: Sequence[float],
    rotation_body_camera: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    rotation_body_camera = np.asarray(rotation_body_camera, dtype=np.float64).reshape(3, 3)
    rotation_ned_camera = body_pose.rotation_ned_body @ rotation_body_camera
    position_ned_camera = body_pose.position_ned + body_pose.rotation_ned_body @ np.asarray(
        camera_translation_frd_m, dtype=np.float64
    ).reshape(3)
    return position_ned_camera, rotation_ned_camera


def camera_motion_gates(
    *,
    coverage: float,
    future_receipt_usage: int,
    future_sample_usage: int,
    rmse_mps: float | None,
    p95_mps: float | None,
    ratio: float | None,
) -> dict[str, bool]:
    return {
        "coverage": math.isfinite(coverage) and coverage >= CAMERA_COVERAGE_GATE,
        "future_receipt_usage": future_receipt_usage == 0,
        "future_sample_usage": future_sample_usage == 0,
        "rmse": rmse_mps is not None and rmse_mps <= CAMERA_RMSE_GATE_MPS,
        "p95": p95_mps is not None and p95_mps <= CAMERA_P95_GATE_MPS,
        "ratio": ratio is not None and ratio <= CAMERA_RATIO_GATE,
    }


def _deduplicate_motion_samples(samples: Sequence[MotionSample]) -> list[MotionSample]:
    ordered = sorted(samples, key=lambda item: (item.sample_time_s, item.sample_timestamp_us, item.effective_release_ns))
    result: list[MotionSample] = []
    for item in ordered:
        if not result or abs(item.sample_time_s - result[-1].sample_time_s) > TIME_TOLERANCE_S:
            result.append(item)
            continue
        previous = result[-1]
        if (
            previous.reset_counter != item.reset_counter
            or any(abs(a - b) > VALUE_TOLERANCE for a, b in zip(previous.velocity_ned_mps, item.velocity_ned_mps))
            or any(abs(a - b) > VALUE_TOLERANCE for a, b in zip(previous.angular_velocity_body_frd_radps, item.angular_velocity_body_frd_radps))
        ):
            raise RuntimeError("conflicting duplicate coherent VehicleOdometry motion sample")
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
        raise RuntimeError("bag is missing coherent camera-motion source topics: " + ", ".join(sorted(missing)))
    types = {topic: get_message(topic_types[topic]) for topic in required}
    odom_type = types[VEHICLE_ODOMETRY_TOPIC]
    pose_frame_ned = int(getattr(odom_type, "POSE_FRAME_NED"))
    velocity_frame_ned = int(getattr(odom_type, "VELOCITY_FRAME_NED"))

    raw: list[_RawMotion] = []
    timing: dict[int, tuple[float, int]] = {}
    image_receipts: dict[int, int] = {}
    counts = {
        "raw_vehicle_odometry_count": 0,
        "timing_record_count": 0,
        "history_inserted_timing_count": 0,
        "raw_image_count": 0,
        "missing_timing_map_count": 0,
        "invalid_pose_frame_count": 0,
        "invalid_velocity_frame_count": 0,
        "nonfinite_velocity_count": 0,
        "nonfinite_angular_rate_count": 0,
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
            sample_timestamp_us, sample_time_s, history_inserted = _parse_timing_mapping(message.data)
            if not history_inserted:
                continue
            counts["history_inserted_timing_count"] += 1
            previous = timing.get(sample_timestamp_us)
            if previous is not None and abs(previous[0] - sample_time_s) > 1.0e-9:
                raise RuntimeError("conflicting coherent motion timing mapping")
            if previous is None or int(receipt_ns) < previous[1]:
                timing[sample_timestamp_us] = (sample_time_s, int(receipt_ns))
            continue

        counts["raw_vehicle_odometry_count"] += 1
        sample_timestamp_us = int(message.timestamp_sample or message.timestamp)
        velocity = tuple(float(value) for value in message.velocity)
        angular = tuple(float(value) for value in message.angular_velocity)
        raw.append(
            _RawMotion(
                sample_timestamp_us,
                int(receipt_ns),
                int(message.pose_frame),
                int(message.velocity_frame),
                velocity,  # type: ignore[arg-type]
                angular,  # type: ignore[arg-type]
                int(message.reset_counter),
                int(message.quality),
            )
        )

    mapped: list[MotionSample] = []
    for item in raw:
        mapped_time = timing.get(item.sample_timestamp_us)
        if mapped_time is None:
            counts["missing_timing_map_count"] += 1
            continue
        if item.pose_frame != pose_frame_ned:
            counts["invalid_pose_frame_count"] += 1
            continue
        if item.velocity_frame != velocity_frame_ned:
            counts["invalid_velocity_frame_count"] += 1
            continue
        if not _finite3(item.velocity_ned_mps):
            counts["nonfinite_velocity_count"] += 1
            continue
        if not _finite3(item.angular_velocity_body_frd_radps):
            counts["nonfinite_angular_rate_count"] += 1
            continue
        mapped.append(
            MotionSample(
                mapped_time[0],
                item.sample_timestamp_us,
                max(item.receipt_ns, mapped_time[1]),
                item.velocity_ned_mps,
                item.angular_velocity_body_frd_radps,
                item.reset_counter,
                item.quality,
            )
        )
    samples = _deduplicate_motion_samples(mapped)
    counts["mapped_motion_sample_count"] = len(samples)
    return {"samples": samples, "image_receipts": image_receipts, "provenance": counts}


def _candidate_from_solve(
    origin: oracle.OracleOrigin,
    solve: baseline.TwistSolve,
    previous_camera_position: np.ndarray,
    previous_camera_rotation: np.ndarray,
) -> baseline.VelocityCandidate | None:
    residuals = baseline.exact_previous_pixel_residuals(
        origin.b0_current_points_ned,
        origin.b0_deck_origin_ned,
        previous_camera_position,
        previous_camera_rotation,
        [item.previous_pixel_px for item in origin.tracks],
        origin.previous_info,
        origin.current_time_s - origin.previous_time_s,
        solve,
    )
    if residuals is None:
        return None
    return baseline.VelocityCandidate(
        origin.measurement_time_s,
        origin.release_time_s,
        solve.linear_velocity_ned_mps,
        solve.angular_velocity_ned_radps,
        len(origin.tracks),
        len({item.marker_id for item in origin.tracks}),
        solve.matrix_rank,
        solve.scaled_condition_number,
        tuple(item.forward_backward_error_px for item in origin.tracks),
        residuals,
    )


def generate_coherent_source(episode_root: Path) -> dict[str, Any]:
    runtime = oracle.generate_oracle_origins(episode_root)
    origins: list[oracle.OracleOrigin] = runtime["origins"]
    support = load_motion_release_support(episode_root)
    samples: list[MotionSample] = support["samples"]
    receipts: dict[int, int] = support["image_receipts"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    candidates: list[baseline.VelocityCandidate] = []
    failure_counts = {
        "missing_image_receipt": 0,
        "boundary_support": 0,
        "reset_cross": 0,
        "support_gap": 0,
        "integration": 0,
        "anchor_mismatch": 0,
        "twist_solve": 0,
        "pixel_residual": 0,
    }
    future_receipt_rejected = 0
    future_sample_rejected = 0
    max_anchor_position_error = 0.0
    max_anchor_rotation_error = 0.0

    for origin in origins:
        receipt = receipts.get(_time_key(origin.current_time_s))
        if receipt is None:
            failure_counts["missing_image_receipt"] += 1
            continue
        current_rotation_body = origin.runtime_current_rotation_ned_camera @ rotation_body_camera.T
        current_body_position = origin.runtime_current_camera_position_ned - current_rotation_body @ camera_translation
        current_body = BodyPose(np.asarray(current_body_position), np.asarray(current_rotation_body))
        current_camera_position, current_camera_rotation = compose_camera_pose_from_body(
            current_body, camera_translation, rotation_body_camera
        )
        position_error = float(np.linalg.norm(current_camera_position - origin.runtime_current_camera_position_ned))
        rotation_error = _rotation_error(current_camera_rotation, origin.runtime_current_rotation_ned_camera)
        max_anchor_position_error = max(max_anchor_position_error, position_error)
        max_anchor_rotation_error = max(max_anchor_rotation_error, rotation_error)
        if position_error > ANCHOR_POSITION_TOLERANCE_M or rotation_error > ANCHOR_ROTATION_TOLERANCE_RAD:
            failure_counts["anchor_mismatch"] += 1
            continue

        previous_body, reason, causal = integrate_body_interval_with_reason(
            samples,
            origin.previous_time_s,
            origin.current_time_s,
            receipt,
            current_body.position_ned,
            current_body.rotation_ned_body,
        )
        future_receipt_rejected += causal["future_receipt_rejected_count"]
        future_sample_rejected += causal["future_sample_time_rejected_count"]
        if previous_body is None:
            failure_counts[reason or "integration"] = failure_counts.get(reason or "integration", 0) + 1
            continue
        previous_camera_position, previous_camera_rotation = compose_camera_pose_from_body(
            previous_body, camera_translation, rotation_body_camera
        )
        solve = baseline.estimate_twist_from_correspondences(
            origin.b0_current_points_ned,
            origin.b0_deck_origin_ned,
            previous_camera_position,
            previous_camera_rotation,
            origin.b0_previous_normalized,
            origin.current_time_s - origin.previous_time_s,
        )
        if solve is None:
            failure_counts["twist_solve"] += 1
            continue
        candidate = _candidate_from_solve(origin, solve, previous_camera_position, previous_camera_rotation)
        if candidate is None:
            failure_counts["pixel_residual"] += 1
            continue
        candidates.append(candidate)

    return {
        "episode": str(episode_root),
        "runtime": runtime,
        "eligible_origin_count": len(origins),
        "candidate_origin_count": len(candidates),
        "candidate_coverage": len(candidates) / len(origins) if origins else 0.0,
        "future_image_usage_count": 0,
        "future_odometry_usage_count": 0,
        "future_receipt_usage_count": 0,
        "future_sample_time_usage_count": 0,
        "future_receipt_rejected_reference_count": future_receipt_rejected,
        "future_sample_time_rejected_reference_count": future_sample_rejected,
        "failure_counts": failure_counts,
        "max_current_anchor_position_error_m": max_anchor_position_error,
        "max_current_anchor_rotation_error_rad": max_anchor_rotation_error,
        "motion_source_provenance": support["provenance"],
        "candidates": candidates,
    }


def _rmse(values: Sequence[float]) -> float | None:
    if not values:
        return None
    array = np.asarray(values, dtype=np.float64)
    return float(math.sqrt(float(np.mean(array * array))))


def camera_equivalent_score(
    coherent_candidates: Sequence[baseline.VelocityCandidate],
    b0_candidates: Sequence[oracle.BranchCandidate],
    c0_candidates: Sequence[oracle.BranchCandidate],
    baseline_count: int,
) -> dict[str, Any]:
    coherent = {_time_key(item.measurement_time_s): item for item in coherent_candidates}
    b0 = {_time_key(item.measurement_time_s): item for item in b0_candidates}
    c0 = {_time_key(item.measurement_time_s): item for item in c0_candidates}
    keys = sorted(set(coherent) & set(b0) & set(c0))
    errors: list[float] = []
    baseline_errors: list[float] = []
    for key in keys:
        candidate = np.asarray(coherent[key].velocity_ned_mps[:2], dtype=np.float64)
        b0_value = np.asarray(b0[key].velocity_ned_mps[:2], dtype=np.float64)
        c0_value = np.asarray(c0[key].velocity_ned_mps[:2], dtype=np.float64)
        errors.append(float(np.linalg.norm(candidate - c0_value)))
        baseline_errors.append(float(np.linalg.norm(b0_value - c0_value)))
    rmse = _rmse(errors)
    p95 = baseline.percentile(errors, 0.95) if errors else None
    baseline_rmse = _rmse(baseline_errors)
    ratio = rmse / baseline_rmse if rmse is not None and baseline_rmse not in (None, 0.0) else None
    return {
        "common_origin_count": len(keys),
        "coverage": len(keys) / baseline_count if baseline_count else 0.0,
        "camera_motion_error_mps": baseline.numeric_summary(errors),
        "camera_motion_rmse_mps": rmse,
        "camera_motion_p95_mps": p95,
        "b0_camera_motion_error_mps": baseline.numeric_summary(baseline_errors),
        "b0_camera_motion_rmse_mps": baseline_rmse,
        "rmse_ratio_vs_b0_camera_motion": ratio,
    }


def serializable_source(source: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in source.items() if key not in {"candidates", "runtime"}}


def evaluate_design(design_root: Path) -> dict[str, Any]:
    authoritative = baseline.generate_candidate_source(design_root)
    coherent = generate_coherent_source(design_root)
    replay = oracle.baseline_origin_replay_diagnostics(coherent["runtime"]["origins"], authoritative["candidates"])
    if not replay["passed"]:
        return {
            "passed": False,
            "conclusion": PROVENANCE_MISMATCH,
            "b0_replay": replay,
            "source": serializable_source(coherent),
            "ground_truth_accessed": False,
        }

    # Runtime candidate/provenance is complete above. Ground Truth/C0 is first accessed here.
    oracle_result = oracle.build_oracle_branches(design_root, coherent["runtime"])
    branches = oracle_result["branches"]
    camera_score = camera_equivalent_score(
        coherent["candidates"], branches["B0"], branches["C0"], len(branches["B0"])
    )
    camera_gates = camera_motion_gates(
        coverage=float(camera_score["coverage"]),
        future_receipt_usage=int(coherent["future_receipt_usage_count"]),
        future_sample_usage=int(coherent["future_sample_time_usage_count"]),
        rmse_mps=camera_score.get("camera_motion_rmse_mps"),
        p95_mps=camera_score.get("camera_motion_p95_mps"),
        ratio=camera_score.get("rmse_ratio_vs_b0_camera_motion"),
    )
    truth = oracle.load_deck_truth(design_root)
    deck_score = baseline.score_source(coherent, truth)
    passed = all(camera_gates.values()) and bool(deck_score.get("passed"))
    return {
        "passed": passed,
        "conclusion": DESIGN_SUPPORTED if passed else DESIGN_NOT_SUPPORTED,
        "ground_truth_accessed": True,
        "b0_replay": replay,
        "source": serializable_source(coherent),
        "oracle_failure_counts": oracle_result["failures"],
        "camera_motion_score": camera_score,
        "camera_motion_gates": camera_gates,
        "deck_velocity_score": deck_score,
    }


def evaluate(design_root: Path, held_out_root: Path | None = None) -> dict[str, Any]:
    design = evaluate_design(design_root)
    conclusion = str(design.get("conclusion", DESIGN_NOT_SUPPORTED))
    return {
        "schema_version": 1,
        "frozen_parameters": {
            "max_support_gap_s": MAX_SUPPORT_GAP_S,
            "camera_coverage_gate": CAMERA_COVERAGE_GATE,
            "camera_rmse_gate_mps": CAMERA_RMSE_GATE_MPS,
            "camera_p95_gate_mps": CAMERA_P95_GATE_MPS,
            "camera_ratio_gate": CAMERA_RATIO_GATE,
            "current_endpoint_anchor": "committed B0 runtime body/camera pose",
            "translation_integration": "causal piecewise-linear/trapezoidal with latest-prior final hold",
            "rotation_integration": "backward right-multiplicative SO(3) midpoint",
            "production_modified": False,
        },
        "design": design,
        "held_out_accessed_for_promotion": False,
        "held_out_access_blocked_by_stage": held_out_root is not None,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Qualify coherent runtime camera relative motion for tracked Board velocity.")
    parser.add_argument("design", type=Path)
    args = parser.parse_args()
    result = evaluate(args.design)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["conclusion"] == DESIGN_SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
