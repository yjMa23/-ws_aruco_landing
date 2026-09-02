#!/usr/bin/env python3
"""Qualify frame-pair interval-averaged camera-twist visual deck velocity."""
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
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import evaluate_tracked_board_optical_flow_deck_velocity as baseline
from evaluate_joint_image_space_planar_board_pose_twist import so3_exp
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

MAX_SUPPORT_GAP_S = 0.024
TIME_TOLERANCE_S = 1.0e-12
COVERAGE_GATE = 0.99
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
BEST_ABS_LAG_GATE_S = 0.05
PIXEL_P95_GATE_PX = 2.0
WORST_BLOCK_RMSE_GATE_MPS = 0.12

DESIGN_SUPPORTED = "FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_SUPPORTED_FOR_HELDOUT"
DESIGN_NOT_SUPPORTED = "FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED"

MotionSample = instant.MotionSample
CameraTwist = instant.CameraTwist
RelativeDeckTwist = instant.RelativeDeckTwist
normalized_projection = instant.normalized_projection
projection_jacobian = instant.projection_jacobian
build_instantaneous_twist_system = instant.build_instantaneous_twist_system
solve_relative_deck_twist = instant.solve_relative_deck_twist
recover_deck_velocity_ned = instant.recover_deck_velocity_ned


@dataclass(frozen=True)
class IntervalCameraTwist:
    camera_velocity_ned_mps: np.ndarray
    angular_velocity_ned_radps: np.ndarray


def _so3_log(rotation: np.ndarray) -> np.ndarray:
    value = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    cosine = min(1.0, max(-1.0, (float(np.trace(value)) - 1.0) * 0.5))
    theta = math.acos(cosine)
    if theta < 1.0e-10:
        return 0.5 * np.array(
            [value[2, 1] - value[1, 2], value[0, 2] - value[2, 0], value[1, 0] - value[0, 1]],
            dtype=np.float64,
        )
    scale = theta / (2.0 * math.sin(theta))
    return scale * np.array(
        [value[2, 1] - value[1, 2], value[0, 2] - value[2, 0], value[1, 0] - value[0, 1]],
        dtype=np.float64,
    )


def _interpolate_rotation(first: np.ndarray, second: np.ndarray, ratio: float) -> np.ndarray:
    first = np.asarray(first, dtype=np.float64).reshape(3, 3)
    second = np.asarray(second, dtype=np.float64).reshape(3, 3)
    return first @ so3_exp(float(ratio) * _so3_log(first.T @ second))


def interpolate_motion_sample(first: MotionSample, second: MotionSample, time_s: float) -> MotionSample | None:
    if (
        first.reset_counter != second.reset_counter
        or first.pose_frame != second.pose_frame
        or first.velocity_frame != second.velocity_frame
    ):
        return None
    span = second.sample_time_s - first.sample_time_s
    if span <= 0.0 or time_s < first.sample_time_s - TIME_TOLERANCE_S or time_s > second.sample_time_s + TIME_TOLERANCE_S:
        return None
    ratio = (time_s - first.sample_time_s) / span
    rotation = _interpolate_rotation(first.rotation_ned_body, second.rotation_ned_body, ratio)
    velocity = tuple(
        first.velocity_ned_mps[index]
        + ratio * (second.velocity_ned_mps[index] - first.velocity_ned_mps[index])
        for index in range(3)
    )
    angular = tuple(
        first.angular_velocity_body_frd_radps[index]
        + ratio * (second.angular_velocity_body_frd_radps[index] - first.angular_velocity_body_frd_radps[index])
        for index in range(3)
    )
    return MotionSample(
        float(time_s),
        max(first.effective_release_ns, second.effective_release_ns),
        rotation,
        velocity,  # type: ignore[arg-type]
        angular,  # type: ignore[arg-type]
        first.pose_frame,
        first.velocity_frame,
        first.reset_counter,
        min(first.quality, second.quality),
    )


def _valid_motion(item: MotionSample) -> bool:
    return (
        item.pose_frame == instant.POSE_FRAME_NED
        and item.velocity_frame == instant.VELOCITY_FRAME_NED
        and instant._valid_rotation(item.rotation_ned_body)
        and instant._finite3(item.velocity_ned_mps)
        and instant._finite3(item.angular_velocity_body_frd_radps)
    )


def build_interval_motion_knots(
    samples: Sequence[MotionSample], start_s: float, end_s: float, current_release_ns: int
) -> tuple[list[MotionSample] | None, dict[str, Any]]:
    diagnostics: dict[str, Any] = {
        "failure_reason": None,
        "future_receipt_rejected_count": 0,
        "future_sample_time_rejected_count": 0,
        "invalid_rejected_count": 0,
        "current_hold_age_s": None,
        "max_support_gap_s": None,
    }
    if end_s <= start_s or not baseline.valid_pair_dt(end_s - start_s):
        diagnostics["failure_reason"] = "interval_dt"
        return None, diagnostics

    eligible: list[MotionSample] = []
    for item in samples:
        if item.effective_release_ns > current_release_ns:
            diagnostics["future_receipt_rejected_count"] += 1
            continue
        if item.sample_time_s > end_s + TIME_TOLERANCE_S:
            diagnostics["future_sample_time_rejected_count"] += 1
            continue
        if not _valid_motion(item):
            diagnostics["invalid_rejected_count"] += 1
            continue
        eligible.append(item)
    eligible.sort(key=lambda item: (item.sample_time_s, item.effective_release_ns))
    if not eligible:
        diagnostics["failure_reason"] = "start_support"
        return None, diagnostics

    times = [item.sample_time_s for item in eligible]
    lower_index = bisect.bisect_right(times, start_s + TIME_TOLERANCE_S) - 1
    if lower_index < 0:
        diagnostics["failure_reason"] = "start_support"
        return None, diagnostics
    lower = eligible[lower_index]

    exact_start = abs(lower.sample_time_s - start_s) <= TIME_TOLERANCE_S
    if exact_start:
        start = MotionSample(
            start_s,
            lower.effective_release_ns,
            lower.rotation_ned_body.copy(),
            lower.velocity_ned_mps,
            lower.angular_velocity_body_frd_radps,
            lower.pose_frame,
            lower.velocity_frame,
            lower.reset_counter,
            lower.quality,
        )
    else:
        upper_index = lower_index + 1
        if upper_index >= len(eligible):
            diagnostics["failure_reason"] = "start_support"
            return None, diagnostics
        upper = eligible[upper_index]
        if upper.sample_time_s - lower.sample_time_s > MAX_SUPPORT_GAP_S + TIME_TOLERANCE_S:
            diagnostics["failure_reason"] = "support_gap"
            diagnostics["max_support_gap_s"] = upper.sample_time_s - lower.sample_time_s
            return None, diagnostics
        if lower.reset_counter != upper.reset_counter:
            diagnostics["failure_reason"] = "reset_cross"
            return None, diagnostics
        start = interpolate_motion_sample(lower, upper, start_s)
        if start is None:
            diagnostics["failure_reason"] = "start_support"
            return None, diagnostics

    latest = eligible[-1]
    current_hold_age = end_s - latest.sample_time_s
    diagnostics["current_hold_age_s"] = current_hold_age
    if current_hold_age < -TIME_TOLERANCE_S or current_hold_age > MAX_SUPPORT_GAP_S + TIME_TOLERANCE_S:
        diagnostics["failure_reason"] = "current_hold"
        return None, diagnostics

    relevant_actual = [item for item in eligible if lower.sample_time_s - TIME_TOLERANCE_S <= item.sample_time_s <= latest.sample_time_s + TIME_TOLERANCE_S]
    reset = start.reset_counter
    if any(item.reset_counter != reset for item in relevant_actual) or latest.reset_counter != reset:
        diagnostics["failure_reason"] = "reset_cross"
        return None, diagnostics

    actual_gaps = [
        second.sample_time_s - first.sample_time_s
        for first, second in zip(relevant_actual, relevant_actual[1:])
    ]
    max_gap = max(actual_gaps, default=0.0)
    diagnostics["max_support_gap_s"] = max_gap
    if max_gap > MAX_SUPPORT_GAP_S + TIME_TOLERANCE_S:
        diagnostics["failure_reason"] = "support_gap"
        return None, diagnostics

    knots: list[MotionSample] = [start]
    knots.extend(item for item in eligible if start_s + TIME_TOLERANCE_S < item.sample_time_s < end_s - TIME_TOLERANCE_S)
    exact_end = next(
        (item for item in reversed(eligible) if abs(item.sample_time_s - end_s) <= TIME_TOLERANCE_S),
        None,
    )
    endpoint_source = exact_end if exact_end is not None else latest
    end = MotionSample(
        end_s,
        endpoint_source.effective_release_ns,
        endpoint_source.rotation_ned_body.copy(),
        endpoint_source.velocity_ned_mps,
        endpoint_source.angular_velocity_body_frd_radps,
        endpoint_source.pose_frame,
        endpoint_source.velocity_frame,
        endpoint_source.reset_counter,
        endpoint_source.quality,
    )
    knots.append(end)

    deduplicated: list[MotionSample] = []
    for item in knots:
        if deduplicated and abs(item.sample_time_s - deduplicated[-1].sample_time_s) <= TIME_TOLERANCE_S:
            deduplicated[-1] = item
        else:
            deduplicated.append(item)
    if len(deduplicated) < 2 or any(
        second.sample_time_s - first.sample_time_s <= 0.0
        for first, second in zip(deduplicated, deduplicated[1:])
    ):
        diagnostics["failure_reason"] = "interval_dt"
        return None, diagnostics
    return deduplicated, diagnostics


def average_camera_twist(
    knots: Sequence[MotionSample],
    camera_translation_frd_m: Sequence[float],
    rotation_body_camera: np.ndarray,
) -> IntervalCameraTwist:
    if len(knots) < 2:
        raise ValueError("interval average requires at least two knots")
    twists: list[tuple[np.ndarray, np.ndarray]] = []
    for item in knots:
        twist = instant.camera_twist_from_motion(item, camera_translation_frd_m, rotation_body_camera)
        omega_ned = twist.rotation_ned_camera @ twist.angular_velocity_camera_radps
        twists.append((twist.camera_velocity_ned_mps, omega_ned))
    duration = knots[-1].sample_time_s - knots[0].sample_time_s
    if duration <= 0.0:
        raise ValueError("invalid interval duration")
    velocity_integral = np.zeros(3, dtype=np.float64)
    angular_integral = np.zeros(3, dtype=np.float64)
    for index, (first, second) in enumerate(zip(knots, knots[1:])):
        dt = second.sample_time_s - first.sample_time_s
        if dt <= 0.0:
            raise ValueError("nonpositive interval knot spacing")
        velocity_integral += 0.5 * (twists[index][0] + twists[index + 1][0]) * dt
        angular_integral += 0.5 * (twists[index][1] + twists[index + 1][1]) * dt
    velocity = velocity_integral / duration
    angular = angular_integral / duration
    if not np.all(np.isfinite(velocity)) or not np.all(np.isfinite(angular)):
        raise ValueError("nonfinite interval-average camera twist")
    return IntervalCameraTwist(velocity, angular)


def measurement_and_release_times(start_s: float, end_s: float) -> tuple[float, float]:
    return 0.5 * (float(start_s) + float(end_s)), float(end_s)


def synthetic_board_points() -> tuple[list[np.ndarray], np.ndarray]:
    origin = np.array([0.1, -0.05, 4.8], dtype=np.float64)
    offsets = [
        (-0.5, -0.35, 0.0),
        (0.45, -0.30, 0.0),
        (0.50, 0.40, 0.0),
        (-0.45, 0.35, 0.0),
        (-0.15, -0.42, 0.0),
        (0.18, -0.40, 0.0),
        (0.22, 0.38, 0.0),
        (-0.20, 0.41, 0.0),
    ]
    return [origin + np.asarray(item, dtype=np.float64) for item in offsets], origin


def synthetic_previous_normalized(
    points: Sequence[np.ndarray],
    origin: np.ndarray,
    dt_s: float,
    relative_linear_camera: np.ndarray,
    deck_omega_camera: np.ndarray,
    camera_omega_camera: np.ndarray,
) -> list[np.ndarray]:
    previous: list[np.ndarray] = []
    for point in points:
        current = normalized_projection(point)
        lever = np.asarray(point, dtype=np.float64) - origin
        point_dot = (
            relative_linear_camera
            + np.cross(deck_omega_camera, lever)
            - np.cross(camera_omega_camera, point)
        )
        q_dot = projection_jacobian(point) @ point_dot
        previous.append(current - dt_s * q_dot)
    return previous


def _candidate_from_origin(
    origin: oracle.OracleOrigin,
    interval_twist: IntervalCameraTwist,
) -> baseline.VelocityCandidate | None:
    current_normalized = [normalized_projection(item) for item in origin.current_points_camera]
    average_omega_camera = (
        origin.runtime_current_rotation_ned_camera.T @ interval_twist.angular_velocity_ned_radps
    )
    system = build_instantaneous_twist_system(
        origin.current_points_camera,
        origin.current_pose.tvec_camera_deck.reshape(3),
        origin.b0_previous_normalized,
        current_normalized,
        origin.current_time_s - origin.previous_time_s,
        average_omega_camera,
    )
    if system is None:
        return None
    solve = solve_relative_deck_twist(*system)
    if solve is None:
        return None
    try:
        deck_velocity = recover_deck_velocity_ned(
            solve.relative_linear_velocity_camera_mps,
            origin.runtime_current_rotation_ned_camera,
            interval_twist.camera_velocity_ned_mps,
        )
    except ValueError:
        return None
    deck_omega_ned = (
        origin.runtime_current_rotation_ned_camera @ solve.angular_velocity_deck_camera_radps
    )
    camera_twist = CameraTwist(
        origin.runtime_current_rotation_ned_camera,
        interval_twist.camera_velocity_ned_mps,
        average_omega_camera,
    )
    residuals = instant._pixel_equivalent_residuals(origin, solve, camera_twist, current_normalized)
    if residuals is None or not np.all(np.isfinite(deck_velocity)) or not np.all(np.isfinite(deck_omega_ned)):
        return None
    measurement_time, release_time = measurement_and_release_times(
        origin.previous_time_s, origin.current_time_s
    )
    return baseline.VelocityCandidate(
        measurement_time,
        release_time,
        tuple(float(value) for value in deck_velocity),
        tuple(float(value) for value in deck_omega_ned),
        len(origin.tracks),
        len({item.marker_id for item in origin.tracks}),
        solve.matrix_rank,
        solve.scaled_condition_number,
        tuple(item.forward_backward_error_px for item in origin.tracks),
        residuals,
    )


def generate_candidate_source(episode_root: Path) -> dict[str, Any]:
    runtime = oracle.generate_oracle_origins(episode_root)
    origins: list[oracle.OracleOrigin] = runtime["origins"]
    support = instant.load_motion_release_support(episode_root)
    samples: list[MotionSample] = support["samples"]
    receipts: dict[int, int] = support["image_receipts"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    candidates: list[baseline.VelocityCandidate] = []
    current_hold_ages: list[float] = []
    support_gaps: list[float] = []
    rejected_future_receipt = 0
    rejected_future_sample = 0
    failures = {
        "missing_image_receipt": 0,
        "interval_dt": 0,
        "start_support": 0,
        "support_gap": 0,
        "current_hold": 0,
        "reset_cross": 0,
        "average_twist": 0,
        "twist_solve_or_output": 0,
    }

    for origin in origins:
        receipt = receipts.get(instant._time_key(origin.current_time_s))
        if receipt is None:
            failures["missing_image_receipt"] += 1
            continue
        knots, diagnostics = build_interval_motion_knots(
            samples, origin.previous_time_s, origin.current_time_s, receipt
        )
        rejected_future_receipt += int(diagnostics["future_receipt_rejected_count"])
        rejected_future_sample += int(diagnostics["future_sample_time_rejected_count"])
        if knots is None:
            reason = str(diagnostics.get("failure_reason") or "average_twist")
            failures[reason] = failures.get(reason, 0) + 1
            continue
        if diagnostics.get("current_hold_age_s") is not None:
            current_hold_ages.append(float(diagnostics["current_hold_age_s"]))
        if diagnostics.get("max_support_gap_s") is not None:
            support_gaps.append(float(diagnostics["max_support_gap_s"]))
        try:
            interval_twist = average_camera_twist(
                knots, camera_translation, rotation_body_camera
            )
        except ValueError:
            failures["average_twist"] += 1
            continue
        candidate = _candidate_from_origin(origin, interval_twist)
        if candidate is None:
            failures["twist_solve_or_output"] += 1
            continue
        candidates.append(candidate)

    return {
        "episode": str(episode_root),
        "eligible_origin_count": len(origins),
        "candidate_origin_count": len(candidates),
        "candidate_coverage": len(candidates) / len(origins) if origins else 0.0,
        "future_image_usage_count": 0,
        "future_odometry_usage_count": 0,
        "future_receipt_usage_count": 0,
        "future_sample_time_usage_count": 0,
        "future_receipt_rejected_reference_count": rejected_future_receipt,
        "future_sample_time_rejected_reference_count": rejected_future_sample,
        "current_hold_age_s": baseline.numeric_summary(current_hold_ages),
        "max_current_hold_age_s": max(current_hold_ages) if current_hold_ages else None,
        "support_gap_s": baseline.numeric_summary(support_gaps),
        "max_support_gap_s": max(support_gaps) if support_gaps else None,
        "failure_counts": failures,
        "motion_source_provenance": support["provenance"],
        "candidates": candidates,
    }


def design_gates(source: dict[str, Any], score: dict[str, Any]) -> dict[str, bool]:
    pixel_p95 = score.get("exact_pixel_residual_px", {}).get("p95")
    return {
        "coverage": float(source["candidate_coverage"]) >= COVERAGE_GATE,
        "future_receipt_usage": int(source["future_receipt_usage_count"]) == 0,
        "future_sample_time_usage": int(source["future_sample_time_usage_count"]) == 0,
        "current_hold_age": source.get("max_current_hold_age_s") is not None
        and float(source["max_current_hold_age_s"]) <= MAX_SUPPORT_GAP_S + TIME_TOLERANCE_S,
        "support_gap": source.get("max_support_gap_s") is not None
        and float(source["max_support_gap_s"]) <= MAX_SUPPORT_GAP_S + TIME_TOLERANCE_S,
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
    # GT enters only after the entire runtime candidate family above is frozen.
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
    return {
        "schema_version": 1,
        "frozen_parameters": {
            "max_support_gap_s": MAX_SUPPORT_GAP_S,
            "measurement_time": "frame-pair midpoint",
            "release_time": "current image",
            "start_boundary": "released bracket interpolation",
            "current_boundary": "latest-prior hold",
            "camera_twist_average": "NED trapezoidal interval average",
            "production_modified": False,
        },
        "design": design,
        "held_out_accessed_for_promotion": False,
        "held_out_access_blocked_by_stage": held_out_root is not None and not passed,
        "conclusion": str(design.get("conclusion", DESIGN_NOT_SUPPORTED)),
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Qualify frame-pair interval camera-twist visual deck velocity."
    )
    parser.add_argument("design", type=Path)
    args = parser.parse_args()
    result = evaluate(args.design)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["conclusion"] == DESIGN_SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
