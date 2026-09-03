#!/usr/bin/env python3
"""Diagnose runtime visual-flow endpoint semantics and differential-flow error offline."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import diagnose_instantaneous_physical_camera_visual_interaction_decomposition as visual_interaction
import diagnose_instantaneous_visual_flow_endpoint_decomposition as predecessor
import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as linear_oracle
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked_oracle
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import evaluate_tracked_board_optical_flow_deck_velocity as tracked
from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration, CameraInfoSample, quaternion_to_rotation_matrix

NATIVE_GT_TOPIC = camera_interaction.NATIVE_GT_TOPIC
EXPECTED_ENDPOINT_PAIR_COUNT = 15536
SEMANTIC_TOLERANCE = 1.0e-12
ANCHOR_VELOCITY_TOLERANCE_MPS = 1.0e-9
ANCHOR_METRIC_TOLERANCE = 1.0e-9
MIN_PHYSICAL_ENDPOINT_COVERAGE = 0.99

RUNTIME_ENDPOINT_SEMANTICS_MISMATCH = "INSTANTANEOUS_VISUAL_FLOW_RUNTIME_ENDPOINT_SEMANTICS_MISMATCH"
DIFFERENTIAL_SOURCE_INSUFFICIENT = "INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_SOURCE_INSUFFICIENT"
DIFFERENTIAL_PROVENANCE_MISMATCH = "INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_PROVENANCE_MISMATCH"
ANCHOR_INVARIANCE_FAILED = "INSTANTANEOUS_VISUAL_FLOW_ANCHOR_INVARIANCE_FAILED"
DIFFERENTIAL_ERROR_CONFIRMED = "INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED"


@dataclass(frozen=True)
class EndpointBranchInputs:
    previous_normalized: Sequence[np.ndarray]
    current_normalized: Sequence[np.ndarray]


@dataclass(frozen=True)
class EndpointDifferential:
    endpoint_error_previous: np.ndarray
    endpoint_error_current: np.ndarray
    measured_delta: np.ndarray
    physical_delta: np.ndarray
    differential_error: np.ndarray
    common_mode_error: np.ndarray


def endpoint_equivalence_error(
    runtime: Sequence[np.ndarray], measured: Sequence[np.ndarray]
) -> dict[str, float | int]:
    if len(runtime) != len(measured):
        raise ValueError("endpoint sequence length mismatch")
    errors = [
        float(np.linalg.norm(np.asarray(runtime_value, dtype=np.float64) - np.asarray(measured_value, dtype=np.float64)))
        for runtime_value, measured_value in zip(runtime, measured)
    ]
    if not errors:
        return {"count": 0, "max_norm": 0.0, "rms_norm": 0.0}
    values = np.asarray(errors, dtype=np.float64)
    return {
        "count": len(errors),
        "max_norm": float(np.max(values)),
        "rms_norm": float(math.sqrt(float(np.mean(values * values)))),
    }


def endpoint_differential(
    measured_previous: Sequence[float],
    measured_current: Sequence[float],
    physical_previous: Sequence[float],
    physical_current: Sequence[float],
) -> EndpointDifferential:
    measured_previous_value = np.asarray(measured_previous, dtype=np.float64).reshape(2)
    measured_current_value = np.asarray(measured_current, dtype=np.float64).reshape(2)
    physical_previous_value = np.asarray(physical_previous, dtype=np.float64).reshape(2)
    physical_current_value = np.asarray(physical_current, dtype=np.float64).reshape(2)
    endpoint_error_previous = measured_previous_value - physical_previous_value
    endpoint_error_current = measured_current_value - physical_current_value
    measured_delta = measured_current_value - measured_previous_value
    physical_delta = physical_current_value - physical_previous_value
    differential_error = measured_delta - physical_delta
    common_mode_error = 0.5 * (endpoint_error_previous + endpoint_error_current)
    return EndpointDifferential(
        endpoint_error_previous,
        endpoint_error_current,
        measured_delta,
        physical_delta,
        differential_error,
        common_mode_error,
    )


def build_anchor_preserving_branches(
    measured_previous: Sequence[np.ndarray],
    measured_current: Sequence[np.ndarray],
    physical_previous: Sequence[np.ndarray],
    physical_current: Sequence[np.ndarray],
) -> dict[str, EndpointBranchInputs]:
    count = len(measured_previous)
    if not (len(measured_current) == len(physical_previous) == len(physical_current) == count):
        raise ValueError("endpoint sequence length mismatch")
    physical_delta = tuple(
        np.asarray(current, dtype=np.float64) - np.asarray(previous, dtype=np.float64)
        for previous, current in zip(physical_previous, physical_current)
    )
    acur_previous = tuple(
        np.asarray(current, dtype=np.float64) - delta
        for current, delta in zip(measured_current, physical_delta)
    )
    aprev_current = tuple(
        np.asarray(previous, dtype=np.float64) + delta
        for previous, delta in zip(measured_previous, physical_delta)
    )
    return {
        "C0": EndpointBranchInputs(measured_previous, measured_current),
        "F0": EndpointBranchInputs(physical_previous, physical_current),
        "Acur": EndpointBranchInputs(acur_previous, measured_current),
        "Aprev": EndpointBranchInputs(measured_previous, aprev_current),
    }


def classify(
    runtime_semantics_ok: bool,
    source_ok: bool,
    provenance_ok: bool,
    anchor_invariance_ok: bool,
) -> str:
    if not runtime_semantics_ok:
        return RUNTIME_ENDPOINT_SEMANTICS_MISMATCH
    if not source_ok:
        return DIFFERENTIAL_SOURCE_INSUFFICIENT
    if not provenance_ok:
        return DIFFERENTIAL_PROVENANCE_MISMATCH
    if not anchor_invariance_ok:
        return ANCHOR_INVARIANCE_FAILED
    return DIFFERENTIAL_ERROR_CONFIRMED


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


def _vector_norm_summary(vectors: Sequence[np.ndarray]) -> dict[str, float | int | None]:
    if not vectors:
        return {"count": 0, "rms": None, "p95": None, "max": None}
    norms = np.asarray([float(np.linalg.norm(np.asarray(value, dtype=np.float64))) for value in vectors])
    return {
        "count": len(norms),
        "rms": float(math.sqrt(float(np.mean(norms * norms)))),
        "p95": float(np.quantile(norms, 0.95)),
        "max": float(np.max(norms)),
    }


def _scalar_summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "min": None, "max": None}
    array = np.asarray(values, dtype=np.float64)
    return {
        "count": len(array),
        "mean": float(np.mean(array)),
        "p50": float(np.quantile(array, 0.50)),
        "p95": float(np.quantile(array, 0.95)),
        "min": float(np.min(array)),
        "max": float(np.max(array)),
    }


def _pixel_error(normalized_error: np.ndarray, info: CameraInfoSample) -> np.ndarray:
    matrix = np.asarray(info.camera_matrix, dtype=np.float64).reshape(3, 3)
    return np.asarray(
        [matrix[0, 0] * normalized_error[0], matrix[1, 1] * normalized_error[1]],
        dtype=np.float64,
    )


def _aggregate_metric_mismatch(score: dict[str, Any], reference: dict[str, Any]) -> dict[str, float | bool]:
    rmse_error = abs(float(score["horizontal_velocity_rmse_mps"]) - float(reference["horizontal_velocity_rmse_mps"]))
    p95_error = abs(float(score["horizontal_velocity_p95_mps"]) - float(reference["horizontal_velocity_p95_mps"]))
    lag_error = abs(float(score["best_lag_s"]) - float(reference["best_lag_s"]))
    return {
        "rmse_error_mps": rmse_error,
        "p95_error_mps": p95_error,
        "best_lag_error_s": lag_error,
        "passed": bool(
            rmse_error <= ANCHOR_METRIC_TOLERANCE
            and p95_error <= ANCHOR_METRIC_TOLERANCE
            and lag_error <= ANCHOR_METRIC_TOLERANCE
        ),
    }


def evaluate(episode_root: Path) -> dict[str, Any]:
    authoritative = instant.generate_candidate_source(episode_root)
    runtime = residual.generate_runtime_origins(episode_root)
    b0_replay = residual.runtime_replay_diagnostics(runtime["origins"], authoritative["candidates"])
    if not b0_replay["passed"]:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "held_out_accessed": False,
            "ground_truth_accessed": False,
            "b0_replay": b0_replay,
            "conclusion": DIFFERENTIAL_PROVENANCE_MISMATCH,
        }

    deck_truth = instant.baseline.load_deck_truth(episode_root)
    authoritative_score = instant.baseline.score_source(authoritative, deck_truth)
    b0_candidates = [item.b0_candidate for item in runtime["origins"]]
    b0_score = tracked_oracle.score_branch(b0_candidates, deck_truth, len(b0_candidates))
    b0_aggregate = linear_oracle._aggregate_replay_diagnostics(authoritative_score, b0_score)
    if not b0_aggregate["passed"]:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "held_out_accessed": False,
            "ground_truth_accessed": True,
            "b0_replay": b0_replay,
            "b0_aggregate": b0_aggregate,
            "conclusion": DIFFERENTIAL_PROVENANCE_MISMATCH,
        }

    semantic_previous_runtime: list[np.ndarray] = []
    semantic_previous_measured: list[np.ndarray] = []
    semantic_current_runtime: list[np.ndarray] = []
    semantic_current_measured: list[np.ndarray] = []
    semantic_missing = 0
    for rich in runtime["origins"]:
        origin = rich.origin
        for index, track in enumerate(origin.tracks):
            measured_previous = tracked.undistort_pixel(track.previous_pixel_px, origin.previous_info)
            measured_current = tracked.undistort_pixel(track.current_pixel_px, origin.current_info)
            if measured_previous is None or measured_current is None:
                semantic_missing += 1
                continue
            semantic_previous_runtime.append(np.asarray(origin.b0_previous_normalized[index], dtype=np.float64))
            semantic_previous_measured.append(measured_previous)
            semantic_current_runtime.append(np.asarray(rich.current_normalized[index], dtype=np.float64))
            semantic_current_measured.append(measured_current)

    previous_semantics = endpoint_equivalence_error(semantic_previous_runtime, semantic_previous_measured)
    current_semantics = endpoint_equivalence_error(semantic_current_runtime, semantic_current_measured)
    runtime_semantics_ok = bool(
        semantic_missing == 0
        and previous_semantics["count"] == EXPECTED_ENDPOINT_PAIR_COUNT
        and current_semantics["count"] == EXPECTED_ENDPOINT_PAIR_COUNT
        and float(previous_semantics["max_norm"]) <= SEMANTIC_TOLERANCE
        and float(current_semantics["max_norm"]) <= SEMANTIC_TOLERANCE
    )
    if not runtime_semantics_ok:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "held_out_accessed": False,
            "ground_truth_accessed": False,
            "runtime_endpoint_semantics": {
                "missing_undistort": semantic_missing,
                "previous": previous_semantics,
                "current": current_semantics,
                "passed": False,
            },
            "conclusion": RUNTIME_ENDPOINT_SEMANTICS_MISMATCH,
        }

    native = audit.load_gt_vlp_mapper_support(episode_root, gt_topic=NATIVE_GT_TOPIC)
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    deck_pose_truth, _legacy_uav_truth = load_pose_oracles(episode_root)
    motion_support = instant.load_motion_release_support(episode_root)
    motion_samples: list[instant.MotionSample] = motion_support["samples"]
    receipts: dict[int, int] = motion_support["image_receipts"]
    calibrations: list[BoardCalibration] = runtime["calibrations"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    camera_orientation = runtime["camera_orientation"]
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation)

    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {
        name: [] for name in ("C0", "F0", "Acur", "Aprev")
    }
    c0_reference: list[tracked_oracle.BranchCandidate] = []
    f0_reference: list[tracked_oracle.BranchCandidate] = []
    endpoint_errors_previous: list[np.ndarray] = []
    endpoint_errors_current: list[np.ndarray] = []
    differential_errors: list[np.ndarray] = []
    common_mode_errors: list[np.ndarray] = []
    endpoint_errors_previous_px: list[np.ndarray] = []
    endpoint_errors_current_px: list[np.ndarray] = []
    differential_errors_px: list[np.ndarray] = []
    common_mode_errors_px: list[np.ndarray] = []
    cosines: list[float] = []
    magnitude_ratios: list[float] = []
    failures = {
        "missing_image_receipt": 0,
        "missing_runtime_motion": 0,
        "missing_native_gt": 0,
        "missing_deck_gt": 0,
        "measured_endpoint": 0,
        "physical_geometry": 0,
        "physical_projection": 0,
        "branch_solve": {name: 0 for name in branches},
    }
    c0_max_time_mismatch = 0.0
    c0_max_velocity_mismatch = 0.0
    f0_max_time_mismatch = 0.0
    f0_max_velocity_mismatch = 0.0
    anchor_mismatch = {
        "Acur": {"max_time_error_s": 0.0, "max_velocity_error_mps": 0.0},
        "Aprev": {"max_time_error_s": 0.0, "max_velocity_error_mps": 0.0},
    }

    for rich in runtime["origins"]:
        origin = rich.origin
        receipt = receipts.get(instant._time_key(origin.current_time_s))
        if receipt is None:
            failures["missing_image_receipt"] += 1
            continue
        motion, _diagnostics = instant.select_latest_causal_motion_sample(
            motion_samples, origin.current_time_s, receipt
        )
        if motion is None:
            failures["missing_runtime_motion"] += 1
            continue
        gt_current_result = camera_interaction.interpolate_native_gt_sample_strict(gt_samples, origin.current_time_s)
        gt_previous_result = camera_interaction.interpolate_native_gt_sample_strict(gt_samples, origin.previous_time_s)
        if gt_current_result is None or gt_previous_result is None:
            failures["missing_native_gt"] += 1
            continue
        gt_current = gt_current_result[0]
        gt_previous = gt_previous_result[0]
        deck_current = interpolate_ground_truth_pose(deck_pose_truth, origin.current_time_s)
        deck_previous = interpolate_ground_truth_pose(deck_pose_truth, origin.previous_time_s)
        if deck_current is None or deck_previous is None:
            failures["missing_deck_gt"] += 1
            continue

        c0_twist = camera_interaction.build_camera_twist_branches(
            motion, rich.camera_twist, gt_current, camera_translation, rotation_body_camera
        )["C0"]
        try:
            previous_camera_position, previous_camera_rotation = ground_truth_camera_pose(
                _native_pose(gt_previous), camera_translation, camera_orientation
            )
            current_camera_position, current_camera_rotation = ground_truth_camera_pose(
                _native_pose(gt_current), camera_translation, camera_orientation
            )
            physical_previous_points, _ = visual_interaction.physical_current_geometry(
                origin.tracks, calibrations, deck_previous, previous_camera_position, previous_camera_rotation
            )
            physical_current_points, _ = visual_interaction.physical_current_geometry(
                origin.tracks, calibrations, deck_current, current_camera_position, current_camera_rotation
            )
        except ValueError:
            failures["physical_geometry"] += 1
            continue
        try:
            physical_previous = tuple(instant.normalized_projection(point) for point in physical_previous_points)
            physical_current = tuple(instant.normalized_projection(point) for point in physical_current_points)
        except ValueError:
            failures["physical_projection"] += 1
            continue

        measured_previous: list[np.ndarray] = []
        measured_current: list[np.ndarray] = []
        measured_ok = True
        for track in origin.tracks:
            previous_value = tracked.undistort_pixel(track.previous_pixel_px, origin.previous_info)
            current_value = tracked.undistort_pixel(track.current_pixel_px, origin.current_info)
            if previous_value is None or current_value is None:
                measured_ok = False
                break
            measured_previous.append(previous_value)
            measured_current.append(current_value)
        if not measured_ok:
            failures["measured_endpoint"] += 1
            continue

        for measured_previous_value, measured_current_value, physical_previous_value, physical_current_value in zip(
            measured_previous, measured_current, physical_previous, physical_current
        ):
            value = endpoint_differential(
                measured_previous_value,
                measured_current_value,
                physical_previous_value,
                physical_current_value,
            )
            endpoint_errors_previous.append(value.endpoint_error_previous)
            endpoint_errors_current.append(value.endpoint_error_current)
            differential_errors.append(value.differential_error)
            common_mode_errors.append(value.common_mode_error)
            previous_px = _pixel_error(value.endpoint_error_previous, origin.previous_info)
            current_px = _pixel_error(value.endpoint_error_current, origin.current_info)
            endpoint_errors_previous_px.append(previous_px)
            endpoint_errors_current_px.append(current_px)
            differential_errors_px.append(current_px - previous_px)
            common_mode_errors_px.append(0.5 * (previous_px + current_px))
            previous_norm = float(np.linalg.norm(value.endpoint_error_previous))
            current_norm = float(np.linalg.norm(value.endpoint_error_current))
            if previous_norm > 1.0e-15 and current_norm > 1.0e-15:
                cosine = float(
                    np.dot(value.endpoint_error_previous, value.endpoint_error_current)
                    / (previous_norm * current_norm)
                )
                cosines.append(max(-1.0, min(1.0, cosine)))
                magnitude_ratios.append(current_norm / previous_norm)

        endpoint_inputs = build_anchor_preserving_branches(
            tuple(measured_previous),
            tuple(measured_current),
            physical_previous,
            physical_current,
        )
        runtime_points = origin.current_points_camera
        runtime_origin = origin.current_pose.tvec_camera_deck.reshape(3)
        dt_s = origin.current_time_s - origin.previous_time_s

        c0_ref = residual._branch_candidate(
            origin,
            c0_twist.camera_velocity_ned_mps,
            c0_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            c0_twist.rotation_ned_camera,
        )
        if c0_ref is None:
            failures["branch_solve"]["C0"] += 1
            continue
        c0_reference.append(c0_ref)
        f0_ref = visual_interaction.custom_geometry_branch_candidate(
            measurement_time_s=origin.current_time_s,
            current_points_camera=runtime_points,
            board_origin_camera=runtime_origin,
            previous_normalized=physical_previous,
            current_normalized=physical_current,
            dt_s=dt_s,
            camera_twist=c0_twist,
        )
        if f0_ref is None:
            failures["branch_solve"]["F0"] += 1
            continue
        f0_reference.append(f0_ref)

        solved: dict[str, tracked_oracle.BranchCandidate] = {}
        for name, inputs in endpoint_inputs.items():
            candidate = visual_interaction.custom_geometry_branch_candidate(
                measurement_time_s=origin.current_time_s,
                current_points_camera=runtime_points,
                board_origin_camera=runtime_origin,
                previous_normalized=inputs.previous_normalized,
                current_normalized=inputs.current_normalized,
                dt_s=dt_s,
                camera_twist=c0_twist,
            )
            if candidate is None:
                failures["branch_solve"][name] += 1
                continue
            branches[name].append(candidate)
            solved[name] = candidate

        if "C0" in solved:
            c0_max_time_mismatch = max(
                c0_max_time_mismatch, abs(solved["C0"].measurement_time_s - c0_ref.measurement_time_s)
            )
            c0_max_velocity_mismatch = max(
                c0_max_velocity_mismatch,
                float(
                    np.linalg.norm(
                        np.asarray(solved["C0"].velocity_ned_mps)
                        - np.asarray(c0_ref.velocity_ned_mps)
                    )
                ),
            )
        if "F0" in solved:
            f0_max_time_mismatch = max(
                f0_max_time_mismatch, abs(solved["F0"].measurement_time_s - f0_ref.measurement_time_s)
            )
            f0_max_velocity_mismatch = max(
                f0_max_velocity_mismatch,
                float(
                    np.linalg.norm(
                        np.asarray(solved["F0"].velocity_ned_mps)
                        - np.asarray(f0_ref.velocity_ned_mps)
                    )
                ),
            )
            for name in ("Acur", "Aprev"):
                if name not in solved:
                    continue
                anchor_mismatch[name]["max_time_error_s"] = max(
                    anchor_mismatch[name]["max_time_error_s"],
                    abs(solved[name].measurement_time_s - solved["F0"].measurement_time_s),
                )
                anchor_mismatch[name]["max_velocity_error_mps"] = max(
                    anchor_mismatch[name]["max_velocity_error_mps"],
                    float(
                        np.linalg.norm(
                            np.asarray(solved[name].velocity_ned_mps)
                            - np.asarray(solved["F0"].velocity_ned_mps)
                        )
                    ),
                )

    baseline_count = len(b0_candidates)
    c0_score = tracked_oracle.score_branch(branches["C0"], deck_truth, baseline_count)
    f0_score = predecessor._score_branch(branches["F0"], deck_truth, baseline_count, float(c0_score["horizontal_velocity_rmse_mps"]))
    acur_score = predecessor._score_branch(branches["Acur"], deck_truth, baseline_count, float(c0_score["horizontal_velocity_rmse_mps"]))
    aprev_score = predecessor._score_branch(branches["Aprev"], deck_truth, baseline_count, float(c0_score["horizontal_velocity_rmse_mps"]))

    c0_metric_ok = predecessor._metric_replay_pass(
        c0_score,
        predecessor.C0_EXPECTED_COUNT,
        predecessor.C0_EXPECTED_RMSE_MPS,
        predecessor.C0_EXPECTED_P95_MPS,
        predecessor.C0_EXPECTED_BEST_LAG_S,
    )
    f0_metric_ok = predecessor._metric_replay_pass(
        f0_score,
        predecessor.F0_EXPECTED_COUNT,
        predecessor.F0_EXPECTED_RMSE_MPS,
        predecessor.F0_EXPECTED_P95_MPS,
        predecessor.F0_EXPECTED_BEST_LAG_S,
    )
    f0_positive_control = bool(f0_score["absolute_quality_pass"] and f0_score["material_recovery_pass"])
    provenance_ok = bool(
        b0_replay["passed"]
        and b0_aggregate["passed"]
        and len(branches["C0"]) == len(c0_reference) == predecessor.C0_EXPECTED_COUNT
        and len(branches["F0"]) == len(f0_reference) == predecessor.F0_EXPECTED_COUNT
        and c0_max_time_mismatch <= predecessor.BASELINE_TOLERANCE
        and c0_max_velocity_mismatch <= predecessor.BASELINE_TOLERANCE
        and f0_max_time_mismatch <= predecessor.BASELINE_TOLERANCE
        and f0_max_velocity_mismatch <= predecessor.BASELINE_TOLERANCE
        and c0_metric_ok
        and f0_metric_ok
        and f0_positive_control
    )

    coverages = {name: len(values) / baseline_count if baseline_count else 0.0 for name, values in branches.items()}
    source_ok = bool(
        frame_validation.get("passed", False)
        and all(value >= MIN_PHYSICAL_ENDPOINT_COVERAGE for value in coverages.values())
        and failures["physical_geometry"] == 0
        and failures["physical_projection"] == 0
        and failures["measured_endpoint"] == 0
    )

    acur_metric_mismatch = _aggregate_metric_mismatch(acur_score, f0_score)
    aprev_metric_mismatch = _aggregate_metric_mismatch(aprev_score, f0_score)
    anchor_invariance_ok = bool(
        len(branches["Acur"]) == len(branches["F0"])
        and len(branches["Aprev"]) == len(branches["F0"])
        and anchor_mismatch["Acur"]["max_time_error_s"] <= SEMANTIC_TOLERANCE
        and anchor_mismatch["Aprev"]["max_time_error_s"] <= SEMANTIC_TOLERANCE
        and anchor_mismatch["Acur"]["max_velocity_error_mps"] <= ANCHOR_VELOCITY_TOLERANCE_MPS
        and anchor_mismatch["Aprev"]["max_velocity_error_mps"] <= ANCHOR_VELOCITY_TOLERANCE_MPS
        and bool(acur_metric_mismatch["passed"])
        and bool(aprev_metric_mismatch["passed"])
    )

    common_rms = _vector_norm_summary(common_mode_errors)["rms"]
    differential_rms = _vector_norm_summary(differential_errors)["rms"]
    differential_common_ratio = (
        float(differential_rms) / float(common_rms)
        if differential_rms is not None and common_rms is not None and float(common_rms) > 0.0
        else None
    )
    conclusion = classify(runtime_semantics_ok, source_ok, provenance_ok, anchor_invariance_ok)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_gates": {
            "expected_endpoint_pair_count": EXPECTED_ENDPOINT_PAIR_COUNT,
            "semantic_tolerance": SEMANTIC_TOLERANCE,
            "min_physical_endpoint_coverage": MIN_PHYSICAL_ENDPOINT_COVERAGE,
            "anchor_velocity_tolerance_mps": ANCHOR_VELOCITY_TOLERANCE_MPS,
            "anchor_metric_tolerance": ANCHOR_METRIC_TOLERANCE,
        },
        "b0_replay": b0_replay,
        "b0_aggregate": b0_aggregate,
        "runtime_endpoint_semantics": {
            "missing_undistort": semantic_missing,
            "previous": previous_semantics,
            "current": current_semantics,
            "passed": runtime_semantics_ok,
        },
        "c0_replay": {
            "max_time_error_s": c0_max_time_mismatch,
            "max_velocity_error_mps": c0_max_velocity_mismatch,
            "metric_pass": c0_metric_ok,
        },
        "f0_replay": {
            "max_time_error_s": f0_max_time_mismatch,
            "max_velocity_error_mps": f0_max_velocity_mismatch,
            "metric_pass": f0_metric_ok,
            "positive_control_pass": f0_positive_control,
        },
        "native_gt_frame_validation": frame_validation,
        "endpoint_coverage": coverages,
        "failure_counts": failures,
        "differential_statistics": {
            "normalized": {
                "previous_endpoint_error": _vector_norm_summary(endpoint_errors_previous),
                "current_endpoint_error": _vector_norm_summary(endpoint_errors_current),
                "differential_error": _vector_norm_summary(differential_errors),
                "common_mode_error": _vector_norm_summary(common_mode_errors),
                "differential_over_common_rms_ratio": differential_common_ratio,
            },
            "pixel_equivalent": {
                "previous_endpoint_error": _vector_norm_summary(endpoint_errors_previous_px),
                "current_endpoint_error": _vector_norm_summary(endpoint_errors_current_px),
                "differential_error": _vector_norm_summary(differential_errors_px),
                "common_mode_error": _vector_norm_summary(common_mode_errors_px),
            },
            "endpoint_error_cosine_similarity": _scalar_summary(cosines),
            "current_over_previous_error_magnitude_ratio": _scalar_summary(magnitude_ratios),
        },
        "branch_semantics": {
            "C0": "measured KLT previous + measured KLT current",
            "F0": "physical previous + physical current",
            "Acur": "physical differential flow anchored at measured current",
            "Aprev": "physical differential flow anchored at measured previous",
        },
        "scores": {
            "C0": c0_score,
            "F0": f0_score,
            "Acur": acur_score,
            "Aprev": aprev_score,
        },
        "anchor_invariance": {
            "Acur": {**anchor_mismatch["Acur"], "aggregate": acur_metric_mismatch},
            "Aprev": {**anchor_mismatch["Aprev"], "aggregate": aprev_metric_mismatch},
            "passed": anchor_invariance_ok,
        },
        "runtime_semantics_pass": runtime_semantics_ok,
        "source_pass": source_ok,
        "provenance_pass": provenance_ok,
        "anchor_invariance_pass": anchor_invariance_ok,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnose visual-flow endpoint semantics and differential error.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["conclusion"] == DIFFERENTIAL_ERROR_CONFIRMED else 2


if __name__ == "__main__":
    raise SystemExit(main())
