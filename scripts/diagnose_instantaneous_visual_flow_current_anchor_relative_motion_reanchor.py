#!/usr/bin/env python3
"""Diagnose current-anchor relative-motion re-anchoring of visual differential flow offline."""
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
import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as linear_oracle
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked_oracle
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import evaluate_tracked_board_optical_flow_deck_velocity as tracked
from diagnose_instantaneous_visual_flow_endpoint_semantics_differential_error import (
    _pixel_error,
    _vector_norm_summary,
    endpoint_differential,
)
from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration, quaternion_to_rotation_matrix

NATIVE_GT_TOPIC = camera_interaction.NATIVE_GT_TOPIC
EXPECTED_COUNT = 982
EXPECTED_ENDPOINT_PAIR_COUNT = 15536
C0_EXPECTED_RMSE_MPS = 0.12824142073211642
C0_EXPECTED_P95_MPS = 0.20231136769148192
F0_EXPECTED_RMSE_MPS = 0.07322382042964068
F0_EXPECTED_P95_MPS = 0.12083053957385854
EXPECTED_BEST_LAG_S = 0.0
F0_DIFFERENTIAL_RMS_PX = 0.49994600870796263
F0_DIFFERENTIAL_P95_PX = 0.7730988860030485
PROVENANCE_TOLERANCE = 1.0e-9
CURRENT_ANCHOR_TOLERANCE = 1.0e-12
MIN_COVERAGE = 0.99
DIFFERENTIAL_RATIO_GATE = 0.80
DIFFERENTIAL_DECREASE_GATE_PX = 0.10

PROVENANCE_MISMATCH = "INSTANTANEOUS_VISUAL_FLOW_REANCHOR_PROVENANCE_MISMATCH"
SOURCE_INSUFFICIENT = "INSTANTANEOUS_VISUAL_FLOW_REANCHOR_SOURCE_INSUFFICIENT"
ABSOLUTE_POSITIVE_CONTROL_FAILED = "INSTANTANEOUS_VISUAL_FLOW_REANCHOR_ABSOLUTE_POSITIVE_CONTROL_FAILED"
RELATIVE_MOTION_MODEL_FAILED = "INSTANTANEOUS_VISUAL_FLOW_REANCHOR_RELATIVE_MOTION_MODEL_FAILED"
ABSOLUTE_ALIGNMENT_BIAS_MATERIAL = "INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL"
ABSOLUTE_ALIGNMENT_BIAS_NOT_MATERIAL = "INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_NOT_MATERIAL"


@dataclass(frozen=True)
class RigidTransform:
    """Rigid transform applying `target = R * source + t`."""

    rotation: np.ndarray
    translation: np.ndarray


@dataclass(frozen=True)
class ReanchoredEndpoints:
    previous_normalized: np.ndarray
    current_normalized: np.ndarray


def _validated_transform(transform: RigidTransform) -> RigidTransform:
    rotation = np.asarray(transform.rotation, dtype=np.float64).reshape(3, 3)
    translation = np.asarray(transform.translation, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(translation)):
        raise ValueError("nonfinite rigid transform")
    if abs(float(np.linalg.det(rotation)) - 1.0) > 1.0e-6:
        raise ValueError("invalid rigid rotation determinant")
    if float(np.linalg.norm(rotation.T @ rotation - np.eye(3))) > 1.0e-6:
        raise ValueError("invalid rigid rotation orthogonality")
    return RigidTransform(rotation, translation)


def invert_transform(transform: RigidTransform) -> RigidTransform:
    value = _validated_transform(transform)
    rotation = value.rotation.T
    return RigidTransform(rotation, -(rotation @ value.translation))


def compose_transform(first: RigidTransform, second: RigidTransform) -> RigidTransform:
    """Return `first(second(point))`."""

    lhs = _validated_transform(first)
    rhs = _validated_transform(second)
    return _validated_transform(
        RigidTransform(lhs.rotation @ rhs.rotation, lhs.rotation @ rhs.translation + lhs.translation)
    )


def apply_transform(transform: RigidTransform, point: Sequence[float]) -> np.ndarray:
    value = _validated_transform(transform)
    point_value = np.asarray(point, dtype=np.float64).reshape(3)
    result = value.rotation @ point_value + value.translation
    if not np.all(np.isfinite(result)):
        raise ValueError("nonfinite transformed point")
    return result


def deck_to_camera_transform(
    camera_position_ned: Sequence[float],
    rotation_ned_camera: np.ndarray,
    deck_position_ned: Sequence[float],
    rotation_ned_deck: np.ndarray,
) -> RigidTransform:
    camera_position = np.asarray(camera_position_ned, dtype=np.float64).reshape(3)
    camera_rotation = np.asarray(rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    deck_position = np.asarray(deck_position_ned, dtype=np.float64).reshape(3)
    deck_rotation = np.asarray(rotation_ned_deck, dtype=np.float64).reshape(3, 3)
    rotation_camera_deck = camera_rotation.T @ deck_rotation
    translation_camera_deck = camera_rotation.T @ (deck_position - camera_position)
    return _validated_transform(RigidTransform(rotation_camera_deck, translation_camera_deck))


def current_to_previous_deck_relative_mapping(
    *,
    previous_camera_position_ned: Sequence[float],
    previous_rotation_ned_camera: np.ndarray,
    previous_deck_position_ned: Sequence[float],
    previous_rotation_ned_deck: np.ndarray,
    current_camera_position_ned: Sequence[float],
    current_rotation_ned_camera: np.ndarray,
    current_deck_position_ned: Sequence[float],
    current_rotation_ned_deck: np.ndarray,
) -> RigidTransform:
    previous_deck_to_camera = deck_to_camera_transform(
        previous_camera_position_ned,
        previous_rotation_ned_camera,
        previous_deck_position_ned,
        previous_rotation_ned_deck,
    )
    current_deck_to_camera = deck_to_camera_transform(
        current_camera_position_ned,
        current_rotation_ned_camera,
        current_deck_position_ned,
        current_rotation_ned_deck,
    )
    return compose_transform(previous_deck_to_camera, invert_transform(current_deck_to_camera))


def build_reanchored_endpoints(
    current_point_camera: Sequence[float], mapping_current_to_previous: RigidTransform
) -> ReanchoredEndpoints:
    current_point = np.asarray(current_point_camera, dtype=np.float64).reshape(3)
    previous_point = apply_transform(mapping_current_to_previous, current_point)
    current_normalized = instant.normalized_projection(current_point)
    previous_normalized = instant.normalized_projection(previous_point)
    return ReanchoredEndpoints(previous_normalized, current_normalized)


def reanchor_material_recovery_pass(r0_rms_px: float | None, f0_rms_px: float | None) -> bool:
    if r0_rms_px is None or f0_rms_px is None:
        return False
    if not math.isfinite(r0_rms_px) or not math.isfinite(f0_rms_px) or f0_rms_px <= 0.0:
        return False
    return bool(
        r0_rms_px / f0_rms_px <= DIFFERENTIAL_RATIO_GATE
        and f0_rms_px - r0_rms_px >= DIFFERENTIAL_DECREASE_GATE_PX
    )


def classify(
    provenance_ok: bool,
    source_ok: bool,
    absolute_positive_control_ok: bool,
    relative_motion_model_ok: bool,
    reanchor_material_ok: bool,
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not source_ok:
        return SOURCE_INSUFFICIENT
    if not absolute_positive_control_ok:
        return ABSOLUTE_POSITIVE_CONTROL_FAILED
    if not relative_motion_model_ok:
        return RELATIVE_MOTION_MODEL_FAILED
    if reanchor_material_ok:
        return ABSOLUTE_ALIGNMENT_BIAS_MATERIAL
    return ABSOLUTE_ALIGNMENT_BIAS_NOT_MATERIAL


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


def _metric_replay_pass(
    score: dict[str, Any], expected_rmse: float, expected_p95: float
) -> bool:
    return bool(
        int(score.get("candidate_count", -1)) == EXPECTED_COUNT
        and score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - expected_rmse) <= PROVENANCE_TOLERANCE
        and score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - expected_p95) <= PROVENANCE_TOLERANCE
        and score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"]) - EXPECTED_BEST_LAG_S) <= PROVENANCE_TOLERANCE
    )


def _score_branch(
    candidates: Sequence[tracked_oracle.BranchCandidate],
    deck_truth: Sequence[Any],
    baseline_count: int,
    c0_rmse: float,
) -> dict[str, Any]:
    score = tracked_oracle.score_branch(candidates, deck_truth, baseline_count)
    rmse = score.get("horizontal_velocity_rmse_mps")
    score["rmse_ratio_vs_c0"] = float(rmse) / c0_rmse if rmse is not None else None
    score["absolute_rmse_decrease_vs_c0_mps"] = c0_rmse - float(rmse) if rmse is not None else None
    score["absolute_quality_pass"] = linear_oracle.absolute_quality_pass(score)
    score["material_recovery_pass"] = linear_oracle.material_recovery_pass(
        float(rmse) if rmse is not None else None, c0_rmse
    )
    return score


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
            "conclusion": PROVENANCE_MISMATCH,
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
            "conclusion": PROVENANCE_MISMATCH,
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

    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {name: [] for name in ("C0", "F0", "R0")}
    c0_reference: list[tracked_oracle.BranchCandidate] = []
    f0_reference: list[tracked_oracle.BranchCandidate] = []
    f0_differential_px: list[np.ndarray] = []
    r0_differential_px: list[np.ndarray] = []
    f0_differential_norm: list[np.ndarray] = []
    r0_differential_norm: list[np.ndarray] = []
    r0_f0_disagreement_px: list[np.ndarray] = []
    reanchored_previous_error_px: list[np.ndarray] = []
    current_anchor_errors: list[float] = []
    endpoint_pair_count = 0
    failures = {
        "missing_image_receipt": 0,
        "missing_runtime_motion": 0,
        "missing_native_gt": 0,
        "missing_deck_gt": 0,
        "nonfinite_transform": 0,
        "physical_geometry": 0,
        "physical_projection": 0,
        "reanchor_projection": 0,
        "measured_endpoint": 0,
        "branch_solve": {name: 0 for name in branches},
    }
    c0_max_time_mismatch = 0.0
    c0_max_velocity_mismatch = 0.0
    f0_max_time_mismatch = 0.0
    f0_max_velocity_mismatch = 0.0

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
            previous_deck_rotation = quaternion_to_rotation_matrix(deck_previous.orientation_wxyz)
            current_deck_rotation = quaternion_to_rotation_matrix(deck_current.orientation_wxyz)
            mapping = current_to_previous_deck_relative_mapping(
                previous_camera_position_ned=previous_camera_position,
                previous_rotation_ned_camera=previous_camera_rotation,
                previous_deck_position_ned=deck_previous.position_ned,
                previous_rotation_ned_deck=previous_deck_rotation,
                current_camera_position_ned=current_camera_position,
                current_rotation_ned_camera=current_camera_rotation,
                current_deck_position_ned=deck_current.position_ned,
                current_rotation_ned_deck=current_deck_rotation,
            )
        except ValueError:
            failures["nonfinite_transform"] += 1
            continue

        try:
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
        reanchored_previous: list[np.ndarray] = []
        measured_ok = True
        reanchor_ok = True
        for index, track in enumerate(origin.tracks):
            previous_value = tracked.undistort_pixel(track.previous_pixel_px, origin.previous_info)
            current_value = tracked.undistort_pixel(track.current_pixel_px, origin.current_info)
            if previous_value is None or current_value is None:
                measured_ok = False
                break
            try:
                endpoints = build_reanchored_endpoints(origin.current_points_camera[index], mapping)
            except ValueError:
                reanchor_ok = False
                break
            measured_previous.append(previous_value)
            measured_current.append(current_value)
            reanchored_previous.append(endpoints.previous_normalized)
            current_anchor_errors.append(float(np.linalg.norm(endpoints.current_normalized - current_value)))
        if not measured_ok:
            failures["measured_endpoint"] += 1
            continue
        if not reanchor_ok:
            failures["reanchor_projection"] += 1
            continue

        for measured_previous_value, measured_current_value, physical_previous_value, physical_current_value, r0_previous in zip(
            measured_previous,
            measured_current,
            physical_previous,
            physical_current,
            reanchored_previous,
        ):
            f0_value = endpoint_differential(
                measured_previous_value,
                measured_current_value,
                physical_previous_value,
                physical_current_value,
            )
            f0_differential_norm.append(f0_value.differential_error)
            f0_previous_px = _pixel_error(f0_value.endpoint_error_previous, origin.previous_info)
            f0_current_px = _pixel_error(f0_value.endpoint_error_current, origin.current_info)
            f0_error_px = f0_current_px - f0_previous_px
            f0_differential_px.append(f0_error_px)

            measured_delta = np.asarray(measured_current_value) - np.asarray(measured_previous_value)
            r0_delta = np.asarray(measured_current_value) - np.asarray(r0_previous)
            r0_error = measured_delta - r0_delta
            r0_differential_norm.append(r0_error)
            r0_error_px = _pixel_error(r0_error, origin.previous_info)
            r0_differential_px.append(r0_error_px)
            reanchored_previous_error_px.append(
                _pixel_error(np.asarray(r0_previous) - np.asarray(measured_previous_value), origin.previous_info)
            )
            f0_delta = np.asarray(physical_current_value) - np.asarray(physical_previous_value)
            r0_f0_disagreement_px.append(_pixel_error(r0_delta - f0_delta, origin.previous_info))
            endpoint_pair_count += 1

        runtime_points = origin.current_points_camera
        runtime_origin = origin.current_pose.tvec_camera_deck.reshape(3)
        dt_s = origin.current_time_s - origin.previous_time_s
        endpoint_inputs = {
            "C0": (tuple(measured_previous), tuple(measured_current)),
            "F0": (physical_previous, physical_current),
            "R0": (tuple(reanchored_previous), tuple(measured_current)),
        }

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

        for name, (previous_values, current_values) in endpoint_inputs.items():
            candidate = visual_interaction.custom_geometry_branch_candidate(
                measurement_time_s=origin.current_time_s,
                current_points_camera=runtime_points,
                board_origin_camera=runtime_origin,
                previous_normalized=previous_values,
                current_normalized=current_values,
                dt_s=dt_s,
                camera_twist=c0_twist,
            )
            if candidate is None:
                failures["branch_solve"][name] += 1
                continue
            branches[name].append(candidate)
            if name == "C0":
                c0_max_time_mismatch = max(c0_max_time_mismatch, abs(candidate.measurement_time_s - c0_ref.measurement_time_s))
                c0_max_velocity_mismatch = max(
                    c0_max_velocity_mismatch,
                    float(np.linalg.norm(np.asarray(candidate.velocity_ned_mps) - np.asarray(c0_ref.velocity_ned_mps))),
                )
            elif name == "F0":
                f0_max_time_mismatch = max(f0_max_time_mismatch, abs(candidate.measurement_time_s - f0_ref.measurement_time_s))
                f0_max_velocity_mismatch = max(
                    f0_max_velocity_mismatch,
                    float(np.linalg.norm(np.asarray(candidate.velocity_ned_mps) - np.asarray(f0_ref.velocity_ned_mps))),
                )

    baseline_count = len(b0_candidates)
    c0_score = tracked_oracle.score_branch(branches["C0"], deck_truth, baseline_count)
    f0_score = _score_branch(branches["F0"], deck_truth, baseline_count, float(c0_score["horizontal_velocity_rmse_mps"]))
    r0_score = _score_branch(branches["R0"], deck_truth, baseline_count, float(c0_score["horizontal_velocity_rmse_mps"]))

    f0_diff_summary = _vector_norm_summary(f0_differential_px)
    r0_diff_summary = _vector_norm_summary(r0_differential_px)
    f0_replay = bool(
        len(branches["F0"]) == len(f0_reference) == EXPECTED_COUNT
        and f0_max_time_mismatch <= PROVENANCE_TOLERANCE
        and f0_max_velocity_mismatch <= PROVENANCE_TOLERANCE
        and _metric_replay_pass(f0_score, F0_EXPECTED_RMSE_MPS, F0_EXPECTED_P95_MPS)
    )
    c0_replay = bool(
        len(branches["C0"]) == len(c0_reference) == EXPECTED_COUNT
        and c0_max_time_mismatch <= PROVENANCE_TOLERANCE
        and c0_max_velocity_mismatch <= PROVENANCE_TOLERANCE
        and _metric_replay_pass(c0_score, C0_EXPECTED_RMSE_MPS, C0_EXPECTED_P95_MPS)
    )
    differential_replay = bool(
        endpoint_pair_count == EXPECTED_ENDPOINT_PAIR_COUNT
        and f0_diff_summary["rms"] is not None
        and abs(float(f0_diff_summary["rms"]) - F0_DIFFERENTIAL_RMS_PX) <= PROVENANCE_TOLERANCE
        and f0_diff_summary["p95"] is not None
        and abs(float(f0_diff_summary["p95"]) - F0_DIFFERENTIAL_P95_PX) <= PROVENANCE_TOLERANCE
    )
    current_anchor_max = max(current_anchor_errors) if current_anchor_errors else math.inf
    provenance_ok = bool(
        b0_replay["passed"]
        and b0_aggregate["passed"]
        and c0_replay
        and f0_replay
        and differential_replay
        and current_anchor_max <= CURRENT_ANCHOR_TOLERANCE
    )

    coverages = {name: len(values) / baseline_count if baseline_count else 0.0 for name, values in branches.items()}
    source_ok = bool(
        frame_validation.get("passed", False)
        and coverages["R0"] >= MIN_COVERAGE
        and failures["nonfinite_transform"] == 0
        and failures["reanchor_projection"] == 0
    )
    f0_positive = bool(f0_score["absolute_quality_pass"] and f0_score["material_recovery_pass"])
    r0_model_ok = bool(r0_score["absolute_quality_pass"] and r0_score["material_recovery_pass"])
    reanchor_material = reanchor_material_recovery_pass(
        float(r0_diff_summary["rms"]) if r0_diff_summary["rms"] is not None else None,
        float(f0_diff_summary["rms"]) if f0_diff_summary["rms"] is not None else None,
    )
    conclusion = classify(provenance_ok, source_ok, f0_positive, r0_model_ok, reanchor_material)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_gates": {
            "min_r0_candidate_coverage": MIN_COVERAGE,
            "current_anchor_tolerance_normalized": CURRENT_ANCHOR_TOLERANCE,
            "differential_ratio_gate": DIFFERENTIAL_RATIO_GATE,
            "differential_decrease_gate_px": DIFFERENTIAL_DECREASE_GATE_PX,
        },
        "b0_replay": b0_replay,
        "b0_aggregate": b0_aggregate,
        "provenance": {
            "c0_replay_pass": c0_replay,
            "f0_replay_pass": f0_replay,
            "f0_differential_replay_pass": differential_replay,
            "c0_max_time_error_s": c0_max_time_mismatch,
            "c0_max_velocity_error_mps": c0_max_velocity_mismatch,
            "f0_max_time_error_s": f0_max_time_mismatch,
            "f0_max_velocity_error_mps": f0_max_velocity_mismatch,
            "endpoint_pair_count": endpoint_pair_count,
            "current_anchor_max_normalized_error": current_anchor_max,
            "passed": provenance_ok,
        },
        "native_gt_frame_validation": frame_validation,
        "candidate_coverage": coverages,
        "failure_counts": failures,
        "differential_statistics": {
            "absolute_physical_f0_normalized": _vector_norm_summary(f0_differential_norm),
            "absolute_physical_f0_pixel": f0_diff_summary,
            "reanchored_r0_normalized": _vector_norm_summary(r0_differential_norm),
            "reanchored_r0_pixel": r0_diff_summary,
            "r0_vs_f0_pixel": _vector_norm_summary(r0_f0_disagreement_px),
            "reanchored_previous_vs_measured_previous_pixel": _vector_norm_summary(reanchored_previous_error_px),
            "r0_over_f0_rms_ratio": (
                float(r0_diff_summary["rms"]) / float(f0_diff_summary["rms"])
                if r0_diff_summary["rms"] is not None and f0_diff_summary["rms"] not in (None, 0.0)
                else None
            ),
            "f0_minus_r0_rms_px": (
                float(f0_diff_summary["rms"]) - float(r0_diff_summary["rms"])
                if r0_diff_summary["rms"] is not None and f0_diff_summary["rms"] is not None
                else None
            ),
            "material_recovery_pass": reanchor_material,
        },
        "scores": {"C0": c0_score, "F0": f0_score, "R0": r0_score},
        "source_pass": source_ok,
        "absolute_positive_control_pass": f0_positive,
        "relative_motion_model_pass": r0_model_ok,
        "reanchor_material_pass": reanchor_material,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnose current-anchor relative-motion visual-flow re-anchoring.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    hard_failures = {
        PROVENANCE_MISMATCH,
        SOURCE_INSUFFICIENT,
        ABSOLUTE_POSITIVE_CONTROL_FAILED,
        RELATIVE_MOTION_MODEL_FAILED,
    }
    return 2 if result["conclusion"] in hard_failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
