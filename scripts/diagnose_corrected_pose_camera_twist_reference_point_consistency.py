#!/usr/bin/env python3
"""Diagnose corrected pose-origin and native camera-twist reference-point consistency offline."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_absolute_projection_deck_camera_relative_pose_decomposition as absolute
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import diagnose_instantaneous_physical_camera_visual_interaction_decomposition as visual_interaction
import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as linear_oracle
import diagnose_instantaneous_visual_flow_current_anchor_relative_motion_reanchor as reanchor
import diagnose_instantaneous_visual_flow_detector_vs_klt_differential_flow as detector_diag
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked_oracle
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import evaluate_tracked_board_optical_flow_deck_velocity as tracked
import qualify_offline_gt_pose_origin_alignment_oracle as alignment
from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_raw_image_multiframe_planar_board_twist import (
    BoardCalibration,
    board_marker_object_corners,
    quaternion_to_rotation_matrix,
)

BODY_ORIGIN_SHIFT_FRD_M = np.array([0.0, 0.0, -0.24], dtype=np.float64)
CAMERA_TRANSLATION_FRD_M = np.array([0.0, 0.0, 0.14], dtype=np.float64)
MODEL_TO_CAMERA_FRD_M = BODY_ORIGIN_SHIFT_FRD_M + CAMERA_TRANSLATION_FRD_M

EXPECTED_ORIGIN_COUNT = 982
EXPECTED_IDENTITY_COUNT = 15536
EXPECTED_ALIGNED_DETECTOR_RMS_PX = 0.7886220059568877
EXPECTED_F0_PREDECESSOR_RMSE_MPS = 0.07322382042964068
EXPECTED_F0_PREDECESSOR_P95_MPS = 0.12083053957385854
EXPECTED_R0_PREDECESSOR_RMSE_MPS = 0.06361002723911685
EXPECTED_R0_PREDECESSOR_P95_MPS = 0.10839151515111482
EXPECTED_F0_ALIGNED_RMSE_MPS = 0.12921179515562436
EXPECTED_F0_ALIGNED_P95_MPS = 0.2052795875814653
EXPECTED_R0_ALIGNED_RMSE_MPS = 0.12946320182563573
EXPECTED_R0_ALIGNED_P95_MPS = 0.20527689801899665
PROVENANCE_TOLERANCE = 1.0e-9
EQUIVALENCE_TOLERANCE_MPS = 1.0e-12
MIN_COVERAGE = 0.99
PHYSICAL_RMSE_GATE_MPS = 0.05
PHYSICAL_P95_GATE_MPS = 0.08
MATERIAL_RATIO_GATE = 0.50
MATERIAL_DECREASE_GATE_MPS = 0.02
DOWNSTREAM_MATERIAL_RATIO_GATE = 0.80
DOWNSTREAM_MATERIAL_DECREASE_GATE_MPS = 0.02

PROVENANCE_MISMATCH = "CORRECTED_POSE_TWIST_REFERENCE_POINT_PROVENANCE_MISMATCH"
HYPOTHESIS_NOT_SUPPORTED = "CORRECTED_POSE_TWIST_REFERENCE_POINT_HYPOTHESIS_NOT_SUPPORTED"
NOT_DOWNSTREAM_DOMINANT = "CORRECTED_POSE_TWIST_REFERENCE_POINT_NOT_DOWNSTREAM_DOMINANT"
PARTIAL_RECOVERY = "CORRECTED_POSE_TWIST_REFERENCE_POINT_PARTIAL_DOWNSTREAM_RECOVERY"
DOMINANT_REPAIRED = "CORRECTED_POSE_TWIST_REFERENCE_POINT_MISMATCH_DOMINANT_AND_REPAIRED_OFFLINE_ORACLE"


def shift_point_velocity(
    velocity_origin_ned_mps: Sequence[float],
    rotation_ned_body: np.ndarray,
    angular_velocity_body_frd_radps: Sequence[float],
    point_offset_body_frd_m: Sequence[float],
) -> np.ndarray:
    """Shift a rigid-point linear velocity from one body-fixed origin to another."""

    velocity = np.asarray(velocity_origin_ned_mps, dtype=np.float64).reshape(3)
    rotation = np.asarray(rotation_ned_body, dtype=np.float64).reshape(3, 3)
    omega = np.asarray(angular_velocity_body_frd_radps, dtype=np.float64).reshape(3)
    offset = np.asarray(point_offset_body_frd_m, dtype=np.float64).reshape(3)
    result = velocity + rotation @ np.cross(omega, offset)
    if not np.all(np.isfinite(result)):
        raise ValueError("nonfinite shifted point velocity")
    return result


def physical_consistency_pass(rmse_mps: float | None, p95_mps: float | None) -> bool:
    return bool(
        rmse_mps is not None
        and p95_mps is not None
        and math.isfinite(float(rmse_mps))
        and math.isfinite(float(p95_mps))
        and float(rmse_mps) <= PHYSICAL_RMSE_GATE_MPS
        and float(p95_mps) <= PHYSICAL_P95_GATE_MPS
    )


def material_recovery_pass(candidate_rmse_mps: float | None, baseline_rmse_mps: float | None) -> bool:
    if candidate_rmse_mps is None or baseline_rmse_mps is None:
        return False
    candidate = float(candidate_rmse_mps)
    baseline = float(baseline_rmse_mps)
    if not math.isfinite(candidate) or not math.isfinite(baseline) or baseline <= 0.0:
        return False
    return bool(
        candidate / baseline <= MATERIAL_RATIO_GATE
        and baseline - candidate >= MATERIAL_DECREASE_GATE_MPS
    )


def downstream_material_recovery_pass(
    candidate_rmse_mps: float | None, baseline_rmse_mps: float | None
) -> bool:
    if candidate_rmse_mps is None or baseline_rmse_mps is None:
        return False
    candidate = float(candidate_rmse_mps)
    baseline = float(baseline_rmse_mps)
    if not math.isfinite(candidate) or not math.isfinite(baseline) or baseline <= 0.0:
        return False
    return bool(
        candidate / baseline <= DOWNSTREAM_MATERIAL_RATIO_GATE
        and baseline - candidate >= DOWNSTREAM_MATERIAL_DECREASE_GATE_MPS
    )


def classify(
    provenance_ok: bool,
    hypothesis_ok: bool,
    downstream_material_ok: bool,
    downstream_absolute_ok: bool,
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not hypothesis_ok:
        return HYPOTHESIS_NOT_SUPPORTED
    if not downstream_material_ok:
        return NOT_DOWNSTREAM_DOMINANT
    if not downstream_absolute_ok:
        return PARTIAL_RECOVERY
    return DOMINANT_REPAIRED


def _summary(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return {"count": 0, "mean": None, "rms": None, "p95": None, "max": None}
    array = np.asarray(values, dtype=np.float64)
    return {
        "count": int(array.size),
        "mean": float(np.mean(array)),
        "rms": float(math.sqrt(float(np.mean(array * array)))),
        "p95": float(np.quantile(np.abs(array), 0.95)),
        "max": float(np.max(np.abs(array))),
    }


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


def _point_position(sample: audit.GtSample, offset_frd_m: Sequence[float]) -> np.ndarray:
    rotation = quaternion_to_rotation_matrix(sample.orientation_ned_frd_wxyz)
    return np.asarray(sample.position_ned_m, dtype=np.float64) + rotation @ np.asarray(
        offset_frd_m, dtype=np.float64
    )


def _horizontal_error(first: Sequence[float], second: Sequence[float]) -> float:
    return float(
        np.linalg.norm(
            np.asarray(first, dtype=np.float64).reshape(3)[:2]
            - np.asarray(second, dtype=np.float64).reshape(3)[:2]
        )
    )


def qualify_reference_point_velocity(samples: Sequence[audit.GtSample]) -> dict[str, Any]:
    native_o_errors: list[float] = []
    aligned_b_uncorrected_errors: list[float] = []
    aligned_b_corrected_errors: list[float] = []
    aligned_camera_corrected_errors: list[float] = []
    cross_term_horizontal: list[float] = []
    direct_equivalence_errors: list[float] = []
    spans: list[float] = []

    for index in range(1, len(samples) - 1):
        previous = samples[index - 1]
        current = samples[index]
        following = samples[index + 1]
        dt = following.sample_time_s - previous.sample_time_s
        if dt <= 0.0:
            continue
        spans.append(dt)
        fd_o = (
            np.asarray(following.position_ned_m, dtype=np.float64)
            - np.asarray(previous.position_ned_m, dtype=np.float64)
        ) / dt
        fd_b = (
            _point_position(following, BODY_ORIGIN_SHIFT_FRD_M)
            - _point_position(previous, BODY_ORIGIN_SHIFT_FRD_M)
        ) / dt
        fd_c = (
            _point_position(following, MODEL_TO_CAMERA_FRD_M)
            - _point_position(previous, MODEL_TO_CAMERA_FRD_M)
        ) / dt

        rotation = quaternion_to_rotation_matrix(current.orientation_ned_frd_wxyz)
        velocity_o = np.asarray(current.body_velocity_ned_mps, dtype=np.float64)
        omega = np.asarray(current.angular_velocity_body_frd_radps, dtype=np.float64)
        velocity_b = shift_point_velocity(
            velocity_o, rotation, omega, BODY_ORIGIN_SHIFT_FRD_M
        )
        velocity_camera_via_body = shift_point_velocity(
            velocity_b, rotation, omega, CAMERA_TRANSLATION_FRD_M
        )
        velocity_camera_direct = shift_point_velocity(
            velocity_o, rotation, omega, MODEL_TO_CAMERA_FRD_M
        )

        native_o_errors.append(_horizontal_error(fd_o, velocity_o))
        aligned_b_uncorrected_errors.append(_horizontal_error(fd_b, velocity_o))
        aligned_b_corrected_errors.append(_horizontal_error(fd_b, velocity_b))
        aligned_camera_corrected_errors.append(_horizontal_error(fd_c, velocity_camera_direct))
        cross_term_horizontal.append(float(np.linalg.norm((velocity_b - velocity_o)[:2])))
        direct_equivalence_errors.append(
            float(np.linalg.norm(velocity_camera_via_body - velocity_camera_direct))
        )

    summaries = {
        "native_pose_fd_vs_native_linear": _summary(native_o_errors),
        "aligned_body_fd_vs_uncorrected_native_linear": _summary(aligned_b_uncorrected_errors),
        "aligned_body_fd_vs_corrected_body_linear": _summary(aligned_b_corrected_errors),
        "aligned_camera_fd_vs_corrected_camera_linear": _summary(aligned_camera_corrected_errors),
        "body_origin_cross_term_horizontal_mps": _summary(cross_term_horizontal),
        "body_then_camera_vs_direct_camera_mps": _summary(direct_equivalence_errors),
        "central_difference_span_s": _summary(spans),
    }
    corrected_body = summaries["aligned_body_fd_vs_corrected_body_linear"]
    uncorrected_body = summaries["aligned_body_fd_vs_uncorrected_native_linear"]
    corrected_camera = summaries["aligned_camera_fd_vs_corrected_camera_linear"]
    physical_ok = bool(
        physical_consistency_pass(corrected_body["rms"], corrected_body["p95"])
        and physical_consistency_pass(corrected_camera["rms"], corrected_camera["p95"])
        and summaries["body_then_camera_vs_direct_camera_mps"]["max"] is not None
        and float(summaries["body_then_camera_vs_direct_camera_mps"]["max"])
        <= EQUIVALENCE_TOLERANCE_MPS
    )
    material_ok = material_recovery_pass(corrected_body["rms"], uncorrected_body["rms"])
    return {
        "sample_count": len(samples),
        "summaries": summaries,
        "corrected_physical_consistency_pass": physical_ok,
        "body_reference_point_material_recovery_pass": material_ok,
        "passed": bool(physical_ok and material_ok),
    }


def _metric_replay_pass(score: dict[str, Any], expected_rmse: float, expected_p95: float) -> bool:
    return bool(
        int(score.get("candidate_count", -1)) == EXPECTED_ORIGIN_COUNT
        and score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - expected_rmse) <= PROVENANCE_TOLERANCE
        and score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - expected_p95) <= PROVENANCE_TOLERANCE
        and score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"])) <= PROVENANCE_TOLERANCE
    )


def _build_candidate(
    *,
    origin: Any,
    previous_normalized: Sequence[np.ndarray],
    current_normalized: Sequence[np.ndarray],
    camera_twist: instant.CameraTwist,
) -> tracked_oracle.BranchCandidate | None:
    return visual_interaction.custom_geometry_branch_candidate(
        measurement_time_s=origin.current_time_s,
        current_points_camera=origin.current_points_camera,
        board_origin_camera=origin.current_pose.tvec_camera_deck.reshape(3),
        previous_normalized=previous_normalized,
        current_normalized=current_normalized,
        dt_s=origin.current_time_s - origin.previous_time_s,
        camera_twist=camera_twist,
    )


def evaluate(episode_root: Path) -> dict[str, Any]:
    runtime = alignment._generate_runtime_origins_with_motion_support(episode_root)
    origins = runtime["origins"]
    native = audit.load_gt_vlp_mapper_support(episode_root, gt_topic=reanchor.NATIVE_GT_TOPIC)
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    q0 = qualify_reference_point_velocity(gt_samples)
    deck_pose_truth, _legacy_uav_truth = load_pose_oracles(episode_root)
    deck_velocity_truth = instant.baseline.load_deck_truth(episode_root)
    calibrations: list[BoardCalibration] = runtime["calibrations"]
    calibration_map = {item.marker_id: item for item in calibrations}
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    camera_orientation = runtime["camera_orientation"]
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation)
    camera_translation_contract_error = float(
        np.linalg.norm(camera_translation - CAMERA_TRANSLATION_FRD_M)
    )

    branch_names = (
        "F0_predecessor",
        "R0_predecessor",
        "F0_aligned_U0",
        "R0_aligned_U0",
        "F0_aligned_B0",
        "R0_aligned_B0",
        "F0_aligned_C0",
        "R0_aligned_C0",
    )
    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {name: [] for name in branch_names}
    branch_failures = {name: 0 for name in branch_names}
    aligned_detector_records: list[tuple[float, float]] = []
    identity_count = 0
    absolute_supported_origins = 0
    body_direct_camera_velocity_max_error = 0.0
    corrected_branch_velocity_max_error = 0.0
    failures = {
        "missing_native_gt": 0,
        "missing_deck_gt": 0,
        "detector_identity": 0,
        "missing_calibration": 0,
        "projection": 0,
        "measured_endpoint": 0,
        "geometry_or_transform": 0,
        "twist": 0,
    }

    for rich in origins:
        origin = rich.origin
        gt_current_result = camera_interaction.interpolate_native_gt_sample_strict(
            gt_samples, origin.current_time_s
        )
        gt_previous_result = camera_interaction.interpolate_native_gt_sample_strict(
            gt_samples, origin.previous_time_s
        )
        if gt_current_result is None or gt_previous_result is None:
            failures["missing_native_gt"] += 1
            continue
        gt_current = gt_current_result[0]
        gt_previous = gt_previous_result[0]
        native_current = _native_pose(gt_current)
        native_previous = _native_pose(gt_previous)
        aligned_current = alignment.align_native_pose_origin(native_current)
        aligned_previous = alignment.align_native_pose_origin(native_previous)
        deck_current = interpolate_ground_truth_pose(deck_pose_truth, origin.current_time_s)
        deck_previous = interpolate_ground_truth_pose(deck_pose_truth, origin.previous_time_s)
        if deck_current is None or deck_previous is None:
            failures["missing_deck_gt"] += 1
            continue

        native_current_camera_position, native_current_camera_rotation = ground_truth_camera_pose(
            native_current, camera_translation, camera_orientation
        )
        native_previous_camera_position, native_previous_camera_rotation = ground_truth_camera_pose(
            native_previous, camera_translation, camera_orientation
        )
        aligned_current_camera_position, aligned_current_camera_rotation = ground_truth_camera_pose(
            aligned_current, camera_translation, camera_orientation
        )
        aligned_previous_camera_position, aligned_previous_camera_rotation = ground_truth_camera_pose(
            aligned_previous, camera_translation, camera_orientation
        )
        deck_current_rotation = quaternion_to_rotation_matrix(deck_current.orientation_wxyz)
        deck_previous_rotation = quaternion_to_rotation_matrix(deck_previous.orientation_wxyz)

        current_matches = detector_diag.match_current_detector_seeds(
            origin.tracks, origin.current_detector_seeds
        )
        if (
            current_matches.missing_identity_count != 0
            or current_matches.duplicate_identity_count != 0
            or len(current_matches.matches) != len(origin.tracks)
        ):
            failures["detector_identity"] += 1
            continue
        aligned_relative = reanchor.deck_to_camera_transform(
            aligned_current_camera_position,
            aligned_current_camera_rotation,
            deck_current.position_ned,
            deck_current_rotation,
        )
        absolute_ok = True
        for match in current_matches.matches:
            calibration = calibration_map.get(match.track.marker_id)
            if calibration is None:
                failures["missing_calibration"] += 1
                absolute_ok = False
                break
            point_deck = np.asarray(
                board_marker_object_corners(calibration)[match.track.corner_index], dtype=np.float64
            )
            try:
                pixel = absolute._project_board_corner_pixel(
                    aligned_relative, point_deck, origin.current_info
                )
            except ValueError:
                failures["projection"] += 1
                absolute_ok = False
                break
            aligned_detector_records.append(
                (
                    origin.current_time_s,
                    float(np.linalg.norm(pixel - np.asarray(match.current_detector_pixel_px))),
                )
            )
            identity_count += 1
        if absolute_ok:
            absolute_supported_origins += 1

        try:
            native_previous_points, _ = visual_interaction.physical_current_geometry(
                origin.tracks,
                calibrations,
                deck_previous,
                native_previous_camera_position,
                native_previous_camera_rotation,
            )
            native_current_points, _ = visual_interaction.physical_current_geometry(
                origin.tracks,
                calibrations,
                deck_current,
                native_current_camera_position,
                native_current_camera_rotation,
            )
            aligned_previous_points, _ = visual_interaction.physical_current_geometry(
                origin.tracks,
                calibrations,
                deck_previous,
                aligned_previous_camera_position,
                aligned_previous_camera_rotation,
            )
            aligned_current_points, _ = visual_interaction.physical_current_geometry(
                origin.tracks,
                calibrations,
                deck_current,
                aligned_current_camera_position,
                aligned_current_camera_rotation,
            )
            mapping_native = reanchor.current_to_previous_deck_relative_mapping(
                previous_camera_position_ned=native_previous_camera_position,
                previous_rotation_ned_camera=native_previous_camera_rotation,
                previous_deck_position_ned=deck_previous.position_ned,
                previous_rotation_ned_deck=deck_previous_rotation,
                current_camera_position_ned=native_current_camera_position,
                current_rotation_ned_camera=native_current_camera_rotation,
                current_deck_position_ned=deck_current.position_ned,
                current_rotation_ned_deck=deck_current_rotation,
            )
            mapping_aligned = reanchor.current_to_previous_deck_relative_mapping(
                previous_camera_position_ned=aligned_previous_camera_position,
                previous_rotation_ned_camera=aligned_previous_camera_rotation,
                previous_deck_position_ned=deck_previous.position_ned,
                previous_rotation_ned_deck=deck_previous_rotation,
                current_camera_position_ned=aligned_current_camera_position,
                current_rotation_ned_camera=aligned_current_camera_rotation,
                current_deck_position_ned=deck_current.position_ned,
                current_rotation_ned_deck=deck_current_rotation,
            )
            native_previous_normalized = tuple(
                instant.normalized_projection(point) for point in native_previous_points
            )
            native_current_normalized = tuple(
                instant.normalized_projection(point) for point in native_current_points
            )
            aligned_previous_normalized = tuple(
                instant.normalized_projection(point) for point in aligned_previous_points
            )
            aligned_current_normalized = tuple(
                instant.normalized_projection(point) for point in aligned_current_points
            )
        except ValueError:
            failures["geometry_or_transform"] += 1
            continue

        measured_current: list[np.ndarray] = []
        native_r0_previous: list[np.ndarray] = []
        aligned_r0_previous: list[np.ndarray] = []
        measured_ok = True
        try:
            for index, track in enumerate(origin.tracks):
                current_value = tracked.undistort_pixel(track.current_pixel_px, origin.current_info)
                if current_value is None:
                    measured_ok = False
                    break
                measured_current.append(current_value)
                native_r0_previous.append(
                    reanchor.build_reanchored_endpoints(
                        origin.current_points_camera[index], mapping_native
                    ).previous_normalized
                )
                aligned_r0_previous.append(
                    reanchor.build_reanchored_endpoints(
                        origin.current_points_camera[index], mapping_aligned
                    ).previous_normalized
                )
        except ValueError:
            measured_ok = False
        if not measured_ok:
            failures["measured_endpoint"] += 1
            continue

        try:
            # Native GT linear velocity follows the native pose origin O. Build the old U0
            # camera velocity and the corrected O->B->C / O->C velocities explicitly.
            rotation_ned_body = quaternion_to_rotation_matrix(
                gt_current.orientation_ned_frd_wxyz
            )
            rotation_ned_camera = rotation_ned_body @ rotation_body_camera
            omega_body = np.asarray(
                gt_current.angular_velocity_body_frd_radps, dtype=np.float64
            )
            omega_camera = rotation_body_camera.T @ omega_body
            velocity_o = np.asarray(gt_current.body_velocity_ned_mps, dtype=np.float64)
            u0_velocity = shift_point_velocity(
                velocity_o, rotation_ned_body, omega_body, CAMERA_TRANSLATION_FRD_M
            )
            velocity_b = shift_point_velocity(
                velocity_o, rotation_ned_body, omega_body, BODY_ORIGIN_SHIFT_FRD_M
            )
            corrected_via_body = shift_point_velocity(
                velocity_b, rotation_ned_body, omega_body, CAMERA_TRANSLATION_FRD_M
            )
            corrected_direct = shift_point_velocity(
                velocity_o, rotation_ned_body, omega_body, MODEL_TO_CAMERA_FRD_M
            )
            body_direct_camera_velocity_max_error = max(
                body_direct_camera_velocity_max_error,
                float(np.linalg.norm(corrected_via_body - corrected_direct)),
            )
            u0_twist = instant.CameraTwist(rotation_ned_camera, u0_velocity, omega_camera)
            b0_twist = instant.CameraTwist(
                rotation_ned_camera, corrected_via_body, omega_camera
            )
            c0_twist = instant.CameraTwist(
                rotation_ned_camera, corrected_direct, omega_camera
            )
        except ValueError:
            failures["twist"] += 1
            continue

        endpoint_inputs = {
            "F0_predecessor": (
                native_previous_normalized,
                native_current_normalized,
                u0_twist,
            ),
            "R0_predecessor": (tuple(native_r0_previous), tuple(measured_current), u0_twist),
            "F0_aligned_U0": (
                aligned_previous_normalized,
                aligned_current_normalized,
                u0_twist,
            ),
            "R0_aligned_U0": (tuple(aligned_r0_previous), tuple(measured_current), u0_twist),
            "F0_aligned_B0": (
                aligned_previous_normalized,
                aligned_current_normalized,
                b0_twist,
            ),
            "R0_aligned_B0": (tuple(aligned_r0_previous), tuple(measured_current), b0_twist),
            "F0_aligned_C0": (
                aligned_previous_normalized,
                aligned_current_normalized,
                c0_twist,
            ),
            "R0_aligned_C0": (tuple(aligned_r0_previous), tuple(measured_current), c0_twist),
        }
        candidate_values: dict[str, tracked_oracle.BranchCandidate] = {}
        for name, (previous_values, current_values, twist) in endpoint_inputs.items():
            candidate = _build_candidate(
                origin=origin,
                previous_normalized=previous_values,
                current_normalized=current_values,
                camera_twist=twist,
            )
            if candidate is None:
                branch_failures[name] += 1
                continue
            branches[name].append(candidate)
            candidate_values[name] = candidate
        for stem in ("F0", "R0"):
            b_name = f"{stem}_aligned_B0"
            c_name = f"{stem}_aligned_C0"
            if b_name in candidate_values and c_name in candidate_values:
                corrected_branch_velocity_max_error = max(
                    corrected_branch_velocity_max_error,
                    float(
                        np.linalg.norm(
                            np.asarray(candidate_values[b_name].velocity_ned_mps)
                            - np.asarray(candidate_values[c_name].velocity_ned_mps)
                        )
                    ),
                )

    baseline_count = len(origins)
    branch_scores = {
        name: tracked_oracle.score_branch(values, deck_velocity_truth, baseline_count)
        for name, values in branches.items()
    }
    branch_coverages = {
        name: len(values) / baseline_count if baseline_count else 0.0
        for name, values in branches.items()
    }
    aligned_detector_score = absolute._score_pixel_errors(aligned_detector_records)

    predecessor_replay = bool(
        _metric_replay_pass(
            branch_scores["F0_predecessor"],
            EXPECTED_F0_PREDECESSOR_RMSE_MPS,
            EXPECTED_F0_PREDECESSOR_P95_MPS,
        )
        and _metric_replay_pass(
            branch_scores["R0_predecessor"],
            EXPECTED_R0_PREDECESSOR_RMSE_MPS,
            EXPECTED_R0_PREDECESSOR_P95_MPS,
        )
        and _metric_replay_pass(
            branch_scores["F0_aligned_U0"],
            EXPECTED_F0_ALIGNED_RMSE_MPS,
            EXPECTED_F0_ALIGNED_P95_MPS,
        )
        and _metric_replay_pass(
            branch_scores["R0_aligned_U0"],
            EXPECTED_R0_ALIGNED_RMSE_MPS,
            EXPECTED_R0_ALIGNED_P95_MPS,
        )
    )
    provenance_ok = bool(
        len(origins) == EXPECTED_ORIGIN_COUNT
        and absolute_supported_origins == EXPECTED_ORIGIN_COUNT
        and identity_count == EXPECTED_IDENTITY_COUNT
        and aligned_detector_score.get("rms_px") is not None
        and abs(float(aligned_detector_score["rms_px"]) - EXPECTED_ALIGNED_DETECTOR_RMS_PX)
        <= PROVENANCE_TOLERANCE
        and frame_validation.get("passed", False)
        and predecessor_replay
        and camera_translation_contract_error <= EQUIVALENCE_TOLERANCE_MPS
        and all(value == 0 for value in branch_failures.values())
    )

    corrected_material: dict[str, bool] = {}
    corrected_absolute: dict[str, bool] = {}
    for stem in ("F0", "R0"):
        u0 = branch_scores[f"{stem}_aligned_U0"]
        b0 = branch_scores[f"{stem}_aligned_B0"]
        corrected_material[stem] = downstream_material_recovery_pass(
            b0.get("horizontal_velocity_rmse_mps"), u0.get("horizontal_velocity_rmse_mps")
        )
        corrected_absolute[stem] = bool(
            branch_coverages[f"{stem}_aligned_B0"] >= MIN_COVERAGE
            and linear_oracle.absolute_quality_pass(b0)
        )
    b0_c0_equivalent = bool(
        body_direct_camera_velocity_max_error <= EQUIVALENCE_TOLERANCE_MPS
        and corrected_branch_velocity_max_error <= EQUIVALENCE_TOLERANCE_MPS
    )
    hypothesis_ok = bool(q0["passed"] and b0_c0_equivalent)
    downstream_material_ok = bool(all(corrected_material.values()))
    downstream_absolute_ok = bool(all(corrected_absolute.values()))
    conclusion = classify(
        provenance_ok,
        hypothesis_ok,
        downstream_material_ok,
        downstream_absolute_ok,
    )

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_offsets": {
            "body_origin_shift_frd_m": BODY_ORIGIN_SHIFT_FRD_M.tolist(),
            "camera_translation_frd_m": CAMERA_TRANSLATION_FRD_M.tolist(),
            "model_to_camera_frd_m": MODEL_TO_CAMERA_FRD_M.tolist(),
        },
        "frozen_gates": {
            "physical_rmse_gate_mps": PHYSICAL_RMSE_GATE_MPS,
            "physical_p95_gate_mps": PHYSICAL_P95_GATE_MPS,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": MATERIAL_DECREASE_GATE_MPS,
            "downstream_material_ratio_gate": DOWNSTREAM_MATERIAL_RATIO_GATE,
            "downstream_material_decrease_gate_mps": DOWNSTREAM_MATERIAL_DECREASE_GATE_MPS,
            "min_coverage": MIN_COVERAGE,
        },
        "provenance": {
            "origin_count": len(origins),
            "absolute_supported_origin_count": absolute_supported_origins,
            "identity_count": identity_count,
            "aligned_detector_replay": aligned_detector_score,
            "native_gt_frame_validation": frame_validation,
            "predecessor_replay_pass": predecessor_replay,
            "camera_translation_contract_error_m": camera_translation_contract_error,
            "branch_failures": branch_failures,
            "passed": provenance_ok,
        },
        "reference_point_velocity_qualification": q0,
        "camera_velocity_equivalence": {
            "body_then_camera_vs_direct_max_error_mps": body_direct_camera_velocity_max_error,
            "B0_vs_C0_candidate_velocity_max_error_mps": corrected_branch_velocity_max_error,
            "passed": b0_c0_equivalent,
        },
        "downstream": {
            "candidate_coverage": branch_coverages,
            "scores": branch_scores,
            "material_recovery": corrected_material,
            "absolute_quality": corrected_absolute,
            "material_pass": downstream_material_ok,
            "absolute_pass": downstream_absolute_ok,
        },
        "failure_counts": failures,
        "hypothesis_pass": hypothesis_ok,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Diagnose corrected pose-origin and native twist reference-point consistency."
    )
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, HYPOTHESIS_NOT_SUPPORTED} else 0


if __name__ == "__main__":
    raise SystemExit(main())
