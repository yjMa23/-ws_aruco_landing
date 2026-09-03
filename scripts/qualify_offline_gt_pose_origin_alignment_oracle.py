#!/usr/bin/env python3
"""Qualify an offline native-GT pose-origin alignment and downstream physical oracles."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_absolute_projection_deck_camera_relative_pose_decomposition as absolute
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import diagnose_instantaneous_physical_camera_visual_interaction_decomposition as visual_interaction
import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as linear_oracle
import diagnose_instantaneous_visual_flow_current_anchor_relative_motion_reanchor as reanchor
import diagnose_instantaneous_visual_flow_detector_vs_klt_differential_flow as detector_diag
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked_oracle
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import evaluate_tracked_board_optical_flow_deck_velocity as tracked
from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration, board_marker_object_corners, quaternion_to_rotation_matrix

BODY_ORIGIN_SHIFT_FRD_M = np.array([0.0, 0.0, -0.24], dtype=np.float64)
EXPECTED_NATIVE_RELATIVE_Z_RMS_M = 0.24574033240929496
EXPECTED_PREDECESSOR_R0_RMSE_MPS = 0.0636100272
EXPECTED_PREDECESSOR_R0_P95_MPS = 0.1083915152
EXPECTED_PREDECESSOR_R0_WORST_MPS = 0.0723930710
PROVENANCE_TOLERANCE = 1.0e-9
SEMANTIC_TOLERANCE = 1.0e-12
MIN_COVERAGE = 0.99
ALIGNMENT_POSITION_NORM_RMS_GATE_M = 0.05
ALIGNMENT_Z_RMS_GATE_M = 0.01
ALIGNMENT_ORIENTATION_RMS_GATE_RAD = 0.002
ALIGNMENT_RATIO_GATE = 0.25
ABSOLUTE_RMS_GATE_PX = 1.0
ABSOLUTE_P95_GATE_PX = 2.0
ABSOLUTE_WORST_BLOCK_GATE_PX = 1.5

PROVENANCE_MISMATCH = "OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_PROVENANCE_MISMATCH"
ALIGNMENT_NOT_SUPPORTED = "OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_CONTRACT_NOT_SUPPORTED"
ABSOLUTE_NOT_QUALIFIED = "OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_SUPPORTED_ABSOLUTE_ORACLE_NOT_QUALIFIED"
DOWNSTREAM_LIMITED = "OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ABSOLUTE_ORACLE_SUPPORTED_DOWNSTREAM_REQUALIFICATION_LIMITED"
ORACLE_REQUALIFIED = "OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ORACLE_REQUALIFIED"


def align_native_pose_origin(pose: GroundTruthPose) -> GroundTruthPose:
    """Shift a native offline pose from model origin to the committed base-link origin."""

    rotation_ned_body = quaternion_to_rotation_matrix(pose.orientation_wxyz)
    position = np.asarray(pose.position_ned, dtype=np.float64).reshape(3)
    aligned = position + rotation_ned_body @ BODY_ORIGIN_SHIFT_FRD_M
    if not np.all(np.isfinite(aligned)):
        raise ValueError("nonfinite aligned native GT pose")
    return GroundTruthPose(
        pose.sample_time_s,
        tuple(float(value) for value in aligned),
        pose.orientation_wxyz,
    )


def alignment_contract_pass(
    coverage: float,
    position_norm_rms_m: float | None,
    z_rms_m: float | None,
    orientation_rms_rad: float | None,
    aligned_unaligned_ratio: float | None,
) -> bool:
    values = (position_norm_rms_m, z_rms_m, orientation_rms_rad, aligned_unaligned_ratio)
    if any(value is None or not math.isfinite(float(value)) for value in values):
        return False
    return bool(
        math.isfinite(float(coverage))
        and float(coverage) >= MIN_COVERAGE
        and float(position_norm_rms_m) <= ALIGNMENT_POSITION_NORM_RMS_GATE_M
        and float(z_rms_m) <= ALIGNMENT_Z_RMS_GATE_M
        and float(orientation_rms_rad) <= ALIGNMENT_ORIENTATION_RMS_GATE_RAD
        and float(aligned_unaligned_ratio) <= ALIGNMENT_RATIO_GATE
    )


def absolute_quality_pass(score: dict[str, Any]) -> bool:
    return bool(
        score.get("rms_px") is not None
        and float(score["rms_px"]) <= ABSOLUTE_RMS_GATE_PX
        and score.get("p95_px") is not None
        and float(score["p95_px"]) <= ABSOLUTE_P95_GATE_PX
        and score.get("worst_block_rms_px") is not None
        and float(score["worst_block_rms_px"]) <= ABSOLUTE_WORST_BLOCK_GATE_PX
    )


def classify(provenance_ok: bool, alignment_ok: bool, absolute_ok: bool, downstream_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not alignment_ok:
        return ALIGNMENT_NOT_SUPPORTED
    if not absolute_ok:
        return ABSOLUTE_NOT_QUALIFIED
    if not downstream_ok:
        return DOWNSTREAM_LIMITED
    return ORACLE_REQUALIFIED


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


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


def _rotation_angle(first: np.ndarray, second: np.ndarray) -> float:
    delta = np.asarray(first, dtype=np.float64).reshape(3, 3).T @ np.asarray(second, dtype=np.float64).reshape(3, 3)
    cosine = max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return float(math.acos(cosine))


def _source_contract(workspace: Path) -> dict[str, Any]:
    controller = (workspace / "src/moving_deck_sim/src/moving_deck_controller.cpp").read_text()
    checks = {
        "legacy_model_offset_0p24": '"uav_body_offset_model", {0.0, 0.0, 0.24}' in controller,
        "offline_shift_frd_minus_0p24": np.array_equal(BODY_ORIGIN_SHIFT_FRD_M, np.array([0.0, 0.0, -0.24])),
    }
    return {"checks": checks, "passed": all(checks.values())}


def _velocity_replay_pass(score: dict[str, Any], rmse: float, p95: float, worst: float | None = None) -> bool:
    passed = bool(
        int(score.get("candidate_count", -1)) == reanchor.EXPECTED_COUNT
        and score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - rmse) <= PROVENANCE_TOLERANCE
        and score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - p95) <= PROVENANCE_TOLERANCE
        and score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"])) <= PROVENANCE_TOLERANCE
    )
    if worst is not None:
        passed = bool(
            passed
            and score.get("worst_block_rmse_mps") is not None
            and abs(float(score["worst_block_rmse_mps"]) - worst) <= PROVENANCE_TOLERANCE
        )
    return passed


def _generate_runtime_origins_with_motion_support(episode_root: Path) -> dict[str, Any]:
    runtime = tracked_oracle.generate_oracle_origins(episode_root)
    raw_origins = runtime["origins"]
    motion_support = instant.load_motion_release_support(episode_root)
    motion_samples: list[instant.MotionSample] = motion_support["samples"]
    receipts: dict[int, int] = motion_support["image_receipts"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])
    rich_origins: list[residual.RuntimeOrigin] = []
    failures = {"missing_receipt": 0, "motion_sample": 0, "camera_twist": 0, "b0_solve": 0}
    for origin in raw_origins:
        receipt = receipts.get(instant._time_key(origin.current_time_s))
        if receipt is None:
            failures["missing_receipt"] += 1
            continue
        motion, _diagnostics = instant.select_latest_causal_motion_sample(
            motion_samples, origin.current_time_s, receipt
        )
        if motion is None:
            failures["motion_sample"] += 1
            continue
        try:
            camera_twist = instant.camera_twist_from_motion(motion, camera_translation, rotation_body_camera)
            current_normalized = tuple(instant.normalized_projection(item) for item in origin.current_points_camera)
        except ValueError:
            failures["camera_twist"] += 1
            continue
        b0 = residual._branch_candidate(
            origin,
            camera_twist.camera_velocity_ned_mps,
            camera_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            current_normalized,
            camera_twist.rotation_ned_camera,
        )
        if b0 is None:
            failures["b0_solve"] += 1
            continue
        rich_origins.append(residual.RuntimeOrigin(origin, camera_twist, current_normalized, b0))
    return {
        "origins": rich_origins,
        "calibrations": runtime["calibrations"],
        "camera_translation": runtime["camera_translation"],
        "camera_orientation": runtime["camera_orientation"],
        "motion_samples": motion_samples,
        "image_receipts": receipts,
        "runtime_failures": failures,
    }


def evaluate(episode_root: Path) -> dict[str, Any]:
    workspace = Path(__file__).resolve().parents[1]
    source_contract = _source_contract(workspace)
    runtime = _generate_runtime_origins_with_motion_support(episode_root)
    origins = runtime["origins"]
    deck_velocity_truth = instant.baseline.load_deck_truth(episode_root)

    native = audit.load_gt_vlp_mapper_support(episode_root, gt_topic=reanchor.NATIVE_GT_TOPIC)
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    deck_pose_truth, legacy_uav_truth = load_pose_oracles(episode_root)
    motion_samples: list[instant.MotionSample] = runtime["motion_samples"]
    receipts: dict[int, int] = runtime["image_receipts"]
    calibrations: list[BoardCalibration] = runtime["calibrations"]
    calibration_map = {item.marker_id: item for item in calibrations}
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    camera_orientation = runtime["camera_orientation"]
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation)

    unaligned_body_norm: list[float] = []
    aligned_body_norm: list[float] = []
    aligned_body_components = [[], [], []]
    aligned_orientation: list[float] = []
    alignment_supported = 0

    native_g0_klt_records: list[tuple[float, float]] = []
    aligned_detector_records: list[tuple[float, float]] = []
    aligned_klt_records: list[tuple[float, float]] = []
    pnp_detector_records: list[tuple[float, float]] = []
    native_relative_z_error: list[float] = []
    aligned_relative_rotation: list[float] = []
    aligned_relative_translation_norm: list[float] = []
    aligned_relative_translation_components = [[], [], []]
    semantic_max = 0.0
    identity_count = 0
    absolute_supported_origins = 0

    branch_names = ("F0_predecessor", "R0_predecessor", "F0_aligned", "R0_aligned")
    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {name: [] for name in branch_names}
    branch_failures = {name: 0 for name in branch_names}
    general_failures = {
        "missing_image_receipt": 0,
        "missing_runtime_motion": 0,
        "missing_native_gt": 0,
        "missing_legacy_gt": 0,
        "missing_deck_gt": 0,
        "detector_identity": 0,
        "missing_calibration": 0,
        "undistort": 0,
        "geometry": 0,
        "projection": 0,
        "transform": 0,
    }

    for rich in origins:
        origin = rich.origin
        gt_current_result = camera_interaction.interpolate_native_gt_sample_strict(gt_samples, origin.current_time_s)
        gt_previous_result = camera_interaction.interpolate_native_gt_sample_strict(gt_samples, origin.previous_time_s)
        if gt_current_result is None or gt_previous_result is None:
            general_failures["missing_native_gt"] += 1
            continue
        native_current = _native_pose(gt_current_result[0])
        native_previous = _native_pose(gt_previous_result[0])
        aligned_current = align_native_pose_origin(native_current)
        aligned_previous = align_native_pose_origin(native_previous)
        deck_current = interpolate_ground_truth_pose(deck_pose_truth, origin.current_time_s)
        deck_previous = interpolate_ground_truth_pose(deck_pose_truth, origin.previous_time_s)
        if deck_current is None or deck_previous is None:
            general_failures["missing_deck_gt"] += 1
            continue

        legacy_current = interpolate_ground_truth_pose(legacy_uav_truth, origin.current_time_s)
        if legacy_current is None:
            general_failures["missing_legacy_gt"] += 1
        else:
            native_position = np.asarray(native_current.position_ned, dtype=np.float64)
            aligned_position = np.asarray(aligned_current.position_ned, dtype=np.float64)
            legacy_position = np.asarray(legacy_current.position_ned, dtype=np.float64)
            unaligned_delta = native_position - legacy_position
            aligned_delta = aligned_position - legacy_position
            unaligned_body_norm.append(float(np.linalg.norm(unaligned_delta)))
            aligned_body_norm.append(float(np.linalg.norm(aligned_delta)))
            for axis in range(3):
                aligned_body_components[axis].append(float(aligned_delta[axis]))
            aligned_orientation.append(
                _rotation_angle(
                    quaternion_to_rotation_matrix(aligned_current.orientation_wxyz),
                    quaternion_to_rotation_matrix(legacy_current.orientation_wxyz),
                )
            )
            alignment_supported += 1

        native_camera_position, native_camera_rotation = ground_truth_camera_pose(
            native_current, camera_translation, camera_orientation
        )
        aligned_camera_position, aligned_camera_rotation = ground_truth_camera_pose(
            aligned_current, camera_translation, camera_orientation
        )
        native_previous_camera_position, native_previous_camera_rotation = ground_truth_camera_pose(
            native_previous, camera_translation, camera_orientation
        )
        aligned_previous_camera_position, aligned_previous_camera_rotation = ground_truth_camera_pose(
            aligned_previous, camera_translation, camera_orientation
        )
        deck_current_rotation = quaternion_to_rotation_matrix(deck_current.orientation_wxyz)
        deck_previous_rotation = quaternion_to_rotation_matrix(deck_previous.orientation_wxyz)
        native_relative = reanchor.deck_to_camera_transform(
            native_camera_position,
            native_camera_rotation,
            deck_current.position_ned,
            deck_current_rotation,
        )
        aligned_relative = reanchor.deck_to_camera_transform(
            aligned_camera_position,
            aligned_camera_rotation,
            deck_current.position_ned,
            deck_current_rotation,
        )
        pnp_relative = reanchor.RigidTransform(
            np.asarray(origin.current_pose.rotation_camera_deck, dtype=np.float64).reshape(3, 3),
            np.asarray(origin.current_pose.tvec_camera_deck, dtype=np.float64).reshape(3),
        )
        native_relative_z_error.append(float(native_relative.translation[2] - pnp_relative.translation[2]))
        aligned_relative_rotation.append(_rotation_angle(aligned_relative.rotation, pnp_relative.rotation))
        translation_delta = np.asarray(pnp_relative.translation) - np.asarray(aligned_relative.translation)
        aligned_relative_translation_norm.append(float(np.linalg.norm(translation_delta)))
        for axis in range(3):
            aligned_relative_translation_components[axis].append(float(translation_delta[axis]))

        current_matches = detector_diag.match_current_detector_seeds(origin.tracks, origin.current_detector_seeds)
        if (
            current_matches.missing_identity_count != 0
            or current_matches.duplicate_identity_count != 0
            or len(current_matches.matches) != len(origin.tracks)
        ):
            general_failures["detector_identity"] += 1
            continue
        absolute_origin_ok = True
        for match in current_matches.matches:
            track = match.track
            calibration = calibration_map.get(track.marker_id)
            if calibration is None:
                general_failures["missing_calibration"] += 1
                absolute_origin_ok = False
                break
            point_deck = np.asarray(board_marker_object_corners(calibration)[track.corner_index], dtype=np.float64)
            measured_current = tracked.undistort_pixel(track.current_pixel_px, origin.current_info)
            if measured_current is None:
                general_failures["undistort"] += 1
                absolute_origin_ok = False
                break
            runtime_current = instant.normalized_projection(origin.current_points_camera[match.track_index])
            semantic_max = max(semantic_max, float(np.linalg.norm(runtime_current - measured_current)))
            try:
                native_pixel = absolute._project_board_corner_pixel(native_relative, point_deck, origin.current_info)
                aligned_pixel = absolute._project_board_corner_pixel(aligned_relative, point_deck, origin.current_info)
                pnp_pixel = absolute._project_board_corner_pixel(pnp_relative, point_deck, origin.current_info)
            except ValueError:
                general_failures["projection"] += 1
                absolute_origin_ok = False
                break
            native_g0_klt_records.append(
                (origin.current_time_s, float(np.linalg.norm(native_pixel - np.asarray(track.current_pixel_px))))
            )
            aligned_detector_records.append(
                (origin.current_time_s, float(np.linalg.norm(aligned_pixel - np.asarray(match.current_detector_pixel_px))))
            )
            aligned_klt_records.append(
                (origin.current_time_s, float(np.linalg.norm(aligned_pixel - np.asarray(track.current_pixel_px))))
            )
            pnp_detector_records.append(
                (origin.current_time_s, float(np.linalg.norm(pnp_pixel - np.asarray(match.current_detector_pixel_px))))
            )
            identity_count += 1
        if absolute_origin_ok:
            absolute_supported_origins += 1

        receipt = receipts.get(instant._time_key(origin.current_time_s))
        if receipt is None:
            general_failures["missing_image_receipt"] += 1
            continue
        motion, _diagnostics = instant.select_latest_causal_motion_sample(motion_samples, origin.current_time_s, receipt)
        if motion is None:
            general_failures["missing_runtime_motion"] += 1
            continue
        c0_twist = camera_interaction.build_camera_twist_branches(
            motion,
            rich.camera_twist,
            gt_current_result[0],
            camera_translation,
            rotation_body_camera,
        )["C0"]
        try:
            mapping_native = reanchor.current_to_previous_deck_relative_mapping(
                previous_camera_position_ned=native_previous_camera_position,
                previous_rotation_ned_camera=native_previous_camera_rotation,
                previous_deck_position_ned=deck_previous.position_ned,
                previous_rotation_ned_deck=deck_previous_rotation,
                current_camera_position_ned=native_camera_position,
                current_rotation_ned_camera=native_camera_rotation,
                current_deck_position_ned=deck_current.position_ned,
                current_rotation_ned_deck=deck_current_rotation,
            )
            mapping_aligned = reanchor.current_to_previous_deck_relative_mapping(
                previous_camera_position_ned=aligned_previous_camera_position,
                previous_rotation_ned_camera=aligned_previous_camera_rotation,
                previous_deck_position_ned=deck_previous.position_ned,
                previous_rotation_ned_deck=deck_previous_rotation,
                current_camera_position_ned=aligned_camera_position,
                current_rotation_ned_camera=aligned_camera_rotation,
                current_deck_position_ned=deck_current.position_ned,
                current_rotation_ned_deck=deck_current_rotation,
            )
            physical_previous_native, _ = visual_interaction.physical_current_geometry(
                origin.tracks, calibrations, deck_previous, native_previous_camera_position, native_previous_camera_rotation
            )
            physical_current_native, _ = visual_interaction.physical_current_geometry(
                origin.tracks, calibrations, deck_current, native_camera_position, native_camera_rotation
            )
            physical_previous_aligned, _ = visual_interaction.physical_current_geometry(
                origin.tracks, calibrations, deck_previous, aligned_previous_camera_position, aligned_previous_camera_rotation
            )
            physical_current_aligned, _ = visual_interaction.physical_current_geometry(
                origin.tracks, calibrations, deck_current, aligned_camera_position, aligned_camera_rotation
            )
        except ValueError:
            general_failures["geometry"] += 1
            continue
        try:
            physical_previous_native_normalized = tuple(instant.normalized_projection(point) for point in physical_previous_native)
            physical_current_native_normalized = tuple(instant.normalized_projection(point) for point in physical_current_native)
            physical_previous_aligned_normalized = tuple(instant.normalized_projection(point) for point in physical_previous_aligned)
            physical_current_aligned_normalized = tuple(instant.normalized_projection(point) for point in physical_current_aligned)
            measured_previous: list[np.ndarray] = []
            measured_current: list[np.ndarray] = []
            r0_previous_native: list[np.ndarray] = []
            r0_previous_aligned: list[np.ndarray] = []
            for index, track in enumerate(origin.tracks):
                previous_value = tracked.undistort_pixel(track.previous_pixel_px, origin.previous_info)
                current_value = tracked.undistort_pixel(track.current_pixel_px, origin.current_info)
                if previous_value is None or current_value is None:
                    raise ValueError("invalid measured endpoint")
                measured_previous.append(previous_value)
                measured_current.append(current_value)
                r0_previous_native.append(
                    reanchor.build_reanchored_endpoints(origin.current_points_camera[index], mapping_native).previous_normalized
                )
                r0_previous_aligned.append(
                    reanchor.build_reanchored_endpoints(origin.current_points_camera[index], mapping_aligned).previous_normalized
                )
        except ValueError:
            general_failures["transform"] += 1
            continue

        runtime_points = origin.current_points_camera
        runtime_origin = origin.current_pose.tvec_camera_deck.reshape(3)
        dt_s = origin.current_time_s - origin.previous_time_s
        endpoint_inputs = {
            "F0_predecessor": (physical_previous_native_normalized, physical_current_native_normalized),
            "R0_predecessor": (tuple(r0_previous_native), tuple(measured_current)),
            "F0_aligned": (physical_previous_aligned_normalized, physical_current_aligned_normalized),
            "R0_aligned": (tuple(r0_previous_aligned), tuple(measured_current)),
        }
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
                branch_failures[name] += 1
                continue
            branches[name].append(candidate)

    baseline_count = len(origins)
    branch_scores = {
        name: tracked_oracle.score_branch(values, deck_velocity_truth, baseline_count)
        for name, values in branches.items()
    }
    branch_coverages = {
        name: len(values) / baseline_count if baseline_count else 0.0
        for name, values in branches.items()
    }

    unaligned_norm_summary = _summary(unaligned_body_norm)
    aligned_norm_summary = _summary(aligned_body_norm)
    aligned_component_summary = {
        label: _summary(values) for label, values in zip(("x", "y", "z"), aligned_body_components)
    }
    aligned_orientation_summary = _summary(aligned_orientation)
    alignment_ratio = (
        float(aligned_norm_summary["rms"]) / float(unaligned_norm_summary["rms"])
        if aligned_norm_summary["rms"] is not None and unaligned_norm_summary["rms"] not in (None, 0.0)
        else None
    )
    alignment_coverage = alignment_supported / len(origins) if origins else 0.0
    alignment_ok = alignment_contract_pass(
        alignment_coverage,
        aligned_norm_summary["rms"],
        aligned_component_summary["z"]["rms"],
        aligned_orientation_summary["rms"],
        alignment_ratio,
    )

    native_g0_klt_score = absolute._score_pixel_errors(native_g0_klt_records)
    aligned_detector_score = absolute._score_pixel_errors(aligned_detector_records)
    aligned_klt_score = absolute._score_pixel_errors(aligned_klt_records)
    pnp_detector_score = absolute._score_pixel_errors(pnp_detector_records)
    native_relative_z_summary = _summary(native_relative_z_error)
    aligned_rotation_summary = _summary(aligned_relative_rotation)
    aligned_translation_norm_summary = _summary(aligned_relative_translation_norm)
    aligned_translation_component_summary = {
        label: _summary(values) for label, values in zip(("x", "y", "z"), aligned_relative_translation_components)
    }

    f0_predecessor_replay = reanchor._metric_replay_pass(
        branch_scores["F0_predecessor"], reanchor.F0_EXPECTED_RMSE_MPS, reanchor.F0_EXPECTED_P95_MPS
    )
    r0_predecessor_replay = _velocity_replay_pass(
        branch_scores["R0_predecessor"],
        EXPECTED_PREDECESSOR_R0_RMSE_MPS,
        EXPECTED_PREDECESSOR_R0_P95_MPS,
        EXPECTED_PREDECESSOR_R0_WORST_MPS,
    )
    provenance_ok = bool(
        source_contract["passed"]
        and len(origins) == absolute.EXPECTED_ORIGIN_COUNT
        and absolute_supported_origins == absolute.EXPECTED_ORIGIN_COUNT
        and identity_count == absolute.EXPECTED_IDENTITY_COUNT
        and semantic_max <= SEMANTIC_TOLERANCE
        and frame_validation.get("passed", False)
        and native_g0_klt_score["rms_px"] is not None
        and abs(float(native_g0_klt_score["rms_px"]) - absolute.EXPECTED_CURRENT_KLT_PHYSICAL_RMS_PX) <= PROVENANCE_TOLERANCE
        and native_relative_z_summary["rms"] is not None
        and abs(float(native_relative_z_summary["rms"]) - EXPECTED_NATIVE_RELATIVE_Z_RMS_M) <= PROVENANCE_TOLERANCE
        and f0_predecessor_replay
        and r0_predecessor_replay
    )

    absolute_ok = bool(absolute_quality_pass(aligned_detector_score) and absolute.positive_control_pass(pnp_detector_score))
    aligned_f0_ok = bool(
        branch_coverages["F0_aligned"] >= MIN_COVERAGE
        and branch_failures["F0_aligned"] == 0
        and linear_oracle.absolute_quality_pass(branch_scores["F0_aligned"])
    )
    aligned_r0_ok = bool(
        branch_coverages["R0_aligned"] >= MIN_COVERAGE
        and branch_failures["R0_aligned"] == 0
        and linear_oracle.absolute_quality_pass(branch_scores["R0_aligned"])
    )
    downstream_ok = bool(aligned_f0_ok and aligned_r0_ok)
    conclusion = classify(provenance_ok, alignment_ok, absolute_ok, downstream_ok)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "source_contract": source_contract,
        "frozen_gates": {
            "min_coverage": MIN_COVERAGE,
            "alignment_position_norm_rms_gate_m": ALIGNMENT_POSITION_NORM_RMS_GATE_M,
            "alignment_z_rms_gate_m": ALIGNMENT_Z_RMS_GATE_M,
            "alignment_orientation_rms_gate_rad": ALIGNMENT_ORIENTATION_RMS_GATE_RAD,
            "alignment_ratio_gate": ALIGNMENT_RATIO_GATE,
            "absolute_rms_gate_px": ABSOLUTE_RMS_GATE_PX,
            "absolute_p95_gate_px": ABSOLUTE_P95_GATE_PX,
            "absolute_worst_block_gate_px": ABSOLUTE_WORST_BLOCK_GATE_PX,
        },
        "provenance": {
            "origin_count": len(origins),
            "runtime_origin_generation_failures": runtime["runtime_failures"],
            "absolute_supported_origin_count": absolute_supported_origins,
            "identity_count": identity_count,
            "runtime_current_semantic_max_normalized_mismatch": semantic_max,
            "native_gt_frame_validation": frame_validation,
            "native_g0_klt_replay": native_g0_klt_score,
            "native_relative_z_replay_m": native_relative_z_summary,
            "f0_predecessor_replay_pass": f0_predecessor_replay,
            "r0_predecessor_replay_pass": r0_predecessor_replay,
            "passed": provenance_ok,
        },
        "alignment_contract": {
            "coverage": alignment_coverage,
            "supported_count": alignment_supported,
            "unaligned_vs_legacy_position_norm_m": unaligned_norm_summary,
            "aligned_vs_legacy_position_norm_m": aligned_norm_summary,
            "aligned_vs_legacy_position_components_m": aligned_component_summary,
            "aligned_vs_legacy_orientation_rad": aligned_orientation_summary,
            "aligned_unaligned_position_norm_rms_ratio": alignment_ratio,
            "passed": alignment_ok,
        },
        "absolute_projection_requalification": {
            "aligned_detector": aligned_detector_score,
            "aligned_klt": aligned_klt_score,
            "runtime_pnp_detector_positive_control": pnp_detector_score,
            "aligned_vs_runtime_pnp_relative_rotation_rad": aligned_rotation_summary,
            "aligned_vs_runtime_pnp_relative_translation_norm_m": aligned_translation_norm_summary,
            "aligned_vs_runtime_pnp_relative_translation_components_m": aligned_translation_component_summary,
            "passed": absolute_ok,
        },
        "downstream_requalification": {
            "candidate_coverage": branch_coverages,
            "branch_failures": branch_failures,
            "scores": branch_scores,
            "aligned_f0_pass": aligned_f0_ok,
            "aligned_r0_pass": aligned_r0_ok,
            "passed": downstream_ok,
        },
        "failure_counts": general_failures,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Qualify offline native-GT pose-origin alignment and dependent oracles.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, ALIGNMENT_NOT_SUPPORTED} else 0


if __name__ == "__main__":
    raise SystemExit(main())
