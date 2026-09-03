#!/usr/bin/env python3
"""Re-baseline measured visual differential flow against the corrected offline physical oracle."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_absolute_projection_deck_camera_relative_pose_decomposition as absolute
import diagnose_corrected_pose_camera_twist_reference_point_consistency as reference_point
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import diagnose_instantaneous_physical_camera_visual_interaction_decomposition as visual_interaction
import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as linear_oracle
import diagnose_instantaneous_visual_flow_current_anchor_relative_motion_reanchor as reanchor
import diagnose_instantaneous_visual_flow_detector_vs_klt_differential_flow as detector_diag
import diagnose_instantaneous_visual_flow_endpoint_semantics_differential_error as differential_diag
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

EXPECTED_ORIGIN_COUNT = 982
EXPECTED_IDENTITY_COUNT = 15536
EXPECTED_CORRECTED_F0_RMSE_MPS = 0.05945189295361377
EXPECTED_CORRECTED_F0_P95_MPS = 0.10557927329160083
EXPECTED_CORRECTED_R0_RMSE_MPS = 0.05943049215684219
EXPECTED_CORRECTED_R0_P95_MPS = 0.10518273814175351
EXPECTED_ALIGNED_DETECTOR_RMS_PX = 0.7886220059568877
EXPECTED_RUNTIME_B0_RMSE_MPS = 0.1057151
EXPECTED_RUNTIME_B0_P95_MPS = 0.2099790
EXPECTED_RUNTIME_B0_BEST_LAG_S = -0.05
EXPECTED_RUNTIME_B0_WORST_MPS = 0.1240036
MACHINE_TOLERANCE = 1.0e-9
DOCUMENTED_TOLERANCE = 1.0e-6
MIN_COVERAGE = 0.99
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
WORST_BLOCK_RMSE_GATE_MPS = 0.12
BEST_ABS_LAG_GATE_S = 0.05
MATERIAL_RATIO_GATE = 0.80
MATERIAL_DECREASE_GATE_MPS = 0.02

PROVENANCE_MISMATCH = "CORRECTED_PHYSICAL_FLOW_REBASELINE_PROVENANCE_MISMATCH"
KLT_NOT_DOMINANT = "CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT"
DETECTOR_RUNTIME_SUPPORTED = "CORRECTED_PHYSICAL_FLOW_DETECTOR_RUNTIME_SOURCE_SUPPORTED_FOR_HELDOUT_PLANNING"
KLT_ERROR_DETECTOR_NOT_RESCUE = "CORRECTED_PHYSICAL_FLOW_KLT_ERROR_CONFIRMED_DETECTOR_NOT_RESCUE"
DETECTOR_PARTIAL_RESCUE = "CORRECTED_PHYSICAL_FLOW_DETECTOR_PARTIAL_RESCUE_RUNTIME_NOT_QUALIFIED"


def differential_error(
    measured_previous: Sequence[float],
    measured_current: Sequence[float],
    physical_previous: Sequence[float],
    physical_current: Sequence[float],
) -> np.ndarray:
    measured_delta = np.asarray(measured_current, dtype=np.float64).reshape(2) - np.asarray(
        measured_previous, dtype=np.float64
    ).reshape(2)
    physical_delta = np.asarray(physical_current, dtype=np.float64).reshape(2) - np.asarray(
        physical_previous, dtype=np.float64
    ).reshape(2)
    result = measured_delta - physical_delta
    if not np.all(np.isfinite(result)):
        raise ValueError("nonfinite differential error")
    return result


def measurement_material_pass(physical_rmse_mps: float | None, measured_rmse_mps: float | None) -> bool:
    if physical_rmse_mps is None or measured_rmse_mps is None:
        return False
    physical = float(physical_rmse_mps)
    measured = float(measured_rmse_mps)
    if not all(math.isfinite(value) for value in (physical, measured)) or measured <= 0.0:
        return False
    return bool(
        physical / measured <= MATERIAL_RATIO_GATE
        and measured - physical >= MATERIAL_DECREASE_GATE_MPS
    )


def detector_material_pass(detector_rmse_mps: float | None, klt_rmse_mps: float | None) -> bool:
    if detector_rmse_mps is None or klt_rmse_mps is None:
        return False
    detector = float(detector_rmse_mps)
    klt = float(klt_rmse_mps)
    if not all(math.isfinite(value) for value in (detector, klt)) or klt <= 0.0:
        return False
    return bool(
        detector / klt <= MATERIAL_RATIO_GATE
        and klt - detector >= MATERIAL_DECREASE_GATE_MPS
    )


def runtime_eligible(
    score: dict[str, Any], coverage: float, future_use_count: int, failure_count: int
) -> bool:
    rmse = score.get("horizontal_velocity_rmse_mps")
    p95 = score.get("horizontal_velocity_p95_mps")
    worst = score.get("worst_block_rmse_mps")
    lag = score.get("best_lag_s")
    return bool(
        math.isfinite(float(coverage))
        and coverage >= MIN_COVERAGE
        and future_use_count == 0
        and failure_count == 0
        and rmse is not None
        and float(rmse) <= VELOCITY_RMSE_GATE_MPS
        and p95 is not None
        and float(p95) <= VELOCITY_P95_GATE_MPS
        and worst is not None
        and float(worst) <= WORST_BLOCK_RMSE_GATE_MPS
        and lag is not None
        and abs(float(lag)) <= BEST_ABS_LAG_GATE_S + 1.0e-12
    )


def classify(
    provenance_ok: bool,
    klt_material: bool,
    diagnostic_detector_material: bool,
    runtime_detector_material: bool,
    runtime_detector_eligible: bool,
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not klt_material:
        return KLT_NOT_DOMINANT
    if diagnostic_detector_material and runtime_detector_material and runtime_detector_eligible:
        return DETECTOR_RUNTIME_SUPPORTED
    if diagnostic_detector_material and not runtime_detector_eligible:
        return DETECTOR_PARTIAL_RESCUE
    return KLT_ERROR_DETECTOR_NOT_RESCUE


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


def _vector_summary(vectors: Sequence[np.ndarray]) -> dict[str, Any]:
    return differential_diag._vector_norm_summary(vectors)


def _metric_replay(
    score: dict[str, Any], expected_rmse: float, expected_p95: float, tolerance: float
) -> bool:
    return bool(
        int(score.get("candidate_count", -1)) == EXPECTED_ORIGIN_COUNT
        and score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - expected_rmse) <= tolerance
        and score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - expected_p95) <= tolerance
    )


def _corrected_camera_twist(
    sample: audit.GtSample,
    rotation_body_camera: np.ndarray,
) -> instant.CameraTwist:
    rotation_ned_body = quaternion_to_rotation_matrix(sample.orientation_ned_frd_wxyz)
    rotation_ned_camera = rotation_ned_body @ rotation_body_camera
    omega_body = np.asarray(sample.angular_velocity_body_frd_radps, dtype=np.float64)
    camera_velocity = reference_point.shift_point_velocity(
        sample.body_velocity_ned_mps,
        rotation_ned_body,
        omega_body,
        reference_point.MODEL_TO_CAMERA_FRD_M,
    )
    omega_camera = rotation_body_camera.T @ omega_body
    return instant.CameraTwist(rotation_ned_camera, camera_velocity, omega_camera)


def _score(
    candidates: Sequence[tracked_oracle.BranchCandidate],
    truth: Sequence[Any],
    baseline_count: int,
) -> dict[str, Any]:
    return tracked_oracle.score_branch(candidates, truth, baseline_count)


def evaluate(episode_root: Path) -> dict[str, Any]:
    runtime = residual.generate_runtime_origins(episode_root)
    origins = runtime["origins"]
    deck_velocity_truth = instant.baseline.load_deck_truth(episode_root)
    native = audit.load_gt_vlp_mapper_support(episode_root, gt_topic=camera_interaction.NATIVE_GT_TOPIC)
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    deck_pose_truth, _legacy_uav_truth = load_pose_oracles(episode_root)
    calibrations: list[BoardCalibration] = runtime["calibrations"]
    calibration_map = {item.marker_id: item for item in calibrations}
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    camera_orientation = runtime["camera_orientation"]
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation)

    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {
        name: [] for name in ("P0", "R0", "M0", "D0", "B0", "RD0")
    }
    branch_failures = {name: 0 for name in branches}
    failures = {
        "missing_native_gt": 0,
        "missing_deck_gt": 0,
        "current_detector_missing_identity": 0,
        "current_detector_duplicate_identity": 0,
        "missing_calibration": 0,
        "undistort": 0,
        "geometry": 0,
        "projection": 0,
        "reanchor": 0,
    }
    klt_differential_normalized: list[np.ndarray] = []
    detector_differential_normalized: list[np.ndarray] = []
    klt_differential_pixel: list[np.ndarray] = []
    detector_differential_pixel: list[np.ndarray] = []
    aligned_detector_records: list[tuple[float, float]] = []
    identity_count = 0
    supported_origins = 0

    for rich in origins:
        origin = rich.origin
        gt_previous_result = camera_interaction.interpolate_native_gt_sample_strict(
            gt_samples, origin.previous_time_s
        )
        gt_current_result = camera_interaction.interpolate_native_gt_sample_strict(
            gt_samples, origin.current_time_s
        )
        if gt_previous_result is None or gt_current_result is None:
            failures["missing_native_gt"] += 1
            continue
        gt_previous = gt_previous_result[0]
        gt_current = gt_current_result[0]
        deck_previous = interpolate_ground_truth_pose(deck_pose_truth, origin.previous_time_s)
        deck_current = interpolate_ground_truth_pose(deck_pose_truth, origin.current_time_s)
        if deck_previous is None or deck_current is None:
            failures["missing_deck_gt"] += 1
            continue

        aligned_previous = alignment.align_native_pose_origin(_native_pose(gt_previous))
        aligned_current = alignment.align_native_pose_origin(_native_pose(gt_current))
        previous_camera_position, previous_camera_rotation = ground_truth_camera_pose(
            aligned_previous, camera_translation, camera_orientation
        )
        current_camera_position, current_camera_rotation = ground_truth_camera_pose(
            aligned_current, camera_translation, camera_orientation
        )
        deck_previous_rotation = quaternion_to_rotation_matrix(deck_previous.orientation_wxyz)
        deck_current_rotation = quaternion_to_rotation_matrix(deck_current.orientation_wxyz)
        try:
            physical_previous_points, _ = visual_interaction.physical_current_geometry(
                origin.tracks,
                calibrations,
                deck_previous,
                previous_camera_position,
                previous_camera_rotation,
            )
            physical_current_points, _ = visual_interaction.physical_current_geometry(
                origin.tracks,
                calibrations,
                deck_current,
                current_camera_position,
                current_camera_rotation,
            )
            physical_previous = tuple(instant.normalized_projection(point) for point in physical_previous_points)
            physical_current = tuple(instant.normalized_projection(point) for point in physical_current_points)
            mapping = reanchor.current_to_previous_deck_relative_mapping(
                previous_camera_position_ned=previous_camera_position,
                previous_rotation_ned_camera=previous_camera_rotation,
                previous_deck_position_ned=deck_previous.position_ned,
                previous_rotation_ned_deck=deck_previous_rotation,
                current_camera_position_ned=current_camera_position,
                current_rotation_ned_camera=current_camera_rotation,
                current_deck_position_ned=deck_current.position_ned,
                current_rotation_ned_deck=deck_current_rotation,
            )
        except ValueError:
            failures["geometry"] += 1
            continue

        matches = detector_diag.match_current_detector_seeds(origin.tracks, origin.current_detector_seeds)
        failures["current_detector_missing_identity"] += matches.missing_identity_count
        failures["current_detector_duplicate_identity"] += matches.duplicate_identity_count
        if len(matches.matches) != len(origin.tracks):
            continue

        measured_previous: list[np.ndarray] = []
        measured_current: list[np.ndarray] = []
        detector_current: list[np.ndarray] = []
        r0_previous: list[np.ndarray] = []
        origin_ok = True
        for match in matches.matches:
            track = match.track
            previous_value = tracked.undistort_pixel(track.previous_pixel_px, origin.previous_info)
            current_value = tracked.undistort_pixel(track.current_pixel_px, origin.current_info)
            detector_value = tracked.undistort_pixel(
                match.current_detector_pixel_px, origin.current_info
            )
            if previous_value is None or current_value is None or detector_value is None:
                failures["undistort"] += 1
                origin_ok = False
                break
            measured_previous.append(previous_value)
            measured_current.append(current_value)
            detector_current.append(detector_value)
            try:
                r0_previous.append(
                    reanchor.build_reanchored_endpoints(
                        origin.current_points_camera[match.track_index], mapping
                    ).previous_normalized
                )
            except ValueError:
                failures["reanchor"] += 1
                origin_ok = False
                break

            physical_prev = physical_previous[match.track_index]
            physical_cur = physical_current[match.track_index]
            klt_error = differential_error(previous_value, current_value, physical_prev, physical_cur)
            detector_error = differential_error(previous_value, detector_value, physical_prev, physical_cur)
            klt_differential_normalized.append(klt_error)
            detector_differential_normalized.append(detector_error)
            klt_differential_pixel.append(differential_diag._pixel_error(klt_error, origin.current_info))
            detector_differential_pixel.append(
                differential_diag._pixel_error(detector_error, origin.current_info)
            )

            calibration = calibration_map.get(track.marker_id)
            if calibration is None:
                failures["missing_calibration"] += 1
                origin_ok = False
                break
            point_deck = np.asarray(
                board_marker_object_corners(calibration)[track.corner_index], dtype=np.float64
            )
            aligned_relative = reanchor.deck_to_camera_transform(
                current_camera_position,
                current_camera_rotation,
                deck_current.position_ned,
                deck_current_rotation,
            )
            try:
                aligned_pixel = absolute._project_board_corner_pixel(
                    aligned_relative, point_deck, origin.current_info
                )
            except ValueError:
                failures["projection"] += 1
                origin_ok = False
                break
            aligned_detector_records.append(
                (
                    origin.current_time_s,
                    float(
                        np.linalg.norm(
                            aligned_pixel - np.asarray(match.current_detector_pixel_px, dtype=np.float64)
                        )
                    ),
                )
            )
            identity_count += 1
        if not origin_ok:
            continue

        corrected_twist = _corrected_camera_twist(gt_current, rotation_body_camera)
        dt_s = origin.current_time_s - origin.previous_time_s
        runtime_points = origin.current_points_camera
        runtime_origin = origin.current_pose.tvec_camera_deck.reshape(3)
        endpoint_inputs = {
            "P0": (physical_previous, physical_current, corrected_twist),
            "R0": (tuple(r0_previous), tuple(measured_current), corrected_twist),
            "M0": (tuple(measured_previous), tuple(measured_current), corrected_twist),
            "D0": (tuple(measured_previous), tuple(detector_current), corrected_twist),
            "RD0": (tuple(measured_previous), tuple(detector_current), rich.camera_twist),
        }
        for name, (previous_values, current_values, twist) in endpoint_inputs.items():
            candidate = visual_interaction.custom_geometry_branch_candidate(
                measurement_time_s=origin.current_time_s,
                current_points_camera=runtime_points,
                board_origin_camera=runtime_origin,
                previous_normalized=previous_values,
                current_normalized=current_values,
                dt_s=dt_s,
                camera_twist=twist,
            )
            if candidate is None:
                branch_failures[name] += 1
            else:
                branches[name].append(candidate)
        branches["B0"].append(rich.b0_candidate)
        supported_origins += 1

    baseline_count = len(origins)
    scores = {name: _score(values, deck_velocity_truth, baseline_count) for name, values in branches.items()}
    coverages = {
        name: len(values) / baseline_count if baseline_count else 0.0 for name, values in branches.items()
    }
    aligned_detector_score = absolute._score_pixel_errors(aligned_detector_records)

    corrected_f0_replay = _metric_replay(
        scores["P0"], EXPECTED_CORRECTED_F0_RMSE_MPS, EXPECTED_CORRECTED_F0_P95_MPS, MACHINE_TOLERANCE
    )
    corrected_r0_replay = _metric_replay(
        scores["R0"], EXPECTED_CORRECTED_R0_RMSE_MPS, EXPECTED_CORRECTED_R0_P95_MPS, MACHINE_TOLERANCE
    )
    b0_replay = bool(
        _metric_replay(
            scores["B0"], EXPECTED_RUNTIME_B0_RMSE_MPS, EXPECTED_RUNTIME_B0_P95_MPS, DOCUMENTED_TOLERANCE
        )
        and scores["B0"].get("best_lag_s") is not None
        and abs(float(scores["B0"]["best_lag_s"]) - EXPECTED_RUNTIME_B0_BEST_LAG_S)
        <= DOCUMENTED_TOLERANCE
        and scores["B0"].get("worst_block_rmse_mps") is not None
        and abs(float(scores["B0"]["worst_block_rmse_mps"]) - EXPECTED_RUNTIME_B0_WORST_MPS)
        <= DOCUMENTED_TOLERANCE
    )
    provenance_ok = bool(
        len(origins) == EXPECTED_ORIGIN_COUNT
        and supported_origins == EXPECTED_ORIGIN_COUNT
        and identity_count == EXPECTED_IDENTITY_COUNT
        and frame_validation.get("passed", False)
        and corrected_f0_replay
        and corrected_r0_replay
        and aligned_detector_score.get("rms_px") is not None
        and abs(float(aligned_detector_score["rms_px"]) - EXPECTED_ALIGNED_DETECTOR_RMS_PX)
        <= MACHINE_TOLERANCE
        and b0_replay
        and failures["current_detector_missing_identity"] == 0
        and failures["current_detector_duplicate_identity"] == 0
        and failures["missing_calibration"] == 0
        and failures["undistort"] == 0
        and failures["geometry"] == 0
        and failures["projection"] == 0
        and failures["reanchor"] == 0
        and all(value == 0 for value in branch_failures.values())
    )

    p0_rmse = scores["P0"].get("horizontal_velocity_rmse_mps")
    m0_rmse = scores["M0"].get("horizontal_velocity_rmse_mps")
    d0_rmse = scores["D0"].get("horizontal_velocity_rmse_mps")
    b0_rmse = scores["B0"].get("horizontal_velocity_rmse_mps")
    rd0_rmse = scores["RD0"].get("horizontal_velocity_rmse_mps")
    klt_material = measurement_material_pass(p0_rmse, m0_rmse)
    diagnostic_detector_material = detector_material_pass(d0_rmse, m0_rmse)
    runtime_detector_material = detector_material_pass(rd0_rmse, b0_rmse)
    rd0_failure_count = (
        failures["current_detector_missing_identity"]
        + failures["current_detector_duplicate_identity"]
        + failures["undistort"]
        + branch_failures["RD0"]
    )
    rd0_eligible = runtime_eligible(scores["RD0"], coverages["RD0"], 0, rd0_failure_count)
    p0_eligible = runtime_eligible(scores["P0"], coverages["P0"], 0, branch_failures["P0"])
    provenance_ok = bool(provenance_ok and p0_eligible)
    conclusion = classify(
        provenance_ok,
        klt_material,
        diagnostic_detector_material,
        runtime_detector_material,
        rd0_eligible,
    )

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_gates": {
            "min_coverage": MIN_COVERAGE,
            "velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "worst_block_rmse_gate_mps": WORST_BLOCK_RMSE_GATE_MPS,
            "best_abs_lag_gate_s": BEST_ABS_LAG_GATE_S,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": MATERIAL_DECREASE_GATE_MPS,
        },
        "provenance": {
            "origin_count": len(origins),
            "supported_origin_count": supported_origins,
            "identity_count": identity_count,
            "native_gt_frame_validation": frame_validation,
            "corrected_f0_replay_pass": corrected_f0_replay,
            "corrected_r0_replay_pass": corrected_r0_replay,
            "aligned_detector_replay": aligned_detector_score,
            "runtime_b0_replay_pass": b0_replay,
            "passed": provenance_ok,
        },
        "differential_statistics": {
            "klt_minus_corrected_physical_normalized": _vector_summary(klt_differential_normalized),
            "klt_minus_corrected_physical_pixel": _vector_summary(klt_differential_pixel),
            "detector_minus_corrected_physical_normalized": _vector_summary(detector_differential_normalized),
            "detector_minus_corrected_physical_pixel": _vector_summary(detector_differential_pixel),
        },
        "scores": scores,
        "candidate_coverage": coverages,
        "failure_counts": failures,
        "branch_failures": branch_failures,
        "material_attribution": {
            "klt_measurement": klt_material,
            "detector_diagnostic_improvement": diagnostic_detector_material,
            "detector_runtime_improvement": runtime_detector_material,
        },
        "runtime_eligibility": {
            "P0": p0_eligible,
            "RD0": rd0_eligible,
            "RD0_future_use_count": 0,
            "RD0_failure_count": rd0_failure_count,
        },
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Re-baseline KLT/detector differential flow against corrected physical oracle."
    )
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
