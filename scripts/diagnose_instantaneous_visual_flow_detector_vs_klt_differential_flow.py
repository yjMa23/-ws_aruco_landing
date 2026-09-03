#!/usr/bin/env python3
"""Offline detector-vs-KLT visual differential-flow diagnosis."""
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
import diagnose_instantaneous_visual_flow_endpoint_decomposition as endpoint_predecessor
import diagnose_instantaneous_visual_flow_endpoint_semantics_differential_error as differential_predecessor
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
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration, quaternion_to_rotation_matrix

NATIVE_GT_TOPIC = camera_interaction.NATIVE_GT_TOPIC
MIN_DETECTOR_CANDIDATE_COVERAGE = 0.99
IDENTITY_PIXEL_TOLERANCE_PX = 1.0e-9
DIFFERENTIAL_RATIO_GATE = 0.80
DIFFERENTIAL_DECREASE_GATE_PX = 0.10

PROVENANCE_MISMATCH = "INSTANTANEOUS_VISUAL_FLOW_DETECTOR_KLT_PROVENANCE_MISMATCH"
SOURCE_INSUFFICIENT = "INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_SOURCE_INSUFFICIENT"
POSITIVE_CONTROL_FAILED = "INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_POSITIVE_CONTROL_FAILED"
KLT_PROPAGATION_DOMINANT = "INSTANTANEOUS_VISUAL_FLOW_KLT_PROPAGATION_ERROR_DOMINANT"
DETECTOR_DIFFERENTIAL_NOT_MATERIAL = "INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL"


@dataclass(frozen=True)
class DetectorMatch:
    track_index: int
    track: tracked.TrackObservation
    current_detector_pixel_px: tuple[float, float]


@dataclass(frozen=True)
class DetectorMatchResult:
    matches: tuple[DetectorMatch, ...]
    missing_identity_count: int
    duplicate_identity_count: int


@dataclass(frozen=True)
class EndpointBranchInputs:
    previous_normalized: Sequence[np.ndarray]
    current_normalized: Sequence[np.ndarray]


def _seed_identity_map(
    seeds: Sequence[tracked.TrackSeed],
) -> tuple[dict[tuple[int, int], tuple[float, float]], int]:
    result: dict[tuple[int, int], tuple[float, float]] = {}
    duplicates: set[tuple[int, int]] = set()
    for seed in seeds:
        identity = (seed.marker_id, seed.corner_index)
        if identity in result:
            duplicates.add(identity)
            continue
        result[identity] = seed.pixel_px
    for identity in duplicates:
        result.pop(identity, None)
    return result, len(duplicates)


def match_current_detector_seeds(
    tracks: Sequence[tracked.TrackObservation], seeds: Sequence[tracked.TrackSeed]
) -> DetectorMatchResult:
    seed_map, duplicate_count = _seed_identity_map(seeds)
    matches: list[DetectorMatch] = []
    missing = 0
    for index, track in enumerate(tracks):
        value = seed_map.get((track.marker_id, track.corner_index))
        if value is None:
            missing += 1
            continue
        matches.append(DetectorMatch(index, track, value))
    if duplicate_count:
        duplicate_identities = {
            (seed.marker_id, seed.corner_index)
            for seed in seeds
            if sum(
                1
                for other in seeds
                if (other.marker_id, other.corner_index) == (seed.marker_id, seed.corner_index)
            )
            > 1
        }
        matches = [
            item
            for item in matches
            if (item.track.marker_id, item.track.corner_index) not in duplicate_identities
        ]
    return DetectorMatchResult(tuple(matches), missing, duplicate_count)


def build_detector_branches(
    previous: Sequence[np.ndarray],
    klt_current: Sequence[np.ndarray],
    detector_current: Sequence[np.ndarray],
    physical_previous: Sequence[np.ndarray],
    physical_current: Sequence[np.ndarray],
) -> dict[str, EndpointBranchInputs]:
    count = len(previous)
    if not all(len(values) == count for values in (klt_current, detector_current, physical_previous, physical_current)):
        raise ValueError("endpoint sequence length mismatch")
    return {
        "C0": EndpointBranchInputs(previous, klt_current),
        "D0": EndpointBranchInputs(previous, detector_current),
        "F0": EndpointBranchInputs(physical_previous, physical_current),
    }


def differential_material_pass(detector_rms_px: float | None, klt_rms_px: float | None) -> bool:
    if detector_rms_px is None or klt_rms_px is None or klt_rms_px <= 0.0:
        return False
    return bool(
        detector_rms_px / klt_rms_px <= DIFFERENTIAL_RATIO_GATE
        and klt_rms_px - detector_rms_px >= DIFFERENTIAL_DECREASE_GATE_PX
    )


def classify(
    provenance_ok: bool,
    source_ok: bool,
    positive_control_ok: bool,
    deck_material_ok: bool,
    differential_material_ok: bool,
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not source_ok:
        return SOURCE_INSUFFICIENT
    if not positive_control_ok:
        return POSITIVE_CONTROL_FAILED
    if deck_material_ok and differential_material_ok:
        return KLT_PROPAGATION_DOMINANT
    return DETECTOR_DIFFERENTIAL_NOT_MATERIAL


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


def _pixel_difference(current_error: np.ndarray, previous_error: np.ndarray, current_info: Any, previous_info: Any) -> np.ndarray:
    return differential_predecessor._pixel_error(current_error, current_info) - differential_predecessor._pixel_error(
        previous_error, previous_info
    )


def _score_material_branch(
    candidates: Sequence[tracked_oracle.BranchCandidate],
    truth: Sequence[Any],
    baseline_count: int,
    c0_rmse: float,
) -> dict[str, Any]:
    return endpoint_predecessor._score_branch(candidates, truth, baseline_count, c0_rmse)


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

    full_c0: list[tracked_oracle.BranchCandidate] = []
    full_f0: list[tracked_oracle.BranchCandidate] = []
    common_branches: dict[str, list[tracked_oracle.BranchCandidate]] = {
        name: [] for name in ("C0", "D0", "F0")
    }
    failures = {
        "missing_image_receipt": 0,
        "missing_runtime_motion": 0,
        "missing_native_gt": 0,
        "missing_deck_gt": 0,
        "physical_geometry": 0,
        "physical_projection": 0,
        "previous_seed_missing_identity": 0,
        "previous_seed_duplicate_identity": 0,
        "current_detector_missing_identity": 0,
        "current_detector_duplicate_identity": 0,
        "origin_insufficient_tracks": 0,
        "origin_insufficient_markers": 0,
        "undistort": 0,
        "branch_solve": {name: 0 for name in common_branches},
    }
    previous_seed_max_pixel_mismatch = 0.0
    total_track_count = 0
    total_matched_track_count = 0
    supported_origin_count = 0

    klt_differential_errors_px: list[np.ndarray] = []
    detector_differential_errors_px: list[np.ndarray] = []
    detector_minus_klt_px: list[np.ndarray] = []
    klt_differential_errors_norm: list[np.ndarray] = []
    detector_differential_errors_norm: list[np.ndarray] = []
    detector_minus_klt_norm: list[np.ndarray] = []

    full_c0_ref_max_time = 0.0
    full_c0_ref_max_velocity = 0.0
    full_f0_ref_max_time = 0.0
    full_f0_ref_max_velocity = 0.0

    for rich in runtime["origins"]:
        origin = rich.origin
        total_track_count += len(origin.tracks)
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
            physical_previous_all = tuple(instant.normalized_projection(point) for point in physical_previous_points)
            physical_current_all = tuple(instant.normalized_projection(point) for point in physical_current_points)
        except ValueError:
            failures["physical_projection"] += 1
            continue

        runtime_points_all = origin.current_points_camera
        runtime_origin = origin.current_pose.tvec_camera_deck.reshape(3)
        dt_s = origin.current_time_s - origin.previous_time_s
        full_c0_candidate = visual_interaction.custom_geometry_branch_candidate(
            measurement_time_s=origin.current_time_s,
            current_points_camera=runtime_points_all,
            board_origin_camera=runtime_origin,
            previous_normalized=origin.b0_previous_normalized,
            current_normalized=rich.current_normalized,
            dt_s=dt_s,
            camera_twist=c0_twist,
        )
        full_f0_candidate = visual_interaction.custom_geometry_branch_candidate(
            measurement_time_s=origin.current_time_s,
            current_points_camera=runtime_points_all,
            board_origin_camera=runtime_origin,
            previous_normalized=physical_previous_all,
            current_normalized=physical_current_all,
            dt_s=dt_s,
            camera_twist=c0_twist,
        )
        c0_reference = residual._branch_candidate(
            origin,
            c0_twist.camera_velocity_ned_mps,
            c0_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            c0_twist.rotation_ned_camera,
        )
        if full_c0_candidate is None or c0_reference is None or full_f0_candidate is None:
            continue
        full_c0.append(full_c0_candidate)
        full_f0.append(full_f0_candidate)
        full_c0_ref_max_time = max(
            full_c0_ref_max_time,
            abs(full_c0_candidate.measurement_time_s - c0_reference.measurement_time_s),
        )
        full_c0_ref_max_velocity = max(
            full_c0_ref_max_velocity,
            float(
                np.linalg.norm(
                    np.asarray(full_c0_candidate.velocity_ned_mps) - np.asarray(c0_reference.velocity_ned_mps)
                )
            ),
        )
        f0_reference = visual_interaction.custom_geometry_branch_candidate(
            measurement_time_s=origin.current_time_s,
            current_points_camera=runtime_points_all,
            board_origin_camera=runtime_origin,
            previous_normalized=physical_previous_all,
            current_normalized=physical_current_all,
            dt_s=dt_s,
            camera_twist=c0_twist,
        )
        assert f0_reference is not None
        full_f0_ref_max_time = max(
            full_f0_ref_max_time,
            abs(full_f0_candidate.measurement_time_s - f0_reference.measurement_time_s),
        )
        full_f0_ref_max_velocity = max(
            full_f0_ref_max_velocity,
            float(
                np.linalg.norm(
                    np.asarray(full_f0_candidate.velocity_ned_mps) - np.asarray(f0_reference.velocity_ned_mps)
                )
            ),
        )

        previous_seed_map, previous_duplicates = _seed_identity_map(origin.previous_detector_seeds)
        failures["previous_seed_duplicate_identity"] += previous_duplicates
        previous_ok = True
        for track in origin.tracks:
            pixel = previous_seed_map.get((track.marker_id, track.corner_index))
            if pixel is None:
                failures["previous_seed_missing_identity"] += 1
                previous_ok = False
                continue
            mismatch = float(np.linalg.norm(np.asarray(track.previous_pixel_px) - np.asarray(pixel)))
            previous_seed_max_pixel_mismatch = max(previous_seed_max_pixel_mismatch, mismatch)
        if not previous_ok:
            continue

        match_result = match_current_detector_seeds(origin.tracks, origin.current_detector_seeds)
        failures["current_detector_missing_identity"] += match_result.missing_identity_count
        failures["current_detector_duplicate_identity"] += match_result.duplicate_identity_count
        matched = match_result.matches
        total_matched_track_count += len(matched)
        if len(matched) < tracked.MIN_TRACKS:
            failures["origin_insufficient_tracks"] += 1
            continue
        marker_count = len({item.track.marker_id for item in matched})
        if marker_count < tracked.MIN_MARKERS:
            failures["origin_insufficient_markers"] += 1
            continue

        previous_norm: list[np.ndarray] = []
        klt_current_norm: list[np.ndarray] = []
        detector_current_norm: list[np.ndarray] = []
        physical_previous: list[np.ndarray] = []
        physical_current: list[np.ndarray] = []
        current_points_camera: list[np.ndarray] = []
        common_ok = True
        for item in matched:
            index = item.track_index
            previous_value = tracked.undistort_pixel(item.track.previous_pixel_px, origin.previous_info)
            klt_value = tracked.undistort_pixel(item.track.current_pixel_px, origin.current_info)
            detector_value = tracked.undistort_pixel(item.current_detector_pixel_px, origin.current_info)
            if previous_value is None or klt_value is None or detector_value is None:
                failures["undistort"] += 1
                common_ok = False
                break
            previous_norm.append(previous_value)
            klt_current_norm.append(klt_value)
            detector_current_norm.append(detector_value)
            physical_previous.append(physical_previous_all[index])
            physical_current.append(physical_current_all[index])
            current_points_camera.append(origin.current_points_camera[index])

            klt_value_diff = differential_predecessor.endpoint_differential(
                previous_value, klt_value, physical_previous_all[index], physical_current_all[index]
            )
            detector_value_diff = differential_predecessor.endpoint_differential(
                previous_value, detector_value, physical_previous_all[index], physical_current_all[index]
            )
            klt_differential_errors_norm.append(klt_value_diff.differential_error)
            detector_differential_errors_norm.append(detector_value_diff.differential_error)
            detector_minus_klt_norm.append(detector_value - klt_value)
            klt_differential_errors_px.append(
                _pixel_difference(
                    klt_value_diff.endpoint_error_current,
                    klt_value_diff.endpoint_error_previous,
                    origin.current_info,
                    origin.previous_info,
                )
            )
            detector_differential_errors_px.append(
                _pixel_difference(
                    detector_value_diff.endpoint_error_current,
                    detector_value_diff.endpoint_error_previous,
                    origin.current_info,
                    origin.previous_info,
                )
            )
            detector_minus_klt_px.append(
                differential_predecessor._pixel_error(detector_value - klt_value, origin.current_info)
            )
        if not common_ok:
            continue

        supported_origin_count += 1
        branches = build_detector_branches(
            tuple(previous_norm),
            tuple(klt_current_norm),
            tuple(detector_current_norm),
            tuple(physical_previous),
            tuple(physical_current),
        )
        for name, inputs in branches.items():
            candidate = visual_interaction.custom_geometry_branch_candidate(
                measurement_time_s=origin.current_time_s,
                current_points_camera=tuple(current_points_camera),
                board_origin_camera=runtime_origin,
                previous_normalized=inputs.previous_normalized,
                current_normalized=inputs.current_normalized,
                dt_s=dt_s,
                camera_twist=c0_twist,
            )
            if candidate is None:
                failures["branch_solve"][name] += 1
                continue
            common_branches[name].append(candidate)

    baseline_count = len(b0_candidates)
    full_c0_score = tracked_oracle.score_branch(full_c0, deck_truth, baseline_count)
    full_f0_score = _score_material_branch(
        full_f0, deck_truth, baseline_count, float(full_c0_score["horizontal_velocity_rmse_mps"])
    )
    full_c0_metric_ok = endpoint_predecessor._metric_replay_pass(
        full_c0_score,
        endpoint_predecessor.C0_EXPECTED_COUNT,
        endpoint_predecessor.C0_EXPECTED_RMSE_MPS,
        endpoint_predecessor.C0_EXPECTED_P95_MPS,
        endpoint_predecessor.C0_EXPECTED_BEST_LAG_S,
    )
    full_f0_metric_ok = endpoint_predecessor._metric_replay_pass(
        full_f0_score,
        endpoint_predecessor.F0_EXPECTED_COUNT,
        endpoint_predecessor.F0_EXPECTED_RMSE_MPS,
        endpoint_predecessor.F0_EXPECTED_P95_MPS,
        endpoint_predecessor.F0_EXPECTED_BEST_LAG_S,
    )
    provenance_ok = bool(
        b0_replay["passed"]
        and b0_aggregate["passed"]
        and len(full_c0) == endpoint_predecessor.C0_EXPECTED_COUNT
        and len(full_f0) == endpoint_predecessor.F0_EXPECTED_COUNT
        and full_c0_ref_max_time <= endpoint_predecessor.BASELINE_TOLERANCE
        and full_c0_ref_max_velocity <= endpoint_predecessor.BASELINE_TOLERANCE
        and full_f0_ref_max_time <= endpoint_predecessor.BASELINE_TOLERANCE
        and full_f0_ref_max_velocity <= endpoint_predecessor.BASELINE_TOLERANCE
        and full_c0_metric_ok
        and full_f0_metric_ok
        and failures["previous_seed_missing_identity"] == 0
        and failures["previous_seed_duplicate_identity"] == 0
        and previous_seed_max_pixel_mismatch <= IDENTITY_PIXEL_TOLERANCE_PX
    )

    candidate_coverages = {
        name: len(values) / baseline_count if baseline_count else 0.0 for name, values in common_branches.items()
    }
    source_ok = bool(
        frame_validation.get("passed", False)
        and candidate_coverages["D0"] >= MIN_DETECTOR_CANDIDATE_COVERAGE
        and failures["current_detector_duplicate_identity"] == 0
        and failures["undistort"] == 0
    )

    common_count = len(common_branches["C0"])
    common_c0_score = tracked_oracle.score_branch(common_branches["C0"], deck_truth, common_count)
    common_c0_rmse = float(common_c0_score["horizontal_velocity_rmse_mps"])
    common_d0_score = _score_material_branch(common_branches["D0"], deck_truth, common_count, common_c0_rmse)
    common_f0_score = _score_material_branch(common_branches["F0"], deck_truth, common_count, common_c0_rmse)
    positive_control_ok = bool(
        common_f0_score["absolute_quality_pass"] and common_f0_score["material_recovery_pass"]
    )
    deck_material_ok = bool(common_d0_score["absolute_quality_pass"] and common_d0_score["material_recovery_pass"])

    klt_px_summary = differential_predecessor._vector_norm_summary(klt_differential_errors_px)
    detector_px_summary = differential_predecessor._vector_norm_summary(detector_differential_errors_px)
    differential_material_ok = differential_material_pass(
        float(detector_px_summary["rms"]) if detector_px_summary["rms"] is not None else None,
        float(klt_px_summary["rms"]) if klt_px_summary["rms"] is not None else None,
    )
    conclusion = classify(
        provenance_ok,
        source_ok,
        positive_control_ok,
        deck_material_ok,
        differential_material_ok,
    )

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_gates": {
            "min_detector_candidate_coverage": MIN_DETECTOR_CANDIDATE_COVERAGE,
            "identity_pixel_tolerance_px": IDENTITY_PIXEL_TOLERANCE_PX,
            "differential_ratio_gate": DIFFERENTIAL_RATIO_GATE,
            "differential_decrease_gate_px": DIFFERENTIAL_DECREASE_GATE_PX,
        },
        "b0_replay": b0_replay,
        "b0_aggregate": b0_aggregate,
        "full_predecessor_replay": {
            "C0": {
                "candidate_count": len(full_c0),
                "max_time_error_s": full_c0_ref_max_time,
                "max_velocity_error_mps": full_c0_ref_max_velocity,
                "metric_pass": full_c0_metric_ok,
                "score": full_c0_score,
            },
            "F0": {
                "candidate_count": len(full_f0),
                "max_time_error_s": full_f0_ref_max_time,
                "max_velocity_error_mps": full_f0_ref_max_velocity,
                "metric_pass": full_f0_metric_ok,
                "score": full_f0_score,
            },
        },
        "previous_detector_seed_provenance": {
            "max_pixel_mismatch": previous_seed_max_pixel_mismatch,
            "missing_identity_count": failures["previous_seed_missing_identity"],
            "duplicate_identity_count": failures["previous_seed_duplicate_identity"],
            "passed": provenance_ok,
        },
        "detector_support": {
            "eligible_origin_count": baseline_count,
            "supported_origin_count": supported_origin_count,
            "supported_origin_ratio": supported_origin_count / baseline_count if baseline_count else 0.0,
            "pooled_track_count": total_track_count,
            "pooled_matched_track_count": total_matched_track_count,
            "pooled_identity_ratio": total_matched_track_count / total_track_count if total_track_count else 0.0,
            "candidate_coverage": candidate_coverages,
        },
        "failure_counts": failures,
        "native_gt_frame_validation": frame_validation,
        "differential_statistics": {
            "normalized": {
                "klt_vs_physical": differential_predecessor._vector_norm_summary(klt_differential_errors_norm),
                "detector_vs_physical": differential_predecessor._vector_norm_summary(detector_differential_errors_norm),
                "detector_minus_klt": differential_predecessor._vector_norm_summary(detector_minus_klt_norm),
            },
            "pixel_equivalent": {
                "klt_vs_physical": klt_px_summary,
                "detector_vs_physical": detector_px_summary,
                "detector_minus_klt": differential_predecessor._vector_norm_summary(detector_minus_klt_px),
            },
            "detector_over_klt_rms_ratio": (
                float(detector_px_summary["rms"]) / float(klt_px_summary["rms"])
                if detector_px_summary["rms"] is not None
                and klt_px_summary["rms"] is not None
                and float(klt_px_summary["rms"]) > 0.0
                else None
            ),
            "klt_minus_detector_rms_px": (
                float(klt_px_summary["rms"]) - float(detector_px_summary["rms"])
                if detector_px_summary["rms"] is not None and klt_px_summary["rms"] is not None
                else None
            ),
            "material_recovery_pass": differential_material_ok,
        },
        "common_scores": {
            "C0": common_c0_score,
            "D0": common_d0_score,
            "F0": common_f0_score,
        },
        "provenance_pass": provenance_ok,
        "source_pass": source_ok,
        "positive_control_pass": positive_control_ok,
        "deck_material_pass": deck_material_ok,
        "differential_material_pass": differential_material_ok,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnose detector-vs-KLT differential visual flow.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["conclusion"] in {KLT_PROPAGATION_DOMINANT, DETECTOR_DIFFERENTIAL_NOT_MATERIAL} else 2


if __name__ == "__main__":
    raise SystemExit(main())
