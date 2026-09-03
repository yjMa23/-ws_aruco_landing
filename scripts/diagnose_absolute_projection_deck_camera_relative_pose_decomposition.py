#!/usr/bin/env python3
"""Offline deck-to-camera relative-pose decomposition for absolute Board projection bias."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import diagnose_instantaneous_visual_flow_detector_vs_klt_differential_flow as detector_diag
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import evaluate_tracked_board_optical_flow_deck_velocity as tracked
from diagnose_instantaneous_visual_flow_current_anchor_relative_motion_reanchor import (
    RigidTransform,
    deck_to_camera_transform,
)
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

NATIVE_GT_TOPIC = camera_interaction.NATIVE_GT_TOPIC
EXPECTED_ORIGIN_COUNT = 982
EXPECTED_IDENTITY_COUNT = 15536
EXPECTED_CURRENT_KLT_PHYSICAL_RMS_PX = 7.501279909495805
PROVENANCE_TOLERANCE = 1.0e-9
SEMANTIC_TOLERANCE = 1.0e-12
POSITIVE_RMS_GATE_PX = 1.0
POSITIVE_P95_GATE_PX = 2.0
POSITIVE_WORST_BLOCK_GATE_PX = 1.5
MATERIAL_RATIO_GATE = 0.80
MATERIAL_DECREASE_GATE_PX = 1.0

PROVENANCE_MISMATCH = "ABSOLUTE_PROJECTION_RELATIVE_POSE_PROVENANCE_MISMATCH"
POSITIVE_CONTROL_FAILED = "ABSOLUTE_PROJECTION_RUNTIME_PNP_POSITIVE_CONTROL_FAILED"
ROTATION_DOMINANT = "ABSOLUTE_PROJECTION_RELATIVE_ROTATION_DOMINANT"
TRANSLATION_DOMINANT = "ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT"
BOTH_INDEPENDENT = "ABSOLUTE_PROJECTION_ROTATION_TRANSLATION_INDEPENDENT_RECOVERY"
RELATIVE_POSE_INTERACTION = "ABSOLUTE_PROJECTION_RELATIVE_POSE_INTERACTION_SUPPORTED"


@dataclass(frozen=True)
class ProjectionObservation:
    time_s: float
    marker_id: int
    corner_index: int
    detector_pixel_px: np.ndarray
    klt_pixel_px: np.ndarray
    camera_info: Any
    board_corner_deck_m: np.ndarray
    gt_relative_pose: RigidTransform
    pnp_relative_pose: RigidTransform


def build_relative_pose_branches(
    gt: RigidTransform, pnp: RigidTransform
) -> dict[str, RigidTransform]:
    return {
        "G0": RigidTransform(np.asarray(gt.rotation), np.asarray(gt.translation)),
        "R0": RigidTransform(np.asarray(pnp.rotation), np.asarray(gt.translation)),
        "T0": RigidTransform(np.asarray(gt.rotation), np.asarray(pnp.translation)),
        "P0": RigidTransform(np.asarray(pnp.rotation), np.asarray(pnp.translation)),
    }


def project_board_corner_normalized(transform: RigidTransform, point_deck_m: Sequence[float]) -> np.ndarray:
    rotation = np.asarray(transform.rotation, dtype=np.float64).reshape(3, 3)
    translation = np.asarray(transform.translation, dtype=np.float64).reshape(3)
    point = rotation @ np.asarray(point_deck_m, dtype=np.float64).reshape(3) + translation
    if not np.all(np.isfinite(point)) or point[2] <= 1.0e-9:
        raise ValueError("invalid projected Board corner depth")
    return point[:2] / point[2]


def _project_board_corner_pixel(
    transform: RigidTransform, point_deck_m: Sequence[float], camera_info: Any
) -> np.ndarray:
    rotation = np.asarray(transform.rotation, dtype=np.float64).reshape(3, 3)
    translation = np.asarray(transform.translation, dtype=np.float64).reshape(3)
    rvec, _ = cv2.Rodrigues(rotation)
    point = np.asarray(point_deck_m, dtype=np.float64).reshape(1, 1, 3)
    projected, _ = cv2.projectPoints(
        point,
        rvec,
        translation.reshape(3, 1),
        np.asarray(camera_info.camera_matrix, dtype=np.float64),
        np.asarray(camera_info.distortion, dtype=np.float64),
    )
    value = projected.reshape(2)
    if not np.all(np.isfinite(value)):
        raise ValueError("nonfinite projected pixel")
    return value


def material_recovery_pass(branch_rms_px: float | None, baseline_rms_px: float | None) -> bool:
    if branch_rms_px is None or baseline_rms_px is None or baseline_rms_px <= 0.0:
        return False
    if not math.isfinite(branch_rms_px) or not math.isfinite(baseline_rms_px):
        return False
    return bool(
        branch_rms_px / baseline_rms_px <= MATERIAL_RATIO_GATE
        and baseline_rms_px - branch_rms_px >= MATERIAL_DECREASE_GATE_PX
    )


def positive_control_pass(score: dict[str, Any]) -> bool:
    return bool(
        score.get("rms_px") is not None
        and float(score["rms_px"]) <= POSITIVE_RMS_GATE_PX
        and score.get("p95_px") is not None
        and float(score["p95_px"]) <= POSITIVE_P95_GATE_PX
        and int(score.get("blocks", 0)) == 5
        and score.get("worst_block_rms_px") is not None
        and float(score["worst_block_rms_px"]) <= POSITIVE_WORST_BLOCK_GATE_PX
    )


def classify(provenance_ok: bool, positive_ok: bool, rotation_ok: bool, translation_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not positive_ok:
        return POSITIVE_CONTROL_FAILED
    if rotation_ok and translation_ok:
        return BOTH_INDEPENDENT
    if rotation_ok:
        return ROTATION_DOMINANT
    if translation_ok:
        return TRANSLATION_DOMINANT
    return RELATIVE_POSE_INTERACTION


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


def _summary(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return {"count": 0, "rms": None, "p95": None, "max": None}
    array = np.asarray(values, dtype=np.float64)
    return {
        "count": int(array.size),
        "rms": float(math.sqrt(float(np.mean(array * array)))),
        "p95": float(np.quantile(array, 0.95)),
        "max": float(np.max(array)),
    }


def _score_pixel_errors(records: Sequence[tuple[float, float]]) -> dict[str, Any]:
    ordered = sorted(records, key=lambda item: item[0])
    errors = [value for _time, value in ordered]
    summary = _summary(errors)
    blocks: list[dict[str, Any]] = []
    if ordered:
        indices = np.array_split(np.arange(len(ordered)), 5)
        for block_index, block_indices in enumerate(indices):
            block_values = [ordered[int(index)][1] for index in block_indices]
            block = _summary(block_values)
            blocks.append({"block": block_index, "count": block["count"], "rms_px": block["rms"]})
    block_rms = [float(item["rms_px"]) for item in blocks if item["rms_px"] is not None]
    return {
        "count": summary["count"],
        "rms_px": summary["rms"],
        "p95_px": summary["p95"],
        "max_px": summary["max"],
        "blocks": len(blocks),
        "chronological_blocks": blocks,
        "worst_block_rms_px": max(block_rms) if block_rms else None,
    }


def _rotation_angle(first: np.ndarray, second: np.ndarray) -> float:
    delta = np.asarray(first).reshape(3, 3).T @ np.asarray(second).reshape(3, 3)
    cosine = max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return float(math.acos(cosine))


def evaluate(episode_root: Path) -> dict[str, Any]:
    runtime = residual.generate_runtime_origins(episode_root)
    origins = runtime["origins"]
    native = audit.load_gt_vlp_mapper_support(episode_root, gt_topic=NATIVE_GT_TOPIC)
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    deck_pose_truth, _legacy_uav_truth = load_pose_oracles(episode_root)
    calibrations: list[BoardCalibration] = runtime["calibrations"]
    calibration_map = {item.marker_id: item for item in calibrations}
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    camera_orientation = runtime["camera_orientation"]

    failures = {
        "missing_native_gt": 0,
        "missing_deck_gt": 0,
        "current_detector_missing_identity": 0,
        "current_detector_duplicate_identity": 0,
        "missing_calibration": 0,
        "undistort": 0,
        "projection": {name: 0 for name in ("G0", "R0", "T0", "P0")},
    }
    semantic_max = 0.0
    observations: list[ProjectionObservation] = []
    klt_g0_records: list[tuple[float, float]] = []
    rotation_diffs: list[float] = []
    translation_norms: list[float] = []
    translation_components: list[np.ndarray] = []
    supported_origins = 0

    for rich in origins:
        origin = rich.origin
        gt_result = camera_interaction.interpolate_native_gt_sample_strict(gt_samples, origin.current_time_s)
        if gt_result is None:
            failures["missing_native_gt"] += 1
            continue
        deck_pose = interpolate_ground_truth_pose(deck_pose_truth, origin.current_time_s)
        if deck_pose is None:
            failures["missing_deck_gt"] += 1
            continue
        current_matches = detector_diag.match_current_detector_seeds(origin.tracks, origin.current_detector_seeds)
        failures["current_detector_missing_identity"] += current_matches.missing_identity_count
        failures["current_detector_duplicate_identity"] += current_matches.duplicate_identity_count
        if len(current_matches.matches) != len(origin.tracks):
            continue

        gt_camera_pos, gt_camera_rot = ground_truth_camera_pose(
            _native_pose(gt_result[0]), camera_translation, camera_orientation
        )
        gt_deck_rot = quaternion_to_rotation_matrix(deck_pose.orientation_wxyz)
        gt_relative = deck_to_camera_transform(
            gt_camera_pos,
            gt_camera_rot,
            deck_pose.position_ned,
            gt_deck_rot,
        )
        pnp_relative = RigidTransform(
            np.asarray(origin.current_pose.rotation_camera_deck, dtype=np.float64).reshape(3, 3),
            np.asarray(origin.current_pose.tvec_camera_deck, dtype=np.float64).reshape(3),
        )
        rotation_diffs.append(_rotation_angle(gt_relative.rotation, pnp_relative.rotation))
        translation_delta = np.asarray(pnp_relative.translation) - np.asarray(gt_relative.translation)
        translation_norms.append(float(np.linalg.norm(translation_delta)))
        translation_components.append(translation_delta)

        origin_supported = True
        for match in current_matches.matches:
            track = match.track
            calibration = calibration_map.get(track.marker_id)
            if calibration is None:
                failures["missing_calibration"] += 1
                origin_supported = False
                break
            corners = board_marker_object_corners(calibration)
            point_deck = np.asarray(corners[track.corner_index], dtype=np.float64)
            measured_current = tracked.undistort_pixel(track.current_pixel_px, origin.current_info)
            runtime_current = instant.normalized_projection(origin.current_points_camera[match.track_index])
            if measured_current is None:
                failures["undistort"] += 1
                origin_supported = False
                break
            semantic_max = max(semantic_max, float(np.linalg.norm(runtime_current - measured_current)))
            observation = ProjectionObservation(
                origin.current_time_s,
                track.marker_id,
                track.corner_index,
                np.asarray(match.current_detector_pixel_px, dtype=np.float64),
                np.asarray(track.current_pixel_px, dtype=np.float64),
                origin.current_info,
                point_deck,
                gt_relative,
                pnp_relative,
            )
            observations.append(observation)
            try:
                g0_pixel = _project_board_corner_pixel(gt_relative, point_deck, origin.current_info)
            except ValueError:
                failures["projection"]["G0"] += 1
                origin_supported = False
                break
            klt_g0_records.append((origin.current_time_s, float(np.linalg.norm(g0_pixel - observation.klt_pixel_px))))
        if origin_supported:
            supported_origins += 1

    branch_detector_records: dict[str, list[tuple[float, float]]] = {name: [] for name in ("G0", "R0", "T0", "P0")}
    branch_klt_records: dict[str, list[tuple[float, float]]] = {name: [] for name in ("G0", "R0", "T0", "P0")}
    marker_errors: dict[str, dict[int, list[float]]] = {name: {} for name in branch_detector_records}
    for observation in observations:
        branches = build_relative_pose_branches(observation.gt_relative_pose, observation.pnp_relative_pose)
        for name, transform in branches.items():
            try:
                pixel = _project_board_corner_pixel(transform, observation.board_corner_deck_m, observation.camera_info)
            except ValueError:
                failures["projection"][name] += 1
                continue
            detector_error = float(np.linalg.norm(pixel - observation.detector_pixel_px))
            klt_error = float(np.linalg.norm(pixel - observation.klt_pixel_px))
            branch_detector_records[name].append((observation.time_s, detector_error))
            branch_klt_records[name].append((observation.time_s, klt_error))
            marker_errors[name].setdefault(observation.marker_id, []).append(detector_error)

    detector_scores = {name: _score_pixel_errors(records) for name, records in branch_detector_records.items()}
    klt_scores = {name: _score_pixel_errors(records) for name, records in branch_klt_records.items()}
    per_marker = {
        name: {str(marker): _summary(values) for marker, values in sorted(by_marker.items())}
        for name, by_marker in marker_errors.items()
    }
    g0_detector_rms = detector_scores["G0"].get("rms_px")
    rotation_material = material_recovery_pass(detector_scores["R0"].get("rms_px"), g0_detector_rms)
    translation_material = material_recovery_pass(detector_scores["T0"].get("rms_px"), g0_detector_rms)
    positive_ok = positive_control_pass(detector_scores["P0"])

    klt_g0 = _score_pixel_errors(klt_g0_records)
    provenance_ok = bool(
        len(origins) == EXPECTED_ORIGIN_COUNT
        and supported_origins == EXPECTED_ORIGIN_COUNT
        and len(observations) == EXPECTED_IDENTITY_COUNT
        and semantic_max <= SEMANTIC_TOLERANCE
        and frame_validation.get("passed", False)
        and klt_g0.get("rms_px") is not None
        and abs(float(klt_g0["rms_px"]) - EXPECTED_CURRENT_KLT_PHYSICAL_RMS_PX) <= PROVENANCE_TOLERANCE
        and failures["current_detector_missing_identity"] == 0
        and failures["current_detector_duplicate_identity"] == 0
        and failures["missing_calibration"] == 0
        and failures["undistort"] == 0
    )
    conclusion = classify(provenance_ok, positive_ok, rotation_material, translation_material)

    translation_array = np.asarray(translation_components, dtype=np.float64) if translation_components else np.empty((0, 3))
    translation_component_summary = {}
    for index, label in enumerate(("x", "y", "z")):
        translation_component_summary[label] = _summary(np.abs(translation_array[:, index]).tolist()) if translation_array.size else _summary([])

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_gates": {
            "positive_rms_gate_px": POSITIVE_RMS_GATE_PX,
            "positive_p95_gate_px": POSITIVE_P95_GATE_PX,
            "positive_worst_block_gate_px": POSITIVE_WORST_BLOCK_GATE_PX,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "material_decrease_gate_px": MATERIAL_DECREASE_GATE_PX,
        },
        "provenance": {
            "origin_count": len(origins),
            "supported_origin_count": supported_origins,
            "identity_count": len(observations),
            "runtime_current_semantic_max_normalized_mismatch": semantic_max,
            "native_gt_frame_validation": frame_validation,
            "g0_klt_replay": klt_g0,
            "passed": provenance_ok,
        },
        "failure_counts": failures,
        "relative_pose_difference": {
            "rotation_angle_rad": _summary(rotation_diffs),
            "translation_norm_m": _summary(translation_norms),
            "absolute_translation_components_m": translation_component_summary,
        },
        "detector_scores": detector_scores,
        "klt_scores": klt_scores,
        "per_marker_detector_errors": per_marker,
        "positive_control_pass": positive_ok,
        "material_recovery": {"R0": rotation_material, "T0": translation_material},
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Decompose absolute projection bias by deck-camera relative pose.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, POSITIVE_CONTROL_FAILED} else 0


if __name__ == "__main__":
    raise SystemExit(main())
