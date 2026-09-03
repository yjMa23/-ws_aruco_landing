#!/usr/bin/env python3
"""Offline visual-flow/current-geometry decomposition under coherent physical camera twist."""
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
import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as linear_oracle
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration, quaternion_to_rotation_matrix
from evaluate_tracked_board_optical_flow_deck_velocity import TrackObservation

NATIVE_GT_TOPIC = camera_interaction.NATIVE_GT_TOPIC
MIN_VISUAL_COVERAGE = 0.99
BASELINE_TOLERANCE = 1.0e-9
C0_EXPECTED_COUNT = 982
C0_EXPECTED_RMSE_MPS = 0.12824142073211642
C0_EXPECTED_P95_MPS = 0.20231136769148192
C0_EXPECTED_BEST_LAG_S = 0.0

PROVENANCE_MISMATCH = "INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_PROVENANCE_MISMATCH"
SOURCE_INSUFFICIENT = "INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_SOURCE_INSUFFICIENT"
MODEL_INCONSISTENT = "INSTANTANEOUS_FIRST_ORDER_IMAGE_MOTION_MODEL_INCONSISTENT"
FLOW_DOMINANT = "INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT"
GEOMETRY_DOMINANT = "INSTANTANEOUS_CURRENT_BOARD_GEOMETRY_ERROR_DOMINANT"
BOTH_RECOVER = "INSTANTANEOUS_VISUAL_FLOW_AND_GEOMETRY_BOTH_RECOVER"
FLOW_GEOMETRY_INTERACTION = "INSTANTANEOUS_VISUAL_FLOW_GEOMETRY_INTERACTION_SUPPORTED"
SUBSTITUTION_NOT_MATERIAL = "INSTANTANEOUS_PHYSICAL_VISUAL_SUBSTITUTION_NOT_MATERIAL"


@dataclass(frozen=True)
class VisualBranchInputs:
    previous_normalized: Sequence[np.ndarray]
    current_normalized: Sequence[np.ndarray]
    current_points_camera: Sequence[np.ndarray]
    board_origin_camera: np.ndarray


def build_visual_branch_inputs(
    measured_previous: Sequence[np.ndarray],
    measured_current: Sequence[np.ndarray],
    physical_previous: Sequence[np.ndarray],
    physical_current: Sequence[np.ndarray],
    runtime_points: Sequence[np.ndarray],
    runtime_origin: np.ndarray,
    physical_points: Sequence[np.ndarray],
    physical_origin: np.ndarray,
) -> dict[str, VisualBranchInputs]:
    return {
        "C0": VisualBranchInputs(measured_previous, measured_current, runtime_points, runtime_origin),
        "F0": VisualBranchInputs(physical_previous, physical_current, runtime_points, runtime_origin),
        "G0": VisualBranchInputs(measured_previous, measured_current, physical_points, physical_origin),
        "FG0": VisualBranchInputs(physical_previous, physical_current, physical_points, physical_origin),
    }


def physical_current_geometry(
    tracks: Sequence[TrackObservation],
    calibrations: Sequence[BoardCalibration],
    deck_pose: GroundTruthPose,
    camera_position_ned: np.ndarray,
    rotation_ned_camera: np.ndarray,
) -> tuple[tuple[np.ndarray, ...], np.ndarray]:
    camera_position = np.asarray(camera_position_ned, dtype=np.float64).reshape(3)
    rotation = np.asarray(rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    points: list[np.ndarray] = []
    for track in tracks:
        point_ned = tracked._physical_corner_ned(track, calibrations, deck_pose)
        if point_ned is None:
            raise ValueError("missing physical Board corner")
        point_camera = rotation.T @ (np.asarray(point_ned, dtype=np.float64) - camera_position)
        if not np.all(np.isfinite(point_camera)):
            raise ValueError("nonfinite physical Board corner")
        points.append(point_camera)
    origin_camera = rotation.T @ (np.asarray(deck_pose.position_ned, dtype=np.float64) - camera_position)
    if not np.all(np.isfinite(origin_camera)):
        raise ValueError("nonfinite physical Board origin")
    return tuple(points), origin_camera


def custom_geometry_branch_candidate(
    *,
    measurement_time_s: float,
    current_points_camera: Sequence[np.ndarray],
    board_origin_camera: Sequence[float],
    previous_normalized: Sequence[np.ndarray],
    current_normalized: Sequence[np.ndarray],
    dt_s: float,
    camera_twist: instant.CameraTwist,
) -> tracked.BranchCandidate | None:
    system = instant.build_instantaneous_twist_system(
        current_points_camera,
        board_origin_camera,
        previous_normalized,
        current_normalized,
        dt_s,
        camera_twist.angular_velocity_camera_radps,
    )
    if system is None:
        return None
    solve = instant.solve_relative_deck_twist(*system)
    if solve is None:
        return None
    try:
        deck_velocity = instant.recover_deck_velocity_ned(
            solve.relative_linear_velocity_camera_mps,
            camera_twist.rotation_ned_camera,
            camera_twist.camera_velocity_ned_mps,
        )
    except ValueError:
        return None
    deck_omega = np.asarray(camera_twist.rotation_ned_camera, dtype=np.float64) @ solve.angular_velocity_deck_camera_radps
    if not np.all(np.isfinite(deck_velocity)) or not np.all(np.isfinite(deck_omega)):
        return None
    return tracked.BranchCandidate(
        measurement_time_s,
        measurement_time_s,
        tuple(float(value) for value in deck_velocity),
        tuple(float(value) for value in deck_omega),
    )


def classify(
    provenance_ok: bool, source_ok: bool, fg0_sanity_ok: bool, material: dict[str, bool]
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not source_ok:
        return SOURCE_INSUFFICIENT
    if not fg0_sanity_ok:
        return MODEL_INCONSISTENT
    f0 = bool(material.get("F0", False))
    g0 = bool(material.get("G0", False))
    fg0 = bool(material.get("FG0", False))
    if f0 and g0:
        return BOTH_RECOVER
    if f0:
        return FLOW_DOMINANT
    if g0:
        return GEOMETRY_DOMINANT
    if fg0:
        return FLOW_GEOMETRY_INTERACTION
    return SUBSTITUTION_NOT_MATERIAL


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


def _score_branch(
    candidates: Sequence[tracked.BranchCandidate],
    truth: Sequence[Any],
    baseline_count: int,
    c0_rmse: float,
) -> dict[str, Any]:
    score = tracked.score_branch(candidates, truth, baseline_count)
    rmse = score.get("horizontal_velocity_rmse_mps")
    score["rmse_ratio_vs_c0"] = float(rmse) / c0_rmse if rmse is not None else None
    score["absolute_rmse_decrease_vs_c0_mps"] = c0_rmse - float(rmse) if rmse is not None else None
    score["absolute_quality_pass"] = linear_oracle.absolute_quality_pass(score)
    score["material_recovery_pass"] = linear_oracle.material_recovery_pass(
        float(rmse) if rmse is not None else None, c0_rmse
    )
    return score


def _aggregate_c0_pass(score: dict[str, Any]) -> bool:
    checks = (
        int(score.get("candidate_count", -1)) == C0_EXPECTED_COUNT,
        score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - C0_EXPECTED_RMSE_MPS) <= BASELINE_TOLERANCE,
        score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - C0_EXPECTED_P95_MPS) <= BASELINE_TOLERANCE,
        score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"]) - C0_EXPECTED_BEST_LAG_S) <= BASELINE_TOLERANCE,
    )
    return all(checks)


def evaluate(episode_root: Path) -> dict[str, Any]:
    authoritative = instant.generate_candidate_source(episode_root)
    runtime = residual.generate_runtime_origins(episode_root)
    b0_replay = residual.runtime_replay_diagnostics(runtime["origins"], authoritative["candidates"])
    if not b0_replay["passed"]:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_accessed": False,
            "held_out_accessed": False,
            "b0_replay": b0_replay,
            "conclusion": PROVENANCE_MISMATCH,
        }

    deck_truth = instant.baseline.load_deck_truth(episode_root)
    b0_authoritative_score = instant.baseline.score_source(authoritative, deck_truth)
    b0_candidates = [item.b0_candidate for item in runtime["origins"]]
    b0_score = tracked.score_branch(b0_candidates, deck_truth, len(b0_candidates))
    b0_aggregate = linear_oracle._aggregate_replay_diagnostics(b0_authoritative_score, b0_score)
    if not b0_aggregate["passed"]:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_accessed": True,
            "held_out_accessed": False,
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

    branches: dict[str, list[tracked.BranchCandidate]] = {name: [] for name in ("C0", "F0", "G0", "FG0")}
    c0_reference: list[tracked.BranchCandidate] = []
    failures = {
        "missing_image_receipt": 0,
        "missing_runtime_motion": 0,
        "missing_native_gt": 0,
        "missing_deck_gt": 0,
        "physical_geometry": 0,
        "physical_projection": 0,
        "branch_solve": {name: 0 for name in branches},
    }
    c0_max_velocity_mismatch = 0.0
    c0_max_time_mismatch = 0.0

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
        deck_current = interpolate_ground_truth_pose(deck_pose_truth, origin.current_time_s)
        deck_previous = interpolate_ground_truth_pose(deck_pose_truth, origin.previous_time_s)
        if deck_current is None or deck_previous is None:
            failures["missing_deck_gt"] += 1
            continue

        twists = camera_interaction.build_camera_twist_branches(
            motion, rich.camera_twist, gt_current, camera_translation, rotation_body_camera
        )
        c0_twist = twists["C0"]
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

        try:
            previous_camera_position, previous_camera_rotation = ground_truth_camera_pose(
                _native_pose(gt_previous), camera_translation, camera_orientation
            )
            current_camera_position, current_camera_rotation = ground_truth_camera_pose(
                _native_pose(gt_current), camera_translation, camera_orientation
            )
            physical_previous_points, _physical_previous_origin = physical_current_geometry(
                origin.tracks,
                calibrations,
                deck_previous,
                previous_camera_position,
                previous_camera_rotation,
            )
            physical_current_points, physical_current_origin = physical_current_geometry(
                origin.tracks,
                calibrations,
                deck_current,
                current_camera_position,
                current_camera_rotation,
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

        visual_inputs = build_visual_branch_inputs(
            origin.b0_previous_normalized,
            rich.current_normalized,
            physical_previous,
            physical_current,
            origin.current_points_camera,
            origin.current_pose.tvec_camera_deck.reshape(3),
            physical_current_points,
            physical_current_origin,
        )
        for name, inputs in visual_inputs.items():
            candidate = custom_geometry_branch_candidate(
                measurement_time_s=origin.current_time_s,
                current_points_camera=inputs.current_points_camera,
                board_origin_camera=inputs.board_origin_camera,
                previous_normalized=inputs.previous_normalized,
                current_normalized=inputs.current_normalized,
                dt_s=origin.current_time_s - origin.previous_time_s,
                camera_twist=c0_twist,
            )
            if candidate is None:
                failures["branch_solve"][name] += 1
                continue
            branches[name].append(candidate)
            if name == "C0":
                c0_max_time_mismatch = max(
                    c0_max_time_mismatch, abs(candidate.measurement_time_s - c0_ref.measurement_time_s)
                )
                delta = np.asarray(candidate.velocity_ned_mps) - np.asarray(c0_ref.velocity_ned_mps)
                c0_max_velocity_mismatch = max(c0_max_velocity_mismatch, float(np.linalg.norm(delta)))

    baseline_count = len(b0_candidates)
    c0_score = tracked.score_branch(branches["C0"], deck_truth, baseline_count)
    c0_provenance_ok = bool(
        len(branches["C0"]) == len(c0_reference) == C0_EXPECTED_COUNT
        and c0_max_time_mismatch <= BASELINE_TOLERANCE
        and c0_max_velocity_mismatch <= BASELINE_TOLERANCE
        and _aggregate_c0_pass(c0_score)
    )
    provenance_ok = bool(b0_replay["passed"] and b0_aggregate["passed"] and c0_provenance_ok)
    if not provenance_ok:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_accessed": True,
            "held_out_accessed": False,
            "b0_replay": b0_replay,
            "b0_aggregate": b0_aggregate,
            "c0_replay": {
                "candidate_count": len(branches["C0"]),
                "reference_count": len(c0_reference),
                "max_time_error_s": c0_max_time_mismatch,
                "max_velocity_error_mps": c0_max_velocity_mismatch,
                "aggregate_pass": _aggregate_c0_pass(c0_score),
            },
            "c0_score": c0_score,
            "conclusion": PROVENANCE_MISMATCH,
        }

    coverages = {name: len(values) / baseline_count if baseline_count else 0.0 for name, values in branches.items()}
    source_ok = bool(
        frame_validation.get("passed", False)
        and all(value >= MIN_VISUAL_COVERAGE for value in coverages.values())
        and failures["physical_geometry"] == 0
        and failures["physical_projection"] == 0
    )
    c0_rmse = float(c0_score["horizontal_velocity_rmse_mps"])
    scores = {
        name: _score_branch(values, deck_truth, baseline_count, c0_rmse)
        for name, values in branches.items()
        if name != "C0"
    }
    scores["C0"] = c0_score
    fg0_sanity = bool(scores["FG0"]["absolute_quality_pass"])
    material = {name: bool(scores[name]["material_recovery_pass"]) for name in ("F0", "G0", "FG0")}
    conclusion = classify(provenance_ok, source_ok, fg0_sanity, material)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_accessed": True,
        "held_out_accessed": False,
        "frozen_gates": {
            "min_visual_coverage": MIN_VISUAL_COVERAGE,
            "velocity_rmse_gate_mps": linear_oracle.VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": linear_oracle.VELOCITY_P95_GATE_MPS,
            "best_abs_lag_gate_s": linear_oracle.BEST_ABS_LAG_GATE_S,
            "worst_block_rmse_gate_mps": linear_oracle.WORST_BLOCK_RMSE_GATE_MPS,
            "material_ratio_gate": linear_oracle.MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": linear_oracle.MATERIAL_DECREASE_GATE_MPS,
        },
        "b0_replay": b0_replay,
        "b0_aggregate": b0_aggregate,
        "c0_replay": {
            "candidate_count": len(branches["C0"]),
            "reference_count": len(c0_reference),
            "max_time_error_s": c0_max_time_mismatch,
            "max_velocity_error_mps": c0_max_velocity_mismatch,
            "aggregate_pass": _aggregate_c0_pass(c0_score),
        },
        "native_gt_frame_validation": frame_validation,
        "visual_coverage": coverages,
        "failure_counts": failures,
        "branch_semantics": {
            "C0": "physical camera twist + measured flow + runtime current geometry",
            "F0": "physical camera twist + physical same-corner flow + runtime current geometry",
            "G0": "physical camera twist + measured flow + physical current geometry",
            "FG0": "physical camera twist + physical same-corner flow + physical current geometry",
        },
        "scores": scores,
        "fg0_positive_control_pass": fg0_sanity,
        "material_recovery": material,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Diagnose visual-flow/current-geometry interaction under coherent physical camera twist."
    )
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, SOURCE_INSUFFICIENT} else 0


if __name__ == "__main__":
    raise SystemExit(main())
