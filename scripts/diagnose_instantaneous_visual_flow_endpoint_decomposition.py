#!/usr/bin/env python3
"""Offline previous/current visual-flow endpoint decomposition under coherent physical camera twist."""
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
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration, quaternion_to_rotation_matrix

NATIVE_GT_TOPIC = camera_interaction.NATIVE_GT_TOPIC
MIN_ENDPOINT_COVERAGE = 0.99
BASELINE_TOLERANCE = 1.0e-9
C0_EXPECTED_COUNT = 982
C0_EXPECTED_RMSE_MPS = 0.12824142073211642
C0_EXPECTED_P95_MPS = 0.20231136769148192
C0_EXPECTED_BEST_LAG_S = 0.0
F0_EXPECTED_COUNT = 982
F0_EXPECTED_RMSE_MPS = 0.07322382042964068
F0_EXPECTED_P95_MPS = 0.12083053957385854
F0_EXPECTED_BEST_LAG_S = 0.0

PROVENANCE_MISMATCH = "INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_PROVENANCE_MISMATCH"
SOURCE_INSUFFICIENT = "INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SOURCE_INSUFFICIENT"
POSITIVE_CONTROL_FAILED = "INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_POSITIVE_CONTROL_FAILED"
PREVIOUS_DOMINANT = "INSTANTANEOUS_VISUAL_FLOW_PREVIOUS_ENDPOINT_DOMINANT"
CURRENT_DOMINANT = "INSTANTANEOUS_VISUAL_FLOW_CURRENT_ENDPOINT_DOMINANT"
BOTH_INDEPENDENT = "INSTANTANEOUS_VISUAL_FLOW_BOTH_ENDPOINTS_INDEPENDENTLY_RECOVER"
ENDPOINT_INTERACTION = "INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED"


@dataclass(frozen=True)
class EndpointBranchInputs:
    previous_normalized: Sequence[np.ndarray]
    current_normalized: Sequence[np.ndarray]


def build_endpoint_branches(
    measured_previous: Sequence[np.ndarray],
    runtime_current: Sequence[np.ndarray],
    physical_previous: Sequence[np.ndarray],
    physical_current: Sequence[np.ndarray],
) -> dict[str, EndpointBranchInputs]:
    return {
        "C0": EndpointBranchInputs(measured_previous, runtime_current),
        "P0": EndpointBranchInputs(physical_previous, runtime_current),
        "Q0": EndpointBranchInputs(measured_previous, physical_current),
        "F0": EndpointBranchInputs(physical_previous, physical_current),
    }


def classify(
    provenance_ok: bool, source_ok: bool, positive_control_ok: bool, material: dict[str, bool]
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not source_ok:
        return SOURCE_INSUFFICIENT
    if not positive_control_ok:
        return POSITIVE_CONTROL_FAILED
    p0 = bool(material.get("P0", False))
    q0 = bool(material.get("Q0", False))
    if p0 and q0:
        return BOTH_INDEPENDENT
    if p0:
        return PREVIOUS_DOMINANT
    if q0:
        return CURRENT_DOMINANT
    return ENDPOINT_INTERACTION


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


def _metric_replay_pass(
    score: dict[str, Any], expected_count: int, expected_rmse: float, expected_p95: float, expected_lag: float
) -> bool:
    return bool(
        int(score.get("candidate_count", -1)) == expected_count
        and score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - expected_rmse) <= BASELINE_TOLERANCE
        and score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - expected_p95) <= BASELINE_TOLERANCE
        and score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"]) - expected_lag) <= BASELINE_TOLERANCE
    )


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

    branches: dict[str, list[tracked.BranchCandidate]] = {name: [] for name in ("C0", "P0", "Q0", "F0")}
    c0_reference: list[tracked.BranchCandidate] = []
    f0_reference: list[tracked.BranchCandidate] = []
    failures = {
        "missing_image_receipt": 0,
        "missing_runtime_motion": 0,
        "missing_native_gt": 0,
        "missing_deck_gt": 0,
        "physical_geometry": 0,
        "physical_projection": 0,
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

        endpoint_inputs = build_endpoint_branches(
            origin.b0_previous_normalized,
            rich.current_normalized,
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
            reference = c0_ref if name == "C0" else f0_ref if name == "F0" else None
            if reference is not None:
                time_error = abs(candidate.measurement_time_s - reference.measurement_time_s)
                velocity_error = float(
                    np.linalg.norm(np.asarray(candidate.velocity_ned_mps) - np.asarray(reference.velocity_ned_mps))
                )
                if name == "C0":
                    c0_max_time_mismatch = max(c0_max_time_mismatch, time_error)
                    c0_max_velocity_mismatch = max(c0_max_velocity_mismatch, velocity_error)
                else:
                    f0_max_time_mismatch = max(f0_max_time_mismatch, time_error)
                    f0_max_velocity_mismatch = max(f0_max_velocity_mismatch, velocity_error)

    baseline_count = len(b0_candidates)
    c0_score = tracked.score_branch(branches["C0"], deck_truth, baseline_count)
    f0_score = tracked.score_branch(branches["F0"], deck_truth, baseline_count)
    c0_metric_ok = _metric_replay_pass(
        c0_score, C0_EXPECTED_COUNT, C0_EXPECTED_RMSE_MPS, C0_EXPECTED_P95_MPS, C0_EXPECTED_BEST_LAG_S
    )
    f0_metric_ok = _metric_replay_pass(
        f0_score, F0_EXPECTED_COUNT, F0_EXPECTED_RMSE_MPS, F0_EXPECTED_P95_MPS, F0_EXPECTED_BEST_LAG_S
    )
    provenance_ok = bool(
        b0_replay["passed"]
        and b0_aggregate["passed"]
        and len(branches["C0"]) == len(c0_reference) == C0_EXPECTED_COUNT
        and len(branches["F0"]) == len(f0_reference) == F0_EXPECTED_COUNT
        and c0_max_time_mismatch <= BASELINE_TOLERANCE
        and c0_max_velocity_mismatch <= BASELINE_TOLERANCE
        and f0_max_time_mismatch <= BASELINE_TOLERANCE
        and f0_max_velocity_mismatch <= BASELINE_TOLERANCE
        and c0_metric_ok
        and f0_metric_ok
    )
    if not provenance_ok:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_accessed": True,
            "held_out_accessed": False,
            "c0_replay": {
                "max_time_error_s": c0_max_time_mismatch,
                "max_velocity_error_mps": c0_max_velocity_mismatch,
                "metric_pass": c0_metric_ok,
            },
            "f0_replay": {
                "max_time_error_s": f0_max_time_mismatch,
                "max_velocity_error_mps": f0_max_velocity_mismatch,
                "metric_pass": f0_metric_ok,
            },
            "conclusion": PROVENANCE_MISMATCH,
        }

    coverages = {name: len(values) / baseline_count if baseline_count else 0.0 for name, values in branches.items()}
    source_ok = bool(
        frame_validation.get("passed", False)
        and all(value >= MIN_ENDPOINT_COVERAGE for value in coverages.values())
        and failures["physical_geometry"] == 0
        and failures["physical_projection"] == 0
    )
    c0_rmse = float(c0_score["horizontal_velocity_rmse_mps"])
    scores = {
        "P0": _score_branch(branches["P0"], deck_truth, baseline_count, c0_rmse),
        "Q0": _score_branch(branches["Q0"], deck_truth, baseline_count, c0_rmse),
        "F0": _score_branch(branches["F0"], deck_truth, baseline_count, c0_rmse),
        "C0": c0_score,
    }
    f0_positive = bool(scores["F0"]["absolute_quality_pass"] and scores["F0"]["material_recovery_pass"])
    material = {
        "P0": bool(scores["P0"]["material_recovery_pass"]),
        "Q0": bool(scores["Q0"]["material_recovery_pass"]),
        "F0": bool(scores["F0"]["material_recovery_pass"]),
    }
    conclusion = classify(provenance_ok, source_ok, f0_positive, material)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_accessed": True,
        "held_out_accessed": False,
        "frozen_gates": {
            "min_endpoint_coverage": MIN_ENDPOINT_COVERAGE,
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
            "max_time_error_s": c0_max_time_mismatch,
            "max_velocity_error_mps": c0_max_velocity_mismatch,
            "metric_pass": c0_metric_ok,
        },
        "f0_replay": {
            "max_time_error_s": f0_max_time_mismatch,
            "max_velocity_error_mps": f0_max_velocity_mismatch,
            "metric_pass": f0_metric_ok,
        },
        "native_gt_frame_validation": frame_validation,
        "endpoint_coverage": coverages,
        "failure_counts": failures,
        "branch_semantics": {
            "C0": "measured previous endpoint + runtime current endpoint",
            "P0": "physical previous endpoint + runtime current endpoint",
            "Q0": "measured previous endpoint + physical current endpoint",
            "F0": "physical previous endpoint + physical current endpoint",
        },
        "scores": scores,
        "f0_positive_control_pass": f0_positive,
        "material_recovery": material,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnose previous/current normalized visual-flow endpoints.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, SOURCE_INSUFFICIENT, POSITIVE_CONTROL_FAILED} else 0


if __name__ == "__main__":
    raise SystemExit(main())
