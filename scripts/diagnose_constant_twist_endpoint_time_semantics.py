#!/usr/bin/env python3
"""Diagnose midpoint/average semantics of the frozen O3 constant-twist estimator."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    build_common_variants,
    interpolate_ground_truth_pose,
    load_pose_oracles,
    solve_variant,
)
from evaluate_deck_motion_shadow import RigidState, interpolate_truth, percentile
from evaluate_joint_image_space_planar_board_pose_twist import (
    CornerFrame,
    JointCandidate,
    collect_causal_corner_window,
    score_joint_source,
    window_has_minimum_evidence,
)
from evaluate_raw_image_multiframe_planar_board_twist import load_deck_truth, numeric_summary

WINDOW_S = 0.20
MIDPOINT_OFFSET_S = 0.10
REFERENCE_RMSE_GATE_MPS = 0.02
REFERENCE_P95_GATE_MPS = 0.04
REFERENCE_IMPROVEMENT_RATIO_GATE = 0.50
CA_ENDPOINT_COVERAGE_GATE = 0.95
CA_ENDPOINT_RMSE_GATE_MPS = 0.02
CA_ENDPOINT_P95_GATE_MPS = 0.04
O3_EXPECTED_RMSE_MPS = 0.03903661150312011
O3_EXPECTED_P95_MPS = 0.057226449469828196
O3_EXPECTED_BEST_LAG_S = 0.10
O3_REPRODUCTION_TOLERANCE_MPS = 5.0e-4
O3_REPRODUCTION_TOLERANCE_LAG_S = 0.01

SUPPORTED = "CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED"
MIDPOINT_ONLY = "CONSTANT_TWIST_MIDPOINT_SEMANTICS_SUPPORTED_CA_ENDPOINT_HEADROOM_NOT_ESTABLISHED"
NOT_SUPPORTED = "CONSTANT_TWIST_ENDPOINT_TIME_HYPOTHESIS_NOT_SUPPORTED"
PROVENANCE_MISMATCH = "CONSTANT_TWIST_ENDPOINT_TIME_DIAGNOSIS_PROVENANCE_MISMATCH"


@dataclass(frozen=True)
class EndpointVelocitySample:
    sample_time_s: float
    velocity_ned_mps: tuple[float, float, float]


def horizontal_error(a: Sequence[float], b: Sequence[float]) -> float:
    return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))


def average_velocity_from_positions(
    deck_poses: Sequence[GroundTruthPose],
    end_time_s: float,
    window_s: float = WINDOW_S,
) -> tuple[float, float, float] | None:
    if not math.isfinite(end_time_s) or not math.isfinite(window_s) or window_s <= 0.0:
        return None
    end = interpolate_ground_truth_pose(deck_poses, end_time_s)
    start = interpolate_ground_truth_pose(deck_poses, end_time_s - window_s)
    if end is None or start is None:
        return None
    return tuple(
        (end.position_ned[index] - start.position_ned[index]) / window_s
        for index in range(3)
    )  # type: ignore[return-value]


def fit_quadratic_endpoint_velocity(
    times_s: Sequence[float],
    positions: Sequence[Sequence[float]],
    origin_time_s: float,
) -> tuple[float, float, float] | None:
    if len(times_s) != len(positions) or len(times_s) < 3:
        return None
    tau = np.asarray([float(value) - origin_time_s for value in times_s], dtype=np.float64)
    if not np.all(np.isfinite(tau)) or np.any(tau > 1.0e-12):
        return None
    if float(np.max(tau) - np.min(tau)) + 1.0e-12 < 0.06:
        return None
    values = np.asarray(positions, dtype=np.float64)
    if values.shape != (len(times_s), 3) or not np.all(np.isfinite(values)):
        return None
    design = np.column_stack((np.ones_like(tau), tau, 0.5 * tau * tau))
    if np.linalg.matrix_rank(design) < 3:
        return None
    coefficients, _residuals, _rank, _singular = np.linalg.lstsq(design, values, rcond=None)
    velocity = coefficients[1, :]
    if not np.all(np.isfinite(velocity)):
        return None
    return tuple(float(value) for value in velocity)  # type: ignore[return-value]


def score_candidate_reference(
    candidates: Sequence[JointCandidate],
    references: dict[float, tuple[float, float, float]],
) -> dict[str, Any]:
    errors = [
        horizontal_error(candidate.linear_velocity_ned_mps, references[candidate.sample_time_s])
        for candidate in candidates
        if candidate.sample_time_s in references
    ]
    return {
        "count": len(errors),
        "horizontal_error_mps": numeric_summary(errors),
        "rmse_mps": (
            math.sqrt(sum(value * value for value in errors) / len(errors)) if errors else None
        ),
        "p95_mps": percentile(errors, 0.95) if errors else None,
    }


def endpoint_model_samples(
    frames: Sequence[CornerFrame],
    deck_poses: Sequence[GroundTruthPose],
) -> tuple[list[EndpointVelocitySample], int]:
    samples: list[EndpointVelocitySample] = []
    failed = 0
    for origin in frames:
        window = collect_causal_corner_window(frames, origin.sample_time_s, WINDOW_S)
        if not window_has_minimum_evidence(window):
            continue
        gt_positions: list[tuple[float, float, float]] = []
        times: list[float] = []
        valid = True
        for frame in window:
            pose = interpolate_ground_truth_pose(deck_poses, frame.sample_time_s)
            if pose is None:
                valid = False
                break
            times.append(frame.sample_time_s)
            gt_positions.append(pose.position_ned)
        if not valid:
            failed += 1
            continue
        velocity = fit_quadratic_endpoint_velocity(times, gt_positions, origin.sample_time_s)
        if velocity is None:
            failed += 1
            continue
        samples.append(EndpointVelocitySample(origin.sample_time_s, velocity))
    return samples, failed


def score_endpoint_model(
    samples: Sequence[EndpointVelocitySample],
    truth: Sequence[RigidState],
    eligible_origin_count: int,
) -> dict[str, Any]:
    errors: list[float] = []
    for sample in samples:
        actual = interpolate_truth(truth, sample.sample_time_s)
        if actual is None:
            continue
        errors.append(horizontal_error(sample.velocity_ned_mps, actual.linear_velocity))
    coverage = len(samples) / eligible_origin_count if eligible_origin_count else 0.0
    rmse = math.sqrt(sum(value * value for value in errors) / len(errors)) if errors else None
    p95 = percentile(errors, 0.95) if errors else None
    passed = bool(
        coverage >= CA_ENDPOINT_COVERAGE_GATE - 1.0e-12
        and rmse is not None
        and rmse <= CA_ENDPOINT_RMSE_GATE_MPS + 1.0e-12
        and p95 is not None
        and p95 <= CA_ENDPOINT_P95_GATE_MPS + 1.0e-12
    )
    return {
        "sample_count": len(samples),
        "eligible_origin_count": eligible_origin_count,
        "coverage": coverage,
        "horizontal_error_mps": numeric_summary(errors),
        "rmse_mps": rmse,
        "p95_mps": p95,
        "passed": passed,
    }


def midpoint_semantics_pass(
    current_rmse: float | None,
    midpoint_score: dict[str, Any],
    average_score: dict[str, Any],
) -> tuple[bool, str | None]:
    if current_rmse is None or current_rmse <= 0.0:
        return False, None
    choices = []
    for name, score in (("midpoint", midpoint_score), ("average", average_score)):
        rmse = score.get("rmse_mps")
        p95 = score.get("p95_mps")
        if rmse is None or p95 is None:
            continue
        choices.append((float(rmse), float(p95), name))
    if not choices:
        return False, None
    rmse, p95, name = min(choices, key=lambda item: (item[0], item[1], item[2]))
    return (
        rmse <= REFERENCE_RMSE_GATE_MPS + 1.0e-12
        and p95 <= REFERENCE_P95_GATE_MPS + 1.0e-12
        and rmse <= REFERENCE_IMPROVEMENT_RATIO_GATE * current_rmse + 1.0e-12,
        name,
    )


def classify_endpoint_semantics(
    provenance_pass: bool,
    midpoint_pass: bool,
    ca_endpoint_pass: bool,
) -> str:
    if not provenance_pass:
        return PROVENANCE_MISMATCH
    if not midpoint_pass:
        return NOT_SUPPORTED
    if ca_endpoint_pass:
        return SUPPORTED
    return MIDPOINT_ONLY


def evaluate(episode_root: Path) -> dict[str, Any]:
    variants = build_common_variants(episode_root)
    o3_frames: list[CornerFrame] = variants["O3"]
    candidates, insufficient, solver_failures = solve_variant(o3_frames)
    truth = load_deck_truth(episode_root)
    deck_poses, _uav_poses = load_pose_oracles(episode_root)
    current_score = score_joint_source(candidates, truth, int(variants["common_origin_count"]))
    provenance_pass = bool(
        current_score["horizontal_velocity_rmse_mps"] is not None
        and abs(current_score["horizontal_velocity_rmse_mps"] - O3_EXPECTED_RMSE_MPS)
        <= O3_REPRODUCTION_TOLERANCE_MPS
        and current_score["horizontal_velocity_p95_mps"] is not None
        and abs(current_score["horizontal_velocity_p95_mps"] - O3_EXPECTED_P95_MPS)
        <= O3_REPRODUCTION_TOLERANCE_MPS
        and current_score["best_lag_s"] is not None
        and abs(current_score["best_lag_s"] - O3_EXPECTED_BEST_LAG_S)
        <= O3_REPRODUCTION_TOLERANCE_LAG_S
    )

    midpoint_refs: dict[float, tuple[float, float, float]] = {}
    average_refs: dict[float, tuple[float, float, float]] = {}
    for candidate in candidates:
        midpoint_truth = interpolate_truth(truth, candidate.sample_time_s - MIDPOINT_OFFSET_S)
        average = average_velocity_from_positions(deck_poses, candidate.sample_time_s, WINDOW_S)
        if midpoint_truth is not None:
            midpoint_refs[candidate.sample_time_s] = midpoint_truth.linear_velocity
        if average is not None:
            average_refs[candidate.sample_time_s] = average
    midpoint_score = score_candidate_reference(candidates, midpoint_refs)
    average_score = score_candidate_reference(candidates, average_refs)
    midpoint_pass, better_reference = midpoint_semantics_pass(
        current_score["horizontal_velocity_rmse_mps"], midpoint_score, average_score
    )

    endpoint_samples, endpoint_failures = endpoint_model_samples(o3_frames, deck_poses)
    endpoint_score = score_endpoint_model(
        endpoint_samples, truth, int(variants["common_origin_count"])
    )
    conclusion = classify_endpoint_semantics(
        provenance_pass, midpoint_pass, bool(endpoint_score["passed"])
    )
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "window_s": WINDOW_S,
            "midpoint_offset_s": MIDPOINT_OFFSET_S,
            "reference_rmse_gate_mps": REFERENCE_RMSE_GATE_MPS,
            "reference_p95_gate_mps": REFERENCE_P95_GATE_MPS,
            "reference_improvement_ratio_gate": REFERENCE_IMPROVEMENT_RATIO_GATE,
            "ca_endpoint_coverage_gate": CA_ENDPOINT_COVERAGE_GATE,
            "ca_endpoint_rmse_gate_mps": CA_ENDPOINT_RMSE_GATE_MPS,
            "ca_endpoint_p95_gate_mps": CA_ENDPOINT_P95_GATE_MPS,
        },
        "o3_reproduction": {
            "current_score": current_score,
            "window_insufficient_count": insufficient,
            "solver_failure_count": solver_failures,
            "passed": provenance_pass,
        },
        "constant_twist_reference_scores": {
            "current": {
                "rmse_mps": current_score["horizontal_velocity_rmse_mps"],
                "p95_mps": current_score["horizontal_velocity_p95_mps"],
                "best_lag_s": current_score["best_lag_s"],
            },
            "midpoint": midpoint_score,
            "average": average_score,
            "better_reference": better_reference,
            "semantics_gate_passed": midpoint_pass,
        },
        "constant_acceleration_endpoint_oracle": {
            **endpoint_score,
            "fit_failure_count": endpoint_failures,
        },
        "rigid_held_out_accessed": False,
        "ground_truth_usage": "offline model-time semantics and model-class upper bound only",
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["conclusion"] == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
