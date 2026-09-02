#!/usr/bin/env python3
"""Offline residual oracle decomposition for instantaneous camera-twist visual deck velocity."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked_oracle
import evaluate_instantaneous_camera_twist_visual_deck_velocity as baseline
from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_raw_image_multiframe_planar_board_twist import (
    BoardCalibration,
    quaternion_to_rotation_matrix,
)

EXPECTED_ORIGIN_COUNT = 983
EXPECTED_RMSE_MPS = 0.1058939898
EXPECTED_P95_MPS = 0.1906898839
EXPECTED_BEST_LAG_S = 0.0
BASELINE_METRIC_TOLERANCE = 1.0e-9
BASELINE_VALUE_TOLERANCE = 1.0e-9
MAX_GT_TWIST_BRACKET_S = 0.025

MIN_COVERAGE = 0.99
MAX_RMSE_RATIO = 0.80
MAX_RMSE_MPS = 0.09
MAX_P95_MPS = 0.18
MAX_ABS_LAG_S = 0.05
MAX_WORST_BLOCK_RMSE_MPS = 0.11

I0_MAX_RMSE_MPS = 0.03
I0_MAX_P95_MPS = 0.06
I0_MAX_ABS_LAG_S = 0.05
I0_MAX_WORST_BLOCK_RMSE_MPS = 0.05

PROVENANCE_MISMATCH = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_PROVENANCE_MISMATCH"
MODEL_INCONSISTENT = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT"
LINEAR_DOMINANT = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_CAMERA_LINEAR_TWIST_ERROR_DOMINANT"
ANGULAR_DOMINANT = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_CAMERA_ANGULAR_TWIST_ERROR_DOMINANT"
FLOW_DOMINANT = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_VISUAL_RELATIVE_FLOW_ERROR_DOMINANT"
MULTICHANNEL = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_MULTICHANNEL_ERROR"
NO_SINGLE_DOMINANT = "INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_NO_SINGLE_CHANNEL_DOMINANT"


@dataclass(frozen=True)
class RuntimeOrigin:
    origin: tracked_oracle.OracleOrigin
    camera_twist: baseline.CameraTwist
    current_normalized: tuple[np.ndarray, ...]
    b0_candidate: tracked_oracle.BranchCandidate


@dataclass(frozen=True)
class PhysicalCameraTwist:
    camera_velocity_ned_mps: np.ndarray
    angular_velocity_camera_radps: np.ndarray


def so3_log(rotation: np.ndarray) -> np.ndarray:
    value = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    cosine = min(1.0, max(-1.0, (float(np.trace(value)) - 1.0) * 0.5))
    theta = math.acos(cosine)
    vee = np.array(
        [value[2, 1] - value[1, 2], value[0, 2] - value[2, 0], value[1, 0] - value[0, 1]],
        dtype=np.float64,
    )
    if theta <= 1.0e-9:
        return 0.5 * vee
    sine = math.sin(theta)
    if abs(sine) <= 1.0e-12:
        raise ValueError("SO(3) log is ill-conditioned near pi")
    return (theta / (2.0 * sine)) * vee


def physical_camera_twist_from_pose_triplet(
    lower: GroundTruthPose,
    query: GroundTruthPose,
    upper: GroundTruthPose,
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> PhysicalCameraTwist | None:
    span = upper.sample_time_s - lower.sample_time_s
    if (
        span <= 0.0
        or span > MAX_GT_TWIST_BRACKET_S + 1.0e-12
        or lower.sample_time_s >= query.sample_time_s
        or upper.sample_time_s <= query.sample_time_s
    ):
        return None
    lower_position, lower_rotation = ground_truth_camera_pose(
        lower, camera_translation_frd_m, camera_orientation_wxyz
    )
    query_position, query_rotation = ground_truth_camera_pose(
        query, camera_translation_frd_m, camera_orientation_wxyz
    )
    upper_position, upper_rotation = ground_truth_camera_pose(
        upper, camera_translation_frd_m, camera_orientation_wxyz
    )
    del query_position
    velocity = (upper_position - lower_position) / span
    try:
        omega_lower_camera = so3_log(lower_rotation.T @ upper_rotation) / span
    except ValueError:
        return None
    omega_ned = lower_rotation @ omega_lower_camera
    omega_query_camera = query_rotation.T @ omega_ned
    if not np.all(np.isfinite(velocity)) or not np.all(np.isfinite(omega_query_camera)):
        return None
    return PhysicalCameraTwist(velocity, omega_query_camera)


def _strict_bracket(samples: Sequence[GroundTruthPose], time_s: float) -> tuple[GroundTruthPose, GroundTruthPose] | None:
    times = [item.sample_time_s for item in samples]
    upper_index = bisect.bisect_right(times, time_s)
    lower_index = bisect.bisect_left(times, time_s) - 1
    if lower_index < 0 or upper_index >= len(samples):
        return None
    lower = samples[lower_index]
    upper = samples[upper_index]
    if lower.sample_time_s >= time_s or upper.sample_time_s <= time_s:
        return None
    if upper.sample_time_s - lower.sample_time_s > MAX_GT_TWIST_BRACKET_S + 1.0e-12:
        return None
    return lower, upper


def physical_camera_twist_at_time(
    uav_truth: Sequence[GroundTruthPose],
    time_s: float,
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> PhysicalCameraTwist | None:
    bracket = _strict_bracket(uav_truth, time_s)
    query = interpolate_ground_truth_pose(uav_truth, time_s)
    if bracket is None or query is None:
        return None
    return physical_camera_twist_from_pose_triplet(
        bracket[0], query, bracket[1], camera_translation_frd_m, camera_orientation_wxyz
    )


def material_recovery_pass(
    *,
    coverage_ratio: float,
    rmse_ratio: float | None,
    rmse_mps: float | None,
    p95_mps: float | None,
    best_lag_s: float | None,
    worst_block_rmse_mps: float | None,
) -> bool:
    return bool(
        math.isfinite(coverage_ratio)
        and coverage_ratio >= MIN_COVERAGE
        and rmse_ratio is not None
        and rmse_ratio <= MAX_RMSE_RATIO
        and rmse_mps is not None
        and rmse_mps <= MAX_RMSE_MPS
        and p95_mps is not None
        and p95_mps <= MAX_P95_MPS
        and best_lag_s is not None
        and abs(best_lag_s) <= MAX_ABS_LAG_S
        and worst_block_rmse_mps is not None
        and worst_block_rmse_mps <= MAX_WORST_BLOCK_RMSE_MPS
    )


def i0_sanity_pass(
    *,
    coverage_ratio: float,
    rmse_mps: float | None,
    p95_mps: float | None,
    best_lag_s: float | None,
    worst_block_rmse_mps: float | None,
) -> bool:
    return bool(
        math.isfinite(coverage_ratio)
        and coverage_ratio >= MIN_COVERAGE
        and rmse_mps is not None
        and rmse_mps <= I0_MAX_RMSE_MPS
        and p95_mps is not None
        and p95_mps <= I0_MAX_P95_MPS
        and best_lag_s is not None
        and abs(best_lag_s) <= I0_MAX_ABS_LAG_S
        and worst_block_rmse_mps is not None
        and worst_block_rmse_mps <= I0_MAX_WORST_BLOCK_RMSE_MPS
    )


def classify(provenance_ok: bool, i0_ok: bool, l0_ok: bool, a0_ok: bool, f0_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not i0_ok:
        return MODEL_INCONSISTENT
    passed = [l0_ok, a0_ok, f0_ok]
    if sum(bool(value) for value in passed) > 1:
        return MULTICHANNEL
    if l0_ok:
        return LINEAR_DOMINANT
    if a0_ok:
        return ANGULAR_DOMINANT
    if f0_ok:
        return FLOW_DOMINANT
    return NO_SINGLE_DOMINANT


def _branch_candidate(
    origin: tracked_oracle.OracleOrigin,
    camera_linear_velocity_ned: Sequence[float],
    camera_angular_velocity_camera: Sequence[float],
    previous_normalized: Sequence[np.ndarray],
    current_normalized: Sequence[np.ndarray],
    rotation_ned_camera: np.ndarray,
) -> tracked_oracle.BranchCandidate | None:
    system = baseline.build_instantaneous_twist_system(
        origin.current_points_camera,
        origin.current_pose.tvec_camera_deck.reshape(3),
        previous_normalized,
        current_normalized,
        origin.current_time_s - origin.previous_time_s,
        camera_angular_velocity_camera,
    )
    if system is None:
        return None
    solve = baseline.solve_relative_deck_twist(*system)
    if solve is None:
        return None
    try:
        deck_velocity = baseline.recover_deck_velocity_ned(
            solve.relative_linear_velocity_camera_mps,
            rotation_ned_camera,
            camera_linear_velocity_ned,
        )
    except ValueError:
        return None
    deck_omega = np.asarray(rotation_ned_camera, dtype=np.float64) @ solve.angular_velocity_deck_camera_radps
    if not np.all(np.isfinite(deck_velocity)) or not np.all(np.isfinite(deck_omega)):
        return None
    return tracked_oracle.BranchCandidate(
        origin.current_time_s,
        origin.current_time_s,
        tuple(float(value) for value in deck_velocity),
        tuple(float(value) for value in deck_omega),
    )


def generate_runtime_origins(episode_root: Path) -> dict[str, Any]:
    runtime = tracked_oracle.generate_oracle_origins(episode_root)
    origins: list[tracked_oracle.OracleOrigin] = runtime["origins"]
    support = baseline.load_motion_release_support(episode_root)
    samples: list[baseline.MotionSample] = support["samples"]
    receipts: dict[int, int] = support["image_receipts"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    result: list[RuntimeOrigin] = []
    failures = {"missing_receipt": 0, "motion_sample": 0, "camera_twist": 0, "b0_solve": 0}
    for origin in origins:
        receipt = receipts.get(baseline._time_key(origin.current_time_s))
        if receipt is None:
            failures["missing_receipt"] += 1
            continue
        motion, _diagnostics = baseline.select_latest_causal_motion_sample(samples, origin.current_time_s, receipt)
        if motion is None:
            failures["motion_sample"] += 1
            continue
        try:
            camera_twist = baseline.camera_twist_from_motion(motion, camera_translation, rotation_body_camera)
        except ValueError:
            failures["camera_twist"] += 1
            continue
        current_normalized = tuple(baseline.normalized_projection(item) for item in origin.current_points_camera)
        b0 = _branch_candidate(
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
        result.append(RuntimeOrigin(origin, camera_twist, current_normalized, b0))
    return {
        "origins": result,
        "calibrations": runtime["calibrations"],
        "camera_translation": runtime["camera_translation"],
        "camera_orientation": runtime["camera_orientation"],
        "failure_counts": failures,
        "motion_source_provenance": support["provenance"],
    }


def runtime_replay_diagnostics(
    rich_origins: Sequence[RuntimeOrigin], authoritative: Sequence[Any]
) -> dict[str, Any]:
    if len(rich_origins) != len(authoritative):
        return {
            "rich_origin_count": len(rich_origins),
            "authoritative_count": len(authoritative),
            "max_time_error_s": math.inf,
            "max_velocity_error_mps": math.inf,
            "passed": False,
        }
    max_time = 0.0
    max_velocity = 0.0
    for rich, candidate in zip(rich_origins, authoritative):
        max_time = max(max_time, abs(rich.b0_candidate.measurement_time_s - candidate.measurement_time_s))
        velocity_delta = np.asarray(rich.b0_candidate.velocity_ned_mps) - np.asarray(candidate.velocity_ned_mps)
        max_velocity = max(max_velocity, float(np.linalg.norm(velocity_delta)))
    return {
        "rich_origin_count": len(rich_origins),
        "authoritative_count": len(authoritative),
        "max_time_error_s": max_time,
        "max_velocity_error_mps": max_velocity,
        "passed": max_time <= BASELINE_VALUE_TOLERANCE and max_velocity <= BASELINE_VALUE_TOLERANCE,
    }


def _physical_normalized_observations(
    origin: tracked_oracle.OracleOrigin,
    calibrations: Sequence[BoardCalibration],
    deck_truth: Sequence[GroundTruthPose],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> tuple[list[np.ndarray], list[np.ndarray]] | None:
    deck_previous = interpolate_ground_truth_pose(deck_truth, origin.previous_time_s)
    deck_current = interpolate_ground_truth_pose(deck_truth, origin.current_time_s)
    uav_previous = interpolate_ground_truth_pose(uav_truth, origin.previous_time_s)
    uav_current = interpolate_ground_truth_pose(uav_truth, origin.current_time_s)
    if None in (deck_previous, deck_current, uav_previous, uav_current):
        return None
    assert deck_previous is not None and deck_current is not None
    assert uav_previous is not None and uav_current is not None
    previous_camera_position, previous_camera_rotation = ground_truth_camera_pose(
        uav_previous, camera_translation_frd_m, camera_orientation_wxyz
    )
    current_camera_position, current_camera_rotation = ground_truth_camera_pose(
        uav_current, camera_translation_frd_m, camera_orientation_wxyz
    )
    previous_values: list[np.ndarray] = []
    current_values: list[np.ndarray] = []
    for track in origin.tracks:
        previous_point = tracked_oracle._physical_corner_ned(track, calibrations, deck_previous)
        current_point = tracked_oracle._physical_corner_ned(track, calibrations, deck_current)
        if previous_point is None or current_point is None:
            return None
        previous_camera = previous_camera_rotation.T @ (previous_point - previous_camera_position)
        current_camera = current_camera_rotation.T @ (current_point - current_camera_position)
        try:
            previous_values.append(baseline.normalized_projection(previous_camera))
            current_values.append(baseline.normalized_projection(current_camera))
        except ValueError:
            return None
    return previous_values, current_values


def build_oracle_branches(episode_root: Path, runtime: dict[str, Any]) -> dict[str, Any]:
    rich_origins: list[RuntimeOrigin] = runtime["origins"]
    calibrations: list[BoardCalibration] = runtime["calibrations"]
    camera_translation = runtime["camera_translation"]
    camera_orientation = runtime["camera_orientation"]
    deck_gt, uav_gt = load_pose_oracles(episode_root)

    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {
        "B0": [], "L0": [], "A0": [], "F0": [], "I0": []
    }
    failures = {"physical_twist": 0, "physical_flow": 0, "L0": 0, "A0": 0, "F0": 0, "I0": 0}
    bracket_spans: list[float] = []

    for rich in rich_origins:
        origin = rich.origin
        branches["B0"].append(rich.b0_candidate)
        bracket = _strict_bracket(uav_gt, origin.current_time_s)
        query_pose = interpolate_ground_truth_pose(uav_gt, origin.current_time_s)
        if bracket is None or query_pose is None:
            failures["physical_twist"] += 1
            continue
        bracket_spans.append(bracket[1].sample_time_s - bracket[0].sample_time_s)
        physical_twist = physical_camera_twist_from_pose_triplet(
            bracket[0], query_pose, bracket[1], camera_translation, camera_orientation
        )
        if physical_twist is None:
            failures["physical_twist"] += 1
            continue
        physical_flow = _physical_normalized_observations(
            origin, calibrations, deck_gt, uav_gt, camera_translation, camera_orientation
        )
        if physical_flow is None:
            failures["physical_flow"] += 1
            continue

        l0 = _branch_candidate(
            origin,
            physical_twist.camera_velocity_ned_mps,
            rich.camera_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            rich.camera_twist.rotation_ned_camera,
        )
        a0 = _branch_candidate(
            origin,
            rich.camera_twist.camera_velocity_ned_mps,
            physical_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            rich.camera_twist.rotation_ned_camera,
        )
        f0 = _branch_candidate(
            origin,
            rich.camera_twist.camera_velocity_ned_mps,
            rich.camera_twist.angular_velocity_camera_radps,
            physical_flow[0],
            physical_flow[1],
            rich.camera_twist.rotation_ned_camera,
        )
        i0 = _branch_candidate(
            origin,
            physical_twist.camera_velocity_ned_mps,
            physical_twist.angular_velocity_camera_radps,
            physical_flow[0],
            physical_flow[1],
            rich.camera_twist.rotation_ned_camera,
        )
        for name, candidate in (("L0", l0), ("A0", a0), ("F0", f0), ("I0", i0)):
            if candidate is None:
                failures[name] += 1
            else:
                branches[name].append(candidate)

    return {
        "branches": branches,
        "failures": failures,
        "physical_twist_bracket_span_s": {
            "count": len(bracket_spans),
            "mean": float(np.mean(bracket_spans)) if bracket_spans else None,
            "p95": tracked_oracle.percentile(bracket_spans, 0.95) if bracket_spans else None,
            "max": max(bracket_spans) if bracket_spans else None,
        },
    }


def _score_with_ratio(
    candidates: Sequence[tracked_oracle.BranchCandidate],
    truth: Sequence[Any],
    baseline_count: int,
    baseline_rmse: float,
) -> dict[str, Any]:
    score = tracked_oracle.score_branch(candidates, truth, baseline_count)
    rmse = score.get("horizontal_velocity_rmse_mps")
    score["rmse_ratio_vs_b0"] = float(rmse) / baseline_rmse if rmse is not None else None
    return score


def _baseline_metrics_pass(score: dict[str, Any]) -> bool:
    return bool(
        int(score.get("candidate_count", -1)) == EXPECTED_ORIGIN_COUNT
        and score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - EXPECTED_RMSE_MPS) <= BASELINE_METRIC_TOLERANCE
        and score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - EXPECTED_P95_MPS) <= BASELINE_METRIC_TOLERANCE
        and score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"]) - EXPECTED_BEST_LAG_S) <= 1.0e-12
    )


def evaluate(episode_root: Path) -> dict[str, Any]:
    authoritative = baseline.generate_candidate_source(episode_root)
    runtime = generate_runtime_origins(episode_root)
    replay = runtime_replay_diagnostics(runtime["origins"], authoritative["candidates"])
    if not replay["passed"]:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_accessed": False,
            "held_out_accessed": False,
            "runtime_replay": replay,
            "conclusion": PROVENANCE_MISMATCH,
        }

    # Ground Truth is accessed only after the complete runtime B0 cohort and exact candidate values are frozen.
    truth = baseline.baseline.load_deck_truth(episode_root)
    b0_candidates = [item.b0_candidate for item in runtime["origins"]]
    b0_score = tracked_oracle.score_branch(b0_candidates, truth, len(b0_candidates))
    if not _baseline_metrics_pass(b0_score):
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_accessed": True,
            "held_out_accessed": False,
            "runtime_replay": replay,
            "b0_score": b0_score,
            "conclusion": PROVENANCE_MISMATCH,
        }

    oracle_result = build_oracle_branches(episode_root, runtime)
    branches = oracle_result["branches"]
    scores: dict[str, dict[str, Any]] = {"B0": b0_score}
    for name in ("L0", "A0", "F0", "I0"):
        scores[name] = _score_with_ratio(
            branches[name], truth, len(branches["B0"]), float(b0_score["horizontal_velocity_rmse_mps"])
        )
    for name in ("L0", "A0", "F0"):
        score = scores[name]
        score["material_recovery_pass"] = material_recovery_pass(
            coverage_ratio=float(score["coverage_ratio_vs_b0"]),
            rmse_ratio=score.get("rmse_ratio_vs_b0"),
            rmse_mps=score.get("horizontal_velocity_rmse_mps"),
            p95_mps=score.get("horizontal_velocity_p95_mps"),
            best_lag_s=score.get("best_lag_s"),
            worst_block_rmse_mps=score.get("worst_block_rmse_mps"),
        )
    i0 = scores["I0"]
    i0["sanity_pass"] = i0_sanity_pass(
        coverage_ratio=float(i0["coverage_ratio_vs_b0"]),
        rmse_mps=i0.get("horizontal_velocity_rmse_mps"),
        p95_mps=i0.get("horizontal_velocity_p95_mps"),
        best_lag_s=i0.get("best_lag_s"),
        worst_block_rmse_mps=i0.get("worst_block_rmse_mps"),
    )
    conclusion = classify(
        True,
        bool(i0["sanity_pass"]),
        bool(scores["L0"]["material_recovery_pass"]),
        bool(scores["A0"]["material_recovery_pass"]),
        bool(scores["F0"]["material_recovery_pass"]),
    )
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_accessed": True,
        "held_out_accessed": False,
        "frozen_gates": {
            "expected_origin_count": EXPECTED_ORIGIN_COUNT,
            "expected_rmse_mps": EXPECTED_RMSE_MPS,
            "expected_p95_mps": EXPECTED_P95_MPS,
            "expected_best_lag_s": EXPECTED_BEST_LAG_S,
            "max_gt_twist_bracket_s": MAX_GT_TWIST_BRACKET_S,
            "material_min_coverage": MIN_COVERAGE,
            "material_max_rmse_ratio": MAX_RMSE_RATIO,
            "material_max_rmse_mps": MAX_RMSE_MPS,
            "material_max_p95_mps": MAX_P95_MPS,
            "material_max_abs_lag_s": MAX_ABS_LAG_S,
            "material_max_worst_block_rmse_mps": MAX_WORST_BLOCK_RMSE_MPS,
            "i0_max_rmse_mps": I0_MAX_RMSE_MPS,
            "i0_max_p95_mps": I0_MAX_P95_MPS,
            "i0_max_worst_block_rmse_mps": I0_MAX_WORST_BLOCK_RMSE_MPS,
        },
        "runtime_replay": replay,
        "runtime_failure_counts": runtime["failure_counts"],
        "oracle_failure_counts": oracle_result["failures"],
        "physical_twist_bracket_span_s": oracle_result["physical_twist_bracket_span_s"],
        "branch_semantics": {
            "B0": "frozen instantaneous runtime camera twist + measured KLT flow",
            "L0": "physical camera linear velocity only",
            "A0": "physical camera angular velocity only",
            "F0": "physical same-corner normalized image flow only",
            "I0": "physical camera linear/angular velocity + physical same-corner normalized flow",
        },
        "scores": scores,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnose instantaneous camera-twist visual velocity residual sources.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
