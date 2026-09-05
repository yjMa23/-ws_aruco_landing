#!/usr/bin/env python3
"""Qualify causal short-history VehicleOdometry linear-velocity extrapolators."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_corrected_oracle_runtime_camera_linear_velocity_source_requalification as source_requal
import diagnose_corrected_oracle_runtime_camera_twist_decomposition as twist_decomposition
import diagnose_corrected_pose_camera_twist_reference_point_consistency as reference_point
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked_oracle
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

EXPECTED_ORIGIN_COUNT = 982
EXPECTED_H0_SOURCE_RMSE_MPS = 0.08300234304730598
EXPECTED_H0_SOURCE_P95_MPS = 0.12899370635300483
EXPECTED_H0_DECK_RMSE_MPS = 0.10571510980393603
EXPECTED_H0_DECK_P95_MPS = 0.20997900353908514
EXPECTED_H0_DECK_WORST_MPS = 0.12400356513940498
EXPECTED_H0_DECK_LAG_S = -0.05
EXPECTED_L0_DECK_RMSE_MPS = 0.06315513244815396
EXPECTED_L0_DECK_P95_MPS = 0.13490268169644953
EXPECTED_L0_DECK_WORST_MPS = 0.07018615656882701
EXPECTED_L0_DECK_LAG_S = 0.0
PROVENANCE_TOLERANCE = 1.0e-9
CANDIDATE_TOLERANCE_MPS = 1.0e-12
TIME_TOLERANCE_S = 1.0e-12
MAX_SOURCE_AGE_S = 0.020
MAX_CONDITION_NUMBER = 100.0
SELECTION_TIE_TOLERANCE_MPS = 1.0e-6
HISTORY_COUNTS = {"E3": 3, "E5": 5, "E9": 9}
BRANCH_NAMES = ("H0", "E3", "E5", "E9", "L0")

PROVENANCE_MISMATCH = "CAUSAL_LINEAR_EXTRAPOLATOR_PROVENANCE_MISMATCH"
DESIGN_SUPPORTED = "CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_DESIGN_SUPPORTED"
PARTIAL_IMPROVEMENT = "CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_PARTIAL_IMPROVEMENT"
NOT_SUPPORTED = "CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_NOT_SUPPORTED"


@dataclass(frozen=True)
class ExtrapolationResult:
    velocity_ned_mps: np.ndarray
    rank: int
    condition_number: float
    history_span_s: float
    source_age_s: float


def _valid_sample(sample: instant.MotionSample) -> bool:
    return bool(
        sample.pose_frame == instant.POSE_FRAME_NED
        and sample.velocity_frame == instant.VELOCITY_FRAME_NED
        and math.isfinite(sample.sample_time_s)
        and instant._finite3(sample.velocity_ned_mps)
        and instant._finite3(sample.angular_velocity_body_frd_radps)
        and instant._valid_rotation(np.asarray(sample.rotation_ned_body, dtype=np.float64))
    )


def select_causal_history(
    samples: Sequence[instant.MotionSample],
    current_time_s: float,
    current_release_ns: int,
    count: int,
) -> list[instant.MotionSample]:
    if count <= 0 or not samples:
        return []
    sample_times = [item.sample_time_s for item in samples]
    if any(second < first for first, second in zip(sample_times, sample_times[1:])):
        ordered = sorted(samples, key=lambda item: (item.sample_time_s, item.effective_release_ns))
        sample_times = [item.sample_time_s for item in ordered]
    else:
        ordered = samples
    upper = bisect.bisect_right(sample_times, current_time_s + TIME_TOLERANCE_S)
    latest_index: int | None = None
    for index in range(upper - 1, -1, -1):
        item = ordered[index]
        if item.effective_release_ns <= current_release_ns and _valid_sample(item):
            latest_index = index
            break
    if latest_index is None:
        return []
    latest_reset = ordered[latest_index].reset_counter
    history_reversed: list[instant.MotionSample] = []
    for index in range(latest_index, -1, -1):
        item = ordered[index]
        if item.reset_counter != latest_reset:
            if history_reversed:
                break
            continue
        if item.effective_release_ns > current_release_ns or not _valid_sample(item):
            continue
        history_reversed.append(item)
        if len(history_reversed) == count:
            break
    if len(history_reversed) != count:
        return []
    history = list(reversed(history_reversed))
    times = [item.sample_time_s for item in history]
    if any(second <= first for first, second in zip(times, times[1:])):
        return []
    return history


def extrapolate_body_velocity(
    history: Sequence[instant.MotionSample], current_time_s: float
) -> ExtrapolationResult | None:
    if len(history) < 2:
        return None
    resets = {item.reset_counter for item in history}
    if len(resets) != 1 or not all(_valid_sample(item) for item in history):
        return None
    times = np.asarray([item.sample_time_s for item in history], dtype=np.float64)
    if not np.all(np.isfinite(times)) or np.any(np.diff(times) <= 0.0):
        return None
    latest_time = float(times[-1])
    source_age = float(current_time_s) - latest_time
    if source_age < -TIME_TOLERANCE_S or source_age > MAX_SOURCE_AGE_S + TIME_TOLERANCE_S:
        return None
    span = latest_time - float(times[0])
    if not math.isfinite(span) or span <= 0.0:
        return None

    # Numerically normalize time to a dimensionless [-1, 0] interval. This is
    # algebraically equivalent to fitting beta0 + beta1*(t-t0), but keeps the
    # condition gate independent of the seconds unit scale.
    normalized_time = (times - latest_time) / span
    design = np.column_stack((np.ones(len(history)), normalized_time))
    rank = int(np.linalg.matrix_rank(design))
    condition = float(np.linalg.cond(design))
    if rank != 2 or not math.isfinite(condition) or condition > MAX_CONDITION_NUMBER:
        return None
    velocities = np.asarray([item.velocity_ned_mps for item in history], dtype=np.float64)
    if velocities.shape != (len(history), 3) or not np.all(np.isfinite(velocities)):
        return None
    coefficients, _residuals, solved_rank, _singular = np.linalg.lstsq(design, velocities, rcond=None)
    if int(solved_rank) != 2:
        return None
    current_normalized_time = source_age / span
    predicted = np.asarray([1.0, current_normalized_time], dtype=np.float64) @ coefficients
    if not np.all(np.isfinite(predicted)):
        return None
    return ExtrapolationResult(predicted, rank, condition, span, source_age)


def select_candidate(qualified: dict[str, bool], source_rmse: dict[str, float | None]) -> str | None:
    candidates = [
        name
        for name in ("E3", "E5", "E9")
        if qualified.get(name, False)
        and source_rmse.get(name) is not None
        and math.isfinite(float(source_rmse[name]))
    ]
    if not candidates:
        return None
    minimum_rmse = min(float(source_rmse[name]) for name in candidates)
    return next(
        name for name in candidates
        if float(source_rmse[name]) <= minimum_rmse + SELECTION_TIE_TOLERANCE_MPS
    )


def classify(provenance_ok: bool, selected_candidate: str | None, any_improvement: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if selected_candidate is not None:
        return DESIGN_SUPPORTED
    if any_improvement:
        return PARTIAL_IMPROVEMENT
    return NOT_SUPPORTED


def _metric_replay(
    score: dict[str, Any],
    expected_rmse: float,
    expected_p95: float,
    expected_worst: float,
    expected_lag: float,
) -> bool:
    return bool(
        int(score.get("candidate_count", -1)) == EXPECTED_ORIGIN_COUNT
        and score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - expected_rmse) <= PROVENANCE_TOLERANCE
        and score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - expected_p95) <= PROVENANCE_TOLERANCE
        and score.get("worst_block_rmse_mps") is not None
        and abs(float(score["worst_block_rmse_mps"]) - expected_worst) <= PROVENANCE_TOLERANCE
        and score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"]) - expected_lag) <= PROVENANCE_TOLERANCE
    )


def evaluate(episode_root: Path) -> dict[str, Any]:
    runtime = residual.generate_runtime_origins(episode_root)
    origins = runtime["origins"]
    deck_truth = instant.baseline.load_deck_truth(episode_root)
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    motion_support = instant.load_motion_release_support(episode_root)
    motion_samples: list[instant.MotionSample] = motion_support["samples"]
    image_receipts: dict[int, int] = motion_support["image_receipts"]
    support = audit.load_gt_vlp_mapper_support(
        episode_root, gt_topic=camera_interaction.NATIVE_GT_TOPIC
    )
    gt_samples: list[audit.GtSample] = support["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    reference_point_qualification = reference_point.qualify_reference_point_velocity(gt_samples)

    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {name: [] for name in BRANCH_NAMES}
    branch_failures = {name: 0 for name in BRANCH_NAMES}
    source_velocities: dict[str, list[np.ndarray]] = {name: [] for name in ("H0", "E3", "E5", "E9")}
    source_physical: dict[str, list[np.ndarray]] = {name: [] for name in source_velocities}
    source_ages: dict[str, list[float]] = {name: [] for name in source_velocities}
    source_times: dict[str, list[tuple[float, float]]] = {name: [] for name in source_velocities}
    estimator_diagnostics: dict[str, dict[str, list[float] | int]] = {
        name: {"history_span_s": [], "condition_number": [], "construction_failure": 0}
        for name in ("E3", "E5", "E9")
    }

    missing_receipt = 0
    missing_odom = 0
    missing_gt = 0
    h0_replay_max_velocity_error = 0.0

    for rich in origins:
        origin = rich.origin
        receipt = image_receipts.get(instant._time_key(origin.current_time_s))
        if receipt is None:
            missing_receipt += 1
            continue
        latest, latest_diag = instant.select_latest_causal_motion_sample(
            motion_samples, origin.current_time_s, receipt
        )
        if latest is None:
            missing_odom += 1
            continue
        gt_result = camera_interaction.interpolate_native_gt_sample_strict(
            gt_samples, origin.current_time_s
        )
        if gt_result is None:
            missing_gt += 1
            continue
        physical_twist = twist_decomposition._corrected_camera_twist(
            gt_result[0], rotation_body_camera
        )
        physical_velocity = np.asarray(physical_twist.camera_velocity_ned_mps, dtype=np.float64)

        h0_velocity = np.asarray(rich.camera_twist.camera_velocity_ned_mps, dtype=np.float64)
        source_velocities["H0"].append(h0_velocity)
        source_physical["H0"].append(physical_velocity)
        source_ages["H0"].append(float(latest_diag["selected_age_s"]))
        source_times["H0"].append((origin.current_time_s, latest.sample_time_s))

        h0_candidate = residual._branch_candidate(
            origin,
            h0_velocity,
            rich.camera_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            rich.camera_twist.rotation_ned_camera,
        )
        if h0_candidate is None:
            branch_failures["H0"] += 1
        else:
            branches["H0"].append(h0_candidate)
            h0_replay_max_velocity_error = max(
                h0_replay_max_velocity_error,
                float(
                    np.linalg.norm(
                        np.asarray(h0_candidate.velocity_ned_mps, dtype=np.float64)
                        - np.asarray(rich.b0_candidate.velocity_ned_mps, dtype=np.float64)
                    )
                ),
            )

        l0_candidate = residual._branch_candidate(
            origin,
            physical_velocity,
            rich.camera_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            rich.camera_twist.rotation_ned_camera,
        )
        if l0_candidate is None:
            branch_failures["L0"] += 1
        else:
            branches["L0"].append(l0_candidate)

        for name, history_count in HISTORY_COUNTS.items():
            # Each candidate requires its own N samples, including just after reset.
            history = select_causal_history(
                motion_samples, origin.current_time_s, receipt, history_count
            )
            estimate = extrapolate_body_velocity(history, origin.current_time_s)
            if estimate is None:
                estimator_diagnostics[name]["construction_failure"] = int(
                    estimator_diagnostics[name]["construction_failure"]
                ) + 1
                branch_failures[name] += 1
                continue
            latest_history = history[-1]
            camera_velocity = np.asarray(estimate.velocity_ned_mps, dtype=np.float64) + np.asarray(
                latest_history.rotation_ned_body, dtype=np.float64
            ) @ np.cross(
                np.asarray(latest_history.angular_velocity_body_frd_radps, dtype=np.float64),
                camera_translation,
            )
            source_velocities[name].append(camera_velocity)
            source_physical[name].append(physical_velocity)
            source_ages[name].append(estimate.source_age_s)
            source_times[name].append((origin.current_time_s, latest_history.sample_time_s))
            cast_span = estimator_diagnostics[name]["history_span_s"]
            cast_condition = estimator_diagnostics[name]["condition_number"]
            assert isinstance(cast_span, list) and isinstance(cast_condition, list)
            cast_span.append(estimate.history_span_s)
            cast_condition.append(estimate.condition_number)

            candidate = residual._branch_candidate(
                origin,
                camera_velocity,
                rich.camera_twist.angular_velocity_camera_radps,
                origin.b0_previous_normalized,
                rich.current_normalized,
                rich.camera_twist.rotation_ned_camera,
            )
            if candidate is None:
                branch_failures[name] += 1
                continue
            branches[name].append(candidate)

    baseline_count = len(origins)
    scores = {
        name: tracked_oracle.score_branch(values, deck_truth, baseline_count)
        for name, values in branches.items()
    }
    coverages = {
        name: len(values) / baseline_count if baseline_count else 0.0
        for name, values in branches.items()
    }
    source_future = {
        name: source_requal.future_use_count(values) for name, values in source_times.items()
    }
    source_scores = {
        name: source_requal._source_score(
            source_velocities[name],
            source_physical[name],
            source_ages[name],
            baseline_count,
            source_future[name],
        )
        for name in source_velocities
    }

    h0_replay = bool(
        source_scores["H0"]["horizontal_rmse_mps"] is not None
        and abs(float(source_scores["H0"]["horizontal_rmse_mps"]) - EXPECTED_H0_SOURCE_RMSE_MPS)
        <= PROVENANCE_TOLERANCE
        and source_scores["H0"]["horizontal_p95_mps"] is not None
        and abs(float(source_scores["H0"]["horizontal_p95_mps"]) - EXPECTED_H0_SOURCE_P95_MPS)
        <= PROVENANCE_TOLERANCE
        and _metric_replay(
            scores["H0"],
            EXPECTED_H0_DECK_RMSE_MPS,
            EXPECTED_H0_DECK_P95_MPS,
            EXPECTED_H0_DECK_WORST_MPS,
            EXPECTED_H0_DECK_LAG_S,
        )
    )
    l0_replay = _metric_replay(
        scores["L0"],
        EXPECTED_L0_DECK_RMSE_MPS,
        EXPECTED_L0_DECK_P95_MPS,
        EXPECTED_L0_DECK_WORST_MPS,
        EXPECTED_L0_DECK_LAG_S,
    )
    provenance_ok = bool(
        len(origins) == EXPECTED_ORIGIN_COUNT
        and missing_receipt == 0
        and missing_odom == 0
        and missing_gt == 0
        and frame_validation.get("passed", False)
        and reference_point_qualification.get("passed", False)
        and h0_replay
        and l0_replay
        and h0_replay_max_velocity_error <= CANDIDATE_TOLERANCE_MPS
        and branch_failures["H0"] == 0
        and branch_failures["L0"] == 0
    )

    source_quality: dict[str, bool] = {}
    deck_quality: dict[str, bool] = {}
    qualified: dict[str, bool] = {}
    for name in ("E3", "E5", "E9"):
        source_quality[name] = source_requal.source_quality_pass(
            float(source_scores[name]["coverage"]),
            source_scores[name].get("horizontal_rmse_mps"),
            source_scores[name].get("horizontal_p95_mps"),
            source_future[name],
        ) and bool(
            source_scores[name]["source_age_s"].get("p95") is not None
            and float(source_scores[name]["source_age_s"]["p95"]) <= MAX_SOURCE_AGE_S
        )
        deck_quality[name] = source_requal.deck_eligibility_pass(
            scores[name], coverages[name], source_future[name], branch_failures[name]
        )
        qualified[name] = bool(source_quality[name] and deck_quality[name])

    source_rmse = {
        name: source_scores[name].get("horizontal_rmse_mps") for name in ("E3", "E5", "E9")
    }
    selected = select_candidate(qualified, source_rmse)
    h0_source_rmse = float(source_scores["H0"]["horizontal_rmse_mps"])
    any_improvement = any(
        value is not None and float(value) < h0_source_rmse - 1.0e-12
        for value in source_rmse.values()
    )
    conclusion = classify(provenance_ok, selected, any_improvement)

    diagnostics_output: dict[str, Any] = {}
    for name in ("E3", "E5", "E9"):
        spans = estimator_diagnostics[name]["history_span_s"]
        conditions = estimator_diagnostics[name]["condition_number"]
        assert isinstance(spans, list) and isinstance(conditions, list)
        diagnostics_output[name] = {
            "history_count": HISTORY_COUNTS[name],
            "construction_failure": int(estimator_diagnostics[name]["construction_failure"]),
            "history_span_s": source_requal._summary(spans),
            "condition_number": source_requal._summary(conditions),
        }

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_design": {
            "history_counts": HISTORY_COUNTS,
            "max_source_age_s": MAX_SOURCE_AGE_S,
            "max_condition_number": MAX_CONDITION_NUMBER,
            "selection_tie_tolerance_mps": SELECTION_TIE_TOLERANCE_MPS,
        },
        "provenance": {
            "origin_count": len(origins),
            "missing_image_receipt_count": missing_receipt,
            "missing_vehicle_odometry_count": missing_odom,
            "missing_native_gt_count": missing_gt,
            "native_gt_frame_validation": frame_validation,
            "corrected_reference_point_qualification_pass": reference_point_qualification.get("passed", False),
            "h0_replay_pass": h0_replay,
            "l0_replay_pass": l0_replay,
            "h0_reconstructed_max_velocity_error_mps": h0_replay_max_velocity_error,
            "passed": provenance_ok,
        },
        "source_scores": source_scores,
        "deck_velocity_scores": scores,
        "candidate_coverage": coverages,
        "branch_failures": branch_failures,
        "estimator_diagnostics": diagnostics_output,
        "source_quality_pass": source_quality,
        "deck_quality_pass": deck_quality,
        "qualified": qualified,
        "selected_candidate": selected,
        "any_source_rmse_improvement_vs_h0": any_improvement,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Qualify causal VehicleOdometry linear-velocity extrapolators.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
