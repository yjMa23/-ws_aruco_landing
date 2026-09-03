#!/usr/bin/env python3
"""Offline native-GT body-linear oracle for instantaneous visual deck velocity."""
from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant

NATIVE_GT_TOPIC = "/simulation/uav/ground_truth_odometry"
MAX_GT_BRACKET_S = 0.025
MIN_GT_COVERAGE = 0.99
BASELINE_TOLERANCE = 1.0e-9
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
BEST_ABS_LAG_GATE_S = 0.05
WORST_BLOCK_RMSE_GATE_MPS = 0.12
MATERIAL_RATIO_GATE = 0.80
MATERIAL_DECREASE_GATE_MPS = 0.02
TIME_TOLERANCE_S = 1.0e-12

PROVENANCE_MISMATCH = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_ORACLE_PROVENANCE_MISMATCH"
SOURCE_INSUFFICIENT = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_ORACLE_SOURCE_INSUFFICIENT"
HEADROOM_SUPPORTED = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_HEADROOM_SUPPORTED"
PARTIAL_HEADROOM = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_PARTIAL_HEADROOM_ONLY"
NOT_DOMINANT = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT"


def interpolate_gt_body_velocity(
    samples: Sequence[audit.GtSample], time_s: float
) -> tuple[np.ndarray, float] | None:
    if not samples or not math.isfinite(time_s):
        return None
    times = [item.sample_time_s for item in samples]
    index = bisect.bisect_left(times, time_s)
    if index < len(samples) and abs(samples[index].sample_time_s - time_s) <= TIME_TOLERANCE_S:
        value = np.asarray(samples[index].body_velocity_ned_mps, dtype=np.float64).reshape(3)
        return (value, 0.0) if np.all(np.isfinite(value)) else None
    if index <= 0 or index >= len(samples):
        return None
    lower = samples[index - 1]
    upper = samples[index]
    span = upper.sample_time_s - lower.sample_time_s
    if span <= 0.0 or span > MAX_GT_BRACKET_S + TIME_TOLERANCE_S:
        return None
    alpha = (time_s - lower.sample_time_s) / span
    if alpha < -TIME_TOLERANCE_S or alpha > 1.0 + TIME_TOLERANCE_S:
        return None
    lower_velocity = np.asarray(lower.body_velocity_ned_mps, dtype=np.float64).reshape(3)
    upper_velocity = np.asarray(upper.body_velocity_ned_mps, dtype=np.float64).reshape(3)
    value = (1.0 - alpha) * lower_velocity + alpha * upper_velocity
    return (value, span) if np.all(np.isfinite(value)) else None


def camera_velocity_with_gt_body_linear(
    motion: instant.MotionSample,
    gt_body_velocity_ned_mps: Sequence[float],
    camera_translation_frd_m: Sequence[float],
) -> np.ndarray:
    rotation_ned_body = np.asarray(motion.rotation_ned_body, dtype=np.float64).reshape(3, 3)
    omega_body = np.asarray(motion.angular_velocity_body_frd_radps, dtype=np.float64).reshape(3)
    translation = np.asarray(camera_translation_frd_m, dtype=np.float64).reshape(3)
    body_velocity = np.asarray(gt_body_velocity_ned_mps, dtype=np.float64).reshape(3)
    value = body_velocity + rotation_ned_body @ np.cross(omega_body, translation)
    if not np.all(np.isfinite(value)):
        raise ValueError("nonfinite GTL0 camera linear velocity")
    return value


def material_recovery_pass(candidate_rmse: float | None, baseline_rmse: float | None) -> bool:
    if candidate_rmse is None or baseline_rmse is None or baseline_rmse <= 0.0:
        return False
    return (
        candidate_rmse / baseline_rmse <= MATERIAL_RATIO_GATE
        and baseline_rmse - candidate_rmse >= MATERIAL_DECREASE_GATE_MPS
    )


def absolute_quality_pass(score: dict[str, Any]) -> bool:
    rmse = score.get("horizontal_velocity_rmse_mps")
    p95 = score.get("horizontal_velocity_p95_mps")
    lag = score.get("best_lag_s")
    blocks = score.get("chronological_blocks", [])
    worst = score.get("worst_block_rmse_mps")
    return bool(
        rmse is not None
        and float(rmse) <= VELOCITY_RMSE_GATE_MPS
        and p95 is not None
        and float(p95) <= VELOCITY_P95_GATE_MPS
        and lag is not None
        and abs(float(lag)) <= BEST_ABS_LAG_GATE_S
        and int(score.get("evaluable_block_count", len(blocks)))
        == instant.baseline.CHRONOLOGICAL_BLOCK_COUNT
        and worst is not None
        and float(worst) <= WORST_BLOCK_RMSE_GATE_MPS
    )


def classify(provenance_ok: bool, source_ok: bool, absolute_ok: bool, material_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not source_ok:
        return SOURCE_INSUFFICIENT
    if material_ok and absolute_ok:
        return HEADROOM_SUPPORTED
    if material_ok:
        return PARTIAL_HEADROOM
    return NOT_DOMINANT


def _aggregate_replay_diagnostics(
    authoritative_score: dict[str, Any], b0_score: dict[str, Any]
) -> dict[str, Any]:
    metric_errors: dict[str, float] = {}
    for key in ("horizontal_velocity_rmse_mps", "horizontal_velocity_p95_mps", "best_lag_s"):
        authoritative = authoritative_score.get(key)
        replayed = b0_score.get(key)
        metric_errors[key] = (
            math.inf
            if authoritative is None or replayed is None
            else abs(float(authoritative) - float(replayed))
        )
    passed = all(value <= BASELINE_TOLERANCE for value in metric_errors.values())
    return {"metric_abs_errors": metric_errors, "passed": passed}


def _finite_candidate_ratio(candidates: Sequence[tracked.BranchCandidate]) -> float:
    if not candidates:
        return 0.0
    finite = sum(
        1
        for item in candidates
        if all(
            math.isfinite(float(value))
            for value in (
                item.measurement_time_s,
                item.release_time_s,
                *item.velocity_ned_mps,
                *item.angular_velocity_ned_radps,
            )
        )
    )
    return finite / len(candidates)


def evaluate(episode_root: Path) -> dict[str, Any]:
    authoritative = instant.generate_candidate_source(episode_root)
    runtime = residual.generate_runtime_origins(episode_root)
    replay = residual.runtime_replay_diagnostics(runtime["origins"], authoritative["candidates"])
    if not replay["passed"]:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_accessed": False,
            "held_out_accessed": False,
            "runtime_replay": replay,
            "conclusion": PROVENANCE_MISMATCH,
        }

    deck_truth = instant.baseline.load_deck_truth(episode_root)
    authoritative_score = instant.baseline.score_source(authoritative, deck_truth)
    b0_candidates = [item.b0_candidate for item in runtime["origins"]]
    b0_score = tracked.score_branch(b0_candidates, deck_truth, len(b0_candidates))
    aggregate_replay = _aggregate_replay_diagnostics(authoritative_score, b0_score)
    provenance_ok = (
        len(b0_candidates) == int(authoritative["candidate_origin_count"])
        and bool(replay["passed"])
        and bool(aggregate_replay["passed"])
    )
    if not provenance_ok:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_accessed": True,
            "held_out_accessed": False,
            "runtime_replay": replay,
            "aggregate_replay": aggregate_replay,
            "b0_authoritative_score": authoritative_score,
            "b0_score": b0_score,
            "conclusion": PROVENANCE_MISMATCH,
        }

    native = audit.load_gt_vlp_mapper_support(episode_root, gt_topic=NATIVE_GT_TOPIC)
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    motion_support = instant.load_motion_release_support(episode_root)
    motion_samples: list[instant.MotionSample] = motion_support["samples"]
    receipts: dict[int, int] = motion_support["image_receipts"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)

    gtl0_candidates: list[tracked.BranchCandidate] = []
    bracket_spans: list[float] = []
    failures = {
        "missing_image_receipt": 0,
        "missing_runtime_motion": 0,
        "missing_native_gt_bracket": 0,
        "camera_linear_velocity": 0,
        "branch_solve": 0,
    }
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
        physical = interpolate_gt_body_velocity(gt_samples, origin.current_time_s)
        if physical is None:
            failures["missing_native_gt_bracket"] += 1
            continue
        gt_body_velocity, span = physical
        bracket_spans.append(span)
        try:
            camera_velocity = camera_velocity_with_gt_body_linear(
                motion, gt_body_velocity, camera_translation
            )
        except ValueError:
            failures["camera_linear_velocity"] += 1
            continue
        candidate = residual._branch_candidate(
            origin,
            camera_velocity,
            rich.camera_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            rich.camera_twist.rotation_ned_camera,
        )
        if candidate is None:
            failures["branch_solve"] += 1
            continue
        gtl0_candidates.append(candidate)

    coverage = len(gtl0_candidates) / len(b0_candidates) if b0_candidates else 0.0
    finite_ratio = _finite_candidate_ratio(gtl0_candidates)
    max_bracket = max(bracket_spans) if bracket_spans else None
    source_ok = bool(
        frame_validation.get("passed", False)
        and coverage >= MIN_GT_COVERAGE
        and finite_ratio == 1.0
        and max_bracket is not None
        and max_bracket <= MAX_GT_BRACKET_S + TIME_TOLERANCE_S
    )
    gtl0_score = tracked.score_branch(gtl0_candidates, deck_truth, len(b0_candidates))
    b0_rmse = b0_score.get("horizontal_velocity_rmse_mps")
    gtl0_rmse = gtl0_score.get("horizontal_velocity_rmse_mps")
    gtl0_score["rmse_ratio_vs_b0"] = (
        float(gtl0_rmse) / float(b0_rmse)
        if gtl0_rmse is not None and b0_rmse not in (None, 0.0)
        else None
    )
    gtl0_score["absolute_rmse_decrease_vs_b0_mps"] = (
        float(b0_rmse) - float(gtl0_rmse)
        if gtl0_rmse is not None and b0_rmse is not None
        else None
    )
    absolute_ok = absolute_quality_pass(gtl0_score)
    material_ok = material_recovery_pass(
        float(gtl0_rmse) if gtl0_rmse is not None else None,
        float(b0_rmse) if b0_rmse is not None else None,
    )
    conclusion = classify(provenance_ok, source_ok, absolute_ok, material_ok)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_accessed": True,
        "held_out_accessed": False,
        "frozen_gates": {
            "native_gt_topic": NATIVE_GT_TOPIC,
            "max_gt_bracket_s": MAX_GT_BRACKET_S,
            "min_gt_coverage": MIN_GT_COVERAGE,
            "baseline_tolerance": BASELINE_TOLERANCE,
            "velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "best_abs_lag_gate_s": BEST_ABS_LAG_GATE_S,
            "worst_block_rmse_gate_mps": WORST_BLOCK_RMSE_GATE_MPS,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": MATERIAL_DECREASE_GATE_MPS,
        },
        "runtime_replay": replay,
        "aggregate_replay": aggregate_replay,
        "b0_authoritative_score": authoritative_score,
        "b0_score": b0_score,
        "native_gt": {
            "frame_validation": frame_validation,
            "raw_count": native["counts"]["gt_raw_count"],
            "invalid_count": native["counts"]["gt_invalid_count"],
            "gtl0_candidate_count": len(gtl0_candidates),
            "gtl0_coverage": coverage,
            "finite_candidate_ratio": finite_ratio,
            "bracket_span_s": instant.baseline.numeric_summary(bracket_spans),
            "max_bracket_span_s": max_bracket,
            "source_support_pass": source_ok,
        },
        "runtime_failure_counts": runtime["failure_counts"],
        "gtl0_failure_counts": failures,
        "branch_semantics": {
            "B0": "frozen instantaneous runtime camera twist + measured KLT flow",
            "GTL0": "native-GT body-origin linear velocity + runtime attitude/angular lever arm; all visual inputs unchanged",
        },
        "gtl0_score": gtl0_score,
        "absolute_quality_pass": absolute_ok,
        "material_recovery_pass": material_ok,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Diagnose instantaneous visual deck velocity with a native-GT body-linear oracle."
    )
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, SOURCE_INSUFFICIENT} else 0


if __name__ == "__main__":
    raise SystemExit(main())
