#!/usr/bin/env python3
"""Offline same-sample-time native-GT body-linear oracle for instantaneous visual deck velocity."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as current_oracle
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant

CURRENT_IMAGE_GTL0_RMSE_MPS = 0.13216629319096282
MIXED_TIME_RATIO_GATE = 0.80
MIXED_TIME_DECREASE_GATE_MPS = 0.02

PROVENANCE_MISMATCH = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_LINEAR_ORACLE_PROVENANCE_MISMATCH"
SOURCE_INSUFFICIENT = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_LINEAR_ORACLE_SOURCE_INSUFFICIENT"
HEADROOM_SUPPORTED = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENT_LINEAR_HEADROOM_SUPPORTED"
MIXED_TIME_PENALTY_ONLY = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_MIXED_TIME_PENALTY_SUPPORTED_LINEAR_HEADROOM_NOT_SUPPORTED"
COHERENCE_NOT_MATERIAL = "INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL"


def gt_query_time_s(motion: instant.MotionSample, image_time_s: float) -> float:
    del image_time_s
    return float(motion.sample_time_s)


def mixed_time_penalty_pass(candidate_rmse: float | None) -> bool:
    if candidate_rmse is None:
        return False
    return (
        candidate_rmse / CURRENT_IMAGE_GTL0_RMSE_MPS <= MIXED_TIME_RATIO_GATE
        and CURRENT_IMAGE_GTL0_RMSE_MPS - candidate_rmse >= MIXED_TIME_DECREASE_GATE_MPS
    )


def classify(
    provenance_ok: bool,
    source_ok: bool,
    absolute_ok: bool,
    material_vs_b0_ok: bool,
    mixed_time_ok: bool,
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not source_ok:
        return SOURCE_INSUFFICIENT
    if absolute_ok and material_vs_b0_ok:
        return HEADROOM_SUPPORTED
    if mixed_time_ok:
        return MIXED_TIME_PENALTY_ONLY
    return COHERENCE_NOT_MATERIAL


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
    aggregate_replay = current_oracle._aggregate_replay_diagnostics(authoritative_score, b0_score)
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

    native = audit.load_gt_vlp_mapper_support(
        episode_root, gt_topic=current_oracle.NATIVE_GT_TOPIC
    )
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    motion_support = instant.load_motion_release_support(episode_root)
    motion_samples: list[instant.MotionSample] = motion_support["samples"]
    receipts: dict[int, int] = motion_support["image_receipts"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)

    st0_candidates: list[tracked.BranchCandidate] = []
    bracket_spans: list[float] = []
    motion_ages: list[float] = []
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
        motion_ages.append(origin.current_time_s - motion.sample_time_s)
        query_time = gt_query_time_s(motion, origin.current_time_s)
        physical = current_oracle.interpolate_gt_body_velocity(gt_samples, query_time)
        if physical is None:
            failures["missing_native_gt_bracket"] += 1
            continue
        gt_body_velocity, span = physical
        bracket_spans.append(span)
        try:
            camera_velocity = current_oracle.camera_velocity_with_gt_body_linear(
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
        st0_candidates.append(candidate)

    coverage = len(st0_candidates) / len(b0_candidates) if b0_candidates else 0.0
    finite_ratio = current_oracle._finite_candidate_ratio(st0_candidates)
    max_bracket = max(bracket_spans) if bracket_spans else None
    source_ok = bool(
        frame_validation.get("passed", False)
        and coverage >= current_oracle.MIN_GT_COVERAGE
        and finite_ratio == 1.0
        and max_bracket is not None
        and max_bracket <= current_oracle.MAX_GT_BRACKET_S + current_oracle.TIME_TOLERANCE_S
    )

    st0_score = tracked.score_branch(st0_candidates, deck_truth, len(b0_candidates))
    b0_rmse = b0_score.get("horizontal_velocity_rmse_mps")
    st0_rmse = st0_score.get("horizontal_velocity_rmse_mps")
    st0_score["rmse_ratio_vs_b0"] = (
        float(st0_rmse) / float(b0_rmse)
        if st0_rmse is not None and b0_rmse not in (None, 0.0)
        else None
    )
    st0_score["absolute_rmse_decrease_vs_b0_mps"] = (
        float(b0_rmse) - float(st0_rmse)
        if st0_rmse is not None and b0_rmse is not None
        else None
    )
    st0_score["rmse_ratio_vs_current_image_gtl0"] = (
        float(st0_rmse) / CURRENT_IMAGE_GTL0_RMSE_MPS if st0_rmse is not None else None
    )
    st0_score["absolute_rmse_decrease_vs_current_image_gtl0_mps"] = (
        CURRENT_IMAGE_GTL0_RMSE_MPS - float(st0_rmse) if st0_rmse is not None else None
    )

    absolute_ok = current_oracle.absolute_quality_pass(st0_score)
    material_vs_b0_ok = current_oracle.material_recovery_pass(
        float(st0_rmse) if st0_rmse is not None else None,
        float(b0_rmse) if b0_rmse is not None else None,
    )
    mixed_time_ok = mixed_time_penalty_pass(
        float(st0_rmse) if st0_rmse is not None else None
    )
    conclusion = classify(
        provenance_ok, source_ok, absolute_ok, material_vs_b0_ok, mixed_time_ok
    )

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_accessed": True,
        "held_out_accessed": False,
        "frozen_gates": {
            "native_gt_topic": current_oracle.NATIVE_GT_TOPIC,
            "max_gt_bracket_s": current_oracle.MAX_GT_BRACKET_S,
            "min_gt_coverage": current_oracle.MIN_GT_COVERAGE,
            "velocity_rmse_gate_mps": current_oracle.VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": current_oracle.VELOCITY_P95_GATE_MPS,
            "best_abs_lag_gate_s": current_oracle.BEST_ABS_LAG_GATE_S,
            "worst_block_rmse_gate_mps": current_oracle.WORST_BLOCK_RMSE_GATE_MPS,
            "material_ratio_gate": current_oracle.MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": current_oracle.MATERIAL_DECREASE_GATE_MPS,
            "current_image_gtl0_rmse_mps": CURRENT_IMAGE_GTL0_RMSE_MPS,
            "mixed_time_ratio_gate": MIXED_TIME_RATIO_GATE,
            "mixed_time_decrease_gate_mps": MIXED_TIME_DECREASE_GATE_MPS,
        },
        "runtime_replay": replay,
        "aggregate_replay": aggregate_replay,
        "b0_authoritative_score": authoritative_score,
        "b0_score": b0_score,
        "native_gt": {
            "frame_validation": frame_validation,
            "raw_count": native["counts"]["gt_raw_count"],
            "invalid_count": native["counts"]["gt_invalid_count"],
            "st0_candidate_count": len(st0_candidates),
            "st0_coverage": coverage,
            "finite_candidate_ratio": finite_ratio,
            "bracket_span_s": instant.baseline.numeric_summary(bracket_spans),
            "max_bracket_span_s": max_bracket,
            "source_support_pass": source_ok,
        },
        "runtime_motion_age_s": instant.baseline.numeric_summary(motion_ages),
        "runtime_failure_counts": runtime["failure_counts"],
        "st0_failure_counts": failures,
        "branch_semantics": {
            "B0": "frozen instantaneous runtime camera twist + measured KLT flow",
            "ST0": "native-GT body-origin linear velocity at selected VehicleOdometry sample time + same runtime attitude/angular lever arm",
        },
        "st0_score": st0_score,
        "absolute_quality_pass": absolute_ok,
        "material_recovery_vs_b0_pass": material_vs_b0_ok,
        "mixed_time_penalty_pass": mixed_time_ok,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Diagnose sample-time-coherent native-GT body-linear substitution."
    )
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, SOURCE_INSUFFICIENT} else 0


if __name__ == "__main__":
    raise SystemExit(main())
