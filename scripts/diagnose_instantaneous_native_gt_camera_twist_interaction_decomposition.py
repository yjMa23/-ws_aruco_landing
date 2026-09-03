#!/usr/bin/env python3
"""Offline native-GT camera-twist interaction decomposition for instantaneous visual deck velocity."""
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
import diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle as linear_oracle
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

NATIVE_GT_TOPIC = "/simulation/uav/ground_truth_odometry"
MAX_GT_BRACKET_S = 0.025
MIN_GT_COVERAGE = 0.99
BASELINE_TOLERANCE = 1.0e-9
TIME_TOLERANCE_S = 1.0e-12

PROVENANCE_MISMATCH = "INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_PROVENANCE_MISMATCH"
SOURCE_INSUFFICIENT = "INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_SOURCE_INSUFFICIENT"
LINEAR_DOMINANT = "INSTANTANEOUS_NATIVE_GT_CAMERA_LINEAR_CHANNEL_DOMINANT"
ANGULAR_DOMINANT = "INSTANTANEOUS_NATIVE_GT_CAMERA_ANGULAR_CHANNEL_DOMINANT"
MULTIPLE_SINGLE_CHANNELS = "INSTANTANEOUS_NATIVE_GT_CAMERA_MULTIPLE_SINGLE_CHANNELS_RECOVER"
LINEAR_ANGULAR_INTERACTION = "INSTANTANEOUS_NATIVE_GT_CAMERA_LINEAR_ANGULAR_INTERACTION_SUPPORTED"
ATTITUDE_INTERACTION = "INSTANTANEOUS_NATIVE_GT_CAMERA_ATTITUDE_ANCHOR_INTERACTION_SUPPORTED"
CAMERA_TWIST_NOT_SUFFICIENT = "INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS"


def interpolate_native_gt_sample_strict(
    samples: Sequence[audit.GtSample], time_s: float
) -> tuple[audit.GtSample, float] | None:
    if not samples or not math.isfinite(time_s):
        return None
    times = [item.sample_time_s for item in samples]
    upper_index = bisect.bisect_left(times, time_s)
    if upper_index < len(samples) and abs(samples[upper_index].sample_time_s - time_s) <= TIME_TOLERANCE_S:
        return samples[upper_index], 0.0
    if upper_index <= 0 or upper_index >= len(samples):
        return None
    lower = samples[upper_index - 1]
    upper = samples[upper_index]
    span = upper.sample_time_s - lower.sample_time_s
    if span <= 0.0 or span > MAX_GT_BRACKET_S + TIME_TOLERANCE_S:
        return None
    sample = audit._interpolate_gt(samples, time_s)
    if sample is None:
        return None
    values = (
        *sample.position_ned_m,
        *sample.orientation_ned_frd_wxyz,
        *sample.body_velocity_ned_mps,
        *sample.angular_velocity_body_frd_radps,
    )
    if not all(math.isfinite(float(value)) for value in values):
        return None
    return sample, span


def build_camera_twist_branches(
    motion: instant.MotionSample,
    runtime_twist: instant.CameraTwist,
    gt: audit.GtSample,
    camera_translation_frd_m: Sequence[float],
    rotation_body_camera: np.ndarray,
) -> dict[str, instant.CameraTwist]:
    runtime_rotation_ned_body = np.asarray(motion.rotation_ned_body, dtype=np.float64).reshape(3, 3)
    runtime_rotation_ned_camera = np.asarray(runtime_twist.rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    rotation_body_camera = np.asarray(rotation_body_camera, dtype=np.float64).reshape(3, 3)
    translation = np.asarray(camera_translation_frd_m, dtype=np.float64).reshape(3)
    gt_linear = np.asarray(gt.body_velocity_ned_mps, dtype=np.float64).reshape(3)
    gt_angular = np.asarray(gt.angular_velocity_body_frd_radps, dtype=np.float64).reshape(3)
    gt_rotation_ned_body = quaternion_to_rotation_matrix(gt.orientation_ned_frd_wxyz)
    gt_rotation_ned_camera = gt_rotation_ned_body @ rotation_body_camera
    gt_angular_camera = rotation_body_camera.T @ gt_angular

    l0_velocity = gt_linear + runtime_rotation_ned_body @ np.cross(
        np.asarray(motion.angular_velocity_body_frd_radps, dtype=np.float64), translation
    )
    la0_velocity = gt_linear + runtime_rotation_ned_body @ np.cross(gt_angular, translation)
    c0_velocity = gt_linear + gt_rotation_ned_body @ np.cross(gt_angular, translation)

    values = (l0_velocity, la0_velocity, c0_velocity, gt_angular_camera, gt_rotation_ned_camera)
    if not all(np.all(np.isfinite(value)) for value in values):
        raise ValueError("nonfinite native-GT camera-twist branch")

    return {
        "L0": instant.CameraTwist(
            runtime_rotation_ned_camera,
            l0_velocity,
            np.asarray(runtime_twist.angular_velocity_camera_radps, dtype=np.float64).reshape(3),
        ),
        "A0": instant.CameraTwist(
            runtime_rotation_ned_camera,
            np.asarray(runtime_twist.camera_velocity_ned_mps, dtype=np.float64).reshape(3),
            gt_angular_camera,
        ),
        "LA0": instant.CameraTwist(runtime_rotation_ned_camera, la0_velocity, gt_angular_camera),
        "C0": instant.CameraTwist(gt_rotation_ned_camera, c0_velocity, gt_angular_camera),
    }


def classify(provenance_ok: bool, source_ok: bool, material: dict[str, bool]) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not source_ok:
        return SOURCE_INSUFFICIENT
    l0 = bool(material.get("L0", False))
    a0 = bool(material.get("A0", False))
    la0 = bool(material.get("LA0", False))
    c0 = bool(material.get("C0", False))
    if l0 and a0:
        return MULTIPLE_SINGLE_CHANNELS
    if l0:
        return LINEAR_DOMINANT
    if a0:
        return ANGULAR_DOMINANT
    if la0:
        return LINEAR_ANGULAR_INTERACTION
    if c0:
        return ATTITUDE_INTERACTION
    return CAMERA_TWIST_NOT_SUFFICIENT


def _finite_candidate_ratio(candidates: Sequence[tracked.BranchCandidate]) -> float:
    if not candidates:
        return 0.0
    finite = sum(
        1
        for candidate in candidates
        if all(
            math.isfinite(float(value))
            for value in (
                candidate.measurement_time_s,
                candidate.release_time_s,
                *candidate.velocity_ned_mps,
                *candidate.angular_velocity_ned_radps,
            )
        )
    )
    return finite / len(candidates)


def _score_branch(
    candidates: Sequence[tracked.BranchCandidate],
    truth: Sequence[Any],
    baseline_count: int,
    baseline_rmse: float,
) -> dict[str, Any]:
    score = tracked.score_branch(candidates, truth, baseline_count)
    rmse = score.get("horizontal_velocity_rmse_mps")
    score["rmse_ratio_vs_b0"] = float(rmse) / baseline_rmse if rmse is not None else None
    score["absolute_rmse_decrease_vs_b0_mps"] = baseline_rmse - float(rmse) if rmse is not None else None
    score["absolute_quality_pass"] = linear_oracle.absolute_quality_pass(score)
    score["material_recovery_pass"] = linear_oracle.material_recovery_pass(
        float(rmse) if rmse is not None else None, baseline_rmse
    )
    return score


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
    aggregate_replay = linear_oracle._aggregate_replay_diagnostics(authoritative_score, b0_score)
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
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    branches: dict[str, list[tracked.BranchCandidate]] = {name: [] for name in ("L0", "A0", "LA0", "C0")}
    bracket_spans: list[float] = []
    failures = {
        "missing_image_receipt": 0,
        "missing_runtime_motion": 0,
        "missing_native_gt_bracket": 0,
        "camera_twist_branch": 0,
        "branch_solve": {name: 0 for name in branches},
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
        interpolated = interpolate_native_gt_sample_strict(gt_samples, origin.current_time_s)
        if interpolated is None:
            failures["missing_native_gt_bracket"] += 1
            continue
        gt, span = interpolated
        bracket_spans.append(span)
        try:
            twists = build_camera_twist_branches(
                motion, rich.camera_twist, gt, camera_translation, rotation_body_camera
            )
        except ValueError:
            failures["camera_twist_branch"] += 1
            continue
        for name, camera_twist in twists.items():
            candidate = residual._branch_candidate(
                origin,
                camera_twist.camera_velocity_ned_mps,
                camera_twist.angular_velocity_camera_radps,
                origin.b0_previous_normalized,
                rich.current_normalized,
                camera_twist.rotation_ned_camera,
            )
            if candidate is None:
                failures["branch_solve"][name] += 1
            else:
                branches[name].append(candidate)

    baseline_count = len(b0_candidates)
    coverages = {
        name: len(candidates) / baseline_count if baseline_count else 0.0
        for name, candidates in branches.items()
    }
    finite_ratios = {name: _finite_candidate_ratio(candidates) for name, candidates in branches.items()}
    max_bracket = max(bracket_spans) if bracket_spans else None
    source_ok = bool(
        frame_validation.get("passed", False)
        and all(value >= MIN_GT_COVERAGE for value in coverages.values())
        and all(value == 1.0 for value in finite_ratios.values())
        and max_bracket is not None
        and max_bracket <= MAX_GT_BRACKET_S + TIME_TOLERANCE_S
    )

    b0_rmse = b0_score.get("horizontal_velocity_rmse_mps")
    baseline_rmse = float(b0_rmse) if b0_rmse is not None else math.inf
    scores = {
        name: _score_branch(candidates, deck_truth, baseline_count, baseline_rmse)
        for name, candidates in branches.items()
    }
    material = {name: bool(score["material_recovery_pass"]) for name, score in scores.items()}
    conclusion = classify(provenance_ok, source_ok, material)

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
            "velocity_rmse_gate_mps": linear_oracle.VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": linear_oracle.VELOCITY_P95_GATE_MPS,
            "best_abs_lag_gate_s": linear_oracle.BEST_ABS_LAG_GATE_S,
            "worst_block_rmse_gate_mps": linear_oracle.WORST_BLOCK_RMSE_GATE_MPS,
            "material_ratio_gate": linear_oracle.MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": linear_oracle.MATERIAL_DECREASE_GATE_MPS,
        },
        "runtime_replay": replay,
        "aggregate_replay": aggregate_replay,
        "b0_authoritative_score": authoritative_score,
        "b0_score": b0_score,
        "native_gt": {
            "frame_validation": frame_validation,
            "raw_count": native["counts"]["gt_raw_count"],
            "invalid_count": native["counts"]["gt_invalid_count"],
            "branch_coverage": coverages,
            "finite_candidate_ratio": finite_ratios,
            "bracket_span_s": instant.baseline.numeric_summary(bracket_spans),
            "max_bracket_span_s": max_bracket,
            "source_support_pass": source_ok,
        },
        "runtime_failure_counts": runtime["failure_counts"],
        "oracle_failure_counts": failures,
        "branch_semantics": {
            "B0": "runtime linear + runtime angular + runtime attitude",
            "L0": "native-GT body linear only; runtime angular/attitude",
            "A0": "native-GT angular equation term only; B0 camera linear and runtime attitude retained",
            "LA0": "native-GT body linear + angular; runtime attitude retained",
            "C0": "native-GT body linear + angular + attitude; measured visual inputs retained",
        },
        "scores": scores,
        "material_recovery": material,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Diagnose native-GT camera-twist interaction in instantaneous visual deck velocity."
    )
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, SOURCE_INSUFFICIENT} else 0


if __name__ == "__main__":
    raise SystemExit(main())
