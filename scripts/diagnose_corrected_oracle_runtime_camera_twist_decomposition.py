#!/usr/bin/env python3
"""Decompose runtime camera-twist error against the corrected physical oracle."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_corrected_pose_camera_twist_reference_point_consistency as reference_point
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked_oracle
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

EXPECTED_ORIGIN_COUNT = 982
EXPECTED_B0_RMSE_MPS = 0.10571510980393603
EXPECTED_B0_P95_MPS = 0.20997900353908514
EXPECTED_B0_BEST_LAG_S = -0.05
EXPECTED_B0_WORST_MPS = 0.12400356513940498
EXPECTED_C0_RMSE_MPS = 0.061107049321673455
EXPECTED_C0_P95_MPS = 0.10432124038579373
EXPECTED_C0_BEST_LAG_S = 0.0
EXPECTED_C0_WORST_MPS = 0.06838898217147264
PROVENANCE_TOLERANCE = 1.0e-9
CANDIDATE_TOLERANCE_MPS = 1.0e-12
MIN_COVERAGE = 0.99
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
WORST_BLOCK_RMSE_GATE_MPS = 0.12
BEST_ABS_LAG_GATE_S = 0.05
MATERIAL_RATIO_GATE = 0.80
MATERIAL_DECREASE_GATE_MPS = 0.02

BRANCH_NAMES = ("B0", "L0", "A0", "R0", "LA0", "LR0", "AR0", "C0")

PROVENANCE_MISMATCH = "CORRECTED_CAMERA_TWIST_DECOMPOSITION_PROVENANCE_MISMATCH"
LINEAR_DOMINANT = "CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT"
ANGULAR_DOMINANT = "CORRECTED_CAMERA_TWIST_ANGULAR_DOMINANT"
ROTATION_DOMINANT = "CORRECTED_CAMERA_TWIST_ROTATION_ANCHOR_DOMINANT"
MULTIPLE_SINGLE_CHANNELS = "CORRECTED_CAMERA_TWIST_MULTIPLE_SINGLE_CHANNELS"
LINEAR_ANGULAR_INTERACTION = "CORRECTED_CAMERA_TWIST_LINEAR_ANGULAR_INTERACTION"
LINEAR_ROTATION_INTERACTION = "CORRECTED_CAMERA_TWIST_LINEAR_ROTATION_INTERACTION"
ANGULAR_ROTATION_INTERACTION = "CORRECTED_CAMERA_TWIST_ANGULAR_ROTATION_INTERACTION"
MULTIPLE_PAIR_INTERACTIONS = "CORRECTED_CAMERA_TWIST_MULTIPLE_PAIR_INTERACTIONS"
THREE_WAY_INTERACTION = "CORRECTED_CAMERA_TWIST_THREE_WAY_INTERACTION"
NOT_MATERIAL = "CORRECTED_CAMERA_TWIST_NOT_MATERIAL"


def build_twist_branches(
    runtime: instant.CameraTwist,
    physical: instant.CameraTwist,
) -> dict[str, instant.CameraTwist]:
    rr = np.asarray(runtime.rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    rp = np.asarray(physical.rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    vr = np.asarray(runtime.camera_velocity_ned_mps, dtype=np.float64).reshape(3)
    vp = np.asarray(physical.camera_velocity_ned_mps, dtype=np.float64).reshape(3)
    ar = np.asarray(runtime.angular_velocity_camera_radps, dtype=np.float64).reshape(3)
    ap = np.asarray(physical.angular_velocity_camera_radps, dtype=np.float64).reshape(3)
    values = (rr, rp, vr, vp, ar, ap)
    if not all(np.all(np.isfinite(value)) for value in values):
        raise ValueError("nonfinite camera-twist branch input")
    return {
        "B0": instant.CameraTwist(rr, vr, ar),
        "L0": instant.CameraTwist(rr, vp, ar),
        "A0": instant.CameraTwist(rr, vr, ap),
        "R0": instant.CameraTwist(rp, vr, ar),
        "LA0": instant.CameraTwist(rr, vp, ap),
        "LR0": instant.CameraTwist(rp, vp, ar),
        "AR0": instant.CameraTwist(rp, vr, ap),
        "C0": instant.CameraTwist(rp, vp, ap),
    }


def material_recovery_pass(candidate_rmse_mps: float | None, baseline_rmse_mps: float | None) -> bool:
    if candidate_rmse_mps is None or baseline_rmse_mps is None:
        return False
    candidate = float(candidate_rmse_mps)
    baseline = float(baseline_rmse_mps)
    if not all(math.isfinite(value) for value in (candidate, baseline)) or baseline <= 0.0:
        return False
    return bool(
        candidate / baseline <= MATERIAL_RATIO_GATE
        and baseline - candidate >= MATERIAL_DECREASE_GATE_MPS
    )


def absolute_quality_pass(score: dict[str, Any], coverage: float, failure_count: int) -> bool:
    rmse = score.get("horizontal_velocity_rmse_mps")
    p95 = score.get("horizontal_velocity_p95_mps")
    worst = score.get("worst_block_rmse_mps")
    lag = score.get("best_lag_s")
    return bool(
        math.isfinite(float(coverage))
        and coverage >= MIN_COVERAGE
        and failure_count == 0
        and rmse is not None
        and float(rmse) <= VELOCITY_RMSE_GATE_MPS
        and p95 is not None
        and float(p95) <= VELOCITY_P95_GATE_MPS
        and worst is not None
        and float(worst) <= WORST_BLOCK_RMSE_GATE_MPS
        and lag is not None
        and abs(float(lag)) <= BEST_ABS_LAG_GATE_S + 1.0e-12
    )


def classify(provenance_ok: bool, supported: dict[str, bool]) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    singles = [name for name in ("L0", "A0", "R0") if supported.get(name, False)]
    if len(singles) > 1:
        return MULTIPLE_SINGLE_CHANNELS
    if singles == ["L0"]:
        return LINEAR_DOMINANT
    if singles == ["A0"]:
        return ANGULAR_DOMINANT
    if singles == ["R0"]:
        return ROTATION_DOMINANT
    pairs = [name for name in ("LA0", "LR0", "AR0") if supported.get(name, False)]
    if len(pairs) > 1:
        return MULTIPLE_PAIR_INTERACTIONS
    if pairs == ["LA0"]:
        return LINEAR_ANGULAR_INTERACTION
    if pairs == ["LR0"]:
        return LINEAR_ROTATION_INTERACTION
    if pairs == ["AR0"]:
        return ANGULAR_ROTATION_INTERACTION
    if supported.get("C0", False):
        return THREE_WAY_INTERACTION
    return NOT_MATERIAL


def _corrected_camera_twist(
    sample: audit.GtSample,
    rotation_body_camera: np.ndarray,
) -> instant.CameraTwist:
    rotation_ned_body = quaternion_to_rotation_matrix(sample.orientation_ned_frd_wxyz)
    rotation_ned_camera = rotation_ned_body @ rotation_body_camera
    omega_body = np.asarray(sample.angular_velocity_body_frd_radps, dtype=np.float64)
    camera_velocity = reference_point.shift_point_velocity(
        sample.body_velocity_ned_mps,
        rotation_ned_body,
        omega_body,
        reference_point.MODEL_TO_CAMERA_FRD_M,
    )
    omega_camera = rotation_body_camera.T @ omega_body
    return instant.CameraTwist(rotation_ned_camera, camera_velocity, omega_camera)


def _rotation_angle(first: np.ndarray, second: np.ndarray) -> float:
    delta = np.asarray(first, dtype=np.float64).reshape(3, 3).T @ np.asarray(
        second, dtype=np.float64
    ).reshape(3, 3)
    cosine = max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return float(math.acos(cosine))


def _summary(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return {"count": 0, "rms": None, "p95": None, "max": None, "mean": None}
    array = np.asarray(values, dtype=np.float64)
    return {
        "count": int(array.size),
        "mean": float(np.mean(array)),
        "rms": float(math.sqrt(float(np.mean(array * array)))),
        "p95": float(np.quantile(np.abs(array), 0.95)),
        "max": float(np.max(np.abs(array))),
    }


def _correlation(first: Sequence[float], second: Sequence[float]) -> float | None:
    if len(first) != len(second) or len(first) < 2:
        return None
    a = np.asarray(first, dtype=np.float64)
    b = np.asarray(second, dtype=np.float64)
    if float(np.std(a)) <= 1.0e-12 or float(np.std(b)) <= 1.0e-12:
        return None
    return float(np.corrcoef(a, b)[0, 1])


def _metric_replay(
    score: dict[str, Any],
    expected_rmse: float,
    expected_p95: float,
    expected_lag: float,
    expected_worst: float,
) -> bool:
    return bool(
        int(score.get("candidate_count", -1)) == EXPECTED_ORIGIN_COUNT
        and score.get("horizontal_velocity_rmse_mps") is not None
        and abs(float(score["horizontal_velocity_rmse_mps"]) - expected_rmse) <= PROVENANCE_TOLERANCE
        and score.get("horizontal_velocity_p95_mps") is not None
        and abs(float(score["horizontal_velocity_p95_mps"]) - expected_p95) <= PROVENANCE_TOLERANCE
        and score.get("best_lag_s") is not None
        and abs(float(score["best_lag_s"]) - expected_lag) <= PROVENANCE_TOLERANCE
        and score.get("worst_block_rmse_mps") is not None
        and abs(float(score["worst_block_rmse_mps"]) - expected_worst) <= PROVENANCE_TOLERANCE
    )


def evaluate(episode_root: Path) -> dict[str, Any]:
    runtime = residual.generate_runtime_origins(episode_root)
    origins = runtime["origins"]
    deck_truth = instant.baseline.load_deck_truth(episode_root)
    native = audit.load_gt_vlp_mapper_support(
        episode_root, gt_topic=camera_interaction.NATIVE_GT_TOPIC
    )
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {
        name: [] for name in BRANCH_NAMES
    }
    failures = {name: 0 for name in BRANCH_NAMES}
    missing_gt = 0
    b0_reconstructed_max_velocity_error = 0.0
    linear_errors: list[float] = []
    angular_errors: list[float] = []
    rotation_errors: list[float] = []

    for rich in origins:
        origin = rich.origin
        gt_result = camera_interaction.interpolate_native_gt_sample_strict(
            gt_samples, origin.current_time_s
        )
        if gt_result is None:
            missing_gt += 1
            continue
        physical = _corrected_camera_twist(gt_result[0], rotation_body_camera)
        runtime_twist = rich.camera_twist
        linear_errors.append(
            float(
                np.linalg.norm(
                    np.asarray(runtime_twist.camera_velocity_ned_mps, dtype=np.float64)[:2]
                    - np.asarray(physical.camera_velocity_ned_mps, dtype=np.float64)[:2]
                )
            )
        )
        angular_errors.append(
            float(
                np.linalg.norm(
                    np.asarray(runtime_twist.angular_velocity_camera_radps, dtype=np.float64)
                    - np.asarray(physical.angular_velocity_camera_radps, dtype=np.float64)
                )
            )
        )
        rotation_errors.append(
            _rotation_angle(runtime_twist.rotation_ned_camera, physical.rotation_ned_camera)
        )

        for name, twist in build_twist_branches(runtime_twist, physical).items():
            candidate = residual._branch_candidate(
                origin,
                twist.camera_velocity_ned_mps,
                twist.angular_velocity_camera_radps,
                origin.b0_previous_normalized,
                rich.current_normalized,
                twist.rotation_ned_camera,
            )
            if candidate is None:
                failures[name] += 1
                continue
            branches[name].append(candidate)
            if name == "B0":
                b0_reconstructed_max_velocity_error = max(
                    b0_reconstructed_max_velocity_error,
                    float(
                        np.linalg.norm(
                            np.asarray(candidate.velocity_ned_mps, dtype=np.float64)
                            - np.asarray(rich.b0_candidate.velocity_ned_mps, dtype=np.float64)
                        )
                    ),
                )

    baseline_count = len(origins)
    scores = {
        name: tracked_oracle.score_branch(values, deck_truth, baseline_count)
        for name, values in branches.items()
    }
    coverages = {
        name: len(values) / baseline_count if baseline_count else 0.0
        for name, values in branches.items()
    }

    b0_replay = _metric_replay(
        scores["B0"],
        EXPECTED_B0_RMSE_MPS,
        EXPECTED_B0_P95_MPS,
        EXPECTED_B0_BEST_LAG_S,
        EXPECTED_B0_WORST_MPS,
    )
    c0_replay = _metric_replay(
        scores["C0"],
        EXPECTED_C0_RMSE_MPS,
        EXPECTED_C0_P95_MPS,
        EXPECTED_C0_BEST_LAG_S,
        EXPECTED_C0_WORST_MPS,
    )
    provenance_ok = bool(
        len(origins) == EXPECTED_ORIGIN_COUNT
        and missing_gt == 0
        and frame_validation.get("passed", False)
        and b0_replay
        and c0_replay
        and b0_reconstructed_max_velocity_error <= CANDIDATE_TOLERANCE_MPS
        and all(value == 0 for value in failures.values())
        and all(coverage >= MIN_COVERAGE for coverage in coverages.values())
        and absolute_quality_pass(scores["C0"], coverages["C0"], failures["C0"])
    )

    b0_rmse = scores["B0"].get("horizontal_velocity_rmse_mps")
    absolute = {
        name: absolute_quality_pass(scores[name], coverages[name], failures[name])
        for name in BRANCH_NAMES
    }
    material = {
        name: material_recovery_pass(scores[name].get("horizontal_velocity_rmse_mps"), b0_rmse)
        for name in BRANCH_NAMES
    }
    supported = {
        name: bool(absolute[name] and material[name]) for name in BRANCH_NAMES
    }
    conclusion = classify(provenance_ok, supported)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_gates": {
            "min_coverage": MIN_COVERAGE,
            "velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "worst_block_rmse_gate_mps": WORST_BLOCK_RMSE_GATE_MPS,
            "best_abs_lag_gate_s": BEST_ABS_LAG_GATE_S,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": MATERIAL_DECREASE_GATE_MPS,
        },
        "provenance": {
            "origin_count": len(origins),
            "missing_native_gt_count": missing_gt,
            "native_gt_frame_validation": frame_validation,
            "b0_replay_pass": b0_replay,
            "c0_replay_pass": c0_replay,
            "b0_reconstructed_max_velocity_error_mps": b0_reconstructed_max_velocity_error,
            "passed": provenance_ok,
        },
        "direct_subchannel_errors": {
            "camera_linear_horizontal_mps": _summary(linear_errors),
            "camera_angular_radps": _summary(angular_errors),
            "camera_rotation_angle_rad": _summary(rotation_errors),
            "magnitude_correlations": {
                "linear_vs_angular": _correlation(linear_errors, angular_errors),
                "linear_vs_rotation": _correlation(linear_errors, rotation_errors),
                "angular_vs_rotation": _correlation(angular_errors, rotation_errors),
            },
        },
        "scores": scores,
        "candidate_coverage": coverages,
        "failure_counts": failures,
        "absolute_quality": absolute,
        "material_recovery": material,
        "supported_recovery": supported,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Decompose runtime camera-twist subchannels against corrected physical oracle."
    )
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
