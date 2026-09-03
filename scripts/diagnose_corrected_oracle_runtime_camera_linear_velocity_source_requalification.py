#!/usr/bin/env python3
"""Re-qualify runtime camera linear-velocity sources against the corrected oracle."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_corrected_oracle_runtime_camera_twist_decomposition as twist_decomposition
import diagnose_corrected_pose_camera_twist_reference_point_consistency as reference_point
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked_oracle
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

EXPECTED_ORIGIN_COUNT = 982
EXPECTED_VO_RMSE_MPS = 0.10571510980393603
EXPECTED_VO_P95_MPS = 0.20997900353908514
EXPECTED_VO_BEST_LAG_S = -0.05
EXPECTED_VO_WORST_MPS = 0.12400356513940498
EXPECTED_L0_RMSE_MPS = 0.06315513244815396
EXPECTED_L0_P95_MPS = 0.13490268169644953
EXPECTED_L0_BEST_LAG_S = 0.0
EXPECTED_L0_WORST_MPS = 0.07018615656882701
PROVENANCE_TOLERANCE = 1.0e-9
CANDIDATE_TOLERANCE_MPS = 1.0e-12
TIME_TOLERANCE_S = 1.0e-12
MIN_COVERAGE = 0.99
SOURCE_RMSE_GATE_MPS = 0.08
SOURCE_P95_GATE_MPS = 0.15
DECK_RMSE_GATE_MPS = 0.10
DECK_P95_GATE_MPS = 0.20
DECK_WORST_GATE_MPS = 0.12
DECK_BEST_ABS_LAG_GATE_S = 0.05
MATERIAL_RATIO_GATE = 0.80
MATERIAL_DECREASE_GATE_MPS = 0.02

PROVENANCE_MISMATCH = "CORRECTED_CAMERA_LINEAR_SOURCE_REQUALIFICATION_PROVENANCE_MISMATCH"
VO_SUPPORTED = "VEHICLE_ODOMETRY_CAMERA_LINEAR_SOURCE_SUPPORTED_FOR_HELDOUT_PLANNING"
VLP_SUPPORTED = "VEHICLE_LOCAL_POSITION_CAMERA_LINEAR_SOURCE_SUPPORTED_FOR_HELDOUT_PLANNING"
VLP_PARTIAL_RESCUE = "VEHICLE_LOCAL_POSITION_CAMERA_LINEAR_SOURCE_PARTIAL_RESCUE"
RECORDED_SOURCES_LIMITED = "CORRECTED_CAMERA_LINEAR_RECORDED_RUNTIME_SOURCES_LIMITED"


def source_quality_pass(
    coverage: float,
    rmse_mps: float | None,
    p95_mps: float | None,
    future_count: int,
) -> bool:
    return bool(
        math.isfinite(float(coverage))
        and coverage >= MIN_COVERAGE
        and rmse_mps is not None
        and math.isfinite(float(rmse_mps))
        and float(rmse_mps) <= SOURCE_RMSE_GATE_MPS
        and p95_mps is not None
        and math.isfinite(float(p95_mps))
        and float(p95_mps) <= SOURCE_P95_GATE_MPS
        and future_count == 0
    )


def deck_eligibility_pass(
    score: dict[str, Any],
    coverage: float,
    future_count: int,
    failure_count: int,
) -> bool:
    rmse = score.get("horizontal_velocity_rmse_mps")
    p95 = score.get("horizontal_velocity_p95_mps")
    worst = score.get("worst_block_rmse_mps")
    lag = score.get("best_lag_s")
    return bool(
        math.isfinite(float(coverage))
        and coverage >= MIN_COVERAGE
        and future_count == 0
        and failure_count == 0
        and rmse is not None
        and float(rmse) <= DECK_RMSE_GATE_MPS
        and p95 is not None
        and float(p95) <= DECK_P95_GATE_MPS
        and worst is not None
        and float(worst) <= DECK_WORST_GATE_MPS
        and lag is not None
        and abs(float(lag)) <= DECK_BEST_ABS_LAG_GATE_S + TIME_TOLERANCE_S
    )


def material_improvement_pass(candidate_rmse_mps: float | None, baseline_rmse_mps: float | None) -> bool:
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


def future_use_count(current_and_sample_times: Sequence[tuple[float, float]]) -> int:
    return sum(
        1
        for current_time_s, sample_time_s in current_and_sample_times
        if float(sample_time_s) > float(current_time_s) + TIME_TOLERANCE_S
    )


def classify(
    provenance_ok: bool,
    vo_source_ok: bool,
    vo_deck_ok: bool,
    vlp_source_ok: bool,
    vlp_deck_ok: bool,
    vlp_material_ok: bool,
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if vo_source_ok and vo_deck_ok:
        return VO_SUPPORTED
    if vlp_source_ok and vlp_deck_ok and vlp_material_ok:
        return VLP_SUPPORTED
    if vlp_material_ok:
        return VLP_PARTIAL_RESCUE
    return RECORDED_SOURCES_LIMITED


def _summary(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return {"count": 0, "mean": None, "rms": None, "p95": None, "max": None}
    array = np.asarray(values, dtype=np.float64)
    return {
        "count": int(array.size),
        "mean": float(np.mean(array)),
        "rms": float(math.sqrt(float(np.mean(array * array)))),
        "p95": float(np.quantile(np.abs(array), 0.95)),
        "max": float(np.max(np.abs(array))),
    }


def _source_score(
    velocities: Sequence[np.ndarray],
    physical_velocities: Sequence[np.ndarray],
    ages_s: Sequence[float],
    baseline_count: int,
    future_count: int,
) -> dict[str, Any]:
    if len(velocities) != len(physical_velocities) or len(velocities) != len(ages_s):
        raise ValueError("source score sequence length mismatch")
    errors = [
        float(
            np.linalg.norm(
                np.asarray(candidate, dtype=np.float64).reshape(3)[:2]
                - np.asarray(physical, dtype=np.float64).reshape(3)[:2]
            )
        )
        for candidate, physical in zip(velocities, physical_velocities)
    ]
    summary = _summary(errors)
    return {
        "candidate_count": len(velocities),
        "coverage": len(velocities) / baseline_count if baseline_count else 0.0,
        "horizontal_error_mps": summary,
        "horizontal_rmse_mps": summary["rms"],
        "horizontal_p95_mps": summary["p95"],
        "source_age_s": _summary(ages_s),
        "future_use_count": int(future_count),
    }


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
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    motion_support = instant.load_motion_release_support(episode_root)
    motion_samples: list[instant.MotionSample] = motion_support["samples"]
    image_receipts: dict[int, int] = motion_support["image_receipts"]
    support = audit.load_gt_vlp_mapper_support(
        episode_root, gt_topic=camera_interaction.NATIVE_GT_TOPIC
    )
    gt_samples: list[audit.GtSample] = support["gt"]
    vlp_samples: list[audit.VlpSample] = support["vlp"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)

    branch_names = ("VO0", "VLP0", "L0")
    branches: dict[str, list[tracked_oracle.BranchCandidate]] = {name: [] for name in branch_names}
    branch_failures = {name: 0 for name in branch_names}
    source_velocities: dict[str, list[np.ndarray]] = {name: [] for name in ("VO0", "VLP0")}
    source_physical: dict[str, list[np.ndarray]] = {name: [] for name in ("VO0", "VLP0")}
    source_ages: dict[str, list[float]] = {name: [] for name in ("VO0", "VLP0")}
    source_times: dict[str, list[tuple[float, float]]] = {name: [] for name in ("VO0", "VLP0")}

    missing_receipt = 0
    missing_odom = 0
    missing_vlp = 0
    missing_gt = 0
    runtime_twist_replay_max_error = 0.0

    for rich in origins:
        origin = rich.origin
        receipt = image_receipts.get(instant._time_key(origin.current_time_s))
        if receipt is None:
            missing_receipt += 1
            continue
        odom, odom_diagnostics = instant.select_latest_causal_motion_sample(
            motion_samples, origin.current_time_s, receipt
        )
        if odom is None:
            missing_odom += 1
            continue
        recomputed_runtime = instant.camera_twist_from_motion(
            odom, camera_translation, rotation_body_camera
        )
        runtime_twist_replay_max_error = max(
            runtime_twist_replay_max_error,
            float(
                np.linalg.norm(
                    np.asarray(recomputed_runtime.camera_velocity_ned_mps, dtype=np.float64)
                    - np.asarray(rich.camera_twist.camera_velocity_ned_mps, dtype=np.float64)
                )
            ),
        )

        gt_result = camera_interaction.interpolate_native_gt_sample_strict(
            gt_samples, origin.current_time_s
        )
        if gt_result is None:
            missing_gt += 1
            continue
        physical = twist_decomposition._corrected_camera_twist(
            gt_result[0], rotation_body_camera
        )

        vo_velocity = np.asarray(rich.camera_twist.camera_velocity_ned_mps, dtype=np.float64)
        source_velocities["VO0"].append(vo_velocity)
        source_physical["VO0"].append(np.asarray(physical.camera_velocity_ned_mps, dtype=np.float64))
        source_ages["VO0"].append(float(odom_diagnostics["selected_age_s"]))
        source_times["VO0"].append((origin.current_time_s, odom.sample_time_s))

        vo_candidate = residual._branch_candidate(
            origin,
            vo_velocity,
            rich.camera_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            rich.camera_twist.rotation_ned_camera,
        )
        if vo_candidate is None:
            branch_failures["VO0"] += 1
        else:
            branches["VO0"].append(vo_candidate)

        l0_candidate = residual._branch_candidate(
            origin,
            physical.camera_velocity_ned_mps,
            rich.camera_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            rich.camera_twist.rotation_ned_camera,
        )
        if l0_candidate is None:
            branch_failures["L0"] += 1
        else:
            branches["L0"].append(l0_candidate)

        vlp = audit.select_latest_vlp(vlp_samples, origin.current_time_s, receipt)
        if vlp is None:
            missing_vlp += 1
            continue
        vlp_velocity = audit._camera_velocity_from_vlp_and_odom(
            vlp, odom, camera_translation
        )
        source_velocities["VLP0"].append(vlp_velocity)
        source_physical["VLP0"].append(np.asarray(physical.camera_velocity_ned_mps, dtype=np.float64))
        source_ages["VLP0"].append(origin.current_time_s - vlp.sample_time_s)
        source_times["VLP0"].append((origin.current_time_s, vlp.sample_time_s))

        vlp_candidate = residual._branch_candidate(
            origin,
            vlp_velocity,
            rich.camera_twist.angular_velocity_camera_radps,
            origin.b0_previous_normalized,
            rich.current_normalized,
            rich.camera_twist.rotation_ned_camera,
        )
        if vlp_candidate is None:
            branch_failures["VLP0"] += 1
        else:
            branches["VLP0"].append(vlp_candidate)

    baseline_count = len(origins)
    scores = {
        name: tracked_oracle.score_branch(values, deck_truth, baseline_count)
        for name, values in branches.items()
    }
    coverages = {
        name: len(values) / baseline_count if baseline_count else 0.0
        for name, values in branches.items()
    }
    source_future = {name: future_use_count(values) for name, values in source_times.items()}
    source_scores = {
        name: _source_score(
            source_velocities[name],
            source_physical[name],
            source_ages[name],
            baseline_count,
            source_future[name],
        )
        for name in ("VO0", "VLP0")
    }

    vo_replay = _metric_replay(
        scores["VO0"],
        EXPECTED_VO_RMSE_MPS,
        EXPECTED_VO_P95_MPS,
        EXPECTED_VO_BEST_LAG_S,
        EXPECTED_VO_WORST_MPS,
    )
    l0_replay = _metric_replay(
        scores["L0"],
        EXPECTED_L0_RMSE_MPS,
        EXPECTED_L0_P95_MPS,
        EXPECTED_L0_BEST_LAG_S,
        EXPECTED_L0_WORST_MPS,
    )
    reference_point_qualification = reference_point.qualify_reference_point_velocity(gt_samples)
    provenance_ok = bool(
        len(origins) == EXPECTED_ORIGIN_COUNT
        and missing_receipt == 0
        and missing_odom == 0
        and missing_gt == 0
        and frame_validation.get("passed", False)
        and reference_point_qualification.get("passed", False)
        and vo_replay
        and l0_replay
        and runtime_twist_replay_max_error <= CANDIDATE_TOLERANCE_MPS
        and branch_failures["VO0"] == 0
        and branch_failures["L0"] == 0
    )

    source_ok = {
        name: source_quality_pass(
            float(source_scores[name]["coverage"]),
            source_scores[name].get("horizontal_rmse_mps"),
            source_scores[name].get("horizontal_p95_mps"),
            source_future[name],
        )
        for name in ("VO0", "VLP0")
    }
    deck_ok = {
        name: deck_eligibility_pass(
            scores[name], coverages[name], source_future[name], branch_failures[name]
        )
        for name in ("VO0", "VLP0")
    }
    source_material = material_improvement_pass(
        source_scores["VLP0"].get("horizontal_rmse_mps"),
        source_scores["VO0"].get("horizontal_rmse_mps"),
    )
    deck_material = material_improvement_pass(
        scores["VLP0"].get("horizontal_velocity_rmse_mps"),
        scores["VO0"].get("horizontal_velocity_rmse_mps"),
    )
    vlp_material = bool(source_material and deck_material)
    conclusion = classify(
        provenance_ok,
        source_ok["VO0"],
        deck_ok["VO0"],
        source_ok["VLP0"],
        deck_ok["VLP0"],
        vlp_material,
    )

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "frozen_gates": {
            "min_coverage": MIN_COVERAGE,
            "source_rmse_gate_mps": SOURCE_RMSE_GATE_MPS,
            "source_p95_gate_mps": SOURCE_P95_GATE_MPS,
            "deck_rmse_gate_mps": DECK_RMSE_GATE_MPS,
            "deck_p95_gate_mps": DECK_P95_GATE_MPS,
            "deck_worst_gate_mps": DECK_WORST_GATE_MPS,
            "deck_best_abs_lag_gate_s": DECK_BEST_ABS_LAG_GATE_S,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "material_decrease_gate_mps": MATERIAL_DECREASE_GATE_MPS,
        },
        "provenance": {
            "origin_count": len(origins),
            "missing_image_receipt_count": missing_receipt,
            "missing_vehicle_odometry_count": missing_odom,
            "missing_vehicle_local_position_count": missing_vlp,
            "missing_native_gt_count": missing_gt,
            "native_gt_frame_validation": frame_validation,
            "corrected_reference_point_qualification_pass": reference_point_qualification.get("passed", False),
            "vehicle_odometry_replay_pass": vo_replay,
            "corrected_l0_replay_pass": l0_replay,
            "runtime_twist_replay_max_camera_velocity_error_mps": runtime_twist_replay_max_error,
            "vlp_mapper_coverage": support["mapper_coverage"],
            "passed": provenance_ok,
        },
        "source_scores": source_scores,
        "deck_velocity_scores": scores,
        "candidate_coverage": coverages,
        "branch_failures": branch_failures,
        "source_quality_pass": source_ok,
        "deck_eligibility_pass": deck_ok,
        "material_improvement": {
            "source_error": source_material,
            "deck_velocity": deck_material,
            "both": vlp_material,
        },
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Re-qualify corrected-oracle runtime camera linear-velocity sources.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
