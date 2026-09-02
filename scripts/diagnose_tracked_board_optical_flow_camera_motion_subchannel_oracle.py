#!/usr/bin/env python3
"""Split tracked-Board optical-flow camera-motion error into translation and attitude subchannels."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as parent
import evaluate_tracked_board_optical_flow_deck_velocity as baseline
from diagnose_joint_visual_twist_error_source_oracle import (
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)

B0_EXPECTED_RMSE = 0.17232922190618263
B0_EXPECTED_P95 = 0.2999514589865171
B0_EXPECTED_LAG = 0.10
C0_EXPECTED_RMSE = 0.036963604962928914
C0_EXPECTED_P95 = 0.052177306415565644
C0_EXPECTED_LAG = 0.00
REPLAY_TOLERANCE = 1.0e-9

PROVENANCE_MISMATCH = "TRACKED_BOARD_OPTICAL_FLOW_CAMERA_SUBCHANNEL_PROVENANCE_MISMATCH"
TRANSLATION_DOMINANT = "TRACKED_BOARD_OPTICAL_FLOW_CAMERA_TRANSLATION_ERROR_DOMINANT"
ATTITUDE_DOMINANT = "TRACKED_BOARD_OPTICAL_FLOW_CAMERA_ATTITUDE_HISTORY_ERROR_DOMINANT"
BOTH_MATERIAL = "TRACKED_BOARD_OPTICAL_FLOW_CAMERA_TRANSLATION_AND_ATTITUDE_BOTH_MATERIAL"
INTERACTION_DOMINANT = "TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT"


def rotation_z(angle_rad: float) -> np.ndarray:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def reanchor_physical_translation_displacement(
    runtime_current_position: Sequence[float],
    physical_previous_position: Sequence[float],
    physical_current_position: Sequence[float],
) -> np.ndarray:
    runtime_current = np.asarray(runtime_current_position, dtype=np.float64).reshape(3)
    physical_previous = np.asarray(physical_previous_position, dtype=np.float64).reshape(3)
    physical_current = np.asarray(physical_current_position, dtype=np.float64).reshape(3)
    displacement = physical_current - physical_previous
    return runtime_current - displacement


def reanchor_physical_relative_rotation(
    runtime_current_rotation: np.ndarray,
    physical_previous_rotation: np.ndarray,
    physical_current_rotation: np.ndarray,
) -> np.ndarray:
    runtime_current = np.asarray(runtime_current_rotation, dtype=np.float64).reshape(3, 3)
    physical_previous = np.asarray(physical_previous_rotation, dtype=np.float64).reshape(3, 3)
    physical_current = np.asarray(physical_current_rotation, dtype=np.float64).reshape(3, 3)
    relative_previous_to_current = physical_previous.T @ physical_current
    return runtime_current @ relative_previous_to_current.T


def recovery_fraction(b0_rmse: float, branch_rmse: float, c0_rmse: float) -> float | None:
    denominator = b0_rmse - c0_rmse
    if not all(math.isfinite(value) for value in (b0_rmse, branch_rmse, c0_rmse)) or abs(denominator) <= 1.0e-15:
        return None
    return (b0_rmse - branch_rmse) / denominator


def scalar_replay_pass(
    b0_rmse: float | None,
    b0_p95: float | None,
    b0_lag: float | None,
    c0_rmse: float | None,
    c0_p95: float | None,
    c0_lag: float | None,
) -> bool:
    values = (b0_rmse, b0_p95, b0_lag, c0_rmse, c0_p95, c0_lag)
    if any(value is None or not math.isfinite(float(value)) for value in values):
        return False
    expected = (
        B0_EXPECTED_RMSE,
        B0_EXPECTED_P95,
        B0_EXPECTED_LAG,
        C0_EXPECTED_RMSE,
        C0_EXPECTED_P95,
        C0_EXPECTED_LAG,
    )
    return all(abs(float(value) - target) <= REPLAY_TOLERANCE for value, target in zip(values, expected))


def classify(provenance_ok: bool, translation_ok: bool, attitude_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if translation_ok and attitude_ok:
        return BOTH_MATERIAL
    if translation_ok:
        return TRANSLATION_DOMINANT
    if attitude_ok:
        return ATTITUDE_DOMINANT
    return INTERACTION_DOMINANT


def _candidate(origin: parent.OracleOrigin, solve: baseline.TwistSolve) -> parent.BranchCandidate:
    return parent.BranchCandidate(
        origin.measurement_time_s,
        origin.release_time_s,
        solve.linear_velocity_ned_mps,
        solve.angular_velocity_ned_radps,
    )


def build_subchannel_branches(episode_root: Path, runtime: dict[str, Any]) -> dict[str, Any]:
    origins: list[parent.OracleOrigin] = runtime["origins"]
    camera_translation = runtime["camera_translation"]
    camera_orientation = runtime["camera_orientation"]
    _deck_gt, uav_gt = load_pose_oracles(episode_root)
    branches: dict[str, list[parent.BranchCandidate]] = {"CT0": [], "CR0": []}
    failures = {"CT0": 0, "CR0": 0, "oracle_support": 0}

    for origin in origins:
        uav_previous = interpolate_ground_truth_pose(uav_gt, origin.previous_time_s)
        uav_current = interpolate_ground_truth_pose(uav_gt, origin.current_time_s)
        if uav_previous is None or uav_current is None:
            failures["oracle_support"] += 1
            continue
        gt_prev_pos, gt_prev_rot = ground_truth_camera_pose(
            uav_previous, camera_translation, camera_orientation
        )
        gt_cur_pos, gt_cur_rot = ground_truth_camera_pose(
            uav_current, camera_translation, camera_orientation
        )
        dt_s = origin.current_time_s - origin.previous_time_s

        ct_previous_position = reanchor_physical_translation_displacement(
            origin.runtime_current_camera_position_ned, gt_prev_pos, gt_cur_pos
        )
        ct_solve = baseline.estimate_twist_from_correspondences(
            origin.b0_current_points_ned,
            origin.b0_deck_origin_ned,
            ct_previous_position,
            origin.runtime_previous_rotation_ned_camera,
            origin.b0_previous_normalized,
            dt_s,
        )
        if ct_solve is None:
            failures["CT0"] += 1
        else:
            branches["CT0"].append(_candidate(origin, ct_solve))

        cr_previous_rotation = reanchor_physical_relative_rotation(
            origin.runtime_current_rotation_ned_camera, gt_prev_rot, gt_cur_rot
        )
        cr_solve = baseline.estimate_twist_from_correspondences(
            origin.b0_current_points_ned,
            origin.b0_deck_origin_ned,
            origin.runtime_previous_camera_position_ned,
            cr_previous_rotation,
            origin.b0_previous_normalized,
            dt_s,
        )
        if cr_solve is None:
            failures["CR0"] += 1
        else:
            branches["CR0"].append(_candidate(origin, cr_solve))

    return {"branches": branches, "failures": failures}


def evaluate(episode_root: Path) -> dict[str, Any]:
    authoritative = baseline.generate_candidate_source(episode_root)
    runtime = parent.generate_oracle_origins(episode_root)
    replay = parent.baseline_origin_replay_diagnostics(runtime["origins"], authoritative["candidates"])
    if not replay["passed"]:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "held_out_accessed": False,
            "b0_replay": replay,
            "conclusion": PROVENANCE_MISMATCH,
        }

    truth = baseline.load_deck_truth(episode_root)
    full = parent.build_oracle_branches(episode_root, runtime)
    baseline_count = len(runtime["origins"])
    b0_score = parent.score_branch(full["branches"]["B0"], truth, baseline_count)
    c0_score = parent.score_branch(full["branches"]["C0"], truth, baseline_count)
    scalar_ok = scalar_replay_pass(
        b0_score["horizontal_velocity_rmse_mps"],
        b0_score["horizontal_velocity_p95_mps"],
        b0_score["best_lag_s"],
        c0_score["horizontal_velocity_rmse_mps"],
        c0_score["horizontal_velocity_p95_mps"],
        c0_score["best_lag_s"],
    )
    c0_material = parent.material_recovery_pass(
        coverage_ratio=float(c0_score["coverage_ratio_vs_b0"]),
        rmse_ratio=float(c0_score["rmse_ratio_vs_b0"]),
        p95_mps=float(c0_score["horizontal_velocity_p95_mps"]),
        best_lag_s=float(c0_score["best_lag_s"]),
        worst_block_rmse_mps=float(c0_score["worst_block_rmse_mps"]),
    )
    c0_score["material_recovery_pass"] = c0_material
    if not scalar_ok or not c0_material:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "held_out_accessed": False,
            "b0_replay": replay,
            "scores": {"B0": b0_score, "C0": c0_score},
            "conclusion": PROVENANCE_MISMATCH,
        }

    subchannels = build_subchannel_branches(episode_root, runtime)
    scores: dict[str, dict[str, Any]] = {"B0": b0_score, "C0": c0_score}
    for name in ("CT0", "CR0"):
        score = parent.score_branch(subchannels["branches"][name], truth, baseline_count)
        rmse = score.get("horizontal_velocity_rmse_mps")
        score["material_recovery_pass"] = parent.material_recovery_pass(
            coverage_ratio=float(score["coverage_ratio_vs_b0"]),
            rmse_ratio=float(score["rmse_ratio_vs_b0"]) if score.get("rmse_ratio_vs_b0") is not None else None,
            p95_mps=float(score["horizontal_velocity_p95_mps"]) if score.get("horizontal_velocity_p95_mps") is not None else None,
            best_lag_s=float(score["best_lag_s"]) if score.get("best_lag_s") is not None else None,
            worst_block_rmse_mps=float(score["worst_block_rmse_mps"]) if score.get("worst_block_rmse_mps") is not None else None,
        )
        score["recovery_fraction_toward_c0"] = (
            recovery_fraction(B0_EXPECTED_RMSE, float(rmse), C0_EXPECTED_RMSE)
            if rmse is not None
            else None
        )
        scores[name] = score

    conclusion = classify(
        True,
        bool(scores["CT0"]["material_recovery_pass"]),
        bool(scores["CR0"]["material_recovery_pass"]),
    )
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_usage": "offline oracle only after B0 runtime cohort freeze",
        "held_out_accessed": False,
        "b0_replay": replay,
        "full_camera_oracle_failure_counts": full["failures"],
        "subchannel_failure_counts": subchannels["failures"],
        "branch_semantics": {
            "B0": "runtime tracked correspondence + runtime camera motion + current relative PnP geometry",
            "CT0": "physical camera translation displacement only, re-anchored to B0 current camera; runtime camera rotations retained",
            "CR0": "physical camera relative rotation only, re-anchored to B0 current camera attitude; runtime camera positions retained",
            "C0": "committed full physical camera-motion oracle reference",
        },
        "scores": scores,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnose tracked optical-flow camera translation vs attitude error.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["conclusion"] != PROVENANCE_MISMATCH else 2


if __name__ == "__main__":
    raise SystemExit(main())
