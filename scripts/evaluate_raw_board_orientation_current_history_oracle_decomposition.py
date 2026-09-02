#!/usr/bin/env python3
"""Decompose raw Board-orientation error into current-anchor and historical-sample contributions."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_joint_visual_twist_error_source_oracle import GroundTruthPose
from evaluate_raw_image_multiframe_planar_board_twist import load_static_config, numeric_summary
import evaluate_visual_inertial_historical_camera_relative_rotation as vi0
import evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition as parent

PREDECESSOR_TOLERANCE_RAD = 1.0e-10
MATERIAL_RATIO_GATE = 0.75

FROZEN_ELIGIBLE_WINDOWS = 981
FROZEN_B0_ORIGINS = 977
FROZEN_B0_POOLED_RMSE_RAD = 0.004232124566851986
FROZEN_B0_OLDEST_RMSE_RAD = 0.004061139059675878
FROZEN_A0_POOLED_RMSE_RAD = 0.0017737367211176584
FROZEN_A0_OLDEST_RMSE_RAD = 0.00258873682234802

PROVENANCE_MISMATCH = "RAW_BOARD_ORIENTATION_CURRENT_HISTORY_ORACLE_PROVENANCE_MISMATCH"
CURRENT_DOMINANT = "RAW_BOARD_ORIENTATION_CURRENT_FRAME_ERROR_DOMINANT"
HISTORY_DOMINANT = "RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT"
BOTH_MATERIAL = "RAW_BOARD_ORIENTATION_CURRENT_AND_HISTORY_BOTH_MATERIAL"
INTERACTION_LIMITED = "RAW_BOARD_ORIENTATION_CURRENT_HISTORY_INTERACTION_LIMITED"


def _mixed_visual_rotations(
    raw_visual: Sequence[np.ndarray],
    ideal_visual: Sequence[np.ndarray],
    *,
    ideal_current: bool,
    ideal_history: bool,
) -> list[np.ndarray] | None:
    """Build one-factor-at-a-time visual-orientation factors without mutating source frames."""
    if len(raw_visual) < 2 or len(raw_visual) != len(ideal_visual):
        return None
    mixed: list[np.ndarray] = []
    last_index = len(raw_visual) - 1
    for index, (raw, ideal) in enumerate(zip(raw_visual, ideal_visual)):
        use_ideal = ideal_current if index == last_index else ideal_history
        value = np.asarray(ideal if use_ideal else raw, dtype=np.float64).reshape(3, 3)
        if not vi0.is_proper_rotation(value):
            return None
        mixed.append(value.copy())
    return mixed


def build_oracle_branches(
    families: dict[str, Any],
    deck_truth: Sequence[GroundTruthPose],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    """Build C0/H0/A0 on the exact frozen P0/G2 VI0 cohort."""
    c0_windows = []
    h0_windows = []
    a0_windows = []
    c0_residuals: list[float] = []
    h0_residuals: list[float] = []
    a0_residuals: list[float] = []
    gt_support_rejected = 0
    construction_rejected = 0

    for p0_window, g2_window in zip(families["p0_windows"], families["g2_windows"]):
        factors = parent._gt_rotation_factors(
            p0_window,
            deck_truth,
            uav_truth,
            camera_translation_frd_m,
            camera_orientation_wxyz,
        )
        raw_visual = parent._raw_visual_rotations(p0_window)
        g2_relative = parent._g2_relatives(g2_window)
        if factors is None:
            gt_support_rejected += 1
            continue
        if raw_visual is None or g2_relative is None:
            construction_rejected += 1
            continue

        ideal_visual, _gt_camera_relative, _gt_deck_relative = factors
        c0_visual = _mixed_visual_rotations(
            raw_visual, ideal_visual, ideal_current=True, ideal_history=False
        )
        h0_visual = _mixed_visual_rotations(
            raw_visual, ideal_visual, ideal_current=False, ideal_history=True
        )
        a0_visual = _mixed_visual_rotations(
            raw_visual, ideal_visual, ideal_current=True, ideal_history=True
        )
        if c0_visual is None or h0_visual is None or a0_visual is None:
            construction_rejected += 1
            continue

        c0 = parent.build_fitted_branch(p0_window, c0_visual, g2_relative)
        h0 = parent.build_fitted_branch(p0_window, h0_visual, g2_relative)
        a0 = parent.build_fitted_branch(p0_window, a0_visual, g2_relative)
        if c0 is None or h0 is None or a0 is None:
            construction_rejected += 1
            continue

        c0_windows.append(c0.window)
        h0_windows.append(h0.window)
        a0_windows.append(a0.window)
        c0_residuals.extend(c0.fit_residual_rad)
        h0_residuals.extend(h0.fit_residual_rad)
        a0_residuals.extend(a0.fit_residual_rad)

    return {
        "c0_windows": c0_windows,
        "h0_windows": h0_windows,
        "a0_windows": a0_windows,
        "gt_support_rejected_origin_count": gt_support_rejected,
        "construction_rejected_origin_count": construction_rejected,
        "c0_fit_residual_rad": numeric_summary(c0_residuals),
        "h0_fit_residual_rad": numeric_summary(h0_residuals),
        "a0_fit_residual_rad": numeric_summary(a0_residuals),
    }


def predecessor_reproduction_pass(families: dict[str, Any], source_score: dict[str, Any]) -> bool:
    """Require exact reproduction of the frozen failed VI0 design cohort before using any oracle."""
    return bool(
        vi0.predecessor_provenance_pass(families)
        and vi0.runtime_support_pass(families)
        and int(families["eligible_runtime_window_count"]) == FROZEN_ELIGIBLE_WINDOWS
        and int(families["vi0_origin_count"]) == FROZEN_B0_ORIGINS
        and abs(float(source_score["vi0_pooled_relative_rotation_error_rad"]["rmse"]) - FROZEN_B0_POOLED_RMSE_RAD)
        <= PREDECESSOR_TOLERANCE_RAD
        and abs(float(source_score["vi0_oldest_relative_rotation_error_rad"]["rmse"]) - FROZEN_B0_OLDEST_RMSE_RAD)
        <= PREDECESSOR_TOLERANCE_RAD
    )


def positive_control_pass(a0_score: dict[str, Any], source_score: dict[str, Any]) -> bool:
    """Require A0 to reproduce the prior V0 all-ideal-visual positive control exactly."""
    if not parent.branch_invariants_pass(a0_score):
        return False
    a0_pooled = a0_score["pooled_relative_rotation_error_rad"]
    a0_oldest = a0_score["oldest_relative_rotation_error_rad"]
    b0_pooled = source_score["vi0_pooled_relative_rotation_error_rad"]
    b0_oldest = source_score["vi0_oldest_relative_rotation_error_rad"]
    return bool(
        int(a0_score["valid_origin_count"]) == FROZEN_B0_ORIGINS
        and abs(float(a0_pooled["rmse"]) - FROZEN_A0_POOLED_RMSE_RAD) <= PREDECESSOR_TOLERANCE_RAD
        and abs(float(a0_oldest["rmse"]) - FROZEN_A0_OLDEST_RMSE_RAD) <= PREDECESSOR_TOLERANCE_RAD
        and float(a0_pooled["rmse"]) <= MATERIAL_RATIO_GATE * float(b0_pooled["rmse"])
        and float(a0_oldest["rmse"]) <= MATERIAL_RATIO_GATE * float(b0_oldest["rmse"])
        and float(a0_pooled["p95"]) <= float(b0_pooled["p95"])
    )


def material_recovery_pass(branch_score: dict[str, Any], source_score: dict[str, Any]) -> bool:
    """Apply the inherited 0.75xB0 diagnosis gate to C0 or H0."""
    return parent.material_recovery_pass(branch_score, source_score)


def classify(predecessor_pass: bool, a0_pass: bool, c0_material: bool, h0_material: bool) -> str:
    if not predecessor_pass or not a0_pass:
        return PROVENANCE_MISMATCH
    if c0_material and not h0_material:
        return CURRENT_DOMINANT
    if h0_material and not c0_material:
        return HISTORY_DOMINANT
    if c0_material and h0_material:
        return BOTH_MATERIAL
    return INTERACTION_LIMITED


def _ratio(numerator: Any, denominator: Any) -> float | None:
    return parent._ratio(numerator, denominator)


def evaluate(episode_root: Path) -> dict[str, Any]:
    families = vi0.runtime_families(episode_root)
    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "history_window_s": 0.15,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "predecessor_tolerance_rad": PREDECESSOR_TOLERANCE_RAD,
            "branches": {
                "B0": "raw historical + raw current Board orientation, frozen failed VI0",
                "C0": "raw historical + ideal current Board orientation",
                "H0": "ideal historical + raw current Board orientation",
                "A0": "ideal historical + ideal current Board orientation",
            },
        },
        "runtime_source": {
            key: value
            for key, value in families.items()
            if key not in ("p0_windows", "g2_windows", "vi0_windows")
        },
        "ca_solver_accessed": False,
        "held_out_accessed": False,
        "ground_truth_usage": (
            "runtime P0/G2/VI0 families are complete before GT load; GT is used only for explicit C0/H0/A0 Board-orientation oracle factors and physical scoring"
        ),
    }

    if not vi0.predecessor_provenance_pass(families) or not vi0.runtime_support_pass(families):
        result["predecessor_reproduction_pass"] = False
        result["a0_positive_control_pass"] = False
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    deck_truth, uav_truth = parent.load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    source_score = vi0.score_relative_attitude_source(
        families,
        uav_truth,
        camera_translation,
        camera_orientation,
    )
    predecessor_pass = predecessor_reproduction_pass(families, source_score)
    result["predecessor_source_score"] = source_score
    result["predecessor_reproduction_pass"] = predecessor_pass
    if not predecessor_pass:
        result["a0_positive_control_pass"] = False
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    branches = build_oracle_branches(
        families,
        deck_truth,
        uav_truth,
        camera_translation,
        camera_orientation,
    )
    branch_scores = {
        "C0": parent.score_branch_windows(
            families["p0_windows"], branches["c0_windows"], uav_truth, camera_translation, camera_orientation
        ),
        "H0": parent.score_branch_windows(
            families["p0_windows"], branches["h0_windows"], uav_truth, camera_translation, camera_orientation
        ),
        "A0": parent.score_branch_windows(
            families["p0_windows"], branches["a0_windows"], uav_truth, camera_translation, camera_orientation
        ),
    }
    result["oracle_build"] = {
        key: value for key, value in branches.items() if key not in ("c0_windows", "h0_windows", "a0_windows")
    }
    result["branch_scores"] = branch_scores

    a0_pass = positive_control_pass(branch_scores["A0"], source_score)
    result["a0_positive_control_pass"] = a0_pass
    if not a0_pass:
        result["gates"] = {
            "c0_material_recovery": False,
            "h0_material_recovery": False,
        }
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    c0_material = material_recovery_pass(branch_scores["C0"], source_score)
    h0_material = material_recovery_pass(branch_scores["H0"], source_score)
    result["gates"] = {
        "c0_material_recovery": c0_material,
        "h0_material_recovery": h0_material,
    }
    result["diagnostic_ratios"] = {
        "c0_to_b0_pooled_rmse": _ratio(
            branch_scores["C0"]["pooled_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_pooled_relative_rotation_error_rad"]["rmse"],
        ),
        "c0_to_b0_oldest_rmse": _ratio(
            branch_scores["C0"]["oldest_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_oldest_relative_rotation_error_rad"]["rmse"],
        ),
        "h0_to_b0_pooled_rmse": _ratio(
            branch_scores["H0"]["pooled_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_pooled_relative_rotation_error_rad"]["rmse"],
        ),
        "h0_to_b0_oldest_rmse": _ratio(
            branch_scores["H0"]["oldest_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_oldest_relative_rotation_error_rad"]["rmse"],
        ),
        "a0_to_b0_pooled_rmse": _ratio(
            branch_scores["A0"]["pooled_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_pooled_relative_rotation_error_rad"]["rmse"],
        ),
        "a0_to_b0_oldest_rmse": _ratio(
            branch_scores["A0"]["oldest_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_oldest_relative_rotation_error_rad"]["rmse"],
        ),
    }
    result["conclusion"] = classify(predecessor_pass, a0_pass, c0_material, h0_material)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
