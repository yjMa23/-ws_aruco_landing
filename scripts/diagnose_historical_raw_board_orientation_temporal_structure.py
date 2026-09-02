#!/usr/bin/env python3
"""Diagnose temporal structure of historical raw Planar-Board orientation error."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_joint_visual_twist_error_source_oracle import GroundTruthPose
from evaluate_joint_image_space_planar_board_pose_twist import so3_exp
from evaluate_raw_image_multiframe_planar_board_twist import load_static_config, numeric_summary
import evaluate_raw_board_orientation_current_history_oracle_decomposition as current_history
import evaluate_visual_inertial_historical_camera_relative_rotation as vi0
import evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition as parent

PREDECESSOR_TOLERANCE_RAD = 1.0e-10
MATERIAL_RATIO_GATE = 0.75
FROZEN_ELIGIBLE_WINDOWS = 981
FROZEN_B0_ORIGINS = 977
FROZEN_B0_POOLED_RMSE_RAD = 0.004232124566851986
FROZEN_B0_OLDEST_RMSE_RAD = 0.004061139059675878
FROZEN_H0_POOLED_RMSE_RAD = 0.0025370609131887415
FROZEN_H0_OLDEST_RMSE_RAD = 0.0029772256547242015

PROVENANCE_MISMATCH = "HISTORICAL_RAW_BOARD_ORIENTATION_TEMPORAL_STRUCTURE_PROVENANCE_MISMATCH"
COMMON_MODE_MATERIAL = "HISTORICAL_RAW_BOARD_ORIENTATION_COMMON_MODE_BIAS_MATERIAL"
LINEAR_DRIFT_MATERIAL = "HISTORICAL_RAW_BOARD_ORIENTATION_LINEAR_DRIFT_MATERIAL"
FRAMEWISE_DIFFERENTIAL_DOMINANT = "HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT"


def orientation_residual(ideal_rotation: np.ndarray, raw_rotation: np.ndarray) -> np.ndarray | None:
    """Return Log(R_ideal^T R_raw), the right-multiplicative raw orientation residual."""
    ideal = np.asarray(ideal_rotation, dtype=np.float64).reshape(3, 3)
    raw = np.asarray(raw_rotation, dtype=np.float64).reshape(3, 3)
    if not vi0.is_proper_rotation(ideal) or not vi0.is_proper_rotation(raw):
        return None
    try:
        value = vi0.so3_log(ideal.T @ raw)
    except ValueError:
        return None
    return value if np.all(np.isfinite(value)) else None


def historical_residual_sequence(
    raw_visual: Sequence[np.ndarray],
    ideal_visual: Sequence[np.ndarray],
    sample_times_s: Sequence[float],
) -> tuple[np.ndarray, np.ndarray] | None:
    """Return historical frame ages and right-multiplicative residual vectors."""
    if len(raw_visual) < 3 or len(raw_visual) != len(ideal_visual) or len(raw_visual) != len(sample_times_s):
        return None
    current_time = float(sample_times_s[-1])
    ages: list[float] = []
    residuals: list[np.ndarray] = []
    for raw, ideal, time_s in zip(raw_visual[:-1], ideal_visual[:-1], sample_times_s[:-1]):
        age = current_time - float(time_s)
        residual = orientation_residual(ideal, raw)
        if not math.isfinite(age) or age <= 0.0 or residual is None:
            return None
        ages.append(age)
        residuals.append(residual)
    if len(residuals) < 2:
        return None
    return np.asarray(ages, dtype=np.float64), np.asarray(residuals, dtype=np.float64)


def common_bias_corrected_visuals(
    raw_visual: Sequence[np.ndarray],
    ideal_visual: Sequence[np.ndarray],
) -> list[np.ndarray] | None:
    """Remove the exact per-window mean historical GT residual; keep the current raw factor unchanged."""
    times = tuple(float(index) for index in range(len(raw_visual)))
    sequence = historical_residual_sequence(raw_visual, ideal_visual, times)
    if sequence is None:
        return None
    _ages, residuals = sequence
    bias = np.mean(residuals, axis=0)
    if not np.all(np.isfinite(bias)):
        return None
    correction = so3_exp(-bias)
    corrected: list[np.ndarray] = []
    for raw in raw_visual[:-1]:
        value = np.asarray(raw, dtype=np.float64).reshape(3, 3) @ correction
        if not vi0.is_proper_rotation(value):
            return None
        corrected.append(value)
    current = np.asarray(raw_visual[-1], dtype=np.float64).reshape(3, 3)
    if not vi0.is_proper_rotation(current):
        return None
    corrected.append(current.copy())
    return corrected


def linear_drift_corrected_visuals(
    raw_visual: Sequence[np.ndarray],
    ideal_visual: Sequence[np.ndarray],
    sample_times_s: Sequence[float],
) -> list[np.ndarray] | None:
    """Remove unweighted per-window linear-in-age historical GT residual; keep current raw unchanged."""
    sequence = historical_residual_sequence(raw_visual, ideal_visual, sample_times_s)
    if sequence is None:
        return None
    ages, residuals = sequence
    if float(np.max(ages) - np.min(ages)) <= 1.0e-12:
        return None
    design = np.column_stack((np.ones_like(ages), ages))
    try:
        coefficients, _residuals, rank, _singular = np.linalg.lstsq(design, residuals, rcond=None)
    except np.linalg.LinAlgError:
        return None
    if rank < 2 or not np.all(np.isfinite(coefficients)):
        return None
    fitted = design @ coefficients
    corrected: list[np.ndarray] = []
    for raw, residual_hat in zip(raw_visual[:-1], fitted):
        value = np.asarray(raw, dtype=np.float64).reshape(3, 3) @ so3_exp(-residual_hat)
        if not vi0.is_proper_rotation(value):
            return None
        corrected.append(value)
    current = np.asarray(raw_visual[-1], dtype=np.float64).reshape(3, 3)
    if not vi0.is_proper_rotation(current):
        return None
    corrected.append(current.copy())
    return corrected


def _pearson(x: Sequence[float], y: Sequence[float]) -> float | None:
    x_array = np.asarray(x, dtype=np.float64)
    y_array = np.asarray(y, dtype=np.float64)
    if x_array.size < 2 or x_array.shape != y_array.shape or not np.all(np.isfinite(x_array)) or not np.all(np.isfinite(y_array)):
        return None
    x_centered = x_array - np.mean(x_array)
    y_centered = y_array - np.mean(y_array)
    denominator = float(np.linalg.norm(x_centered) * np.linalg.norm(y_centered))
    if denominator <= 0.0:
        return None
    return float(np.dot(x_centered, y_centered) / denominator)


def residual_structure_summary(sequences: Sequence[tuple[np.ndarray, np.ndarray]]) -> dict[str, Any]:
    """Summarize age, common/differential energy, and adjacent residual persistence."""
    ages_all: list[float] = []
    magnitudes_all: list[float] = []
    oldest: list[float] = []
    recent: list[float] = []
    common_norms: list[float] = []
    differential_norms: list[float] = []
    common_energies: list[float] = []
    differential_energies: list[float] = []
    common_fractions: list[float] = []
    adjacent_norms: list[float] = []
    adjacent_cosines: list[float] = []
    adjacent_first: list[list[float]] = [[], [], []]
    adjacent_second: list[list[float]] = [[], [], []]

    for ages, residuals in sequences:
        norms = np.linalg.norm(residuals, axis=1)
        ages_all.extend(float(value) for value in ages)
        magnitudes_all.extend(float(value) for value in norms)
        oldest.append(float(norms[0]))
        recent.append(float(norms[-1]))

        common = np.mean(residuals, axis=0)
        differential = residuals - common
        common_energy = float(np.dot(common, common))
        differential_energy = float(np.mean(np.sum(differential * differential, axis=1)))
        total_energy = common_energy + differential_energy
        common_norms.append(float(np.linalg.norm(common)))
        differential_norms.extend(float(value) for value in np.linalg.norm(differential, axis=1))
        common_energies.append(common_energy)
        differential_energies.append(differential_energy)
        if total_energy > 0.0:
            common_fractions.append(common_energy / total_energy)

        for first, second in zip(residuals[:-1], residuals[1:]):
            delta = second - first
            adjacent_norms.append(float(np.linalg.norm(delta)))
            for axis in range(3):
                adjacent_first[axis].append(float(first[axis]))
                adjacent_second[axis].append(float(second[axis]))
            denominator = float(np.linalg.norm(first) * np.linalg.norm(second))
            if denominator > 0.0:
                adjacent_cosines.append(float(np.dot(first, second) / denominator))

    return {
        "historical_sample_count": len(magnitudes_all),
        "window_count": len(sequences),
        "age_s": numeric_summary(ages_all),
        "residual_magnitude_rad": numeric_summary(magnitudes_all),
        "age_vs_residual_magnitude_pearson": _pearson(ages_all, magnitudes_all),
        "oldest_residual_magnitude_rad": numeric_summary(oldest),
        "most_recent_historical_residual_magnitude_rad": numeric_summary(recent),
        "common_mode_norm_rad": numeric_summary(common_norms),
        "differential_norm_rad": numeric_summary(differential_norms),
        "common_energy_rad2": numeric_summary(common_energies),
        "differential_energy_rad2": numeric_summary(differential_energies),
        "common_energy_fraction": numeric_summary(common_fractions),
        "adjacent_pair_count": len(adjacent_norms),
        "adjacent_increment_norm_rad": numeric_summary(adjacent_norms),
        "adjacent_component_lag1_pearson": {
            axis: _pearson(adjacent_first[index], adjacent_second[index])
            for index, axis in enumerate(("x", "y", "z"))
        },
        "adjacent_residual_cosine_similarity": numeric_summary(adjacent_cosines),
    }


def build_oracle_branches_and_structure(
    families: dict[str, Any],
    deck_truth: Sequence[GroundTruthPose],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    ocb_windows = []
    old_windows = []
    h0_windows = []
    ocb_fit_residuals: list[float] = []
    old_fit_residuals: list[float] = []
    h0_fit_residuals: list[float] = []
    sequences: list[tuple[np.ndarray, np.ndarray]] = []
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
        sample_times = [float(frame.sample_time_s) for frame in p0_window.frames]
        sequence = historical_residual_sequence(raw_visual, ideal_visual, sample_times)
        ocb_visual = common_bias_corrected_visuals(raw_visual, ideal_visual)
        old_visual = linear_drift_corrected_visuals(raw_visual, ideal_visual, sample_times)
        h0_visual = current_history._mixed_visual_rotations(
            raw_visual, ideal_visual, ideal_current=False, ideal_history=True
        )
        if sequence is None or ocb_visual is None or old_visual is None or h0_visual is None:
            construction_rejected += 1
            continue

        ocb = parent.build_fitted_branch(p0_window, ocb_visual, g2_relative)
        old = parent.build_fitted_branch(p0_window, old_visual, g2_relative)
        h0 = parent.build_fitted_branch(p0_window, h0_visual, g2_relative)
        if ocb is None or old is None or h0 is None:
            construction_rejected += 1
            continue

        sequences.append(sequence)
        ocb_windows.append(ocb.window)
        old_windows.append(old.window)
        h0_windows.append(h0.window)
        ocb_fit_residuals.extend(ocb.fit_residual_rad)
        old_fit_residuals.extend(old.fit_residual_rad)
        h0_fit_residuals.extend(h0.fit_residual_rad)

    return {
        "ocb_windows": ocb_windows,
        "old_windows": old_windows,
        "h0_windows": h0_windows,
        "gt_support_rejected_origin_count": gt_support_rejected,
        "construction_rejected_origin_count": construction_rejected,
        "residual_structure": residual_structure_summary(sequences),
        "ocb_fit_residual_rad": numeric_summary(ocb_fit_residuals),
        "old_fit_residual_rad": numeric_summary(old_fit_residuals),
        "h0_fit_residual_rad": numeric_summary(h0_fit_residuals),
    }


def predecessor_reproduction_pass(families: dict[str, Any], source_score: dict[str, Any]) -> bool:
    return bool(
        current_history.predecessor_reproduction_pass(families, source_score)
        and int(families["eligible_runtime_window_count"]) == FROZEN_ELIGIBLE_WINDOWS
        and int(families["vi0_origin_count"]) == FROZEN_B0_ORIGINS
    )


def h0_positive_control_pass(h0_score: dict[str, Any], source_score: dict[str, Any]) -> bool:
    if not parent.branch_invariants_pass(h0_score):
        return False
    pooled = h0_score["pooled_relative_rotation_error_rad"]
    oldest = h0_score["oldest_relative_rotation_error_rad"]
    return bool(
        int(h0_score["valid_origin_count"]) == FROZEN_B0_ORIGINS
        and abs(float(pooled["rmse"]) - FROZEN_H0_POOLED_RMSE_RAD) <= PREDECESSOR_TOLERANCE_RAD
        and abs(float(oldest["rmse"]) - FROZEN_H0_OLDEST_RMSE_RAD) <= PREDECESSOR_TOLERANCE_RAD
        and parent.material_recovery_pass(h0_score, source_score)
    )


def material_recovery_pass(branch_score: dict[str, Any], source_score: dict[str, Any]) -> bool:
    return parent.material_recovery_pass(branch_score, source_score)


def classify(predecessor_pass: bool, h0_pass: bool, ocb_material: bool, old_material: bool) -> str:
    if not predecessor_pass or not h0_pass:
        return PROVENANCE_MISMATCH
    if ocb_material:
        return COMMON_MODE_MATERIAL
    if old_material:
        return LINEAR_DRIFT_MATERIAL
    return FRAMEWISE_DIFFERENTIAL_DOMINANT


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
                "B0": "raw historical + raw current Board orientation",
                "OCB": "per-window mean historical GT residual removed; current Board orientation remains raw",
                "OLD": "per-window unweighted linear-in-age historical GT residual removed; current remains raw",
                "H0": "ideal historical + raw current Board orientation",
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
            "runtime P0/G2/VI0 families are complete before GT load; GT is used only for explicit historical Board-orientation residual/oracle construction and physical scoring"
        ),
    }

    if not vi0.predecessor_provenance_pass(families) or not vi0.runtime_support_pass(families):
        result["predecessor_reproduction_pass"] = False
        result["h0_positive_control_pass"] = False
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
        result["h0_positive_control_pass"] = False
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    branches = build_oracle_branches_and_structure(
        families,
        deck_truth,
        uav_truth,
        camera_translation,
        camera_orientation,
    )
    result["oracle_build"] = {
        key: value for key, value in branches.items() if key not in ("ocb_windows", "old_windows", "h0_windows")
    }
    if (
        int(branches["gt_support_rejected_origin_count"]) != 0
        or int(branches["construction_rejected_origin_count"]) != 0
        or len(branches["ocb_windows"]) != FROZEN_B0_ORIGINS
        or len(branches["old_windows"]) != FROZEN_B0_ORIGINS
        or len(branches["h0_windows"]) != FROZEN_B0_ORIGINS
    ):
        result["h0_positive_control_pass"] = False
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    branch_scores = {
        "OCB": parent.score_branch_windows(
            families["p0_windows"], branches["ocb_windows"], uav_truth, camera_translation, camera_orientation
        ),
        "OLD": parent.score_branch_windows(
            families["p0_windows"], branches["old_windows"], uav_truth, camera_translation, camera_orientation
        ),
        "H0": parent.score_branch_windows(
            families["p0_windows"], branches["h0_windows"], uav_truth, camera_translation, camera_orientation
        ),
    }
    result["branch_scores"] = branch_scores

    h0_pass = h0_positive_control_pass(branch_scores["H0"], source_score)
    result["h0_positive_control_pass"] = h0_pass
    if not h0_pass:
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    ocb_material = material_recovery_pass(branch_scores["OCB"], source_score)
    old_material = material_recovery_pass(branch_scores["OLD"], source_score)
    result["gates"] = {
        "ocb_material_recovery": ocb_material,
        "old_material_recovery": old_material,
    }
    result["diagnostic_ratios"] = {
        branch.lower() + "_to_b0_pooled_rmse": _ratio(
            branch_scores[branch]["pooled_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_pooled_relative_rotation_error_rad"]["rmse"],
        )
        for branch in ("OCB", "OLD", "H0")
    }
    result["diagnostic_ratios"].update(
        {
            branch.lower() + "_to_b0_oldest_rmse": _ratio(
                branch_scores[branch]["oldest_relative_rotation_error_rad"]["rmse"],
                source_score["vi0_oldest_relative_rotation_error_rad"]["rmse"],
            )
            for branch in ("OCB", "OLD", "H0")
        }
    )
    result["conclusion"] = classify(predecessor_pass, h0_pass, ocb_material, old_material)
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
