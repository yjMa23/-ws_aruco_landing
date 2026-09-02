#!/usr/bin/env python3
"""Diagnose the failed VI0 historical relative-rotation architecture with frozen offline oracles."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np
from scipy.optimize import least_squares

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    camera_relative_init,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
    replace_camera_pose,
)
from diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle import RuntimeWindow
from evaluate_joint_image_space_planar_board_pose_twist import so3_exp
from evaluate_raw_image_multiframe_planar_board_twist import (
    load_static_config,
    numeric_summary,
    quaternion_to_rotation_matrix,
)
import evaluate_visual_inertial_historical_camera_relative_rotation as vi0
from evaluate_vehicle_attitude_historical_relative_attitude_ca import rotation_geodesic

PREDECESSOR_TOLERANCE_RAD = 1.0e-10
S0_SANITY_GATE_RAD = 1.0e-8
MATERIAL_RATIO_GATE = 0.75
SOURCE_COVERAGE_GATE = 0.99
ANCHOR_MISMATCH_GATE_RAD = 1.0e-12

FROZEN_ELIGIBLE_WINDOWS = 981
FROZEN_B0_ORIGINS = 977
FROZEN_B0_POOLED_RMSE_RAD = 0.004232124566851986
FROZEN_B0_OLDEST_RMSE_RAD = 0.004061139059675878
FROZEN_P0_POOLED_RMSE_RAD = 0.002080626340916066
FROZEN_P0_OLDEST_RMSE_RAD = 0.0030109228373392813

PROVENANCE_MISMATCH = "VISUAL_INERTIAL_ORACLE_DECOMPOSITION_PROVENANCE_MISMATCH"
GEOMETRY_INCONSISTENT = "VISUAL_INERTIAL_ORACLE_DECOMPOSITION_GEOMETRY_INCONSISTENT"
MODEL_LIMITED = "VISUAL_INERTIAL_CONSTANT_DECK_RATE_MODEL_LIMITED"
G2_DOMINANT = "VISUAL_INERTIAL_G2_RELATIVE_MOTION_ERROR_DOMINANT"
VISUAL_DOMINANT = "VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT"
BOTH_MATERIAL = "VISUAL_INERTIAL_G2_AND_RAW_BOARD_ERRORS_BOTH_MATERIAL"
DISTRIBUTED = "VISUAL_INERTIAL_INPUT_INTERACTION_OR_DISTRIBUTED_ERROR_LIMITED"


@dataclass(frozen=True)
class BranchBuild:
    window: RuntimeWindow
    fit_residual_rad: tuple[float, ...]


def _fit_constant_deck_rate(
    dt_values: Sequence[float],
    deck_observations: Sequence[np.ndarray],
) -> tuple[np.ndarray | None, tuple[float, ...] | None]:
    if len(dt_values) < 2 or len(dt_values) != len(deck_observations):
        return None, None

    def residual(values: Sequence[float]) -> np.ndarray:
        omega = np.asarray(values, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(omega)):
            return np.full(3 * len(dt_values), 1.0e6, dtype=np.float64)
        parts: list[np.ndarray] = []
        try:
            for dt_s, observed in zip(dt_values, deck_observations):
                predicted = so3_exp(omega * float(dt_s))
                parts.append(vi0.so3_log(predicted.T @ observed))
        except ValueError:
            return np.full(3 * len(dt_values), 1.0e6, dtype=np.float64)
        return np.concatenate(parts)

    try:
        result = least_squares(
            residual,
            np.zeros(3, dtype=np.float64),
            method="trf",
            loss="linear",
            xtol=1.0e-12,
            ftol=1.0e-12,
            gtol=1.0e-12,
        )
    except (ValueError, RuntimeError):
        return None, None
    omega = np.asarray(result.x, dtype=np.float64).reshape(3)
    if not result.success or not np.all(np.isfinite(omega)):
        return None, None
    residual_matrix = residual(omega).reshape(-1, 3)
    if not np.all(np.isfinite(residual_matrix)):
        return None, None
    return omega, tuple(float(np.linalg.norm(row)) for row in residual_matrix)


def build_fitted_branch(
    p0_window: RuntimeWindow,
    visual_rotations: Sequence[np.ndarray],
    camera_relatives: Sequence[np.ndarray],
) -> BranchBuild | None:
    if len(p0_window.frames) < 3:
        return None
    if len(visual_rotations) != len(p0_window.frames) or len(camera_relatives) != len(p0_window.frames) - 1:
        return None
    current_time = float(p0_window.frames[-1].sample_time_s)
    current_visual = np.asarray(visual_rotations[-1], dtype=np.float64).reshape(3, 3)
    if not vi0.is_proper_rotation(current_visual):
        return None

    dt_values: list[float] = []
    deck_observations: list[np.ndarray] = []
    for frame, visual, camera_relative in zip(
        p0_window.frames[:-1], visual_rotations[:-1], camera_relatives
    ):
        dt_s = current_time - float(frame.sample_time_s)
        visual_matrix = np.asarray(visual, dtype=np.float64).reshape(3, 3)
        relative_matrix = np.asarray(camera_relative, dtype=np.float64).reshape(3, 3)
        if (
            not math.isfinite(dt_s)
            or dt_s <= 0.0
            or not vi0.is_proper_rotation(visual_matrix)
            or not vi0.is_proper_rotation(relative_matrix)
        ):
            return None
        deck_observation = visual_matrix.T @ relative_matrix @ current_visual
        if not vi0.is_proper_rotation(deck_observation):
            return None
        dt_values.append(dt_s)
        deck_observations.append(deck_observation)

    omega, residuals = _fit_constant_deck_rate(dt_values, deck_observations)
    if omega is None or residuals is None:
        return None

    current_p0 = p0_window.frames[-1]
    current_rotation = np.asarray(current_p0.rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    rebuilt = []
    for frame, visual, dt_s in zip(p0_window.frames[:-1], visual_rotations[:-1], dt_values):
        visual_matrix = np.asarray(visual, dtype=np.float64).reshape(3, 3)
        deck_relative = so3_exp(omega * dt_s)
        camera_relative = visual_matrix @ deck_relative @ current_visual.T
        if not vi0.is_proper_rotation(camera_relative):
            return None
        historical_rotation = current_rotation @ camera_relative.T
        if not vi0.is_proper_rotation(historical_rotation):
            return None
        rebuilt.append(replace_camera_pose(frame, frame.camera_position_ned, historical_rotation))
    rebuilt.append(current_p0)
    candidate = RuntimeWindow(p0_window.sample_time_s, tuple(rebuilt))
    if rotation_geodesic(candidate.frames[-1].rotation_ned_camera, current_rotation) > ANCHOR_MISMATCH_GATE_RAD:
        return None
    return BranchBuild(candidate, residuals)


def build_exact_branch(
    p0_window: RuntimeWindow,
    ideal_visual_rotations: Sequence[np.ndarray],
    deck_relatives: Sequence[np.ndarray],
) -> RuntimeWindow | None:
    if len(ideal_visual_rotations) != len(p0_window.frames) or len(deck_relatives) != len(p0_window.frames) - 1:
        return None
    current_visual = np.asarray(ideal_visual_rotations[-1], dtype=np.float64).reshape(3, 3)
    current_rotation = np.asarray(p0_window.frames[-1].rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    if not vi0.is_proper_rotation(current_visual) or not vi0.is_proper_rotation(current_rotation):
        return None
    rebuilt = []
    for frame, visual, deck_relative in zip(
        p0_window.frames[:-1], ideal_visual_rotations[:-1], deck_relatives
    ):
        visual_matrix = np.asarray(visual, dtype=np.float64).reshape(3, 3)
        deck_matrix = np.asarray(deck_relative, dtype=np.float64).reshape(3, 3)
        if not vi0.is_proper_rotation(visual_matrix) or not vi0.is_proper_rotation(deck_matrix):
            return None
        camera_relative = visual_matrix @ deck_matrix @ current_visual.T
        if not vi0.is_proper_rotation(camera_relative):
            return None
        historical_rotation = current_rotation @ camera_relative.T
        rebuilt.append(replace_camera_pose(frame, frame.camera_position_ned, historical_rotation))
    rebuilt.append(p0_window.frames[-1])
    return RuntimeWindow(p0_window.sample_time_s, tuple(rebuilt))


def _gt_rotation_factors(
    p0_window: RuntimeWindow,
    deck_truth: Sequence[GroundTruthPose],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> tuple[list[np.ndarray], list[np.ndarray], list[np.ndarray]] | None:
    camera_rotations: list[np.ndarray] = []
    deck_rotations: list[np.ndarray] = []
    for frame in p0_window.frames:
        uav_pose = interpolate_ground_truth_pose(uav_truth, frame.sample_time_s)
        deck_pose = interpolate_ground_truth_pose(deck_truth, frame.sample_time_s)
        if uav_pose is None or deck_pose is None:
            return None
        _camera_position, camera_rotation = ground_truth_camera_pose(
            uav_pose, camera_translation_frd_m, camera_orientation_wxyz
        )
        deck_rotation = quaternion_to_rotation_matrix(deck_pose.orientation_wxyz)
        if not vi0.is_proper_rotation(camera_rotation) or not vi0.is_proper_rotation(deck_rotation):
            return None
        camera_rotations.append(camera_rotation)
        deck_rotations.append(deck_rotation)

    current_camera = camera_rotations[-1]
    current_deck = deck_rotations[-1]
    ideal_visual = [camera.T @ deck for camera, deck in zip(camera_rotations, deck_rotations)]
    camera_relatives = [camera.T @ current_camera for camera in camera_rotations[:-1]]
    deck_relatives = [deck.T @ current_deck for deck in deck_rotations[:-1]]
    return ideal_visual, camera_relatives, deck_relatives


def _g2_relatives(g2_window: RuntimeWindow) -> list[np.ndarray] | None:
    if len(g2_window.frames) < 2:
        return None
    current = np.asarray(g2_window.frames[-1].rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    if not vi0.is_proper_rotation(current):
        return None
    values = []
    for frame in g2_window.frames[:-1]:
        historical = np.asarray(frame.rotation_ned_camera, dtype=np.float64).reshape(3, 3)
        if not vi0.is_proper_rotation(historical):
            return None
        relative = historical.T @ current
        if not vi0.is_proper_rotation(relative):
            return None
        values.append(relative)
    return values


def _raw_visual_rotations(p0_window: RuntimeWindow) -> list[np.ndarray] | None:
    values = []
    try:
        for frame in p0_window.frames:
            values.append(vi0.recover_visual_board_rotation(frame))
    except ValueError:
        return None
    return values


def build_oracle_branches(
    families: dict[str, Any],
    deck_truth: Sequence[GroundTruthPose],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    g0_windows: list[RuntimeWindow] = []
    v0_windows: list[RuntimeWindow] = []
    m0_windows: list[RuntimeWindow] = []
    s0_windows: list[RuntimeWindow] = []
    g0_residuals: list[float] = []
    v0_residuals: list[float] = []
    m0_residuals: list[float] = []
    gt_support_rejected = 0
    construction_rejected = 0

    for p0_window, g2_window in zip(families["p0_windows"], families["g2_windows"]):
        factors = _gt_rotation_factors(
            p0_window,
            deck_truth,
            uav_truth,
            camera_translation_frd_m,
            camera_orientation_wxyz,
        )
        raw_visual = _raw_visual_rotations(p0_window)
        g2_relative = _g2_relatives(g2_window)
        if factors is None:
            gt_support_rejected += 1
            continue
        if raw_visual is None or g2_relative is None:
            construction_rejected += 1
            continue
        ideal_visual, gt_camera_relative, gt_deck_relative = factors
        g0 = build_fitted_branch(p0_window, raw_visual, gt_camera_relative)
        v0 = build_fitted_branch(p0_window, ideal_visual, g2_relative)
        m0 = build_fitted_branch(p0_window, ideal_visual, gt_camera_relative)
        s0 = build_exact_branch(p0_window, ideal_visual, gt_deck_relative)
        if g0 is None or v0 is None or m0 is None or s0 is None:
            construction_rejected += 1
            continue
        g0_windows.append(g0.window)
        v0_windows.append(v0.window)
        m0_windows.append(m0.window)
        s0_windows.append(s0)
        g0_residuals.extend(g0.fit_residual_rad)
        v0_residuals.extend(v0.fit_residual_rad)
        m0_residuals.extend(m0.fit_residual_rad)

    return {
        "g0_windows": g0_windows,
        "v0_windows": v0_windows,
        "m0_windows": m0_windows,
        "s0_windows": s0_windows,
        "gt_support_rejected_origin_count": gt_support_rejected,
        "construction_rejected_origin_count": construction_rejected,
        "g0_fit_residual_rad": numeric_summary(g0_residuals),
        "v0_fit_residual_rad": numeric_summary(v0_residuals),
        "m0_fit_residual_rad": numeric_summary(m0_residuals),
    }


def score_branch_windows(
    p0_windows: Sequence[RuntimeWindow],
    candidate_windows: Sequence[RuntimeWindow],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    pooled: list[float] = []
    oldest: list[float] = []
    anchor_errors: list[float] = []
    camera_position_mutations = 0
    raw_pixel_mutations = 0
    relative_init_mutations = 0
    gt_missing = 0

    for p0_window, candidate_window in zip(p0_windows, candidate_windows):
        if len(p0_window.frames) != len(candidate_window.frames):
            gt_missing += 1
            continue
        current_truth = interpolate_ground_truth_pose(uav_truth, p0_window.frames[-1].sample_time_s)
        if current_truth is None:
            gt_missing += 1
            continue
        _pos, current_gt_rotation = ground_truth_camera_pose(
            current_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        per_origin: list[float] = []
        valid = True
        for original, candidate in zip(p0_window.frames[:-1], candidate_window.frames[:-1]):
            historical_truth = interpolate_ground_truth_pose(uav_truth, original.sample_time_s)
            if historical_truth is None:
                valid = False
                break
            _gt_pos, historical_gt_rotation = ground_truth_camera_pose(
                historical_truth, camera_translation_frd_m, camera_orientation_wxyz
            )
            gt_relative = historical_gt_rotation.T @ current_gt_rotation
            candidate_relative = (
                candidate.rotation_ned_camera.T @ candidate_window.frames[-1].rotation_ned_camera
            )
            per_origin.append(rotation_geodesic(candidate_relative, gt_relative))
            if not np.array_equal(original.camera_position_ned, candidate.camera_position_ned):
                camera_position_mutations += 1
            if not np.array_equal(original.image_points_px, candidate.image_points_px):
                raw_pixel_mutations += 1
            original_init_pos, original_init_rot = camera_relative_init(original)
            candidate_init_pos, candidate_init_rot = camera_relative_init(candidate)
            if (
                float(np.linalg.norm(original_init_pos - candidate_init_pos)) > 1.0e-12
                or rotation_geodesic(original_init_rot, candidate_init_rot) > 1.0e-7
            ):
                relative_init_mutations += 1
        if not valid or not per_origin:
            gt_missing += 1
            continue
        pooled.extend(per_origin)
        oldest.append(per_origin[0])
        anchor_errors.append(
            rotation_geodesic(
                p0_window.frames[-1].rotation_ned_camera,
                candidate_window.frames[-1].rotation_ned_camera,
            )
        )

    return {
        "valid_origin_count": len(oldest),
        "gt_missing_origin_count": gt_missing,
        "pooled_relative_rotation_error_rad": numeric_summary(pooled),
        "oldest_relative_rotation_error_rad": numeric_summary(oldest),
        "current_anchor_mismatch_rad": numeric_summary(anchor_errors),
        "camera_position_mutation_count": camera_position_mutations,
        "raw_pixel_mutation_count": raw_pixel_mutations,
        "camera_relative_init_mutation_count": relative_init_mutations,
    }


def predecessor_reproduction_pass(families: dict[str, Any], source_score: dict[str, Any]) -> bool:
    return bool(
        vi0.predecessor_provenance_pass(families)
        and vi0.runtime_support_pass(families)
        and int(families["eligible_runtime_window_count"]) == FROZEN_ELIGIBLE_WINDOWS
        and int(families["vi0_origin_count"]) == FROZEN_B0_ORIGINS
        and abs(float(source_score["vi0_pooled_relative_rotation_error_rad"]["rmse"]) - FROZEN_B0_POOLED_RMSE_RAD)
        <= PREDECESSOR_TOLERANCE_RAD
        and abs(float(source_score["vi0_oldest_relative_rotation_error_rad"]["rmse"]) - FROZEN_B0_OLDEST_RMSE_RAD)
        <= PREDECESSOR_TOLERANCE_RAD
        and abs(float(source_score["p0_pooled_relative_rotation_error_rad"]["rmse"]) - FROZEN_P0_POOLED_RMSE_RAD)
        <= PREDECESSOR_TOLERANCE_RAD
        and abs(float(source_score["p0_oldest_relative_rotation_error_rad"]["rmse"]) - FROZEN_P0_OLDEST_RMSE_RAD)
        <= PREDECESSOR_TOLERANCE_RAD
    )


def branch_invariants_pass(score: dict[str, Any]) -> bool:
    return bool(
        score["gt_missing_origin_count"] == 0
        and score["current_anchor_mismatch_rad"]["max"] is not None
        and float(score["current_anchor_mismatch_rad"]["max"]) <= ANCHOR_MISMATCH_GATE_RAD
        and score["camera_position_mutation_count"] == 0
        and score["raw_pixel_mutation_count"] == 0
        and score["camera_relative_init_mutation_count"] == 0
    )


def s0_sanity_pass(score: dict[str, Any], b0_origin_count: int) -> bool:
    return bool(
        score["valid_origin_count"] >= SOURCE_COVERAGE_GATE * b0_origin_count
        and branch_invariants_pass(score)
        and float(score["pooled_relative_rotation_error_rad"]["rmse"]) <= S0_SANITY_GATE_RAD
        and float(score["pooled_relative_rotation_error_rad"]["p95"]) <= S0_SANITY_GATE_RAD
        and float(score["oldest_relative_rotation_error_rad"]["rmse"]) <= S0_SANITY_GATE_RAD
    )


def model_headroom_pass(m0_score: dict[str, Any], p0_source_score: dict[str, Any]) -> bool:
    if not branch_invariants_pass(m0_score):
        return False
    m0_pooled = m0_score["pooled_relative_rotation_error_rad"]
    m0_oldest = m0_score["oldest_relative_rotation_error_rad"]
    p0_pooled = p0_source_score["p0_pooled_relative_rotation_error_rad"]
    p0_oldest = p0_source_score["p0_oldest_relative_rotation_error_rad"]
    return bool(
        float(m0_pooled["rmse"]) <= MATERIAL_RATIO_GATE * float(p0_pooled["rmse"])
        and float(m0_pooled["p95"]) <= float(p0_pooled["p95"])
        and float(m0_oldest["rmse"]) <= MATERIAL_RATIO_GATE * float(p0_oldest["rmse"])
    )


def material_recovery_pass(branch_score: dict[str, Any], b0_source_score: dict[str, Any]) -> bool:
    if not branch_invariants_pass(branch_score):
        return False
    branch_pooled = branch_score["pooled_relative_rotation_error_rad"]
    branch_oldest = branch_score["oldest_relative_rotation_error_rad"]
    b0_pooled = b0_source_score["vi0_pooled_relative_rotation_error_rad"]
    b0_oldest = b0_source_score["vi0_oldest_relative_rotation_error_rad"]
    return bool(
        float(branch_pooled["rmse"]) <= MATERIAL_RATIO_GATE * float(b0_pooled["rmse"])
        and float(branch_oldest["rmse"]) <= MATERIAL_RATIO_GATE * float(b0_oldest["rmse"])
        and float(branch_pooled["p95"]) <= float(b0_pooled["p95"])
    )


def classify(
    predecessor_pass: bool,
    geometry_pass: bool,
    model_pass: bool,
    g0_material: bool,
    v0_material: bool,
) -> str:
    if not predecessor_pass:
        return PROVENANCE_MISMATCH
    if not geometry_pass:
        return GEOMETRY_INCONSISTENT
    if not model_pass:
        return MODEL_LIMITED
    if g0_material and not v0_material:
        return G2_DOMINANT
    if v0_material and not g0_material:
        return VISUAL_DOMINANT
    if g0_material and v0_material:
        return BOTH_MATERIAL
    return DISTRIBUTED


def _ratio(numerator: Any, denominator: Any) -> float | None:
    if numerator is None or denominator in (None, 0.0):
        return None
    return float(numerator) / float(denominator)


def evaluate(episode_root: Path) -> dict[str, Any]:
    families = vi0.runtime_families(episode_root)
    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "history_window_s": 0.15,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "s0_sanity_gate_rad": S0_SANITY_GATE_RAD,
            "predecessor_tolerance_rad": PREDECESSOR_TOLERANCE_RAD,
            "branches": {
                "B0": "frozen failed VI0",
                "G0": "GT camera relative motion + raw Board orientation + frozen constant deck-rate fit",
                "V0": "G2 relative motion + ideal GT Board orientation + frozen constant deck-rate fit",
                "M0": "GT camera relative motion + ideal GT Board orientation + frozen constant deck-rate fit",
                "S0": "ideal GT Board orientation + exact GT deck relative trajectory",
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
            "runtime P0/G2/VI0 families are complete before the GT loader is called; GT is used only in offline G0/V0/M0/S0 oracle branches and scoring"
        ),
    }

    if not vi0.predecessor_provenance_pass(families) or not vi0.runtime_support_pass(families):
        result["predecessor_reproduction_pass"] = False
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    deck_truth, uav_truth = load_pose_oracles(episode_root)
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
        "G0": score_branch_windows(
            families["p0_windows"], branches["g0_windows"], uav_truth, camera_translation, camera_orientation
        ),
        "V0": score_branch_windows(
            families["p0_windows"], branches["v0_windows"], uav_truth, camera_translation, camera_orientation
        ),
        "M0": score_branch_windows(
            families["p0_windows"], branches["m0_windows"], uav_truth, camera_translation, camera_orientation
        ),
        "S0": score_branch_windows(
            families["p0_windows"], branches["s0_windows"], uav_truth, camera_translation, camera_orientation
        ),
    }
    result["oracle_build"] = {
        key: value
        for key, value in branches.items()
        if key not in ("g0_windows", "v0_windows", "m0_windows", "s0_windows")
    }
    result["branch_scores"] = branch_scores

    geometry_pass = s0_sanity_pass(branch_scores["S0"], int(families["vi0_origin_count"]))
    model_pass = model_headroom_pass(branch_scores["M0"], source_score) if geometry_pass else False
    g0_material = material_recovery_pass(branch_scores["G0"], source_score) if model_pass else False
    v0_material = material_recovery_pass(branch_scores["V0"], source_score) if model_pass else False
    result["gates"] = {
        "s0_geometry_sanity": geometry_pass,
        "m0_constant_rate_model_headroom": model_pass,
        "g0_material_recovery": g0_material,
        "v0_material_recovery": v0_material,
    }
    result["diagnostic_ratios"] = {
        "g0_to_b0_pooled_rmse": _ratio(
            branch_scores["G0"]["pooled_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_pooled_relative_rotation_error_rad"]["rmse"],
        ),
        "g0_to_b0_oldest_rmse": _ratio(
            branch_scores["G0"]["oldest_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_oldest_relative_rotation_error_rad"]["rmse"],
        ),
        "v0_to_b0_pooled_rmse": _ratio(
            branch_scores["V0"]["pooled_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_pooled_relative_rotation_error_rad"]["rmse"],
        ),
        "v0_to_b0_oldest_rmse": _ratio(
            branch_scores["V0"]["oldest_relative_rotation_error_rad"]["rmse"],
            source_score["vi0_oldest_relative_rotation_error_rad"]["rmse"],
        ),
        "m0_to_p0_pooled_rmse": _ratio(
            branch_scores["M0"]["pooled_relative_rotation_error_rad"]["rmse"],
            source_score["p0_pooled_relative_rotation_error_rad"]["rmse"],
        ),
        "m0_to_p0_oldest_rmse": _ratio(
            branch_scores["M0"]["oldest_relative_rotation_error_rad"]["rmse"],
            source_score["p0_oldest_relative_rotation_error_rad"]["rmse"],
        ),
    }
    result["conclusion"] = classify(predecessor_pass, geometry_pass, model_pass, g0_material, v0_material)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] in (PROVENANCE_MISMATCH, GEOMETRY_INCONSISTENT) else 0


if __name__ == "__main__":
    raise SystemExit(main())
