#!/usr/bin/env python3
"""Qualify a causal endpoint-anchored multi-frame raw-image Board-orientation estimator."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np
from scipy.optimize import least_squares

from diagnose_joint_visual_twist_error_source_oracle import camera_relative_init
from evaluate_joint_image_space_planar_board_pose_twist import (
    INVALID_RESIDUAL_PX,
    MAX_NFEV,
    MINIMUM_DEPTH_M,
    OPT_TOL,
    collect_causal_corner_window,
    load_corner_frames,
    so3_exp,
    window_has_minimum_evidence,
)
from evaluate_raw_image_multiframe_planar_board_twist import load_static_config, numeric_summary
import diagnose_historical_raw_board_orientation_temporal_structure as temporal
import evaluate_raw_board_orientation_current_history_oracle_decomposition as current_history
import evaluate_visual_inertial_historical_camera_relative_rotation as vi0
import evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition as parent

WINDOW_S = 0.15
TIME_TOLERANCE_S = 1.0e-12
PREDECESSOR_TOLERANCE_RAD = 1.0e-10
SOURCE_COVERAGE_GATE = 0.99
MATERIAL_RATIO_GATE = 0.75
WORST_BLOCK_RATIO_GATE = 0.90
CHRONOLOGICAL_BLOCK_COUNT = 5
ENDPOINT_ANCHOR_TOLERANCE_RAD = 1.0e-7

FROZEN_ELIGIBLE_WINDOWS = 981
FROZEN_B0_ORIGINS = 977
FROZEN_B0_POOLED_RMSE_RAD = 0.004232124566851986
FROZEN_B0_OLDEST_RMSE_RAD = 0.004061139059675878
FROZEN_RAW_BOARD_SAMPLE_COUNT = 3907
FROZEN_RAW_BOARD_RMSE_RAD = 0.004469753098627027
FROZEN_RAW_BOARD_P95_RAD = 0.007280286890194448

PROVENANCE_MISMATCH = "CAUSAL_MULTIFRAME_BOARD_ORIENTATION_PROVENANCE_MISMATCH"
DESIGN_NOT_SUPPORTED = "CAUSAL_MULTIFRAME_BOARD_ORIENTATION_DESIGN_NOT_SUPPORTED"
DESIGN_SUPPORTED = "CAUSAL_MULTIFRAME_BOARD_ORIENTATION_DESIGN_SUPPORTED_FOR_HELDOUT"
HELDOUT_NOT_SUPPORTED = "CAUSAL_MULTIFRAME_BOARD_ORIENTATION_HELDOUT_NOT_SUPPORTED"
SUPPORTED_DOWNSTREAM = "CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SUPPORTED_FOR_DOWNSTREAM_CA_QUALIFICATION"


@dataclass(frozen=True)
class OrientationCandidate:
    sample_time_s: float
    frame_times_s: tuple[float, ...]
    visual_rotations: tuple[np.ndarray, ...]
    raw_translations_camera_deck: tuple[np.ndarray, ...]
    omega_ned_radps: tuple[float, float, float]
    residual_pixel_errors: tuple[float, ...]
    solver_nfev: int


def _predicted_visual_rotations(
    frames: Sequence[Any], omega_ned_radps: Sequence[float]
) -> list[np.ndarray] | None:
    if not frames:
        return None
    omega = np.asarray(omega_ned_radps, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(omega)):
        return None
    current = frames[-1]
    try:
        _current_translation, current_visual = camera_relative_init(current)
    except ValueError:
        return None
    if not vi0.is_proper_rotation(current_visual):
        return None
    current_deck = np.asarray(current.rotation_ned_camera, dtype=np.float64).reshape(3, 3) @ current_visual
    if not vi0.is_proper_rotation(current_deck):
        return None
    values: list[np.ndarray] = []
    for frame in frames:
        tau = float(frame.sample_time_s) - float(current.sample_time_s)
        if not math.isfinite(tau) or tau > TIME_TOLERANCE_S:
            return None
        deck_rotation = so3_exp(omega * tau) @ current_deck
        camera_rotation = np.asarray(frame.rotation_ned_camera, dtype=np.float64).reshape(3, 3)
        visual = camera_rotation.T @ deck_rotation
        if not vi0.is_proper_rotation(visual):
            return None
        values.append(visual)
    # tau_k=0 fixes the endpoint mathematically; enforce the raw endpoint exactly to avoid roundoff drift.
    values[-1] = np.asarray(current_visual, dtype=np.float64).reshape(3, 3).copy()
    return values


def orientation_reprojection_residual(
    omega_ned_radps: Sequence[float], frames: Sequence[Any]
) -> np.ndarray:
    residual_count = 2 * sum(int(frame.image_points_px.shape[0]) for frame in frames)
    rotations = _predicted_visual_rotations(frames, omega_ned_radps)
    if rotations is None:
        return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)
    residuals: list[np.ndarray] = []
    try:
        for frame, visual in zip(frames, rotations):
            translation, _raw_visual = camera_relative_init(frame)
            object_points = np.asarray(frame.object_points_deck, dtype=np.float64).reshape(-1, 3)
            translation = np.asarray(translation, dtype=np.float64).reshape(3)
            camera_points = (visual @ object_points.T).T + translation
            if (
                not np.all(np.isfinite(camera_points))
                or np.any(camera_points[:, 2] <= MINIMUM_DEPTH_M)
            ):
                return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)
            rvec, _ = cv2.Rodrigues(visual)
            projected, _ = cv2.projectPoints(
                object_points,
                rvec,
                translation.reshape(3, 1),
                np.asarray(frame.camera_matrix, dtype=np.float64),
                np.asarray(frame.distortion, dtype=np.float64),
            )
            pixels = np.asarray(frame.image_points_px, dtype=np.float64).reshape(-1, 2)
            residuals.append((projected.reshape(-1, 2) - pixels).reshape(-1))
    except (ValueError, cv2.error):
        return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)
    result = np.concatenate(residuals) if residuals else np.empty(0, dtype=np.float64)
    if result.size != residual_count or not np.all(np.isfinite(result)):
        return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)
    return result


def solve_orientation_window(frames: Sequence[Any]) -> OrientationCandidate | None:
    if not frames or not window_has_minimum_evidence(frames):
        return None
    current = frames[-1]
    try:
        result = least_squares(
            orientation_reprojection_residual,
            np.zeros(3, dtype=np.float64),
            args=(frames,),
            method="trf",
            loss="linear",
            max_nfev=MAX_NFEV,
            xtol=OPT_TOL,
            ftol=OPT_TOL,
            gtol=OPT_TOL,
        )
    except (ValueError, RuntimeError, cv2.error):
        return None
    omega = np.asarray(result.x, dtype=np.float64).reshape(3)
    if not result.success or not np.all(np.isfinite(omega)):
        return None
    rotations = _predicted_visual_rotations(frames, omega)
    if rotations is None:
        return None
    residual = orientation_reprojection_residual(omega, frames)
    if (
        not np.all(np.isfinite(residual))
        or np.max(np.abs(residual), initial=0.0) >= INVALID_RESIDUAL_PX
    ):
        return None
    try:
        raw_endpoint = camera_relative_init(current)[1]
        translations = tuple(
            np.asarray(camera_relative_init(frame)[0], dtype=np.float64).reshape(3).copy()
            for frame in frames
        )
    except ValueError:
        return None
    if parent.rotation_geodesic(rotations[-1], raw_endpoint) > ENDPOINT_ANCHOR_TOLERANCE_RAD:
        return None
    pixel_errors = np.linalg.norm(residual.reshape(-1, 2), axis=1)
    if not np.all(np.isfinite(pixel_errors)):
        return None
    return OrientationCandidate(
        float(current.sample_time_s),
        tuple(float(frame.sample_time_s) for frame in frames),
        tuple(np.asarray(rotation, dtype=np.float64).reshape(3, 3) for rotation in rotations),
        translations,
        tuple(float(value) for value in omega),
        tuple(float(value) for value in pixel_errors),
        int(result.nfev),
    )


def generate_orientation_source(episode_root: Path) -> dict[str, Any]:
    loaded = load_corner_frames(episode_root)
    frames = loaded["frames"]
    candidates: list[OrientationCandidate] = []
    insufficient = 0
    solver_failure = 0
    for origin in frames:
        causal = collect_causal_corner_window(frames, origin.sample_time_s, WINDOW_S)
        if not window_has_minimum_evidence(causal):
            insufficient += 1
            continue
        candidate = solve_orientation_window(causal)
        if candidate is None:
            solver_failure += 1
            continue
        candidates.append(candidate)
    return {
        "episode": str(episode_root),
        "eligible_origin_count": len(frames),
        "candidate_origin_count": len(candidates),
        "insufficient_origin_count": insufficient,
        "solver_failure_origin_count": solver_failure,
        "candidate_origin_coverage": len(candidates) / len(frames) if frames else 0.0,
        "raw_frame_source": {key: value for key, value in loaded.items() if key != "frames"},
        "candidates": candidates,
    }


def _candidate_map(candidates: Sequence[OrientationCandidate]) -> dict[float, OrientationCandidate]:
    return {float(candidate.sample_time_s): candidate for candidate in candidates}


def _match_candidate(
    candidates: dict[float, OrientationCandidate], sample_time_s: float
) -> OrientationCandidate | None:
    exact = candidates.get(float(sample_time_s))
    if exact is not None:
        return exact
    for time_s, candidate in candidates.items():
        if abs(float(time_s) - float(sample_time_s)) <= TIME_TOLERANCE_S:
            return candidate
    return None


def _candidate_matches_window(candidate: OrientationCandidate, window: Any) -> bool:
    if len(candidate.frame_times_s) != len(window.frames):
        return False
    return all(
        abs(float(time_s) - float(frame.sample_time_s)) <= TIME_TOLERANCE_S
        for time_s, frame in zip(candidate.frame_times_s, window.frames)
    )


def _score_board_orientations(
    p0_windows: Sequence[Any],
    candidate_map: dict[float, OrientationCandidate] | None,
    deck_truth: Sequence[Any],
    uav_truth: Sequence[Any],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    raw_errors: list[float] = []
    candidate_errors: list[float] = []
    candidate_origin_count = 0
    gt_missing = 0
    candidate_missing = 0
    endpoint_mismatch: list[float] = []
    translation_mutations = 0

    for p0_window in p0_windows:
        factors = parent._gt_rotation_factors(
            p0_window,
            deck_truth,
            uav_truth,
            camera_translation_frd_m,
            camera_orientation_wxyz,
        )
        raw_visual = parent._raw_visual_rotations(p0_window)
        if factors is None or raw_visual is None:
            gt_missing += 1
            continue
        ideal_visual, _camera_relative, _deck_relative = factors
        for raw, ideal in zip(raw_visual[:-1], ideal_visual[:-1]):
            raw_errors.append(parent.rotation_geodesic(raw, ideal))

        if candidate_map is None:
            continue
        candidate = _match_candidate(candidate_map, p0_window.sample_time_s)
        if candidate is None or not _candidate_matches_window(candidate, p0_window):
            candidate_missing += 1
            continue
        if len(candidate.visual_rotations) != len(ideal_visual):
            candidate_missing += 1
            continue
        candidate_origin_count += 1
        endpoint_mismatch.append(
            parent.rotation_geodesic(candidate.visual_rotations[-1], raw_visual[-1])
        )
        for frame, stored_translation in zip(p0_window.frames, candidate.raw_translations_camera_deck):
            try:
                p0_translation = np.asarray(camera_relative_init(frame)[0], dtype=np.float64).reshape(3)
            except ValueError:
                translation_mutations += 1
                continue
            if float(np.linalg.norm(p0_translation - stored_translation)) > 1.0e-12:
                translation_mutations += 1
        for predicted, ideal in zip(candidate.visual_rotations[:-1], ideal_visual[:-1]):
            candidate_errors.append(parent.rotation_geodesic(predicted, ideal))

    return {
        "raw_historical_orientation_error_rad": numeric_summary(raw_errors),
        "candidate_historical_orientation_error_rad": numeric_summary(candidate_errors),
        "raw_historical_sample_count": len(raw_errors),
        "candidate_historical_sample_count": len(candidate_errors),
        "candidate_origin_count": candidate_origin_count,
        "gt_missing_origin_count": gt_missing,
        "candidate_missing_origin_count": candidate_missing,
        "endpoint_visual_mismatch_rad": numeric_summary(endpoint_mismatch),
        "raw_translation_mutation_count": translation_mutations,
    }


def raw_board_predecessor_pass(score: dict[str, Any]) -> bool:
    raw = score["raw_historical_orientation_error_rad"]
    return bool(
        int(score["raw_historical_sample_count"]) == FROZEN_RAW_BOARD_SAMPLE_COUNT
        and raw["rmse"] is not None
        and raw["p95"] is not None
        and abs(float(raw["rmse"]) - FROZEN_RAW_BOARD_RMSE_RAD) <= PREDECESSOR_TOLERANCE_RAD
        and abs(float(raw["p95"]) - FROZEN_RAW_BOARD_P95_RAD) <= PREDECESSOR_TOLERANCE_RAD
    )


def board_source_gate(score: dict[str, Any], expected_origin_count: int) -> bool:
    candidate = score["candidate_historical_orientation_error_rad"]
    return bool(
        int(score["candidate_origin_count"]) >= SOURCE_COVERAGE_GATE * expected_origin_count
        and int(score["gt_missing_origin_count"]) == 0
        and int(score["raw_translation_mutation_count"]) == 0
        and score["endpoint_visual_mismatch_rad"]["max"] is not None
        and float(score["endpoint_visual_mismatch_rad"]["max"]) <= ENDPOINT_ANCHOR_TOLERANCE_RAD
        and candidate["rmse"] is not None
        and candidate["p95"] is not None
        and float(candidate["rmse"]) <= MATERIAL_RATIO_GATE * FROZEN_RAW_BOARD_RMSE_RAD
        and float(candidate["p95"]) <= FROZEN_RAW_BOARD_P95_RAD
    )


def _build_candidate_vi0_branches(
    families: dict[str, Any], candidate_map: dict[float, OrientationCandidate]
) -> dict[str, Any]:
    accepted_p0: list[Any] = []
    accepted_b0: list[Any] = []
    candidate_windows: list[Any] = []
    origin_times: list[float] = []
    fit_residuals: list[float] = []
    missing = 0
    construction_failure = 0

    for p0_window, g2_window, b0_window in zip(
        families["p0_windows"], families["g2_windows"], families["vi0_windows"]
    ):
        candidate = _match_candidate(candidate_map, p0_window.sample_time_s)
        if candidate is None or not _candidate_matches_window(candidate, p0_window):
            missing += 1
            continue
        g2_relative = parent._g2_relatives(g2_window)
        if g2_relative is None:
            construction_failure += 1
            continue
        built = parent.build_fitted_branch(
            p0_window, candidate.visual_rotations, g2_relative
        )
        if built is None:
            construction_failure += 1
            continue
        accepted_p0.append(p0_window)
        accepted_b0.append(b0_window)
        candidate_windows.append(built.window)
        origin_times.append(float(p0_window.sample_time_s))
        fit_residuals.extend(built.fit_residual_rad)

    return {
        "accepted_p0_windows": accepted_p0,
        "accepted_b0_windows": accepted_b0,
        "candidate_windows": candidate_windows,
        "origin_times_s": origin_times,
        "candidate_missing_origin_count": missing,
        "construction_failure_origin_count": construction_failure,
        "fit_residual_rad": numeric_summary(fit_residuals),
    }


def _score_vi0_branches(
    built: dict[str, Any],
    uav_truth: Sequence[Any],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> tuple[dict[str, Any], dict[str, Any]]:
    b0_score = parent.score_branch_windows(
        built["accepted_p0_windows"],
        built["accepted_b0_windows"],
        uav_truth,
        camera_translation_frd_m,
        camera_orientation_wxyz,
    )
    candidate_score = parent.score_branch_windows(
        built["accepted_p0_windows"],
        built["candidate_windows"],
        uav_truth,
        camera_translation_frd_m,
        camera_orientation_wxyz,
    )
    return b0_score, candidate_score


def vi0_recovery_gate(
    candidate_score: dict[str, Any], source_score: dict[str, Any], expected_origin_count: int
) -> bool:
    return bool(
        int(candidate_score["valid_origin_count"]) >= SOURCE_COVERAGE_GATE * expected_origin_count
        and parent.material_recovery_pass(candidate_score, source_score)
    )


def chronological_stability(
    built: dict[str, Any],
    uav_truth: Sequence[Any],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    count = len(built["origin_times_s"])
    blocks = np.array_split(np.arange(count), CHRONOLOGICAL_BLOCK_COUNT)
    ratios: list[float] = []
    evaluable = 0
    for indices in blocks:
        if len(indices) == 0:
            continue
        p0 = [built["accepted_p0_windows"][int(index)] for index in indices]
        b0 = [built["accepted_b0_windows"][int(index)] for index in indices]
        candidate = [built["candidate_windows"][int(index)] for index in indices]
        b0_score = parent.score_branch_windows(
            p0, b0, uav_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        candidate_score = parent.score_branch_windows(
            p0, candidate, uav_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        baseline_rmse = b0_score["pooled_relative_rotation_error_rad"]["rmse"]
        candidate_rmse = candidate_score["pooled_relative_rotation_error_rad"]["rmse"]
        if baseline_rmse is None or candidate_rmse is None or float(baseline_rmse) <= 0.0:
            continue
        evaluable += 1
        ratios.append(float(candidate_rmse) / float(baseline_rmse))
    return {
        "block_count": CHRONOLOGICAL_BLOCK_COUNT,
        "evaluable_block_count": evaluable,
        "candidate_to_b0_pooled_rmse_ratios": ratios,
        "worst_ratio": max(ratios) if ratios else None,
        "passed": stability_gate(evaluable, max(ratios) if ratios else None),
    }


def stability_gate(evaluable_block_count: int, worst_ratio: float | None) -> bool:
    return bool(
        evaluable_block_count == CHRONOLOGICAL_BLOCK_COUNT
        and worst_ratio is not None
        and float(worst_ratio) <= WORST_BLOCK_RATIO_GATE
    )


def classify_design(provenance_pass: bool, design_gate_pass: bool) -> str:
    if not provenance_pass:
        return PROVENANCE_MISMATCH
    return DESIGN_SUPPORTED if design_gate_pass else DESIGN_NOT_SUPPORTED


def classify_final(design_conclusion: str, heldout_pass: bool | None) -> str:
    if design_conclusion != DESIGN_SUPPORTED:
        return design_conclusion
    if heldout_pass is None:
        return DESIGN_SUPPORTED
    return SUPPORTED_DOWNSTREAM if heldout_pass else HELDOUT_NOT_SUPPORTED


def _serializable_source(source: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in source.items() if key != "candidates"}


def evaluate_episode(episode_root: Path, *, require_frozen_design_predecessor: bool) -> dict[str, Any]:
    orientation_source = generate_orientation_source(episode_root)
    result: dict[str, Any] = {
        "episode": str(episode_root),
        "orientation_source": _serializable_source(orientation_source),
        "ground_truth_loaded_after_candidate_generation": True,
    }
    try:
        families = vi0.runtime_families(episode_root)
    except RuntimeError as error:
        result["runtime_source_error"] = str(error)
        result["runtime_provenance_pass"] = False
        result["provenance_pass"] = False
        result["design_gate_pass"] = False
        result["conclusion"] = PROVENANCE_MISMATCH
        return result
    result["runtime_source"] = {
        key: value
        for key, value in families.items()
        if key not in ("p0_windows", "g2_windows", "vi0_windows")
    }

    runtime_pass = vi0.predecessor_provenance_pass(families) and vi0.runtime_support_pass(families)
    if require_frozen_design_predecessor:
        runtime_pass = bool(
            runtime_pass
            and int(families["eligible_runtime_window_count"]) == FROZEN_ELIGIBLE_WINDOWS
            and int(families["vi0_origin_count"]) == FROZEN_B0_ORIGINS
        )
    result["runtime_provenance_pass"] = runtime_pass
    if not runtime_pass:
        result["provenance_pass"] = False
        result["design_gate_pass"] = False
        result["conclusion"] = PROVENANCE_MISMATCH
        return result

    deck_truth, uav_truth = parent.load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    source_score = vi0.score_relative_attitude_source(
        families, uav_truth, camera_translation, camera_orientation
    )
    predecessor_pass = current_history.predecessor_reproduction_pass(families, source_score)
    if not require_frozen_design_predecessor:
        predecessor_pass = bool(
            vi0.predecessor_provenance_pass(families)
            and vi0.runtime_support_pass(families)
        )
    result["predecessor_source_score"] = source_score
    result["vi0_predecessor_pass"] = predecessor_pass

    candidate_map = _candidate_map(orientation_source["candidates"])
    board_score = _score_board_orientations(
        families["p0_windows"],
        candidate_map,
        deck_truth,
        uav_truth,
        camera_translation,
        camera_orientation,
    )
    result["board_orientation_score"] = board_score
    raw_reproduction = raw_board_predecessor_pass(board_score) if require_frozen_design_predecessor else True
    result["raw_board_predecessor_pass"] = raw_reproduction

    built = _build_candidate_vi0_branches(families, candidate_map)
    b0_subset_score, candidate_vi0_score = _score_vi0_branches(
        built, uav_truth, camera_translation, camera_orientation
    )
    result["candidate_vi0_build"] = {
        key: value
        for key, value in built.items()
        if key not in ("accepted_p0_windows", "accepted_b0_windows", "candidate_windows")
    }
    result["b0_subset_score"] = b0_subset_score
    result["candidate_vi0_score"] = candidate_vi0_score

    board_gate = board_source_gate(board_score, int(families["vi0_origin_count"]))
    vi0_gate = vi0_recovery_gate(
        candidate_vi0_score, source_score, int(families["vi0_origin_count"])
    )
    stability = chronological_stability(
        built, uav_truth, camera_translation, camera_orientation
    )
    result["chronological_stability"] = stability
    result["gates"] = {
        "board_source_material_recovery": board_gate,
        "vi0_material_recovery": vi0_gate,
        "chronological_stability": bool(stability["passed"]),
    }
    provenance_pass = bool(predecessor_pass and raw_reproduction)
    design_gate = bool(provenance_pass and board_gate and vi0_gate and stability["passed"])
    result["provenance_pass"] = provenance_pass
    result["design_gate_pass"] = design_gate
    result["conclusion"] = classify_design(provenance_pass, design_gate)
    return result


def evaluate(design_root: Path, held_out_root: Path | None = None) -> dict[str, Any]:
    result: dict[str, Any] = {
        "schema_version": 1,
        "frozen_parameters": {
            "history_window_s": WINDOW_S,
            "state_dimension": 3,
            "loss": "linear",
            "initial_omega_ned_radps": [0.0, 0.0, 0.0],
            "source_coverage_gate": SOURCE_COVERAGE_GATE,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "worst_block_ratio_gate": WORST_BLOCK_RATIO_GATE,
            "chronological_block_count": CHRONOLOGICAL_BLOCK_COUNT,
            "g2_used_inside_orientation_optimizer": False,
            "ca_solver_accessed": False,
            "production_modified": False,
        },
        "held_out_accessed": False,
    }
    design = evaluate_episode(design_root, require_frozen_design_predecessor=True)
    result["design"] = design
    if design["conclusion"] != DESIGN_SUPPORTED:
        result["conclusion"] = design["conclusion"]
        return result
    if held_out_root is None:
        result["conclusion"] = DESIGN_SUPPORTED
        return result

    result["held_out_accessed"] = True
    heldout = evaluate_episode(held_out_root, require_frozen_design_predecessor=False)
    result["held_out"] = heldout
    heldout_pass = bool(
        heldout.get("provenance_pass", False)
        and heldout.get("design_gate_pass", False)
    )
    result["conclusion"] = classify_final(DESIGN_SUPPORTED, heldout_pass)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("design", type=Path)
    parser.add_argument("--held-out", type=Path, default=None)
    args = parser.parse_args()
    result = evaluate(args.design, args.held_out)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
