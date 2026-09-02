#!/usr/bin/env python3
"""Qualify causal joint image-space constant-acceleration endpoint velocity."""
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

from evaluate_deck_motion_shadow import RigidState, interpolate_truth, percentile
from evaluate_joint_image_space_planar_board_pose_twist import (
    CornerFrame,
    collect_causal_corner_window,
    final_current_pose_is_physical,
    load_corner_frames,
    so3_exp,
    solve_joint_pose_twist,
)
from evaluate_raw_image_multiframe_planar_board_twist import load_deck_truth, numeric_summary

WINDOWS_S = (0.15, 0.20)
MINIMUM_FRAMES = 4
MINIMUM_SPAN_S = 0.10
MINIMUM_CORNER_OBSERVATIONS = 32
LAG_GRID_S = (0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30)
COVERAGE_GATE = 0.90
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
BEST_LAG_GATE_S = 0.05
REPROJECTION_P95_GATE_PX = 2.0
MINIMUM_DEPTH_M = 1.0e-6
MAX_NFEV = 80
OPT_TOL = 1.0e-8
INVALID_RESIDUAL_PX = 1.0e6

LOWER_BOUNDS = np.array(
    [-1.0] * 3 + [-0.8] * 3 + [-2.0] * 3 + [-3.0] * 3 + [-2.0] * 3,
    dtype=np.float64,
)
UPPER_BOUNDS = np.array(
    [1.0] * 3 + [0.8] * 3 + [2.0] * 3 + [3.0] * 3 + [2.0] * 3,
    dtype=np.float64,
)

SUPPORTED = (
    "CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_"
    "SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION"
)
NOT_SUPPORTED = "CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED"

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class ConstantAccelerationCandidate:
    sample_time_s: float
    position_ned: Vector3
    rotation_ned_deck: np.ndarray
    linear_velocity_ned_mps: Vector3
    linear_acceleration_ned_mps2: Vector3
    angular_velocity_ned_radps: Vector3
    residual_pixel_errors: tuple[float, ...]
    solver_nfev: int


def window_has_minimum_evidence(frames: Sequence[CornerFrame]) -> bool:
    if len(frames) < MINIMUM_FRAMES:
        return False
    if frames[-1].sample_time_s - frames[0].sample_time_s + 1.0e-12 < MINIMUM_SPAN_S:
        return False
    corner_count = sum(frame.image_points_px.shape[0] for frame in frames)
    return corner_count >= MINIMUM_CORNER_OBSERVATIONS


def predict_board_corner_pixels_ca(
    frame: CornerFrame,
    current_position_ned: np.ndarray,
    current_rotation_ned_deck: np.ndarray,
    linear_velocity_ned_mps: np.ndarray,
    linear_acceleration_ned_mps2: np.ndarray,
    angular_velocity_ned_radps: np.ndarray,
    origin_time_s: float,
) -> tuple[np.ndarray, np.ndarray]:
    tau = frame.sample_time_s - origin_time_s
    deck_position = (
        current_position_ned
        + linear_velocity_ned_mps * tau
        + 0.5 * linear_acceleration_ned_mps2 * tau * tau
    )
    deck_rotation = so3_exp(angular_velocity_ned_radps * tau) @ current_rotation_ned_deck
    rotation_camera_deck = frame.rotation_ned_camera.T @ deck_rotation
    translation_camera_deck = frame.rotation_ned_camera.T @ (
        deck_position - frame.camera_position_ned
    )
    camera_points = (rotation_camera_deck @ frame.object_points_deck.T).T + translation_camera_deck
    depths = camera_points[:, 2].copy()
    rvec, _ = cv2.Rodrigues(rotation_camera_deck)
    projected, _ = cv2.projectPoints(
        frame.object_points_deck,
        rvec,
        translation_camera_deck.reshape(3, 1),
        frame.camera_matrix,
        frame.distortion,
    )
    return projected.reshape(-1, 2), depths


def joint_ca_reprojection_residual(
    state: Sequence[float],
    frames: Sequence[CornerFrame],
    origin_time_s: float,
    init_position_ned: np.ndarray,
    init_rotation_ned_deck: np.ndarray,
) -> np.ndarray:
    values = np.asarray(state, dtype=np.float64).reshape(15)
    residual_count = 2 * sum(frame.image_points_px.shape[0] for frame in frames)
    if not np.all(np.isfinite(values)):
        return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)

    current_position = init_position_ned + values[0:3]
    current_rotation = so3_exp(values[3:6]) @ init_rotation_ned_deck
    linear_velocity = values[6:9]
    linear_acceleration = values[9:12]
    angular_velocity = values[12:15]
    residuals: list[np.ndarray] = []
    for frame in frames:
        try:
            pixels, depths = predict_board_corner_pixels_ca(
                frame,
                current_position,
                current_rotation,
                linear_velocity,
                linear_acceleration,
                angular_velocity,
                origin_time_s,
            )
        except (cv2.error, ValueError):
            return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)
        if (
            not np.all(np.isfinite(pixels))
            or not np.all(np.isfinite(depths))
            or np.any(depths <= MINIMUM_DEPTH_M)
        ):
            return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)
        residuals.append((pixels - frame.image_points_px).reshape(-1))

    result = np.concatenate(residuals) if residuals else np.empty(0, dtype=np.float64)
    if result.size != residual_count or not np.all(np.isfinite(result)):
        return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)
    return result


def initial_state_from_constant_twist(frames: Sequence[CornerFrame]) -> np.ndarray | None:
    initial = np.zeros(15, dtype=np.float64)
    twist = solve_joint_pose_twist(frames)
    if twist is not None:
        initial[6:9] = np.asarray(twist.linear_velocity_ned_mps, dtype=np.float64)
        initial[12:15] = np.asarray(twist.angular_velocity_ned_radps, dtype=np.float64)
    if not np.all(np.isfinite(initial)):
        return None
    if np.any(initial < LOWER_BOUNDS) or np.any(initial > UPPER_BOUNDS):
        return None
    return initial


def solve_joint_pose_velocity_acceleration(
    frames: Sequence[CornerFrame],
) -> ConstantAccelerationCandidate | None:
    if not frames or not window_has_minimum_evidence(frames):
        return None
    current = frames[-1]
    origin_time = current.sample_time_s
    initial = initial_state_from_constant_twist(frames)
    if initial is None:
        return None
    try:
        result = least_squares(
            joint_ca_reprojection_residual,
            initial,
            bounds=(LOWER_BOUNDS, UPPER_BOUNDS),
            args=(frames, origin_time, current.init_position_ned, current.init_rotation_ned_deck),
            method="trf",
            loss="linear",
            max_nfev=MAX_NFEV,
            xtol=OPT_TOL,
            ftol=OPT_TOL,
            gtol=OPT_TOL,
        )
    except (ValueError, RuntimeError, cv2.error):
        return None

    state = np.asarray(result.x, dtype=np.float64).reshape(15)
    if not result.success or not np.all(np.isfinite(state)):
        return None
    current_position = current.init_position_ned + state[0:3]
    current_rotation = so3_exp(state[3:6]) @ current.init_rotation_ned_deck
    linear_velocity = state[6:9]
    linear_acceleration = state[9:12]
    angular_velocity = state[12:15]
    residual = joint_ca_reprojection_residual(
        state,
        frames,
        origin_time,
        current.init_position_ned,
        current.init_rotation_ned_deck,
    )
    if (
        not np.all(np.isfinite(residual))
        or np.max(np.abs(residual), initial=0.0) >= INVALID_RESIDUAL_PX
        or not final_current_pose_is_physical(current, current_position, current_rotation)
    ):
        return None
    pixel_errors = np.linalg.norm(residual.reshape(-1, 2), axis=1)
    if not np.all(np.isfinite(pixel_errors)):
        return None
    return ConstantAccelerationCandidate(
        origin_time,
        tuple(float(value) for value in current_position),  # type: ignore[arg-type]
        current_rotation,
        tuple(float(value) for value in linear_velocity),  # type: ignore[arg-type]
        tuple(float(value) for value in linear_acceleration),  # type: ignore[arg-type]
        tuple(float(value) for value in angular_velocity),  # type: ignore[arg-type]
        tuple(float(value) for value in pixel_errors),
        int(result.nfev),
    )


def generate_joint_ca_source(episode_root: Path) -> dict[str, Any]:
    loaded = load_corner_frames(episode_root)
    frames: list[CornerFrame] = loaded["frames"]
    candidates: dict[float, list[ConstantAccelerationCandidate]] = {
        window: [] for window in WINDOWS_S
    }
    insufficient: dict[float, int] = {window: 0 for window in WINDOWS_S}
    solver_failures: dict[float, int] = {window: 0 for window in WINDOWS_S}
    for origin in frames:
        for window in WINDOWS_S:
            causal = collect_causal_corner_window(frames, origin.sample_time_s, window)
            if not window_has_minimum_evidence(causal):
                insufficient[window] += 1
                continue
            candidate = solve_joint_pose_velocity_acceleration(causal)
            if candidate is None:
                solver_failures[window] += 1
                continue
            candidates[window].append(candidate)
    return {
        **{key: value for key, value in loaded.items() if key != "frames"},
        "candidates": candidates,
        "window_insufficient_count": insufficient,
        "solver_failure_count": solver_failures,
    }


def source_quality_gates(
    coverage: float,
    nonfinite_count: int,
    rmse_mps: float | None,
    p95_mps: float | None,
    best_lag_s: float | None,
    reprojection_p95_px: float | None,
) -> dict[str, bool]:
    return {
        "coverage": coverage >= COVERAGE_GATE - 1.0e-12,
        "nonfinite": nonfinite_count == 0,
        "horizontal_endpoint_velocity_rmse": (
            rmse_mps is not None and rmse_mps <= VELOCITY_RMSE_GATE_MPS + 1.0e-12
        ),
        "horizontal_endpoint_velocity_p95": (
            p95_mps is not None and p95_mps <= VELOCITY_P95_GATE_MPS + 1.0e-12
        ),
        "best_lag": best_lag_s is not None and best_lag_s <= BEST_LAG_GATE_S + 1.0e-12,
        "reprojection_p95": (
            reprojection_p95_px is not None
            and reprojection_p95_px <= REPROJECTION_P95_GATE_PX + 1.0e-12
        ),
    }


def score_joint_ca_source(
    candidates: Sequence[ConstantAccelerationCandidate],
    truth: Sequence[RigidState],
    eligible_origin_count: int,
) -> dict[str, Any]:
    lag_errors: dict[float, list[float]] = {lag: [] for lag in LAG_GRID_S}
    pixel_errors: list[float] = []
    horizontal_acceleration: list[float] = []
    acceleration_3d: list[float] = []
    nfev: list[float] = []
    nonfinite_count = 0
    for candidate in candidates:
        values = (
            *candidate.linear_velocity_ned_mps,
            *candidate.linear_acceleration_ned_mps2,
            *candidate.angular_velocity_ned_radps,
        )
        if not all(math.isfinite(value) for value in values):
            nonfinite_count += 1
            continue
        pixel_errors.extend(candidate.residual_pixel_errors)
        nfev.append(float(candidate.solver_nfev))
        acceleration = candidate.linear_acceleration_ned_mps2
        horizontal_acceleration.append(math.hypot(acceleration[0], acceleration[1]))
        acceleration_3d.append(math.sqrt(sum(value * value for value in acceleration)))
        for lag in LAG_GRID_S:
            actual = interpolate_truth(truth, candidate.sample_time_s - lag)
            if actual is None:
                continue
            lag_errors[lag].append(
                math.hypot(
                    candidate.linear_velocity_ned_mps[0] - actual.linear_velocity[0],
                    candidate.linear_velocity_ned_mps[1] - actual.linear_velocity[1],
                )
            )

    zero = lag_errors[0.0]
    rmse = math.sqrt(sum(value * value for value in zero) / len(zero)) if zero else None
    p95 = percentile(zero, 0.95) if zero else None
    lag_rmse = {
        lag: (math.sqrt(sum(value * value for value in errors) / len(errors)) if errors else None)
        for lag, errors in lag_errors.items()
    }
    valid_lags = [(lag, value) for lag, value in lag_rmse.items() if value is not None]
    best_lag = min(valid_lags, key=lambda item: (item[1], item[0]))[0] if valid_lags else None
    coverage = len(candidates) / eligible_origin_count if eligible_origin_count else 0.0
    reprojection_p95 = percentile(pixel_errors, 0.95) if pixel_errors else None
    gates = source_quality_gates(
        coverage, nonfinite_count, rmse, p95, best_lag, reprojection_p95
    )
    return {
        "candidate_count": len(candidates),
        "eligible_origin_count": eligible_origin_count,
        "coverage": coverage,
        "nonfinite_candidate_count": nonfinite_count,
        "horizontal_endpoint_velocity_error_mps": numeric_summary(zero),
        "horizontal_endpoint_velocity_rmse_mps": rmse,
        "horizontal_endpoint_velocity_p95_mps": p95,
        "lag_rmse_mps": {format(lag, ".2f"): lag_rmse[lag] for lag in LAG_GRID_S},
        "best_lag_s": best_lag,
        "reprojection_error_px": numeric_summary(pixel_errors),
        "horizontal_acceleration_mps2": numeric_summary(horizontal_acceleration),
        "acceleration_3d_mps2": numeric_summary(acceleration_3d),
        "solver_nfev": numeric_summary(nfev),
        "gates": gates,
        "passed": all(gates.values()),
    }


def select_design_candidate(scores: dict[float, dict[str, Any]]) -> float | None:
    qualified = [
        (float(score["horizontal_endpoint_velocity_rmse_mps"]), window)
        for window, score in scores.items()
        if score.get("passed") and score.get("horizontal_endpoint_velocity_rmse_mps") is not None
    ]
    if not qualified:
        return None
    qualified.sort(key=lambda item: (item[0], item[1]))
    return qualified[0][1]


def serializable_source(source: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in source.items() if key != "candidates"}


def evaluate(design_root: Path, held_out_root: Path) -> dict[str, Any]:
    design_source = generate_joint_ca_source(design_root)
    design_truth = load_deck_truth(design_root)
    design_scores = {
        window: score_joint_ca_source(
            design_source["candidates"][window],
            design_truth,
            design_source["eligible_origin_count"],
        )
        for window in WINDOWS_S
    }
    selected = select_design_candidate(design_scores)
    result: dict[str, Any] = {
        "schema_version": 1,
        "frozen_parameters": {
            "windows_s": WINDOWS_S,
            "minimum_frames": MINIMUM_FRAMES,
            "minimum_span_s": MINIMUM_SPAN_S,
            "minimum_corner_observations": MINIMUM_CORNER_OBSERVATIONS,
            "optimizer": {
                "method": "trf",
                "loss": "linear",
                "max_nfev": MAX_NFEV,
                "xtol": OPT_TOL,
                "ftol": OPT_TOL,
                "gtol": OPT_TOL,
            },
            "bounds": {
                "delta_position_m": [-1.0, 1.0],
                "delta_rotation_rad": [-0.8, 0.8],
                "linear_velocity_mps": [-2.0, 2.0],
                "linear_acceleration_mps2": [-3.0, 3.0],
                "angular_velocity_radps": [-2.0, 2.0],
            },
            "lag_grid_s": LAG_GRID_S,
            "coverage_gate": COVERAGE_GATE,
            "velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "best_lag_gate_s": BEST_LAG_GATE_S,
            "reprojection_p95_gate_px": REPROJECTION_P95_GATE_PX,
        },
        "design": {
            "source": serializable_source(design_source),
            "scores": {format(window, ".2f"): design_scores[window] for window in WINDOWS_S},
            "selected_window_s": selected,
        },
        "held_out": None,
        "ground_truth_usage": "separate scoring pass only; candidate generation has no Ground Truth input",
    }
    if selected is None:
        result["held_out_accessed_for_promotion"] = False
        result["conclusion"] = NOT_SUPPORTED
        return result

    held_source = generate_joint_ca_source(held_out_root)
    held_truth = load_deck_truth(held_out_root)
    held_score = score_joint_ca_source(
        held_source["candidates"][selected],
        held_truth,
        held_source["eligible_origin_count"],
    )
    result["held_out"] = {
        "source": serializable_source(held_source),
        "selected_window_s": selected,
        "score": held_score,
    }
    result["held_out_accessed_for_promotion"] = True
    result["conclusion"] = SUPPORTED if held_score["passed"] else NOT_SUPPORTED
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design", type=Path, required=True)
    parser.add_argument("--held-out", type=Path, required=True)
    args = parser.parse_args()
    result = evaluate(args.design, args.held_out)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["conclusion"] == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
