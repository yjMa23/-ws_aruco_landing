#!/usr/bin/env python3
"""Qualify a visual-inertial historical camera relative-rotation estimator."""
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

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    camera_relative_init,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
    replace_camera_pose,
)
from diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle import (
    RuntimeWindow,
    score_branch,
    solve_runtime_windows,
)
from evaluate_joint_image_space_planar_board_pose_twist import so3_exp
from evaluate_raw_image_multiframe_planar_board_twist import (
    load_deck_truth,
    load_static_config,
    numeric_summary,
)
from evaluate_sensor_combined_native_time_gyro_relative_attitude import (
    runtime_families as sensor_combined_runtime_families,
    runtime_provenance_pass as sensor_combined_runtime_provenance_pass,
)
from evaluate_vehicle_attitude_historical_relative_attitude_ca import rotation_geodesic

SOURCE_COVERAGE_GATE = 0.99
SOURCE_RMSE_RATIO_GATE = 0.75
ANCHOR_MISMATCH_GATE_RAD = 1.0e-12
QUERY_MAPPING_GATE = 1.0
ROTATION_ORTHOGONALITY_TOLERANCE = 1.0e-6
ROTATION_DETERMINANT_TOLERANCE = 1.0e-6
TIME_TOLERANCE_S = 1.0e-12

PROVENANCE_MISMATCH = "VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_PROVENANCE_MISMATCH"
RUNTIME_SUPPORT_FAILED = "VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_RUNTIME_SUPPORT_FAILED"
SOURCE_NOT_SUPPORTED = "VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED"
SOURCE_SUPPORTED_CA_FAILED = (
    "VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED"
)
SUPPORTED = "VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SUPPORTED_FOR_HELDOUT_PLAN"

FROZEN_ELIGIBLE_RUNTIME_WINDOWS = 981
FROZEN_G2_RUNTIME_WINDOWS = 977


@dataclass(frozen=True)
class Vi0WindowBuild:
    window: RuntimeWindow
    omega_deck_radps: tuple[float, float, float]
    fit_residual_rad: tuple[float, ...]


def is_proper_rotation(rotation: np.ndarray) -> bool:
    matrix = np.asarray(rotation, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        return False
    orthogonality = float(np.linalg.norm(matrix.T @ matrix - np.eye(3), ord="fro"))
    determinant = float(np.linalg.det(matrix))
    return bool(
        orthogonality <= ROTATION_ORTHOGONALITY_TOLERANCE
        and abs(determinant - 1.0) <= ROTATION_DETERMINANT_TOLERANCE
    )


def so3_log(rotation: np.ndarray) -> np.ndarray:
    matrix = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    if not is_proper_rotation(matrix):
        raise ValueError("rotation must be finite and proper")
    cosine = min(1.0, max(-1.0, (float(np.trace(matrix)) - 1.0) * 0.5))
    theta = math.acos(cosine)
    vee = np.array(
        [
            matrix[2, 1] - matrix[1, 2],
            matrix[0, 2] - matrix[2, 0],
            matrix[1, 0] - matrix[0, 1],
        ],
        dtype=np.float64,
    )
    if theta < 1.0e-8:
        result = 0.5 * vee
    else:
        sine = math.sin(theta)
        if abs(sine) < 1.0e-12:
            raise ValueError("rotation logarithm is ill-conditioned near pi")
        result = (theta / (2.0 * sine)) * vee
    if not np.all(np.isfinite(result)):
        raise ValueError("rotation logarithm is not finite")
    return result


def recover_visual_board_rotation(frame: Any) -> np.ndarray:
    """Recover the raw PnP deck-to-camera rotation independent of absolute camera attitude."""
    _relative_position, relative_rotation = camera_relative_init(frame)
    rotation = np.asarray(relative_rotation, dtype=np.float64).reshape(3, 3)
    if not is_proper_rotation(rotation):
        raise ValueError("visual board rotation is invalid")
    return rotation


def _paired_windows_match(p0_window: RuntimeWindow, g2_window: RuntimeWindow) -> bool:
    if abs(float(p0_window.sample_time_s) - float(g2_window.sample_time_s)) > TIME_TOLERANCE_S:
        return False
    if len(p0_window.frames) != len(g2_window.frames):
        return False
    return all(
        abs(float(p0_frame.sample_time_s) - float(g2_frame.sample_time_s)) <= TIME_TOLERANCE_S
        for p0_frame, g2_frame in zip(p0_window.frames, g2_window.frames)
    )


def _deck_observations(
    p0_window: RuntimeWindow,
    g2_window: RuntimeWindow,
) -> tuple[list[float], list[np.ndarray], np.ndarray] | None:
    if not _paired_windows_match(p0_window, g2_window):
        return None
    if len(p0_window.frames) < 3:
        return None
    current_time = float(p0_window.frames[-1].sample_time_s)
    try:
        current_visual = recover_visual_board_rotation(p0_window.frames[-1])
    except ValueError:
        return None

    dt_values: list[float] = []
    deck_observations: list[np.ndarray] = []
    current_g2 = np.asarray(g2_window.frames[-1].rotation_ned_camera, dtype=np.float64)
    if not is_proper_rotation(current_g2):
        return None

    for p0_frame, g2_frame in zip(p0_window.frames[:-1], g2_window.frames[:-1]):
        dt_s = current_time - float(p0_frame.sample_time_s)
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            return None
        try:
            visual = recover_visual_board_rotation(p0_frame)
        except ValueError:
            return None
        historical_g2 = np.asarray(g2_frame.rotation_ned_camera, dtype=np.float64)
        if not is_proper_rotation(historical_g2):
            return None
        g2_relative = historical_g2.T @ current_g2
        deck_observation = visual.T @ g2_relative @ current_visual
        if not is_proper_rotation(deck_observation):
            return None
        dt_values.append(dt_s)
        deck_observations.append(deck_observation)

    if len(dt_values) < 2:
        return None
    return dt_values, deck_observations, current_visual


def fit_constant_deck_angular_rate(
    p0_window: RuntimeWindow,
    g2_window: RuntimeWindow,
) -> tuple[np.ndarray | None, tuple[float, ...] | None, str | None]:
    observations = _deck_observations(p0_window, g2_window)
    if observations is None:
        return None, None, "runtime_support"
    dt_values, deck_observations, _current_visual = observations

    def residual(values: Sequence[float]) -> np.ndarray:
        omega = np.asarray(values, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(omega)):
            return np.full(3 * len(dt_values), 1.0e6, dtype=np.float64)
        parts: list[np.ndarray] = []
        try:
            for dt_s, observed in zip(dt_values, deck_observations):
                predicted = so3_exp(omega * dt_s)
                parts.append(so3_log(predicted.T @ observed))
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
        return None, None, "optimizer_failure"
    omega = np.asarray(result.x, dtype=np.float64).reshape(3)
    if not result.success or not np.all(np.isfinite(omega)):
        return None, None, "optimizer_failure"
    final_residual = residual(omega).reshape(-1, 3)
    if not np.all(np.isfinite(final_residual)):
        return None, None, "nonfinite"
    residual_norm = tuple(float(np.linalg.norm(item)) for item in final_residual)
    return omega, residual_norm, None


def build_vi0_window(
    p0_window: RuntimeWindow,
    g2_window: RuntimeWindow,
) -> tuple[Vi0WindowBuild | None, str | None]:
    observations = _deck_observations(p0_window, g2_window)
    if observations is None:
        return None, "runtime_support"
    dt_values, _deck_observations_values, current_visual = observations
    omega, residual_norm, reason = fit_constant_deck_angular_rate(p0_window, g2_window)
    if omega is None or residual_norm is None:
        return None, reason or "optimizer_failure"

    current_p0 = p0_window.frames[-1]
    current_rotation = np.asarray(current_p0.rotation_ned_camera, dtype=np.float64)
    if not is_proper_rotation(current_rotation):
        return None, "nonfinite"

    rebuilt = []
    try:
        for p0_frame, dt_s in zip(p0_window.frames[:-1], dt_values):
            visual = recover_visual_board_rotation(p0_frame)
            deck_relative = so3_exp(omega * dt_s)
            camera_relative = visual @ deck_relative @ current_visual.T
            if not is_proper_rotation(camera_relative):
                return None, "nonfinite"
            historical_rotation = current_rotation @ camera_relative.T
            if not is_proper_rotation(historical_rotation):
                return None, "nonfinite"
            rebuilt.append(
                replace_camera_pose(
                    p0_frame,
                    p0_frame.camera_position_ned,
                    historical_rotation,
                )
            )
    except ValueError:
        return None, "nonfinite"

    rebuilt.append(current_p0)
    candidate = RuntimeWindow(p0_window.sample_time_s, tuple(rebuilt))
    anchor_error = rotation_geodesic(
        candidate.frames[-1].rotation_ned_camera,
        current_p0.rotation_ned_camera,
    )
    if anchor_error > ANCHOR_MISMATCH_GATE_RAD:
        return None, "anchor_mismatch"
    return (
        Vi0WindowBuild(
            candidate,
            tuple(float(value) for value in omega),
            residual_norm,
        ),
        None,
    )


def runtime_families(episode_root: Path) -> dict[str, Any]:
    """Construct complete P0/G2/VI0 runtime families without physical Ground Truth."""
    base = sensor_combined_runtime_families(episode_root)
    p0_windows: list[RuntimeWindow] = []
    g2_windows: list[RuntimeWindow] = []
    vi0_windows: list[RuntimeWindow] = []
    fit_residuals: list[float] = []
    fitted_omega_norms: list[float] = []
    runtime_support_failures = 0
    optimizer_failures = 0
    nonfinite_failures = 0
    anchor_failures = 0
    pairing_failures = 0
    other_failures = 0

    for p0_window, g2_window in zip(base["p0_windows"], base["g2_windows"]):
        if not _paired_windows_match(p0_window, g2_window):
            pairing_failures += 1
            continue
        built, reason = build_vi0_window(p0_window, g2_window)
        if built is None:
            if reason == "runtime_support":
                runtime_support_failures += 1
            elif reason == "optimizer_failure":
                optimizer_failures += 1
            elif reason == "nonfinite":
                nonfinite_failures += 1
            elif reason == "anchor_mismatch":
                anchor_failures += 1
            else:
                other_failures += 1
            continue
        p0_windows.append(p0_window)
        g2_windows.append(g2_window)
        vi0_windows.append(built.window)
        fit_residuals.extend(built.fit_residual_rad)
        fitted_omega_norms.append(float(np.linalg.norm(np.asarray(built.omega_deck_radps))))

    eligible = int(base["eligible_runtime_window_count"])
    return {
        "episode": str(episode_root),
        "eligible_runtime_window_count": eligible,
        "base_g2_origin_count": int(base["g2_origin_count"]),
        "base_g2_origin_coverage": float(base["g2_origin_coverage"]),
        "query_mapping_coverage": float(base["query_mapping_coverage"]),
        "vi0_origin_count": len(vi0_windows),
        "vi0_origin_coverage": len(vi0_windows) / eligible if eligible else 0.0,
        "runtime_support_rejected_origin_count": runtime_support_failures,
        "optimizer_failure_origin_count": optimizer_failures,
        "nonfinite_rejected_origin_count": nonfinite_failures,
        "anchor_rejected_origin_count": anchor_failures,
        "pairing_rejected_origin_count": pairing_failures,
        "other_rejected_origin_count": other_failures,
        "fit_residual_rad": numeric_summary(fit_residuals),
        "fitted_deck_angular_rate_norm_radps": numeric_summary(fitted_omega_norms),
        "sensor_combined_runtime_provenance": {
            key: value for key, value in base.items() if key not in ("p0_windows", "g2_windows")
        },
        "p0_windows": p0_windows,
        "g2_windows": g2_windows,
        "vi0_windows": vi0_windows,
    }


def predecessor_provenance_pass(families: dict[str, Any]) -> bool:
    base = families["sensor_combined_runtime_provenance"]
    return bool(
        sensor_combined_runtime_provenance_pass(base)
        and int(base["eligible_runtime_window_count"]) == FROZEN_ELIGIBLE_RUNTIME_WINDOWS
        and int(base["g2_origin_count"]) == FROZEN_G2_RUNTIME_WINDOWS
        and abs(float(base["query_mapping_coverage"]) - QUERY_MAPPING_GATE) <= 1.0e-12
    )


def runtime_support_pass(families: dict[str, Any]) -> bool:
    return bool(
        families["vi0_origin_coverage"] >= SOURCE_COVERAGE_GATE - 1.0e-12
        and abs(float(families["query_mapping_coverage"]) - QUERY_MAPPING_GATE) <= 1.0e-12
    )


def source_gates(
    runtime_coverage: float,
    query_mapping_coverage: float,
    gt_missing_count: int,
    anchor_max_rad: float | None,
    mutation_count: int,
    pooled_ratio: float | None,
    vi0_p95: float | None,
    p0_p95: float | None,
    oldest_ratio: float | None,
) -> dict[str, bool]:
    return {
        "runtime_coverage": runtime_coverage >= SOURCE_COVERAGE_GATE - 1.0e-12,
        "query_mapping_coverage": abs(query_mapping_coverage - QUERY_MAPPING_GATE) <= 1.0e-12,
        "gt_common_support": gt_missing_count == 0,
        "current_anchor": anchor_max_rad is not None and anchor_max_rad <= ANCHOR_MISMATCH_GATE_RAD,
        "nonattitude_invariants": mutation_count == 0,
        "pooled_rmse_ratio": pooled_ratio is not None
        and pooled_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
        "pooled_p95": vi0_p95 is not None and p0_p95 is not None and vi0_p95 <= p0_p95 + 1.0e-12,
        "oldest_rmse_ratio": oldest_ratio is not None
        and oldest_ratio <= SOURCE_RMSE_RATIO_GATE + 1.0e-12,
    }


def score_relative_attitude_source(
    families: dict[str, Any],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    p0_pool: list[float] = []
    g2_pool: list[float] = []
    vi0_pool: list[float] = []
    p0_oldest: list[float] = []
    g2_oldest: list[float] = []
    vi0_oldest: list[float] = []
    anchor_errors: list[float] = []
    gt_missing = 0
    camera_position_mutation_count = 0
    raw_pixel_mutation_count = 0
    relative_init_mutation_count = 0

    for p0_item, g2_item, vi0_item in zip(
        families["p0_windows"], families["g2_windows"], families["vi0_windows"]
    ):
        current_truth = interpolate_ground_truth_pose(uav_truth, p0_item.frames[-1].sample_time_s)
        if current_truth is None:
            gt_missing += 1
            continue
        _gt_pos_current, gt_rot_current = ground_truth_camera_pose(
            current_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        per_p0: list[float] = []
        per_g2: list[float] = []
        per_vi0: list[float] = []
        valid = True
        for p0_frame, g2_frame, vi0_frame in zip(
            p0_item.frames[:-1], g2_item.frames[:-1], vi0_item.frames[:-1]
        ):
            historical_truth = interpolate_ground_truth_pose(uav_truth, p0_frame.sample_time_s)
            if historical_truth is None:
                valid = False
                break
            _gt_pos, gt_rot = ground_truth_camera_pose(
                historical_truth, camera_translation_frd_m, camera_orientation_wxyz
            )
            gt_relative = gt_rot.T @ gt_rot_current
            current_p0 = p0_item.frames[-1].rotation_ned_camera
            current_g2 = g2_item.frames[-1].rotation_ned_camera
            current_vi0 = vi0_item.frames[-1].rotation_ned_camera
            per_p0.append(rotation_geodesic(p0_frame.rotation_ned_camera.T @ current_p0, gt_relative))
            per_g2.append(rotation_geodesic(g2_frame.rotation_ned_camera.T @ current_g2, gt_relative))
            per_vi0.append(rotation_geodesic(vi0_frame.rotation_ned_camera.T @ current_vi0, gt_relative))

            if not np.array_equal(p0_frame.camera_position_ned, vi0_frame.camera_position_ned):
                camera_position_mutation_count += 1
            if not np.array_equal(p0_frame.image_points_px, vi0_frame.image_points_px):
                raw_pixel_mutation_count += 1
            p0_init_pos, p0_init_rot = camera_relative_init(p0_frame)
            vi0_init_pos, vi0_init_rot = camera_relative_init(vi0_frame)
            if (
                float(np.linalg.norm(p0_init_pos - vi0_init_pos)) > 1.0e-12
                or rotation_geodesic(p0_init_rot, vi0_init_rot) > 1.0e-7
            ):
                relative_init_mutation_count += 1
        if not valid or not per_p0:
            gt_missing += 1
            continue
        p0_pool.extend(per_p0)
        g2_pool.extend(per_g2)
        vi0_pool.extend(per_vi0)
        p0_oldest.append(per_p0[0])
        g2_oldest.append(per_g2[0])
        vi0_oldest.append(per_vi0[0])
        anchor_errors.append(
            rotation_geodesic(
                p0_item.frames[-1].rotation_ned_camera,
                vi0_item.frames[-1].rotation_ned_camera,
            )
        )

    p0_pool_summary = numeric_summary(p0_pool)
    g2_pool_summary = numeric_summary(g2_pool)
    vi0_pool_summary = numeric_summary(vi0_pool)
    p0_oldest_summary = numeric_summary(p0_oldest)
    g2_oldest_summary = numeric_summary(g2_oldest)
    vi0_oldest_summary = numeric_summary(vi0_oldest)
    anchor_summary = numeric_summary(anchor_errors)
    pooled_ratio = (
        float(vi0_pool_summary["rmse"]) / float(p0_pool_summary["rmse"])
        if p0_pool_summary["rmse"] not in (None, 0.0) and vi0_pool_summary["rmse"] is not None
        else None
    )
    oldest_ratio = (
        float(vi0_oldest_summary["rmse"]) / float(p0_oldest_summary["rmse"])
        if p0_oldest_summary["rmse"] not in (None, 0.0) and vi0_oldest_summary["rmse"] is not None
        else None
    )
    mutation_count = camera_position_mutation_count + raw_pixel_mutation_count + relative_init_mutation_count
    gates = source_gates(
        families["vi0_origin_coverage"],
        families["query_mapping_coverage"],
        gt_missing,
        anchor_summary["max"],
        mutation_count,
        pooled_ratio,
        vi0_pool_summary["p95"],
        p0_pool_summary["p95"],
        oldest_ratio,
    )
    return {
        "gt_common_origin_count": len(p0_oldest),
        "gt_missing_origin_count": gt_missing,
        "p0_pooled_relative_rotation_error_rad": p0_pool_summary,
        "g2_pooled_relative_rotation_error_rad": g2_pool_summary,
        "vi0_pooled_relative_rotation_error_rad": vi0_pool_summary,
        "p0_oldest_relative_rotation_error_rad": p0_oldest_summary,
        "g2_oldest_relative_rotation_error_rad": g2_oldest_summary,
        "vi0_oldest_relative_rotation_error_rad": vi0_oldest_summary,
        "vi0_to_p0_pooled_rmse_ratio": pooled_ratio,
        "vi0_to_p0_oldest_rmse_ratio": oldest_ratio,
        "current_anchor_mismatch_rad": anchor_summary,
        "camera_position_mutation_count": camera_position_mutation_count,
        "raw_pixel_mutation_count": raw_pixel_mutation_count,
        "camera_relative_init_mutation_count": relative_init_mutation_count,
        "gates": gates,
        "passed": all(gates.values()),
    }


def classify(
    provenance_pass: bool,
    runtime_pass: bool,
    source_pass: bool,
    ca_pass: bool,
) -> str:
    if not provenance_pass:
        return PROVENANCE_MISMATCH
    if not runtime_pass:
        return RUNTIME_SUPPORT_FAILED
    if not source_pass:
        return SOURCE_NOT_SUPPORTED
    if not ca_pass:
        return SOURCE_SUPPORTED_CA_FAILED
    return SUPPORTED


def evaluate(episode_root: Path, *, max_workers: int | None = None) -> dict[str, Any]:
    families = runtime_families(episode_root)
    provenance_pass = predecessor_provenance_pass(families)
    runtime_pass = runtime_support_pass(families)
    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "ca_window_s": 0.15,
            "source_coverage_gate": SOURCE_COVERAGE_GATE,
            "source_rmse_ratio_gate": SOURCE_RMSE_RATIO_GATE,
            "query_mapping_gate": QUERY_MAPPING_GATE,
            "anchor_mismatch_gate_rad": ANCHOR_MISMATCH_GATE_RAD,
            "deck_motion_model": "single constant angular-rate vector fit by ordinary least squares",
            "inertial_factor": "existing SensorCombined PX4-native G2 relative camera propagation",
            "visual_factor": "raw Planar-Board PnP deck-to-camera orientation",
        },
        "runtime_source": {
            key: value
            for key, value in families.items()
            if key not in ("p0_windows", "g2_windows", "vi0_windows")
        },
        "provenance_pass": provenance_pass,
        "runtime_support_pass": runtime_pass,
        "relative_attitude_source_score": None,
        "vi0_ca_score": None,
        "ca_solver_accessed": False,
        "held_out_accessed": False,
        "ground_truth_usage": (
            "P0/G2/VI0 runtime histories and rejection reasons are complete before physical GT is loaded; "
            "GT is used only for offline relative-attitude and conditional endpoint-velocity scoring"
        ),
    }
    if not provenance_pass:
        result["conclusion"] = PROVENANCE_MISMATCH
        return result
    if not runtime_pass:
        result["conclusion"] = RUNTIME_SUPPORT_FAILED
        return result

    _deck_pose_gt, uav_pose_gt = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    source_score = score_relative_attitude_source(
        families,
        uav_pose_gt,
        camera_translation,
        camera_orientation,
    )
    result["relative_attitude_source_score"] = source_score
    if not source_score["passed"]:
        result["conclusion"] = SOURCE_NOT_SUPPORTED
        return result

    deck_truth = load_deck_truth(episode_root)
    candidates, solver_failures = solve_runtime_windows(families["vi0_windows"], max_workers=max_workers)
    result["ca_solver_accessed"] = True
    ca_score = score_branch(
        candidates,
        deck_truth,
        int(families["vi0_origin_count"]),
        window_insufficient_count=0,
        camera_trajectory_unavailable_count=0,
        oracle_support_missing_count=0,
        solver_failure_count=solver_failures,
    )
    result["vi0_ca_score"] = ca_score
    result["conclusion"] = classify(True, True, True, bool(ca_score["passed"]))
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] in (PROVENANCE_MISMATCH, RUNTIME_SUPPORT_FAILED) else 0


if __name__ == "__main__":
    raise SystemExit(main())
