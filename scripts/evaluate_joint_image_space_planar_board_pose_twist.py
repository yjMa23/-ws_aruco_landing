#!/usr/bin/env python3
"""Qualify causal joint image-space Marine Planar-Board pose/twist estimation."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np
from scipy.optimize import least_squares

from evaluate_deck_motion_shadow import (
    RigidState,
    interpolate_truth,
    load_ros_modules,
    percentile,
    resolve_bag_uri,
    stamp_seconds,
)
from evaluate_raw_image_multiframe_planar_board_twist import (
    CAMERA_INFO_TOPIC,
    RAW_IMAGE_TOPIC,
    BoardCalibration,
    BoardPose,
    CameraInfoSample,
    OdomSample,
    board_marker_object_corners,
    dictionary_from_name,
    estimate_planar_board_pose,
    image_to_gray,
    interpolate_vehicle_odometry,
    load_deck_truth,
    load_runtime_support,
    load_static_config,
    nearest_camera_info,
    numeric_summary,
    quaternion_to_rotation_matrix,
)

WINDOWS_S = (0.10, 0.15, 0.20)
MINIMUM_FRAMES = 3
MINIMUM_SPAN_S = 0.06
MINIMUM_CORNER_OBSERVATIONS = 24
LAG_GRID_S = (0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30)
COVERAGE_GATE = 0.90
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
BEST_LAG_GATE_S = 0.10
REPROJECTION_P95_GATE_PX = 2.0
MINIMUM_DEPTH_M = 1.0e-6
MINIMUM_FACING_NORMAL_Z = 1.0e-6
MAX_NFEV = 50
OPT_TOL = 1.0e-8
INVALID_RESIDUAL_PX = 1.0e6

SUPPORTED = (
    "JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_"
    "SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION"
)
NOT_SUPPORTED = "JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED"

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class CornerFrame:
    sample_time_s: float
    camera_matrix: np.ndarray
    distortion: np.ndarray
    camera_position_ned: np.ndarray
    rotation_ned_camera: np.ndarray
    object_points_deck: np.ndarray
    image_points_px: np.ndarray
    init_position_ned: np.ndarray
    init_rotation_ned_deck: np.ndarray


@dataclass(frozen=True)
class JointCandidate:
    sample_time_s: float
    position_ned: Vector3
    rotation_ned_deck: np.ndarray
    linear_velocity_ned_mps: Vector3
    angular_velocity_ned_radps: Vector3
    residual_pixel_errors: tuple[float, ...]
    solver_nfev: int


def so3_exp(rotation_vector: Sequence[float]) -> np.ndarray:
    vector = np.asarray(rotation_vector, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(vector)):
        raise ValueError("rotation vector must be finite")
    theta = float(np.linalg.norm(vector))
    skew = np.array(
        [[0.0, -vector[2], vector[1]], [vector[2], 0.0, -vector[0]], [-vector[1], vector[0], 0.0]],
        dtype=np.float64,
    )
    if theta < 1.0e-8:
        return np.eye(3) + skew + 0.5 * (skew @ skew)
    a = math.sin(theta) / theta
    b = (1.0 - math.cos(theta)) / (theta * theta)
    return np.eye(3) + a * skew + b * (skew @ skew)


def compose_camera_pose(
    odometry: OdomSample,
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> tuple[np.ndarray, np.ndarray]:
    rotation_ned_body = quaternion_to_rotation_matrix(odometry.orientation_wxyz)
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation_wxyz)
    camera_position = np.asarray(odometry.position_ned, dtype=np.float64) + rotation_ned_body @ np.asarray(
        camera_translation_frd_m, dtype=np.float64
    )
    return camera_position, rotation_ned_body @ rotation_body_camera


def deck_init_from_current_pnp(
    camera_position_ned: np.ndarray,
    rotation_ned_camera: np.ndarray,
    pose_camera_deck: BoardPose,
) -> tuple[np.ndarray, np.ndarray]:
    position = camera_position_ned + rotation_ned_camera @ pose_camera_deck.tvec_camera_deck.reshape(3)
    rotation = rotation_ned_camera @ pose_camera_deck.rotation_camera_deck
    return position, rotation


def board_observations(
    detected_ids: Sequence[int],
    detected_corners: Sequence[np.ndarray],
    calibrations: Sequence[BoardCalibration],
) -> tuple[np.ndarray, np.ndarray] | None:
    calibration_by_id = {item.marker_id: item for item in calibrations}
    used: set[int] = set()
    object_parts: list[np.ndarray] = []
    image_parts: list[np.ndarray] = []
    for marker_id, corners in zip(detected_ids, detected_corners):
        if marker_id not in calibration_by_id or marker_id in used:
            continue
        image = np.asarray(corners, dtype=np.float64).reshape(-1, 2)
        if image.shape != (4, 2) or not np.all(np.isfinite(image)):
            continue
        object_parts.append(board_marker_object_corners(calibration_by_id[marker_id]))
        image_parts.append(image)
        used.add(marker_id)
    if len(used) < 2:
        return None
    return np.concatenate(object_parts, axis=0), np.concatenate(image_parts, axis=0)


def predict_board_corner_pixels(
    frame: CornerFrame,
    current_position_ned: np.ndarray,
    current_rotation_ned_deck: np.ndarray,
    linear_velocity_ned_mps: np.ndarray,
    angular_velocity_ned_radps: np.ndarray,
    origin_time_s: float,
) -> tuple[np.ndarray, np.ndarray]:
    tau = frame.sample_time_s - origin_time_s
    deck_position = current_position_ned + linear_velocity_ned_mps * tau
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


def joint_reprojection_residual(
    state: Sequence[float],
    frames: Sequence[CornerFrame],
    origin_time_s: float,
    init_position_ned: np.ndarray,
    init_rotation_ned_deck: np.ndarray,
) -> np.ndarray:
    values = np.asarray(state, dtype=np.float64).reshape(12)
    residual_count = 2 * sum(frame.image_points_px.shape[0] for frame in frames)
    if not np.all(np.isfinite(values)):
        return np.full(residual_count, INVALID_RESIDUAL_PX, dtype=np.float64)
    current_position = init_position_ned + values[0:3]
    current_rotation = so3_exp(values[3:6]) @ init_rotation_ned_deck
    linear_velocity = values[6:9]
    angular_velocity = values[9:12]
    residuals: list[np.ndarray] = []
    for frame in frames:
        try:
            pixels, depths = predict_board_corner_pixels(
                frame,
                current_position,
                current_rotation,
                linear_velocity,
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


def collect_causal_corner_window(
    frames: Sequence[CornerFrame], origin_time_s: float, window_s: float
) -> list[CornerFrame]:
    return [
        frame
        for frame in frames
        if origin_time_s - window_s - 1.0e-12
        <= frame.sample_time_s
        <= origin_time_s + 1.0e-12
    ]


def window_has_minimum_evidence(frames: Sequence[CornerFrame]) -> bool:
    if len(frames) < MINIMUM_FRAMES:
        return False
    if frames[-1].sample_time_s - frames[0].sample_time_s + 1.0e-12 < MINIMUM_SPAN_S:
        return False
    corner_count = sum(frame.image_points_px.shape[0] for frame in frames)
    return corner_count >= MINIMUM_CORNER_OBSERVATIONS


def final_current_pose_is_physical(
    current_frame: CornerFrame,
    current_position_ned: np.ndarray,
    current_rotation_ned_deck: np.ndarray,
) -> bool:
    rotation_camera_deck = current_frame.rotation_ned_camera.T @ current_rotation_ned_deck
    translation_camera_deck = current_frame.rotation_ned_camera.T @ (
        current_position_ned - current_frame.camera_position_ned
    )
    camera_points = (
        rotation_camera_deck @ current_frame.object_points_deck.T
    ).T + translation_camera_deck
    normal_camera = rotation_camera_deck @ np.array([0.0, 0.0, 1.0])
    return bool(
        np.all(np.isfinite(camera_points))
        and np.all(camera_points[:, 2] > MINIMUM_DEPTH_M)
        and np.all(np.isfinite(normal_camera))
        and normal_camera[2] < -MINIMUM_FACING_NORMAL_Z
    )


def solve_joint_pose_twist(frames: Sequence[CornerFrame]) -> JointCandidate | None:
    if not frames or not window_has_minimum_evidence(frames):
        return None
    current = frames[-1]
    origin_time = current.sample_time_s
    initial = np.zeros(12, dtype=np.float64)
    try:
        result = least_squares(
            joint_reprojection_residual,
            initial,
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
    state = np.asarray(result.x, dtype=np.float64).reshape(12)
    if not result.success or not np.all(np.isfinite(state)):
        return None
    current_position = current.init_position_ned + state[0:3]
    current_rotation = so3_exp(state[3:6]) @ current.init_rotation_ned_deck
    linear_velocity = state[6:9]
    angular_velocity = state[9:12]
    residual = joint_reprojection_residual(
        state, frames, origin_time, current.init_position_ned, current.init_rotation_ned_deck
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
    return JointCandidate(
        origin_time,
        tuple(float(value) for value in current_position),  # type: ignore[arg-type]
        current_rotation,
        tuple(float(value) for value in linear_velocity),  # type: ignore[arg-type]
        tuple(float(value) for value in angular_velocity),  # type: ignore[arg-type]
        tuple(float(value) for value in pixel_errors),
        int(result.nfev),
    )


def load_corner_frames(episode_root: Path) -> dict[str, Any]:
    calibrations, max_rmse, camera_translation, camera_orientation, dictionary_name = load_static_config(
        episode_root
    )
    camera_info, odometry, support_counts = load_runtime_support(episode_root)
    dictionary = dictionary_from_name(dictionary_name)
    detector_parameters = cv2.aruco.DetectorParameters_create()
    detector_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if RAW_IMAGE_TOPIC not in topic_types:
        raise RuntimeError("bag is missing raw image topic")
    image_type = get_message(topic_types[RAW_IMAGE_TOPIC])

    frames: list[CornerFrame] = []
    previous_pose: BoardPose | None = None
    raw_image_count = 0
    info_missing = 0
    odom_missing = 0
    board_missing = 0
    marker_distribution: dict[int, int] = {}
    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        if topic != RAW_IMAGE_TOPIC:
            continue
        message = deserialize_message(serialized, image_type)
        raw_image_count += 1
        sample_time_s = stamp_seconds(message.header.stamp)
        info = nearest_camera_info(camera_info, sample_time_s)
        if info is None:
            info_missing += 1
            previous_pose = None
            continue
        odom = interpolate_vehicle_odometry(odometry, sample_time_s)
        if odom is None:
            odom_missing += 1
            previous_pose = None
            continue
        gray = image_to_gray(message)
        corners_raw, ids_raw, _rejected = cv2.aruco.detectMarkers(
            gray, dictionary, parameters=detector_parameters
        )
        ids = [] if ids_raw is None else [int(value) for value in ids_raw.reshape(-1)]
        corners = [np.asarray(item, dtype=np.float64).reshape(4, 2) for item in corners_raw]
        board_ids = {item.marker_id for item in calibrations}
        count = len({marker_id for marker_id in ids if marker_id in board_ids})
        marker_distribution[count] = marker_distribution.get(count, 0) + 1
        observations = board_observations(ids, corners, calibrations)
        pose = estimate_planar_board_pose(
            ids,
            corners,
            calibrations,
            info.camera_matrix,
            info.distortion,
            max_rmse,
            previous_pose,
        )
        if observations is None or pose is None:
            board_missing += 1
            previous_pose = None
            continue
        previous_pose = pose
        object_points, image_points = observations
        camera_position, rotation_ned_camera = compose_camera_pose(
            odom, camera_translation, camera_orientation
        )
        init_position, init_rotation = deck_init_from_current_pnp(
            camera_position, rotation_ned_camera, pose
        )
        frames.append(
            CornerFrame(
                sample_time_s,
                info.camera_matrix,
                info.distortion,
                camera_position,
                rotation_ned_camera,
                object_points,
                image_points,
                init_position,
                init_rotation,
            )
        )
    frames.sort(key=lambda frame: frame.sample_time_s)
    return {
        "episode": str(episode_root),
        "ground_truth_usage": "none in candidate generation",
        "raw_image_count": raw_image_count,
        "eligible_origin_count": len(frames),
        "camera_info_missing_count": info_missing,
        "vehicle_odometry_missing_count": odom_missing,
        "board_observation_or_init_missing_count": board_missing,
        "detected_board_marker_count_distribution": {
            str(key): value for key, value in sorted(marker_distribution.items())
        },
        "runtime_support_topic_counts": support_counts,
        "frames": frames,
    }


def generate_joint_source(episode_root: Path) -> dict[str, Any]:
    loaded = load_corner_frames(episode_root)
    frames: list[CornerFrame] = loaded["frames"]
    candidates: dict[float, list[JointCandidate]] = {window: [] for window in WINDOWS_S}
    insufficient: dict[float, int] = {window: 0 for window in WINDOWS_S}
    solver_failures: dict[float, int] = {window: 0 for window in WINDOWS_S}
    for origin in frames:
        for window in WINDOWS_S:
            causal = collect_causal_corner_window(frames, origin.sample_time_s, window)
            if not window_has_minimum_evidence(causal):
                insufficient[window] += 1
                continue
            candidate = solve_joint_pose_twist(causal)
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


def joint_source_quality_gates(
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
        "horizontal_velocity_rmse": (
            rmse_mps is not None and rmse_mps <= VELOCITY_RMSE_GATE_MPS + 1.0e-12
        ),
        "horizontal_velocity_p95": (
            p95_mps is not None and p95_mps <= VELOCITY_P95_GATE_MPS + 1.0e-12
        ),
        "best_lag": best_lag_s is not None and best_lag_s <= BEST_LAG_GATE_S + 1.0e-12,
        "reprojection_p95": (
            reprojection_p95_px is not None
            and reprojection_p95_px <= REPROJECTION_P95_GATE_PX + 1.0e-12
        ),
    }


def score_joint_source(
    candidates: Sequence[JointCandidate], truth: Sequence[RigidState], eligible_origin_count: int
) -> dict[str, Any]:
    lag_errors: dict[float, list[float]] = {lag: [] for lag in LAG_GRID_S}
    pixel_errors: list[float] = []
    nfev: list[float] = []
    nonfinite_count = 0
    for candidate in candidates:
        values = (*candidate.linear_velocity_ned_mps, *candidate.angular_velocity_ned_radps)
        if not all(math.isfinite(value) for value in values):
            nonfinite_count += 1
            continue
        pixel_errors.extend(candidate.residual_pixel_errors)
        nfev.append(float(candidate.solver_nfev))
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
    gates = joint_source_quality_gates(
        coverage, nonfinite_count, rmse, p95, best_lag, reprojection_p95
    )
    return {
        "candidate_count": len(candidates),
        "eligible_origin_count": eligible_origin_count,
        "coverage": coverage,
        "nonfinite_candidate_count": nonfinite_count,
        "horizontal_velocity_error_mps": numeric_summary(zero),
        "horizontal_velocity_rmse_mps": rmse,
        "horizontal_velocity_p95_mps": p95,
        "lag_rmse_mps": {format(lag, ".2f"): lag_rmse[lag] for lag in LAG_GRID_S},
        "best_lag_s": best_lag,
        "reprojection_error_px": numeric_summary(pixel_errors),
        "solver_nfev": numeric_summary(nfev),
        "gates": gates,
        "passed": all(gates.values()),
    }


def select_design_window(scores: dict[float, dict[str, Any]]) -> float | None:
    qualified = [
        (float(score["horizontal_velocity_rmse_mps"]), window)
        for window, score in scores.items()
        if score.get("passed") and score.get("horizontal_velocity_rmse_mps") is not None
    ]
    if not qualified:
        return None
    qualified.sort(key=lambda item: (item[0], item[1]))
    return qualified[0][1]


def serializable_source(source: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in source.items() if key != "candidates"}


def evaluate(design_root: Path, held_out_root: Path) -> dict[str, Any]:
    design_source = generate_joint_source(design_root)
    design_truth = load_deck_truth(design_root)
    design_scores = {
        window: score_joint_source(
            design_source["candidates"][window],
            design_truth,
            design_source["eligible_origin_count"],
        )
        for window in WINDOWS_S
    }
    selected = select_design_window(design_scores)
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

    held_source = generate_joint_source(held_out_root)
    held_truth = load_deck_truth(held_out_root)
    held_score = score_joint_source(
        held_source["candidates"][selected], held_truth, held_source["eligible_origin_count"]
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
