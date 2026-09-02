#!/usr/bin/env python3
"""Diagnose runtime PX4/body-to-camera motion compensation consistency."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_joint_image_space_planar_board_pose_twist import (
    compose_camera_pose,
    load_corner_frames,
)
from evaluate_raw_image_multiframe_planar_board_twist import (
    OdomSample,
    interpolate_vehicle_odometry,
    load_runtime_support,
    load_static_config,
    numeric_summary,
    quaternion_to_rotation_matrix,
)

OFFSET_GRID_S = (-0.100, -0.075, -0.050, -0.025, 0.000, 0.025, 0.050, 0.075, 0.100)
MOTION_WINDOW_S = 0.20
MATERIAL_RATIO_GATE = 0.70
ABSOLUTE_EQUIVALENT_VELOCITY_RMSE_GATE_MPS = 0.10
MINIMUM_MATERIAL_OFFSET_S = 0.025

TIMING_OFFSET_MATERIAL = "TIMING_OFFSET_MATERIAL"
TIMING_OFFSET_PARTIAL = "TIMING_OFFSET_PARTIAL"
TIMING_NOT_DOMINANT = "TIMING_NOT_DOMINANT"


@dataclass(frozen=True)
class PoseMatrices:
    position_ned: np.ndarray
    rotation_ned_body: np.ndarray
    camera_position_ned: np.ndarray
    rotation_ned_camera: np.ndarray


def rotation_geodesic_error_rad(first: np.ndarray, second: np.ndarray) -> float:
    first = np.asarray(first, dtype=np.float64).reshape(3, 3)
    second = np.asarray(second, dtype=np.float64).reshape(3, 3)
    delta = first.T @ second
    cosine = min(1.0, max(-1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.acos(cosine)


def runtime_pose_matrices(
    odometry: OdomSample,
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> PoseMatrices:
    camera_position, camera_rotation = compose_camera_pose(
        odometry, camera_translation_frd_m, camera_orientation_wxyz
    )
    return PoseMatrices(
        np.asarray(odometry.position_ned, dtype=np.float64),
        quaternion_to_rotation_matrix(odometry.orientation_wxyz),
        camera_position,
        camera_rotation,
    )


def ground_truth_pose_matrices(
    uav_pose: GroundTruthPose,
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> PoseMatrices:
    camera_position, camera_rotation = ground_truth_camera_pose(
        uav_pose, camera_translation_frd_m, camera_orientation_wxyz
    )
    return PoseMatrices(
        np.asarray(uav_pose.position_ned, dtype=np.float64),
        quaternion_to_rotation_matrix(uav_pose.orientation_wxyz),
        camera_position,
        camera_rotation,
    )


def relative_translation_error(
    recorded_now: np.ndarray,
    recorded_previous: np.ndarray,
    truth_now: np.ndarray,
    truth_previous: np.ndarray,
) -> tuple[float, float]:
    recorded_delta = np.asarray(recorded_now, dtype=np.float64) - np.asarray(
        recorded_previous, dtype=np.float64
    )
    truth_delta = np.asarray(truth_now, dtype=np.float64) - np.asarray(
        truth_previous, dtype=np.float64
    )
    error = recorded_delta - truth_delta
    return float(math.hypot(error[0], error[1])), float(np.linalg.norm(error))


def relative_rotation_increment_error_rad(
    recorded_now: np.ndarray,
    recorded_previous: np.ndarray,
    truth_now: np.ndarray,
    truth_previous: np.ndarray,
) -> float:
    recorded_increment = np.asarray(recorded_previous, dtype=np.float64).T @ np.asarray(
        recorded_now, dtype=np.float64
    )
    truth_increment = np.asarray(truth_previous, dtype=np.float64).T @ np.asarray(
        truth_now, dtype=np.float64
    )
    return rotation_geodesic_error_rad(recorded_increment, truth_increment)


def motion_equivalent_horizontal_velocity_error(
    horizontal_displacement_error_m: float, motion_window_s: float = MOTION_WINDOW_S
) -> float:
    if not math.isfinite(horizontal_displacement_error_m) or motion_window_s <= 0.0:
        raise ValueError("finite displacement error and positive motion window are required")
    return horizontal_displacement_error_m / motion_window_s


def generate_runtime_samples(
    image_times_s: Sequence[float],
    odometry: Sequence[OdomSample],
    offset_s: float,
) -> dict[float, OdomSample]:
    """Generate shifted runtime body samples without any Ground Truth input."""
    generated: dict[float, OdomSample] = {}
    for image_time_s in image_times_s:
        sample = interpolate_vehicle_odometry(odometry, image_time_s + offset_s)
        if sample is not None:
            generated[image_time_s] = sample
    return generated


def rmse(values: Sequence[float]) -> float | None:
    if not values:
        return None
    return math.sqrt(sum(value * value for value in values) / len(values))


def score_offset(
    image_times_s: Sequence[float],
    odometry: Sequence[OdomSample],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
    offset_s: float,
) -> dict[str, Any]:
    common_origin_count = len(image_times_s)
    runtime_now = generate_runtime_samples(image_times_s, odometry, offset_s)

    previous_times = [time_s - MOTION_WINDOW_S for time_s in image_times_s]
    runtime_previous = generate_runtime_samples(previous_times, odometry, offset_s)

    body_position_error: list[float] = []
    body_orientation_error: list[float] = []
    camera_position_error: list[float] = []
    camera_orientation_error: list[float] = []

    body_horizontal_relative_error: list[float] = []
    body_3d_relative_error: list[float] = []
    body_relative_rotation_error: list[float] = []
    body_equivalent_velocity_error: list[float] = []

    camera_horizontal_relative_error: list[float] = []
    camera_3d_relative_error: list[float] = []
    camera_relative_rotation_error: list[float] = []
    camera_equivalent_velocity_error: list[float] = []

    absolute_valid_count = 0
    relative_valid_count = 0

    for time_s in image_times_s:
        recorded = runtime_now.get(time_s)
        truth_pose = interpolate_ground_truth_pose(uav_truth, time_s)
        if recorded is not None and truth_pose is not None:
            recorded_pose = runtime_pose_matrices(
                recorded, camera_translation_frd_m, camera_orientation_wxyz
            )
            truth = ground_truth_pose_matrices(
                truth_pose, camera_translation_frd_m, camera_orientation_wxyz
            )
            absolute_valid_count += 1
            body_position_error.append(
                float(np.linalg.norm(recorded_pose.position_ned - truth.position_ned))
            )
            body_orientation_error.append(
                rotation_geodesic_error_rad(
                    recorded_pose.rotation_ned_body, truth.rotation_ned_body
                )
            )
            camera_position_error.append(
                float(
                    np.linalg.norm(
                        recorded_pose.camera_position_ned - truth.camera_position_ned
                    )
                )
            )
            camera_orientation_error.append(
                rotation_geodesic_error_rad(
                    recorded_pose.rotation_ned_camera, truth.rotation_ned_camera
                )
            )

        previous_time_s = time_s - MOTION_WINDOW_S
        recorded_previous = runtime_previous.get(previous_time_s)
        truth_previous_pose = interpolate_ground_truth_pose(uav_truth, previous_time_s)
        if (
            recorded is None
            or recorded_previous is None
            or truth_pose is None
            or truth_previous_pose is None
        ):
            continue

        recorded_pose = runtime_pose_matrices(
            recorded, camera_translation_frd_m, camera_orientation_wxyz
        )
        recorded_previous_pose = runtime_pose_matrices(
            recorded_previous, camera_translation_frd_m, camera_orientation_wxyz
        )
        truth = ground_truth_pose_matrices(
            truth_pose, camera_translation_frd_m, camera_orientation_wxyz
        )
        truth_previous = ground_truth_pose_matrices(
            truth_previous_pose, camera_translation_frd_m, camera_orientation_wxyz
        )
        relative_valid_count += 1

        body_horizontal, body_3d = relative_translation_error(
            recorded_pose.position_ned,
            recorded_previous_pose.position_ned,
            truth.position_ned,
            truth_previous.position_ned,
        )
        body_horizontal_relative_error.append(body_horizontal)
        body_3d_relative_error.append(body_3d)
        body_relative_rotation_error.append(
            relative_rotation_increment_error_rad(
                recorded_pose.rotation_ned_body,
                recorded_previous_pose.rotation_ned_body,
                truth.rotation_ned_body,
                truth_previous.rotation_ned_body,
            )
        )
        body_equivalent_velocity_error.append(
            motion_equivalent_horizontal_velocity_error(body_horizontal)
        )

        camera_horizontal, camera_3d = relative_translation_error(
            recorded_pose.camera_position_ned,
            recorded_previous_pose.camera_position_ned,
            truth.camera_position_ned,
            truth_previous.camera_position_ned,
        )
        camera_horizontal_relative_error.append(camera_horizontal)
        camera_3d_relative_error.append(camera_3d)
        camera_relative_rotation_error.append(
            relative_rotation_increment_error_rad(
                recorded_pose.rotation_ned_camera,
                recorded_previous_pose.rotation_ned_camera,
                truth.rotation_ned_camera,
                truth_previous.rotation_ned_camera,
            )
        )
        camera_equivalent_velocity_error.append(
            motion_equivalent_horizontal_velocity_error(camera_horizontal)
        )

    return {
        "offset_s": offset_s,
        "common_origin_count": common_origin_count,
        "absolute_valid_count": absolute_valid_count,
        "relative_motion_valid_count": relative_valid_count,
        "absolute_pose_coverage": (
            absolute_valid_count / common_origin_count if common_origin_count else 0.0
        ),
        "relative_motion_coverage": (
            relative_valid_count / common_origin_count if common_origin_count else 0.0
        ),
        "body": {
            "absolute_position_error_m": numeric_summary(body_position_error),
            "absolute_orientation_error_rad": numeric_summary(body_orientation_error),
            "horizontal_relative_displacement_error_m": numeric_summary(
                body_horizontal_relative_error
            ),
            "relative_displacement_3d_error_m": numeric_summary(body_3d_relative_error),
            "relative_rotation_increment_error_rad": numeric_summary(
                body_relative_rotation_error
            ),
            "horizontal_motion_equivalent_velocity_error_mps": numeric_summary(
                body_equivalent_velocity_error
            ),
            "horizontal_motion_equivalent_velocity_rmse_mps": rmse(
                body_equivalent_velocity_error
            ),
        },
        "camera": {
            "absolute_position_error_m": numeric_summary(camera_position_error),
            "absolute_orientation_error_rad": numeric_summary(camera_orientation_error),
            "horizontal_relative_displacement_error_m": numeric_summary(
                camera_horizontal_relative_error
            ),
            "relative_displacement_3d_error_m": numeric_summary(camera_3d_relative_error),
            "relative_rotation_increment_error_rad": numeric_summary(
                camera_relative_rotation_error
            ),
            "horizontal_motion_equivalent_velocity_error_mps": numeric_summary(
                camera_equivalent_velocity_error
            ),
            "horizontal_motion_equivalent_velocity_rmse_mps": rmse(
                camera_equivalent_velocity_error
            ),
        },
    }


def select_offset(scores: dict[float, dict[str, Any]]) -> float:
    candidates: list[tuple[float, float, int, float]] = []
    for offset, score in scores.items():
        primary = score["camera"]["horizontal_motion_equivalent_velocity_rmse_mps"]
        if primary is None or not math.isfinite(float(primary)):
            continue
        negative_priority = 0 if offset < 0.0 else 1
        candidates.append((float(primary), abs(offset), negative_priority, offset))
    if not candidates:
        raise RuntimeError("no valid timing-offset score")
    candidates.sort()
    return candidates[0][3]


def classify_timing_result(
    best_offset_s: float,
    zero_rmse_mps: float,
    best_rmse_mps: float,
) -> str:
    if zero_rmse_mps <= 0.0 or not all(
        math.isfinite(value) for value in (best_offset_s, zero_rmse_mps, best_rmse_mps)
    ):
        return TIMING_NOT_DOMINANT
    ratio = best_rmse_mps / zero_rmse_mps
    material_offset = abs(best_offset_s) + 1.0e-12 >= MINIMUM_MATERIAL_OFFSET_S
    material_improvement = ratio <= MATERIAL_RATIO_GATE + 1.0e-12
    if not material_offset or not material_improvement:
        return TIMING_NOT_DOMINANT
    if best_rmse_mps <= ABSOLUTE_EQUIVALENT_VELOCITY_RMSE_GATE_MPS + 1.0e-12:
        return TIMING_OFFSET_MATERIAL
    return TIMING_OFFSET_PARTIAL


def evaluate(episode_root: Path) -> dict[str, Any]:
    frame_source = load_corner_frames(episode_root)
    image_times_s = [frame.sample_time_s for frame in frame_source["frames"]]
    _camera_info, odometry, runtime_counts = load_runtime_support(episode_root)
    _deck_truth, uav_truth = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )

    scores = {
        offset: score_offset(
            image_times_s,
            odometry,
            uav_truth,
            camera_translation,
            camera_orientation,
            offset,
        )
        for offset in OFFSET_GRID_S
    }
    selected = select_offset(scores)
    zero_score = scores[0.0]["camera"]["horizontal_motion_equivalent_velocity_rmse_mps"]
    best_score = scores[selected]["camera"]["horizontal_motion_equivalent_velocity_rmse_mps"]
    if zero_score is None or best_score is None:
        raise RuntimeError("zero/best timing score unavailable")
    ratio = best_score / zero_score if zero_score > 0.0 else None
    classification = classify_timing_result(selected, float(zero_score), float(best_score))

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_usage": "offline scoring/oracle only; runtime offset trajectories are generated from recorded odometry without Ground Truth",
        "frozen_parameters": {
            "offset_grid_s": OFFSET_GRID_S,
            "motion_window_s": MOTION_WINDOW_S,
            "material_ratio_gate": MATERIAL_RATIO_GATE,
            "absolute_equivalent_velocity_rmse_gate_mps": ABSOLUTE_EQUIVALENT_VELOCITY_RMSE_GATE_MPS,
            "minimum_material_offset_s": MINIMUM_MATERIAL_OFFSET_S,
        },
        "raw_image_cohort": {
            "raw_image_count": frame_source["raw_image_count"],
            "eligible_origin_count": frame_source["eligible_origin_count"],
            "camera_info_missing_count": frame_source["camera_info_missing_count"],
            "vehicle_odometry_missing_count": frame_source["vehicle_odometry_missing_count"],
            "board_observation_or_init_missing_count": frame_source[
                "board_observation_or_init_missing_count"
            ],
        },
        "runtime_support_topic_counts": runtime_counts,
        "scores": {format(offset, "+.3f"): scores[offset] for offset in OFFSET_GRID_S},
        "selection": {
            "zero_offset_rmse_mps": zero_score,
            "best_offset_s": selected,
            "best_rmse_mps": best_score,
            "best_to_zero_ratio": ratio,
        },
        "classification": classification,
        "held_out_accessed": False,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(args.episode), indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
