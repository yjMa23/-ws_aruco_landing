#!/usr/bin/env python3
"""Qualify tracked Planar-Board optical-flow deck velocity from raw images."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np

from evaluate_deck_motion_shadow import (
    RigidState,
    interpolate_truth,
    load_ros_modules,
    percentile,
    resolve_bag_uri,
    stamp_seconds,
)
from evaluate_joint_image_space_planar_board_pose_twist import compose_camera_pose
from evaluate_raw_image_multiframe_planar_board_twist import (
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
)
from validate_raw_visual_sensor_input_contract import PASS as RAW_INPUT_PASS
from validate_raw_visual_sensor_input_contract import evaluate_episode as evaluate_raw_input_contract

DT_MIN_S = 0.020
DT_MAX_S = 0.050
KLT_WIN_SIZE = (21, 21)
KLT_MAX_LEVEL = 3
KLT_MAX_COUNT = 30
KLT_EPSILON = 0.01
KLT_MIN_EIG_THRESHOLD = 1.0e-4
KLT_FB_MAX_PX = 1.0
MIN_TRACKS = 8
MIN_MARKERS = 2
MAX_SCALED_CONDITION = 1.0e3
MINIMUM_DEPTH_M = 1.0e-6
PLANE_COPLANAR_TOLERANCE_M = 1.0e-9
COVERAGE_GATE = 0.95
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
BEST_ABS_LAG_GATE_S = 0.05
PIXEL_P95_GATE_PX = 2.0
CHRONOLOGICAL_BLOCK_COUNT = 5
WORST_BLOCK_RMSE_GATE_MPS = 0.12
LAG_GRID_S = (-0.10, -0.05, 0.0, 0.05, 0.10)

DESIGN_SUPPORTED = "TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_SUPPORTED_FOR_HELDOUT"
DESIGN_NOT_SUPPORTED = "TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED"
HELDOUT_NOT_SUPPORTED = "TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_HELDOUT_NOT_SUPPORTED"
SUPPORTED = "TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_SUPPORTED_FOR_DECK_MOTION_QUALIFICATION"

Vector2 = tuple[float, float]
Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class TrackSeed:
    marker_id: int
    corner_index: int
    pixel_px: Vector2


@dataclass(frozen=True)
class TrackObservation:
    marker_id: int
    corner_index: int
    previous_pixel_px: Vector2
    current_pixel_px: Vector2
    forward_backward_error_px: float


@dataclass(frozen=True)
class TwistSolve:
    linear_velocity_ned_mps: Vector3
    angular_velocity_ned_radps: Vector3
    matrix_rank: int
    scaled_condition_number: float


@dataclass(frozen=True)
class VelocityCandidate:
    measurement_time_s: float
    release_time_s: float
    velocity_ned_mps: Vector3
    angular_velocity_ned_radps: Vector3
    accepted_track_count: int
    accepted_marker_count: int
    matrix_rank: int
    scaled_condition_number: float
    forward_backward_errors_px: tuple[float, ...]
    exact_pixel_residuals_px: tuple[float, ...]


@dataclass
class RawFrameState:
    sample_time_s: float
    gray_image: np.ndarray
    seeds: list[TrackSeed]
    camera_info: CameraInfoSample | None
    camera_position_ned: np.ndarray | None
    rotation_ned_camera: np.ndarray | None


def skew_matrix(vector: Sequence[float]) -> np.ndarray:
    x, y, z = (float(value) for value in vector)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)


def normalized_projection(point: Sequence[float]) -> np.ndarray:
    x, y, z = (float(value) for value in point)
    if not all(math.isfinite(value) for value in (x, y, z)) or z <= MINIMUM_DEPTH_M:
        raise ValueError("point must have finite positive depth")
    return np.array([x / z, y / z], dtype=np.float64)


def projection_jacobian(point: Sequence[float]) -> np.ndarray:
    x, y, z = (float(value) for value in point)
    if not all(math.isfinite(value) for value in (x, y, z)) or z <= MINIMUM_DEPTH_M:
        raise ValueError("point must have finite positive depth")
    return np.array(
        [[1.0 / z, 0.0, -x / (z * z)], [0.0, 1.0 / z, -y / (z * z)]],
        dtype=np.float64,
    )


def valid_pair_dt(dt_s: float) -> bool:
    return math.isfinite(dt_s) and DT_MIN_S - 1.0e-12 <= dt_s <= DT_MAX_S + 1.0e-12


def measurement_times(previous_time_s: float, current_time_s: float) -> tuple[float, float]:
    dt_s = current_time_s - previous_time_s
    if not valid_pair_dt(dt_s):
        raise ValueError("invalid frame-pair interval")
    return previous_time_s + 0.5 * dt_s, current_time_s


def common_board_plane_height(calibrations: Sequence[BoardCalibration]) -> float:
    if not calibrations:
        raise ValueError("Board calibration is empty")
    points = np.concatenate([board_marker_object_corners(item) for item in calibrations], axis=0)
    z_values = points[:, 2]
    if not np.all(np.isfinite(z_values)):
        raise ValueError("Board plane contains nonfinite z")
    if float(np.max(z_values) - np.min(z_values)) > PLANE_COPLANAR_TOLERANCE_M:
        raise ValueError("far Board calibration is not coplanar")
    return float(np.mean(z_values))


def lift_normalized_ray_to_board_plane(
    normalized_xy: Sequence[float],
    rotation_camera_deck: np.ndarray,
    translation_camera_deck: Sequence[float],
    plane_z_m: float,
) -> np.ndarray | None:
    xy = np.asarray(normalized_xy, dtype=np.float64).reshape(2)
    rotation = np.asarray(rotation_camera_deck, dtype=np.float64).reshape(3, 3)
    translation = np.asarray(translation_camera_deck, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(xy)) or not np.all(np.isfinite(rotation)) or not np.all(np.isfinite(translation)):
        return None
    ray = np.array([xy[0], xy[1], 1.0], dtype=np.float64)
    normal = rotation @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    point_on_plane = translation + rotation @ np.array([0.0, 0.0, float(plane_z_m)], dtype=np.float64)
    denominator = float(np.dot(normal, ray))
    if not math.isfinite(denominator) or abs(denominator) <= 1.0e-12:
        return None
    scale = float(np.dot(normal, point_on_plane)) / denominator
    point = scale * ray
    if not math.isfinite(scale) or scale <= MINIMUM_DEPTH_M or not np.all(np.isfinite(point)):
        return None
    return point


def scaled_condition_number(matrix: np.ndarray) -> float:
    matrix = np.asarray(matrix, dtype=np.float64)
    if matrix.ndim != 2 or matrix.shape[1] != 6 or not np.all(np.isfinite(matrix)):
        return math.inf
    norms = np.linalg.norm(matrix, axis=0)
    if np.any(~np.isfinite(norms)) or np.any(norms <= 1.0e-15):
        return math.inf
    try:
        return float(np.linalg.cond(matrix / norms.reshape(1, -1)))
    except np.linalg.LinAlgError:
        return math.inf


def build_twist_system(
    current_points_ned: Sequence[np.ndarray],
    deck_origin_ned: Sequence[float],
    previous_camera_position_ned: Sequence[float],
    previous_rotation_ned_camera: np.ndarray,
    previous_normalized_points: Sequence[np.ndarray],
    dt_s: float,
) -> tuple[np.ndarray, np.ndarray] | None:
    if len(current_points_ned) != len(previous_normalized_points) or len(current_points_ned) < 3:
        return None
    if not valid_pair_dt(dt_s):
        return None
    origin = np.asarray(deck_origin_ned, dtype=np.float64).reshape(3)
    camera_position = np.asarray(previous_camera_position_ned, dtype=np.float64).reshape(3)
    rotation_ned_camera = np.asarray(previous_rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    if not np.all(np.isfinite(origin)) or not np.all(np.isfinite(camera_position)) or not np.all(np.isfinite(rotation_ned_camera)):
        return None
    rotation_camera_ned = rotation_ned_camera.T
    a_blocks: list[np.ndarray] = []
    b_blocks: list[np.ndarray] = []
    for current_point, observed_normalized in zip(current_points_ned, previous_normalized_points):
        current = np.asarray(current_point, dtype=np.float64).reshape(3)
        observed = np.asarray(observed_normalized, dtype=np.float64).reshape(2)
        if not np.all(np.isfinite(current)) or not np.all(np.isfinite(observed)):
            return None
        lever = current - origin
        static_previous_camera = rotation_camera_ned @ (current - camera_position)
        try:
            q0 = normalized_projection(static_previous_camera)
            jacobian = projection_jacobian(static_previous_camera)
        except ValueError:
            return None
        motion_jacobian = rotation_camera_ned @ np.hstack(
            (-dt_s * np.eye(3), dt_s * skew_matrix(lever))
        )
        a_blocks.append(jacobian @ motion_jacobian)
        b_blocks.append(observed - q0)
    matrix = np.vstack(a_blocks)
    vector = np.concatenate(b_blocks)
    if not np.all(np.isfinite(matrix)) or not np.all(np.isfinite(vector)):
        return None
    return matrix, vector


def solve_twist_system(matrix: np.ndarray, vector: np.ndarray) -> TwistSolve | None:
    rank = int(np.linalg.matrix_rank(matrix))
    if rank != 6:
        return None
    condition = scaled_condition_number(matrix)
    if not math.isfinite(condition) or condition > MAX_SCALED_CONDITION:
        return None
    try:
        state, _residuals, _rank, _singular = np.linalg.lstsq(matrix, vector, rcond=None)
    except np.linalg.LinAlgError:
        return None
    if state.shape != (6,) or not np.all(np.isfinite(state)):
        return None
    return TwistSolve(
        tuple(float(value) for value in state[:3]),  # type: ignore[arg-type]
        tuple(float(value) for value in state[3:]),  # type: ignore[arg-type]
        rank,
        condition,
    )


def estimate_twist_from_correspondences(
    current_points_ned: Sequence[np.ndarray],
    deck_origin_ned: Sequence[float],
    previous_camera_position_ned: Sequence[float],
    previous_rotation_ned_camera: np.ndarray,
    previous_normalized_points: Sequence[np.ndarray],
    dt_s: float,
) -> TwistSolve | None:
    system = build_twist_system(
        current_points_ned,
        deck_origin_ned,
        previous_camera_position_ned,
        previous_rotation_ned_camera,
        previous_normalized_points,
        dt_s,
    )
    if system is None:
        return None
    return solve_twist_system(*system)


def calibrated_corner_seeds(
    detected_ids: Sequence[int], detected_corners: Sequence[np.ndarray], calibrations: Sequence[BoardCalibration]
) -> list[TrackSeed]:
    known = {item.marker_id for item in calibrations}
    seen: set[int] = set()
    result: list[TrackSeed] = []
    for marker_id, corners in zip(detected_ids, detected_corners):
        if marker_id not in known or marker_id in seen:
            continue
        points = np.asarray(corners, dtype=np.float64).reshape(-1, 2)
        if points.shape != (4, 2) or not np.all(np.isfinite(points)):
            continue
        for corner_index, point in enumerate(points):
            result.append(TrackSeed(marker_id, corner_index, (float(point[0]), float(point[1]))))
        seen.add(marker_id)
    return result


def filter_forward_backward_tracks(
    seeds: Sequence[TrackSeed],
    forward_points: np.ndarray,
    forward_status: np.ndarray,
    backward_points: np.ndarray,
    backward_status: np.ndarray,
    image_shape: tuple[int, int],
) -> list[TrackObservation]:
    forward_points = np.asarray(forward_points, dtype=np.float64).reshape(-1, 2)
    backward_points = np.asarray(backward_points, dtype=np.float64).reshape(-1, 2)
    forward_status = np.asarray(forward_status).reshape(-1)
    backward_status = np.asarray(backward_status).reshape(-1)
    count = len(seeds)
    if any(len(values) != count for values in (forward_points, backward_points, forward_status, backward_status)):
        return []
    height, width = image_shape
    result: list[TrackObservation] = []
    for index, seed in enumerate(seeds):
        current = forward_points[index]
        reconstructed = backward_points[index]
        previous = np.asarray(seed.pixel_px, dtype=np.float64)
        if not bool(forward_status[index]) or not bool(backward_status[index]):
            continue
        if not np.all(np.isfinite(current)) or not np.all(np.isfinite(reconstructed)):
            continue
        if current[0] < 0.0 or current[0] >= width or current[1] < 0.0 or current[1] >= height:
            continue
        fb_error = float(np.linalg.norm(reconstructed - previous))
        if not math.isfinite(fb_error) or fb_error > KLT_FB_MAX_PX:
            continue
        result.append(
            TrackObservation(
                seed.marker_id,
                seed.corner_index,
                seed.pixel_px,
                (float(current[0]), float(current[1])),
                fb_error,
            )
        )
    return result


def track_set_has_minimum_evidence(tracks: Sequence[TrackObservation]) -> bool:
    return len(tracks) >= MIN_TRACKS and len({item.marker_id for item in tracks}) >= MIN_MARKERS


def run_klt_pair(previous_gray: np.ndarray, current_gray: np.ndarray, seeds: Sequence[TrackSeed]) -> list[TrackObservation]:
    if len(seeds) < MIN_TRACKS:
        return []
    previous_points = np.asarray([item.pixel_px for item in seeds], dtype=np.float32).reshape(-1, 1, 2)
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, KLT_MAX_COUNT, KLT_EPSILON)
    try:
        forward, status_forward, _ = cv2.calcOpticalFlowPyrLK(
            previous_gray,
            current_gray,
            previous_points,
            None,
            winSize=KLT_WIN_SIZE,
            maxLevel=KLT_MAX_LEVEL,
            criteria=criteria,
            flags=0,
            minEigThreshold=KLT_MIN_EIG_THRESHOLD,
        )
        if forward is None or status_forward is None:
            return []
        backward, status_backward, _ = cv2.calcOpticalFlowPyrLK(
            current_gray,
            previous_gray,
            forward,
            None,
            winSize=KLT_WIN_SIZE,
            maxLevel=KLT_MAX_LEVEL,
            criteria=criteria,
            flags=0,
            minEigThreshold=KLT_MIN_EIG_THRESHOLD,
        )
    except cv2.error:
        return []
    if backward is None or status_backward is None:
        return []
    return filter_forward_backward_tracks(
        seeds,
        forward,
        status_forward,
        backward,
        status_backward,
        current_gray.shape[:2],
    )


def undistort_pixel(pixel_px: Sequence[float], info: CameraInfoSample) -> np.ndarray | None:
    pixel = np.asarray(pixel_px, dtype=np.float64).reshape(1, 1, 2)
    try:
        result = cv2.undistortPoints(pixel, info.camera_matrix, info.distortion)
    except cv2.error:
        return None
    result = np.asarray(result, dtype=np.float64).reshape(2)
    return result if np.all(np.isfinite(result)) else None


def exact_previous_pixel_residuals(
    current_points_ned: Sequence[np.ndarray],
    deck_origin_ned: np.ndarray,
    previous_camera_position_ned: np.ndarray,
    previous_rotation_ned_camera: np.ndarray,
    previous_pixels_px: Sequence[Sequence[float]],
    previous_info: CameraInfoSample,
    dt_s: float,
    solve: TwistSolve,
) -> tuple[float, ...] | None:
    velocity = np.asarray(solve.linear_velocity_ned_mps, dtype=np.float64)
    omega = np.asarray(solve.angular_velocity_ned_radps, dtype=np.float64)
    rotation_camera_ned = previous_rotation_ned_camera.T
    residuals: list[float] = []
    for current, observed in zip(current_points_ned, previous_pixels_px):
        current = np.asarray(current, dtype=np.float64)
        lever = current - deck_origin_ned
        previous_world = current - dt_s * (velocity + np.cross(omega, lever))
        previous_camera = rotation_camera_ned @ (previous_world - previous_camera_position_ned)
        if not np.all(np.isfinite(previous_camera)) or previous_camera[2] <= MINIMUM_DEPTH_M:
            return None
        try:
            projected, _ = cv2.projectPoints(
                previous_camera.reshape(1, 3),
                np.zeros((3, 1), dtype=np.float64),
                np.zeros((3, 1), dtype=np.float64),
                previous_info.camera_matrix,
                previous_info.distortion,
            )
        except cv2.error:
            return None
        predicted = np.asarray(projected, dtype=np.float64).reshape(2)
        error = float(np.linalg.norm(predicted - np.asarray(observed, dtype=np.float64).reshape(2)))
        if not math.isfinite(error):
            return None
        residuals.append(error)
    return tuple(residuals)


def source_quality_gates(
    *,
    coverage: float,
    finite_coverage: float,
    horizontal_rmse_mps: float | None,
    horizontal_p95_mps: float | None,
    best_lag_s: float | None,
    pixel_p95_px: float | None,
    evaluable_blocks: int,
    worst_block_rmse_mps: float | None,
    future_image_usage_count: int,
    future_odometry_usage_count: int,
) -> dict[str, bool]:
    return {
        "future_image_usage": future_image_usage_count == 0,
        "future_odometry_usage": future_odometry_usage_count == 0,
        "candidate_coverage": math.isfinite(coverage) and coverage >= COVERAGE_GATE,
        "finite_output": math.isfinite(finite_coverage) and finite_coverage >= 1.0,
        "horizontal_velocity_rmse": horizontal_rmse_mps is not None and horizontal_rmse_mps <= VELOCITY_RMSE_GATE_MPS,
        "horizontal_velocity_p95": horizontal_p95_mps is not None and horizontal_p95_mps <= VELOCITY_P95_GATE_MPS,
        "best_lag": best_lag_s is not None and abs(best_lag_s) <= BEST_ABS_LAG_GATE_S,
        "pixel_residual_p95": pixel_p95_px is not None and pixel_p95_px <= PIXEL_P95_GATE_PX,
        "chronological_blocks": evaluable_blocks == CHRONOLOGICAL_BLOCK_COUNT,
        "worst_block_rmse": worst_block_rmse_mps is not None and worst_block_rmse_mps <= WORST_BLOCK_RMSE_GATE_MPS,
    }


def _detect_board(
    gray: np.ndarray,
    dictionary: Any,
    detector_parameters: Any,
) -> tuple[list[int], list[np.ndarray]]:
    corners_raw, ids_raw, _rejected = cv2.aruco.detectMarkers(
        gray, dictionary, parameters=detector_parameters
    )
    ids = [] if ids_raw is None else [int(value) for value in np.asarray(ids_raw).reshape(-1)]
    corners = [np.asarray(item, dtype=np.float64).reshape(4, 2) for item in corners_raw]
    return ids, corners


def _seed_set_has_minimum(seeds: Sequence[TrackSeed]) -> bool:
    return len(seeds) >= MIN_TRACKS and len({item.marker_id for item in seeds}) >= MIN_MARKERS


def generate_candidate_source(episode_root: Path) -> dict[str, Any]:
    calibrations, max_rmse, camera_translation, camera_orientation, dictionary_name = load_static_config(episode_root)
    camera_info, odometry, support_counts = load_runtime_support(episode_root)
    plane_z = common_board_plane_height(calibrations)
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

    candidates: list[VelocityCandidate] = []
    previous_frame: RawFrameState | None = None
    previous_pose: BoardPose | None = None
    raw_image_count = 0
    eligible_origin_count = 0
    timing_rejected = 0
    current_support_missing = 0
    current_pnp_missing = 0
    previous_seed_missing = 0
    klt_insufficient = 0
    plane_lift_insufficient = 0
    rank_rejected = 0
    condition_rejected = 0
    solve_failure = 0
    nonfinite_rejected = 0
    detector_marker_counts: dict[int, int] = {}
    candidate_track_counts: dict[int, int] = {}
    candidate_marker_counts: dict[int, int] = {}
    fb_errors_all: list[float] = []
    condition_values: list[float] = []
    source_ages: list[float] = []

    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        if topic != RAW_IMAGE_TOPIC:
            continue
        message = deserialize_message(serialized, image_type)
        raw_image_count += 1
        sample_time_s = stamp_seconds(message.header.stamp)
        gray = image_to_gray(message)
        info = nearest_camera_info(camera_info, sample_time_s)
        odom = interpolate_vehicle_odometry(odometry, sample_time_s)
        camera_position: np.ndarray | None = None
        rotation_ned_camera: np.ndarray | None = None
        if odom is not None:
            camera_position, rotation_ned_camera = compose_camera_pose(
                odom, camera_translation, camera_orientation
            )

        ids, corners = _detect_board(gray, dictionary, detector_parameters)
        calibrated_count = len({value for value in ids if value in {item.marker_id for item in calibrations}})
        detector_marker_counts[calibrated_count] = detector_marker_counts.get(calibrated_count, 0) + 1
        seeds = calibrated_corner_seeds(ids, corners, calibrations)

        pose: BoardPose | None = None
        if info is not None:
            pose = estimate_planar_board_pose(
                ids,
                corners,
                calibrations,
                info.camera_matrix,
                info.distortion,
                max_rmse,
                previous_pose,
            )
        previous_pose = pose

        current_frame = RawFrameState(
            sample_time_s,
            gray,
            seeds,
            info,
            camera_position,
            rotation_ned_camera,
        )

        if info is None or camera_position is None or rotation_ned_camera is None:
            current_support_missing += 1
            previous_frame = current_frame
            continue
        if pose is None:
            current_pnp_missing += 1
            previous_frame = current_frame
            continue
        if previous_frame is None:
            previous_frame = current_frame
            continue
        dt_s = sample_time_s - previous_frame.sample_time_s
        if not valid_pair_dt(dt_s):
            timing_rejected += 1
            previous_frame = current_frame
            continue
        if (
            previous_frame.camera_info is None
            or previous_frame.camera_position_ned is None
            or previous_frame.rotation_ned_camera is None
        ):
            current_support_missing += 1
            previous_frame = current_frame
            continue

        eligible_origin_count += 1
        if not _seed_set_has_minimum(previous_frame.seeds):
            previous_seed_missing += 1
            previous_frame = current_frame
            continue
        tracks = run_klt_pair(previous_frame.gray_image, gray, previous_frame.seeds)
        if not track_set_has_minimum_evidence(tracks):
            klt_insufficient += 1
            previous_frame = current_frame
            continue

        current_points_ned: list[np.ndarray] = []
        previous_normalized: list[np.ndarray] = []
        geometry_tracks: list[TrackObservation] = []
        rotation_ned_camera_current = rotation_ned_camera
        camera_position_current = camera_position
        for track in tracks:
            current_normalized = undistort_pixel(track.current_pixel_px, info)
            previous_norm = undistort_pixel(track.previous_pixel_px, previous_frame.camera_info)
            if current_normalized is None or previous_norm is None:
                continue
            point_camera = lift_normalized_ray_to_board_plane(
                current_normalized,
                pose.rotation_camera_deck,
                pose.tvec_camera_deck,
                plane_z,
            )
            if point_camera is None:
                continue
            point_ned = rotation_ned_camera_current @ point_camera + camera_position_current
            if not np.all(np.isfinite(point_ned)):
                continue
            current_points_ned.append(point_ned)
            previous_normalized.append(previous_norm)
            geometry_tracks.append(track)

        if len(geometry_tracks) < MIN_TRACKS or len({item.marker_id for item in geometry_tracks}) < MIN_MARKERS:
            plane_lift_insufficient += 1
            previous_frame = current_frame
            continue

        deck_origin_ned = camera_position_current + rotation_ned_camera_current @ pose.tvec_camera_deck.reshape(3)
        system = build_twist_system(
            current_points_ned,
            deck_origin_ned,
            previous_frame.camera_position_ned,
            previous_frame.rotation_ned_camera,
            previous_normalized,
            dt_s,
        )
        if system is None:
            nonfinite_rejected += 1
            previous_frame = current_frame
            continue
        matrix, vector = system
        rank = int(np.linalg.matrix_rank(matrix))
        if rank != 6:
            rank_rejected += 1
            previous_frame = current_frame
            continue
        condition = scaled_condition_number(matrix)
        if not math.isfinite(condition) or condition > MAX_SCALED_CONDITION:
            condition_rejected += 1
            previous_frame = current_frame
            continue
        solve = solve_twist_system(matrix, vector)
        if solve is None:
            solve_failure += 1
            previous_frame = current_frame
            continue
        residuals = exact_previous_pixel_residuals(
            current_points_ned,
            deck_origin_ned,
            previous_frame.camera_position_ned,
            previous_frame.rotation_ned_camera,
            [item.previous_pixel_px for item in geometry_tracks],
            previous_frame.camera_info,
            dt_s,
            solve,
        )
        if residuals is None:
            nonfinite_rejected += 1
            previous_frame = current_frame
            continue
        measurement_time_s, release_time_s = measurement_times(previous_frame.sample_time_s, sample_time_s)
        candidate = VelocityCandidate(
            measurement_time_s,
            release_time_s,
            solve.linear_velocity_ned_mps,
            solve.angular_velocity_ned_radps,
            len(geometry_tracks),
            len({item.marker_id for item in geometry_tracks}),
            solve.matrix_rank,
            solve.scaled_condition_number,
            tuple(item.forward_backward_error_px for item in geometry_tracks),
            residuals,
        )
        candidates.append(candidate)
        candidate_track_counts[candidate.accepted_track_count] = candidate_track_counts.get(candidate.accepted_track_count, 0) + 1
        candidate_marker_counts[candidate.accepted_marker_count] = candidate_marker_counts.get(candidate.accepted_marker_count, 0) + 1
        fb_errors_all.extend(candidate.forward_backward_errors_px)
        condition_values.append(candidate.scaled_condition_number)
        source_ages.append(candidate.release_time_s - candidate.measurement_time_s)
        previous_frame = current_frame

    return {
        "episode": str(episode_root),
        "ground_truth_usage": "none in candidate generation",
        "raw_image_count": raw_image_count,
        "eligible_origin_count": eligible_origin_count,
        "candidate_origin_count": len(candidates),
        "candidate_coverage": (len(candidates) / eligible_origin_count if eligible_origin_count else 0.0),
        "future_image_usage_count": 0,
        "future_odometry_usage_count": 0,
        "timing_rejected_origin_count": timing_rejected,
        "current_support_missing_count": current_support_missing,
        "current_pnp_missing_count": current_pnp_missing,
        "previous_seed_missing_origin_count": previous_seed_missing,
        "klt_insufficient_origin_count": klt_insufficient,
        "plane_lift_insufficient_origin_count": plane_lift_insufficient,
        "rank_rejected_origin_count": rank_rejected,
        "condition_rejected_origin_count": condition_rejected,
        "solve_failure_origin_count": solve_failure,
        "nonfinite_rejected_origin_count": nonfinite_rejected,
        "detected_calibrated_marker_count_distribution": detector_marker_counts,
        "candidate_track_count_distribution": candidate_track_counts,
        "candidate_marker_count_distribution": candidate_marker_counts,
        "forward_backward_error_px": numeric_summary(fb_errors_all),
        "scaled_condition_number": numeric_summary(condition_values),
        "source_age_s": numeric_summary(source_ages),
        "runtime_support_topic_counts": support_counts,
        "candidates": candidates,
    }


def _horizontal_vector_error(candidate: VelocityCandidate, actual: RigidState) -> float:
    return math.hypot(
        candidate.velocity_ned_mps[0] - actual.linear_velocity[0],
        candidate.velocity_ned_mps[1] - actual.linear_velocity[1],
    )


def _rmse(values: Sequence[float]) -> float | None:
    if not values:
        return None
    array = np.asarray(values, dtype=np.float64)
    return float(math.sqrt(float(np.mean(array * array))))


def score_source(source: dict[str, Any], truth: Sequence[RigidState]) -> dict[str, Any]:
    candidates: list[VelocityCandidate] = sorted(
        source.get("candidates", []), key=lambda item: item.measurement_time_s
    )
    scoreable: list[tuple[VelocityCandidate, RigidState]] = []
    gt_missing = 0
    for candidate in candidates:
        actual = interpolate_truth(truth, candidate.measurement_time_s)
        if actual is None:
            gt_missing += 1
            continue
        scoreable.append((candidate, actual))
    errors = [_horizontal_vector_error(candidate, actual) for candidate, actual in scoreable]
    rmse = _rmse(errors)
    p95 = percentile(errors, 0.95) if errors else None

    finite_count = sum(
        1
        for candidate in candidates
        if all(
            math.isfinite(value)
            for value in (
                *candidate.velocity_ned_mps,
                *candidate.angular_velocity_ned_radps,
                candidate.measurement_time_s,
                candidate.release_time_s,
            )
        )
    )
    finite_coverage = finite_count / len(candidates) if candidates else 0.0
    coverage = float(source.get("candidate_coverage", 0.0))

    pixel_residuals = [
        value for candidate in candidates for value in candidate.exact_pixel_residuals_px
    ]
    pixel_summary = numeric_summary(pixel_residuals)
    pixel_p95 = pixel_summary.get("p95")

    lag_scores: dict[str, float | None] = {}
    best_lag: float | None = None
    best_lag_rmse: float | None = None
    for lag_s in LAG_GRID_S:
        lag_errors: list[float] = []
        for candidate in candidates:
            actual = interpolate_truth(truth, candidate.measurement_time_s + lag_s)
            if actual is not None:
                lag_errors.append(_horizontal_vector_error(candidate, actual))
        lag_rmse = _rmse(lag_errors)
        lag_scores[f"{lag_s:+.2f}"] = lag_rmse
        if lag_rmse is not None and (best_lag_rmse is None or lag_rmse < best_lag_rmse):
            best_lag = lag_s
            best_lag_rmse = lag_rmse

    block_scores: list[dict[str, Any]] = []
    if len(scoreable) >= CHRONOLOGICAL_BLOCK_COUNT:
        indices = np.array_split(np.arange(len(scoreable)), CHRONOLOGICAL_BLOCK_COUNT)
        for block_index, block in enumerate(indices):
            block_errors = [
                _horizontal_vector_error(*scoreable[int(index)]) for index in block
            ]
            block_scores.append(
                {
                    "block": block_index,
                    "count": len(block_errors),
                    "rmse_mps": _rmse(block_errors),
                    "p95_mps": percentile(block_errors, 0.95) if block_errors else None,
                }
            )
    evaluable_blocks = sum(1 for item in block_scores if item["rmse_mps"] is not None)
    worst_block_rmse = (
        max(float(item["rmse_mps"]) for item in block_scores if item["rmse_mps"] is not None)
        if evaluable_blocks
        else None
    )
    gates = source_quality_gates(
        coverage=coverage,
        finite_coverage=finite_coverage,
        horizontal_rmse_mps=rmse,
        horizontal_p95_mps=p95,
        best_lag_s=best_lag,
        pixel_p95_px=float(pixel_p95) if pixel_p95 is not None else None,
        evaluable_blocks=evaluable_blocks,
        worst_block_rmse_mps=worst_block_rmse,
        future_image_usage_count=int(source.get("future_image_usage_count", 0)),
        future_odometry_usage_count=int(source.get("future_odometry_usage_count", 0)),
    )
    return {
        "valid_origin_count": len(scoreable),
        "gt_missing_origin_count": gt_missing,
        "candidate_coverage": coverage,
        "finite_output_coverage": finite_coverage,
        "horizontal_velocity_error_mps": numeric_summary(errors),
        "horizontal_velocity_rmse_mps": rmse,
        "horizontal_velocity_p95_mps": p95,
        "lag_rmse_mps": lag_scores,
        "best_lag_s": best_lag,
        "best_lag_rmse_mps": best_lag_rmse,
        "exact_pixel_residual_px": pixel_summary,
        "chronological_blocks": block_scores,
        "evaluable_block_count": evaluable_blocks,
        "worst_block_rmse_mps": worst_block_rmse,
        "gates": gates,
        "passed": all(gates.values()),
    }


def serializable_source(source: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in source.items() if key != "candidates"}


def evaluate(design_root: Path, held_out_root: Path | None = None) -> dict[str, Any]:
    design_contract = evaluate_raw_input_contract(design_root)
    design_source = generate_candidate_source(design_root)
    design_truth = load_deck_truth(design_root)
    design_score = score_source(design_source, design_truth)
    design_passed = design_contract.get("conclusion") == RAW_INPUT_PASS and bool(design_score.get("passed"))

    result: dict[str, Any] = {
        "schema_version": 1,
        "frozen_parameters": {
            "dt_min_s": DT_MIN_S,
            "dt_max_s": DT_MAX_S,
            "klt_win_size": KLT_WIN_SIZE,
            "klt_max_level": KLT_MAX_LEVEL,
            "klt_max_count": KLT_MAX_COUNT,
            "klt_epsilon": KLT_EPSILON,
            "klt_min_eig_threshold": KLT_MIN_EIG_THRESHOLD,
            "klt_forward_backward_max_px": KLT_FB_MAX_PX,
            "minimum_tracks": MIN_TRACKS,
            "minimum_markers": MIN_MARKERS,
            "max_scaled_condition": MAX_SCALED_CONDITION,
            "coverage_gate": COVERAGE_GATE,
            "velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "best_abs_lag_gate_s": BEST_ABS_LAG_GATE_S,
            "pixel_p95_gate_px": PIXEL_P95_GATE_PX,
            "chronological_block_count": CHRONOLOGICAL_BLOCK_COUNT,
            "worst_block_rmse_gate_mps": WORST_BLOCK_RMSE_GATE_MPS,
            "measurement_time_semantics": "adjacent-frame midpoint",
            "release_time_semantics": "current image header time",
            "production_modified": False,
        },
        "design": {
            "episode": str(design_root),
            "raw_input_contract": design_contract,
            "source": serializable_source(design_source),
            "ground_truth_loaded_after_candidate_generation": True,
            "score": design_score,
            "passed": design_passed,
        },
        "held_out_accessed_for_promotion": False,
    }
    if not design_passed:
        result["conclusion"] = DESIGN_NOT_SUPPORTED
        return result
    if held_out_root is None:
        result["conclusion"] = DESIGN_SUPPORTED
        return result

    held_contract = evaluate_raw_input_contract(held_out_root)
    held_source = generate_candidate_source(held_out_root)
    held_truth = load_deck_truth(held_out_root)
    held_score = score_source(held_source, held_truth)
    held_passed = held_contract.get("conclusion") == RAW_INPUT_PASS and bool(held_score.get("passed"))
    result["held_out_accessed_for_promotion"] = True
    result["held_out"] = {
        "episode": str(held_out_root),
        "raw_input_contract": held_contract,
        "source": serializable_source(held_source),
        "ground_truth_loaded_after_candidate_generation": True,
        "score": held_score,
        "passed": held_passed,
    }
    result["conclusion"] = SUPPORTED if held_passed else HELDOUT_NOT_SUPPORTED
    return result


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Qualify tracked Board optical-flow deck velocity from raw images."
    )
    parser.add_argument("design", type=Path)
    parser.add_argument("--held-out", type=Path, default=None)
    args = parser.parse_args()
    result = evaluate(args.design, args.held_out)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["conclusion"] in {DESIGN_SUPPORTED, SUPPORTED} else 2


if __name__ == "__main__":
    raise SystemExit(main())
