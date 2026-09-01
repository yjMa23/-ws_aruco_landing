#!/usr/bin/env python3
"""Qualify causal raw-image multi-frame Marine Planar-Board deck velocity."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Iterable, Sequence

import cv2
import numpy as np
import yaml

from evaluate_deck_motion_shadow import (
    GROUND_TRUTH_TOPIC,
    Q_BODY_DECK,
    Q_NED_ENU,
    RigidState,
    interpolate_truth,
    load_ros_modules,
    normalize_quaternion,
    normalize_quaternion_or_none,
    percentile,
    quaternion_multiply,
    quaternion_rotate,
    resolve_bag_uri,
    stamp_seconds,
)
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC, VEHICLE_ODOMETRY_TOPIC
from validate_raw_visual_evidence_capture import CAMERA_INFO_TOPIC, RAW_IMAGE_TOPIC

WINDOWS_S = (0.08, 0.12, 0.16, 0.20)
MINIMUM_SAMPLES = 3
MINIMUM_SPAN_S = 0.06
LAG_GRID_S = (0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30)
CAMERA_INFO_PAIR_TOLERANCE_S = 0.05
COVERAGE_GATE = 0.95
VELOCITY_RMSE_GATE_MPS = 0.10
VELOCITY_P95_GATE_MPS = 0.20
BEST_LAG_GATE_S = 0.10
MINIMUM_DEPTH_M = 1.0e-6
MINIMUM_FACING_NORMAL_Z = 1.0e-6
REFINEMENT_REPROJECTION_TOLERANCE_PX = 1.0e-6

SUPPORTED = "RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION"
NOT_SUPPORTED = "RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED"

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


@dataclass(frozen=True)
class CameraInfoSample:
    sample_time_s: float
    camera_matrix: np.ndarray
    distortion: np.ndarray


@dataclass(frozen=True)
class OdomSample:
    sample_time_s: float
    position_ned: Vector3
    orientation_wxyz: Quaternion


@dataclass(frozen=True)
class BoardCalibration:
    marker_id: int
    length_m: float
    center_deck_m: Vector3
    rpy_deck_marker_rad: Vector3


@dataclass(frozen=True)
class BoardPose:
    rvec_camera_deck: np.ndarray
    tvec_camera_deck: np.ndarray
    rotation_camera_deck: np.ndarray
    reprojection_rmse_px: float
    marker_count: int


@dataclass(frozen=True)
class DeckPoseSample:
    sample_time_s: float
    position_ned: Vector3
    marker_count: int
    reprojection_rmse_px: float


@dataclass(frozen=True)
class VelocitySample:
    sample_time_s: float
    velocity_ned_mps: Vector3


def rotation_from_rpy(rpy: Sequence[float]) -> np.ndarray:
    roll, pitch, yaw = (float(value) for value in rpy)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def quaternion_to_rotation_matrix(quaternion_wxyz: Sequence[float]) -> np.ndarray:
    w, x, y, z = normalize_quaternion(quaternion_wxyz)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def normalize_np_quaternion(quaternion_wxyz: Sequence[float]) -> np.ndarray:
    return np.asarray(normalize_quaternion(quaternion_wxyz), dtype=np.float64)


def slerp_wxyz(first: Sequence[float], second: Sequence[float], fraction: float) -> Quaternion:
    if not math.isfinite(fraction) or fraction < 0.0 or fraction > 1.0:
        raise ValueError("fraction must be within [0,1]")
    q0 = normalize_np_quaternion(first)
    q1 = normalize_np_quaternion(second)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        result = q0 + fraction * (q1 - q0)
        result /= np.linalg.norm(result)
    else:
        theta = math.acos(dot)
        sin_theta = math.sin(theta)
        result = (
            math.sin((1.0 - fraction) * theta) / sin_theta * q0
            + math.sin(fraction * theta) / sin_theta * q1
        )
    return tuple(float(value) for value in result)  # type: ignore[return-value]


def interpolate_vehicle_odometry(samples: Sequence[OdomSample], time_s: float) -> OdomSample | None:
    if not samples or time_s < samples[0].sample_time_s or time_s > samples[-1].sample_time_s:
        return None
    times = [sample.sample_time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].sample_time_s - time_s) <= 1.0e-12:
        return samples[upper]
    if upper <= 0 or upper >= len(samples):
        return None
    first = samples[upper - 1]
    second = samples[upper]
    span = second.sample_time_s - first.sample_time_s
    if span <= 0.0:
        return None
    fraction = (time_s - first.sample_time_s) / span
    position = tuple(
        first.position_ned[index]
        + fraction * (second.position_ned[index] - first.position_ned[index])
        for index in range(3)
    )
    return OdomSample(time_s, position, slerp_wxyz(first.orientation_wxyz, second.orientation_wxyz, fraction))


def board_marker_object_corners(calibration: BoardCalibration) -> np.ndarray:
    half = calibration.length_m * 0.5
    marker = np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float64,
    )
    rotation = rotation_from_rpy(calibration.rpy_deck_marker_rad)
    center = np.asarray(calibration.center_deck_m, dtype=np.float64)
    return (rotation @ marker.T).T + center


def all_object_points_in_front(object_points: np.ndarray, rotation: np.ndarray, translation: np.ndarray) -> bool:
    camera = (rotation @ object_points.T).T + translation.reshape(1, 3)
    return bool(np.all(np.isfinite(camera)) and np.all(camera[:, 2] > MINIMUM_DEPTH_M))


def deck_normal_faces_camera(rotation_camera_deck: np.ndarray) -> bool:
    normal = rotation_camera_deck @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    return bool(np.all(np.isfinite(normal)) and normal[2] < -MINIMUM_FACING_NORMAL_Z)


def reprojection_rmse(
    object_points: np.ndarray,
    image_points: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> float:
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, distortion)
    projected = projected.reshape(-1, 2)
    residual = projected - image_points.reshape(-1, 2)
    return float(math.sqrt(float(np.mean(np.sum(residual * residual, axis=1)))))


def rotation_distance_rad(first_rvec: np.ndarray, second_rvec: np.ndarray) -> float:
    first, _ = cv2.Rodrigues(first_rvec)
    second, _ = cv2.Rodrigues(second_rvec)
    delta = first.T @ second
    cosine = min(1.0, max(-1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.acos(cosine)


def select_planar_ippe_pose(
    object_points: np.ndarray,
    image_points: np.ndarray,
    candidates: Iterable[tuple[np.ndarray, np.ndarray]],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    max_reprojection_rmse_px: float,
    previous_pose: BoardPose | None,
    plane_z: float,
    marker_count: int,
) -> BoardPose | None:
    legal: list[tuple[float, BoardPose]] = []
    plane_origin = np.array([0.0, 0.0, plane_z], dtype=np.float64)
    for raw_rvec, raw_solver_tvec in candidates:
        rvec = np.asarray(raw_rvec, dtype=np.float64).reshape(3, 1)
        solver_tvec = np.asarray(raw_solver_tvec, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(solver_tvec)):
            continue
        rotation, _ = cv2.Rodrigues(rvec)
        tvec = solver_tvec - rotation @ plane_origin
        if (
            not all_object_points_in_front(object_points, rotation, tvec)
            or not deck_normal_faces_camera(rotation)
        ):
            continue
        rmse = reprojection_rmse(object_points, image_points, rvec, tvec, camera_matrix, distortion)
        if not math.isfinite(rmse) or rmse > max_reprojection_rmse_px:
            continue
        pose = BoardPose(rvec, tvec, rotation, rmse, marker_count)
        score = rmse
        if previous_pose is not None:
            score += 0.5 * float(np.linalg.norm(tvec - previous_pose.tvec_camera_deck))
            score += 0.25 * rotation_distance_rad(previous_pose.rvec_camera_deck, rvec)
        legal.append((score, pose))
    if not legal:
        return None
    selected = min(legal, key=lambda item: item[0])[1]
    try:
        refined_rvec, refined_tvec = cv2.solvePnPRefineLM(
            object_points,
            image_points,
            camera_matrix,
            distortion,
            selected.rvec_camera_deck.copy(),
            selected.tvec_camera_deck.reshape(3, 1).copy(),
        )
        refined_rvec = np.asarray(refined_rvec, dtype=np.float64).reshape(3, 1)
        refined_tvec = np.asarray(refined_tvec, dtype=np.float64).reshape(3)
        rotation, _ = cv2.Rodrigues(refined_rvec)
        rmse = reprojection_rmse(
            object_points, image_points, refined_rvec, refined_tvec, camera_matrix, distortion
        )
        if (
            np.all(np.isfinite(refined_rvec))
            and np.all(np.isfinite(refined_tvec))
            and all_object_points_in_front(object_points, rotation, refined_tvec)
            and deck_normal_faces_camera(rotation)
            and math.isfinite(rmse)
            and rmse <= max_reprojection_rmse_px
            and rmse <= selected.reprojection_rmse_px + REFINEMENT_REPROJECTION_TOLERANCE_PX
        ):
            selected = BoardPose(refined_rvec, refined_tvec, rotation, rmse, marker_count)
    except cv2.error:
        pass
    return selected


def estimate_planar_board_pose(
    detected_ids: Sequence[int],
    detected_corners: Sequence[np.ndarray],
    calibrations: Sequence[BoardCalibration],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    max_reprojection_rmse_px: float,
    previous_pose: BoardPose | None,
) -> BoardPose | None:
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
    object_points = np.concatenate(object_parts, axis=0)
    image_points = np.concatenate(image_parts, axis=0)
    plane_z = float(np.mean(object_points[:, 2]))
    if float(np.max(np.abs(object_points[:, 2] - plane_z))) > 1.0e-6:
        return None
    solver_points = object_points.copy()
    solver_points[:, 2] -= plane_z
    try:
        result = cv2.solvePnPGeneric(
            solver_points,
            image_points,
            camera_matrix,
            distortion,
            flags=cv2.SOLVEPNP_IPPE,
        )
    except cv2.error:
        return None
    if not result or not bool(result[0]):
        return None
    rvecs = result[1]
    tvecs = result[2]
    return select_planar_ippe_pose(
        object_points,
        image_points,
        zip(rvecs, tvecs),
        camera_matrix,
        distortion,
        max_reprojection_rmse_px,
        previous_pose,
        plane_z,
        len(used),
    )


def transform_deck_pose_to_local_ned(
    odometry: OdomSample,
    tvec_camera_deck: Sequence[float],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> Vector3:
    rotation_ned_body = quaternion_to_rotation_matrix(odometry.orientation_wxyz)
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation_wxyz)
    body_to_deck = np.asarray(camera_translation_frd_m, dtype=np.float64) + (
        rotation_body_camera @ np.asarray(tvec_camera_deck, dtype=np.float64).reshape(3)
    )
    deck_ned = np.asarray(odometry.position_ned, dtype=np.float64) + rotation_ned_body @ body_to_deck
    return tuple(float(value) for value in deck_ned)  # type: ignore[return-value]


def fit_trailing_linear_velocity(
    history: Sequence[DeckPoseSample],
    origin_time_s: float,
    window_s: float,
    minimum_samples: int = MINIMUM_SAMPLES,
    minimum_span_s: float = MINIMUM_SPAN_S,
) -> Vector3 | None:
    selected = [
        sample for sample in history
        if origin_time_s - window_s - 1.0e-12 <= sample.sample_time_s <= origin_time_s + 1.0e-12
    ]
    if len(selected) < minimum_samples:
        return None
    span = selected[-1].sample_time_s - selected[0].sample_time_s
    if span + 1.0e-12 < minimum_span_s:
        return None
    tau = np.asarray([sample.sample_time_s - origin_time_s for sample in selected], dtype=np.float64)
    denominator = float(np.sum((tau - float(np.mean(tau))) ** 2))
    if denominator <= 1.0e-15:
        return None
    positions = np.asarray([sample.position_ned for sample in selected], dtype=np.float64)
    centered_tau = tau - float(np.mean(tau))
    centered_positions = positions - np.mean(positions, axis=0)
    velocity = np.sum(centered_tau.reshape(-1, 1) * centered_positions, axis=0) / denominator
    if not np.all(np.isfinite(velocity)):
        return None
    return tuple(float(value) for value in velocity)  # type: ignore[return-value]


def image_to_gray(message: Any) -> np.ndarray:
    height = int(message.height)
    width = int(message.width)
    step = int(message.step)
    raw = np.frombuffer(bytes(message.data), dtype=np.uint8)
    if height <= 0 or width <= 0 or step <= 0 or raw.size < height * step:
        raise ValueError("invalid Image shape")
    rows = raw[: height * step].reshape(height, step)
    encoding = str(message.encoding).lower()
    if encoding in ("rgb8", "bgr8"):
        packed = rows[:, : width * 3].reshape(height, width, 3)
        code = cv2.COLOR_RGB2GRAY if encoding == "rgb8" else cv2.COLOR_BGR2GRAY
        return cv2.cvtColor(packed, code)
    if encoding in ("mono8", "8uc1"):
        return rows[:, :width].copy()
    raise ValueError(f"unsupported raw image encoding: {message.encoding}")


def nearest_camera_info(samples: Sequence[CameraInfoSample], time_s: float) -> CameraInfoSample | None:
    if not samples:
        return None
    times = [sample.sample_time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    choices = [index for index in (upper - 1, upper) if 0 <= index < len(samples)]
    if not choices:
        return None
    index = min(choices, key=lambda item: abs(times[item] - time_s))
    return samples[index] if abs(times[index] - time_s) <= CAMERA_INFO_PAIR_TOLERANCE_S else None


def load_static_config(episode_root: Path) -> tuple[list[BoardCalibration], float, Vector3, Quaternion, str]:
    detector = yaml.safe_load((episode_root / "detector_config.yaml").read_text(encoding="utf-8"))
    detector_params = next(iter(detector.values()))["ros__parameters"]
    controller = yaml.safe_load((episode_root / "controller_config.yaml").read_text(encoding="utf-8"))
    controller_params = next(iter(controller.values()))["ros__parameters"]
    marker_ids = [int(value) for value in detector_params["far_board.marker_ids"]]
    lengths = [float(value) for value in detector_params["far_board.marker_lengths_m"]]
    poses = [float(value) for value in detector_params["far_board.marker_poses_deck_xyz_rpy"]]
    if len(marker_ids) != len(lengths) or len(poses) != 6 * len(marker_ids):
        raise RuntimeError("invalid saved far-board calibration")
    calibrations = []
    for index, marker_id in enumerate(marker_ids):
        base = 6 * index
        calibrations.append(
            BoardCalibration(
                marker_id,
                lengths[index],
                tuple(poses[base:base + 3]),  # type: ignore[arg-type]
                tuple(poses[base + 3:base + 6]),  # type: ignore[arg-type]
            )
        )
    translation = tuple(float(value) for value in controller_params["camera_extrinsic.translation_frd_m"])
    orientation = tuple(float(value) for value in controller_params["camera_extrinsic.rotation_wxyz"])
    return (
        calibrations,
        float(detector_params["far_board.max_reprojection_rmse_px"]),
        translation,  # type: ignore[arg-type]
        normalize_quaternion(orientation),
        str(detector_params["dictionary"]),
    )


def dictionary_from_name(name: str) -> Any:
    mapping = {
        "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
        "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
        "DICT_6X6_250": cv2.aruco.DICT_6X6_250,
    }
    if name not in mapping:
        raise RuntimeError(f"unsupported saved ArUco dictionary: {name}")
    return cv2.aruco.getPredefinedDictionary(mapping[name])


def load_runtime_support(episode_root: Path) -> tuple[list[CameraInfoSample], list[OdomSample], dict[str, int]]:
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {CAMERA_INFO_TOPIC, VEHICLE_ODOMETRY_TOPIC, ODOMETRY_TIMING_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing runtime support topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}
    camera_info: list[CameraInfoSample] = []
    raw_odom: dict[int, tuple[Vector3, Quaternion]] = {}
    mapped_time: dict[int, float] = {}
    counts = {topic: 0 for topic in required}
    odom_type = message_types[VEHICLE_ODOMETRY_TOPIC]
    pose_frame_ned = int(getattr(odom_type, "POSE_FRAME_NED"))
    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        counts[topic] += 1
        if topic == CAMERA_INFO_TOPIC:
            k = np.asarray(message.k, dtype=np.float64).reshape(3, 3)
            d = np.asarray(message.d, dtype=np.float64).reshape(-1, 1)
            if np.all(np.isfinite(k)) and np.all(np.isfinite(d)) and k[0, 0] > 0.0 and k[1, 1] > 0.0:
                camera_info.append(CameraInfoSample(stamp_seconds(message.header.stamp), k, d))
        elif topic == VEHICLE_ODOMETRY_TOPIC:
            q = normalize_quaternion_or_none(tuple(float(value) for value in message.q))
            position = tuple(float(value) for value in message.position)
            timestamp_us = int(message.timestamp_sample or message.timestamp)
            if (
                q is not None
                and timestamp_us > 0
                and int(message.pose_frame) == pose_frame_ned
                and all(math.isfinite(value) for value in position)
            ):
                raw_odom[timestamp_us] = (position, q)  # type: ignore[assignment]
        elif topic == ODOMETRY_TIMING_TOPIC:
            values = [float(value) for value in message.data]
            if len(values) == 13:
                timestamp_us = int(round(values[2]))
                if values[7] == 1.0:
                    mapped_time[timestamp_us] = float(values[4])
            elif len(values) == 6:
                timestamp_us = int(round(values[1]))
                if values[5] == 1.0:
                    mapped_time[timestamp_us] = float(values[3])
    camera_info.sort(key=lambda item: item.sample_time_s)
    odometry = [
        OdomSample(mapped_time[timestamp], raw_odom[timestamp][0], raw_odom[timestamp][1])
        for timestamp in sorted(raw_odom)
        if timestamp in mapped_time
    ]
    odometry.sort(key=lambda item: item.sample_time_s)
    if not camera_info or not odometry:
        raise RuntimeError("runtime support reconstruction is empty")
    return camera_info, odometry, counts


def generate_candidate_source(episode_root: Path) -> dict[str, Any]:
    calibrations, max_rmse, camera_translation, camera_orientation, dictionary_name = load_static_config(episode_root)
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

    accepted: list[DeckPoseSample] = []
    velocities: dict[float, list[VelocitySample]] = {window: [] for window in WINDOWS_S}
    previous_pose: BoardPose | None = None
    raw_image_count = 0
    info_missing = 0
    odom_missing = 0
    board_pose_missing = 0
    detector_marker_counts: dict[int, int] = {}
    reprojection_rmses: list[float] = []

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
        observed_board_count = len({marker_id for marker_id in ids if marker_id in board_ids})
        detector_marker_counts[observed_board_count] = detector_marker_counts.get(observed_board_count, 0) + 1
        pose = estimate_planar_board_pose(
            ids, corners, calibrations, info.camera_matrix, info.distortion, max_rmse, previous_pose
        )
        if pose is None:
            board_pose_missing += 1
            previous_pose = None
            continue
        previous_pose = pose
        deck_position = transform_deck_pose_to_local_ned(
            odom, pose.tvec_camera_deck, camera_translation, camera_orientation
        )
        sample = DeckPoseSample(sample_time_s, deck_position, pose.marker_count, pose.reprojection_rmse_px)
        accepted.append(sample)
        reprojection_rmses.append(pose.reprojection_rmse_px)
        for window in WINDOWS_S:
            velocity = fit_trailing_linear_velocity(accepted, sample_time_s, window)
            if velocity is not None:
                velocities[window].append(VelocitySample(sample_time_s, velocity))

    return {
        "episode": str(episode_root),
        "ground_truth_usage": "none in candidate generation",
        "raw_image_count": raw_image_count,
        "accepted_pose_count": len(accepted),
        "camera_info_missing_count": info_missing,
        "vehicle_odometry_missing_count": odom_missing,
        "board_pose_missing_count": board_pose_missing,
        "detected_board_marker_count_distribution": {str(key): value for key, value in sorted(detector_marker_counts.items())},
        "reprojection_rmse_px": numeric_summary(reprojection_rmses),
        "runtime_support_topic_counts": support_counts,
        "accepted_poses": accepted,
        "velocities": velocities,
    }


def load_deck_truth(episode_root: Path) -> list[RigidState]:
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if GROUND_TRUTH_TOPIC not in topic_types:
        raise RuntimeError("bag is missing deck Ground Truth scoring topic")
    message_type = get_message(topic_types[GROUND_TRUTH_TOPIC])
    truth: list[RigidState] = []
    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        if topic != GROUND_TRUTH_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        pose = message.pose.pose
        twist = message.twist.twist
        q_enu_body = normalize_quaternion_or_none(
            (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
        )
        values = (
            pose.position.x, pose.position.y, pose.position.z,
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
        )
        if q_enu_body is None or not all(math.isfinite(value) for value in values):
            continue
        q_ned_body = normalize_quaternion(quaternion_multiply(Q_NED_ENU, q_enu_body))
        q_ned_deck = normalize_quaternion(quaternion_multiply(q_ned_body, Q_BODY_DECK))
        truth.append(
            RigidState(
                stamp_seconds(message.header.stamp),
                (pose.position.x, pose.position.y, pose.position.z),
                q_ned_deck,
                (twist.linear.y, twist.linear.x, -twist.linear.z),
                quaternion_rotate(q_ned_body, (twist.angular.x, twist.angular.y, twist.angular.z)),
            )
        )
    truth.sort(key=lambda item: item.time_s)
    return truth


def numeric_summary(values: Sequence[float]) -> dict[str, float | int | None]:
    finite = [float(value) for value in values if math.isfinite(float(value))]
    if not finite:
        return {"count": 0, "mean": None, "rmse": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(finite),
        "mean": sum(finite) / len(finite),
        "rmse": math.sqrt(sum(value * value for value in finite) / len(finite)),
        "p50": percentile(finite, 0.50),
        "p95": percentile(finite, 0.95),
        "max": max(finite),
    }


def source_quality_gates(
    coverage: float,
    rmse_mps: float | None,
    p95_mps: float | None,
    best_lag_s: float | None,
) -> dict[str, bool]:
    return {
        "coverage": coverage >= COVERAGE_GATE - 1.0e-12,
        "horizontal_velocity_rmse": (
            rmse_mps is not None and rmse_mps <= VELOCITY_RMSE_GATE_MPS + 1.0e-12
        ),
        "horizontal_velocity_p95": (
            p95_mps is not None and p95_mps <= VELOCITY_P95_GATE_MPS + 1.0e-12
        ),
        "best_lag": best_lag_s is not None and best_lag_s <= BEST_LAG_GATE_S + 1.0e-12,
    }


def score_velocity_source(
    samples: Sequence[VelocitySample],
    truth: Sequence[RigidState],
    eligible_pose_count: int,
) -> dict[str, Any]:
    lag_errors: dict[float, list[float]] = {lag: [] for lag in LAG_GRID_S}
    lag_zero_errors: list[float] = []
    for sample in samples:
        for lag in LAG_GRID_S:
            actual = interpolate_truth(truth, sample.sample_time_s - lag)
            if actual is None:
                continue
            error = math.hypot(
                sample.velocity_ned_mps[0] - actual.linear_velocity[0],
                sample.velocity_ned_mps[1] - actual.linear_velocity[1],
            )
            lag_errors[lag].append(error)
            if lag == 0.0:
                lag_zero_errors.append(error)
    lag_rmse = {
        lag: (
            math.sqrt(sum(value * value for value in values) / len(values)) if values else None
        )
        for lag, values in lag_errors.items()
    }
    valid_lags = [(lag, value) for lag, value in lag_rmse.items() if value is not None]
    best_lag = min(valid_lags, key=lambda item: (item[1], item[0]))[0] if valid_lags else None
    rmse = (
        math.sqrt(sum(value * value for value in lag_zero_errors) / len(lag_zero_errors))
        if lag_zero_errors else None
    )
    p95 = percentile(lag_zero_errors, 0.95) if lag_zero_errors else None
    coverage = len(samples) / eligible_pose_count if eligible_pose_count else 0.0
    gates = source_quality_gates(coverage, rmse, p95, best_lag)
    return {
        "candidate_count": len(samples),
        "eligible_pose_count": eligible_pose_count,
        "coverage": coverage,
        "horizontal_velocity_error_mps": numeric_summary(lag_zero_errors),
        "horizontal_velocity_rmse_mps": rmse,
        "horizontal_velocity_p95_mps": p95,
        "lag_rmse_mps": {format(lag, ".2f"): lag_rmse[lag] for lag in LAG_GRID_S},
        "best_lag_s": best_lag,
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


def classify_held_out(score: dict[str, Any]) -> str:
    return SUPPORTED if bool(score.get("passed")) else NOT_SUPPORTED


def serializable_source_summary(source: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in source.items() if key not in {"accepted_poses", "velocities"}}


def evaluate(design_root: Path, held_out_root: Path) -> dict[str, Any]:
    design_source = generate_candidate_source(design_root)
    design_truth = load_deck_truth(design_root)
    design_scores = {
        window: score_velocity_source(
            design_source["velocities"][window], design_truth, design_source["accepted_pose_count"]
        )
        for window in WINDOWS_S
    }
    selected = select_design_window(design_scores)
    result: dict[str, Any] = {
        "schema_version": 1,
        "frozen_parameters": {
            "windows_s": WINDOWS_S,
            "minimum_samples": MINIMUM_SAMPLES,
            "minimum_span_s": MINIMUM_SPAN_S,
            "lag_grid_s": LAG_GRID_S,
            "coverage_gate": COVERAGE_GATE,
            "velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "best_lag_gate_s": BEST_LAG_GATE_S,
        },
        "design": {
            "source": serializable_source_summary(design_source),
            "scores": {format(window, ".2f"): design_scores[window] for window in WINDOWS_S},
            "selected_window_s": selected,
        },
        "held_out": None,
        "ground_truth_usage": "separate scoring pass only; candidate generator has no Ground Truth input",
    }
    if selected is None:
        result["conclusion"] = NOT_SUPPORTED
        result["held_out_accessed_for_promotion"] = False
        return result

    held_source = generate_candidate_source(held_out_root)
    held_truth = load_deck_truth(held_out_root)
    held_score = score_velocity_source(
        held_source["velocities"][selected], held_truth, held_source["accepted_pose_count"]
    )
    result["held_out"] = {
        "source": serializable_source_summary(held_source),
        "selected_window_s": selected,
        "score": held_score,
    }
    result["held_out_accessed_for_promotion"] = True
    result["conclusion"] = classify_held_out(held_score)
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
