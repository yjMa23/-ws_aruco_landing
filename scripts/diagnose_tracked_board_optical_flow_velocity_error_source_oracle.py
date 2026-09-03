#!/usr/bin/env python3
"""Offline oracle decomposition for tracked Board optical-flow deck velocity."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_deck_motion_shadow import interpolate_truth, percentile, resolve_bag_uri, stamp_seconds
from evaluate_raw_image_multiframe_planar_board_twist import (
    BoardCalibration,
    BoardPose,
    CameraInfoSample,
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
import evaluate_tracked_board_optical_flow_deck_velocity as baseline
from evaluate_tracked_board_optical_flow_deck_velocity import (
    RAW_IMAGE_TOPIC,
    RawFrameState,
    TrackObservation,
    TrackSeed,
    TwistSolve,
    VelocityCandidate,
    calibrated_corner_seeds,
    common_board_plane_height,
    compose_camera_pose,
    estimate_twist_from_correspondences,
    lift_normalized_ray_to_board_plane,
    measurement_times,
    normalized_projection,
    run_klt_pair,
    track_set_has_minimum_evidence,
    undistort_pixel,
    valid_pair_dt,
)

BASELINE_ORIGIN_COUNT = 983
BASELINE_RMSE_MPS = 0.17232922190618263
BASELINE_P95_MPS = 0.2999514589865171
BASELINE_BEST_LAG_S = 0.10
BASELINE_TOLERANCE_MPS = 1.0e-9
BASELINE_REPLAY_TOLERANCE = 1.0e-9

MIN_ORACLE_COVERAGE_RATIO = 0.99
MAX_RMSE_RATIO = 0.70
MAX_ABS_BEST_LAG_S = 0.05
MAX_WORST_BLOCK_RMSE_MPS = 0.12
M0_MAX_RMSE_MPS = 0.03
M0_MAX_P95_MPS = 0.06

PROVENANCE_MISMATCH = "TRACKED_BOARD_OPTICAL_FLOW_ORACLE_PROVENANCE_MISMATCH"
MODEL_INCONSISTENT = "TRACKED_BOARD_OPTICAL_FLOW_ORACLE_MODEL_INCONSISTENT"
TRACK_DOMINANT = "TRACKED_BOARD_OPTICAL_FLOW_TRACK_CORRESPONDENCE_ERROR_DOMINANT"
CAMERA_DOMINANT = "TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT"
PNP_DOMINANT = "TRACKED_BOARD_OPTICAL_FLOW_CURRENT_PNP_GEOMETRY_ERROR_DOMINANT"
MULTICHANNEL = "TRACKED_BOARD_OPTICAL_FLOW_MULTICHANNEL_INPUT_ERROR"
NO_SINGLE_DOMINANT = "TRACKED_BOARD_OPTICAL_FLOW_NO_SINGLE_INPUT_CHANNEL_DOMINANT"


@dataclass(frozen=True)
class OracleOrigin:
    previous_time_s: float
    current_time_s: float
    measurement_time_s: float
    release_time_s: float
    tracks: tuple[TrackObservation, ...]
    previous_info: CameraInfoSample
    current_info: CameraInfoSample
    runtime_previous_camera_position_ned: np.ndarray
    runtime_previous_rotation_ned_camera: np.ndarray
    runtime_current_camera_position_ned: np.ndarray
    runtime_current_rotation_ned_camera: np.ndarray
    current_pose: BoardPose
    current_points_camera: tuple[np.ndarray, ...]
    b0_current_points_ned: tuple[np.ndarray, ...]
    b0_deck_origin_ned: np.ndarray
    b0_previous_normalized: tuple[np.ndarray, ...]
    b0_solve: TwistSolve
    previous_detector_seeds: tuple[TrackSeed, ...] = ()
    current_detector_seeds: tuple[TrackSeed, ...] = ()


@dataclass(frozen=True)
class BranchCandidate:
    measurement_time_s: float
    release_time_s: float
    velocity_ned_mps: tuple[float, float, float]
    angular_velocity_ned_radps: tuple[float, float, float]


def baseline_provenance_pass(origin_count: int, rmse_mps: float | None, p95_mps: float | None, best_lag_s: float | None) -> bool:
    return bool(
        origin_count == BASELINE_ORIGIN_COUNT
        and rmse_mps is not None
        and p95_mps is not None
        and best_lag_s is not None
        and abs(rmse_mps - BASELINE_RMSE_MPS) <= BASELINE_TOLERANCE_MPS
        and abs(p95_mps - BASELINE_P95_MPS) <= BASELINE_TOLERANCE_MPS
        and abs(best_lag_s - BASELINE_BEST_LAG_S) <= 1.0e-12
    )


def material_recovery_pass(
    *,
    coverage_ratio: float,
    rmse_ratio: float | None,
    p95_mps: float | None,
    best_lag_s: float | None,
    worst_block_rmse_mps: float | None,
) -> bool:
    return bool(
        math.isfinite(coverage_ratio)
        and coverage_ratio >= MIN_ORACLE_COVERAGE_RATIO
        and rmse_ratio is not None
        and math.isfinite(rmse_ratio)
        and rmse_ratio <= MAX_RMSE_RATIO
        and p95_mps is not None
        and math.isfinite(p95_mps)
        and p95_mps <= BASELINE_P95_MPS
        and best_lag_s is not None
        and abs(best_lag_s) <= MAX_ABS_BEST_LAG_S
        and worst_block_rmse_mps is not None
        and worst_block_rmse_mps <= MAX_WORST_BLOCK_RMSE_MPS
    )


def m0_sanity_pass(*, rmse_mps: float | None, p95_mps: float | None, best_lag_s: float | None) -> bool:
    return bool(
        rmse_mps is not None
        and rmse_mps <= M0_MAX_RMSE_MPS
        and p95_mps is not None
        and p95_mps <= M0_MAX_P95_MPS
        and best_lag_s is not None
        and abs(best_lag_s) <= MAX_ABS_BEST_LAG_S
    )


def classify(provenance_ok: bool, m0_ok: bool, t0_ok: bool, c0_ok: bool, p0_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not m0_ok:
        return MODEL_INCONSISTENT
    passed = [t0_ok, c0_ok, p0_ok]
    if sum(bool(value) for value in passed) > 1:
        return MULTICHANNEL
    if t0_ok:
        return TRACK_DOMINANT
    if c0_ok:
        return CAMERA_DOMINANT
    if p0_ok:
        return PNP_DOMINANT
    return NO_SINGLE_DOMINANT


def object_point_for_identity(
    marker_id: int, corner_index: int, calibrations: Sequence[BoardCalibration]
) -> np.ndarray | None:
    if corner_index < 0 or corner_index >= 4:
        return None
    by_id = {item.marker_id: item for item in calibrations}
    if marker_id not in by_id:
        return None
    points = board_marker_object_corners(by_id[marker_id])
    point = np.asarray(points[corner_index], dtype=np.float64).reshape(3)
    return point if np.all(np.isfinite(point)) else None


def _detect_board(gray: np.ndarray, dictionary: Any, detector_parameters: Any) -> tuple[list[int], list[np.ndarray]]:
    corners_raw, ids_raw, _rejected = cv2.aruco.detectMarkers(gray, dictionary, parameters=detector_parameters)
    ids = [] if ids_raw is None else [int(value) for value in np.asarray(ids_raw).reshape(-1)]
    corners = [np.asarray(item, dtype=np.float64).reshape(4, 2) for item in corners_raw]
    return ids, corners


def _seed_set_has_minimum(seeds: Sequence[Any]) -> bool:
    return len(seeds) >= baseline.MIN_TRACKS and len({item.marker_id for item in seeds}) >= baseline.MIN_MARKERS


def generate_oracle_origins(episode_root: Path) -> dict[str, Any]:
    calibrations, max_rmse, camera_translation, camera_orientation, dictionary_name = load_static_config(episode_root)
    camera_info, odometry, _support_counts = load_runtime_support(episode_root)
    plane_z = common_board_plane_height(calibrations)
    dictionary = dictionary_from_name(dictionary_name)
    detector_parameters = cv2.aruco.DetectorParameters_create()
    detector_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = baseline.load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if RAW_IMAGE_TOPIC not in topic_types:
        raise RuntimeError("bag is missing raw image topic")
    image_type = get_message(topic_types[RAW_IMAGE_TOPIC])

    previous_frame: RawFrameState | None = None
    previous_pose: BoardPose | None = None
    origins: list[OracleOrigin] = []

    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        if topic != RAW_IMAGE_TOPIC:
            continue
        message = deserialize_message(serialized, image_type)
        sample_time_s = stamp_seconds(message.header.stamp)
        gray = image_to_gray(message)
        info = nearest_camera_info(camera_info, sample_time_s)
        odom = interpolate_vehicle_odometry(odometry, sample_time_s)
        camera_position: np.ndarray | None = None
        rotation_ned_camera: np.ndarray | None = None
        if odom is not None:
            camera_position, rotation_ned_camera = compose_camera_pose(odom, camera_translation, camera_orientation)

        ids, corners = _detect_board(gray, dictionary, detector_parameters)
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
        current_frame = RawFrameState(sample_time_s, gray, seeds, info, camera_position, rotation_ned_camera)

        if info is None or camera_position is None or rotation_ned_camera is None or pose is None:
            previous_frame = current_frame
            continue
        if previous_frame is None:
            previous_frame = current_frame
            continue
        dt_s = sample_time_s - previous_frame.sample_time_s
        if not valid_pair_dt(dt_s):
            previous_frame = current_frame
            continue
        if (
            previous_frame.camera_info is None
            or previous_frame.camera_position_ned is None
            or previous_frame.rotation_ned_camera is None
        ):
            previous_frame = current_frame
            continue
        if not _seed_set_has_minimum(previous_frame.seeds):
            previous_frame = current_frame
            continue
        tracks = run_klt_pair(previous_frame.gray_image, gray, previous_frame.seeds)
        if not track_set_has_minimum_evidence(tracks):
            previous_frame = current_frame
            continue

        current_points_camera: list[np.ndarray] = []
        current_points_ned: list[np.ndarray] = []
        previous_normalized: list[np.ndarray] = []
        geometry_tracks: list[TrackObservation] = []
        for track in tracks:
            current_norm = undistort_pixel(track.current_pixel_px, info)
            previous_norm = undistort_pixel(track.previous_pixel_px, previous_frame.camera_info)
            if current_norm is None or previous_norm is None:
                continue
            point_camera = lift_normalized_ray_to_board_plane(
                current_norm,
                pose.rotation_camera_deck,
                pose.tvec_camera_deck,
                plane_z,
            )
            if point_camera is None:
                continue
            point_ned = rotation_ned_camera @ point_camera + camera_position
            if not np.all(np.isfinite(point_ned)):
                continue
            current_points_camera.append(point_camera)
            current_points_ned.append(point_ned)
            previous_normalized.append(previous_norm)
            geometry_tracks.append(track)
        if len(geometry_tracks) < baseline.MIN_TRACKS or len({item.marker_id for item in geometry_tracks}) < baseline.MIN_MARKERS:
            previous_frame = current_frame
            continue

        deck_origin_ned = camera_position + rotation_ned_camera @ pose.tvec_camera_deck.reshape(3)
        solve = estimate_twist_from_correspondences(
            current_points_ned,
            deck_origin_ned,
            previous_frame.camera_position_ned,
            previous_frame.rotation_ned_camera,
            previous_normalized,
            dt_s,
        )
        if solve is None:
            previous_frame = current_frame
            continue
        measurement_time_s, release_time_s = measurement_times(previous_frame.sample_time_s, sample_time_s)
        origins.append(
            OracleOrigin(
                previous_frame.sample_time_s,
                sample_time_s,
                measurement_time_s,
                release_time_s,
                tuple(geometry_tracks),
                previous_frame.camera_info,
                info,
                np.asarray(previous_frame.camera_position_ned, dtype=np.float64),
                np.asarray(previous_frame.rotation_ned_camera, dtype=np.float64),
                np.asarray(camera_position, dtype=np.float64),
                np.asarray(rotation_ned_camera, dtype=np.float64),
                pose,
                tuple(np.asarray(item, dtype=np.float64) for item in current_points_camera),
                tuple(np.asarray(item, dtype=np.float64) for item in current_points_ned),
                np.asarray(deck_origin_ned, dtype=np.float64),
                tuple(np.asarray(item, dtype=np.float64) for item in previous_normalized),
                solve,
                tuple(previous_frame.seeds),
                tuple(seeds),
            )
        )
        previous_frame = current_frame
    return {
        "origins": origins,
        "calibrations": calibrations,
        "camera_translation": camera_translation,
        "camera_orientation": camera_orientation,
    }


def _b0_candidate(origin: OracleOrigin) -> BranchCandidate:
    return BranchCandidate(
        origin.measurement_time_s,
        origin.release_time_s,
        origin.b0_solve.linear_velocity_ned_mps,
        origin.b0_solve.angular_velocity_ned_radps,
    )


def baseline_origin_replay_diagnostics(origins: Sequence[OracleOrigin], authoritative: Sequence[VelocityCandidate]) -> dict[str, Any]:
    if len(origins) != len(authoritative):
        return {
            "origin_count": len(origins),
            "authoritative_count": len(authoritative),
            "max_measurement_time_error_s": math.inf,
            "max_velocity_error_mps": math.inf,
            "passed": False,
        }
    max_time = 0.0
    max_velocity = 0.0
    for origin, candidate in zip(origins, authoritative):
        max_time = max(max_time, abs(origin.measurement_time_s - candidate.measurement_time_s))
        delta = np.asarray(origin.b0_solve.linear_velocity_ned_mps) - np.asarray(candidate.velocity_ned_mps)
        max_velocity = max(max_velocity, float(np.linalg.norm(delta)))
    return {
        "origin_count": len(origins),
        "authoritative_count": len(authoritative),
        "max_measurement_time_error_s": max_time,
        "max_velocity_error_mps": max_velocity,
        "passed": max_time <= BASELINE_REPLAY_TOLERANCE and max_velocity <= BASELINE_REPLAY_TOLERANCE,
    }


def _physical_corner_ned(track: TrackObservation, calibrations: Sequence[BoardCalibration], deck_pose: GroundTruthPose) -> np.ndarray | None:
    object_point = object_point_for_identity(track.marker_id, track.corner_index, calibrations)
    if object_point is None:
        return None
    rotation_ned_deck = quaternion_to_rotation_matrix(deck_pose.orientation_wxyz)
    point = rotation_ned_deck @ object_point + np.asarray(deck_pose.position_ned, dtype=np.float64)
    return point if np.all(np.isfinite(point)) else None


def reanchor_physical_geometry_to_runtime_camera(
    points_ned: Sequence[np.ndarray],
    deck_origin_ned: Sequence[float],
    physical_camera_position_ned: Sequence[float],
    physical_rotation_ned_camera: np.ndarray,
    runtime_camera_position_ned: Sequence[float],
    runtime_rotation_ned_camera: np.ndarray,
) -> tuple[list[np.ndarray], np.ndarray]:
    physical_camera_position = np.asarray(physical_camera_position_ned, dtype=np.float64).reshape(3)
    physical_rotation = np.asarray(physical_rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    runtime_camera_position = np.asarray(runtime_camera_position_ned, dtype=np.float64).reshape(3)
    runtime_rotation = np.asarray(runtime_rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    origin = np.asarray(deck_origin_ned, dtype=np.float64).reshape(3)
    relative_origin_camera = physical_rotation.T @ (origin - physical_camera_position)
    anchored_origin = runtime_camera_position + runtime_rotation @ relative_origin_camera
    anchored_points = []
    for point in points_ned:
        value = np.asarray(point, dtype=np.float64).reshape(3)
        relative_camera = physical_rotation.T @ (value - physical_camera_position)
        anchored_points.append(runtime_camera_position + runtime_rotation @ relative_camera)
    return anchored_points, anchored_origin


def _physical_previous_normalized(
    track: TrackObservation,
    calibrations: Sequence[BoardCalibration],
    deck_pose: GroundTruthPose,
    camera_position_ned: np.ndarray,
    rotation_ned_camera: np.ndarray,
) -> np.ndarray | None:
    point_ned = _physical_corner_ned(track, calibrations, deck_pose)
    if point_ned is None:
        return None
    point_camera = rotation_ned_camera.T @ (point_ned - camera_position_ned)
    try:
        return normalized_projection(point_camera)
    except ValueError:
        return None


def _branch_candidate(origin: OracleOrigin, solve: TwistSolve) -> BranchCandidate:
    return BranchCandidate(
        origin.measurement_time_s,
        origin.release_time_s,
        solve.linear_velocity_ned_mps,
        solve.angular_velocity_ned_radps,
    )


def build_oracle_branches(episode_root: Path, runtime: dict[str, Any]) -> dict[str, Any]:
    origins: list[OracleOrigin] = runtime["origins"]
    calibrations: list[BoardCalibration] = runtime["calibrations"]
    camera_translation = runtime["camera_translation"]
    camera_orientation = runtime["camera_orientation"]
    deck_gt, uav_gt = load_pose_oracles(episode_root)

    branches: dict[str, list[BranchCandidate]] = {"B0": [], "T0": [], "C0": [], "P0": [], "M0": []}
    failures = {"T0": 0, "C0": 0, "P0": 0, "M0": 0, "oracle_support": 0}

    for origin in origins:
        branches["B0"].append(_b0_candidate(origin))
        deck_previous = interpolate_ground_truth_pose(deck_gt, origin.previous_time_s)
        deck_current = interpolate_ground_truth_pose(deck_gt, origin.current_time_s)
        uav_previous = interpolate_ground_truth_pose(uav_gt, origin.previous_time_s)
        uav_current = interpolate_ground_truth_pose(uav_gt, origin.current_time_s)
        if None in (deck_previous, deck_current, uav_previous, uav_current):
            failures["oracle_support"] += 1
            continue
        assert deck_previous is not None and deck_current is not None
        assert uav_previous is not None and uav_current is not None
        gt_prev_camera_pos, gt_prev_camera_rot = ground_truth_camera_pose(
            uav_previous, camera_translation, camera_orientation
        )
        gt_cur_camera_pos, gt_cur_camera_rot = ground_truth_camera_pose(
            uav_current, camera_translation, camera_orientation
        )
        dt_s = origin.current_time_s - origin.previous_time_s

        ideal_previous: list[np.ndarray] = []
        exact_current_points: list[np.ndarray] = []
        support_ok = True
        for track in origin.tracks:
            previous_norm = _physical_previous_normalized(
                track, calibrations, deck_previous, gt_prev_camera_pos, gt_prev_camera_rot
            )
            current_point = _physical_corner_ned(track, calibrations, deck_current)
            if previous_norm is None or current_point is None:
                support_ok = False
                break
            ideal_previous.append(previous_norm)
            exact_current_points.append(current_point)
        if not support_ok:
            failures["oracle_support"] += 1
            continue

        t0 = estimate_twist_from_correspondences(
            origin.b0_current_points_ned,
            origin.b0_deck_origin_ned,
            origin.runtime_previous_camera_position_ned,
            origin.runtime_previous_rotation_ned_camera,
            ideal_previous,
            dt_s,
        )
        if t0 is None:
            failures["T0"] += 1
        else:
            branches["T0"].append(_branch_candidate(origin, t0))

        c0_points = [
            gt_cur_camera_rot @ point_camera + gt_cur_camera_pos
            for point_camera in origin.current_points_camera
        ]
        c0_origin = gt_cur_camera_pos + gt_cur_camera_rot @ origin.current_pose.tvec_camera_deck.reshape(3)
        c0 = estimate_twist_from_correspondences(
            c0_points,
            c0_origin,
            gt_prev_camera_pos,
            gt_prev_camera_rot,
            origin.b0_previous_normalized,
            dt_s,
        )
        if c0 is None:
            failures["C0"] += 1
        else:
            branches["C0"].append(_branch_candidate(origin, c0))

        p0_points, p0_origin = reanchor_physical_geometry_to_runtime_camera(
            exact_current_points,
            deck_current.position_ned,
            gt_cur_camera_pos,
            gt_cur_camera_rot,
            origin.runtime_current_camera_position_ned,
            origin.runtime_current_rotation_ned_camera,
        )
        p0 = estimate_twist_from_correspondences(
            p0_points,
            p0_origin,
            origin.runtime_previous_camera_position_ned,
            origin.runtime_previous_rotation_ned_camera,
            origin.b0_previous_normalized,
            dt_s,
        )
        if p0 is None:
            failures["P0"] += 1
        else:
            branches["P0"].append(_branch_candidate(origin, p0))

        m0 = estimate_twist_from_correspondences(
            exact_current_points,
            np.asarray(deck_current.position_ned, dtype=np.float64),
            gt_prev_camera_pos,
            gt_prev_camera_rot,
            ideal_previous,
            dt_s,
        )
        if m0 is None:
            failures["M0"] += 1
        else:
            branches["M0"].append(_branch_candidate(origin, m0))
    return {"branches": branches, "failures": failures}


def _horizontal_error(candidate: BranchCandidate, truth_state: Any) -> float:
    return math.hypot(
        candidate.velocity_ned_mps[0] - truth_state.linear_velocity[0],
        candidate.velocity_ned_mps[1] - truth_state.linear_velocity[1],
    )


def _rmse(values: Sequence[float]) -> float | None:
    if not values:
        return None
    array = np.asarray(values, dtype=np.float64)
    return float(math.sqrt(float(np.mean(array * array))))


def score_branch(candidates: Sequence[BranchCandidate], truth: Sequence[Any], baseline_count: int) -> dict[str, Any]:
    ordered = sorted(candidates, key=lambda item: item.measurement_time_s)
    scoreable: list[tuple[BranchCandidate, Any]] = []
    gt_missing = 0
    for candidate in ordered:
        actual = interpolate_truth(truth, candidate.measurement_time_s)
        if actual is None:
            gt_missing += 1
            continue
        scoreable.append((candidate, actual))
    errors = [_horizontal_error(candidate, actual) for candidate, actual in scoreable]
    rmse = _rmse(errors)
    p95 = percentile(errors, 0.95) if errors else None

    lag_scores: dict[str, float | None] = {}
    best_lag: float | None = None
    best_lag_rmse: float | None = None
    for lag_s in baseline.LAG_GRID_S:
        lag_errors: list[float] = []
        for candidate in ordered:
            actual = interpolate_truth(truth, candidate.measurement_time_s + lag_s)
            if actual is not None:
                lag_errors.append(_horizontal_error(candidate, actual))
        lag_rmse = _rmse(lag_errors)
        lag_scores[f"{lag_s:+.2f}"] = lag_rmse
        if lag_rmse is not None and (best_lag_rmse is None or lag_rmse < best_lag_rmse):
            best_lag = lag_s
            best_lag_rmse = lag_rmse

    blocks: list[dict[str, Any]] = []
    if len(scoreable) >= baseline.CHRONOLOGICAL_BLOCK_COUNT:
        for index, indices in enumerate(np.array_split(np.arange(len(scoreable)), baseline.CHRONOLOGICAL_BLOCK_COUNT)):
            values = [_horizontal_error(*scoreable[int(item)]) for item in indices]
            blocks.append(
                {
                    "block": index,
                    "count": len(values),
                    "rmse_mps": _rmse(values),
                    "p95_mps": percentile(values, 0.95) if values else None,
                }
            )
    worst_block = max((float(item["rmse_mps"]) for item in blocks if item["rmse_mps"] is not None), default=None)
    coverage_ratio = len(ordered) / baseline_count if baseline_count else 0.0
    return {
        "candidate_count": len(ordered),
        "coverage_ratio_vs_b0": coverage_ratio,
        "valid_origin_count": len(scoreable),
        "gt_missing_origin_count": gt_missing,
        "horizontal_velocity_error_mps": numeric_summary(errors),
        "horizontal_velocity_rmse_mps": rmse,
        "horizontal_velocity_p95_mps": p95,
        "rmse_ratio_vs_b0": rmse / BASELINE_RMSE_MPS if rmse is not None else None,
        "lag_rmse_mps": lag_scores,
        "best_lag_s": best_lag,
        "best_lag_rmse_mps": best_lag_rmse,
        "chronological_blocks": blocks,
        "worst_block_rmse_mps": worst_block,
    }


def evaluate(episode_root: Path) -> dict[str, Any]:
    authoritative_source = baseline.generate_candidate_source(episode_root)
    truth = load_deck_truth(episode_root)
    authoritative_score = baseline.score_source(authoritative_source, truth)
    baseline_metrics_ok = baseline_provenance_pass(
        int(authoritative_source["candidate_origin_count"]),
        authoritative_score.get("horizontal_velocity_rmse_mps"),
        authoritative_score.get("horizontal_velocity_p95_mps"),
        authoritative_score.get("best_lag_s"),
    )

    runtime = generate_oracle_origins(episode_root)
    replay = baseline_origin_replay_diagnostics(runtime["origins"], authoritative_source["candidates"])
    provenance_ok = baseline_metrics_ok and bool(replay["passed"])
    if not provenance_ok:
        return {
            "schema_version": 1,
            "episode": str(episode_root),
            "ground_truth_usage": "none before B0 runtime replay; oracle scoring not run on provenance failure",
            "b0_authoritative_score": authoritative_score,
            "b0_replay": replay,
            "conclusion": PROVENANCE_MISMATCH,
        }

    oracle = build_oracle_branches(episode_root, runtime)
    branches = oracle["branches"]
    scores = {
        name: score_branch(candidates, truth, len(branches["B0"]))
        for name, candidates in branches.items()
    }
    for name in ("T0", "C0", "P0"):
        score = scores[name]
        score["material_recovery_pass"] = material_recovery_pass(
            coverage_ratio=float(score["coverage_ratio_vs_b0"]),
            rmse_ratio=score.get("rmse_ratio_vs_b0"),
            p95_mps=score.get("horizontal_velocity_p95_mps"),
            best_lag_s=score.get("best_lag_s"),
            worst_block_rmse_mps=score.get("worst_block_rmse_mps"),
        )
    m0 = scores["M0"]
    m0_ok = m0_sanity_pass(
        rmse_mps=m0.get("horizontal_velocity_rmse_mps"),
        p95_mps=m0.get("horizontal_velocity_p95_mps"),
        best_lag_s=m0.get("best_lag_s"),
    )
    m0["sanity_pass"] = m0_ok
    conclusion = classify(
        True,
        m0_ok,
        bool(scores["T0"]["material_recovery_pass"]),
        bool(scores["C0"]["material_recovery_pass"]),
        bool(scores["P0"]["material_recovery_pass"]),
    )
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_gates": {
            "baseline_origin_count": BASELINE_ORIGIN_COUNT,
            "baseline_rmse_mps": BASELINE_RMSE_MPS,
            "baseline_p95_mps": BASELINE_P95_MPS,
            "baseline_best_lag_s": BASELINE_BEST_LAG_S,
            "minimum_oracle_coverage_ratio": MIN_ORACLE_COVERAGE_RATIO,
            "maximum_rmse_ratio": MAX_RMSE_RATIO,
            "maximum_abs_best_lag_s": MAX_ABS_BEST_LAG_S,
            "maximum_worst_block_rmse_mps": MAX_WORST_BLOCK_RMSE_MPS,
            "m0_max_rmse_mps": M0_MAX_RMSE_MPS,
            "m0_max_p95_mps": M0_MAX_P95_MPS,
        },
        "ground_truth_usage": "loaded only after authoritative B0 candidate/source generation and runtime replay for frozen offline oracle substitutions/scoring",
        "held_out_accessed": False,
        "b0_authoritative_score": authoritative_score,
        "b0_replay": replay,
        "oracle_failure_counts": oracle["failures"],
        "branch_semantics": {
            "B0": "committed tracked-corner + runtime camera + current PnP source",
            "T0": "B0 current PnP/runtime camera with physical exact previous same-corner observation",
            "C0": "B0 raw correspondence/current relative PnP geometry re-anchored by physical GT previous/current camera pose",
            "P0": "B0 raw correspondence/runtime camera with physical current Board corner geometry/origin",
            "M0": "physical Board geometry + exact physical correspondence + physical GT camera pose through unchanged first-order midpoint solve",
        },
        "scores": scores,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnose tracked Board optical-flow deck-velocity error sources.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
