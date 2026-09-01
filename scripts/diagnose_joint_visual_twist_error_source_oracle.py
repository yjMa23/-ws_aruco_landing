#!/usr/bin/env python3
"""Offline oracle decomposition for the joint raw-image visual-twist error floor."""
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

from evaluate_deck_motion_shadow import (
    DEFAULT_UAV_MODEL_NAME,
    GROUND_TRUTH_TOPIC,
    Q_BODY_DECK,
    Q_NED_ENU,
    RigidState,
    UAV_GROUND_TRUTH_TOPIC,
    load_ros_modules,
    normalize_quaternion,
    normalize_quaternion_or_none,
    quaternion_multiply,
    quaternion_slerp,
    resolve_bag_uri,
    stamp_seconds,
)
from evaluate_joint_image_space_planar_board_pose_twist import (
    CornerFrame,
    JointCandidate,
    collect_causal_corner_window,
    compose_camera_pose,
    load_corner_frames,
    score_joint_source,
    solve_joint_pose_twist,
    window_has_minimum_evidence,
)
from evaluate_raw_image_multiframe_planar_board_twist import (
    OdomSample,
    load_deck_truth,
    load_static_config,
    quaternion_to_rotation_matrix,
)

WINDOW_S = 0.20
O3_RMSE_GATE_MPS = 0.02
O3_P95_GATE_MPS = 0.04
O3_BEST_LAG_GATE_S = 0.05
QUALITY_RMSE_GATE_MPS = 0.10
QUALITY_P95_GATE_MPS = 0.20
QUALITY_BEST_LAG_GATE_S = 0.10
BASELINE_EXPECTED_RMSE_MPS = 0.15157022359447633
BASELINE_EXPECTED_P95_MPS = 0.24528212278744832
BASELINE_REPRODUCTION_TOLERANCE_MPS = 5.0e-4

Q_GAZEBO_UAV_FLU_TO_FRD = (0.0, 1.0, 0.0, 0.0)

MODEL_INCONSISTENT = "JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT"
UAV_DOMINANT = "JOINT_VISUAL_TWIST_ERROR_SOURCE_UAV_CAMERA_MOTION_DOMINANT"
IMAGE_DOMINANT = "JOINT_VISUAL_TWIST_ERROR_SOURCE_IMAGE_BOARD_OBSERVATION_DOMINANT"
MIXED = "JOINT_VISUAL_TWIST_ERROR_SOURCE_MIXED_IMAGE_AND_CAMERA_MOTION_LIMITED"
INTERACTION = "JOINT_VISUAL_TWIST_ERROR_SOURCE_INTERACTION_OR_BASELINE_COMBINATION_DOMINANT"


@dataclass(frozen=True)
class GroundTruthPose:
    sample_time_s: float
    position_ned: tuple[float, float, float]
    orientation_wxyz: tuple[float, float, float, float]


def enu_position_to_ned(position_xyz: Sequence[float]) -> tuple[float, float, float]:
    x, y, z = (float(value) for value in position_xyz)
    if not all(math.isfinite(value) for value in (x, y, z)):
        raise ValueError("position must be finite")
    return (y, x, -z)


def gazebo_uav_orientation_to_ned_frd(
    orientation_wxyz: Sequence[float],
) -> tuple[float, float, float, float]:
    return normalize_quaternion(
        quaternion_multiply(
            quaternion_multiply(Q_NED_ENU, orientation_wxyz),
            Q_GAZEBO_UAV_FLU_TO_FRD,
        )
    )


def gazebo_deck_orientation_to_ned(
    orientation_wxyz: Sequence[float],
) -> tuple[float, float, float, float]:
    return normalize_quaternion(
        quaternion_multiply(
            quaternion_multiply(Q_NED_ENU, orientation_wxyz),
            Q_BODY_DECK,
        )
    )


def interpolate_ground_truth_pose(
    samples: Sequence[GroundTruthPose], time_s: float
) -> GroundTruthPose | None:
    if not samples or time_s < samples[0].sample_time_s or time_s > samples[-1].sample_time_s:
        return None
    times = [sample.sample_time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].sample_time_s - time_s) <= 1.0e-12:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    lower = samples[upper - 1]
    higher = samples[upper]
    span = higher.sample_time_s - lower.sample_time_s
    if span <= 0.0:
        return None
    ratio = (time_s - lower.sample_time_s) / span
    position = tuple(
        (1.0 - ratio) * lower.position_ned[index] + ratio * higher.position_ned[index]
        for index in range(3)
    )
    orientation = quaternion_slerp(lower.orientation_wxyz, higher.orientation_wxyz, ratio)
    return GroundTruthPose(time_s, position, orientation)


def load_pose_oracles(
    episode_root: Path,
    uav_model_name: str = DEFAULT_UAV_MODEL_NAME,
) -> tuple[list[GroundTruthPose], list[GroundTruthPose]]:
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing oracle Ground Truth topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}
    deck: list[GroundTruthPose] = []
    uav: list[GroundTruthPose] = []
    while reader.has_next():
        topic, serialized, _timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        pose = message.pose.pose
        q = normalize_quaternion_or_none(
            (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
        )
        xyz = (float(pose.position.x), float(pose.position.y), float(pose.position.z))
        if q is None or not all(math.isfinite(value) for value in xyz):
            continue
        time_s = stamp_seconds(message.header.stamp)
        if topic == UAV_GROUND_TRUTH_TOPIC:
            if message.child_frame_id != uav_model_name + "/base_link":
                continue
            uav.append(
                GroundTruthPose(
                    time_s,
                    enu_position_to_ned(xyz),
                    gazebo_uav_orientation_to_ned_frd(q),
                )
            )
        else:
            deck.append(
                GroundTruthPose(
                    time_s,
                    enu_position_to_ned(xyz),
                    gazebo_deck_orientation_to_ned(q),
                )
            )
    deck.sort(key=lambda item: item.sample_time_s)
    uav.sort(key=lambda item: item.sample_time_s)
    if not deck or not uav:
        raise RuntimeError("no usable GT deck/UAV poses for oracle decomposition")
    return deck, uav


def ground_truth_camera_pose(
    uav_pose: GroundTruthPose,
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> tuple[np.ndarray, np.ndarray]:
    odom = OdomSample(uav_pose.sample_time_s, uav_pose.position_ned, uav_pose.orientation_wxyz)
    return compose_camera_pose(odom, camera_translation_frd_m, camera_orientation_wxyz)


def camera_relative_init(frame: CornerFrame) -> tuple[np.ndarray, np.ndarray]:
    relative_position = frame.rotation_ned_camera.T @ (
        frame.init_position_ned - frame.camera_position_ned
    )
    relative_rotation = frame.rotation_ned_camera.T @ frame.init_rotation_ned_deck
    return relative_position, relative_rotation


def replace_camera_pose(
    frame: CornerFrame,
    camera_position_ned: np.ndarray,
    rotation_ned_camera: np.ndarray,
) -> CornerFrame:
    relative_position, relative_rotation = camera_relative_init(frame)
    return CornerFrame(
        frame.sample_time_s,
        frame.camera_matrix,
        frame.distortion,
        np.asarray(camera_position_ned, dtype=np.float64).reshape(3),
        np.asarray(rotation_ned_camera, dtype=np.float64).reshape(3, 3),
        frame.object_points_deck,
        frame.image_points_px,
        np.asarray(camera_position_ned, dtype=np.float64).reshape(3)
        + np.asarray(rotation_ned_camera, dtype=np.float64).reshape(3, 3) @ relative_position,
        np.asarray(rotation_ned_camera, dtype=np.float64).reshape(3, 3) @ relative_rotation,
    )


def ideal_corner_pixels(
    frame: CornerFrame,
    deck_pose: GroundTruthPose,
    camera_position_ned: np.ndarray,
    rotation_ned_camera: np.ndarray,
) -> np.ndarray:
    rotation_ned_deck = quaternion_to_rotation_matrix(deck_pose.orientation_wxyz)
    rotation_camera_deck = rotation_ned_camera.T @ rotation_ned_deck
    translation_camera_deck = rotation_ned_camera.T @ (
        np.asarray(deck_pose.position_ned, dtype=np.float64) - camera_position_ned
    )
    camera_points = (
        rotation_camera_deck @ frame.object_points_deck.T
    ).T + translation_camera_deck.reshape(1, 3)
    if not np.all(np.isfinite(camera_points)) or np.any(camera_points[:, 2] <= 1.0e-6):
        raise ValueError("ideal board corner has nonpositive depth")
    rvec, _ = cv2.Rodrigues(rotation_camera_deck)
    projected, _ = cv2.projectPoints(
        frame.object_points_deck,
        rvec,
        translation_camera_deck.reshape(3, 1),
        frame.camera_matrix,
        frame.distortion,
    )
    pixels = projected.reshape(-1, 2)
    if not np.all(np.isfinite(pixels)):
        raise ValueError("ideal projected pixels are nonfinite")
    return pixels


def make_ideal_frame(
    frame: CornerFrame,
    deck_pose: GroundTruthPose,
    physical_camera_position_ned: np.ndarray,
    physical_rotation_ned_camera: np.ndarray,
    solver_camera_position_ned: np.ndarray,
    solver_rotation_ned_camera: np.ndarray,
) -> CornerFrame:
    pixels = ideal_corner_pixels(
        frame, deck_pose, physical_camera_position_ned, physical_rotation_ned_camera
    )
    return CornerFrame(
        frame.sample_time_s,
        frame.camera_matrix,
        frame.distortion,
        np.asarray(solver_camera_position_ned, dtype=np.float64).reshape(3),
        np.asarray(solver_rotation_ned_camera, dtype=np.float64).reshape(3, 3),
        frame.object_points_deck,
        pixels,
        np.asarray(deck_pose.position_ned, dtype=np.float64),
        quaternion_to_rotation_matrix(deck_pose.orientation_wxyz),
    )


def build_common_variants(episode_root: Path) -> dict[str, Any]:
    loaded = load_corner_frames(episode_root)
    frames: list[CornerFrame] = loaded["frames"]
    deck_gt, uav_gt = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    b0: list[CornerFrame] = []
    o1: list[CornerFrame] = []
    o2: list[CornerFrame] = []
    o3: list[CornerFrame] = []
    missing_gt = 0
    ideal_projection_failures = 0
    for frame in frames:
        deck_pose = interpolate_ground_truth_pose(deck_gt, frame.sample_time_s)
        uav_pose = interpolate_ground_truth_pose(uav_gt, frame.sample_time_s)
        if deck_pose is None or uav_pose is None:
            missing_gt += 1
            continue
        gt_camera_position, gt_rotation_ned_camera = ground_truth_camera_pose(
            uav_pose, camera_translation, camera_orientation
        )
        try:
            o2_frame = make_ideal_frame(
                frame,
                deck_pose,
                gt_camera_position,
                gt_rotation_ned_camera,
                frame.camera_position_ned,
                frame.rotation_ned_camera,
            )
            o3_frame = make_ideal_frame(
                frame,
                deck_pose,
                gt_camera_position,
                gt_rotation_ned_camera,
                gt_camera_position,
                gt_rotation_ned_camera,
            )
        except (cv2.error, ValueError):
            ideal_projection_failures += 1
            continue
        b0.append(frame)
        o1.append(replace_camera_pose(frame, gt_camera_position, gt_rotation_ned_camera))
        o2.append(o2_frame)
        o3.append(o3_frame)
    return {
        "episode": str(episode_root),
        "loaded_origin_count": len(frames),
        "common_origin_count": len(b0),
        "missing_ground_truth_pose_count": missing_gt,
        "ideal_projection_failure_count": ideal_projection_failures,
        "B0": b0,
        "O1": o1,
        "O2": o2,
        "O3": o3,
    }


def solve_variant(frames: Sequence[CornerFrame]) -> tuple[list[JointCandidate], int, int]:
    candidates: list[JointCandidate] = []
    insufficient = 0
    solver_failure = 0
    for origin in frames:
        window = collect_causal_corner_window(frames, origin.sample_time_s, WINDOW_S)
        if not window_has_minimum_evidence(window):
            insufficient += 1
            continue
        candidate = solve_joint_pose_twist(window)
        if candidate is None:
            solver_failure += 1
            continue
        candidates.append(candidate)
    return candidates, insufficient, solver_failure


def quality_pass(score: dict[str, Any]) -> bool:
    return bool(
        score.get("horizontal_velocity_rmse_mps") is not None
        and score["horizontal_velocity_rmse_mps"] <= QUALITY_RMSE_GATE_MPS + 1.0e-12
        and score.get("horizontal_velocity_p95_mps") is not None
        and score["horizontal_velocity_p95_mps"] <= QUALITY_P95_GATE_MPS + 1.0e-12
        and score.get("best_lag_s") is not None
        and score["best_lag_s"] <= QUALITY_BEST_LAG_GATE_S + 1.0e-12
    )


def o3_sanity_pass(score: dict[str, Any]) -> bool:
    return bool(
        score.get("coverage", 0.0) >= 0.90 - 1.0e-12
        and score.get("nonfinite_candidate_count") == 0
        and score.get("horizontal_velocity_rmse_mps") is not None
        and score["horizontal_velocity_rmse_mps"] <= O3_RMSE_GATE_MPS + 1.0e-12
        and score.get("horizontal_velocity_p95_mps") is not None
        and score["horizontal_velocity_p95_mps"] <= O3_P95_GATE_MPS + 1.0e-12
        and score.get("best_lag_s") is not None
        and score["best_lag_s"] <= O3_BEST_LAG_GATE_S + 1.0e-12
    )


def classify_oracle(o1_pass: bool, o2_pass: bool, o3_pass: bool = True) -> str:
    if not o3_pass:
        return MODEL_INCONSISTENT
    if o1_pass and not o2_pass:
        return UAV_DOMINANT
    if not o1_pass and o2_pass:
        return IMAGE_DOMINANT
    if not o1_pass and not o2_pass:
        return MIXED
    return INTERACTION


def score_variant(
    candidates: Sequence[JointCandidate],
    truth: Sequence[RigidState],
    common_origin_count: int,
    insufficient: int,
    solver_failure: int,
) -> dict[str, Any]:
    score = score_joint_source(candidates, truth, common_origin_count)
    score["window_insufficient_count"] = insufficient
    score["solver_failure_count"] = solver_failure
    score["source_quality_pass"] = quality_pass(score)
    return score


def evaluate(episode_root: Path) -> dict[str, Any]:
    variants = build_common_variants(episode_root)
    truth = load_deck_truth(episode_root)
    common = int(variants["common_origin_count"])
    scores: dict[str, dict[str, Any]] = {}
    for name in ("B0", "O1", "O2", "O3"):
        candidates, insufficient, failures = solve_variant(variants[name])
        scores[name] = score_variant(candidates, truth, common, insufficient, failures)
    b0_rmse = scores["B0"]["horizontal_velocity_rmse_mps"]
    b0_p95 = scores["B0"]["horizontal_velocity_p95_mps"]
    reproduction_pass = bool(
        b0_rmse is not None
        and b0_p95 is not None
        and abs(b0_rmse - BASELINE_EXPECTED_RMSE_MPS) <= BASELINE_REPRODUCTION_TOLERANCE_MPS
        and abs(b0_p95 - BASELINE_EXPECTED_P95_MPS) <= BASELINE_REPRODUCTION_TOLERANCE_MPS
    )
    sanity = o3_sanity_pass(scores["O3"])
    conclusion = classify_oracle(
        bool(scores["O1"]["source_quality_pass"]),
        bool(scores["O2"]["source_quality_pass"]),
        sanity,
    )
    def ratio(name: str) -> float | None:
        value = scores[name]["horizontal_velocity_rmse_mps"]
        if value is None or b0_rmse is None or b0_rmse <= 0.0:
            return None
        return float(value) / float(b0_rmse)
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "window_s": WINDOW_S,
            "quality_rmse_gate_mps": QUALITY_RMSE_GATE_MPS,
            "quality_p95_gate_mps": QUALITY_P95_GATE_MPS,
            "quality_best_lag_gate_s": QUALITY_BEST_LAG_GATE_S,
            "o3_rmse_gate_mps": O3_RMSE_GATE_MPS,
            "o3_p95_gate_mps": O3_P95_GATE_MPS,
            "o3_best_lag_gate_s": O3_BEST_LAG_GATE_S,
        },
        "cohort": {
            "loaded_origin_count": variants["loaded_origin_count"],
            "common_origin_count": common,
            "missing_ground_truth_pose_count": variants["missing_ground_truth_pose_count"],
            "ideal_projection_failure_count": variants["ideal_projection_failure_count"],
        },
        "variant_semantics": {
            "B0": "real corners + recorded PX4 mapped-time camera pose",
            "O1": "real corners + GT UAV/camera pose",
            "O2": "ideal GT-consistent corners + recorded PX4 mapped-time camera pose",
            "O3": "ideal GT-consistent corners + GT UAV/camera pose",
        },
        "scores": scores,
        "b0_reproduction_pass": reproduction_pass,
        "o3_numerical_sanity_pass": sanity,
        "rmse_ratio_to_B0": {"O1": ratio("O1"), "O2": ratio("O2"), "O3": ratio("O3")},
        "rigid_held_out_accessed": False,
        "ground_truth_usage": "offline oracle decomposition only; no production candidate promotion",
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["o3_numerical_sanity_pass"] and result["b0_reproduction_pass"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
