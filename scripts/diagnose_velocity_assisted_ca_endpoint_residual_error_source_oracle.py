#!/usr/bin/env python3
"""Diagnose residual CA endpoint-velocity error after velocity-assisted camera translation."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    ideal_corner_pixels,
    interpolate_ground_truth_pose,
    load_pose_oracles,
    replace_camera_pose,
)
from diagnose_vehicle_odometry_translational_motion_source_consistency import (
    MappedVelocitySample,
    load_mapped_velocity_support,
)
from evaluate_constant_acceleration_joint_image_space_endpoint_velocity import (
    BEST_LAG_GATE_S,
    COVERAGE_GATE,
    REPROJECTION_P95_GATE_PX,
    VELOCITY_P95_GATE_MPS,
    VELOCITY_RMSE_GATE_MPS,
    ConstantAccelerationCandidate,
    score_joint_ca_source,
    solve_joint_pose_velocity_acceleration,
    source_quality_gates,
    window_has_minimum_evidence,
)
from evaluate_deck_motion_shadow import RigidState, interpolate_truth
from evaluate_joint_image_space_planar_board_pose_twist import (
    CornerFrame,
    collect_causal_corner_window,
    load_corner_frames,
)
from evaluate_raw_image_multiframe_planar_board_twist import (
    load_deck_truth,
    load_static_config,
    numeric_summary,
    quaternion_to_rotation_matrix,
)
from evaluate_vehicle_odometry_velocity_assisted_camera_motion import (
    MOTION_WINDOW_S,
    build_assisted_causal_window,
)

WINDOW_S = 0.15
BASELINE_EXPECTED_RMSE_MPS = 0.1678360101727201
BASELINE_REPRODUCTION_TOLERANCE_MPS = 5.0e-4
TIME_TOLERANCE_S = 1.0e-12

BASELINE_MISMATCH = "VELOCITY_ASSISTED_CA_ENDPOINT_ORACLE_BASELINE_PROVENANCE_MISMATCH"
MODEL_OR_SOLVER_LIMITED = "VELOCITY_ASSISTED_CA_ENDPOINT_ORACLE_MODEL_OR_SOLVER_LIMITED"
CAMERA_ATTITUDE_DOMINANT = "VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT"
IMAGE_CORNER_DOMINANT = "VELOCITY_ASSISTED_CA_ENDPOINT_IMAGE_CORNER_OBSERVATION_DOMINANT"
PNP_INITIALIZATION_DOMINANT = "VELOCITY_ASSISTED_CA_ENDPOINT_PNP_INITIALIZATION_DOMINANT"
MULTIPLE_SINGLE_COMPONENT_RECOVERIES = (
    "VELOCITY_ASSISTED_CA_ENDPOINT_MULTIPLE_SINGLE_COMPONENT_RECOVERIES"
)
MIXED_OR_INTERACTION_LIMITED = "VELOCITY_ASSISTED_CA_ENDPOINT_MIXED_OR_INTERACTION_LIMITED"


@dataclass(frozen=True)
class RuntimeWindow:
    sample_time_s: float
    frames: tuple[CornerFrame, ...]


def clone_frame(
    frame: CornerFrame,
    *,
    camera_position_ned: np.ndarray | None = None,
    rotation_ned_camera: np.ndarray | None = None,
    image_points_px: np.ndarray | None = None,
    init_position_ned: np.ndarray | None = None,
    init_rotation_ned_deck: np.ndarray | None = None,
) -> CornerFrame:
    """Copy one solver frame while replacing only explicitly requested channels."""
    return CornerFrame(
        frame.sample_time_s,
        frame.camera_matrix,
        frame.distortion,
        frame.camera_position_ned
        if camera_position_ned is None
        else np.asarray(camera_position_ned, dtype=np.float64).reshape(3),
        frame.rotation_ned_camera
        if rotation_ned_camera is None
        else np.asarray(rotation_ned_camera, dtype=np.float64).reshape(3, 3),
        frame.object_points_deck,
        frame.image_points_px
        if image_points_px is None
        else np.asarray(image_points_px, dtype=np.float64).reshape(-1, 2),
        frame.init_position_ned
        if init_position_ned is None
        else np.asarray(init_position_ned, dtype=np.float64).reshape(3),
        frame.init_rotation_ned_deck
        if init_rotation_ned_deck is None
        else np.asarray(init_rotation_ned_deck, dtype=np.float64).reshape(3, 3),
    )


def make_attitude_oracle_frame(frame: CornerFrame, gt_rotation_ned_camera: np.ndarray) -> CornerFrame:
    """A1: replace camera rotation only while preserving the B0 camera-relative PnP seed."""
    return replace_camera_pose(frame, frame.camera_position_ned, gt_rotation_ned_camera)


def make_ideal_corner_frame(
    frame: CornerFrame,
    deck_pose: GroundTruthPose,
    physical_camera_position_ned: np.ndarray,
    physical_rotation_ned_camera: np.ndarray,
) -> CornerFrame:
    """I1: replace only measured corner pixels with ideal physical projections."""
    pixels = ideal_corner_pixels(
        frame,
        deck_pose,
        physical_camera_position_ned,
        physical_rotation_ned_camera,
    )
    return clone_frame(frame, image_points_px=pixels)


def make_pose_initialization_oracle_frame(
    frame: CornerFrame, deck_pose: GroundTruthPose
) -> CornerFrame:
    """P1: replace only the per-frame deck-pose initialization."""
    return clone_frame(
        frame,
        init_position_ned=np.asarray(deck_pose.position_ned, dtype=np.float64),
        init_rotation_ned_deck=quaternion_to_rotation_matrix(deck_pose.orientation_wxyz),
    )


def make_full_physical_oracle_frame(
    frame: CornerFrame,
    deck_pose: GroundTruthPose,
    physical_camera_position_ned: np.ndarray,
    physical_rotation_ned_camera: np.ndarray,
) -> CornerFrame:
    """S0: ideal camera pose, ideal corners and GT deck-pose initialization."""
    pixels = ideal_corner_pixels(
        frame,
        deck_pose,
        physical_camera_position_ned,
        physical_rotation_ned_camera,
    )
    return clone_frame(
        frame,
        camera_position_ned=physical_camera_position_ned,
        rotation_ned_camera=physical_rotation_ned_camera,
        image_points_px=pixels,
        init_position_ned=np.asarray(deck_pose.position_ned, dtype=np.float64),
        init_rotation_ned_deck=quaternion_to_rotation_matrix(deck_pose.orientation_wxyz),
    )


def generate_b0_runtime_windows(episode_root: Path) -> dict[str, Any]:
    """Generate the complete runtime-observable B0 window family without Ground Truth input."""
    frame_source = load_corner_frames(episode_root)
    frames: list[CornerFrame] = frame_source["frames"]
    velocity_support = load_mapped_velocity_support(episode_root)
    velocity_samples: list[MappedVelocitySample] = velocity_support["samples"]
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )

    windows: list[RuntimeWindow] = []
    insufficient = 0
    camera_unavailable = 0
    for origin in frames:
        causal = collect_causal_corner_window(frames, origin.sample_time_s, WINDOW_S)
        if not window_has_minimum_evidence(causal):
            insufficient += 1
            continue
        assisted = build_assisted_causal_window(
            causal,
            velocity_samples,
            camera_translation,
            camera_orientation,
        )
        if assisted is None:
            camera_unavailable += 1
            continue
        windows.append(RuntimeWindow(origin.sample_time_s, tuple(assisted)))

    return {
        "episode": str(episode_root),
        "eligible_origin_count": len(frames),
        "runtime_window_count": len(windows),
        "window_insufficient_count": insufficient,
        "camera_trajectory_unavailable_count": camera_unavailable,
        "velocity_provenance": {key: value for key, value in velocity_support.items() if key != "samples"},
        "windows": windows,
    }


def _solve_runtime_window(item: RuntimeWindow) -> ConstantAccelerationCandidate | None:
    return solve_joint_pose_velocity_acceleration(item.frames)


def solve_runtime_windows(
    windows: Sequence[RuntimeWindow],
    max_workers: int | None = None,
) -> tuple[list[ConstantAccelerationCandidate], int]:
    """Solve independent origins in parallel without changing per-origin solver math."""
    if not windows:
        return [], 0
    workers = max_workers
    if workers is None:
        workers = min(16, max(1, os.cpu_count() or 1))
    if workers <= 1 or len(windows) == 1:
        solved = [_solve_runtime_window(item) for item in windows]
    else:
        with ProcessPoolExecutor(max_workers=workers) as executor:
            solved = list(executor.map(_solve_runtime_window, windows, chunksize=4))
    candidates = [candidate for candidate in solved if candidate is not None]
    return candidates, len(solved) - len(candidates)


def baseline_provenance_pass(rmse_mps: float | None) -> bool:
    return bool(
        rmse_mps is not None
        and abs(float(rmse_mps) - BASELINE_EXPECTED_RMSE_MPS)
        <= BASELINE_REPRODUCTION_TOLERANCE_MPS + 1.0e-12
    )


def classify_oracle(
    baseline_pass: bool,
    s0_pass: bool,
    a1_pass: bool,
    i1_pass: bool,
    p1_pass: bool,
) -> str:
    if not baseline_pass:
        return BASELINE_MISMATCH
    if not s0_pass:
        return MODEL_OR_SOLVER_LIMITED
    passed = [a1_pass, i1_pass, p1_pass]
    count = sum(1 for value in passed if value)
    if count == 0:
        return MIXED_OR_INTERACTION_LIMITED
    if count >= 2:
        return MULTIPLE_SINGLE_COMPONENT_RECOVERIES
    if a1_pass:
        return CAMERA_ATTITUDE_DOMINANT
    if i1_pass:
        return IMAGE_CORNER_DOMINANT
    return PNP_INITIALIZATION_DOMINANT


def rmse_ratio(value: float | None, baseline: float | None) -> float | None:
    if value is None or baseline is None or float(baseline) <= 0.0:
        return None
    return float(value) / float(baseline)


def _signed_axis_errors(
    candidates: Sequence[ConstantAccelerationCandidate], truth: Sequence[RigidState]
) -> tuple[list[float], list[float]]:
    north: list[float] = []
    east: list[float] = []
    for candidate in candidates:
        actual = interpolate_truth(truth, candidate.sample_time_s)
        if actual is None:
            continue
        north.append(float(candidate.linear_velocity_ned_mps[0] - actual.linear_velocity[0]))
        east.append(float(candidate.linear_velocity_ned_mps[1] - actual.linear_velocity[1]))
    return north, east


def score_branch(
    candidates: Sequence[ConstantAccelerationCandidate],
    truth: Sequence[RigidState],
    eligible_origin_count: int,
    *,
    window_insufficient_count: int,
    camera_trajectory_unavailable_count: int,
    oracle_support_missing_count: int,
    solver_failure_count: int,
) -> dict[str, Any]:
    score = score_joint_ca_source(candidates, truth, eligible_origin_count)
    north, east = _signed_axis_errors(candidates, truth)
    score["north_endpoint_velocity_signed_error_mps"] = numeric_summary(north)
    score["east_endpoint_velocity_signed_error_mps"] = numeric_summary(east)
    score["window_insufficient_count"] = int(window_insufficient_count)
    score["camera_trajectory_unavailable_count"] = int(camera_trajectory_unavailable_count)
    score["oracle_support_missing_count"] = int(oracle_support_missing_count)
    score["solver_failure_count"] = int(solver_failure_count)
    return score


def build_oracle_variants(
    runtime_windows: Sequence[RuntimeWindow],
    deck_gt: Sequence[GroundTruthPose],
    uav_gt: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    variants: dict[str, list[RuntimeWindow]] = {name: [] for name in ("B0", "A1", "I1", "P1", "S0")}
    missing_support_origins = 0
    missing_support_frames = 0
    ideal_projection_failures = 0

    for item in runtime_windows:
        b0_frames: list[CornerFrame] = []
        a1_frames: list[CornerFrame] = []
        i1_frames: list[CornerFrame] = []
        p1_frames: list[CornerFrame] = []
        s0_frames: list[CornerFrame] = []
        origin_valid = True
        for frame in item.frames:
            deck_pose = interpolate_ground_truth_pose(deck_gt, frame.sample_time_s)
            uav_pose = interpolate_ground_truth_pose(uav_gt, frame.sample_time_s)
            if deck_pose is None or uav_pose is None:
                missing_support_frames += 1
                origin_valid = False
                break
            gt_camera_position, gt_rotation_ned_camera = ground_truth_camera_pose(
                uav_pose,
                camera_translation_frd_m,
                camera_orientation_wxyz,
            )
            try:
                a1 = make_attitude_oracle_frame(frame, gt_rotation_ned_camera)
                i1 = make_ideal_corner_frame(
                    frame,
                    deck_pose,
                    gt_camera_position,
                    gt_rotation_ned_camera,
                )
                p1 = make_pose_initialization_oracle_frame(frame, deck_pose)
                s0 = make_full_physical_oracle_frame(
                    frame,
                    deck_pose,
                    gt_camera_position,
                    gt_rotation_ned_camera,
                )
            except (cv2.error, ValueError):
                ideal_projection_failures += 1
                origin_valid = False
                break
            b0_frames.append(frame)
            a1_frames.append(a1)
            i1_frames.append(i1)
            p1_frames.append(p1)
            s0_frames.append(s0)

        if not origin_valid:
            missing_support_origins += 1
            continue
        for name, frames in (
            ("B0", b0_frames),
            ("A1", a1_frames),
            ("I1", i1_frames),
            ("P1", p1_frames),
            ("S0", s0_frames),
        ):
            variants[name].append(RuntimeWindow(item.sample_time_s, tuple(frames)))

    return {
        **variants,
        "common_origin_count": len(variants["B0"]),
        "oracle_support_missing_origin_count": missing_support_origins,
        "oracle_support_missing_frame_count": missing_support_frames,
        "ideal_projection_failure_count": ideal_projection_failures,
    }


def evaluate(episode_root: Path) -> dict[str, Any]:
    # Runtime B0 is fully generated and solved before any Ground Truth is loaded.
    runtime = generate_b0_runtime_windows(episode_root)
    full_b0_candidates, full_b0_solver_failures = solve_runtime_windows(runtime["windows"])

    deck_truth = load_deck_truth(episode_root)
    full_b0_score = score_branch(
        full_b0_candidates,
        deck_truth,
        int(runtime["eligible_origin_count"]),
        window_insufficient_count=int(runtime["window_insufficient_count"]),
        camera_trajectory_unavailable_count=int(runtime["camera_trajectory_unavailable_count"]),
        oracle_support_missing_count=0,
        solver_failure_count=full_b0_solver_failures,
    )
    reproduction = baseline_provenance_pass(full_b0_score["horizontal_endpoint_velocity_rmse_mps"])

    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "motion_history_s": MOTION_WINDOW_S,
            "ca_window_s": WINDOW_S,
            "baseline_expected_rmse_mps": BASELINE_EXPECTED_RMSE_MPS,
            "baseline_reproduction_tolerance_mps": BASELINE_REPRODUCTION_TOLERANCE_MPS,
            "coverage_gate": COVERAGE_GATE,
            "velocity_rmse_gate_mps": VELOCITY_RMSE_GATE_MPS,
            "velocity_p95_gate_mps": VELOCITY_P95_GATE_MPS,
            "best_lag_gate_s": BEST_LAG_GATE_S,
            "reprojection_p95_gate_px": REPROJECTION_P95_GATE_PX,
        },
        "runtime_b0_source": {key: value for key, value in runtime.items() if key != "windows"},
        "full_b0_score": full_b0_score,
        "b0_provenance_reproduction_pass": reproduction,
        "ground_truth_usage": (
            "B0 runtime candidates are generated first without Ground Truth; GT is then used only "
            "for offline scoring and frozen oracle replacement branches"
        ),
        "rigid_held_out_accessed": False,
        "common_cohort": None,
        "scores": None,
        "rmse_ratio_to_common_b0": None,
    }
    if not reproduction:
        result["conclusion"] = BASELINE_MISMATCH
        return result

    # Oracle support is loaded only after complete B0 candidate generation and provenance scoring.
    deck_pose_gt, uav_pose_gt = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    variants = build_oracle_variants(
        runtime["windows"],
        deck_pose_gt,
        uav_pose_gt,
        camera_translation,
        camera_orientation,
    )
    common_count = int(variants["common_origin_count"])
    support_missing = int(variants["oracle_support_missing_origin_count"])
    scores: dict[str, dict[str, Any]] = {}
    common_times = {item.sample_time_s for item in variants["B0"]}
    common_b0_candidates = [
        candidate for candidate in full_b0_candidates if candidate.sample_time_s in common_times
    ]
    common_b0_failures = common_count - len(common_b0_candidates)
    scores["B0"] = score_branch(
        common_b0_candidates,
        deck_truth,
        common_count,
        window_insufficient_count=0,
        camera_trajectory_unavailable_count=0,
        oracle_support_missing_count=support_missing,
        solver_failure_count=common_b0_failures,
    )
    for name in ("A1", "I1", "P1", "S0"):
        candidates, failures = solve_runtime_windows(variants[name])
        scores[name] = score_branch(
            candidates,
            deck_truth,
            common_count,
            window_insufficient_count=0,
            camera_trajectory_unavailable_count=0,
            oracle_support_missing_count=support_missing,
            solver_failure_count=failures,
        )

    common_b0_rmse = scores["B0"]["horizontal_endpoint_velocity_rmse_mps"]
    ratios = {
        name: rmse_ratio(scores[name]["horizontal_endpoint_velocity_rmse_mps"], common_b0_rmse)
        for name in ("A1", "I1", "P1", "S0")
    }
    conclusion = classify_oracle(
        reproduction,
        bool(scores["S0"]["passed"]),
        bool(scores["A1"]["passed"]),
        bool(scores["I1"]["passed"]),
        bool(scores["P1"]["passed"]),
    )
    result["common_cohort"] = {
        "runtime_window_count": int(runtime["runtime_window_count"]),
        "common_origin_count": common_count,
        "oracle_support_missing_origin_count": support_missing,
        "oracle_support_missing_frame_count": int(variants["oracle_support_missing_frame_count"]),
        "ideal_projection_failure_count": int(variants["ideal_projection_failure_count"]),
    }
    result["variant_semantics"] = {
        "B0": "velocity-assisted translation + production camera attitude + raw corners + production camera-relative PnP initialization",
        "A1": "B0 camera position/raw corners/init with physical GT camera attitude/history only",
        "I1": "B0 solver camera pose/init with ideal GT-consistent corner pixels only",
        "P1": "B0 camera pose/raw corners with physical GT deck-pose initialization only",
        "S0": "physical GT camera pose + ideal GT corners + physical GT deck-pose initialization",
    }
    result["scores"] = scores
    result["rmse_ratio_to_common_b0"] = ratios
    result["conclusion"] = conclusion
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] == BASELINE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
