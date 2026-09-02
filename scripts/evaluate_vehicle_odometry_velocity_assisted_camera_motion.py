#!/usr/bin/env python3
"""Qualify velocity-assisted historical camera translation for raw-image deck motion."""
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
    replace_camera_pose,
)
from diagnose_vehicle_odometry_translational_motion_source_consistency import (
    MappedVelocitySample,
    integrate_piecewise_linear_velocity,
    interpolate_velocity,
    load_mapped_velocity_support,
)
from evaluate_constant_acceleration_joint_image_space_endpoint_velocity import (
    WINDOWS_S,
    score_joint_ca_source,
    select_design_candidate,
    solve_joint_pose_velocity_acceleration,
    source_quality_gates,
    window_has_minimum_evidence,
)
from evaluate_joint_image_space_planar_board_pose_twist import (
    CornerFrame,
    collect_causal_corner_window,
    compose_camera_pose,
    load_corner_frames,
)
from evaluate_raw_image_multiframe_planar_board_twist import (
    OdomSample,
    interpolate_vehicle_odometry,
    load_deck_truth,
    load_runtime_support,
    load_static_config,
    numeric_summary,
    quaternion_to_rotation_matrix,
)

MOTION_WINDOW_S = 0.20
MOTION_COVERAGE_GATE = 0.99
MOTION_RMSE_GATE_MPS = 0.10
MOTION_P95_GATE_MPS = 0.20
MOTION_RATIO_GATE = 0.75
PRODUCTION_REFERENCE_RMSE_MPS = 0.11596116988765744
PRODUCTION_REPRODUCTION_TOLERANCE_MPS = 5.0e-4
TIME_TOLERANCE_S = 1.0e-12

DESIGN_MOTION_FAILED = "VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_NOT_SUPPORTED"
DESIGN_MOTION_CA_FAILED = (
    "VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED"
)
HELDOUT_MOTION_FAILED = "VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_HELDOUT_NOT_SUPPORTED"
HELDOUT_CA_FAILED = "VELOCITY_ASSISTED_CAMERA_MOTION_CA_ENDPOINT_VELOCITY_HELDOUT_NOT_SUPPORTED"
SUPPORTED = (
    "VELOCITY_ASSISTED_CAMERA_MOTION_CA_ENDPOINT_VELOCITY_"
    "SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION"
)

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class MotionCandidate:
    sample_time_s: float
    production_displacement_ned: Vector3
    assisted_displacement_ned: Vector3
    camera_rotation_previous: np.ndarray
    camera_rotation_current: np.ndarray


def _finite_vector(values: Sequence[float]) -> bool:
    return len(values) == 3 and all(math.isfinite(float(value)) for value in values)


def integrate_velocity_interval(
    samples: Sequence[MappedVelocitySample], start_s: float, end_s: float
) -> Vector3 | None:
    """Reuse the frozen V0 piecewise-linear integral, with an exact endpoint identity case."""
    if not samples or end_s < start_s:
        return None
    if abs(end_s - start_s) <= TIME_TOLERANCE_S:
        return (0.0, 0.0, 0.0) if interpolate_velocity(samples, end_s) is not None else None
    return integrate_piecewise_linear_velocity(samples, start_s, end_s)


def body_pose_from_frame(
    frame: CornerFrame,
    camera_translation_frd_m: Sequence[float],
    rotation_body_camera: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    rotation_ned_body = frame.rotation_ned_camera @ rotation_body_camera.T
    body_position = frame.camera_position_ned - rotation_ned_body @ np.asarray(
        camera_translation_frd_m, dtype=np.float64
    )
    return body_position, rotation_ned_body


def reconstruct_assisted_camera_pose(
    historical_frame: CornerFrame,
    current_frame: CornerFrame,
    velocity_samples: Sequence[MappedVelocitySample],
    camera_translation_frd_m: Sequence[float],
    rotation_body_camera: np.ndarray,
) -> tuple[np.ndarray, np.ndarray] | None:
    if historical_frame.sample_time_s > current_frame.sample_time_s + TIME_TOLERANCE_S:
        return None
    current_body_position, _current_body_rotation = body_pose_from_frame(
        current_frame, camera_translation_frd_m, rotation_body_camera
    )
    _historical_body_position, historical_body_rotation = body_pose_from_frame(
        historical_frame, camera_translation_frd_m, rotation_body_camera
    )
    displacement = integrate_velocity_interval(
        velocity_samples, historical_frame.sample_time_s, current_frame.sample_time_s
    )
    if displacement is None:
        return None
    assisted_body_position = current_body_position - np.asarray(displacement, dtype=np.float64)
    assisted_camera_position = assisted_body_position + historical_body_rotation @ np.asarray(
        camera_translation_frd_m, dtype=np.float64
    )
    if not np.all(np.isfinite(assisted_camera_position)):
        return None
    return assisted_camera_position, historical_frame.rotation_ned_camera


def build_assisted_causal_window(
    frames: Sequence[CornerFrame],
    velocity_samples: Sequence[MappedVelocitySample],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> list[CornerFrame] | None:
    if not frames:
        return None
    current = frames[-1]
    rotation_body_camera = quaternion_to_rotation_matrix(camera_orientation_wxyz)
    result: list[CornerFrame] = []
    for frame in frames:
        camera_pose = reconstruct_assisted_camera_pose(
            frame,
            current,
            velocity_samples,
            camera_translation_frd_m,
            rotation_body_camera,
        )
        if camera_pose is None:
            return None
        result.append(replace_camera_pose(frame, camera_pose[0], camera_pose[1]))
    return result


def generate_motion_candidates(episode_root: Path) -> dict[str, Any]:
    frame_source = load_corner_frames(episode_root)
    frames: list[CornerFrame] = frame_source["frames"]
    image_times = [frame.sample_time_s for frame in frames]
    _camera_info, odometry, runtime_counts = load_runtime_support(episode_root)
    velocity_support = load_mapped_velocity_support(episode_root)
    velocity_samples: list[MappedVelocitySample] = velocity_support["samples"]
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )

    candidates: list[MotionCandidate] = []
    unavailable_count = 0
    nonfinite_count = 0
    for time_s in image_times:
        previous_time = time_s - MOTION_WINDOW_S
        current_odom = interpolate_vehicle_odometry(odometry, time_s)
        previous_odom = interpolate_vehicle_odometry(odometry, previous_time)
        if current_odom is None or previous_odom is None:
            unavailable_count += 1
            continue
        production_current_position, production_current_rotation = compose_camera_pose(
            current_odom, camera_translation, camera_orientation
        )
        production_previous_position, production_previous_rotation = compose_camera_pose(
            previous_odom, camera_translation, camera_orientation
        )
        displacement = integrate_velocity_interval(velocity_samples, previous_time, time_s)
        if displacement is None:
            unavailable_count += 1
            continue
        assisted_previous_odom = OdomSample(
            previous_time,
            tuple(
                current_odom.position_ned[axis] - displacement[axis] for axis in range(3)
            ),  # type: ignore[arg-type]
            previous_odom.orientation_wxyz,
        )
        assisted_previous_position, _assisted_previous_rotation = compose_camera_pose(
            assisted_previous_odom, camera_translation, camera_orientation
        )
        production_displacement = production_current_position - production_previous_position
        assisted_displacement = production_current_position - assisted_previous_position
        values = (*production_displacement, *assisted_displacement)
        if not all(math.isfinite(float(value)) for value in values):
            nonfinite_count += 1
            continue
        candidates.append(
            MotionCandidate(
                time_s,
                tuple(float(value) for value in production_displacement),  # type: ignore[arg-type]
                tuple(float(value) for value in assisted_displacement),  # type: ignore[arg-type]
                production_previous_rotation,
                production_current_rotation,
            )
        )
    return {
        "episode": str(episode_root),
        "eligible_origin_count": len(image_times),
        "candidate_count": len(candidates),
        "unavailable_count": unavailable_count,
        "nonfinite_count": nonfinite_count,
        "candidates": candidates,
        "runtime_support_topic_counts": runtime_counts,
        "velocity_provenance": {key: value for key, value in velocity_support.items() if key != "samples"},
    }


def _rotation_increment_error(
    recorded_previous: np.ndarray,
    recorded_current: np.ndarray,
    truth_previous: np.ndarray,
    truth_current: np.ndarray,
) -> float:
    recorded_increment = recorded_previous.T @ recorded_current
    truth_increment = truth_previous.T @ truth_current
    delta = recorded_increment.T @ truth_increment
    cosine = min(1.0, max(-1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.acos(cosine)


def score_motion_candidates(
    source: dict[str, Any],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    production_errors: list[float] = []
    assisted_errors: list[float] = []
    rotation_errors: list[float] = []
    gt_missing_count = 0
    for candidate in source["candidates"]:
        current_truth = interpolate_ground_truth_pose(uav_truth, candidate.sample_time_s)
        previous_truth = interpolate_ground_truth_pose(
            uav_truth, candidate.sample_time_s - MOTION_WINDOW_S
        )
        if current_truth is None or previous_truth is None:
            gt_missing_count += 1
            continue
        current_gt_position, current_gt_rotation = ground_truth_camera_pose(
            current_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        previous_gt_position, previous_gt_rotation = ground_truth_camera_pose(
            previous_truth, camera_translation_frd_m, camera_orientation_wxyz
        )
        gt_displacement = current_gt_position - previous_gt_position
        production_errors.append(
            math.hypot(
                candidate.production_displacement_ned[0] - gt_displacement[0],
                candidate.production_displacement_ned[1] - gt_displacement[1],
            )
            / MOTION_WINDOW_S
        )
        assisted_errors.append(
            math.hypot(
                candidate.assisted_displacement_ned[0] - gt_displacement[0],
                candidate.assisted_displacement_ned[1] - gt_displacement[1],
            )
            / MOTION_WINDOW_S
        )
        rotation_errors.append(
            _rotation_increment_error(
                candidate.camera_rotation_previous,
                candidate.camera_rotation_current,
                previous_gt_rotation,
                current_gt_rotation,
            )
        )
    production = numeric_summary(production_errors)
    assisted = numeric_summary(assisted_errors)
    production_rmse = production["rmse"]
    assisted_rmse = assisted["rmse"]
    ratio = (
        float(assisted_rmse) / float(production_rmse)
        if production_rmse is not None and float(production_rmse) > 0.0 and assisted_rmse is not None
        else None
    )
    coverage = source["candidate_count"] / source["eligible_origin_count"] if source["eligible_origin_count"] else 0.0
    return {
        "eligible_origin_count": source["eligible_origin_count"],
        "candidate_count": source["candidate_count"],
        "coverage": coverage,
        "unavailable_count": source["unavailable_count"],
        "nonfinite_count": source["nonfinite_count"],
        "gt_missing_count": gt_missing_count,
        "production_horizontal_motion_equivalent_error_mps": production,
        "assisted_horizontal_motion_equivalent_error_mps": assisted,
        "production_rmse_mps": production_rmse,
        "assisted_rmse_mps": assisted_rmse,
        "assisted_p95_mps": assisted["p95"],
        "assisted_to_production_rmse_ratio": ratio,
        "relative_rotation_increment_error_rad": numeric_summary(rotation_errors),
    }


def motion_layer_gates(score: dict[str, Any], require_design_reproduction: bool) -> dict[str, bool]:
    production_rmse = score["production_rmse_mps"]
    assisted_rmse = score["assisted_rmse_mps"]
    assisted_p95 = score["assisted_p95_mps"]
    ratio = score["assisted_to_production_rmse_ratio"]
    gates = {
        "coverage": float(score["coverage"]) >= MOTION_COVERAGE_GATE - 1.0e-12,
        "nonfinite": int(score["nonfinite_count"]) == 0,
        "assisted_rmse": assisted_rmse is not None and float(assisted_rmse) <= MOTION_RMSE_GATE_MPS + 1.0e-12,
        "assisted_p95": assisted_p95 is not None and float(assisted_p95) <= MOTION_P95_GATE_MPS + 1.0e-12,
        "material_ratio": ratio is not None and float(ratio) <= MOTION_RATIO_GATE + 1.0e-12,
    }
    if require_design_reproduction:
        gates["production_reproduction"] = bool(
            production_rmse is not None
            and abs(float(production_rmse) - PRODUCTION_REFERENCE_RMSE_MPS)
            <= PRODUCTION_REPRODUCTION_TOLERANCE_MPS + 1.0e-12
        )
    return gates


def generate_assisted_ca_source(
    episode_root: Path, windows_s: Sequence[float]
) -> dict[str, Any]:
    frame_source = load_corner_frames(episode_root)
    frames: list[CornerFrame] = frame_source["frames"]
    velocity_support = load_mapped_velocity_support(episode_root)
    velocity_samples: list[MappedVelocitySample] = velocity_support["samples"]
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    candidates: dict[float, list[Any]] = {window: [] for window in windows_s}
    insufficient: dict[float, int] = {window: 0 for window in windows_s}
    camera_unavailable: dict[float, int] = {window: 0 for window in windows_s}
    solver_failures: dict[float, int] = {window: 0 for window in windows_s}
    for origin in frames:
        for window in windows_s:
            causal = collect_causal_corner_window(frames, origin.sample_time_s, window)
            if not window_has_minimum_evidence(causal):
                insufficient[window] += 1
                continue
            assisted = build_assisted_causal_window(
                causal, velocity_samples, camera_translation, camera_orientation
            )
            if assisted is None:
                camera_unavailable[window] += 1
                continue
            candidate = solve_joint_pose_velocity_acceleration(assisted)
            if candidate is None:
                solver_failures[window] += 1
                continue
            candidates[window].append(candidate)
    return {
        "episode": str(episode_root),
        "eligible_origin_count": len(frames),
        "candidates": candidates,
        "window_insufficient_count": insufficient,
        "camera_trajectory_unavailable_count": camera_unavailable,
        "solver_failure_count": solver_failures,
        "velocity_provenance": {key: value for key, value in velocity_support.items() if key != "samples"},
    }


def _serializable_source(source: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in source.items() if key not in ("candidates",)}


def evaluate(design_root: Path, held_out_root: Path) -> dict[str, Any]:
    # Design motion source is generated before any GT scoring.
    design_motion_source = generate_motion_candidates(design_root)
    _deck_gt, design_uav_truth = load_pose_oracles(design_root)
    _cal, _rmse, camera_translation, camera_orientation, _dict = load_static_config(design_root)
    design_motion_score = score_motion_candidates(
        design_motion_source, design_uav_truth, camera_translation, camera_orientation
    )
    design_motion_gates = motion_layer_gates(design_motion_score, require_design_reproduction=True)
    design_motion_score["gates"] = design_motion_gates
    design_motion_score["passed"] = all(design_motion_gates.values())

    result: dict[str, Any] = {
        "schema_version": 1,
        "frozen_parameters": {
            "motion_window_s": MOTION_WINDOW_S,
            "motion_coverage_gate": MOTION_COVERAGE_GATE,
            "motion_rmse_gate_mps": MOTION_RMSE_GATE_MPS,
            "motion_p95_gate_mps": MOTION_P95_GATE_MPS,
            "motion_ratio_gate": MOTION_RATIO_GATE,
            "production_reference_rmse_mps": PRODUCTION_REFERENCE_RMSE_MPS,
            "production_reproduction_tolerance_mps": PRODUCTION_REPRODUCTION_TOLERANCE_MPS,
            "ca_windows_s": WINDOWS_S,
        },
        "ground_truth_usage": "offline scoring only; assisted camera and CA candidate generation have no Ground Truth input",
        "design": {
            "motion_source": _serializable_source(design_motion_source),
            "motion_score": design_motion_score,
            "ca_source": None,
            "ca_scores": None,
            "selected_window_s": None,
        },
        "held_out": None,
        "held_out_accessed": False,
    }
    if not design_motion_score["passed"]:
        result["conclusion"] = DESIGN_MOTION_FAILED
        return result

    # Only after design motion passes, generate the frozen design CA family.
    design_ca_source = generate_assisted_ca_source(design_root, WINDOWS_S)
    design_deck_truth = load_deck_truth(design_root)
    design_ca_scores = {
        window: score_joint_ca_source(
            design_ca_source["candidates"][window],
            design_deck_truth,
            design_ca_source["eligible_origin_count"],
        )
        for window in WINDOWS_S
    }
    selected = select_design_candidate(design_ca_scores)
    result["design"]["ca_source"] = _serializable_source(design_ca_source)
    result["design"]["ca_scores"] = {
        format(window, ".2f"): design_ca_scores[window] for window in WINDOWS_S
    }
    result["design"]["selected_window_s"] = selected
    if selected is None:
        result["conclusion"] = DESIGN_MOTION_CA_FAILED
        return result

    # Held-out access is authorized only after the selected W is frozen above.
    held_motion_source = generate_motion_candidates(held_out_root)
    _held_deck_gt, held_uav_truth = load_pose_oracles(held_out_root)
    _hcal, _hrmse, held_camera_translation, held_camera_orientation, _hdict = load_static_config(
        held_out_root
    )
    held_motion_score = score_motion_candidates(
        held_motion_source,
        held_uav_truth,
        held_camera_translation,
        held_camera_orientation,
    )
    held_motion_gates = motion_layer_gates(held_motion_score, require_design_reproduction=False)
    held_motion_score["gates"] = held_motion_gates
    held_motion_score["passed"] = all(held_motion_gates.values())
    result["held_out_accessed"] = True
    result["held_out"] = {
        "motion_source": _serializable_source(held_motion_source),
        "motion_score": held_motion_score,
        "selected_window_s": selected,
        "ca_source": None,
        "ca_score": None,
    }
    if not held_motion_score["passed"]:
        result["conclusion"] = HELDOUT_MOTION_FAILED
        return result

    held_ca_source = generate_assisted_ca_source(held_out_root, (selected,))
    held_deck_truth = load_deck_truth(held_out_root)
    held_ca_score = score_joint_ca_source(
        held_ca_source["candidates"][selected],
        held_deck_truth,
        held_ca_source["eligible_origin_count"],
    )
    result["held_out"]["ca_source"] = _serializable_source(held_ca_source)
    result["held_out"]["ca_score"] = held_ca_score
    result["conclusion"] = SUPPORTED if held_ca_score["passed"] else HELDOUT_CA_FAILED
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
