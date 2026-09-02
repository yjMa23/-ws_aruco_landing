#!/usr/bin/env python3
"""Decompose velocity-assisted CA camera-attitude error into current-anchor/history components."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    camera_relative_init,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
    replace_camera_pose,
)
from diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle import (
    BASELINE_EXPECTED_RMSE_MPS,
    BASELINE_REPRODUCTION_TOLERANCE_MPS,
    RuntimeWindow,
    baseline_provenance_pass,
    generate_b0_runtime_windows,
    score_branch,
    solve_runtime_windows,
)
from evaluate_raw_image_multiframe_planar_board_twist import load_deck_truth, load_static_config

WINDOW_S = 0.15
A1_EXPECTED_RMSE_MPS = 0.08669969093019887
A1_EXPECTED_P95_MPS = 0.147286425730337
A1_REPRODUCTION_TOLERANCE_MPS = 5.0e-4
ROTATION_INVARIANT_TOLERANCE_RAD = 1.0e-7

BASELINE_MISMATCH = "VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_BASELINE_PROVENANCE_MISMATCH"
CONSTRUCTION_MISMATCH = "VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_CONSTRUCTION_MISMATCH"
POSITIVE_CONTROL_MISMATCH = "VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_POSITIVE_CONTROL_MISMATCH"
HISTORY_DOMINANT = "VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT"
CURRENT_ANCHOR_DOMINANT = "VELOCITY_ASSISTED_CA_CURRENT_ATTITUDE_ANCHOR_DOMINANT"
BOTH_RECOVER = "VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_AND_HISTORY_BOTH_SINGLE_COMPONENT_RECOVERIES"
INTERACTION_REQUIRED = "VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_INTERACTION_REQUIRED"


def rotation_geodesic_error(first: np.ndarray, second: np.ndarray) -> float:
    delta = np.asarray(first, dtype=np.float64).reshape(3, 3).T @ np.asarray(
        second, dtype=np.float64
    ).reshape(3, 3)
    cosine = min(1.0, max(-1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.acos(cosine)


def make_h1_history_relative_oracle_window(
    item: RuntimeWindow,
    gt_rotations_ned_camera: Sequence[np.ndarray],
) -> RuntimeWindow:
    if len(item.frames) != len(gt_rotations_ned_camera) or not item.frames:
        raise ValueError("H1 frame/GT rotation count mismatch")
    production_current = item.frames[-1].rotation_ned_camera
    gt_current = np.asarray(gt_rotations_ned_camera[-1], dtype=np.float64).reshape(3, 3)
    frames = []
    for frame, gt_rotation in zip(item.frames, gt_rotations_ned_camera):
        rotation = production_current @ gt_current.T @ np.asarray(gt_rotation, dtype=np.float64).reshape(3, 3)
        frames.append(replace_camera_pose(frame, frame.camera_position_ned, rotation))
    return RuntimeWindow(item.sample_time_s, tuple(frames))


def make_c1_current_anchor_oracle_window(
    item: RuntimeWindow,
    gt_rotations_ned_camera: Sequence[np.ndarray],
) -> RuntimeWindow:
    if len(item.frames) != len(gt_rotations_ned_camera) or not item.frames:
        raise ValueError("C1 frame/GT rotation count mismatch")
    production_current = item.frames[-1].rotation_ned_camera
    gt_current = np.asarray(gt_rotations_ned_camera[-1], dtype=np.float64).reshape(3, 3)
    correction = gt_current @ production_current.T
    frames = [
        replace_camera_pose(
            frame,
            frame.camera_position_ned,
            correction @ frame.rotation_ned_camera,
        )
        for frame in item.frames
    ]
    return RuntimeWindow(item.sample_time_s, tuple(frames))


def make_a1_full_attitude_oracle_window(
    item: RuntimeWindow,
    gt_rotations_ned_camera: Sequence[np.ndarray],
) -> RuntimeWindow:
    if len(item.frames) != len(gt_rotations_ned_camera) or not item.frames:
        raise ValueError("A1 frame/GT rotation count mismatch")
    frames = [
        replace_camera_pose(frame, frame.camera_position_ned, gt_rotation)
        for frame, gt_rotation in zip(item.frames, gt_rotations_ned_camera)
    ]
    return RuntimeWindow(item.sample_time_s, tuple(frames))


def _relative_rotation(previous: np.ndarray, current: np.ndarray) -> np.ndarray:
    return np.asarray(previous, dtype=np.float64).reshape(3, 3).T @ np.asarray(
        current, dtype=np.float64
    ).reshape(3, 3)


def _relative_init_errors(reference, changed) -> tuple[float, float]:
    reference_position, reference_rotation = camera_relative_init(reference)
    changed_position, changed_rotation = camera_relative_init(changed)
    position_error = float(np.linalg.norm(reference_position - changed_position))
    rotation_error = rotation_geodesic_error(reference_rotation, changed_rotation)
    return position_error, rotation_error


def build_oracle_variants(
    runtime_windows: Sequence[RuntimeWindow],
    uav_truth: Sequence[GroundTruthPose],
    camera_translation_frd_m: Sequence[float],
    camera_orientation_wxyz: Sequence[float],
) -> dict[str, Any]:
    variants: dict[str, list[RuntimeWindow]] = {name: [] for name in ("B0", "H1", "C1", "A1")}
    gt_rotations_by_origin: list[tuple[np.ndarray, ...]] = []
    missing_origin_count = 0
    missing_frame_count = 0

    for item in runtime_windows:
        gt_rotations: list[np.ndarray] = []
        valid = True
        for frame in item.frames:
            uav_pose = interpolate_ground_truth_pose(uav_truth, frame.sample_time_s)
            if uav_pose is None:
                missing_frame_count += 1
                valid = False
                break
            _position, rotation = ground_truth_camera_pose(
                uav_pose,
                camera_translation_frd_m,
                camera_orientation_wxyz,
            )
            gt_rotations.append(rotation)
        if not valid:
            missing_origin_count += 1
            continue
        h1 = make_h1_history_relative_oracle_window(item, gt_rotations)
        c1 = make_c1_current_anchor_oracle_window(item, gt_rotations)
        a1 = make_a1_full_attitude_oracle_window(item, gt_rotations)
        variants["B0"].append(item)
        variants["H1"].append(h1)
        variants["C1"].append(c1)
        variants["A1"].append(a1)
        gt_rotations_by_origin.append(tuple(gt_rotations))

    return {
        **variants,
        "gt_rotations_by_origin": gt_rotations_by_origin,
        "common_origin_count": len(variants["B0"]),
        "gt_support_missing_origin_count": missing_origin_count,
        "gt_support_missing_frame_count": missing_frame_count,
    }


def branch_invariant_score(variants: dict[str, Any]) -> dict[str, Any]:
    max_h1_anchor = 0.0
    max_h1_relative = 0.0
    max_c1_anchor = 0.0
    max_c1_relative = 0.0
    max_a1_gt = 0.0
    camera_position_mutation_count = 0
    raw_pixel_mutation_count = 0
    relative_init_mutation_count = 0
    max_relative_init_position_error_m = 0.0
    max_relative_init_rotation_error_rad = 0.0

    for origin_index, b0 in enumerate(variants["B0"]):
        h1 = variants["H1"][origin_index]
        c1 = variants["C1"][origin_index]
        a1 = variants["A1"][origin_index]
        gt_rotations = variants["gt_rotations_by_origin"][origin_index]
        max_h1_anchor = max(
            max_h1_anchor,
            rotation_geodesic_error(h1.frames[-1].rotation_ned_camera, b0.frames[-1].rotation_ned_camera),
        )
        max_c1_anchor = max(
            max_c1_anchor,
            rotation_geodesic_error(c1.frames[-1].rotation_ned_camera, gt_rotations[-1]),
        )
        for frame_index, b0_frame in enumerate(b0.frames):
            h1_frame = h1.frames[frame_index]
            c1_frame = c1.frames[frame_index]
            a1_frame = a1.frames[frame_index]
            gt_rotation = gt_rotations[frame_index]
            max_h1_relative = max(
                max_h1_relative,
                rotation_geodesic_error(
                    _relative_rotation(h1_frame.rotation_ned_camera, h1.frames[-1].rotation_ned_camera),
                    _relative_rotation(gt_rotation, gt_rotations[-1]),
                ),
            )
            max_c1_relative = max(
                max_c1_relative,
                rotation_geodesic_error(
                    _relative_rotation(c1_frame.rotation_ned_camera, c1.frames[-1].rotation_ned_camera),
                    _relative_rotation(b0_frame.rotation_ned_camera, b0.frames[-1].rotation_ned_camera),
                ),
            )
            max_a1_gt = max(
                max_a1_gt,
                rotation_geodesic_error(a1_frame.rotation_ned_camera, gt_rotation),
            )
            for changed in (h1_frame, c1_frame, a1_frame):
                if not np.array_equal(changed.camera_position_ned, b0_frame.camera_position_ned):
                    camera_position_mutation_count += 1
                if not np.array_equal(changed.image_points_px, b0_frame.image_points_px):
                    raw_pixel_mutation_count += 1
                position_error, rotation_error = _relative_init_errors(b0_frame, changed)
                max_relative_init_position_error_m = max(max_relative_init_position_error_m, position_error)
                max_relative_init_rotation_error_rad = max(max_relative_init_rotation_error_rad, rotation_error)
                if position_error > 1.0e-12 or rotation_error > ROTATION_INVARIANT_TOLERANCE_RAD:
                    relative_init_mutation_count += 1

    gates = {
        "common_origin_count": int(variants["common_origin_count"]) == 980,
        "gt_support": int(variants["gt_support_missing_origin_count"]) == 0
        and int(variants["gt_support_missing_frame_count"]) == 0,
        "h1_current_anchor": max_h1_anchor <= ROTATION_INVARIANT_TOLERANCE_RAD,
        "h1_relative_history": max_h1_relative <= ROTATION_INVARIANT_TOLERANCE_RAD,
        "c1_current_anchor": max_c1_anchor <= ROTATION_INVARIANT_TOLERANCE_RAD,
        "c1_relative_history": max_c1_relative <= ROTATION_INVARIANT_TOLERANCE_RAD,
        "a1_gt_attitude": max_a1_gt <= ROTATION_INVARIANT_TOLERANCE_RAD,
        "camera_position_unchanged": camera_position_mutation_count == 0,
        "raw_pixels_unchanged": raw_pixel_mutation_count == 0,
        "camera_relative_init_unchanged": relative_init_mutation_count == 0,
    }
    return {
        "h1_current_anchor_max_error_rad": max_h1_anchor,
        "h1_gt_relative_history_max_error_rad": max_h1_relative,
        "c1_gt_current_anchor_max_error_rad": max_c1_anchor,
        "c1_production_relative_history_max_error_rad": max_c1_relative,
        "a1_gt_attitude_max_error_rad": max_a1_gt,
        "camera_position_mutation_count": camera_position_mutation_count,
        "raw_pixel_mutation_count": raw_pixel_mutation_count,
        "camera_relative_init_mutation_count": relative_init_mutation_count,
        "camera_relative_init_max_position_error_m": max_relative_init_position_error_m,
        "camera_relative_init_max_rotation_error_rad": max_relative_init_rotation_error_rad,
        "gates": gates,
        "passed": all(gates.values()),
    }


def a1_reproduction_pass(score: dict[str, Any]) -> bool:
    rmse = score.get("horizontal_endpoint_velocity_rmse_mps")
    p95 = score.get("horizontal_endpoint_velocity_p95_mps")
    return bool(
        rmse is not None
        and p95 is not None
        and abs(float(rmse) - A1_EXPECTED_RMSE_MPS) <= A1_REPRODUCTION_TOLERANCE_MPS + 1.0e-12
        and abs(float(p95) - A1_EXPECTED_P95_MPS) <= A1_REPRODUCTION_TOLERANCE_MPS + 1.0e-12
        and score.get("passed")
    )


def classify_attitude_anchor_history_oracle(
    baseline_pass: bool,
    construction_pass: bool,
    a1_pass: bool,
    h1_pass: bool,
    c1_pass: bool,
) -> str:
    if not baseline_pass:
        return BASELINE_MISMATCH
    if not construction_pass:
        return CONSTRUCTION_MISMATCH
    if not a1_pass:
        return POSITIVE_CONTROL_MISMATCH
    if h1_pass and c1_pass:
        return BOTH_RECOVER
    if h1_pass:
        return HISTORY_DOMINANT
    if c1_pass:
        return CURRENT_ANCHOR_DOMINANT
    return INTERACTION_REQUIRED


def evaluate(episode_root: Path, *, max_workers: int | None = None) -> dict[str, Any]:
    # Complete B0 runtime generation and solve happen before the physical UAV GT oracle loader.
    runtime = generate_b0_runtime_windows(episode_root)
    full_b0_candidates, full_b0_solver_failures = solve_runtime_windows(
        runtime["windows"], max_workers=max_workers
    )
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
    baseline_pass = baseline_provenance_pass(full_b0_score["horizontal_endpoint_velocity_rmse_mps"])

    result: dict[str, Any] = {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "ca_window_s": WINDOW_S,
            "b0_expected_rmse_mps": BASELINE_EXPECTED_RMSE_MPS,
            "b0_reproduction_tolerance_mps": BASELINE_REPRODUCTION_TOLERANCE_MPS,
            "a1_expected_rmse_mps": A1_EXPECTED_RMSE_MPS,
            "a1_expected_p95_mps": A1_EXPECTED_P95_MPS,
            "a1_reproduction_tolerance_mps": A1_REPRODUCTION_TOLERANCE_MPS,
            "rotation_invariant_tolerance_rad": ROTATION_INVARIANT_TOLERANCE_RAD,
        },
        "runtime_b0_source": {key: value for key, value in runtime.items() if key != "windows"},
        "full_b0_score": full_b0_score,
        "b0_provenance_reproduction_pass": baseline_pass,
        "common_cohort": None,
        "branch_invariants": None,
        "scores": None,
        "a1_positive_control_reproduction_pass": None,
        "held_out_accessed": False,
        "ground_truth_usage": (
            "B0 runtime windows are generated and solved before physical UAV GT oracle loading; "
            "physical GT is used only for H1/C1/A1 offline construction and scoring"
        ),
    }
    if not baseline_pass:
        result["conclusion"] = BASELINE_MISMATCH
        return result

    _deck_pose_gt, uav_pose_gt = load_pose_oracles(episode_root)
    _calibrations, _max_rmse, camera_translation, camera_orientation, _dictionary = load_static_config(
        episode_root
    )
    variants = build_oracle_variants(
        runtime["windows"],
        uav_pose_gt,
        camera_translation,
        camera_orientation,
    )
    invariant_score = branch_invariant_score(variants)
    result["common_cohort"] = {
        "runtime_window_count": int(runtime["runtime_window_count"]),
        "common_origin_count": int(variants["common_origin_count"]),
        "gt_support_missing_origin_count": int(variants["gt_support_missing_origin_count"]),
        "gt_support_missing_frame_count": int(variants["gt_support_missing_frame_count"]),
    }
    result["branch_invariants"] = invariant_score
    if not invariant_score["passed"]:
        result["conclusion"] = CONSTRUCTION_MISMATCH
        return result

    common_count = int(variants["common_origin_count"])
    scores: dict[str, dict[str, Any]] = {}
    for name in ("B0", "H1", "C1", "A1"):
        candidates, failures = solve_runtime_windows(variants[name], max_workers=max_workers)
        scores[name] = score_branch(
            candidates,
            deck_truth,
            common_count,
            window_insufficient_count=0,
            camera_trajectory_unavailable_count=0,
            oracle_support_missing_count=0,
            solver_failure_count=failures,
        )
    a1_pass = a1_reproduction_pass(scores["A1"])
    result["scores"] = scores
    result["a1_positive_control_reproduction_pass"] = a1_pass
    result["variant_semantics"] = {
        "B0": "velocity-assisted translation + production camera attitude/history",
        "H1": "production current camera-attitude anchor + exact GT historical relative camera rotation",
        "C1": "exact GT current camera-attitude anchor + production historical relative camera rotation",
        "A1": "full physical GT camera attitude/history positive control",
    }
    result["conclusion"] = classify_attitude_anchor_history_oracle(
        baseline_pass,
        bool(invariant_score["passed"]),
        a1_pass,
        bool(scores["H1"]["passed"]),
        bool(scores["C1"]["passed"]),
    )
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] in (BASELINE_MISMATCH, CONSTRUCTION_MISMATCH, POSITIVE_CONTROL_MISMATCH) else 0


if __name__ == "__main__":
    raise SystemExit(main())
