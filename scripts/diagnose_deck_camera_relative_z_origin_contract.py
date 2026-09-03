#!/usr/bin/env python3
"""Audit deck-camera relative-z origin contracts without calibration tuning."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as camera_interaction
import evaluate_tracked_board_optical_flow_deck_velocity as tracked
from diagnose_absolute_projection_deck_camera_relative_pose_decomposition import (
    EXPECTED_ORIGIN_COUNT,
    RigidTransform,
    build_relative_pose_branches,
)
from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    ground_truth_camera_pose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

NATIVE_GT_TOPIC = camera_interaction.NATIVE_GT_TOPIC
EXPECTED_NATIVE_RELATIVE_Z_RMS_M = 0.24574033240929496
PROVENANCE_TOLERANCE_M = 1.0e-9
MIN_SUPPORT_RATIO = 0.99
UAV_BODY_Z_DIFF_GATE_M = 0.20
LEGACY_NATIVE_RATIO_GATE = 0.25
LEGACY_DECREASE_GATE_M = 0.15
BOARD_PLANE_MATERIAL_GATE_M = 0.05
BOARD_PLANE_Z_M = 0.002

PROVENANCE_MISMATCH = "DECK_CAMERA_RELATIVE_Z_PROVENANCE_MISMATCH"
SOURCE_INSUFFICIENT = "DECK_CAMERA_RELATIVE_Z_SOURCE_INSUFFICIENT"
UAV_ORIGIN_DOMINANT = "DECK_CAMERA_RELATIVE_Z_UAV_BODY_ORIGIN_MISMATCH_DOMINANT"
BOARD_PLANE_DOMINANT = "DECK_CAMERA_RELATIVE_Z_BOARD_PLANE_ORIGIN_DOMINANT"
UNRESOLVED = "DECK_CAMERA_RELATIVE_Z_ORIGIN_SOURCE_UNRESOLVED"


def camera_origin(
    body_position_ned: Sequence[float],
    rotation_ned_body: np.ndarray,
    camera_translation_frd_m: Sequence[float],
) -> np.ndarray:
    position = np.asarray(body_position_ned, dtype=np.float64).reshape(3)
    rotation = np.asarray(rotation_ned_body, dtype=np.float64).reshape(3, 3)
    translation = np.asarray(camera_translation_frd_m, dtype=np.float64).reshape(3)
    result = position + rotation @ translation
    if not np.all(np.isfinite(result)):
        raise ValueError("nonfinite camera origin")
    return result


def relative_z_error(relative_pose: RigidTransform, pnp_pose: RigidTransform) -> float:
    return float(np.asarray(relative_pose.translation, dtype=np.float64).reshape(3)[2] - np.asarray(pnp_pose.translation, dtype=np.float64).reshape(3)[2])


def uav_origin_material_pass(
    native_legacy_body_z_rms_m: float | None,
    legacy_relative_z_abs_rms_m: float | None,
    native_relative_z_abs_rms_m: float | None,
) -> bool:
    if None in (native_legacy_body_z_rms_m, legacy_relative_z_abs_rms_m, native_relative_z_abs_rms_m):
        return False
    native_body = float(native_legacy_body_z_rms_m)
    legacy_error = float(legacy_relative_z_abs_rms_m)
    native_error = float(native_relative_z_abs_rms_m)
    if not all(math.isfinite(value) for value in (native_body, legacy_error, native_error)) or native_error <= 0.0:
        return False
    return bool(
        native_body >= UAV_BODY_Z_DIFF_GATE_M
        and legacy_error / native_error <= LEGACY_NATIVE_RATIO_GATE
        and native_error - legacy_error >= LEGACY_DECREASE_GATE_M
    )


def board_plane_material_pass(board_plane_camera_z_rms_m: float | None) -> bool:
    return bool(
        board_plane_camera_z_rms_m is not None
        and math.isfinite(float(board_plane_camera_z_rms_m))
        and float(board_plane_camera_z_rms_m) >= BOARD_PLANE_MATERIAL_GATE_M
    )


def classify(provenance_ok: bool, source_ok: bool, uav_ok: bool, board_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not source_ok:
        return SOURCE_INSUFFICIENT
    if uav_ok:
        return UAV_ORIGIN_DOMINANT
    if board_ok:
        return BOARD_PLANE_DOMINANT
    return UNRESOLVED


def _summary(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return {"count": 0, "rms": None, "p95": None, "max": None, "mean": None}
    array = np.asarray(values, dtype=np.float64)
    return {
        "count": int(array.size),
        "mean": float(np.mean(array)),
        "rms": float(math.sqrt(float(np.mean(array * array)))),
        "p95": float(np.quantile(np.abs(array), 0.95)),
        "max": float(np.max(np.abs(array))),
    }


def _rotation_angle(first: np.ndarray, second: np.ndarray) -> float:
    delta = np.asarray(first).reshape(3, 3).T @ np.asarray(second).reshape(3, 3)
    cosine = max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return float(math.acos(cosine))


def _native_pose(sample: audit.GtSample) -> GroundTruthPose:
    return GroundTruthPose(sample.sample_time_s, sample.position_ned_m, sample.orientation_ned_frd_wxyz)


def _source_contracts(workspace: Path) -> dict[str, Any]:
    landing_yaml = (workspace / "src/aruco_precision_landing_cpp/config/px4_aruco_landing.yaml").read_text()
    controller = (workspace / "src/moving_deck_sim/src/moving_deck_controller.cpp").read_text()
    launch = (workspace / "src/moving_deck_sim/launch/moving_deck_sim.launch.py").read_text()
    model = (workspace / "src/moving_deck_sim/models/vrx_wamv_landing/model.sdf").read_text()
    checks = {
        "camera_extrinsic_0p14": "camera_extrinsic.translation_frd_m: [0.0, 0.0, 0.14]" in landing_yaml,
        "legacy_uav_body_offset_0p24": '"uav_body_offset_model", {0.0, 0.0, 0.24}' in controller,
        "marine_deck_offset_1p8": "MARINE_DECK_OFFSET_BODY = [0.0, 0.0, 1.8]" in launch,
        "landing_deck_frame_attached_to_vessel": '<frame name="landing_deck" attached_to="vessel_body">' in model,
        "far_board_plane_0p002": 'relative_to="landing_deck">0.78 0.78 0.002' in model,
    }
    return {"checks": checks, "passed": all(checks.values())}


def evaluate(episode_root: Path) -> dict[str, Any]:
    workspace = Path(__file__).resolve().parents[1]
    contracts = _source_contracts(workspace)
    runtime = residual.generate_runtime_origins(episode_root)
    origins = runtime["origins"]
    native = audit.load_gt_vlp_mapper_support(episode_root, gt_topic=NATIVE_GT_TOPIC)
    gt_samples: list[audit.GtSample] = native["gt"]
    frame_validation = audit.validate_gt_twist_frame(gt_samples)
    deck_truth, legacy_uav_truth = load_pose_oracles(episode_root)
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    camera_orientation = runtime["camera_orientation"]

    failures = {"native": 0, "legacy_uav": 0, "deck": 0}
    body_diff_components = [[], [], []]
    camera_diff_components = [[], [], []]
    orientation_diffs: list[float] = []
    native_relative_z_errors: list[float] = []
    legacy_relative_z_errors: list[float] = []
    board_plane_camera_z: list[float] = []
    supported = 0

    for rich in origins:
        origin = rich.origin
        native_result = camera_interaction.interpolate_native_gt_sample_strict(gt_samples, origin.current_time_s)
        if native_result is None:
            failures["native"] += 1
            continue
        legacy_pose = interpolate_ground_truth_pose(legacy_uav_truth, origin.current_time_s)
        if legacy_pose is None:
            failures["legacy_uav"] += 1
            continue
        deck_pose = interpolate_ground_truth_pose(deck_truth, origin.current_time_s)
        if deck_pose is None:
            failures["deck"] += 1
            continue

        native_pose = _native_pose(native_result[0])
        native_body_rotation = quaternion_to_rotation_matrix(native_pose.orientation_wxyz)
        legacy_body_rotation = quaternion_to_rotation_matrix(legacy_pose.orientation_wxyz)
        native_body_position = np.asarray(native_pose.position_ned, dtype=np.float64)
        legacy_body_position = np.asarray(legacy_pose.position_ned, dtype=np.float64)
        body_delta = native_body_position - legacy_body_position
        for axis in range(3):
            body_diff_components[axis].append(float(body_delta[axis]))
        orientation_diffs.append(_rotation_angle(native_body_rotation, legacy_body_rotation))

        native_camera_position, native_camera_rotation = ground_truth_camera_pose(
            native_pose, camera_translation, camera_orientation
        )
        legacy_camera_position, legacy_camera_rotation = ground_truth_camera_pose(
            legacy_pose, camera_translation, camera_orientation
        )
        camera_delta = np.asarray(native_camera_position) - np.asarray(legacy_camera_position)
        for axis in range(3):
            camera_diff_components[axis].append(float(camera_delta[axis]))

        deck_rotation = quaternion_to_rotation_matrix(deck_pose.orientation_wxyz)
        from diagnose_instantaneous_visual_flow_current_anchor_relative_motion_reanchor import deck_to_camera_transform
        native_relative = deck_to_camera_transform(
            native_camera_position,
            native_camera_rotation,
            deck_pose.position_ned,
            deck_rotation,
        )
        legacy_relative = deck_to_camera_transform(
            legacy_camera_position,
            legacy_camera_rotation,
            deck_pose.position_ned,
            deck_rotation,
        )
        pnp_relative = RigidTransform(
            np.asarray(origin.current_pose.rotation_camera_deck, dtype=np.float64),
            np.asarray(origin.current_pose.tvec_camera_deck, dtype=np.float64).reshape(3),
        )
        native_relative_z_errors.append(relative_z_error(native_relative, pnp_relative))
        legacy_relative_z_errors.append(relative_z_error(legacy_relative, pnp_relative))
        board_offset_camera = np.asarray(native_relative.rotation) @ np.array([0.0, 0.0, BOARD_PLANE_Z_M])
        board_plane_camera_z.append(float(board_offset_camera[2]))
        supported += 1

    native_z = _summary(native_relative_z_errors)
    legacy_z = _summary(legacy_relative_z_errors)
    body_z = _summary(body_diff_components[2])
    board_z = _summary(board_plane_camera_z)
    source_ok = bool(supported / len(origins) >= MIN_SUPPORT_RATIO if origins else False)
    provenance_ok = bool(
        contracts["passed"]
        and len(origins) == EXPECTED_ORIGIN_COUNT
        and frame_validation.get("passed", False)
        and native_z["rms"] is not None
        and abs(float(native_z["rms"]) - EXPECTED_NATIVE_RELATIVE_Z_RMS_M) <= PROVENANCE_TOLERANCE_M
    )
    uav_material = uav_origin_material_pass(body_z["rms"], legacy_z["rms"], native_z["rms"])
    board_material = board_plane_material_pass(board_z["rms"])
    conclusion = classify(provenance_ok, source_ok, uav_material, board_material)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "ground_truth_accessed": True,
        "source_contracts": contracts,
        "native_gt_frame_validation": frame_validation,
        "support": {"origin_count": len(origins), "supported_count": supported, "coverage": supported / len(origins) if origins else 0.0, "failures": failures},
        "native_vs_legacy_body_position_m": {label: _summary(values) for label, values in zip(("x", "y", "z"), body_diff_components)},
        "native_vs_legacy_body_orientation_rad": _summary(orientation_diffs),
        "native_vs_legacy_camera_position_m": {label: _summary(values) for label, values in zip(("x", "y", "z"), camera_diff_components)},
        "relative_z_error_vs_pnp_m": {"native": native_z, "legacy": legacy_z},
        "board_plane_camera_z_contribution_m": board_z,
        "material_attribution": {"uav_origin": uav_material, "board_plane": board_material},
        "provenance_pass": provenance_ok,
        "source_pass": source_ok,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Audit deck-camera relative-z origin contracts.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] in {PROVENANCE_MISMATCH, SOURCE_INSUFFICIENT} else 0


if __name__ == "__main__":
    raise SystemExit(main())
