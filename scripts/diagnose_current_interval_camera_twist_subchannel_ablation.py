#!/usr/bin/env python3
"""Diagnose current-vs-interval camera-twist degradation subchannels."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as oracle
import evaluate_frame_pair_interval_camera_twist_visual_deck_velocity as interval
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import evaluate_tracked_board_optical_flow_deck_velocity as baseline
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

EXPECTED_COUNT = 983
EXPECTED_B0_RMSE = 0.10589398982189309
EXPECTED_B0_P95 = 0.1906898839081743
EXPECTED_B0_LAG = 0.0
EXPECTED_I1_RMSE = 0.21916857005467524
EXPECTED_I1_P95 = 0.3649865518145685
EXPECTED_I1_LAG = 0.0
REPRO_TOL = 1.0e-9
MATERIAL_RATIO = 1.25
MATERIAL_DELTA_MPS = 0.02

PROVENANCE_MISMATCH = "CURRENT_INTERVAL_CAMERA_TWIST_ABLATION_PROVENANCE_MISMATCH"
FULL_NOT_REPRODUCED = "CURRENT_INTERVAL_CAMERA_TWIST_FULL_DEGRADATION_NOT_REPRODUCED"
TIMESTAMP_DOMINANT = "CURRENT_INTERVAL_CAMERA_TWIST_TIMESTAMP_DOMINANT"
ANCHOR_DOMINANT = "CURRENT_INTERVAL_CAMERA_TWIST_ROTATION_ANCHOR_DOMINANT"
LINEAR_DOMINANT = "CURRENT_INTERVAL_CAMERA_TWIST_LINEAR_AVERAGING_DOMINANT"
ANGULAR_DOMINANT = "CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT"
MULTICHANNEL = "CURRENT_INTERVAL_CAMERA_TWIST_MULTICHANNEL_DEGRADATION"
INTERACTION_DOMINANT = "CURRENT_INTERVAL_CAMERA_TWIST_INTERACTION_DOMINANT"


@dataclass(frozen=True)
class RuntimeComponents:
    origin: oracle.OracleOrigin
    current_linear_ned: np.ndarray
    current_angular_ned: np.ndarray
    current_anchor_rotation: np.ndarray
    interval_linear_ned: np.ndarray
    interval_angular_ned: np.ndarray
    runtime_current_rotation: np.ndarray


def material_degradation(value_rmse: float | None, baseline_rmse: float | None) -> bool:
    if value_rmse is None or baseline_rmse is None or baseline_rmse <= 0.0:
        return False
    return (
        value_rmse / baseline_rmse >= MATERIAL_RATIO
        and value_rmse - baseline_rmse >= MATERIAL_DELTA_MPS
    )


def classify(
    provenance_ok: bool,
    full_material: bool,
    timestamp_material: bool,
    anchor_material: bool,
    linear_material: bool,
    angular_material: bool,
) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    if not full_material:
        return FULL_NOT_REPRODUCED
    flags = [timestamp_material, anchor_material, linear_material, angular_material]
    count = sum(bool(value) for value in flags)
    if count == 0:
        return INTERACTION_DOMINANT
    if count > 1:
        return MULTICHANNEL
    if timestamp_material:
        return TIMESTAMP_DOMINANT
    if anchor_material:
        return ANCHOR_DOMINANT
    if linear_material:
        return LINEAR_DOMINANT
    return ANGULAR_DOMINANT


def _time_key(value: float) -> int:
    return int(round(float(value) * 1.0e9))


def _clone_candidate(
    candidate: baseline.VelocityCandidate,
    measurement_time_s: float,
) -> baseline.VelocityCandidate:
    return baseline.VelocityCandidate(
        float(measurement_time_s),
        candidate.release_time_s,
        candidate.velocity_ned_mps,
        candidate.angular_velocity_ned_radps,
        candidate.accepted_track_count,
        candidate.accepted_marker_count,
        candidate.matrix_rank,
        candidate.scaled_condition_number,
        candidate.forward_backward_errors_px,
        candidate.exact_pixel_residuals_px,
    )


def _candidate_from_components(
    components: RuntimeComponents,
    camera_linear_ned: np.ndarray,
    camera_angular_ned: np.ndarray,
    anchor_rotation_ned_camera: np.ndarray,
    measurement_time_s: float,
) -> baseline.VelocityCandidate | None:
    origin = components.origin
    rotation = np.asarray(anchor_rotation_ned_camera, dtype=np.float64).reshape(3, 3)
    omega_camera = rotation.T @ np.asarray(camera_angular_ned, dtype=np.float64).reshape(3)
    current_normalized = [instant.normalized_projection(item) for item in origin.current_points_camera]
    system = instant.build_instantaneous_twist_system(
        origin.current_points_camera,
        origin.current_pose.tvec_camera_deck.reshape(3),
        origin.b0_previous_normalized,
        current_normalized,
        origin.current_time_s - origin.previous_time_s,
        omega_camera,
    )
    if system is None:
        return None
    solve = instant.solve_relative_deck_twist(*system)
    if solve is None:
        return None
    try:
        deck_velocity = instant.recover_deck_velocity_ned(
            solve.relative_linear_velocity_camera_mps,
            rotation,
            camera_linear_ned,
        )
    except ValueError:
        return None
    deck_omega_ned = rotation @ solve.angular_velocity_deck_camera_radps
    camera_twist = instant.CameraTwist(rotation, np.asarray(camera_linear_ned), omega_camera)
    residuals = instant._pixel_equivalent_residuals(origin, solve, camera_twist, current_normalized)
    if residuals is None or not np.all(np.isfinite(deck_velocity)) or not np.all(np.isfinite(deck_omega_ned)):
        return None
    return baseline.VelocityCandidate(
        float(measurement_time_s),
        origin.current_time_s,
        tuple(float(value) for value in deck_velocity),
        tuple(float(value) for value in deck_omega_ned),
        len(origin.tracks),
        len({item.marker_id for item in origin.tracks}),
        solve.matrix_rank,
        solve.scaled_condition_number,
        tuple(item.forward_backward_error_px for item in origin.tracks),
        residuals,
    )


def _source(candidates: Sequence[baseline.VelocityCandidate], baseline_count: int) -> dict[str, Any]:
    return {
        "candidate_origin_count": len(candidates),
        "candidate_coverage": len(candidates) / baseline_count if baseline_count else 0.0,
        "future_image_usage_count": 0,
        "future_odometry_usage_count": 0,
        "candidates": list(candidates),
    }


def _score_summary(score: dict[str, Any]) -> dict[str, Any]:
    return {
        "candidate_coverage": score.get("candidate_coverage"),
        "horizontal_velocity_rmse_mps": score.get("horizontal_velocity_rmse_mps"),
        "horizontal_velocity_p95_mps": score.get("horizontal_velocity_p95_mps"),
        "best_lag_s": score.get("best_lag_s"),
        "worst_block_rmse_mps": score.get("worst_block_rmse_mps"),
    }


def _scalar_close(value: Any, expected: float) -> bool:
    return value is not None and abs(float(value) - expected) <= REPRO_TOL


def generate_runtime_families(episode_root: Path) -> dict[str, Any]:
    # Build the common runtime cohort once. The predecessor B0/I1 scalar scores below
    # are still required to reproduce the committed evaluators to 1e-9.
    runtime = oracle.generate_oracle_origins(episode_root)
    origins: list[oracle.OracleOrigin] = runtime["origins"]
    support = instant.load_motion_release_support(episode_root)
    samples: list[instant.MotionSample] = support["samples"]
    receipts: dict[int, int] = support["image_receipts"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime["camera_orientation"])

    components: list[RuntimeComponents] = []
    failures = {
        "missing_receipt": 0,
        "current_motion": 0,
        "current_twist": 0,
        "interval_support": 0,
        "interval_twist": 0,
    }
    for origin in origins:
        receipt = receipts.get(instant._time_key(origin.current_time_s))
        if receipt is None:
            failures["missing_receipt"] += 1
            continue
        motion, _diagnostics = instant.select_latest_causal_motion_sample(
            samples, origin.current_time_s, receipt
        )
        if motion is None:
            failures["current_motion"] += 1
            continue
        try:
            current_twist = instant.camera_twist_from_motion(
                motion, camera_translation, rotation_body_camera
            )
        except ValueError:
            failures["current_twist"] += 1
            continue
        knots, _interval_diagnostics = interval.build_interval_motion_knots(
            samples, origin.previous_time_s, origin.current_time_s, receipt
        )
        if knots is None:
            failures["interval_support"] += 1
            continue
        try:
            interval_twist = interval.average_camera_twist(
                knots, camera_translation, rotation_body_camera
            )
        except ValueError:
            failures["interval_twist"] += 1
            continue
        current_angular_ned = (
            current_twist.rotation_ned_camera @ current_twist.angular_velocity_camera_radps
        )
        components.append(
            RuntimeComponents(
                origin,
                np.asarray(current_twist.camera_velocity_ned_mps),
                np.asarray(current_angular_ned),
                np.asarray(current_twist.rotation_ned_camera),
                np.asarray(interval_twist.camera_velocity_ned_mps),
                np.asarray(interval_twist.angular_velocity_ned_radps),
                np.asarray(origin.runtime_current_rotation_ned_camera),
            )
        )

    families: dict[str, list[baseline.VelocityCandidate]] = {
        "B0": [],
        "T0": [],
        "R1": [],
        "L1": [],
        "A1": [],
        "I1": [],
    }
    branch_failures = {name: 0 for name in families}
    for item in components:
        midpoint, _release = interval.measurement_and_release_times(
            item.origin.previous_time_s, item.origin.current_time_s
        )
        specifications = {
            "B0": (
                item.current_linear_ned,
                item.current_angular_ned,
                item.current_anchor_rotation,
                item.origin.current_time_s,
            ),
            "R1": (
                item.current_linear_ned,
                item.current_angular_ned,
                item.runtime_current_rotation,
                midpoint,
            ),
            "L1": (
                item.interval_linear_ned,
                item.current_angular_ned,
                item.runtime_current_rotation,
                midpoint,
            ),
            "A1": (
                item.current_linear_ned,
                item.interval_angular_ned,
                item.runtime_current_rotation,
                midpoint,
            ),
            "I1": (
                item.interval_linear_ned,
                item.interval_angular_ned,
                item.runtime_current_rotation,
                midpoint,
            ),
        }
        built_b0: baseline.VelocityCandidate | None = None
        for name, (linear, angular, anchor, measurement_time) in specifications.items():
            candidate = _candidate_from_components(
                item,
                linear,
                angular,
                anchor,
                measurement_time,
            )
            if candidate is None:
                branch_failures[name] += 1
                continue
            families[name].append(candidate)
            if name == "B0":
                built_b0 = candidate
        if built_b0 is None:
            branch_failures["T0"] += 1
        else:
            families["T0"].append(_clone_candidate(built_b0, midpoint))

    return {
        "episode": str(episode_root),
        "origin_count": len(origins),
        "component_count": len(components),
        "runtime_failures": failures,
        "branch_failures": branch_failures,
        "families": families,
    }


def evaluate(episode_root: Path) -> dict[str, Any]:
    runtime = generate_runtime_families(episode_root)
    families: dict[str, list[baseline.VelocityCandidate]] = runtime["families"]

    # All runtime families above are complete before Ground Truth is loaded here.
    truth = baseline.load_deck_truth(episode_root)
    scores = {
        name: baseline.score_source(_source(candidates, EXPECTED_COUNT), truth)
        for name, candidates in families.items()
    }
    b0 = scores["B0"]
    i1 = scores["I1"]
    runtime_failures_zero = all(int(value) == 0 for value in runtime["runtime_failures"].values())
    branch_failures_zero = all(int(value) == 0 for value in runtime["branch_failures"].values())
    provenance_ok = (
        runtime["origin_count"] == EXPECTED_COUNT
        and runtime["component_count"] == EXPECTED_COUNT
        and all(len(families[name]) == EXPECTED_COUNT for name in families)
        and runtime_failures_zero
        and branch_failures_zero
        and _scalar_close(b0.get("horizontal_velocity_rmse_mps"), EXPECTED_B0_RMSE)
        and _scalar_close(b0.get("horizontal_velocity_p95_mps"), EXPECTED_B0_P95)
        and _scalar_close(b0.get("best_lag_s"), EXPECTED_B0_LAG)
        and _scalar_close(i1.get("horizontal_velocity_rmse_mps"), EXPECTED_I1_RMSE)
        and _scalar_close(i1.get("horizontal_velocity_p95_mps"), EXPECTED_I1_P95)
        and _scalar_close(i1.get("best_lag_s"), EXPECTED_I1_LAG)
    )

    rmse = {name: score.get("horizontal_velocity_rmse_mps") for name, score in scores.items()}
    timestamp_material = material_degradation(rmse["T0"], rmse["B0"])
    anchor_material = material_degradation(rmse["R1"], rmse["T0"])
    linear_material = material_degradation(rmse["L1"], rmse["R1"])
    angular_material = material_degradation(rmse["A1"], rmse["R1"])
    full_material = material_degradation(rmse["I1"], rmse["T0"])
    conclusion = classify(
        provenance_ok,
        full_material,
        timestamp_material,
        anchor_material,
        linear_material,
        angular_material,
    )

    def ratio(value: Any, reference: Any) -> float | None:
        if value is None or reference is None or float(reference) <= 0.0:
            return None
        return float(value) / float(reference)

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_accessed": True,
        "held_out_accessed": False,
        "frozen_gates": {
            "expected_count": EXPECTED_COUNT,
            "reproduction_tolerance": REPRO_TOL,
            "material_rmse_ratio": MATERIAL_RATIO,
            "material_rmse_increase_mps": MATERIAL_DELTA_MPS,
        },
        "runtime_origin_count": runtime["origin_count"],
        "runtime_component_count": runtime["component_count"],
        "runtime_failures": runtime["runtime_failures"],
        "branch_failures": runtime["branch_failures"],
        "runtime_failures_zero": runtime_failures_zero,
        "branch_failures_zero": branch_failures_zero,
        "provenance_pass": provenance_ok,
        "branch_semantics": {
            "B0": "official instantaneous: current linear/current angular + latest-prior odometry camera anchor, current timestamp",
            "T0": "B0 values/anchor with midpoint measurement timestamp only",
            "R1": "current linear/current angular physical vectors with current-image runtime camera anchor, midpoint timestamp",
            "L1": "interval linear + current angular with current-image runtime camera anchor, midpoint timestamp",
            "A1": "current linear + interval angular with current-image runtime camera anchor, midpoint timestamp",
            "I1": "official interval linear+angular with current-image runtime camera anchor, midpoint timestamp",
        },
        "scores": {name: _score_summary(score) for name, score in scores.items()},
        "material_degradation": {
            "timestamp": {
                "ratio": ratio(rmse["T0"], rmse["B0"]),
                "delta_mps": None if rmse["T0"] is None or rmse["B0"] is None else float(rmse["T0"]) - float(rmse["B0"]),
                "passed": timestamp_material,
            },
            "rotation_anchor": {
                "ratio": ratio(rmse["R1"], rmse["T0"]),
                "delta_mps": None if rmse["R1"] is None or rmse["T0"] is None else float(rmse["R1"]) - float(rmse["T0"]),
                "passed": anchor_material,
            },
            "linear_average": {
                "ratio": ratio(rmse["L1"], rmse["R1"]),
                "delta_mps": None if rmse["L1"] is None or rmse["R1"] is None else float(rmse["L1"]) - float(rmse["R1"]),
                "passed": linear_material,
            },
            "angular_average": {
                "ratio": ratio(rmse["A1"], rmse["R1"]),
                "delta_mps": None if rmse["A1"] is None or rmse["R1"] is None else float(rmse["A1"]) - float(rmse["R1"]),
                "passed": angular_material,
            },
            "full_interval_vs_timestamp_control": {
                "ratio": ratio(rmse["I1"], rmse["T0"]),
                "delta_mps": None if rmse["I1"] is None or rmse["T0"] is None else float(rmse["I1"]) - float(rmse["T0"]),
                "passed": full_material,
            },
        },
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Diagnose current-vs-interval camera-twist degradation subchannels.")
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
