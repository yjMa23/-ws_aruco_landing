#!/usr/bin/env python3
"""Qualify an offline pose-derived physical current camera linear-velocity oracle."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as oracle
import evaluate_tracked_board_optical_flow_deck_velocity as baseline
from evaluate_deck_motion_shadow import normalize_quaternion_or_none, stamp_seconds
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

SUPPORT_SAMPLE_COUNT = 5
MIN_SIDE_COUNT = 2
MAX_SUPPORT_SPAN_S = 0.100
MAX_QUERY_DISTANCE_S = 0.060
MAX_CHORD_SPAN_S = 0.025
TIME_TOLERANCE_S = 1.0e-12

ORACLE_COVERAGE_GATE = 0.99
FINITE_COVERAGE_GATE = 1.0
SUPPORT_P95_GATE_S = 0.090
SUPPORT_MAX_GATE_S = 0.100
RESIDUAL_P95_GATE_M = 0.005
RESIDUAL_MAX_GATE_M = 0.015
CHORD_RMSE_GATE_MPS = 0.10
CHORD_P95_GATE_MPS = 0.20
CHORD_COVERAGE_GATE = 0.95
CHRONOLOGICAL_BLOCK_COUNT = 5
WORST_BLOCK_RMSE_GATE_MPS = 0.12

SUPPORTED = "POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_SUPPORTED"
NOT_SUPPORTED = "POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED"


@dataclass(frozen=True)
class CameraPoseSample:
    time_s: float
    position_ned: np.ndarray


@dataclass(frozen=True)
class QuadraticFitResult:
    velocity_ned_mps: np.ndarray
    residuals_m: tuple[float, ...]
    support_span_s: float
    max_query_distance_s: float


@dataclass(frozen=True)
class ChordResult:
    velocity_ned_mps: np.ndarray
    span_s: float


def _finite_position(sample: CameraPoseSample) -> bool:
    position = np.asarray(sample.position_ned, dtype=np.float64)
    return (
        math.isfinite(float(sample.time_s))
        and position.shape == (3,)
        and bool(np.all(np.isfinite(position)))
    )


def select_five_pose_support(
    samples: Sequence[CameraPoseSample], query_time_s: float
) -> list[CameraPoseSample] | None:
    if not math.isfinite(query_time_s):
        return None
    ordered = sorted((item for item in samples if _finite_position(item)), key=lambda item: item.time_s)
    before = [item for item in ordered if item.time_s < query_time_s - TIME_TOLERANCE_S]
    after = [item for item in ordered if item.time_s > query_time_s + TIME_TOLERANCE_S]
    if len(before) < MIN_SIDE_COUNT or len(after) < MIN_SIDE_COUNT:
        return None

    mandatory = [*before[-MIN_SIDE_COUNT:], *after[:MIN_SIDE_COUNT]]
    mandatory_ids = {id(item) for item in mandatory}
    remaining = [item for item in ordered if id(item) not in mandatory_ids]
    if not remaining:
        return None
    fifth = min(remaining, key=lambda item: (abs(item.time_s - query_time_s), item.time_s))
    selected = sorted([*mandatory, fifth], key=lambda item: item.time_s)
    if len(selected) != SUPPORT_SAMPLE_COUNT:
        return None
    times = [item.time_s for item in selected]
    if any(higher - lower <= TIME_TOLERANCE_S for lower, higher in zip(times, times[1:])):
        return None
    if sum(item.time_s < query_time_s - TIME_TOLERANCE_S for item in selected) < MIN_SIDE_COUNT:
        return None
    if sum(item.time_s > query_time_s + TIME_TOLERANCE_S for item in selected) < MIN_SIDE_COUNT:
        return None
    span = times[-1] - times[0]
    max_distance = max(abs(item.time_s - query_time_s) for item in selected)
    if span > MAX_SUPPORT_SPAN_S + TIME_TOLERANCE_S:
        return None
    if max_distance > MAX_QUERY_DISTANCE_S + TIME_TOLERANCE_S:
        return None
    return selected


def fit_current_velocity_quadratic(
    samples: Sequence[CameraPoseSample], query_time_s: float
) -> QuadraticFitResult | None:
    if len(samples) != SUPPORT_SAMPLE_COUNT or not math.isfinite(query_time_s):
        return None
    ordered = sorted(samples, key=lambda item: item.time_s)
    if any(not _finite_position(item) for item in ordered):
        return None
    times = np.asarray([item.time_s for item in ordered], dtype=np.float64)
    if np.any(np.diff(times) <= TIME_TOLERANCE_S):
        return None
    tau = times - float(query_time_s)
    matrix = np.column_stack((np.ones_like(tau), tau, tau * tau))
    positions = np.vstack([np.asarray(item.position_ned, dtype=np.float64) for item in ordered])
    if int(np.linalg.matrix_rank(matrix)) != 3:
        return None
    try:
        coefficients, _residuals, rank, _singular = np.linalg.lstsq(matrix, positions, rcond=None)
    except np.linalg.LinAlgError:
        return None
    if int(rank) != 3 or coefficients.shape != (3, 3) or not np.all(np.isfinite(coefficients)):
        return None
    predicted = matrix @ coefficients
    residuals = np.linalg.norm(positions - predicted, axis=1)
    velocity = coefficients[1, :]
    if not np.all(np.isfinite(residuals)) or not np.all(np.isfinite(velocity)):
        return None
    return QuadraticFitResult(
        np.asarray(velocity, dtype=np.float64),
        tuple(float(value) for value in residuals),
        float(times[-1] - times[0]),
        float(np.max(np.abs(tau))),
    )


def nearest_bracketing_chord(
    samples: Sequence[CameraPoseSample], query_time_s: float
) -> ChordResult | None:
    if not math.isfinite(query_time_s):
        return None
    ordered = sorted((item for item in samples if _finite_position(item)), key=lambda item: item.time_s)
    before = [item for item in ordered if item.time_s < query_time_s - TIME_TOLERANCE_S]
    after = [item for item in ordered if item.time_s > query_time_s + TIME_TOLERANCE_S]
    if not before or not after:
        return None
    lower = before[-1]
    upper = after[0]
    span = upper.time_s - lower.time_s
    if span <= TIME_TOLERANCE_S or span > MAX_CHORD_SPAN_S + TIME_TOLERANCE_S:
        return None
    velocity = (
        np.asarray(upper.position_ned, dtype=np.float64)
        - np.asarray(lower.position_ned, dtype=np.float64)
    ) / span
    if not np.all(np.isfinite(velocity)):
        return None
    return ChordResult(np.asarray(velocity, dtype=np.float64), float(span))


def qualify_gates(
    *,
    oracle_coverage: float,
    finite_coverage: float,
    support_p95_s: float | None,
    support_max_s: float | None,
    residual_p95_m: float | None,
    residual_max_m: float | None,
    chord_rmse_mps: float | None,
    chord_p95_mps: float | None,
    chord_coverage: float,
    evaluable_blocks: int,
    worst_block_rmse_mps: float | None,
) -> dict[str, bool]:
    return {
        "oracle_coverage": oracle_coverage >= ORACLE_COVERAGE_GATE,
        "finite_coverage": finite_coverage >= FINITE_COVERAGE_GATE,
        "support_p95": support_p95_s is not None and support_p95_s <= SUPPORT_P95_GATE_S,
        "support_max": support_max_s is not None and support_max_s <= SUPPORT_MAX_GATE_S,
        "fit_residual_p95": residual_p95_m is not None and residual_p95_m <= RESIDUAL_P95_GATE_M,
        "fit_residual_max": residual_max_m is not None and residual_max_m <= RESIDUAL_MAX_GATE_M,
        "chord_rmse": chord_rmse_mps is not None and chord_rmse_mps <= CHORD_RMSE_GATE_MPS,
        "chord_p95": chord_p95_mps is not None and chord_p95_mps <= CHORD_P95_GATE_MPS,
        "chord_coverage": chord_coverage >= CHORD_COVERAGE_GATE,
        "chronological_blocks": evaluable_blocks == CHRONOLOGICAL_BLOCK_COUNT,
        "worst_block_rmse": worst_block_rmse_mps is not None
        and worst_block_rmse_mps <= WORST_BLOCK_RMSE_GATE_MPS,
    }


def _rmse(values: Sequence[float]) -> float | None:
    if not values:
        return None
    array = np.asarray(values, dtype=np.float64)
    return float(math.sqrt(float(np.mean(array * array))))


def load_physical_camera_positions(
    episode_root: Path,
    camera_translation_frd_m: Sequence[float],
) -> dict[str, Any]:
    bag_path = baseline.resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = baseline.load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if audit.GT_TOPIC not in topic_types:
        raise RuntimeError("bag is missing UAV Ground Truth pose topic")
    message_type = get_message(topic_types[audit.GT_TOPIC])
    translation = np.asarray(camera_translation_frd_m, dtype=np.float64).reshape(3)
    samples: list[CameraPoseSample] = []
    counts = {"raw_count": 0, "invalid_count": 0}
    frame_distribution: dict[str, int] = {}
    child_distribution: dict[str, int] = {}
    while reader.has_next():
        topic, serialized, _receipt_ns = reader.read_next()
        if topic != audit.GT_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        counts["raw_count"] += 1
        frame_distribution[message.header.frame_id] = frame_distribution.get(message.header.frame_id, 0) + 1
        child_distribution[message.child_frame_id] = child_distribution.get(message.child_frame_id, 0) + 1
        pose = message.pose.pose
        q_enu_flu = normalize_quaternion_or_none(
            (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
        )
        position_enu = (float(pose.position.x), float(pose.position.y), float(pose.position.z))
        if q_enu_flu is None or not all(math.isfinite(value) for value in position_enu):
            counts["invalid_count"] += 1
            continue
        q_ned_frd = audit.orientation_enu_flu_to_ned_frd(q_enu_flu)
        rotation_ned_body = quaternion_to_rotation_matrix(q_ned_frd)
        position_ned = audit.enu_to_ned(position_enu)
        camera_position = position_ned + rotation_ned_body @ translation
        if not np.all(np.isfinite(camera_position)):
            counts["invalid_count"] += 1
            continue
        samples.append(
            CameraPoseSample(
                stamp_seconds(message.header.stamp),
                np.asarray(camera_position, dtype=np.float64),
            )
        )
    unique: dict[int, CameraPoseSample] = {}
    for item in samples:
        unique[int(round(item.time_s * 1.0e9))] = item
    ordered = sorted(unique.values(), key=lambda item: item.time_s)
    return {
        "samples": ordered,
        "counts": counts,
        "frame_distribution": frame_distribution,
        "child_frame_distribution": child_distribution,
    }


def _period_summary(samples: Sequence[CameraPoseSample]) -> dict[str, Any]:
    periods = [
        current.time_s - previous.time_s
        for previous, current in zip(samples, samples[1:])
        if current.time_s > previous.time_s
    ]
    summary = baseline.numeric_summary(periods)
    p50 = summary.get("p50")
    summary["approx_rate_hz"] = 1.0 / p50 if p50 not in (None, 0.0) else None
    return summary


def evaluate(episode_root: Path) -> dict[str, Any]:
    runtime = oracle.generate_oracle_origins(episode_root)
    origins: list[oracle.OracleOrigin] = runtime["origins"]
    camera_translation = np.asarray(runtime["camera_translation"], dtype=np.float64).reshape(3)
    loaded = load_physical_camera_positions(episode_root, camera_translation)
    camera_samples: list[CameraPoseSample] = loaded["samples"]

    produced: list[tuple[float, np.ndarray]] = []
    support_spans: list[float] = []
    query_distances: list[float] = []
    fit_residuals: list[float] = []
    chord_errors: list[tuple[float, float]] = []
    chord_spans: list[float] = []
    failures = {"support": 0, "fit": 0, "nonfinite": 0, "chord": 0}

    for origin in origins:
        query = float(origin.current_time_s)
        support = select_five_pose_support(camera_samples, query)
        if support is None:
            failures["support"] += 1
            continue
        fit = fit_current_velocity_quadratic(support, query)
        if fit is None:
            failures["fit"] += 1
            continue
        if not np.all(np.isfinite(fit.velocity_ned_mps)):
            failures["nonfinite"] += 1
            continue
        produced.append((query, fit.velocity_ned_mps))
        support_spans.append(fit.support_span_s)
        query_distances.append(fit.max_query_distance_s)
        fit_residuals.extend(fit.residuals_m)
        chord = nearest_bracketing_chord(camera_samples, query)
        if chord is None:
            failures["chord"] += 1
            continue
        chord_spans.append(chord.span_s)
        error = float(np.linalg.norm((fit.velocity_ned_mps - chord.velocity_ned_mps)[:2]))
        if math.isfinite(error):
            chord_errors.append((query, error))

    origin_count = len(origins)
    oracle_count = len(produced)
    oracle_coverage = oracle_count / origin_count if origin_count else 0.0
    finite_count = sum(1 for _time, velocity in produced if np.all(np.isfinite(velocity)))
    finite_coverage = finite_count / oracle_count if oracle_count else 0.0
    chord_coverage = len(chord_errors) / origin_count if origin_count else 0.0
    errors = [error for _time, error in chord_errors]
    chord_rmse = _rmse(errors)
    chord_p95 = baseline.percentile(errors, 0.95) if errors else None

    block_scores: list[dict[str, Any]] = []
    ordered_errors = sorted(chord_errors, key=lambda item: item[0])
    if len(ordered_errors) >= CHRONOLOGICAL_BLOCK_COUNT:
        for block_index, indices in enumerate(
            np.array_split(np.arange(len(ordered_errors)), CHRONOLOGICAL_BLOCK_COUNT)
        ):
            values = [ordered_errors[int(index)][1] for index in indices]
            block_scores.append(
                {
                    "block": block_index,
                    "count": len(values),
                    "rmse_mps": _rmse(values),
                    "p95_mps": baseline.percentile(values, 0.95) if values else None,
                }
            )
    evaluable_blocks = sum(1 for item in block_scores if item["rmse_mps"] is not None)
    worst_block = (
        max(float(item["rmse_mps"]) for item in block_scores if item["rmse_mps"] is not None)
        if evaluable_blocks
        else None
    )

    support_summary = baseline.numeric_summary(support_spans)
    distance_summary = baseline.numeric_summary(query_distances)
    residual_summary = baseline.numeric_summary(fit_residuals)
    chord_span_summary = baseline.numeric_summary(chord_spans)
    support_p95 = support_summary.get("p95")
    support_max = support_summary.get("max")
    residual_p95 = residual_summary.get("p95")
    residual_max = residual_summary.get("max")
    gates = qualify_gates(
        oracle_coverage=oracle_coverage,
        finite_coverage=finite_coverage,
        support_p95_s=float(support_p95) if support_p95 is not None else None,
        support_max_s=float(support_max) if support_max is not None else None,
        residual_p95_m=float(residual_p95) if residual_p95 is not None else None,
        residual_max_m=float(residual_max) if residual_max is not None else None,
        chord_rmse_mps=chord_rmse,
        chord_p95_mps=chord_p95,
        chord_coverage=chord_coverage,
        evaluable_blocks=evaluable_blocks,
        worst_block_rmse_mps=worst_block,
    )
    passed = all(gates.values())
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "runtime_source_accuracy_scored": False,
        "frozen_parameters": {
            "support_sample_count": SUPPORT_SAMPLE_COUNT,
            "minimum_side_count": MIN_SIDE_COUNT,
            "max_support_span_s": MAX_SUPPORT_SPAN_S,
            "max_query_distance_s": MAX_QUERY_DISTANCE_S,
            "max_chord_span_s": MAX_CHORD_SPAN_S,
            "polynomial_order": 2,
            "weights": "none",
            "regularization": "none",
        },
        "visual_origin_count": origin_count,
        "oracle_candidate_count": oracle_count,
        "oracle_coverage": oracle_coverage,
        "finite_velocity_coverage": finite_coverage,
        "camera_pose_provenance": {
            "counts": loaded["counts"],
            "frame_distribution": loaded["frame_distribution"],
            "child_frame_distribution": loaded["child_frame_distribution"],
            "sample_period_s": _period_summary(camera_samples),
        },
        "support_span_s": support_summary,
        "max_query_distance_s": distance_summary,
        "fit_position_residual_m": residual_summary,
        "chord_span_s": chord_span_summary,
        "chord_common_count": len(chord_errors),
        "chord_common_coverage": chord_coverage,
        "quadratic_vs_chord_horizontal_error_mps": baseline.numeric_summary(errors),
        "quadratic_vs_chord_horizontal_rmse_mps": chord_rmse,
        "quadratic_vs_chord_horizontal_p95_mps": chord_p95,
        "chronological_blocks": block_scores,
        "evaluable_block_count": evaluable_blocks,
        "worst_block_rmse_mps": worst_block,
        "failure_counts": failures,
        "gates": gates,
        "passed": passed,
        "conclusion": SUPPORTED if passed else NOT_SUPPORTED,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Qualify pose-derived physical current camera linear velocity oracle."
    )
    parser.add_argument("design", type=Path)
    args = parser.parse_args()
    result = evaluate(args.design)
    print(json.dumps(result, indent=2, sort_keys=False))
    return 0 if result["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
