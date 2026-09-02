#!/usr/bin/env python3
"""Diagnose PX4 VehicleOdometry position-vs-velocity short-window motion quality."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

from diagnose_joint_visual_twist_error_source_oracle import (
    GroundTruthPose,
    interpolate_ground_truth_pose,
    load_pose_oracles,
)
from evaluate_deck_motion_shadow import load_ros_modules, resolve_bag_uri
from evaluate_joint_image_space_planar_board_pose_twist import load_corner_frames
from evaluate_raw_image_multiframe_planar_board_twist import (
    OdomSample,
    interpolate_vehicle_odometry,
    load_runtime_support,
    numeric_summary,
)
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC, VEHICLE_ODOMETRY_TOPIC

MOTION_WINDOW_S = 0.20
P0_REFERENCE_RMSE_MPS = 0.1158798109535646
P0_REPRODUCTION_TOLERANCE_MPS = 5.0e-4
V0_COVERAGE_GATE = 0.99
V0_RMSE_GATE_MPS = 0.10
V0_P95_GATE_MPS = 0.20
V0_RATIO_GATE = 0.75
DUPLICATE_TIME_TOLERANCE_S = 1.0e-12
DUPLICATE_VALUE_TOLERANCE = 1.0e-9

SUPPORTED = "VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION"
PARTIAL = "VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_PARTIAL"
BOTH_LIMITED = "VEHICLE_ODOMETRY_TRANSLATIONAL_SOURCES_BOTH_LIMITED"

Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class RawVehicleOdometry:
    sample_timestamp_us: int
    pose_frame: int
    position: Vector3
    velocity_frame: int
    velocity: Vector3
    velocity_variance: Vector3
    reset_counter: int
    quality: int


@dataclass(frozen=True)
class MappedVelocitySample:
    sample_time_s: float
    sample_timestamp_us: int
    velocity_ned_mps: Vector3
    velocity_variance: Vector3
    reset_counter: int
    quality: int


@dataclass(frozen=True)
class VectorCandidate:
    sample_time_s: float
    value: Vector3


def _finite_vector(values: Sequence[float]) -> bool:
    return len(values) == 3 and all(math.isfinite(float(value)) for value in values)


def _vector_close(first: Sequence[float], second: Sequence[float], tolerance: float) -> bool:
    return all(abs(float(a) - float(b)) <= tolerance for a, b in zip(first, second))


def _parse_timing_mapping(values: Sequence[float]) -> tuple[int, float, bool]:
    fields = [float(value) for value in values]
    if len(fields) == 6:
        if not all(math.isfinite(value) for value in fields):
            raise ValueError("nonfinite legacy odometry timing payload")
        sample_timestamp_us = int(round(fields[1]))
        if abs(fields[1] - sample_timestamp_us) > 1.0e-6 or fields[5] not in (0.0, 1.0):
            raise ValueError("invalid legacy odometry timing payload")
        return sample_timestamp_us, fields[3], fields[5] == 1.0
    if len(fields) == 13:
        if not all(math.isfinite(value) for value in fields):
            raise ValueError("nonfinite checkpointed odometry timing payload")
        sample_timestamp_us = int(round(fields[2]))
        if abs(fields[2] - sample_timestamp_us) > 1.0e-6 or fields[7] not in (0.0, 1.0):
            raise ValueError("invalid checkpointed odometry timing payload")
        return sample_timestamp_us, fields[4], fields[7] == 1.0
    raise ValueError("unsupported odometry timing payload length")


def _insert_mapping(mapping: dict[int, float], sample_timestamp_us: int, sample_time_s: float) -> None:
    if sample_timestamp_us <= 0 or not math.isfinite(sample_time_s):
        return
    previous = mapping.get(sample_timestamp_us)
    if previous is not None and abs(previous - sample_time_s) > 1.0e-9:
        raise RuntimeError("conflicting mapped sample time for VehicleOdometry timestamp")
    mapping[sample_timestamp_us] = sample_time_s


def deduplicate_velocity_samples(
    samples: Sequence[MappedVelocitySample],
) -> list[MappedVelocitySample]:
    ordered = sorted(samples, key=lambda item: (item.sample_time_s, item.sample_timestamp_us))
    result: list[MappedVelocitySample] = []
    for sample in ordered:
        if not result or abs(sample.sample_time_s - result[-1].sample_time_s) > DUPLICATE_TIME_TOLERANCE_S:
            result.append(sample)
            continue
        previous = result[-1]
        if not _vector_close(previous.velocity_ned_mps, sample.velocity_ned_mps, DUPLICATE_VALUE_TOLERANCE):
            raise ValueError("conflicting velocity values at duplicate mapped sample time")
        # Keep the first deterministic representative. Variance/quality remain diagnostic-only.
    return result


def load_mapped_velocity_support(episode_root: Path) -> dict[str, Any]:
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {VEHICLE_ODOMETRY_TOPIC, ODOMETRY_TIMING_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing VehicleOdometry provenance topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}
    odom_type = message_types[VEHICLE_ODOMETRY_TOPIC]
    pose_frame_ned = int(getattr(odom_type, "POSE_FRAME_NED"))
    velocity_frame_ned = int(getattr(odom_type, "VELOCITY_FRAME_NED"))

    raw_records: list[RawVehicleOdometry] = []
    timing_mapping: dict[int, float] = {}
    timing_count = 0
    timing_inserted_count = 0
    pose_frame_distribution: dict[int, int] = {}
    velocity_frame_distribution: dict[int, int] = {}
    reset_counter_distribution: dict[int, int] = {}
    qualities: list[float] = []
    variance_n: list[float] = []
    variance_e: list[float] = []
    variance_d: list[float] = []
    nonfinite_position_count = 0
    nonfinite_velocity_count = 0

    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == ODOMETRY_TIMING_TOPIC:
            timing_count += 1
            sample_timestamp_us, sample_time_s, history_inserted = _parse_timing_mapping(message.data)
            if history_inserted:
                timing_inserted_count += 1
                _insert_mapping(timing_mapping, sample_timestamp_us, sample_time_s)
            continue

        sample_timestamp_us = int(message.timestamp_sample or message.timestamp)
        pose_frame = int(message.pose_frame)
        velocity_frame = int(message.velocity_frame)
        position = tuple(float(value) for value in message.position)
        velocity = tuple(float(value) for value in message.velocity)
        variance = tuple(float(value) for value in message.velocity_variance)
        reset_counter = int(message.reset_counter)
        quality = int(message.quality)
        pose_frame_distribution[pose_frame] = pose_frame_distribution.get(pose_frame, 0) + 1
        velocity_frame_distribution[velocity_frame] = velocity_frame_distribution.get(velocity_frame, 0) + 1
        reset_counter_distribution[reset_counter] = reset_counter_distribution.get(reset_counter, 0) + 1
        qualities.append(float(quality))
        if _finite_vector(variance):
            variance_n.append(variance[0])
            variance_e.append(variance[1])
            variance_d.append(variance[2])
        if not _finite_vector(position):
            nonfinite_position_count += 1
        if not _finite_vector(velocity):
            nonfinite_velocity_count += 1
        raw_records.append(
            RawVehicleOdometry(
                sample_timestamp_us,
                pose_frame,
                position,  # type: ignore[arg-type]
                velocity_frame,
                velocity,  # type: ignore[arg-type]
                variance,  # type: ignore[arg-type]
                reset_counter,
                quality,
            )
        )

    mapped_samples: list[MappedVelocitySample] = []
    unmapped_count = 0
    invalid_pose_frame_count = 0
    invalid_velocity_frame_count = 0
    mapped_position_eligible_count = 0
    for record in raw_records:
        mapped_time = timing_mapping.get(record.sample_timestamp_us)
        if mapped_time is None:
            unmapped_count += 1
            continue
        if record.pose_frame != pose_frame_ned:
            invalid_pose_frame_count += 1
            continue
        if not _finite_vector(record.position):
            continue
        mapped_position_eligible_count += 1
        if record.velocity_frame != velocity_frame_ned:
            invalid_velocity_frame_count += 1
            continue
        if not _finite_vector(record.velocity):
            continue
        mapped_samples.append(
            MappedVelocitySample(
                mapped_time,
                record.sample_timestamp_us,
                record.velocity,
                record.velocity_variance,
                record.reset_counter,
                record.quality,
            )
        )

    deduplicated = deduplicate_velocity_samples(mapped_samples)
    return {
        "samples": deduplicated,
        "raw_vehicle_odometry_count": len(raw_records),
        "raw_odometry_timing_count": timing_count,
        "history_inserted_timing_count": timing_inserted_count,
        "mapped_sample_timestamp_count": len(timing_mapping),
        "mapped_position_eligible_count": mapped_position_eligible_count,
        "mapped_velocity_eligible_count": len(deduplicated),
        "unmapped_vehicle_odometry_count": unmapped_count,
        "invalid_pose_frame_count": invalid_pose_frame_count,
        "invalid_velocity_frame_count": invalid_velocity_frame_count,
        "nonfinite_position_count": nonfinite_position_count,
        "nonfinite_velocity_count": nonfinite_velocity_count,
        "pose_frame_distribution": {str(key): value for key, value in sorted(pose_frame_distribution.items())},
        "velocity_frame_distribution": {str(key): value for key, value in sorted(velocity_frame_distribution.items())},
        "reset_counter_distribution": {str(key): value for key, value in sorted(reset_counter_distribution.items())},
        "quality": numeric_summary(qualities),
        "velocity_variance_n": numeric_summary(variance_n),
        "velocity_variance_e": numeric_summary(variance_e),
        "velocity_variance_d": numeric_summary(variance_d),
    }


def interpolate_velocity(samples: Sequence[MappedVelocitySample], time_s: float) -> Vector3 | None:
    if not samples or time_s < samples[0].sample_time_s or time_s > samples[-1].sample_time_s:
        return None
    times = [sample.sample_time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].sample_time_s - time_s) <= DUPLICATE_TIME_TOLERANCE_S:
        return samples[upper].velocity_ned_mps
    if upper <= 0 or upper >= len(samples):
        return None
    first = samples[upper - 1]
    second = samples[upper]
    span = second.sample_time_s - first.sample_time_s
    if span <= 0.0:
        return None
    ratio = (time_s - first.sample_time_s) / span
    return tuple(
        first.velocity_ned_mps[index]
        + ratio * (second.velocity_ned_mps[index] - first.velocity_ned_mps[index])
        for index in range(3)
    )  # type: ignore[return-value]


def integrate_piecewise_linear_velocity(
    samples: Sequence[MappedVelocitySample], start_s: float, end_s: float
) -> Vector3 | None:
    if end_s <= start_s or not samples:
        return None
    start_velocity = interpolate_velocity(samples, start_s)
    end_velocity = interpolate_velocity(samples, end_s)
    if start_velocity is None or end_velocity is None:
        return None
    knots: list[tuple[float, Vector3]] = [(start_s, start_velocity)]
    for sample in samples:
        if start_s < sample.sample_time_s < end_s:
            knots.append((sample.sample_time_s, sample.velocity_ned_mps))
    knots.append((end_s, end_velocity))
    knots.sort(key=lambda item: item[0])
    displacement = [0.0, 0.0, 0.0]
    for (first_time, first_velocity), (second_time, second_velocity) in zip(knots, knots[1:]):
        dt = second_time - first_time
        if dt <= 0.0:
            return None
        for index in range(3):
            displacement[index] += 0.5 * (first_velocity[index] + second_velocity[index]) * dt
    return tuple(displacement)  # type: ignore[return-value]


def generate_position_interval_average_source(
    image_times_s: Sequence[float], position_odometry: Sequence[OdomSample]
) -> dict[float, VectorCandidate]:
    candidates: dict[float, VectorCandidate] = {}
    for time_s in image_times_s:
        previous = interpolate_vehicle_odometry(position_odometry, time_s - MOTION_WINDOW_S)
        current = interpolate_vehicle_odometry(position_odometry, time_s)
        if previous is None or current is None:
            continue
        value = tuple(
            (current.position_ned[index] - previous.position_ned[index]) / MOTION_WINDOW_S
            for index in range(3)
        )
        candidates[time_s] = VectorCandidate(time_s, value)  # type: ignore[arg-type]
    return candidates


def generate_integrated_velocity_interval_average_source(
    image_times_s: Sequence[float], velocity_samples: Sequence[MappedVelocitySample]
) -> dict[float, VectorCandidate]:
    candidates: dict[float, VectorCandidate] = {}
    for time_s in image_times_s:
        displacement = integrate_piecewise_linear_velocity(
            velocity_samples, time_s - MOTION_WINDOW_S, time_s
        )
        if displacement is None:
            continue
        value = tuple(component / MOTION_WINDOW_S for component in displacement)
        candidates[time_s] = VectorCandidate(time_s, value)  # type: ignore[arg-type]
    return candidates


def ground_truth_interval_average(
    uav_truth: Sequence[GroundTruthPose], time_s: float
) -> Vector3 | None:
    previous = interpolate_ground_truth_pose(uav_truth, time_s - MOTION_WINDOW_S)
    current = interpolate_ground_truth_pose(uav_truth, time_s)
    if previous is None or current is None:
        return None
    return tuple(
        (current.position_ned[index] - previous.position_ned[index]) / MOTION_WINDOW_S
        for index in range(3)
    )  # type: ignore[return-value]


def score_vector_source(
    candidates: dict[float, VectorCandidate],
    uav_truth: Sequence[GroundTruthPose],
    eligible_origin_count: int,
) -> dict[str, Any]:
    horizontal_errors: list[float] = []
    n_errors: list[float] = []
    e_errors: list[float] = []
    gt_missing_count = 0
    for time_s in sorted(candidates):
        actual = ground_truth_interval_average(uav_truth, time_s)
        if actual is None:
            gt_missing_count += 1
            continue
        candidate = candidates[time_s].value
        n_error = candidate[0] - actual[0]
        e_error = candidate[1] - actual[1]
        n_errors.append(n_error)
        e_errors.append(e_error)
        horizontal_errors.append(math.hypot(n_error, e_error))
    horizontal = numeric_summary(horizontal_errors)
    return {
        "candidate_count": len(candidates),
        "scored_count": len(horizontal_errors),
        "eligible_origin_count": eligible_origin_count,
        "coverage": len(candidates) / eligible_origin_count if eligible_origin_count else 0.0,
        "gt_missing_count": gt_missing_count,
        "horizontal_vector_error_mps": horizontal,
        "horizontal_vector_rmse_mps": horizontal["rmse"],
        "horizontal_vector_p95_mps": horizontal["p95"],
        "north_signed_error_mps": numeric_summary(n_errors),
        "east_signed_error_mps": numeric_summary(e_errors),
    }


def runtime_source_disagreement(
    p0: dict[float, VectorCandidate], v0: dict[float, VectorCandidate]
) -> dict[str, Any]:
    common = sorted(set(p0) & set(v0))
    errors = [
        math.hypot(
            p0[time_s].value[0] - v0[time_s].value[0],
            p0[time_s].value[1] - v0[time_s].value[1],
        )
        for time_s in common
    ]
    return {"common_origin_count": len(common), "horizontal_disagreement_mps": numeric_summary(errors)}


def p0_provenance_pass(p0_rmse_mps: float | None) -> bool:
    return bool(
        p0_rmse_mps is not None
        and abs(float(p0_rmse_mps) - P0_REFERENCE_RMSE_MPS)
        <= P0_REPRODUCTION_TOLERANCE_MPS + 1.0e-12
    )


def classify_source_consistency(
    p0_rmse_mps: float | None,
    v0_coverage: float,
    v0_rmse_mps: float | None,
    v0_p95_mps: float | None,
) -> str:
    if not p0_provenance_pass(p0_rmse_mps):
        return BOTH_LIMITED
    if p0_rmse_mps is None or p0_rmse_mps <= 0.0 or v0_rmse_mps is None or v0_p95_mps is None:
        return BOTH_LIMITED
    ratio = float(v0_rmse_mps) / float(p0_rmse_mps)
    coverage_pass = v0_coverage >= V0_COVERAGE_GATE - 1.0e-12
    ratio_pass = ratio <= V0_RATIO_GATE + 1.0e-12
    if not coverage_pass or not ratio_pass:
        return BOTH_LIMITED
    absolute_pass = (
        float(v0_rmse_mps) <= V0_RMSE_GATE_MPS + 1.0e-12
        and float(v0_p95_mps) <= V0_P95_GATE_MPS + 1.0e-12
    )
    return SUPPORTED if absolute_pass else PARTIAL


def evaluate(episode_root: Path) -> dict[str, Any]:
    frame_source = load_corner_frames(episode_root)
    image_times_s = [frame.sample_time_s for frame in frame_source["frames"]]

    # P0 intentionally reuses the exact runtime-support position trajectory from the raw-image path.
    _camera_info, position_odometry, position_runtime_counts = load_runtime_support(episode_root)
    velocity_support = load_mapped_velocity_support(episode_root)

    p0_candidates = generate_position_interval_average_source(image_times_s, position_odometry)
    v0_candidates = generate_integrated_velocity_interval_average_source(
        image_times_s, velocity_support["samples"]
    )

    # GT is loaded only after both runtime-observable candidate sequences are complete.
    _deck_truth, uav_truth = load_pose_oracles(episode_root)
    eligible_count = len(image_times_s)
    p0_score = score_vector_source(p0_candidates, uav_truth, eligible_count)
    v0_score = score_vector_source(v0_candidates, uav_truth, eligible_count)
    p0_rmse = p0_score["horizontal_vector_rmse_mps"]
    v0_rmse = v0_score["horizontal_vector_rmse_mps"]
    v0_p95 = v0_score["horizontal_vector_p95_mps"]
    ratio = (
        float(v0_rmse) / float(p0_rmse)
        if p0_rmse is not None and float(p0_rmse) > 0.0 and v0_rmse is not None
        else None
    )
    conclusion = classify_source_consistency(
        p0_rmse,
        float(v0_score["coverage"]),
        v0_rmse,
        v0_p95,
    )
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "ground_truth_usage": "loaded only after complete P0/V0 runtime source generation; offline scoring only",
        "held_out_accessed": False,
        "frozen_parameters": {
            "motion_window_s": MOTION_WINDOW_S,
            "p0_reference_rmse_mps": P0_REFERENCE_RMSE_MPS,
            "p0_reproduction_tolerance_mps": P0_REPRODUCTION_TOLERANCE_MPS,
            "v0_coverage_gate": V0_COVERAGE_GATE,
            "v0_rmse_gate_mps": V0_RMSE_GATE_MPS,
            "v0_p95_gate_mps": V0_P95_GATE_MPS,
            "v0_ratio_gate": V0_RATIO_GATE,
        },
        "raw_image_cohort": {
            "raw_image_count": frame_source["raw_image_count"],
            "eligible_origin_count": eligible_count,
            "camera_info_missing_count": frame_source["camera_info_missing_count"],
            "vehicle_odometry_missing_count": frame_source["vehicle_odometry_missing_count"],
            "board_observation_or_init_missing_count": frame_source[
                "board_observation_or_init_missing_count"
            ],
        },
        "position_runtime_support_topic_counts": position_runtime_counts,
        "vehicle_odometry_velocity_provenance": {
            key: value for key, value in velocity_support.items() if key != "samples"
        },
        "P0_position_interval_average": {
            **p0_score,
            "provenance_reproduction_pass": p0_provenance_pass(p0_rmse),
            "reference_abs_error_mps": (
                abs(float(p0_rmse) - P0_REFERENCE_RMSE_MPS) if p0_rmse is not None else None
            ),
        },
        "V0_integrated_velocity_interval_average": v0_score,
        "P0_vs_V0_runtime_only": runtime_source_disagreement(p0_candidates, v0_candidates),
        "classification_inputs": {
            "p0_rmse_mps": p0_rmse,
            "v0_rmse_mps": v0_rmse,
            "v0_p95_mps": v0_p95,
            "v0_coverage": v0_score["coverage"],
            "v0_to_p0_rmse_ratio": ratio,
        },
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(args.episode), indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
