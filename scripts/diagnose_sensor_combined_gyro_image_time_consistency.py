#!/usr/bin/env python3
"""Diagnose SensorCombined gyro native-time versus image-time provenance consistency."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

from diagnose_vehicle_odometry_translational_motion_source_consistency import _parse_timing_mapping
from diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle import generate_b0_runtime_windows
from evaluate_deck_motion_shadow import load_ros_modules, resolve_bag_uri
from evaluate_raw_image_multiframe_planar_board_twist import numeric_summary
from replay_deck_motion_estimator import ODOMETRY_TIMING_TOPIC

SENSOR_COMBINED_TOPIC = "/fmu/out/sensor_combined"
FLOAT_INTERVAL_TOLERANCE_US = 2.0
MIN_MAPPING_COVERAGE = 0.99
MIN_NATIVE_WINDOW_COVERAGE = 0.99
DOMINANCE_FRACTION = 0.80

PROVENANCE_INVALID = "SENSOR_COMBINED_GYRO_IMAGE_TIME_DIAGNOSIS_PROVENANCE_INVALID"
NATIVE_STREAM_GAP_DOMINANT = "SENSOR_COMBINED_GYRO_NATIVE_STREAM_GAP_DOMINANT"
ANCHOR_MAPPING_DOMINANT = (
    "SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED"
)
NATIVE_QUERY_MIXED = "SENSOR_COMBINED_GYRO_NATIVE_QUERY_SUPPORTED_MAPPING_CAUSE_MIXED"
UNRESOLVED = "SENSOR_COMBINED_GYRO_IMAGE_TIME_CONSISTENCY_UNRESOLVED"


@dataclass(frozen=True)
class TimingAnchor:
    px4_timestamp_us: int
    mapped_time_s: float


@dataclass(frozen=True)
class NativeGyroInterval:
    start_us: float
    end_us: float
    integral_dt_us: int
    calibration_count: int


@dataclass(frozen=True)
class MappedGyroInterval:
    start_s: float
    end_s: float
    native_start_us: float
    native_end_us: float
    anchor_index: int
    calibration_count: int


def deduplicate_timing_anchors(anchors: Sequence[TimingAnchor]) -> list[TimingAnchor]:
    ordered = sorted(anchors, key=lambda item: (item.px4_timestamp_us, item.mapped_time_s))
    result: list[TimingAnchor] = []
    for item in ordered:
        if not result or item.px4_timestamp_us != result[-1].px4_timestamp_us:
            result.append(item)
            continue
        if abs(item.mapped_time_s - result[-1].mapped_time_s) > 1.0e-9:
            raise ValueError("conflicting mapped time for duplicate PX4 timing anchor")
    return result


def timing_anchor_monotonicity(anchors: Sequence[TimingAnchor]) -> dict[str, int]:
    px4_violations = 0
    mapped_violations = 0
    for first, second in zip(anchors, anchors[1:]):
        if second.px4_timestamp_us <= first.px4_timestamp_us:
            px4_violations += 1
        if second.mapped_time_s <= first.mapped_time_s:
            mapped_violations += 1
    return {
        "px4_timestamp_monotonicity_violation_count": px4_violations,
        "mapped_time_monotonicity_violation_count": mapped_violations,
    }


def _anchor_index_by_px4(px4_timestamp_us: float, anchors: Sequence[TimingAnchor]) -> int | None:
    if not anchors or not math.isfinite(px4_timestamp_us):
        return None
    timestamps = [item.px4_timestamp_us for item in anchors]
    index = bisect.bisect_right(timestamps, px4_timestamp_us) - 1
    return index if index >= 0 else None


def _anchor_index_by_mapped_time(mapped_time_s: float, anchors: Sequence[TimingAnchor]) -> int | None:
    if not anchors or not math.isfinite(mapped_time_s):
        return None
    times = [item.mapped_time_s for item in anchors]
    index = bisect.bisect_right(times, mapped_time_s) - 1
    return index if index >= 0 else None


def map_px4_timestamp_to_ros_time(
    px4_timestamp_us: float,
    anchors: Sequence[TimingAnchor],
) -> tuple[float, int] | None:
    index = _anchor_index_by_px4(px4_timestamp_us, anchors)
    if index is None:
        return None
    anchor = anchors[index]
    return anchor.mapped_time_s + (px4_timestamp_us - anchor.px4_timestamp_us) * 1.0e-6, index


def map_ros_query_to_px4_timestamp(
    mapped_time_s: float,
    anchors: Sequence[TimingAnchor],
) -> tuple[float, int] | None:
    index = _anchor_index_by_mapped_time(mapped_time_s, anchors)
    if index is None:
        return None
    anchor = anchors[index]
    return anchor.px4_timestamp_us + (mapped_time_s - anchor.mapped_time_s) * 1.0e6, index


def build_native_gyro_intervals(
    records: Sequence[tuple[int, int, int]],
) -> list[NativeGyroInterval]:
    intervals = [
        NativeGyroInterval(
            float(timestamp_us - integral_dt_us),
            float(timestamp_us),
            int(integral_dt_us),
            int(calibration_count),
        )
        for timestamp_us, integral_dt_us, calibration_count in records
        if timestamp_us > 0 and integral_dt_us > 0
    ]
    intervals.sort(key=lambda item: (item.end_us, item.start_us))
    return intervals


def build_independently_mapped_intervals(
    intervals: Sequence[NativeGyroInterval],
    anchors: Sequence[TimingAnchor],
) -> tuple[list[MappedGyroInterval], int]:
    mapped: list[MappedGyroInterval] = []
    unsupported = 0
    for item in intervals:
        mapped_endpoint = map_px4_timestamp_to_ros_time(item.end_us, anchors)
        if mapped_endpoint is None:
            unsupported += 1
            continue
        end_s, anchor_index = mapped_endpoint
        mapped.append(
            MappedGyroInterval(
                end_s - item.integral_dt_us * 1.0e-6,
                end_s,
                item.start_us,
                item.end_us,
                anchor_index,
                item.calibration_count,
            )
        )
    mapped.sort(key=lambda item: (item.end_s, item.native_end_us))
    return mapped, unsupported


def interval_gap_statistics_native(
    intervals: Sequence[NativeGyroInterval],
) -> dict[str, Any]:
    gaps: list[float] = []
    overlaps: list[float] = []
    continuous = 0
    for first, second in zip(intervals, intervals[1:]):
        signed = second.start_us - first.end_us
        if signed > FLOAT_INTERVAL_TOLERANCE_US:
            gaps.append(signed)
        elif signed < -FLOAT_INTERVAL_TOLERANCE_US:
            overlaps.append(-signed)
        else:
            continuous += 1
    return {
        "pair_count": max(0, len(intervals) - 1),
        "continuous_within_tolerance_count": continuous,
        "positive_gap_count": len(gaps),
        "positive_gap_us": numeric_summary(gaps),
        "overlap_count": len(overlaps),
        "overlap_us": numeric_summary(overlaps),
    }


def interval_gap_statistics_mapped(
    intervals: Sequence[MappedGyroInterval],
) -> dict[str, Any]:
    gaps_us: list[float] = []
    overlaps_us: list[float] = []
    continuous = 0
    mapped_positive_gap_count = 0
    native_gap_attribution_count = 0
    anchor_jump_attribution_count = 0
    anchor_change_gap_count = 0
    same_anchor_gap_count = 0
    for first, second in zip(intervals, intervals[1:]):
        signed_us = (second.start_s - first.end_s) * 1.0e6
        if signed_us > FLOAT_INTERVAL_TOLERANCE_US:
            mapped_positive_gap_count += 1
            gaps_us.append(signed_us)
            native_signed_us = second.native_start_us - first.native_end_us
            if native_signed_us > FLOAT_INTERVAL_TOLERANCE_US:
                native_gap_attribution_count += 1
            else:
                anchor_jump_attribution_count += 1
            if second.anchor_index != first.anchor_index:
                anchor_change_gap_count += 1
            else:
                same_anchor_gap_count += 1
        elif signed_us < -FLOAT_INTERVAL_TOLERANCE_US:
            overlaps_us.append(-signed_us)
        else:
            continuous += 1
    native_fraction = (
        native_gap_attribution_count / mapped_positive_gap_count
        if mapped_positive_gap_count
        else 0.0
    )
    anchor_fraction = (
        anchor_jump_attribution_count / mapped_positive_gap_count
        if mapped_positive_gap_count
        else 0.0
    )
    return {
        "pair_count": max(0, len(intervals) - 1),
        "continuous_within_tolerance_count": continuous,
        "positive_gap_count": mapped_positive_gap_count,
        "positive_gap_us": numeric_summary(gaps_us),
        "overlap_count": len(overlaps_us),
        "overlap_us": numeric_summary(overlaps_us),
        "native_gap_attribution_count": native_gap_attribution_count,
        "anchor_jump_attribution_count": anchor_jump_attribution_count,
        "native_gap_attribution_fraction": native_fraction,
        "anchor_jump_attribution_fraction": anchor_fraction,
        "anchor_change_positive_gap_count": anchor_change_gap_count,
        "same_anchor_positive_gap_count": same_anchor_gap_count,
    }


def continuous_native_support(
    intervals: Sequence[NativeGyroInterval],
    start_us: float,
    end_us: float,
) -> tuple[bool, str | None]:
    if not math.isfinite(start_us) or not math.isfinite(end_us) or end_us < start_us:
        return False, "invalid_query"
    if abs(end_us - start_us) <= FLOAT_INTERVAL_TOLERANCE_US:
        return True, None
    relevant = [
        item
        for item in intervals
        if item.end_us > start_us - FLOAT_INTERVAL_TOLERANCE_US
        and item.start_us < end_us + FLOAT_INTERVAL_TOLERANCE_US
    ]
    if not relevant:
        return False, "support_gap"
    calibration: int | None = None
    cursor = start_us
    for item in relevant:
        if item.end_us <= cursor + FLOAT_INTERVAL_TOLERANCE_US:
            continue
        if item.start_us > cursor + FLOAT_INTERVAL_TOLERANCE_US:
            return False, "support_gap"
        if calibration is None:
            calibration = item.calibration_count
        elif item.calibration_count != calibration:
            return False, "calibration_change"
        cursor = max(cursor, min(end_us, item.end_us))
        if cursor >= end_us - FLOAT_INTERVAL_TOLERANCE_US:
            return True, None
    return False, "support_gap"


def anchor_diagnostics(anchors: Sequence[TimingAnchor]) -> dict[str, Any]:
    offsets = [
        item.mapped_time_s - item.px4_timestamp_us * 1.0e-6
        for item in anchors
    ]
    delta_offsets = [
        (second.mapped_time_s - first.mapped_time_s)
        - (second.px4_timestamp_us - first.px4_timestamp_us) * 1.0e-6
        for first, second in zip(anchors, anchors[1:])
    ]
    native_periods = [
        (second.px4_timestamp_us - first.px4_timestamp_us) * 1.0e-6
        for first, second in zip(anchors, anchors[1:])
    ]
    mapped_periods = [
        second.mapped_time_s - first.mapped_time_s
        for first, second in zip(anchors, anchors[1:])
    ]
    monotonicity = timing_anchor_monotonicity(anchors)
    offset_summary = numeric_summary(offsets)
    return {
        "count": len(anchors),
        "clock_offset_s": offset_summary,
        "clock_offset_range_s": (
            max(offsets) - min(offsets) if offsets else None
        ),
        "delta_clock_offset_s": numeric_summary(delta_offsets),
        "delta_clock_offset_max_abs_s": max((abs(value) for value in delta_offsets), default=None),
        "native_anchor_period_s": numeric_summary(native_periods),
        "mapped_anchor_period_s": numeric_summary(mapped_periods),
        "mapped_minus_native_anchor_delta_s": numeric_summary(delta_offsets),
        **monotonicity,
    }


def load_time_provenance(episode_root: Path) -> dict[str, Any]:
    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {ODOMETRY_TIMING_TOPIC, SENSOR_COMBINED_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing time-consistency topics: " + ", ".join(sorted(missing)))
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    anchors_raw: list[TimingAnchor] = []
    gyro_records: list[tuple[int, int, int]] = []
    timing_count = 0
    history_inserted_count = 0
    sensor_count = 0
    nonpositive_timestamp_count = 0
    nonfinite_gyro_count = 0
    invalid_integral_dt_count = 0
    clipping_count = 0
    calibration_distribution: dict[int, int] = {}

    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == ODOMETRY_TIMING_TOPIC:
            timing_count += 1
            sample_timestamp_us, sample_time_s, history_inserted = _parse_timing_mapping(message.data)
            if history_inserted:
                history_inserted_count += 1
                anchors_raw.append(TimingAnchor(sample_timestamp_us, sample_time_s))
            continue

        sensor_count += 1
        timestamp_us = int(message.timestamp)
        integral_dt_us = int(message.gyro_integral_dt)
        gyro = tuple(float(value) for value in message.gyro_rad)
        clipping = int(message.gyro_clipping)
        calibration = int(message.gyro_calibration_count)
        calibration_distribution[calibration] = calibration_distribution.get(calibration, 0) + 1
        if timestamp_us <= 0:
            nonpositive_timestamp_count += 1
        if len(gyro) != 3 or not all(math.isfinite(value) for value in gyro):
            nonfinite_gyro_count += 1
        if integral_dt_us <= 0:
            invalid_integral_dt_count += 1
        if clipping != 0:
            clipping_count += 1
        if timestamp_us > 0 and integral_dt_us > 0 and len(gyro) == 3 and all(math.isfinite(value) for value in gyro):
            gyro_records.append((timestamp_us, integral_dt_us, calibration))

    anchors = deduplicate_timing_anchors(anchors_raw)
    native_intervals = build_native_gyro_intervals(gyro_records)
    mapped_intervals, before_anchor_count = build_independently_mapped_intervals(native_intervals, anchors)
    native_timestamp_violations = sum(
        1
        for first, second in zip(native_intervals, native_intervals[1:])
        if second.end_us <= first.end_us
    )
    return {
        "anchors": anchors,
        "native_intervals": native_intervals,
        "mapped_intervals": mapped_intervals,
        "raw_odometry_timing_count": timing_count,
        "history_inserted_timing_count": history_inserted_count,
        "raw_sensor_combined_count": sensor_count,
        "nonpositive_sensor_timestamp_count": nonpositive_timestamp_count,
        "nonfinite_gyro_count": nonfinite_gyro_count,
        "invalid_integral_dt_count": invalid_integral_dt_count,
        "gyro_clipping_count": clipping_count,
        "calibration_count_distribution": {
            str(key): value for key, value in sorted(calibration_distribution.items())
        },
        "mapped_interval_before_anchor_count": before_anchor_count,
        "native_timestamp_monotonicity_violation_count": native_timestamp_violations,
    }


def query_native_coverage(
    runtime_windows: Sequence[Any],
    anchors: Sequence[TimingAnchor],
    native_intervals: Sequence[NativeGyroInterval],
) -> dict[str, Any]:
    total_queries = 0
    mapped_queries = 0
    total_windows = len(runtime_windows)
    supported_windows = 0
    mapping_failed_windows = 0
    support_gap_windows = 0
    calibration_change_windows = 0
    invalid_query_windows = 0
    anchor_indices: list[int] = []

    for item in runtime_windows:
        mapped_frame_queries: list[float] = []
        window_mapping_failed = False
        for frame in item.frames:
            total_queries += 1
            mapped = map_ros_query_to_px4_timestamp(frame.sample_time_s, anchors)
            if mapped is None:
                window_mapping_failed = True
                continue
            px4_query_us, anchor_index = mapped
            if not math.isfinite(px4_query_us) or px4_query_us <= 0:
                window_mapping_failed = True
                continue
            mapped_queries += 1
            mapped_frame_queries.append(px4_query_us)
            anchor_indices.append(anchor_index)
        if window_mapping_failed or len(mapped_frame_queries) != len(item.frames):
            mapping_failed_windows += 1
            continue
        start_us = min(mapped_frame_queries)
        end_us = mapped_frame_queries[-1]
        supported, reason = continuous_native_support(native_intervals, start_us, end_us)
        if supported:
            supported_windows += 1
        elif reason == "support_gap":
            support_gap_windows += 1
        elif reason == "calibration_change":
            calibration_change_windows += 1
        else:
            invalid_query_windows += 1

    query_mapping_coverage = mapped_queries / total_queries if total_queries else 0.0
    window_coverage = supported_windows / total_windows if total_windows else 0.0
    return {
        "total_frame_query_count": total_queries,
        "mapped_frame_query_count": mapped_queries,
        "query_mapping_coverage": query_mapping_coverage,
        "runtime_window_count": total_windows,
        "native_supported_window_count": supported_windows,
        "native_window_coverage": window_coverage,
        "mapping_failed_window_count": mapping_failed_windows,
        "native_support_gap_window_count": support_gap_windows,
        "calibration_change_window_count": calibration_change_windows,
        "invalid_query_window_count": invalid_query_windows,
        "query_anchor_index_min": min(anchor_indices) if anchor_indices else None,
        "query_anchor_index_max": max(anchor_indices) if anchor_indices else None,
    }


def classify_time_consistency(
    basic_provenance_pass: bool,
    native_window_coverage: float,
    query_mapping_coverage: float,
    native_gap_fraction: float,
    anchor_jump_fraction: float,
) -> str:
    if not basic_provenance_pass:
        return PROVENANCE_INVALID
    native_supported = (
        native_window_coverage >= MIN_NATIVE_WINDOW_COVERAGE - 1.0e-12
        and query_mapping_coverage >= MIN_MAPPING_COVERAGE - 1.0e-12
    )
    if not native_supported and native_gap_fraction >= DOMINANCE_FRACTION - 1.0e-12:
        return NATIVE_STREAM_GAP_DOMINANT
    if native_supported and anchor_jump_fraction >= DOMINANCE_FRACTION - 1.0e-12:
        return ANCHOR_MAPPING_DOMINANT
    if native_supported:
        return NATIVE_QUERY_MIXED
    return UNRESOLVED


def evaluate(episode_root: Path) -> dict[str, Any]:
    provenance = load_time_provenance(episode_root)
    p0 = generate_b0_runtime_windows(episode_root)
    anchors: list[TimingAnchor] = provenance["anchors"]
    native_intervals: list[NativeGyroInterval] = provenance["native_intervals"]
    mapped_intervals: list[MappedGyroInterval] = provenance["mapped_intervals"]

    anchor_stats = anchor_diagnostics(anchors)
    native_stats = interval_gap_statistics_native(native_intervals)
    mapped_stats = interval_gap_statistics_mapped(mapped_intervals)
    query_stats = query_native_coverage(p0["windows"], anchors, native_intervals)

    basic_provenance_pass = bool(
        len(anchors) > 0
        and len(native_intervals) > 0
        and anchor_stats["px4_timestamp_monotonicity_violation_count"] == 0
        and anchor_stats["mapped_time_monotonicity_violation_count"] == 0
        and provenance["native_timestamp_monotonicity_violation_count"] == 0
        and provenance["nonpositive_sensor_timestamp_count"] == 0
        and provenance["nonfinite_gyro_count"] == 0
        and provenance["invalid_integral_dt_count"] == 0
        and provenance["gyro_clipping_count"] == 0
    )
    conclusion = classify_time_consistency(
        basic_provenance_pass,
        float(query_stats["native_window_coverage"]),
        float(query_stats["query_mapping_coverage"]),
        float(mapped_stats["native_gap_attribution_fraction"]),
        float(mapped_stats["anchor_jump_attribution_fraction"]),
    )

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_thresholds": {
            "float_interval_tolerance_us": FLOAT_INTERVAL_TOLERANCE_US,
            "minimum_mapping_coverage": MIN_MAPPING_COVERAGE,
            "minimum_native_window_coverage": MIN_NATIVE_WINDOW_COVERAGE,
            "dominance_fraction": DOMINANCE_FRACTION,
        },
        "raw_provenance": {
            key: value
            for key, value in provenance.items()
            if key not in ("anchors", "native_intervals", "mapped_intervals")
        },
        "anchor_diagnostics": anchor_stats,
        "native_interval_diagnostics": native_stats,
        "mapped_interval_diagnostics": mapped_stats,
        "p0_runtime_provenance": {key: value for key, value in p0.items() if key != "windows"},
        "image_query_native_coverage": query_stats,
        "basic_provenance_pass": basic_provenance_pass,
        "ground_truth_accessed": False,
        "attitude_integration_accessed": False,
        "ca_solver_accessed": False,
        "held_out_accessed": False,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] == PROVENANCE_INVALID else 0


if __name__ == "__main__":
    raise SystemExit(main())
