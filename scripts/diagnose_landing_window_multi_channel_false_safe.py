#!/usr/bin/env python3
"""Offline causal diagnosis of Landing Window HorizontalError/RelativeSpeed false-safe behavior.

This script never changes production control. Ground Truth is used only to score and
attribute already-recorded WAIT_LANDING_WINDOW samples from frozen bags.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import statistics
import subprocess
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

from analyze_causal_relative_velocity_innovation_lead import load_replay_events
from analyze_prediction_informed_reference_lag import WAIT_STATE
from diagnose_landing_window_baseline_false_open_reproducibility import (
    HORIZONTAL_ERROR_BIT,
    RELATIVE_SPEED_BIT,
    MpcSample,
    config_comparison,
    load_episode_trace,
    nearest_scalar,
    percentile,
    samples_in_receipt_window,
    summary,
)
from dynamic_physical_truth import load_physical_truth
from evaluate_deck_motion_shadow import WORLD_ORIGIN, finite, load_ros_modules
from evaluate_fixed_lag_landing_window_relative_speed_veto import evaluate_bag as evaluate_veto_bag
from evaluate_horizontal_tracking import GeodeticPosition, world_enu_to_local_ned

DECK_ODOMETRY_TOPIC = "/landing/estimated_deck_odometry"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
ENTER_HORIZONTAL_ERROR_M = 0.15
ENTER_RELATIVE_SPEED_MPS = 0.15
REQUIRED_DWELL_S = 1.0
PAIR_TOLERANCE_S = 0.03
MAX_INTERVAL_GAP_S = 0.10
DOMINANCE_MEDIAN_RATIO = 1.5
DOMINANCE_SAMPLE_FRACTION = 0.70
COMMON_PHASE_MIN_INTERVAL_S = 0.50

TRUE_SAFE = "TRUE_SAFE"
FALSE_SAFE = "FALSE_SAFE"
FALSE_REJECT = "FALSE_REJECT"
TRUE_REJECT = "TRUE_REJECT"

CLASS_COMMON = "TARGET_STATE_ESTIMATOR_COMMON_PHASE_ERROR"
CLASS_VELOCITY = "TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR"
CLASS_UAV = "PX4_UAV_LOCAL_STATE_DOMINANT"
CLASS_MIXED = "MIXED_DECK_AND_UAV_STATE_ERROR"
CLASS_INSUFFICIENT = "INSUFFICIENT_MULTI_CHANNEL_FALSE_SAFE_EVIDENCE"


@dataclass(frozen=True)
class TimedDeckState:
    time_s: float
    position_n: float
    position_e: float
    velocity_n: float
    velocity_e: float
    pose_cov_xx: float
    pose_cov_xy: float
    pose_cov_yy: float
    twist_cov_xx: float
    twist_cov_xy: float
    twist_cov_yy: float


@dataclass(frozen=True)
class TimedUavState:
    time_s: float
    position_n: float
    position_e: float
    velocity_n: float
    velocity_e: float


@dataclass(frozen=True)
class SourceAttribution:
    time_s: float
    deck_position_error_m: float
    uav_position_error_m: float
    position_reconstruction_error_m: float
    deck_velocity_error_mps: float
    uav_velocity_error_mps: float
    velocity_reconstruction_error_mps: float
    pose_sigma_m: float | None
    twist_sigma_mps: float | None
    pose_normalized_error: float | None
    twist_normalized_error: float | None


@dataclass(frozen=True)
class ChannelRow:
    time_s: float
    position_label: str
    velocity_label: str
    reject_mask: int
    position_cosine: float | None
    velocity_cosine: float | None
    online_error_m: float
    truth_error_m: float
    online_speed_mps: float
    truth_speed_mps: float


def channel_label(online_value: float, truth_value: float, threshold: float) -> str:
    if not finite((online_value, truth_value, threshold)) or threshold < 0.0:
        raise ValueError("channel label requires finite nonnegative values")
    online_safe = online_value <= threshold
    truth_safe = truth_value <= threshold
    if online_safe and truth_safe:
        return TRUE_SAFE
    if online_safe and not truth_safe:
        return FALSE_SAFE
    if not online_safe and truth_safe:
        return FALSE_REJECT
    return TRUE_REJECT


def vector_cosine(ax: float, ay: float, bx: float, by: float) -> float | None:
    an = math.hypot(ax, ay)
    bn = math.hypot(bx, by)
    if an <= 1.0e-9 or bn <= 1.0e-9:
        return None
    return (ax * bx + ay * by) / (an * bn)


def nearest_by_time(samples: Sequence[Any], time_s: float) -> Any | None:
    if not samples:
        return None
    times = [float(sample.time_s) for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    candidates = []
    if upper < len(samples):
        candidates.append(samples[upper])
    if upper > 0:
        candidates.append(samples[upper - 1])
    if not candidates:
        return None
    sample = min(candidates, key=lambda item: abs(float(item.time_s) - time_s))
    return sample if abs(float(sample.time_s) - time_s) <= PAIR_TOLERANCE_S else None


def local_origin_from_message(message: Any) -> GeodeticPosition | None:
    if not (bool(message.xy_global) and bool(message.z_global)):
        return None
    values = (float(message.ref_lat), float(message.ref_lon), float(message.ref_alt))
    if not finite(values):
        return None
    return GeodeticPosition(*values)


def mahalanobis_radius(x: float, y: float, xx: float, xy: float, yy: float) -> float | None:
    if not finite((x, y, xx, xy, yy)) or xx <= 0.0 or yy <= 0.0:
        return None
    determinant = xx * yy - xy * xy
    if determinant <= 1.0e-15:
        return None
    quadratic = (yy * x * x - 2.0 * xy * x * y + xx * y * y) / determinant
    if not math.isfinite(quadratic) or quadratic < -1.0e-9:
        return None
    return math.sqrt(max(0.0, quadratic))


def load_source_states(bag: Path) -> tuple[list[TimedDeckState], list[TimedUavState], GeodeticPosition]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {DECK_ODOMETRY_TOPIC, LOCAL_POSITION_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing source-state topics {sorted(missing)}")
    types = {topic: get_message(topic_types[topic]) for topic in required}
    deck_states: list[TimedDeckState] = []
    uav_states: list[TimedUavState] = []
    local_origin: GeodeticPosition | None = None
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in types:
            continue
        time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, types[topic])
        if topic == DECK_ODOMETRY_TOPIC:
            pose = message.pose.pose.position
            twist = message.twist.twist.linear
            pc = message.pose.covariance
            tc = message.twist.covariance
            values = (
                float(pose.x), float(pose.y), float(twist.x), float(twist.y),
                float(pc[0]), float(pc[1]), float(pc[7]),
                float(tc[0]), float(tc[1]), float(tc[7]),
            )
            if finite(values):
                deck_states.append(TimedDeckState(time_s, *values))
        else:
            if local_origin is None:
                local_origin = local_origin_from_message(message)
            values = (float(message.x), float(message.y), float(message.vx), float(message.vy))
            if bool(message.xy_valid) and bool(message.v_xy_valid) and finite(values):
                uav_states.append(TimedUavState(time_s, *values))
    deck_states.sort(key=lambda item: item.time_s)
    uav_states.sort(key=lambda item: item.time_s)
    if not deck_states or not uav_states or local_origin is None:
        raise RuntimeError(f"{bag}: incomplete deck/UAV source-state provenance")
    return deck_states, uav_states, local_origin


def physical_local_xy(sample: Any, local_origin: GeodeticPosition) -> tuple[float, float]:
    # Horizontal coordinates are independent of the arbitrary z=0 choice at project scale.
    ned = world_enu_to_local_ned(
        (float(sample.east_m), float(sample.north_m), 0.0), WORLD_ORIGIN, local_origin
    )
    return float(ned[0]), float(ned[1])


def build_source_attribution(trace: dict[str, Any]) -> list[SourceAttribution]:
    bag = Path(trace["bag"])
    deck_states, uav_states, local_origin = load_source_states(bag)
    physical_deck, physical_uav = load_physical_truth(bag)
    output: list[SourceAttribution] = []
    for mpc in trace["mpc"]:
        deck_est = nearest_by_time(deck_states, mpc.receipt_time_s)
        uav_est = nearest_by_time(uav_states, mpc.receipt_time_s)
        deck_truth = min(physical_deck, key=lambda item: abs(item.receipt_time_s - mpc.receipt_time_s))
        uav_truth = min(physical_uav, key=lambda item: abs(item.receipt_time_s - mpc.receipt_time_s))
        if deck_est is None or uav_est is None:
            continue
        if (
            abs(deck_truth.receipt_time_s - mpc.receipt_time_s) > PAIR_TOLERANCE_S
            or abs(uav_truth.receipt_time_s - mpc.receipt_time_s) > PAIR_TOLERANCE_S
        ):
            continue
        deck_truth_n, deck_truth_e = physical_local_xy(deck_truth, local_origin)
        uav_truth_n, uav_truth_e = physical_local_xy(uav_truth, local_origin)
        deck_pos_dn = deck_est.position_n - deck_truth_n
        deck_pos_de = deck_est.position_e - deck_truth_e
        uav_pos_dn = uav_est.position_n - uav_truth_n
        uav_pos_de = uav_est.position_e - uav_truth_e
        deck_vel_dn = deck_est.velocity_n - deck_truth.velocity_north_mps
        deck_vel_de = deck_est.velocity_e - deck_truth.velocity_east_mps
        uav_vel_dn = uav_est.velocity_n - uav_truth.velocity_north_mps
        uav_vel_de = uav_est.velocity_e - uav_truth.velocity_east_mps
        reconstructed_pos_n = deck_est.position_n - uav_est.position_n
        reconstructed_pos_e = deck_est.position_e - uav_est.position_e
        reconstructed_vel_n = deck_est.velocity_n - uav_est.velocity_n
        reconstructed_vel_e = deck_est.velocity_e - uav_est.velocity_e
        pose_sigma = math.sqrt(max(0.0, deck_est.pose_cov_xx + deck_est.pose_cov_yy))
        twist_sigma = math.sqrt(max(0.0, deck_est.twist_cov_xx + deck_est.twist_cov_yy))
        output.append(SourceAttribution(
            time_s=mpc.receipt_time_s,
            deck_position_error_m=math.hypot(deck_pos_dn, deck_pos_de),
            uav_position_error_m=math.hypot(uav_pos_dn, uav_pos_de),
            position_reconstruction_error_m=math.hypot(
                reconstructed_pos_n - mpc.online_error_n,
                reconstructed_pos_e - mpc.online_error_e,
            ),
            deck_velocity_error_mps=math.hypot(deck_vel_dn, deck_vel_de),
            uav_velocity_error_mps=math.hypot(uav_vel_dn, uav_vel_de),
            velocity_reconstruction_error_mps=math.hypot(
                reconstructed_vel_n - mpc.online_rel_v_n,
                reconstructed_vel_e - mpc.online_rel_v_e,
            ),
            pose_sigma_m=pose_sigma if math.isfinite(pose_sigma) else None,
            twist_sigma_mps=twist_sigma if math.isfinite(twist_sigma) else None,
            pose_normalized_error=mahalanobis_radius(
                deck_pos_dn, deck_pos_de,
                deck_est.pose_cov_xx, deck_est.pose_cov_xy, deck_est.pose_cov_yy,
            ),
            twist_normalized_error=mahalanobis_radius(
                deck_vel_dn, deck_vel_de,
                deck_est.twist_cov_xx, deck_est.twist_cov_xy, deck_est.twist_cov_yy,
            ),
        ))
    return output


def build_channel_rows(trace: dict[str, Any]) -> list[ChannelRow]:
    rows: list[ChannelRow] = []
    for sample in trace["mpc"]:
        reject = nearest_scalar(trace["rejects"], sample.receipt_time_s)
        if reject is None:
            continue
        rows.append(ChannelRow(
            time_s=sample.receipt_time_s,
            position_label=channel_label(
                sample.online_error_m, sample.gt_error_m, ENTER_HORIZONTAL_ERROR_M
            ),
            velocity_label=channel_label(
                sample.online_speed_mps, sample.gt_speed_mps, ENTER_RELATIVE_SPEED_MPS
            ),
            reject_mask=int(round(reject.value)),
            position_cosine=vector_cosine(
                sample.online_error_n, sample.online_error_e,
                sample.gt_error_n, sample.gt_error_e,
            ),
            velocity_cosine=sample.relative_velocity_cosine,
            online_error_m=sample.online_error_m,
            truth_error_m=sample.gt_error_m,
            online_speed_mps=sample.online_speed_mps,
            truth_speed_mps=sample.gt_speed_mps,
        ))
    return rows


def continuous_intervals(rows: Sequence[ChannelRow], selector: Callable[[ChannelRow], bool]) -> list[tuple[float, float, float]]:
    intervals: list[tuple[float, float, float]] = []
    start: float | None = None
    last: float | None = None
    for row in rows:
        selected = selector(row)
        if selected:
            if start is None or last is None or row.time_s - last > MAX_INTERVAL_GAP_S:
                if start is not None and last is not None:
                    intervals.append((start, last, max(0.0, last - start)))
                start = row.time_s
            last = row.time_s
        elif start is not None and last is not None:
            intervals.append((start, last, max(0.0, last - start)))
            start = None
            last = None
    if start is not None and last is not None:
        intervals.append((start, last, max(0.0, last - start)))
    return intervals


def interval_summary(
    intervals: Sequence[tuple[float, float, float]],
    zero_reject_intervals: Sequence[tuple[float, float, float]],
    actual_open_time_s: float | None,
    augmented_open_time_s: float | None,
) -> dict[str, Any]:
    durations = [item[2] for item in intervals]
    def overlaps(a: tuple[float, float, float], b: tuple[float, float, float]) -> bool:
        return a[0] <= b[1] + PAIR_TOLERANCE_S and b[0] <= a[1] + PAIR_TOLERANCE_S
    return {
        "count": len(intervals),
        "duration_s": summary(durations),
        "maximum_duration_s": max(durations) if durations else 0.0,
        "overlap_zero_reject_interval_count": sum(
            int(any(overlaps(interval, zero) for zero in zero_reject_intervals))
            for interval in intervals
        ),
        "overlaps_actual_open": bool(
            actual_open_time_s is not None
            and any(interval[0] - PAIR_TOLERANCE_S <= actual_open_time_s <= interval[1] + PAIR_TOLERANCE_S for interval in intervals)
        ),
        "overlaps_augmented_open": bool(
            augmented_open_time_s is not None
            and any(interval[0] - PAIR_TOLERANCE_S <= augmented_open_time_s <= interval[1] + PAIR_TOLERANCE_S for interval in intervals)
        ),
    }


def zero_reject_intervals(rows: Sequence[ChannelRow]) -> list[tuple[float, float, float]]:
    return continuous_intervals(rows, lambda row: row.reject_mask == 0)


def select_channel_rows(rows: Sequence[ChannelRow], channel: str, label: str) -> list[ChannelRow]:
    if channel == "position":
        return [row for row in rows if row.position_label == label]
    if channel == "velocity":
        return [row for row in rows if row.velocity_label == label]
    raise ValueError(f"unknown channel: {channel}")


def source_rows_for_times(
    sources: Sequence[SourceAttribution], times: Sequence[float]
) -> list[SourceAttribution]:
    output: list[SourceAttribution] = []
    for time_s in times:
        source = nearest_by_time(sources, time_s)
        if source is not None:
            output.append(source)
    return output


def source_block(rows: Sequence[SourceAttribution]) -> dict[str, Any]:
    return {
        "sample_count": len(rows),
        "deck_position_error_m": summary([row.deck_position_error_m for row in rows]),
        "uav_position_error_m": summary([row.uav_position_error_m for row in rows]),
        "position_reconstruction_error_m": summary(
            [row.position_reconstruction_error_m for row in rows]
        ),
        "deck_velocity_error_mps": summary([row.deck_velocity_error_mps for row in rows]),
        "uav_velocity_error_mps": summary([row.uav_velocity_error_mps for row in rows]),
        "velocity_reconstruction_error_mps": summary(
            [row.velocity_reconstruction_error_mps for row in rows]
        ),
        "deck_position_error_gt_uav_fraction": (
            sum(int(row.deck_position_error_m > row.uav_position_error_m) for row in rows) / len(rows)
            if rows else None
        ),
        "deck_velocity_error_gt_uav_fraction": (
            sum(int(row.deck_velocity_error_mps > row.uav_velocity_error_mps) for row in rows) / len(rows)
            if rows else None
        ),
    }


def dominance(deck_values: Sequence[float], uav_values: Sequence[float]) -> dict[str, Any]:
    if len(deck_values) != len(uav_values) or not deck_values:
        return {"classification": "INSUFFICIENT", "sample_count": 0}
    deck_median = percentile(deck_values, 0.50)
    uav_median = percentile(uav_values, 0.50)
    assert deck_median is not None and uav_median is not None
    deck_fraction = sum(int(d > u) for d, u in zip(deck_values, uav_values)) / len(deck_values)
    uav_fraction = sum(int(u > d) for d, u in zip(deck_values, uav_values)) / len(deck_values)
    deck_dominant = bool(
        deck_median >= DOMINANCE_MEDIAN_RATIO * max(uav_median, 1.0e-12)
        and deck_fraction >= DOMINANCE_SAMPLE_FRACTION
    )
    uav_dominant = bool(
        uav_median >= DOMINANCE_MEDIAN_RATIO * max(deck_median, 1.0e-12)
        and uav_fraction >= DOMINANCE_SAMPLE_FRACTION
    )
    return {
        "sample_count": len(deck_values),
        "deck_median": deck_median,
        "uav_median": uav_median,
        "deck_gt_uav_fraction": deck_fraction,
        "uav_gt_deck_fraction": uav_fraction,
        "classification": "DECK" if deck_dominant else "UAV" if uav_dominant else "MIXED",
    }


def covariance_calibration(rows: Sequence[SourceAttribution], channel: str) -> dict[str, Any]:
    if channel == "position":
        errors = [row.deck_position_error_m for row in rows]
        sigmas = [row.pose_sigma_m for row in rows]
        normalized = [row.pose_normalized_error for row in rows]
    elif channel == "velocity":
        errors = [row.deck_velocity_error_mps for row in rows]
        sigmas = [row.twist_sigma_mps for row in rows]
        normalized = [row.twist_normalized_error for row in rows]
    else:
        raise ValueError(f"unknown channel: {channel}")
    pairs = [(e, s) for e, s in zip(errors, sigmas) if s is not None and math.isfinite(s)]
    norm = [float(value) for value in normalized if value is not None and math.isfinite(value)]
    return {
        "sample_count": len(rows),
        "error": summary(errors),
        "sigma_scale": summary([s for _, s in pairs]),
        "normalized_error": summary(norm),
        "coverage_1sigma": sum(int(value <= 1.0) for value in norm) / len(norm) if norm else None,
        "coverage_2sigma": sum(int(value <= 2.0) for value in norm) / len(norm) if norm else None,
        "coverage_3sigma": sum(int(value <= 3.0) for value in norm) / len(norm) if norm else None,
        "pearson_error_vs_sigma": pearson([e for e, _ in pairs], [s for _, s in pairs]),
        "spearman_error_vs_sigma": spearman([e for e, _ in pairs], [s for _, s in pairs]),
    }


def pearson(left: Sequence[float], right: Sequence[float]) -> float | None:
    if len(left) != len(right) or len(left) < 3:
        return None
    lm = statistics.fmean(left)
    rm = statistics.fmean(right)
    numerator = sum((a - lm) * (b - rm) for a, b in zip(left, right))
    lden = math.sqrt(sum((a - lm) ** 2 for a in left))
    rden = math.sqrt(sum((b - rm) ** 2 for b in right))
    return numerator / (lden * rden) if lden > 0.0 and rden > 0.0 else None


def ranks(values: Sequence[float]) -> list[float]:
    order = sorted(range(len(values)), key=lambda index: values[index])
    output = [0.0] * len(values)
    start = 0
    while start < len(order):
        end = start + 1
        while end < len(order) and values[order[end]] == values[order[start]]:
            end += 1
        rank = 0.5 * (start + end - 1) + 1.0
        for index in order[start:end]:
            output[index] = rank
        start = end
    return output


def spearman(left: Sequence[float], right: Sequence[float]) -> float | None:
    if len(left) != len(right) or len(left) < 3:
        return None
    return pearson(ranks(left), ranks(right))


def channel_counts(rows: Sequence[ChannelRow], attribute: str) -> dict[str, int]:
    return dict(Counter(str(getattr(row, attribute)) for row in rows))


def direction_block(rows: Sequence[ChannelRow], channel: str) -> dict[str, Any]:
    if channel == "position":
        values = [row.position_cosine for row in rows if row.position_cosine is not None]
    else:
        values = [row.velocity_cosine for row in rows if row.velocity_cosine is not None]
    return summary(values)


def latest_event_block(events: Sequence[Any], sample_times: Sequence[float]) -> dict[str, Any]:
    bag_times = [event.bag_time_s for event in events]
    ages: list[float] = []
    receipt_sample_latencies: list[float] = []
    statuses: Counter[int] = Counter()
    for time_s in sample_times:
        index = bisect.bisect_right(bag_times, time_s) - 1
        if index < 0:
            continue
        event = events[index]
        ages.append(time_s - event.bag_time_s)
        receipt_sample_latencies.append(event.receipt_time_s - event.sample_time_s)
        statuses[int(event.status)] += 1
    return {
        "sample_count": len(ages),
        "latest_update_age_s": summary(ages),
        "receipt_minus_sample_s": summary(receipt_sample_latencies),
        "status_counts": {str(key): value for key, value in sorted(statuses.items())},
    }


def episode_diagnosis(bag: Path, actual_open_time_s: float | None = None, augmented_open_time_s: float | None = None) -> dict[str, Any]:
    trace = load_episode_trace(bag)
    channels = build_channel_rows(trace)
    sources = build_source_attribution(trace)
    events = load_replay_events(bag)
    zeros = zero_reject_intervals(channels)
    pos_false = select_channel_rows(channels, "position", FALSE_SAFE)
    vel_false = select_channel_rows(channels, "velocity", FALSE_SAFE)
    pos_true = select_channel_rows(channels, "position", TRUE_SAFE)
    vel_true = select_channel_rows(channels, "velocity", TRUE_SAFE)
    pos_false_sources = source_rows_for_times(sources, [row.time_s for row in pos_false])
    vel_false_sources = source_rows_for_times(sources, [row.time_s for row in vel_false])
    pos_true_sources = source_rows_for_times(sources, [row.time_s for row in pos_true])
    vel_true_sources = source_rows_for_times(sources, [row.time_s for row in vel_true])
    pos_intervals = continuous_intervals(channels, lambda row: row.position_label == FALSE_SAFE)
    vel_intervals = continuous_intervals(channels, lambda row: row.velocity_label == FALSE_SAFE)
    joint_intervals = continuous_intervals(
        channels,
        lambda row: row.position_label == FALSE_SAFE and row.velocity_label == FALSE_SAFE,
    )
    return {
        "bag": str(bag),
        "sample_count": len(channels),
        "position_labels": channel_counts(channels, "position_label"),
        "velocity_labels": channel_counts(channels, "velocity_label"),
        "joint_label_counts": dict(Counter(
            f"{row.position_label}|{row.velocity_label}" for row in channels
        )),
        "position_false_safe": {
            "sample_count": len(pos_false),
            "direction_cosine": direction_block(pos_false, "position"),
            "source": source_block(pos_false_sources),
            "dominance": dominance(
                [row.deck_position_error_m for row in pos_false_sources],
                [row.uav_position_error_m for row in pos_false_sources],
            ),
            "estimator_timing": latest_event_block(events, [row.time_s for row in pos_false]),
            "covariance": covariance_calibration(pos_false_sources, "position"),
            "intervals": interval_summary(pos_intervals, zeros, actual_open_time_s, augmented_open_time_s),
        },
        "velocity_false_safe": {
            "sample_count": len(vel_false),
            "direction_cosine": direction_block(vel_false, "velocity"),
            "source": source_block(vel_false_sources),
            "dominance": dominance(
                [row.deck_velocity_error_mps for row in vel_false_sources],
                [row.uav_velocity_error_mps for row in vel_false_sources],
            ),
            "estimator_timing": latest_event_block(events, [row.time_s for row in vel_false]),
            "covariance": covariance_calibration(vel_false_sources, "velocity"),
            "intervals": interval_summary(vel_intervals, zeros, actual_open_time_s, augmented_open_time_s),
        },
        "position_true_safe": {
            "sample_count": len(pos_true),
            "direction_cosine": direction_block(pos_true, "position"),
            "covariance": covariance_calibration(pos_true_sources, "position"),
        },
        "velocity_true_safe": {
            "sample_count": len(vel_true),
            "direction_cosine": direction_block(vel_true, "velocity"),
            "covariance": covariance_calibration(vel_true_sources, "velocity"),
        },
        "joint_false_safe_intervals": interval_summary(
            joint_intervals, zeros, actual_open_time_s, augmented_open_time_s
        ),
        "all_wait_source": source_block(sources),
        "all_wait_position_covariance": covariance_calibration(sources, "position"),
        "all_wait_velocity_covariance": covariance_calibration(sources, "velocity"),
    }


def cohort_window(trace: dict[str, Any], start_s: float, end_s: float) -> dict[str, Any]:
    samples: list[MpcSample] = samples_in_receipt_window(trace["mpc"], start_s, end_s)
    rows = []
    for sample in samples:
        rows.append({
            "time_s": sample.receipt_time_s,
            "position_label": channel_label(sample.online_error_m, sample.gt_error_m, ENTER_HORIZONTAL_ERROR_M),
            "velocity_label": channel_label(sample.online_speed_mps, sample.gt_speed_mps, ENTER_RELATIVE_SPEED_MPS),
            "online_error_m": sample.online_error_m,
            "truth_error_m": sample.gt_error_m,
            "online_speed_mps": sample.online_speed_mps,
            "truth_speed_mps": sample.gt_speed_mps,
            "position_cosine": vector_cosine(sample.online_error_n, sample.online_error_e, sample.gt_error_n, sample.gt_error_e),
            "velocity_cosine": sample.relative_velocity_cosine,
        })
    return {
        "sample_count": len(rows),
        "position_label_counts": dict(Counter(row["position_label"] for row in rows)),
        "velocity_label_counts": dict(Counter(row["velocity_label"] for row in rows)),
        "online_horizontal_error_m": summary([row["online_error_m"] for row in rows]),
        "truth_horizontal_error_m": summary([row["truth_error_m"] for row in rows]),
        "online_relative_speed_mps": summary([row["online_speed_mps"] for row in rows]),
        "truth_relative_speed_mps": summary([row["truth_speed_mps"] for row in rows]),
        "position_direction_cosine": summary([row["position_cosine"] for row in rows if row["position_cosine"] is not None]),
        "velocity_direction_cosine": summary([row["velocity_cosine"] for row in rows if row["velocity_cosine"] is not None]),
    }


def degraded_direction(false_block: dict[str, Any], true_block: dict[str, Any]) -> bool:
    false_median = false_block["direction_cosine"].get("p50")
    true_median = true_block["direction_cosine"].get("p50")
    return bool(
        false_median is not None and true_median is not None
        and float(false_median) < float(true_median)
    )


def classify_primary(primary: dict[str, Any]) -> dict[str, Any]:
    pos = primary["position_false_safe"]
    vel = primary["velocity_false_safe"]
    if int(pos["sample_count"]) < 5 or int(vel["sample_count"]) < 5:
        return {"classification": CLASS_INSUFFICIENT, "reason": "insufficient false-safe samples"}
    pos_dom = str(pos["dominance"].get("classification"))
    vel_dom = str(vel["dominance"].get("classification"))
    pos_degraded = degraded_direction(pos, primary["position_true_safe"])
    vel_degraded = degraded_direction(vel, primary["velocity_true_safe"])
    sustained = max(
        float(pos["intervals"]["maximum_duration_s"]),
        float(vel["intervals"]["maximum_duration_s"]),
    ) >= COMMON_PHASE_MIN_INTERVAL_S
    if pos_dom == "DECK" and vel_dom == "DECK" and pos_degraded and vel_degraded and sustained:
        conclusion = CLASS_COMMON
    elif vel_dom == "DECK" and pos_dom != "DECK":
        conclusion = CLASS_VELOCITY
    elif pos_dom == "UAV" and vel_dom == "UAV":
        conclusion = CLASS_UAV
    else:
        conclusion = CLASS_MIXED
    return {
        "classification": conclusion,
        "position_source_classification": pos_dom,
        "velocity_source_classification": vel_dom,
        "position_direction_degraded_vs_true_safe": pos_degraded,
        "velocity_direction_degraded_vs_true_safe": vel_degraded,
        "sustained_false_safe_interval_ge_0p50s": sustained,
        "dominance_rule": {
            "median_ratio": DOMINANCE_MEDIAN_RATIO,
            "sample_fraction": DOMINANCE_SAMPLE_FRACTION,
        },
    }


def git_file_changed(old_ref: str, new_ref: str, paths: Sequence[str]) -> bool | None:
    command = ["git", "diff", "--quiet", old_ref, new_ref, "--", *paths]
    completed = subprocess.run(command, check=False)
    if completed.returncode == 0:
        return False
    if completed.returncode == 1:
        return True
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--old-episode", type=Path, required=True)
    parser.add_argument("--new-episode", type=Path, required=True)
    parser.add_argument("--context-bag", type=Path, action="append", default=[])
    args = parser.parse_args()
    old_bag = args.old_episode / "bag"
    new_bag = args.new_episode / "bag"
    new_trace = load_episode_trace(new_bag)
    if not new_trace["open_transitions"]:
        raise RuntimeError("primary NEW rigid bag has no production open transition")
    actual_open_time_s = float(new_trace["open_transitions"][0])
    veto = evaluate_veto_bag(new_bag)
    augmented = list(veto["augmented_transitions"])
    augmented_open_time_s = float(augmented[0]["open_time_s"]) if augmented else None

    primary = episode_diagnosis(new_bag, actual_open_time_s, augmented_open_time_s)
    old = episode_diagnosis(old_bag)
    contexts = [episode_diagnosis(path) for path in args.context_bag]
    primary_trace = load_episode_trace(new_bag)
    actual_dwell = cohort_window(
        primary_trace, actual_open_time_s - REQUIRED_DWELL_S, actual_open_time_s
    )
    augmented_dwell = (
        cohort_window(
            primary_trace,
            augmented_open_time_s - REQUIRED_DWELL_S,
            augmented_open_time_s,
        )
        if augmented_open_time_s is not None else None
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnosis only; never production control",
        "frozen_thresholds": {
            "horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "required_dwell_s": REQUIRED_DWELL_S,
        },
        "config": config_comparison(args.old_episode, args.new_episode),
        "revision_proof": {
            "landing_window_core_changed_8992dff_to_9539a7b": git_file_changed(
                "8992dff", "9539a7b",
                [
                    "src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/landing_window.hpp",
                    "src/aruco_precision_landing_cpp/src/landing_window.cpp",
                ],
            ),
            "target_state_estimator_core_changed_8992dff_to_9539a7b": git_file_changed(
                "8992dff", "9539a7b",
                [
                    "src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/target_state_estimator.hpp",
                    "src/aruco_precision_landing_cpp/src/target_state_estimator.cpp",
                ],
            ),
        },
        "primary_new_rigid": primary,
        "old_rigid_reference": old,
        "context_episodes": contexts,
        "actual_false_open_dwell": {
            "open_time_s": actual_open_time_s,
            **actual_dwell,
        },
        "speed_veto_augmented_false_open_dwell": (
            {"open_time_s": augmented_open_time_s, **augmented_dwell}
            if augmented_dwell is not None else None
        ),
    }
    result["classification"] = classify_primary(primary)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["classification"]["classification"] != CLASS_INSUFFICIENT else 2


if __name__ == "__main__":
    raise SystemExit(main())
