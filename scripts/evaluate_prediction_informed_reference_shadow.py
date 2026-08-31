#!/usr/bin/env python3
"""Evaluate shadow prediction-informed horizontal references with Ground Truth offline only."""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import (
    GROUND_TRUTH_TOPIC,
    LOCAL_POSITION_TOPIC,
    UAV_GROUND_TRUTH_TOPIC,
    WORLD_ORIGIN,
    finite,
    load_ros_modules,
    stamp_seconds,
)
from evaluate_horizontal_tracking import GeodeticPosition, world_enu_to_local_ned

DECISION_TOPIC = "/landing/prediction_informed_reference/decision"
WAIT_STATE = "WAIT_LANDING_WINDOW"
DEFAULT_FUTURE_HORIZONTAL_P95_BUDGET_M = 0.15
DEFAULT_MIN_VALID_COVERAGE = 0.95
TIME_TOLERANCE_S = 1.0e-6


@dataclass(frozen=True)
class ReferenceDecision:
    sequence: int
    evaluation_time_s: float
    candidate_valid: bool
    reject_reasons: int
    prediction_age_s: float
    selected_relative_time_s: float
    candidate_x: float
    candidate_y: float
    b0_target_valid: bool
    b0_x: float
    b0_y: float
    candidate_b0_delta_m: float
    in_wait_landing_window: bool
    relative_future_x: float
    relative_future_y: float
    uav_origin_valid: bool
    uav_origin_x: float
    uav_origin_y: float


@dataclass(frozen=True)
class TimedPosition2:
    time_s: float
    x: float
    y: float


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return float(ordered[lower])
    weight = position - lower
    return float(ordered[lower] * (1.0 - weight) + ordered[upper] * weight)


def scalar_summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def parse_decision(values: Sequence[float]) -> ReferenceDecision:
    if len(values) != 18 or not finite(values):
        raise ValueError("prediction-informed reference decision must contain 18 finite values")
    sequence_float = float(values[0])
    sequence = int(round(sequence_float))
    reasons_float = float(values[3])
    reasons = int(round(reasons_float))
    candidate_raw = float(values[2])
    b0_raw = float(values[8])
    wait_raw = float(values[12])
    uav_origin_raw = float(values[15])
    if sequence < 0 or abs(sequence_float - sequence) > 1.0e-9:
        raise ValueError("decision sequence must be a non-negative integer")
    if reasons < 0 or abs(reasons_float - reasons) > 1.0e-9:
        raise ValueError("reject reasons must be a non-negative integer bitmask")
    if (
        candidate_raw not in (0.0, 1.0)
        or b0_raw not in (0.0, 1.0)
        or wait_raw not in (0.0, 1.0)
        or uav_origin_raw not in (0.0, 1.0)
    ):
        raise ValueError("valid/state fields must be encoded as 0 or 1")
    return ReferenceDecision(
        sequence=sequence,
        evaluation_time_s=float(values[1]),
        candidate_valid=bool(candidate_raw),
        reject_reasons=reasons,
        prediction_age_s=float(values[4]),
        selected_relative_time_s=float(values[5]),
        candidate_x=float(values[6]),
        candidate_y=float(values[7]),
        b0_target_valid=bool(b0_raw),
        b0_x=float(values[9]),
        b0_y=float(values[10]),
        candidate_b0_delta_m=float(values[11]),
        in_wait_landing_window=bool(wait_raw),
        relative_future_x=float(values[13]),
        relative_future_y=float(values[14]),
        uav_origin_valid=bool(uav_origin_raw),
        uav_origin_x=float(values[16]),
        uav_origin_y=float(values[17]),
    )


def interpolate_position(samples: Sequence[TimedPosition2], time_s: float) -> TimedPosition2 | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= TIME_TOLERANCE_S:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    return TimedPosition2(
        time_s,
        before.x + ratio * (after.x - before.x),
        before.y + ratio * (after.y - before.y),
    )


def load_bag(
    bag_path: Path,
    uav_model_name: str,
) -> tuple[list[ReferenceDecision], list[TimedPosition2], list[TimedPosition2]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {DECISION_TOPIC, GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC, LOCAL_POSITION_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required reference-evaluation topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    decisions: list[ReferenceDecision] = []
    raw_truth: list[tuple[float, tuple[float, float, float]]] = []
    raw_uav_truth: list[tuple[float, tuple[float, float, float]]] = []
    local_positions: list[Any] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        bag_time_s = timestamp_ns * 1.0e-9
        if topic == DECISION_TOPIC:
            decisions.append(parse_decision(message.data))
        elif topic == GROUND_TRUTH_TOPIC:
            position = message.pose.pose.position
            values = (position.x, position.y, position.z)
            if finite(values):
                raw_truth.append((stamp_seconds(message.header.stamp), values))
        elif topic == UAV_GROUND_TRUTH_TOPIC:
            if message.child_frame_id != uav_model_name + "/base_link":
                continue
            position = message.pose.pose.position
            values = (position.x, position.y, position.z)
            if finite(values):
                raw_uav_truth.append((stamp_seconds(message.header.stamp), values))
        elif topic == LOCAL_POSITION_TOPIC:
            if finite((message.ref_lat, message.ref_lon, message.ref_alt)):
                local_positions.append(message)

    reference = next(
        (
            message for message in local_positions
            if bool(message.xy_global) and bool(message.z_global)
        ),
        None,
    )
    if reference is None:
        raise RuntimeError("no valid PX4 local geodetic reference")
    local_origin = GeodeticPosition(
        float(reference.ref_lat), float(reference.ref_lon), float(reference.ref_alt)
    )
    def convert_truth(
        rows: Sequence[tuple[float, tuple[float, float, float]]]
    ) -> list[TimedPosition2]:
        converted: list[TimedPosition2] = []
        for time_s, position_enu in rows:
            position_ned = world_enu_to_local_ned(position_enu, WORLD_ORIGIN, local_origin)
            converted.append(
                TimedPosition2(time_s, float(position_ned[0]), float(position_ned[1]))
            )
        converted.sort(key=lambda item: item.time_s)
        return converted

    decisions.sort(key=lambda item: item.sequence)
    return decisions, convert_truth(raw_truth), convert_truth(raw_uav_truth)


def score(
    decisions: Sequence[ReferenceDecision],
    deck_truth: Sequence[TimedPosition2],
    uav_truth: Sequence[TimedPosition2],
    future_horizontal_p95_budget_m: float = DEFAULT_FUTURE_HORIZONTAL_P95_BUDGET_M,
    min_valid_coverage: float = DEFAULT_MIN_VALID_COVERAGE,
) -> dict[str, Any]:
    if not decisions or not deck_truth or not uav_truth:
        raise ValueError("reference decisions and deck/UAV truth must be non-empty")
    if not (0.0 < min_valid_coverage <= 1.0) or future_horizontal_p95_budget_m <= 0.0:
        raise ValueError("invalid evaluation thresholds")

    sequence_gaps = 0
    time_regressions = 0
    startup_zero_time_duplicates = 0
    invalid_time_duplicates = 0
    for previous, current in zip(decisions, decisions[1:]):
        if current.sequence != previous.sequence + 1:
            sequence_gaps += 1
        if current.evaluation_time_s < previous.evaluation_time_s - TIME_TOLERANCE_S:
            time_regressions += 1
        elif current.evaluation_time_s <= previous.evaluation_time_s + TIME_TOLERANCE_S:
            startup_zero = (
                abs(previous.evaluation_time_s) <= TIME_TOLERANCE_S
                and abs(current.evaluation_time_s) <= TIME_TOLERANCE_S
                and not previous.candidate_valid
                and not current.candidate_valid
            )
            if startup_zero:
                startup_zero_time_duplicates += 1
            else:
                invalid_time_duplicates += 1

    wait_decisions = [decision for decision in decisions if decision.in_wait_landing_window]
    valid_wait = [decision for decision in wait_decisions if decision.candidate_valid]
    valid_coverage = len(valid_wait) / len(wait_decisions) if wait_decisions else 0.0

    candidate_relative_future_errors: list[float] = []
    b0_relative_future_errors: list[float] = []
    candidate_absolute_future_errors: list[float] = []
    b0_absolute_future_errors: list[float] = []
    px4_uav_origin_errors: list[float] = []
    candidate_current_errors: list[float] = []
    target_deltas: list[float] = []
    gt_out_of_bounds = 0
    for decision in valid_wait:
        current_truth = interpolate_position(deck_truth, decision.evaluation_time_s)
        current_uav_truth = interpolate_position(uav_truth, decision.evaluation_time_s)
        future_truth = interpolate_position(
            deck_truth,
            decision.evaluation_time_s + decision.selected_relative_time_s,
        )
        if current_truth is None or current_uav_truth is None or future_truth is None:
            gt_out_of_bounds += 1
            continue
        true_relative_future_x = future_truth.x - current_uav_truth.x
        true_relative_future_y = future_truth.y - current_uav_truth.y
        candidate_relative_future_errors.append(
            math.hypot(
                decision.relative_future_x - true_relative_future_x,
                decision.relative_future_y - true_relative_future_y,
            )
        )
        candidate_absolute_future_errors.append(
            math.hypot(decision.candidate_x - future_truth.x, decision.candidate_y - future_truth.y)
        )
        candidate_current_errors.append(
            math.hypot(decision.candidate_x - current_truth.x, decision.candidate_y - current_truth.y)
        )
        target_deltas.append(decision.candidate_b0_delta_m)
        if decision.uav_origin_valid:
            px4_uav_origin_errors.append(
                math.hypot(
                    decision.uav_origin_x - current_uav_truth.x,
                    decision.uav_origin_y - current_uav_truth.y,
                )
            )
        if decision.b0_target_valid and decision.uav_origin_valid:
            b0_relative_x = decision.b0_x - decision.uav_origin_x
            b0_relative_y = decision.b0_y - decision.uav_origin_y
            b0_relative_future_errors.append(
                math.hypot(
                    b0_relative_x - true_relative_future_x,
                    b0_relative_y - true_relative_future_y,
                )
            )
            b0_absolute_future_errors.append(
                math.hypot(decision.b0_x - future_truth.x, decision.b0_y - future_truth.y)
            )

    candidate_relative_summary = scalar_summary(candidate_relative_future_errors)
    b0_relative_summary = scalar_summary(b0_relative_future_errors)
    result = {
        "schema_version": 1,
        "configuration": {
            "active_state": WAIT_STATE,
            "future_horizontal_p95_budget_m": future_horizontal_p95_budget_m,
            "minimum_valid_coverage": min_valid_coverage,
            "primary_error_semantics": "future deck relative to current UAV origin",
            "ground_truth_usage": "offline scoring only",
        },
        "decision_stream": {
            "count": len(decisions),
            "sequence_gaps": sequence_gaps,
            "time_regressions": time_regressions,
            "startup_zero_time_duplicates": startup_zero_time_duplicates,
            "invalid_time_duplicates": invalid_time_duplicates,
        },
        "coverage": {
            "wait_decision_count": len(wait_decisions),
            "valid_wait_count": len(valid_wait),
            "valid_coverage": valid_coverage,
            "future_ground_truth_out_of_bounds": gt_out_of_bounds,
        },
        "candidate_relative_future_horizontal_error_m": candidate_relative_summary,
        "b0_relative_future_horizontal_error_m": b0_relative_summary,
        "candidate_absolute_future_horizontal_error_m_diagnostic": scalar_summary(
            candidate_absolute_future_errors
        ),
        "b0_absolute_future_horizontal_error_m_diagnostic": scalar_summary(
            b0_absolute_future_errors
        ),
        "px4_uav_origin_vs_ground_truth_m_diagnostic": scalar_summary(px4_uav_origin_errors),
        "candidate_current_deck_lead_m": scalar_summary(candidate_current_errors),
        "candidate_b0_target_delta_m": scalar_summary(target_deltas),
    }
    candidate_p95 = candidate_relative_summary["p95"]
    result["gates"] = {
        "decision_sequence_contiguous": sequence_gaps == 0,
        "decision_time_valid_after_startup": (
            time_regressions == 0 and invalid_time_duplicates == 0
        ),
        "valid_coverage_ge_minimum": valid_coverage >= min_valid_coverage,
        "candidate_relative_future_horizontal_p95_within_frozen_budget": (
            candidate_p95 is not None and candidate_p95 <= future_horizontal_p95_budget_m
        ),
    }
    result["gates"]["passed"] = all(result["gates"].values())
    return result


def evaluate(bag_path: Path, uav_model_name: str) -> dict[str, Any]:
    decisions, deck_truth, uav_truth = load_bag(bag_path, uav_model_name)
    result = score(decisions, deck_truth, uav_truth)
    result["bag"] = str(bag_path)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--uav-model-name", default="x500_mono_cam_down_0")
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    result = evaluate(args.bag, args.uav_model_name)
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0 if result["gates"]["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
