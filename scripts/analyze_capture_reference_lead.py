#!/usr/bin/env python3
"""Diagnose whether B1 future-reference lead breaks near-ready dynamic streaks.

Ground Truth is offline only.  The script analyzes the current truth-gated
PREDICTION_INFORMED_REFERENCE_MPC bags without changing online control.

PX4 PositionControl adds approximately

    delta_v_sp = MPC_XY_P * (p_B1 - p_B0)

when the B1 horizontal target replaces the B0 target.  With
v_rel = v_deck - v_uav, a positive projection of delta_v_sp along v_rel helps
reduce relative-speed energy; a negative projection is anti-damping.

The key question is whether long LandingWindow-ready streaks are commonly
terminated while the *extra B1 lead* is already anti-damping.  Only that result
would support a later capture-phase reference taper from B1 toward B0.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from analyze_target_state_estimator_process_noise import (
    PROVENANCE_TOPIC as TARGET_PROVENANCE_TOPIC,
    ReplayRecord,
)
from evaluate_deck_motion_shadow import finite, load_ros_modules
from evaluate_prediction_informed_reference_shadow import DECISION_TOPIC, parse_decision

REJECT_TOPIC = "/landing/window_reject_reasons"
MPC_XY_P = 0.95
PAIR_TOLERANCE_S = 0.035
MAX_CONTINUITY_GAP_S = 0.15
TAIL_WINDOW_S = 0.10
LONG_STREAK_S = 0.20
VERY_LONG_STREAK_S = 0.40
PROJECTION_EPS_MPS = 0.02
RELATIVE_SPEED_BIT = 1 << 5
B0_ADDITIONAL_HORIZON_S = 0.10
B0_MAX_HORIZON_S = 0.50

REASONS = {
    1 << 0: "visual_unavailable",
    1 << 1: "visual_too_old",
    1 << 2: "estimate_invalid",
    1 << 3: "prediction_invalid",
    1 << 4: "horizontal_error",
    1 << 5: "relative_speed",
    1 << 6: "deck_tilt",
    1 << 7: "relative_height",
    1 << 8: "invalid_time",
}


@dataclass(frozen=True)
class TimedReferenceDelta:
    time_s: float
    dvx: float
    dvy: float
    norm: float


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "min": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "min": min(values),
        "max": max(values),
    }


def interpolate_uav(
    samples: Sequence[tuple[float, float, float, float, float]], time_s: float
) -> tuple[float, float, float, float] | None:
    if not samples or time_s < samples[0][0] or time_s > samples[-1][0]:
        return None
    times = [sample[0] for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper][0] - time_s) <= 1.0e-6:
        sample = samples[upper]
        return sample[1], sample[2], sample[3], sample[4]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    dt_s = after[0] - before[0]
    if dt_s <= 0.0:
        return None
    ratio = (time_s - before[0]) / dt_s
    return tuple(
        before[index] + ratio * (after[index] - before[index]) for index in range(1, 5)
    )  # type: ignore[return-value]


def nearest(samples: Sequence[Any], times: Sequence[float], time_s: float) -> Any | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    return samples[best] if abs(times[best] - time_s) <= PAIR_TOLERANCE_S else None


def decode(mask: int) -> list[str]:
    return [name for bit, name in REASONS.items() if mask & bit]


def parse_target_provenance(values: Sequence[float]) -> ReplayRecord:
    data = [float(value) for value in values]
    if len(data) != 14 or not finite(data):
        raise RuntimeError("invalid target-estimator provenance schema")
    return ReplayRecord(
        sequence=int(round(data[0])),
        receipt_time_s=data[1],
        sample_time_s=data[2],
        measurement=__import__("numpy").asarray(data[3:6], dtype=float),
        recorded_status=int(round(data[6])),
        recorded_estimate_valid=bool(round(data[7])),
        recorded_position=__import__("numpy").asarray(data[8:11], dtype=float),
        recorded_velocity=__import__("numpy").asarray(data[11:14], dtype=float),
    )


def latest_target_record(
    records: Sequence[ReplayRecord], receipt_times: Sequence[float], evaluation_time_s: float
) -> ReplayRecord | None:
    index = bisect.bisect_right(receipt_times, evaluation_time_s) - 1
    if index < 0:
        return None
    record = records[index]
    return record if record.recorded_estimate_valid else None


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {REJECT_TOPIC, DECISION_TOPIC, TARGET_PROVENANCE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    rejects: list[tuple[float, int]] = []
    decisions: list[tuple[float, Any]] = []
    target_records: list[ReplayRecord] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == REJECT_TOPIC:
            rejects.append((time_s, int(message.data)))
        elif topic == DECISION_TOPIC:
            decisions.append((time_s, parse_decision(message.data)))
        else:
            target_records.append(parse_target_provenance(message.data))

    rejects.sort()
    decisions.sort(key=lambda item: item[0])
    target_records.sort(key=lambda item: item.receipt_time_s)
    target_receipt_times = [item.receipt_time_s for item in target_records]
    deltas: list[TimedReferenceDelta] = []
    for bag_time_s, decision in decisions:
        if not decision.candidate_valid:
            continue
        target = latest_target_record(
            target_records, target_receipt_times, decision.evaluation_time_s
        )
        if target is None:
            continue
        state_age_s = decision.evaluation_time_s - target.receipt_time_s
        if not math.isfinite(state_age_s) or state_age_s < 0.0:
            continue
        horizon_s = min(state_age_s + B0_ADDITIONAL_HORIZON_S, B0_MAX_HORIZON_S)
        b0_x = float(target.recorded_position[0] + target.recorded_velocity[0] * horizon_s)
        b0_y = float(target.recorded_position[1] + target.recorded_velocity[1] * horizon_s)
        if not all(math.isfinite(value) for value in (b0_x, b0_y)):
            continue
        dvx = MPC_XY_P * (decision.candidate_x - b0_x)
        dvy = MPC_XY_P * (decision.candidate_y - b0_y)
        deltas.append(TimedReferenceDelta(bag_time_s, dvx, dvy, math.hypot(dvx, dvy)))

    deltas.sort(key=lambda item: item.time_s)
    delta_times = [item.time_s for item in deltas]

    def projection_at(time_s: float) -> tuple[float, float] | None:
        delta = nearest(deltas, delta_times, time_s)
        deck_truth = interpolate_deck(deck, time_s)
        uav_truth = interpolate_uav(uav, time_s)
        if delta is None or deck_truth is None or uav_truth is None:
            return None
        rvx = deck_truth.velocity_x - uav_truth[2]
        rvy = deck_truth.velocity_y - uav_truth[3]
        norm = math.hypot(rvx, rvy)
        if norm <= 1.0e-9:
            return None
        projection = (delta.dvx * rvx + delta.dvy * rvy) / norm
        return projection, delta.norm

    streaks: list[dict[str, Any]] = []
    start_index: int | None = None
    previous_zero_time: float | None = None
    for index, (time_s, mask) in enumerate(rejects):
        if mask == 0:
            if (
                start_index is None
                or previous_zero_time is None
                or time_s - previous_zero_time > MAX_CONTINUITY_GAP_S
            ):
                start_index = index
            previous_zero_time = time_s
            continue
        if start_index is None or previous_zero_time is None:
            continue

        start_time = rejects[start_index][0]
        end_time = previous_zero_time
        duration = end_time - start_time
        tail_projections: list[float] = []
        tail_delta_norms: list[float] = []
        for sample_time, sample_mask in rejects[start_index:index]:
            if sample_mask != 0 or sample_time < end_time - TAIL_WINDOW_S:
                continue
            value = projection_at(sample_time)
            if value is None:
                continue
            tail_projections.append(value[0])
            tail_delta_norms.append(value[1])
        breaker = projection_at(time_s)
        streaks.append(
            {
                "start_time_s": start_time,
                "end_time_s": end_time,
                "duration_s": duration,
                "breaker_time_s": time_s,
                "breaker_mask": mask,
                "breaker_reasons": decode(mask),
                "relative_speed_breaker": bool(mask & RELATIVE_SPEED_BIT),
                "tail_b1_extra_projection_along_true_vrel_mps": summary(tail_projections),
                "tail_b1_extra_velocity_norm_mps": summary(tail_delta_norms),
                "breaker_b1_extra_projection_along_true_vrel_mps": breaker[0] if breaker else None,
                "breaker_b1_extra_velocity_norm_mps": breaker[1] if breaker else None,
            }
        )
        start_index = None
        previous_zero_time = None

    long_streaks = [item for item in streaks if float(item["duration_s"]) >= LONG_STREAK_S]
    very_long = [item for item in streaks if float(item["duration_s"]) >= VERY_LONG_STREAK_S]
    long_speed_breaks = [item for item in long_streaks if item["relative_speed_breaker"]]

    def classify(items: Sequence[dict[str, Any]], key: str) -> dict[str, Any]:
        values = [float(item[key]) for item in items if item.get(key) is not None]
        anti = sum(value < -PROJECTION_EPS_MPS for value in values)
        assist = sum(value > PROJECTION_EPS_MPS for value in values)
        neutral = len(values) - anti - assist
        return {
            "sample_count": len(values),
            "projection_mps": summary(values),
            "anti_damping_fraction": anti / len(values) if values else None,
            "assisting_fraction": assist / len(values) if values else None,
            "neutral_fraction": neutral / len(values) if values else None,
        }

    tail_medians = [
        float(item["tail_b1_extra_projection_along_true_vrel_mps"]["p50"])
        for item in long_speed_breaks
        if item["tail_b1_extra_projection_along_true_vrel_mps"]["p50"] is not None
    ]
    reason_counter: Counter[str] = Counter()
    for item in long_streaks:
        reason_counter.update(item["breaker_reasons"])

    return {
        "bag": str(bag),
        "timing_basis": "rosbag receipt time; deck Ground Truth offline only; UAV velocity from PX4 local position",
        "px4_xy_position_gain": MPC_XY_P,
        "terminated_streak_count": len(streaks),
        "long_streak_count_ge_0p20s": len(long_streaks),
        "very_long_streak_count_ge_0p40s": len(very_long),
        "long_breaker_reason_counts": dict(reason_counter.most_common()),
        "long_relative_speed_break_count": len(long_speed_breaks),
        "long_speed_break_tail_median_projection_mps": summary(tail_medians),
        "long_speed_break_tail_median_classification": {
            "count": len(tail_medians),
            "anti_damping_fraction": (
                sum(value < -PROJECTION_EPS_MPS for value in tail_medians) / len(tail_medians)
                if tail_medians else None
            ),
            "assisting_fraction": (
                sum(value > PROJECTION_EPS_MPS for value in tail_medians) / len(tail_medians)
                if tail_medians else None
            ),
        },
        "long_speed_break_breaker_projection": classify(
            long_speed_breaks, "breaker_b1_extra_projection_along_true_vrel_mps"
        ),
        "streaks": streaks,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]

    total_speed_breaks = sum(int(item["long_relative_speed_break_count"]) for item in episodes)
    tail_values: list[float] = []
    breaker_values: list[float] = []
    for episode in episodes:
        for streak in episode["streaks"]:
            if float(streak["duration_s"]) < LONG_STREAK_S or not streak["relative_speed_breaker"]:
                continue
            tail = streak["tail_b1_extra_projection_along_true_vrel_mps"]["p50"]
            breaker = streak["breaker_b1_extra_projection_along_true_vrel_mps"]
            if tail is not None:
                tail_values.append(float(tail))
            if breaker is not None:
                breaker_values.append(float(breaker))

    def fractions(values: Sequence[float]) -> dict[str, Any]:
        if not values:
            return {"count": 0, "anti_damping_fraction": None, "assisting_fraction": None, "projection_mps": summary([])}
        return {
            "count": len(values),
            "anti_damping_fraction": sum(value < -PROJECTION_EPS_MPS for value in values) / len(values),
            "assisting_fraction": sum(value > PROJECTION_EPS_MPS for value in values) / len(values),
            "projection_mps": summary(values),
        }

    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnosis only",
        "candidate_question": "whether capture-phase taper from B1 toward B0 is causally justified",
        "projection_semantics": "positive B1-minus-B0 PX4 position-loop velocity is damping true v_rel; negative is anti-damping",
        "tail_window_s": TAIL_WINDOW_S,
        "long_streak_threshold_s": LONG_STREAK_S,
        "episodes": episodes,
        "aggregate": {
            "long_relative_speed_break_count": total_speed_breaks,
            "tail_median_projection_at_long_speed_breaks": fractions(tail_values),
            "breaker_projection_at_long_speed_breaks": fractions(breaker_values),
        },
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
