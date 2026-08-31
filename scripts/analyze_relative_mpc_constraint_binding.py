#!/usr/bin/env python3
"""Diagnose whether Relative MPC acceleration/increment hard limits bind dynamic readiness.

Ground Truth is not used. The diagnostic only inspects recorded WAIT_LANDING_WINDOW
first-control commands and Reactive Landing Window reject masks from frozen bags.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state, load_episode
from evaluate_deck_motion_shadow import load_ros_modules

CONTROL_TOPIC = "/landing/relative_mpc/first_control"
REJECT_TOPIC = "/landing/window_reject_reasons"
MAX_ACCELERATION_MPS2 = 1.5
MAX_INCREMENT_MPS2 = 0.25
ACTIVE_TOLERANCE_MPS2 = 0.01
MAX_CONTROL_GAP_S = 0.10
MIN_LONG_STREAK_S = 0.20
TAIL_WINDOW_S = 0.10


@dataclass(frozen=True)
class Control:
    time_s: float
    x: float
    y: float


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p95": None, "max": None}
    ordered = sorted(values)
    position = 0.95 * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        p95 = ordered[lower]
    else:
        weight = position - lower
        p95 = ordered[lower] * (1.0 - weight) + ordered[upper] * weight
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p95": float(p95),
        "max": max(values),
    }


def nearest_control_index(times: Sequence[float], time_s: float) -> int | None:
    if not times:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(times):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    return best if abs(times[best] - time_s) <= 0.035 else None


def acceleration_binding(control: Control) -> bool:
    return (
        abs(control.x) >= MAX_ACCELERATION_MPS2 - ACTIVE_TOLERANCE_MPS2
        or abs(control.y) >= MAX_ACCELERATION_MPS2 - ACTIVE_TOLERANCE_MPS2
    )


def increment_value(previous: Control, current: Control) -> float | None:
    if current.time_s <= previous.time_s or current.time_s - previous.time_s > MAX_CONTROL_GAP_S:
        return None
    return max(abs(current.x - previous.x), abs(current.y - previous.y))


def evaluate_episode(bag: Path) -> dict[str, Any]:
    _, _, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {CONTROL_TOPIC, REJECT_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    controls: list[Control] = []
    rejects: list[tuple[float, int]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == CONTROL_TOPIC:
            x = float(message.vector.x)
            y = float(message.vector.y)
            if math.isfinite(x) and math.isfinite(y):
                controls.append(Control(time_s, x, y))
        else:
            rejects.append((time_s, int(message.data)))

    controls.sort(key=lambda item: item.time_s)
    rejects.sort()
    if len(controls) < 2 or not rejects:
        raise RuntimeError(f"{bag}: insufficient WAIT control/reject data")

    increments: list[float] = []
    increment_vectors: list[tuple[float, float] | None] = [None] * len(controls)
    increment_binding_flags: list[bool] = [False] * len(controls)
    reversal_flags: list[bool] = [False] * len(controls)
    for index in range(1, len(controls)):
        increment = increment_value(controls[index - 1], controls[index])
        if increment is None:
            continue
        dx = controls[index].x - controls[index - 1].x
        dy = controls[index].y - controls[index - 1].y
        increment_vectors[index] = (dx, dy)
        increments.append(increment)
        increment_binding_flags[index] = increment >= MAX_INCREMENT_MPS2 - ACTIVE_TOLERANCE_MPS2
        previous_vector = increment_vectors[index - 1]
        if previous_vector is not None:
            previous_norm = math.hypot(*previous_vector)
            current_norm = math.hypot(dx, dy)
            if previous_norm > 0.05 and current_norm > 0.05:
                cosine = (
                    previous_vector[0] * dx + previous_vector[1] * dy
                ) / (previous_norm * current_norm)
                reversal_flags[index] = cosine < -0.5

    acceleration_binding_flags = [acceleration_binding(item) for item in controls]
    control_times = [item.time_s for item in controls]

    long_streaks: list[tuple[float, float, float]] = []
    start_time: float | None = None
    previous_zero_time: float | None = None
    for time_s, mask in rejects:
        if mask == 0:
            if start_time is None or previous_zero_time is None or time_s - previous_zero_time > 0.15:
                start_time = time_s
            previous_zero_time = time_s
            continue
        if start_time is not None and previous_zero_time is not None:
            duration = previous_zero_time - start_time
            if duration >= MIN_LONG_STREAK_S:
                long_streaks.append((start_time, previous_zero_time, time_s))
        start_time = None
        previous_zero_time = None

    tail_sample_indices: set[int] = set()
    breaker_sample_indices: set[int] = set()
    for _start, end_time, breaker_time in long_streaks:
        tail_start = end_time - TAIL_WINDOW_S
        left = bisect.bisect_left(control_times, tail_start)
        right = bisect.bisect_right(control_times, end_time)
        tail_sample_indices.update(range(left, right))
        breaker_index = nearest_control_index(control_times, breaker_time)
        if breaker_index is not None:
            breaker_sample_indices.add(breaker_index)

    def flags_for(indices: Sequence[int], flags: Sequence[bool]) -> tuple[int, int]:
        valid = [index for index in indices if 0 <= index < len(flags)]
        return sum(flags[index] for index in valid), len(valid)

    all_indices = list(range(len(controls)))
    all_acc_bind, all_acc_total = flags_for(all_indices, acceleration_binding_flags)
    all_inc_bind, all_inc_total = flags_for(all_indices[1:], increment_binding_flags)
    all_reversal, all_reversal_total = flags_for(all_indices[2:], reversal_flags)
    tail_indices = sorted(tail_sample_indices)
    breaker_indices = sorted(breaker_sample_indices)
    tail_acc_bind, tail_acc_total = flags_for(tail_indices, acceleration_binding_flags)
    tail_inc_bind, tail_inc_total = flags_for(tail_indices, increment_binding_flags)
    tail_reversal, tail_reversal_total = flags_for(tail_indices, reversal_flags)
    breaker_acc_bind, breaker_acc_total = flags_for(breaker_indices, acceleration_binding_flags)
    breaker_inc_bind, breaker_inc_total = flags_for(breaker_indices, increment_binding_flags)

    return {
        "bag": str(bag),
        "wait_control_sample_count": len(controls),
        "long_zero_mask_streak_count_ge_0p20s": len(long_streaks),
        "control_component_abs_max_mps2": max(max(abs(item.x), abs(item.y)) for item in controls),
        "control_increment_max_component_mps2": summary(increments),
        "all_wait": {
            "acceleration_limit_binding_fraction": fraction(all_acc_bind, all_acc_total),
            "increment_limit_binding_fraction": fraction(all_inc_bind, all_inc_total),
            "large_increment_direction_reversal_fraction": fraction(all_reversal, all_reversal_total),
        },
        "long_streak_tail_last_0p10s": {
            "sample_count": len(tail_indices),
            "acceleration_limit_binding_fraction": fraction(tail_acc_bind, tail_acc_total),
            "increment_limit_binding_fraction": fraction(tail_inc_bind, tail_inc_total),
            "large_increment_direction_reversal_fraction": fraction(tail_reversal, tail_reversal_total),
        },
        "long_streak_breaker_sample": {
            "sample_count": len(breaker_indices),
            "acceleration_limit_binding_fraction": fraction(breaker_acc_bind, breaker_acc_total),
            "increment_limit_binding_fraction": fraction(breaker_inc_bind, breaker_inc_total),
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "none",
        "frozen_limits": {
            "maximum_acceleration_mps2_per_axis": MAX_ACCELERATION_MPS2,
            "maximum_acceleration_increment_mps2_per_cycle_per_axis": MAX_INCREMENT_MPS2,
            "active_tolerance_mps2": ACTIVE_TOLERANCE_MPS2,
        },
        "episodes": episodes,
        "aggregate": {
            "maximum_wait_acceleration_binding_fraction": max(
                float(item["all_wait"]["acceleration_limit_binding_fraction"] or 0.0)
                for item in episodes
            ),
            "maximum_wait_increment_binding_fraction": max(
                float(item["all_wait"]["increment_limit_binding_fraction"] or 0.0)
                for item in episodes
            ),
            "maximum_tail_increment_binding_fraction": max(
                float(item["long_streak_tail_last_0p10s"]["increment_limit_binding_fraction"] or 0.0)
                for item in episodes
            ),
            "maximum_wait_large_increment_reversal_fraction": max(
                float(item["all_wait"]["large_increment_direction_reversal_fraction"] or 0.0)
                for item in episodes
            ),
            "maximum_tail_large_increment_reversal_fraction": max(
                float(item["long_streak_tail_last_0p10s"]["large_increment_direction_reversal_fraction"] or 0.0)
                for item in episodes
            ),
            "maximum_breaker_increment_binding_fraction": max(
                float(item["long_streak_breaker_sample"]["increment_limit_binding_fraction"] or 0.0)
                for item in episodes
            ),
        },
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
