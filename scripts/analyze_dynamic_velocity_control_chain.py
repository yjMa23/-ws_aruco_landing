#!/usr/bin/env python3
"""Decompose true dynamic relative-speed error across the high-level velocity command and UAV response.

Offline-only diagnostic. For each WAIT_LANDING_WINDOW sample it compares:
- GT deck horizontal velocity;
- `/landing/tracking_velocity_setpoint` horizontal command;
- PX4 actual horizontal velocity;
- `/landing/effective_relative_velocity_gain`.

This separates high-level command mismatch from low-level UAV velocity-tracking mismatch.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence, TypeVar

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
)
from evaluate_deck_motion_shadow import load_ros_modules

COMMAND_TOPIC = "/landing/tracking_velocity_setpoint"
GAIN_TOPIC = "/landing/effective_relative_velocity_gain"
PAIR_TOLERANCE_S = 0.06


@dataclass(frozen=True)
class TimedVector2:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class TimedScalar:
    time_s: float
    value: float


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


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


T = TypeVar("T")


def nearest(samples: Sequence[T], times: Sequence[float], time_s: float) -> T | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def interpolate_uav(
    samples: Sequence[tuple[float, float, float, float, float]], time_s: float
) -> tuple[float, float] | None:
    if not samples or time_s < samples[0][0] or time_s > samples[-1][0]:
        return None
    times = [sample[0] for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper][0] - time_s) <= 1.0e-6:
        return samples[upper][3], samples[upper][4]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after[0] - before[0]
    if span <= 0.0:
        return None
    ratio = (time_s - before[0]) / span
    return (
        before[3] + ratio * (after[3] - before[3]),
        before[4] + ratio * (after[4] - before[4]),
    )


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {COMMAND_TOPIC, GAIN_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    commands: list[TimedVector2] = []
    gains: list[TimedScalar] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == COMMAND_TOPIC:
            x = float(message.twist.linear.x)
            y = float(message.twist.linear.y)
            if math.isfinite(x) and math.isfinite(y):
                commands.append(TimedVector2(time_s, x, y))
        else:
            value = float(message.data)
            if math.isfinite(value):
                gains.append(TimedScalar(time_s, value))

    commands.sort(key=lambda item: item.time_s)
    gains.sort(key=lambda item: item.time_s)
    gain_times = [item.time_s for item in gains]

    true_relative_speed: list[float] = []
    command_to_deck_error: list[float] = []
    uav_to_command_error: list[float] = []
    command_speed: list[float] = []
    deck_speed: list[float] = []
    uav_speed: list[float] = []
    effective_gain: list[float] = []
    command_closer_to_deck_than_uav = 0
    paired = 0

    for command in commands:
        deck_truth = interpolate_deck(deck, command.time_s)
        uav_velocity = interpolate_uav(uav, command.time_s)
        if deck_truth is None or uav_velocity is None:
            continue
        uav_vx, uav_vy = uav_velocity
        deck_vx = deck_truth.velocity_x
        deck_vy = deck_truth.velocity_y
        command_deck = math.hypot(command.x - deck_vx, command.y - deck_vy)
        uav_command = math.hypot(uav_vx - command.x, uav_vy - command.y)
        actual_relative = math.hypot(deck_vx - uav_vx, deck_vy - uav_vy)
        command_to_deck_error.append(command_deck)
        uav_to_command_error.append(uav_command)
        true_relative_speed.append(actual_relative)
        command_speed.append(math.hypot(command.x, command.y))
        deck_speed.append(math.hypot(deck_vx, deck_vy))
        uav_speed.append(math.hypot(uav_vx, uav_vy))
        if command_deck < actual_relative:
            command_closer_to_deck_than_uav += 1
        gain = nearest(gains, gain_times, command.time_s)
        if gain is not None:
            effective_gain.append(gain.value)
        paired += 1

    if paired == 0:
        raise RuntimeError(f"{bag}: no command/deck/UAV samples could be paired")

    return {
        "bag": str(bag),
        "timing_basis": "rosbag receipt time; Ground Truth offline only",
        "paired_wait_samples": paired,
        "true_horizontal_relative_speed_mps": summary(true_relative_speed),
        "high_level_command_minus_gt_deck_velocity_mps": summary(command_to_deck_error),
        "px4_actual_minus_high_level_command_velocity_mps": summary(uav_to_command_error),
        "gt_deck_speed_mps": summary(deck_speed),
        "command_speed_mps": summary(command_speed),
        "uav_speed_mps": summary(uav_speed),
        "effective_relative_velocity_gain": summary(effective_gain),
        "fraction_high_level_command_closer_to_deck_than_actual_uav":
            command_closer_to_deck_than_uav / paired,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    episodes = [evaluate_episode(path) for path in args.bags]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnostic only",
        "episodes": episodes,
        "aggregate": {
            "worst_high_level_command_minus_deck_p95_mps": max(
                float(item["high_level_command_minus_gt_deck_velocity_mps"]["p95"])
                for item in episodes
            ),
            "worst_uav_minus_command_p95_mps": max(
                float(item["px4_actual_minus_high_level_command_velocity_mps"]["p95"])
                for item in episodes
            ),
            "worst_true_relative_speed_p95_mps": max(
                float(item["true_horizontal_relative_speed_mps"]["p95"])
                for item in episodes
            ),
            "minimum_fraction_command_closer_to_deck_than_actual_uav": min(
                float(item["fraction_high_level_command_closer_to_deck_than_actual_uav"])
                for item in episodes
            ),
        },
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
