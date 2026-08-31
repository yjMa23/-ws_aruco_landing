#!/usr/bin/env python3
"""Diagnose axis dominance in dynamic Landing Window readiness failures.

Ground Truth is offline diagnostic only. The script keeps the frozen Reactive Landing
Window thresholds unchanged and attributes terminated zero-mask streaks to the axis
with the larger absolute GT error or relative-velocity component at the breaker.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from analyze_readiness_break_mechanisms import interpolate_uav
from evaluate_deck_motion_shadow import load_ros_modules

REJECT_TOPIC = "/landing/window_reject_reasons"
HORIZONTAL_ERROR_BIT = 1 << 4
RELATIVE_SPEED_BIT = 1 << 5
MAX_CONTINUITY_GAP_S = 0.15
LONG_STREAK_S = 0.20


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def dominant_axis(x: float, y: float) -> str:
    return "x" if abs(x) >= abs(y) else "y"


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if REJECT_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {REJECT_TOPIC}")
    message_type = get_message(topic_types[REJECT_TOPIC])
    rejects: list[tuple[float, int]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != REJECT_TOPIC:
            continue
        time_s = timestamp_ns * 1e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_type)
        rejects.append((time_s, int(message.data)))
    rejects.sort()

    abs_ex: list[float] = []
    abs_ey: list[float] = []
    abs_vx: list[float] = []
    abs_vy: list[float] = []
    for time_s, _ in rejects:
        d = interpolate_deck(deck, time_s)
        u = interpolate_uav(uav, time_s)
        if d is None or u is None:
            continue
        abs_ex.append(abs(d.position_x - u[0]))
        abs_ey.append(abs(d.position_y - u[1]))
        abs_vx.append(abs(d.velocity_x - u[2]))
        abs_vy.append(abs(d.velocity_y - u[3]))

    start_index: int | None = None
    previous_zero_time: float | None = None
    breaks: list[dict[str, Any]] = []
    for index, (time_s, mask) in enumerate(rejects):
        if mask == 0:
            if start_index is None or previous_zero_time is None or time_s - previous_zero_time > MAX_CONTINUITY_GAP_S:
                start_index = index
            previous_zero_time = time_s
            continue
        if start_index is None or previous_zero_time is None:
            continue
        duration = previous_zero_time - rejects[start_index][0]
        if duration >= LONG_STREAK_S and mask & (HORIZONTAL_ERROR_BIT | RELATIVE_SPEED_BIT):
            d = interpolate_deck(deck, time_s)
            u = interpolate_uav(uav, time_s)
            if d is not None and u is not None:
                ex = d.position_x - u[0]
                ey = d.position_y - u[1]
                vx = d.velocity_x - u[2]
                vy = d.velocity_y - u[3]
                breaks.append({
                    "duration_s": duration,
                    "breaker_mask": mask,
                    "gt_ex_m": ex,
                    "gt_ey_m": ey,
                    "gt_vrel_x_mps": vx,
                    "gt_vrel_y_mps": vy,
                    "horizontal_error_dominant_axis": dominant_axis(ex, ey),
                    "relative_speed_dominant_axis": dominant_axis(vx, vy),
                })
        start_index = None
        previous_zero_time = None

    error_axes = Counter(
        item["horizontal_error_dominant_axis"]
        for item in breaks if item["breaker_mask"] & HORIZONTAL_ERROR_BIT
    )
    speed_axes = Counter(
        item["relative_speed_dominant_axis"]
        for item in breaks if item["breaker_mask"] & RELATIVE_SPEED_BIT
    )
    return {
        "bag": str(bag),
        "wait_gt_axis_metrics": {
            "abs_error_x_m": summary(abs_ex),
            "abs_error_y_m": summary(abs_ey),
            "abs_relative_velocity_x_mps": summary(abs_vx),
            "abs_relative_velocity_y_mps": summary(abs_vy),
        },
        "long_streak_break_count": len(breaks),
        "horizontal_error_break_dominant_axis_counts": dict(error_axes),
        "relative_speed_break_dominant_axis_counts": dict(speed_axes),
        "long_streak_breaks": breaks,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    error_axes: Counter[str] = Counter()
    speed_axes: Counter[str] = Counter()
    for episode in episodes:
        error_axes.update(episode["horizontal_error_break_dominant_axis_counts"])
        speed_axes.update(episode["relative_speed_break_dominant_axis_counts"])
    total_error = sum(error_axes.values())
    total_speed = sum(speed_axes.values())
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnostic only",
        "episodes": episodes,
        "aggregate": {
            "horizontal_error_break_dominant_axis_counts": dict(error_axes),
            "relative_speed_break_dominant_axis_counts": dict(speed_axes),
            "horizontal_error_x_fraction": error_axes["x"] / total_error if total_error else None,
            "relative_speed_x_fraction": speed_axes["x"] / total_speed if total_speed else None,
        },
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
