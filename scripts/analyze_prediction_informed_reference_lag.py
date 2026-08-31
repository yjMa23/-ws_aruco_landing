#!/usr/bin/env python3
"""Diagnose baseline horizontal tracking lag before choosing a prediction-informed reference horizon."""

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
    LANDING_STATE_TOPIC,
    LOCAL_POSITION_TOPIC,
    WORLD_ORIGIN,
    finite,
    load_ros_modules,
)
from evaluate_horizontal_tracking import GeodeticPosition, world_enu_to_local_ned

WAIT_STATE = "WAIT_LANDING_WINDOW"
LAG_GRID_S = tuple(0.05 * index for index in range(11))
TIME_TOLERANCE_S = 1.0e-6


@dataclass(frozen=True)
class TimedVector2:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class TimedDeckSample:
    time_s: float
    position_x: float
    position_y: float
    velocity_x: float
    velocity_y: float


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


def interpolate_deck(samples: Sequence[TimedDeckSample], time_s: float) -> TimedDeckSample | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= TIME_TOLERANCE_S:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    lower = upper - 1
    before = samples[lower]
    after = samples[upper]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    return TimedDeckSample(
        time_s,
        before.position_x + ratio * (after.position_x - before.position_x),
        before.position_y + ratio * (after.position_y - before.position_y),
        before.velocity_x + ratio * (after.velocity_x - before.velocity_x),
        before.velocity_y + ratio * (after.velocity_y - before.velocity_y),
    )


def latest_state(states: Sequence[tuple[float, str]], time_s: float) -> str | None:
    if not states:
        return None
    times = [sample[0] for sample in states]
    index = bisect.bisect_right(times, time_s) - 1
    return states[index][1] if index >= 0 else None


def lag_rmse(
    uav_samples: Sequence[tuple[float, float, float, float, float]],
    deck_samples: Sequence[TimedDeckSample],
    lag_s: float,
) -> tuple[float | None, int]:
    squared_errors: list[float] = []
    for time_s, uav_x, uav_y, _, _ in uav_samples:
        deck = interpolate_deck(deck_samples, time_s - lag_s)
        if deck is None:
            continue
        dx = uav_x - deck.position_x
        dy = uav_y - deck.position_y
        squared_errors.append(dx * dx + dy * dy)
    if not squared_errors:
        return None, 0
    return math.sqrt(sum(squared_errors) / len(squared_errors)), len(squared_errors)


def select_global_lookahead(best_lags_s: Sequence[float]) -> dict[str, Any]:
    if not best_lags_s:
        raise ValueError("no episode lag estimates")
    median = percentile(best_lags_s, 0.50)
    p05 = percentile(best_lags_s, 0.05)
    p95 = percentile(best_lags_s, 0.95)
    assert median is not None and p05 is not None and p95 is not None
    rounded = round(median / 0.05) * 0.05
    selected = min(0.50, max(0.10, rounded))
    spread = p95 - p05
    return {
        "episode_lag_median_s": median,
        "episode_lag_p05_s": p05,
        "episode_lag_p95_s": p95,
        "episode_lag_p95_minus_p05_s": spread,
        "single_lookahead_supported": spread <= 0.25 + TIME_TOLERANCE_S,
        "selected_lookahead_s": selected if spread <= 0.25 + TIME_TOLERANCE_S else None,
    }


def load_episode(bag_path: Path) -> tuple[list[TimedDeckSample], list[tuple[float, float, float, float, float]], list[tuple[float, str]]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {GROUND_TRUTH_TOPIC, LOCAL_POSITION_TOPIC, LANDING_STATE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    raw_deck: list[tuple[float, tuple[float, float, float], tuple[float, float, float]]] = []
    local_positions: list[tuple[float, Any]] = []
    states: list[tuple[float, str]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        time_s = timestamp_ns * 1.0e-9
        if topic == GROUND_TRUTH_TOPIC:
            pose = message.pose.pose.position
            twist = message.twist.twist.linear
            values = (pose.x, pose.y, pose.z, twist.x, twist.y, twist.z)
            if finite(values):
                raw_deck.append(
                    (time_s, (pose.x, pose.y, pose.z), (twist.y, twist.x, -twist.z))
                )
        elif topic == LOCAL_POSITION_TOPIC:
            values = (float(message.x), float(message.y), float(message.vx), float(message.vy))
            if finite(values) and bool(message.xy_valid) and bool(message.v_xy_valid):
                local_positions.append((time_s, message))
        else:
            states.append((time_s, str(message.data)))

    reference = next(
        (
            message for _, message in local_positions
            if bool(message.xy_global) and bool(message.z_global)
            and finite((message.ref_lat, message.ref_lon, message.ref_alt))
        ),
        None,
    )
    if reference is None:
        raise RuntimeError("no valid PX4 local geodetic reference")
    local_origin = GeodeticPosition(
        float(reference.ref_lat), float(reference.ref_lon), float(reference.ref_alt)
    )

    deck_samples: list[TimedDeckSample] = []
    for time_s, position_enu, velocity_ned in raw_deck:
        position_ned = world_enu_to_local_ned(position_enu, WORLD_ORIGIN, local_origin)
        deck_samples.append(
            TimedDeckSample(
                time_s,
                float(position_ned[0]),
                float(position_ned[1]),
                float(velocity_ned[0]),
                float(velocity_ned[1]),
            )
        )
    deck_samples.sort(key=lambda item: item.time_s)
    states.sort()

    active_uav: list[tuple[float, float, float, float, float]] = []
    for time_s, message in local_positions:
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        active_uav.append(
            (time_s, float(message.x), float(message.y), float(message.vx), float(message.vy))
        )
    if not active_uav:
        raise RuntimeError("no WAIT_LANDING_WINDOW local-position samples")
    return deck_samples, active_uav, states


def evaluate_episode(bag_path: Path) -> dict[str, Any]:
    deck, uav, _ = load_episode(bag_path)
    current_errors: list[float] = []
    relative_speeds: list[float] = []
    for time_s, uav_x, uav_y, uav_vx, uav_vy in uav:
        truth = interpolate_deck(deck, time_s)
        if truth is None:
            continue
        current_errors.append(math.hypot(truth.position_x - uav_x, truth.position_y - uav_y))
        relative_speeds.append(math.hypot(truth.velocity_x - uav_vx, truth.velocity_y - uav_vy))

    lag_results: list[dict[str, Any]] = []
    for lag_s in LAG_GRID_S:
        rmse, count = lag_rmse(uav, deck, lag_s)
        lag_results.append({"lag_s": lag_s, "rmse_m": rmse, "count": count})
    valid_lags = [item for item in lag_results if item["rmse_m"] is not None]
    if not valid_lags:
        raise RuntimeError("no lag candidates could be scored")
    best = min(valid_lags, key=lambda item: (item["rmse_m"], item["lag_s"]))

    return {
        "bag": str(bag_path),
        "wait_sample_count": len(current_errors),
        "horizontal_error_rmse_m": math.sqrt(sum(value * value for value in current_errors) / len(current_errors)),
        "horizontal_error_p95_m": percentile(current_errors, 0.95),
        "relative_speed_rmse_mps": math.sqrt(sum(value * value for value in relative_speeds) / len(relative_speeds)),
        "relative_speed_p95_mps": percentile(relative_speeds, 0.95),
        "horizontal_error_enter_fraction": sum(value <= 0.15 for value in current_errors) / len(current_errors),
        "relative_speed_enter_fraction": sum(value <= 0.15 for value in relative_speeds) / len(relative_speeds),
        "best_lag_s": best["lag_s"],
        "best_lag_rmse_m": best["rmse_m"],
        "lag_grid": lag_results,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", type=Path, nargs="+")
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    episodes = [evaluate_episode(path) for path in args.bags]
    selection = select_global_lookahead([float(item["best_lag_s"]) for item in episodes])
    result = {
        "schema_version": 1,
        "timing_basis": "rosbag receipt time; diagnostic-only 0.05 s lag grid",
        "active_state": WAIT_STATE,
        "lag_grid_s": list(LAG_GRID_S),
        "episodes": episodes,
        "selection": selection,
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0 if selection["single_lookahead_supported"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
