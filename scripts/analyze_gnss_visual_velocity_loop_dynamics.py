#!/usr/bin/env python3
"""Identify the PX4 horizontal velocity-loop response from GNSS-visual velocity-only runs.

Offline diagnostic only.  For WAIT_LANDING_WINDOW samples, fit

    a_uav(t) = k * (v_cmd(t - delay) - v_uav(t))

with one scalar k shared by both horizontal axes and both seed-1 development episodes.
The delay is selected from a fixed 0..0.30 s grid in 0.025 s increments.  The outer-loop
position gain for v_cmd = v_deck + k_p e has the idealized critical-damping value k/4.
This script does not modify online control or use Ground Truth.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state, percentile
from evaluate_deck_motion_shadow import load_ros_modules

COMMAND_TOPIC = "/landing/tracking_velocity_setpoint"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
STATE_TOPIC = "/landing/state"
LAG_GRID_S = tuple(0.025 * index for index in range(13))
MAX_PAIR_GAP_S = 0.04
MIN_VELOCITY_ERROR_MPS = 0.05


@dataclass(frozen=True)
class VectorSample:
    time_s: float
    x: float
    y: float


def percentile_summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def interpolate(samples: Sequence[VectorSample], time_s: float) -> VectorSample | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [item.time_s for item in samples]
    index = bisect.bisect_left(times, time_s)
    if index < len(samples) and abs(samples[index].time_s - time_s) <= 1.0e-9:
        return samples[index]
    if index == 0 or index >= len(samples):
        return None
    before, after = samples[index - 1], samples[index]
    span = after.time_s - before.time_s
    if span <= 0.0 or span > 0.15:
        return None
    ratio = (time_s - before.time_s) / span
    return VectorSample(
        time_s,
        before.x + ratio * (after.x - before.x),
        before.y + ratio * (after.y - before.y),
    )


def finite_difference(samples: Sequence[VectorSample]) -> list[VectorSample]:
    result: list[VectorSample] = []
    for index in range(1, len(samples) - 1):
        before, center, after = samples[index - 1], samples[index], samples[index + 1]
        dt_s = after.time_s - before.time_s
        if dt_s <= 0.0 or dt_s > 0.10:
            continue
        result.append(VectorSample(
            center.time_s,
            (after.x - before.x) / dt_s,
            (after.y - before.y) / dt_s,
        ))
    return result


def load_bag(bag: Path) -> tuple[list[VectorSample], list[VectorSample], list[VectorSample]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {COMMAND_TOPIC, LOCAL_POSITION_TOPIC, STATE_TOPIC}
    missing = required - types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing {sorted(missing)}")
    message_types = {topic: get_message(types[topic]) for topic in required}
    states: list[tuple[float, str]] = []
    raw_commands: list[VectorSample] = []
    raw_velocities: list[VectorSample] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == STATE_TOPIC:
            states.append((time_s, str(message.data)))
        elif topic == COMMAND_TOPIC:
            x = float(message.twist.linear.x)
            y = float(message.twist.linear.y)
            if math.isfinite(x) and math.isfinite(y):
                raw_commands.append(VectorSample(time_s, x, y))
        else:
            if bool(message.v_xy_valid):
                x, y = float(message.vx), float(message.vy)
                if math.isfinite(x) and math.isfinite(y):
                    raw_velocities.append(VectorSample(time_s, x, y))
    states.sort()
    commands = [item for item in raw_commands if latest_state(states, item.time_s) == WAIT_STATE]
    velocities = [item for item in raw_velocities if latest_state(states, item.time_s) == WAIT_STATE]
    accelerations = finite_difference(velocities)
    return commands, velocities, accelerations


def fit_for_lag(
    episodes: Sequence[tuple[list[VectorSample], list[VectorSample], list[VectorSample]]],
    lag_s: float,
) -> dict[str, Any]:
    numerator = 0.0
    denominator = 0.0
    paired: list[tuple[float, float, float, float]] = []
    for commands, velocities, accelerations in episodes:
        for acceleration in accelerations:
            command = interpolate(commands, acceleration.time_s - lag_s)
            velocity = interpolate(velocities, acceleration.time_s)
            if command is None or velocity is None:
                continue
            ex, ey = command.x - velocity.x, command.y - velocity.y
            if math.hypot(ex, ey) < MIN_VELOCITY_ERROR_MPS:
                continue
            numerator += ex * acceleration.x + ey * acceleration.y
            denominator += ex * ex + ey * ey
            paired.append((ex, ey, acceleration.x, acceleration.y))
    if denominator <= 1.0e-12 or not paired:
        raise RuntimeError(f"no usable samples for lag {lag_s}")
    gain = numerator / denominator
    residuals = [
        math.hypot(ax - gain * ex, ay - gain * ey)
        for ex, ey, ax, ay in paired
    ]
    return {
        "lag_s": lag_s,
        "sample_count": len(paired),
        "velocity_loop_gain_per_s": gain,
        "time_constant_s": 1.0 / gain if gain > 0.0 else None,
        "residual_acceleration_error_mps2": percentile_summary(residuals),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [load_bag(path) for path in args.bags]
    candidates = [fit_for_lag(episodes, lag) for lag in LAG_GRID_S]
    selected = min(
        candidates,
        key=lambda item: (
            float(item["residual_acceleration_error_mps2"]["p95"]),
            float(item["residual_acceleration_error_mps2"]["rmse"]),
            float(item["lag_s"]),
        ),
    )
    k = float(selected["velocity_loop_gain_per_s"])
    critical_gain = k / 4.0 if k > 0.0 else None
    rounded_gain = round(critical_gain / 0.05) * 0.05 if critical_gain is not None else None
    result = {
        "schema_version": 1,
        "ground_truth_usage": "none",
        "model": "a_uav(t) = k * (v_cmd(t-delay) - v_uav(t))",
        "development_bags": [str(path) for path in args.bags],
        "lag_grid_s": list(LAG_GRID_S),
        "candidates": candidates,
        "selected": selected,
        "critical_damping_outer_position_gain": critical_gain,
        "single_candidate_gain_rounded_0p05": rounded_gain,
        "note": "candidate gain is derived from seed1 loop dynamics; held-out seeds must not retune it",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
