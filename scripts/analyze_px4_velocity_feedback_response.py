#!/usr/bin/env python3
"""Diagnose same-cycle PX4 horizontal velocity-feedback response.

Offline-only. For WAIT_LANDING_WINDOW samples, reconstruct the horizontal velocity
reference entering PX4 PositionControl,

    v_sp = MPC_XY_P * (p_sp - p) + v_ff,

finite-difference PX4 VehicleLocalPosition velocity to obtain actual horizontal
acceleration, and subtract the recorded TrajectorySetpoint acceleration feedforward.
The residual acceleration contains the PX4 velocity-loop feedback plus plant/model
mismatch. Its projection along velocity error `v_sp-v` is a same-cycle diagnostic that
is not shifted by the 0.45 s B1 position lookahead.

This is diagnostic only and does not identify P/I/D terms individually.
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

TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
LANDING_STATE_TOPIC = "/landing/state"
MPC_XY_P = 0.95
VELOCITY_ERROR_MIN_MPS = 0.15
PAIR_TOLERANCE_S = 0.03
MAX_ACCEL_DIFF_DT_S = 0.06


@dataclass(frozen=True)
class TimedLocal:
    time_s: float
    x: float
    y: float
    vx: float
    vy: float


@dataclass(frozen=True)
class TimedSetpoint:
    time_s: float
    px: float
    py: float
    vx: float
    vy: float
    ax: float
    ay: float


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "mean": None, "p50": None, "p95": None, "min": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "min": min(values),
        "max": max(values),
    }


def interpolate_local(samples: Sequence[TimedLocal], time_s: float) -> TimedLocal | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= 1.0e-6:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    dt_s = after.time_s - before.time_s
    if dt_s <= 0.0:
        return None
    ratio = (time_s - before.time_s) / dt_s
    return TimedLocal(
        time_s,
        before.x + ratio * (after.x - before.x),
        before.y + ratio * (after.y - before.y),
        before.vx + ratio * (after.vx - before.vx),
        before.vy + ratio * (after.vy - before.vy),
    )


def differentiated_acceleration(samples: Sequence[TimedLocal]) -> list[tuple[float, float, float]]:
    result: list[tuple[float, float, float]] = []
    for index, sample in enumerate(samples):
        if index == 0 or index + 1 >= len(samples):
            continue
        before = samples[index - 1]
        after = samples[index + 1]
        dt_s = after.time_s - before.time_s
        if dt_s <= 0.0 or dt_s > MAX_ACCEL_DIFF_DT_S:
            continue
        ax = (after.vx - before.vx) / dt_s
        ay = (after.vy - before.vy) / dt_s
        if math.isfinite(ax) and math.isfinite(ay):
            result.append((sample.time_s, ax, ay))
    return result


def nearest_accel(
    samples: Sequence[tuple[float, float, float]], times: Sequence[float], time_s: float
) -> tuple[float, float] | None:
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
    return samples[best][1], samples[best][2]


def load_episode(bag: Path) -> tuple[list[TimedLocal], list[TimedSetpoint]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {TRAJECTORY_SETPOINT_TOPIC, LOCAL_POSITION_TOPIC, LANDING_STATE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    states: list[tuple[float, str]] = []
    local_raw: list[TimedLocal] = []
    setpoint_raw: list[TimedSetpoint] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == LANDING_STATE_TOPIC:
            states.append((time_s, str(message.data)))
        elif topic == LOCAL_POSITION_TOPIC:
            values = (float(message.x), float(message.y), float(message.vx), float(message.vy))
            if bool(message.xy_valid) and bool(message.v_xy_valid) and all(math.isfinite(value) for value in values):
                local_raw.append(TimedLocal(time_s, *values))
        else:
            raw_accel = (float(message.acceleration[0]), float(message.acceleration[1]))
            ax = raw_accel[0] if math.isfinite(raw_accel[0]) else 0.0
            ay = raw_accel[1] if math.isfinite(raw_accel[1]) else 0.0
            values = (
                float(message.position[0]), float(message.position[1]),
                float(message.velocity[0]), float(message.velocity[1]), ax, ay,
            )
            if all(math.isfinite(value) for value in values):
                setpoint_raw.append(TimedSetpoint(time_s, *values))
    states.sort()
    local_raw.sort(key=lambda item: item.time_s)
    setpoint_raw.sort(key=lambda item: item.time_s)
    local = [item for item in local_raw if latest_state(states, item.time_s) == WAIT_STATE]
    setpoints = [item for item in setpoint_raw if latest_state(states, item.time_s) == WAIT_STATE]
    if not local or not setpoints:
        raise RuntimeError(f"{bag}: no WAIT samples")
    return local, setpoints


def evaluate_episode(bag: Path) -> dict[str, Any]:
    local, setpoints = load_episode(bag)
    acceleration = differentiated_acceleration(local)
    accel_times = [item[0] for item in acceleration]

    velocity_error_norms: list[float] = []
    actual_accel_along_error: list[float] = []
    feedforward_along_error: list[float] = []
    residual_along_error: list[float] = []
    residual_effective_gain: list[float] = []
    actual_effective_gain: list[float] = []
    positive_residual = negative_residual = neutral_residual = 0
    eligible = 0

    for setpoint in setpoints:
        state = interpolate_local(local, setpoint.time_s)
        actual_accel = nearest_accel(acceleration, accel_times, setpoint.time_s)
        if state is None or actual_accel is None:
            continue
        vsp_x = MPC_XY_P * (setpoint.px - state.x) + setpoint.vx
        vsp_y = MPC_XY_P * (setpoint.py - state.y) + setpoint.vy
        error_x = vsp_x - state.vx
        error_y = vsp_y - state.vy
        error_norm = math.hypot(error_x, error_y)
        if error_norm < VELOCITY_ERROR_MIN_MPS:
            continue
        eligible += 1
        ux = error_x / error_norm
        uy = error_y / error_norm
        actual_projection = actual_accel[0] * ux + actual_accel[1] * uy
        ff_projection = setpoint.ax * ux + setpoint.ay * uy
        residual_projection = actual_projection - ff_projection
        velocity_error_norms.append(error_norm)
        actual_accel_along_error.append(actual_projection)
        feedforward_along_error.append(ff_projection)
        residual_along_error.append(residual_projection)
        residual_effective_gain.append(residual_projection / error_norm)
        actual_effective_gain.append(actual_projection / error_norm)
        if residual_projection > 0.05:
            positive_residual += 1
        elif residual_projection < -0.05:
            negative_residual += 1
        else:
            neutral_residual += 1

    if eligible == 0:
        raise RuntimeError(f"{bag}: no velocity-error samples >= threshold")
    return {
        "bag": str(bag),
        "velocity_error_threshold_mps": VELOCITY_ERROR_MIN_MPS,
        "eligible_sample_count": eligible,
        "velocity_error_norm_mps": summary(velocity_error_norms),
        "actual_acceleration_projection_along_velocity_error_mps2": summary(actual_accel_along_error),
        "trajectory_acceleration_feedforward_projection_mps2": summary(feedforward_along_error),
        "actual_minus_feedforward_projection_mps2": summary(residual_along_error),
        "residual_effective_gain_per_s": summary(residual_effective_gain),
        "actual_effective_gain_per_s": summary(actual_effective_gain),
        "residual_direction_fraction": {
            "positive_gt_0p05": positive_residual / eligible,
            "negative_lt_minus_0p05": negative_residual / eligible,
            "neutral": neutral_residual / eligible,
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    result = {
        "schema_version": 1,
        "scope": "same-cycle PX4 velocity feedback plus plant diagnostic; Ground Truth not used",
        "px4_defaults": {
            "MPC_XY_P": 0.95,
            "MPC_XY_VEL_P_ACC": 1.8,
            "MPC_XY_VEL_I_ACC": 0.4,
            "MPC_XY_VEL_D_ACC": 0.2,
        },
        "episodes": episodes,
        "aggregate": {
            "residual_effective_gain_per_s": summary([
                float(item["residual_effective_gain_per_s"]["p50"]) for item in episodes
            ]),
            "minimum_positive_residual_fraction": min(
                float(item["residual_direction_fraction"]["positive_gt_0p05"])
                for item in episodes
            ),
            "maximum_negative_residual_fraction": max(
                float(item["residual_direction_fraction"]["negative_lt_minus_0p05"])
                for item in episodes
            ),
        },
        "interpretation_note": (
            "The residual is not an identified P gain: integral, derivative, plant dynamics, attitude/thrust limits, "
            "and finite-difference noise remain. Use only to decide whether a controlled PX4 gain A/B is justified."
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
