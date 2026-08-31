#!/usr/bin/env python3
"""Diagnose PX4 XY velocity-loop response on frozen dynamic safe-altitude bags.

Offline-only. Reconstruct the PX4 horizontal velocity reference before velocity-loop
feedback as

    v_sp = MPC_XY_P * (p_sp - p_uav) + v_ff

from recorded TrajectorySetpoint and VehicleLocalPosition. Then compare this reference
at time t with actual PX4 local velocity at t+lag over a fixed 0..0.60 s diagnostic lag grid.
Acceleration feedforward remains part of the real closed-loop response; this script does
not pretend that velocity reference is the only low-level input.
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
PAIR_TOLERANCE_S = 0.035
LAG_GRID_S = tuple(index * 0.01 for index in range(61))


@dataclass(frozen=True)
class TimedState:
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
    vffx: float
    vffy: float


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


def interpolate_state(samples: Sequence[TimedState], time_s: float) -> TimedState | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [item.time_s for item in samples]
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
    return TimedState(
        time_s,
        before.x + ratio * (after.x - before.x),
        before.y + ratio * (after.y - before.y),
        before.vx + ratio * (after.vx - before.vx),
        before.vy + ratio * (after.vy - before.vy),
    )


def load_bag(bag: Path) -> tuple[list[TimedState], list[TimedSetpoint]]:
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

    states_raw: list[tuple[float, TimedState]] = []
    setpoints_raw: list[tuple[float, TimedSetpoint]] = []
    landing_states: list[tuple[float, str]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == LANDING_STATE_TOPIC:
            landing_states.append((time_s, str(message.data)))
        elif topic == LOCAL_POSITION_TOPIC:
            values = (float(message.x), float(message.y), float(message.vx), float(message.vy))
            if bool(message.xy_valid) and bool(message.v_xy_valid) and all(math.isfinite(value) for value in values):
                states_raw.append((time_s, TimedState(time_s, *values)))
        else:
            values = (
                float(message.position[0]), float(message.position[1]),
                float(message.velocity[0]), float(message.velocity[1]),
            )
            if all(math.isfinite(value) for value in values):
                setpoints_raw.append((time_s, TimedSetpoint(time_s, *values)))

    landing_states.sort()
    states = [item for time_s, item in states_raw if latest_state(landing_states, time_s) == WAIT_STATE]
    setpoints = [item for time_s, item in setpoints_raw if latest_state(landing_states, time_s) == WAIT_STATE]
    states.sort(key=lambda item: item.time_s)
    setpoints.sort(key=lambda item: item.time_s)
    if not states or not setpoints:
        raise RuntimeError(f"{bag}: no WAIT state/setpoint samples")
    return states, setpoints


def evaluate_episode(bag: Path) -> dict[str, Any]:
    states, setpoints = load_bag(bag)
    references: list[tuple[float, float, float]] = []
    reference_norms: list[float] = []
    for setpoint in setpoints:
        state = interpolate_state(states, setpoint.time_s)
        if state is None:
            continue
        vx = MPC_XY_P * (setpoint.px - state.x) + setpoint.vffx
        vy = MPC_XY_P * (setpoint.py - state.y) + setpoint.vffy
        if not math.isfinite(vx) or not math.isfinite(vy):
            continue
        references.append((setpoint.time_s, vx, vy))
        reference_norms.append(math.hypot(vx, vy))

    lag_rows: list[dict[str, Any]] = []
    for lag_s in LAG_GRID_S:
        errors: list[float] = []
        refs: list[tuple[float, float]] = []
        actuals: list[tuple[float, float]] = []
        for time_s, vx, vy in references:
            actual = interpolate_state(states, time_s + lag_s)
            if actual is None:
                continue
            errors.append(math.hypot(actual.vx - vx, actual.vy - vy))
            refs.append((vx, vy))
            actuals.append((actual.vx, actual.vy))
        if not errors:
            continue
        ref_mean_x = sum(item[0] for item in refs) / len(refs)
        ref_mean_y = sum(item[1] for item in refs) / len(refs)
        act_mean_x = sum(item[0] for item in actuals) / len(actuals)
        act_mean_y = sum(item[1] for item in actuals) / len(actuals)
        covariance = sum(
            (ref[0] - ref_mean_x) * (act[0] - act_mean_x)
            + (ref[1] - ref_mean_y) * (act[1] - act_mean_y)
            for ref, act in zip(refs, actuals)
        )
        ref_energy = sum(
            (ref[0] - ref_mean_x) ** 2 + (ref[1] - ref_mean_y) ** 2 for ref in refs
        )
        act_energy = sum(
            (act[0] - act_mean_x) ** 2 + (act[1] - act_mean_y) ** 2 for act in actuals
        )
        correlation = (
            covariance / math.sqrt(ref_energy * act_energy)
            if ref_energy > 1.0e-12 and act_energy > 1.0e-12
            else None
        )
        response_gain = covariance / ref_energy if ref_energy > 1.0e-12 else None
        lag_rows.append({
            "lag_s": lag_s,
            "error_mps": summary(errors),
            "vector_correlation": correlation,
            "least_squares_response_gain": response_gain,
        })

    if not lag_rows:
        raise RuntimeError(f"{bag}: no valid lag rows")
    best_rmse = min(lag_rows, key=lambda item: float(item["error_mps"]["rmse"]))
    valid_corr = [item for item in lag_rows if item["vector_correlation"] is not None]
    best_corr = max(valid_corr, key=lambda item: float(item["vector_correlation"])) if valid_corr else None
    zero = next(item for item in lag_rows if abs(float(item["lag_s"])) <= 1.0e-12)
    return {
        "bag": str(bag),
        "px4_xy_position_gain": MPC_XY_P,
        "effective_velocity_reference_norm_mps": summary(reference_norms),
        "zero_lag": zero,
        "best_rmse_lag": best_rmse,
        "best_correlation_lag": best_corr,
        "lag_grid": lag_rows,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    rmse_lags = [float(item["best_rmse_lag"]["lag_s"]) for item in episodes]
    corr_lags = [
        float(item["best_correlation_lag"]["lag_s"])
        for item in episodes if item["best_correlation_lag"] is not None
    ]
    gains = [
        float(item["best_correlation_lag"]["least_squares_response_gain"])
        for item in episodes
        if item["best_correlation_lag"] is not None
        and item["best_correlation_lag"]["least_squares_response_gain"] is not None
    ]
    result = {
        "schema_version": 1,
        "scope": "PX4 low-level response diagnosis only; no parameter change",
        "lag_grid_s": list(LAG_GRID_S),
        "episodes": episodes,
        "aggregate": {
            "best_rmse_lag_s": summary(rmse_lags),
            "best_correlation_lag_s": summary(corr_lags),
            "response_gain_at_best_correlation": summary(gains),
            "minimum_best_correlation": min(
                float(item["best_correlation_lag"]["vector_correlation"])
                for item in episodes if item["best_correlation_lag"] is not None
            ),
        },
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
